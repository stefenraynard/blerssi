"""Main Orchestrator Pipeline: MQTT -> Stage 1 Kalman -> Trilateration -> Stage 2 Kalman -> Firebase."""
import logging
import time
from typing import Dict, Optional, Callable

try:  # Normal case: imported as part of the docker_trilateration package.
    from .config.settings import Settings, get_settings
    from .models.schemas import AggregatedTagReading, FilteredPositionResult, RawRssiMeasurement
    from .filters.rssi_kalman import RssiKalmanBank
    from .filters.position_kalman import PositionKalmanBank
    from .solvers.trilateration import solve_trilateration
    from .mqtt.consumer import MqttTagConsumer, SlidingWindowAggregator
    from .mqtt.publisher import MqttDownlinkPublisher
    from .cloud.firebase_service import FirebaseService
    from .cloud.alert_listener import FirebaseAlertListener
    from .cloud.room_calibration import RoomCalibration
except ImportError:  # Flat deployment (e.g. /app/pipeline.py): modules are top-level.
    from config.settings import Settings, get_settings
    from models.schemas import AggregatedTagReading, FilteredPositionResult, RawRssiMeasurement
    from filters.rssi_kalman import RssiKalmanBank
    from filters.position_kalman import PositionKalmanBank
    from solvers.trilateration import solve_trilateration
    from mqtt.consumer import MqttTagConsumer, SlidingWindowAggregator
    from mqtt.publisher import MqttDownlinkPublisher
    from cloud.firebase_service import FirebaseService
    from cloud.alert_listener import FirebaseAlertListener
    from cloud.room_calibration import RoomCalibration

logger = logging.getLogger("pipeline")


class TrilaterationPipeline:
    """End-to-End Asset Tracking Pipeline."""

    def __init__(self, settings: Optional[Settings] = None):
        self.settings = settings or get_settings()

        self._reset_filters()
        self._room_version = None

        # 3. MQTT Downlink & Position Publisher
        self.publisher = MqttDownlinkPublisher(
            broker_host=self.settings.MQTT_BROKER_HOST,
            broker_port=self.settings.MQTT_BROKER_PORT,
            username=self.settings.MQTT_USERNAME,
            password=self.settings.MQTT_PASSWORD,
            client_id=f"{self.settings.MQTT_CLIENT_ID}-pub",
        )

        # 4. Firebase Cloud Service
        self.firebase = FirebaseService(
            credentials_path=self.settings.FIREBASE_CREDENTIALS_PATH,
            database_url=self.settings.FIREBASE_DATABASE_URL,
            project_id=self.settings.FIREBASE_PROJECT_ID,
            mock_mode=self.settings.FIREBASE_MOCK_MODE,
            allow_mock_fallback=self.settings.FIREBASE_ALLOW_MOCK_FALLBACK,
        )

        self.calibration = RoomCalibration(self.firebase._db_ref)

        # 5. Firebase Alert Listener
        self.alert_listener = FirebaseAlertListener(
            firebase_service=self.firebase,
            downlink_publisher=self.publisher,
            poll_interval=self.settings.FIREBASE_ALERT_POLL_INTERVAL,
        )

        # 6. Aggregator & MQTT Consumer
        self.aggregator = SlidingWindowAggregator(
            window_sec=self.settings.AGGREGATION_WINDOW_SEC,
            min_anchors=self.settings.AGGREGATION_MIN_ANCHORS,
            callback=self.process_aggregated_batch,
        )

        self.consumer = MqttTagConsumer(
            broker_host=self.settings.MQTT_BROKER_HOST,
            broker_port=self.settings.MQTT_BROKER_PORT,
            username=self.settings.MQTT_USERNAME,
            password=self.settings.MQTT_PASSWORD,
            client_id=self.settings.MQTT_CLIENT_ID,
            aggregator=self.aggregator,
            measurement_listener=self.calibration.observe,
        )

        self._position_listeners: list[Callable[[FilteredPositionResult], None]] = []

    def _reset_filters(self):
        # 1. Stage 1: 1D Kalman Bank for Anchor RSSI
        self.rssi_filter_bank = RssiKalmanBank(
            q=self.settings.RSSI_KALMAN_Q,
            r=self.settings.RSSI_KALMAN_R,
            outlier_sigma=self.settings.RSSI_OUTLIER_THRESHOLD_SIGMA,
        )

        # 2. Stage 2: 2D Kinematic Kalman Bank for Tag Position
        self.pos_filter_bank = PositionKalmanBank(
            q_accel=self.settings.POS_KALMAN_Q_ACCEL,
            r_base=self.settings.POS_KALMAN_R_BASE,
            max_velocity=self.settings.POS_KALMAN_MAX_VELOCITY,
        )

    def add_position_listener(self, callback: Callable[[FilteredPositionResult], None]):
        """Register an observer for processed position updates."""
        self._position_listeners.append(callback)

    def process_aggregated_batch(self, batch: AggregatedTagReading) -> Optional[FilteredPositionResult]:
        """Core pipeline execution for a synchronized batch of anchor readings."""
        tag_id = batch.tag_id
        active = self.calibration.active
        version, _, anchors = active if active else (None, None, self.settings.ANCHORS)
        if self._room_version != version:
            self._reset_filters()
            self._room_version = version
        raw_rssi = {aid: rssi for aid, rssi in batch.readings.items() if aid in anchors}
        if len(raw_rssi) < self.settings.AGGREGATION_MIN_ANCHORS:
            return None
        now = batch.timestamp or time.time()

        # Step 1: Stage 1 Kalman Filtering on raw RSSI per anchor
        filtered_rssi = self.rssi_filter_bank.filter_batch(
            tag_id=tag_id,
            readings=raw_rssi,
            timestamp=now,
        )

        # Step 2: Geometric Trilateration
        try:
            trilat_res = solve_trilateration(
                tag_id=tag_id,
                raw_rssi=raw_rssi,
                filtered_rssi=filtered_rssi,
                anchors_config=anchors,
                solver=self.settings.TRILATERATION_SOLVER,
                huber_delta=self.settings.TRILATERATION_HUBER_DELTA,
                timestamp=now,
            )
        except Exception as e:
            logger.warning(f"Trilateration failed for tag {tag_id}: {e}")
            return None

        # Step 3: Stage 2 2D Kinematic Kalman Filter
        smooth_x, smooth_y, vx, vy = self.pos_filter_bank.update(
            tag_id=tag_id,
            meas_x=trilat_res.x,
            meas_y=trilat_res.y,
            timestamp=now,
            residual_rmse=trilat_res.rmse_residual,
        )

        # Construct final output model
        final_result = FilteredPositionResult(
            tag_id=tag_id,
            x=smooth_x,
            y=smooth_y,
            vx=vx,
            vy=vy,
            confidence=trilat_res.confidence,
            residuals=trilat_res.residuals,
            rmse_residual=trilat_res.rmse_residual,
            gdop=trilat_res.gdop,
            raw_rssi=raw_rssi,
            filtered_rssi=filtered_rssi,
            estimated_distances=trilat_res.estimated_distances,
            solver_used=trilat_res.solver_used,
            last_updated=now,
        )

        # Step 4: Dispatch to Cloud (Firebase)
        self.firebase.push_position(final_result)

        # Step 5: Broadcast to MQTT
        self.publisher.publish_position(final_result)

        # Notify any local observers
        for listener in self._position_listeners:
            try:
                listener(final_result)
            except Exception as e:
                logger.error(f"Error in position listener: {e}")

        return final_result

    def feed_raw_measurement(self, tag_id: str, anchor_id: str, rssi: float, timestamp: Optional[float] = None):
        """Helper to inject single raw measurements programmatically."""
        m = RawRssiMeasurement(
            tag_id=tag_id,
            anchor_id=anchor_id,
            rssi=rssi,
            timestamp=timestamp or time.time(),
        )
        self.consumer.feed_measurement(m)

    def start(self):
        """Start all pipeline services."""
        logger.info("Starting Trilateration & Cloud Pipeline...")
        self.publisher.connect()
        self.calibration.start()
        self.alert_listener.start()
        self.consumer.start()
        logger.info("Trilateration & Cloud Pipeline is LIVE.")

    def stop(self):
        """Gracefully shut down all pipeline services."""
        logger.info("Stopping Trilateration & Cloud Pipeline...")
        self.consumer.stop()
        self.calibration.stop()
        self.alert_listener.stop()
        self.publisher.disconnect()
        logger.info("Pipeline stopped cleanly.")
