"""MQTT Consumer and Sliding Window Aggregator for BLE RSSI packets."""
import json
import logging
import threading
import time
from collections import defaultdict
from typing import Callable, Dict, List, Optional, Tuple, Any

try:
    from ..models.schemas import RawRssiMeasurement, AggregatedTagReading
except ImportError:  # Flat deployment (e.g. /app/mqtt/consumer.py).
    from models.schemas import RawRssiMeasurement, AggregatedTagReading

logger = logging.getLogger("mqtt_consumer")

try:
    import paho.mqtt.client as mqtt
    PAHO_AVAILABLE = True
except ImportError:
    PAHO_AVAILABLE = False
    logger.warning("paho-mqtt not installed in current environment. MQTT networking will run in mock mode.")


class SlidingWindowAggregator:
    """Buffers and aggregates asynchronous anchor readings per tag over a sliding time window.
    
    When at least `min_anchors` distinct anchor readings are collected for a tag,
    or when the window timeout expires with sufficient anchors, the aggregated
    batch is emitted to the processing callback.
    """

    def __init__(
        self,
        window_sec: float = 1.0,
        min_anchors: int = 3,
        callback: Optional[Callable[[AggregatedTagReading], None]] = None,
        min_emit_interval: float = 0.2,
    ):
        self.window_sec = float(window_sec)
        self.min_anchors = int(min_anchors)
        self.callback = callback
        # One MQTT message carries all anchors and is fed one measurement at a
        # time; without this guard a single message would emit min_anchors
        # duplicate batches. 0.2 s preserves the 4 Hz design ceiling.
        self.min_emit_interval = float(min_emit_interval)
        
        # tag_id -> Dict[anchor_id, List[Tuple[rssi, timestamp]]]
        self._buffers: Dict[str, Dict[str, List[Tuple[float, float]]]] = defaultdict(lambda: defaultdict(list))
        self._last_flush: Dict[str, float] = {}
        self._lock = threading.Lock()

    def add_reading(self, tag_id: str, anchor_id: str, rssi: float, timestamp: Optional[float] = None) -> Optional[AggregatedTagReading]:
        """Record an incoming anchor measurement for a tag."""
        sample_time = timestamp if timestamp is not None else time.time()
        ready_batch: Optional[AggregatedTagReading] = None

        with self._lock:
            tag_buf = self._buffers[tag_id]
            newest = max(sample_time, max((t for readings in tag_buf.values()
                                           for _, t in readings), default=sample_time))
            cutoff = newest - self.window_sec
            if sample_time < cutoff or sample_time <= self._last_flush.get(tag_id, float("-inf")):
                return None
            for aid in list(tag_buf):
                tag_buf[aid] = [(r, t) for r, t in tag_buf[aid] if t >= cutoff]
                if not tag_buf[aid]:
                    del tag_buf[aid]

            tag_buf[anchor_id].append((rssi, sample_time))
            if len(tag_buf) >= self.min_anchors:
                ready_batch = AggregatedTagReading(
                    tag_id=tag_id,
                    readings={aid: sum(r for r, _ in items) / len(items)
                              for aid, items in tag_buf.items()},
                    timestamp=newest,
                )
                tag_buf.clear()
                self._last_flush[tag_id] = newest

        if ready_batch and self.callback:
            try:
                self.callback(ready_batch)
            except Exception as e:
                logger.error(f"Error in aggregator callback: {e}", exc_info=True)

        return ready_batch

    def flush_expired(self, max_wait_sec: Optional[float] = None) -> List[AggregatedTagReading]:
        """Expire partial batches that can no longer contribute to a fresh fix."""
        cutoff = time.time() - (max_wait_sec or self.window_sec)
        with self._lock:
            for tag_id, tag_buf in list(self._buffers.items()):
                for aid in list(tag_buf):
                    tag_buf[aid] = [(r, t) for r, t in tag_buf[aid] if t >= cutoff]
                    if not tag_buf[aid]:
                        del tag_buf[aid]
                if not tag_buf and self._last_flush.get(tag_id, 0) < cutoff:
                    del self._buffers[tag_id]
                    self._last_flush.pop(tag_id, None)
        return []


class MqttTagConsumer:
    """Asynchronous MQTT Client that parses incoming BLE RSSI messages."""

    def __init__(
        self,
        broker_host: str = "localhost",
        broker_port: int = 1883,
        username: Optional[str] = None,
        password: Optional[str] = None,
        client_id: str = "trilateration-consumer",
        aggregator: Optional[SlidingWindowAggregator] = None,
        measurement_listener: Optional[Callable[[RawRssiMeasurement], None]] = None,
    ):
        self.broker_host = broker_host
        self.broker_port = broker_port
        self.username = username
        self.password = password
        self.client_id = client_id
        self.aggregator = aggregator or SlidingWindowAggregator()
        self.measurement_listener = measurement_listener

        self._client: Optional[Any] = None
        self._is_running = False
        self._flush_thread: Optional[threading.Thread] = None

    def parse_payload(self, topic: str, payload_bytes: bytes) -> List[RawRssiMeasurement]:
        """Parse multiple JSON shapes from ESP32 anchors and Gateways."""
        results: List[RawRssiMeasurement] = []
        try:
            payload_str = payload_bytes.decode("utf-8").strip()
            data = json.loads(payload_str)
        except Exception as e:
            logger.debug(f"Failed to parse JSON on topic {topic}: {e}")
            return results

        # Shape 1: Topic "tracker/tag/{tag_id}/rssi"
        # Payload: {"anchor_id": "anchor_1", "rssi": -65.2}
        topic_parts = topic.split("/")
        tag_id = None
        anchor_id = None

        if len(topic_parts) >= 4 and topic_parts[0] == "tracker" and topic_parts[1] == "tag" and topic_parts[3] == "rssi":
            tag_id = topic_parts[2]

        # Shape 2: Topic "tracker/anchor/{anchor_id}/tag/{tag_id}"
        if len(topic_parts) >= 5 and topic_parts[1] == "anchor" and topic_parts[3] == "tag":
            anchor_id = topic_parts[2]
            tag_id = topic_parts[4]

        # Extract values from data dictionary
        if isinstance(data, dict):
            # Main anchor aggregated format:
            # {"tag_id": "...", "anchors": [{"id": 1, "name": "Anchor_1", "rssi": -63}, ...]}
            if isinstance(data.get("anchors"), list):
                tid = data.get("tag_id") or tag_id or "unknown_tag"
                received_at = time.time()
                for item in data["anchors"]:
                    if not isinstance(item, dict):
                        continue

                    aid = item.get("anchor_id")
                    if not aid:
                        raw_id = item.get("id")
                        if isinstance(raw_id, int) or (isinstance(raw_id, str) and raw_id.isdigit()):
                            aid = f"anchor_{int(raw_id)}"
                        elif item.get("name"):
                            aid = str(item["name"]).strip().lower().replace(" ", "_")

                    age_ms = item.get("age_ms", 0)
                    if not isinstance(age_ms, (int, float)) or not 0 <= age_ms <= self.aggregator.window_sec * 1000:
                        continue
                    rssi = item.get("rssi")
                    if aid and isinstance(rssi, (int, float)):
                        results.append(RawRssiMeasurement(
                            tag_id=str(tid),
                            anchor_id=str(aid),
                            rssi=float(rssi),
                            timestamp=received_at - age_ms / 1000,
                        ))
                return results

            # Check for batch readings object: {"readings": {"anchor_1": -65, "anchor_2": -70}}
            if "readings" in data and isinstance(data["readings"], dict):
                tid = data.get("tag_id") or tag_id or "unknown_tag"
                for aid, rssi_val in data["readings"].items():
                    results.append(RawRssiMeasurement(tag_id=tid, anchor_id=aid, rssi=float(rssi_val)))
                return results

            # Check for direct anchor-rssi map: {"anchor_1": -65.0, "anchor_2": -72.0, "anchor_3": -55.0}
            anchors_in_keys = [k for k in data.keys() if "anchor" in k.lower()]
            if len(anchors_in_keys) >= 2:
                tid = data.get("tag_id") or tag_id or "unknown_tag"
                for aid in anchors_in_keys:
                    val = data[aid]
                    if isinstance(val, (int, float)):
                        results.append(RawRssiMeasurement(tag_id=tid, anchor_id=aid, rssi=float(val)))
                return results

            # Single reading payload: {"anchor_id": "anchor_1", "rssi": -65.0, "tag_id": "tag_01"}
            aid = data.get("anchor_id") or anchor_id
            tid = data.get("tag_id") or tag_id
            rssi = data.get("rssi")

            if aid and tid and rssi is not None:
                results.append(RawRssiMeasurement(
                    tag_id=str(tid),
                    anchor_id=str(aid),
                    rssi=float(rssi),
                    timestamp=float(data.get("timestamp", time.time())),
                ))

        return results

    def _on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            logger.info(f"Connected to MQTT broker {self.broker_host}:{self.broker_port}")
            client.subscribe("tracker/tag/+/rssi")
            client.subscribe("tracker/anchor/+/tag/+")
            client.subscribe("tracker/readings/#")
            logger.info("Subscribed to tracker RSSI topics")
        else:
            logger.error(f"MQTT connection failed with code {rc}")

    def _on_message(self, client, userdata, msg):
        try:
            measurements = self.parse_payload(msg.topic, msg.payload)
            for m in measurements:
                self.feed_measurement(m)
        except Exception as e:
            logger.error(f"Error handling message on {msg.topic}: {e}", exc_info=True)

    def feed_measurement(self, m: RawRssiMeasurement):
        """Directly inject a measurement into the sliding window aggregator."""
        if self.measurement_listener:
            self.measurement_listener(m)
        self.aggregator.add_reading(
            tag_id=m.tag_id,
            anchor_id=m.anchor_id,
            rssi=m.rssi,
            timestamp=m.timestamp,
        )

    def _flush_worker(self):
        """Background thread to flush expired windows."""
        while self._is_running:
            time.sleep(self.aggregator.window_sec * 0.5)
            try:
                self.aggregator.flush_expired()
            except Exception as e:
                logger.error(f"Error in flush worker: {e}")

    def start(self):
        """Connect and start background message loop."""
        if not PAHO_AVAILABLE:
            logger.warning("paho-mqtt unavailable; starting mock aggregator loop only.")
            self._is_running = True
            self._flush_thread = threading.Thread(target=self._flush_worker, daemon=True)
            self._flush_thread.start()
            return

        self._client = mqtt.Client(client_id=self.client_id)
        if self.username and self.password:
            self._client.username_pw_set(self.username, self.password)

        self._client.on_connect = self._on_connect
        self._client.on_message = self._on_message

        try:
            self._client.connect(self.broker_host, self.broker_port, keepalive=60)
            self._is_running = True
            self._client.loop_start()

            self._flush_thread = threading.Thread(target=self._flush_worker, daemon=True)
            self._flush_thread.start()
            logger.info("MQTT Consumer loop started successfully.")
        except Exception as e:
            logger.error(f"Could not connect to MQTT broker: {e}. Running offline.")
            self._is_running = True
            self._flush_thread = threading.Thread(target=self._flush_worker, daemon=True)
            self._flush_thread.start()

    def stop(self):
        """Disconnect and stop threads."""
        self._is_running = False
        if self._client:
            try:
                self._client.loop_stop()
                self._client.disconnect()
            except Exception:
                pass
        if self._flush_thread:
            self._flush_thread.join(timeout=1.0)
        logger.info("MQTT Consumer stopped.")
