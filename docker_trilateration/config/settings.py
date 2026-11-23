"""Application configuration and settings management."""
import json
import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional


@dataclass
class AnchorConfig:
    """Configuration for an individual fixed anchor beacon receiver."""
    anchor_id: str
    x: float
    y: float
    z: float = 0.0
    ref_rssi_1m: float = -58.0  # RSSI measured at 1 meter (A parameter)
    path_loss_n: float = 2.5   # Path loss exponent (indoor 2.0 - 3.5)


@dataclass
class Settings:
    """Master application configuration."""
    # Service identity
    SERVICE_NAME: str = "trilateration-pipeline"
    DEBUG: bool = False

    # MQTT Configuration
    MQTT_BROKER_HOST: str = "localhost"
    MQTT_BROKER_PORT: int = 1883
    MQTT_USERNAME: Optional[str] = None
    MQTT_PASSWORD: Optional[str] = None
    MQTT_CLIENT_ID: str = "trilateration-service"
    MQTT_TOPIC_SUB_TAG_RSSI: str = "tracker/tag/+/rssi"
    MQTT_TOPIC_SUB_ANCHOR_RSSI: str = "tracker/anchor/+/tag/+"
    MQTT_TOPIC_SUB_ALL: str = "tracker/#"
    MQTT_TOPIC_PUB_ALERT_DOWNLINK: str = "tracker/command/buzz"
    MQTT_TOPIC_PUB_COORDINATES: str = "tracker/tag/{tag_id}/coordinates"

    # Aggregator parameters
    AGGREGATION_WINDOW_SEC: float = 1.0
    AGGREGATION_MIN_ANCHORS: int = 3

    # RSSI Kalman Filter (Stage 1) parameters
    RSSI_KALMAN_Q: float = 0.15          # Process noise covariance
    RSSI_KALMAN_R: float = 4.0           # Measurement noise covariance
    RSSI_OUTLIER_THRESHOLD_SIGMA: float = 3.0  # Multipath innovation rejection threshold

    # Position Kalman Filter (Stage 2) parameters
    POS_KALMAN_Q_ACCEL: float = 0.25     # Continuous white noise acceleration intensity (m/s^2)^2
    POS_KALMAN_R_BASE: float = 1.0       # Base position measurement noise variance (m^2)
    POS_KALMAN_MAX_VELOCITY: float = 4.0 # Maximum physical velocity (m/s) to clamp teleports

    # Trilateration parameters
    TRILATERATION_SOLVER: str = "least_squares_huber"  # 'least_squares_huber', 'least_squares_soft_l1', 'linear'
    TRILATERATION_HUBER_DELTA: float = 1.2
    TRILATERATION_BOUNDS_PADDING: float = 5.0  # Search boundary margin around anchor bounding box (m)

    # Firebase Cloud configuration
    FIREBASE_CREDENTIALS_PATH: str = "serviceAccountKey.json"
    FIREBASE_CREDENTIALS_B64: str = ""   # base64 service-account JSON (preferred)
    FIREBASE_CREDENTIALS_JSON: str = ""  # raw service-account JSON
    FIREBASE_DATABASE_URL: Optional[str] = None
    FIREBASE_PROJECT_ID: Optional[str] = None
    FIREBASE_MOCK_MODE: bool = False
    FIREBASE_USE_ADC: bool = False
    FIREBASE_ALLOW_MOCK_FALLBACK: bool = False
    FIREBASE_ALERT_POLL_INTERVAL: float = 2.0

    # Fixed Anchors
    ANCHORS: Dict[str, AnchorConfig] = field(default_factory=lambda: {
        "anchor_1": AnchorConfig(anchor_id="anchor_1", x=0.0, y=0.0, ref_rssi_1m=-58.0, path_loss_n=2.5),
        "anchor_2": AnchorConfig(anchor_id="anchor_2", x=10.0, y=0.0, ref_rssi_1m=-58.0, path_loss_n=2.5),
        "anchor_3": AnchorConfig(anchor_id="anchor_3", x=5.0, y=8.66, ref_rssi_1m=-58.0, path_loss_n=2.5),
    })

    @classmethod
    def from_env(cls) -> "Settings":
        """Instantiate settings with environment variable overrides."""
        s = cls()

        s.SERVICE_NAME = os.getenv("SERVICE_NAME", s.SERVICE_NAME)
        s.DEBUG = os.getenv("DEBUG", "false").lower() in ("true", "1", "yes")

        s.MQTT_BROKER_HOST = os.getenv("MQTT_BROKER_HOST", s.MQTT_BROKER_HOST)
        s.MQTT_BROKER_PORT = int(os.getenv("MQTT_BROKER_PORT", str(s.MQTT_BROKER_PORT)))
        s.MQTT_USERNAME = os.getenv("MQTT_USERNAME", s.MQTT_USERNAME)
        s.MQTT_PASSWORD = os.getenv("MQTT_PASSWORD", s.MQTT_PASSWORD)
        s.MQTT_CLIENT_ID = os.getenv("MQTT_CLIENT_ID", s.MQTT_CLIENT_ID)

        s.AGGREGATION_WINDOW_SEC = float(os.getenv("AGGREGATION_WINDOW_SEC", str(s.AGGREGATION_WINDOW_SEC)))
        s.AGGREGATION_MIN_ANCHORS = int(os.getenv("AGGREGATION_MIN_ANCHORS", str(s.AGGREGATION_MIN_ANCHORS)))

        s.RSSI_KALMAN_Q = float(os.getenv("RSSI_KALMAN_Q", str(s.RSSI_KALMAN_Q)))
        s.RSSI_KALMAN_R = float(os.getenv("RSSI_KALMAN_R", str(s.RSSI_KALMAN_R)))
        s.RSSI_OUTLIER_THRESHOLD_SIGMA = float(os.getenv("RSSI_OUTLIER_THRESHOLD_SIGMA", str(s.RSSI_OUTLIER_THRESHOLD_SIGMA)))

        s.POS_KALMAN_Q_ACCEL = float(os.getenv("POS_KALMAN_Q_ACCEL", str(s.POS_KALMAN_Q_ACCEL)))
        s.POS_KALMAN_R_BASE = float(os.getenv("POS_KALMAN_R_BASE", str(s.POS_KALMAN_R_BASE)))
        s.POS_KALMAN_MAX_VELOCITY = float(os.getenv("POS_KALMAN_MAX_VELOCITY", str(s.POS_KALMAN_MAX_VELOCITY)))

        s.TRILATERATION_SOLVER = os.getenv("TRILATERATION_SOLVER", s.TRILATERATION_SOLVER)
        s.TRILATERATION_HUBER_DELTA = float(os.getenv("TRILATERATION_HUBER_DELTA", str(s.TRILATERATION_HUBER_DELTA)))

        s.FIREBASE_CREDENTIALS_PATH = os.getenv("FIREBASE_CREDENTIALS_PATH", s.FIREBASE_CREDENTIALS_PATH)
        s.FIREBASE_CREDENTIALS_B64 = os.getenv("FIREBASE_CREDENTIALS_B64", "")
        s.FIREBASE_CREDENTIALS_JSON = os.getenv("FIREBASE_CREDENTIALS_JSON", "")
        s.FIREBASE_DATABASE_URL = os.getenv("FIREBASE_DATABASE_URL", s.FIREBASE_DATABASE_URL)
        s.FIREBASE_PROJECT_ID = os.getenv("FIREBASE_PROJECT_ID", s.FIREBASE_PROJECT_ID)
        s.FIREBASE_USE_ADC = os.getenv("FIREBASE_USE_ADC", "false").lower() in ("true", "1", "yes")
        s.FIREBASE_ALLOW_MOCK_FALLBACK = os.getenv(
            "FIREBASE_ALLOW_MOCK_FALLBACK", "false"
        ).lower() in ("true", "1", "yes")

        # Mock mode is only implicit when nothing that could authenticate exists.
        env_mock = os.getenv("FIREBASE_MOCK_MODE")
        if env_mock is not None:
            s.FIREBASE_MOCK_MODE = env_mock.lower() in ("true", "1", "yes")
        else:
            has_credentials = bool(
                s.FIREBASE_CREDENTIALS_B64
                or s.FIREBASE_CREDENTIALS_JSON
                or s.FIREBASE_USE_ADC
                or Path(s.FIREBASE_CREDENTIALS_PATH).is_file()
            )
            s.FIREBASE_MOCK_MODE = not has_credentials

        # Parse custom anchors JSON if provided
        anchors_json = os.getenv("ANCHORS_JSON")
        if anchors_json:
            try:
                parsed = json.loads(anchors_json)
                anchor_dict = {}
                for item in parsed:
                    aid = item["anchor_id"]
                    anchor_dict[aid] = AnchorConfig(
                        anchor_id=aid,
                        x=float(item["x"]),
                        y=float(item["y"]),
                        z=float(item.get("z", 0.0)),
                        ref_rssi_1m=float(item.get("ref_rssi_1m", -58.0)),
                        path_loss_n=float(item.get("path_loss_n", 2.5)),
                    )
                s.ANCHORS = anchor_dict
            except Exception as e:
                print(f"[Config] Error parsing ANCHORS_JSON: {e}. Using defaults.")

        return s


_settings_instance: Optional[Settings] = None


def get_settings() -> Settings:
    """Singleton getter for application settings."""
    global _settings_instance
    if _settings_instance is None:
        _settings_instance = Settings.from_env()
    return _settings_instance
