"""Data models and serialization schemas for MQTT payloads and pipeline stages."""
import time
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional, Any


@dataclass
class RawRssiMeasurement:
    """An individual RSSI packet from an anchor receiving an advertisement from a tag."""
    tag_id: str
    anchor_id: str
    rssi: float
    timestamp: float = field(default_factory=time.time)
    packet_id: Optional[int] = None

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class AggregatedTagReading:
    """Synchronized window of anchor readings for a specific tag."""
    tag_id: str
    readings: Dict[str, float]  # anchor_id -> raw rssi
    timestamp: float = field(default_factory=time.time)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class TrilaterationResult:
    """Result of geometric trilateration optimization."""
    tag_id: str
    x: float
    y: float
    z: float = 0.0
    confidence: float = 1.0       # Scaled 0.0 to 1.0
    residuals: Dict[str, float] = field(default_factory=dict)  # anchor_id -> distance residual in meters
    rmse_residual: float = 0.0    # Overall RMSE in meters
    gdop: float = 1.0             # Geometric Dilution of Precision
    solver_used: str = "least_squares_huber"
    raw_rssi: Dict[str, float] = field(default_factory=dict)
    filtered_rssi: Dict[str, float] = field(default_factory=dict)
    estimated_distances: Dict[str, float] = field(default_factory=dict)
    timestamp: float = field(default_factory=time.time)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


@dataclass
class FilteredPositionResult:
    """Final output from Stage 2 2D Kinematic Kalman Filter for Cloud publication."""
    tag_id: str
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    confidence: float = 1.0
    residuals: Dict[str, float] = field(default_factory=dict)
    rmse_residual: float = 0.0
    gdop: float = 1.0
    raw_rssi: Dict[str, float] = field(default_factory=dict)
    filtered_rssi: Dict[str, float] = field(default_factory=dict)
    estimated_distances: Dict[str, float] = field(default_factory=dict)
    solver_used: str = "least_squares_huber"
    last_updated: float = field(default_factory=time.time)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)

    def to_firebase_payload(self) -> Dict[str, Any]:
        """Format matching cloud schema requirement."""
        return {
            "tag_id": self.tag_id,
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "vx": round(self.vx, 3),
            "vy": round(self.vy, 3),
            "confidence": round(self.confidence, 4),
            "residuals": {k: round(v, 3) for k, v in self.residuals.items()},
            "rmse_residual": round(self.rmse_residual, 3),
            "gdop": round(self.gdop, 2),
            "raw_rssi": {k: round(v, 1) for k, v in self.raw_rssi.items()},
            "filtered_rssi": {k: round(v, 1) for k, v in self.filtered_rssi.items()},
            "solver": self.solver_used,
            "last_updated": self.last_updated,
        }


@dataclass
class DownlinkCommand:
    """Downlink command sent to Main Anchor / Tag."""
    tag_id: str
    command: str  # e.g., 'buzz', 'led_on', 'led_off', 'calibrate'
    duration_ms: int = 3000
    timestamp: float = field(default_factory=time.time)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)
