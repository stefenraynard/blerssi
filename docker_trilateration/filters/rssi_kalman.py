"""1D Discrete Kalman Filter for smoothing anchor-specific RSSI signals."""
import math
from typing import Dict, Tuple, Optional


class RssiKalmanFilter:
    """1D Kalman Filter tailored for RSSI signal stabilization.
    
    State:
        x: True smoothed RSSI (dBm)
        
    Parameters:
        q: Process noise covariance (models dynamic tag motion / channel drift)
        r: Measurement noise covariance (models receiver thermal noise & multipath)
        outlier_sigma: Number of standard deviations to reject or clamp wild multipath spikes
    """

    def __init__(
        self,
        q: float = 0.15,
        r: float = 4.0,
        outlier_sigma: float = 3.0,
        initial_rssi: Optional[float] = None,
        initial_p: float = 10.0,
    ):
        self.q = float(q)
        self.r = float(r)
        self.outlier_sigma = float(outlier_sigma)
        
        self.x: Optional[float] = float(initial_rssi) if initial_rssi is not None else None
        self.p: float = float(initial_p)
        self.last_update_time: Optional[float] = None
        self.outlier_count: int = 0

    def update(self, measurement: float, timestamp: Optional[float] = None) -> float:
        """Filter an incoming raw RSSI measurement.
        
        Returns:
            Filtered RSSI value.
        """
        measurement = float(measurement)

        # First measurement initialization
        if self.x is None:
            self.x = measurement
            self.p = self.r
            self.last_update_time = timestamp
            return self.x

        # 1. Time Update (Predict)
        # Random walk model: x_prior = x_prev
        x_prior = self.x
        p_prior = self.p + self.q

        # 2. Innovation and Outlier / Multipath Gating
        innovation = measurement - x_prior
        s = p_prior + self.r
        sigma = math.sqrt(max(s, 1e-6))

        # Check for heavy-tailed multipath outlier
        if self.outlier_sigma > 0 and abs(innovation) > (self.outlier_sigma * sigma):
            self.outlier_count += 1
            # Clamp innovation to boundary to prevent destabilizing filter
            clamped_innovation = math.copysign(self.outlier_sigma * sigma, innovation)
            # Temporarily inflate measurement noise R for this step
            effective_r = self.r * 3.0
            s = p_prior + effective_r
            k = p_prior / s
            self.x = x_prior + k * clamped_innovation
            self.p = (1.0 - k) * p_prior
        else:
            # 3. Standard Kalman Measurement Update (Correct)
            k = p_prior / s
            self.x = x_prior + k * innovation
            self.p = (1.0 - k) * p_prior

        self.last_update_time = timestamp
        return self.x

    @property
    def current_value(self) -> Optional[float]:
        return self.x

    @property
    def variance(self) -> float:
        return self.p

    def reset(self, initial_rssi: Optional[float] = None):
        """Reset internal filter state."""
        self.x = initial_rssi
        self.p = self.r
        self.outlier_count = 0


class RssiKalmanBank:
    """Manages independent 1D Kalman filters for each (tag_id, anchor_id) pair."""

    def __init__(self, q: float = 0.15, r: float = 4.0, outlier_sigma: float = 3.0):
        self.q = q
        self.r = r
        self.outlier_sigma = outlier_sigma
        self._filters: Dict[Tuple[str, str], RssiKalmanFilter] = {}

    def get_filter(self, tag_id: str, anchor_id: str) -> RssiKalmanFilter:
        key = (tag_id, anchor_id)
        if key not in self._filters:
            self._filters[key] = RssiKalmanFilter(
                q=self.q,
                r=self.r,
                outlier_sigma=self.outlier_sigma,
            )
        return self._filters[key]

    def update(self, tag_id: str, anchor_id: str, rssi: float, timestamp: Optional[float] = None) -> float:
        kf = self.get_filter(tag_id, anchor_id)
        return kf.update(rssi, timestamp=timestamp)

    def filter_batch(self, tag_id: str, readings: Dict[str, float], timestamp: Optional[float] = None) -> Dict[str, float]:
        """Apply Kalman filter across all anchors for a tag reading batch."""
        filtered = {}
        for anchor_id, raw_rssi in readings.items():
            filtered[anchor_id] = self.update(tag_id, anchor_id, raw_rssi, timestamp=timestamp)
        return filtered

    def clear_tag(self, tag_id: str):
        """Remove cached filters for a specific tag."""
        keys_to_del = [k for k in self._filters if k[0] == tag_id]
        for k in keys_to_del:
            del self._filters[k]
