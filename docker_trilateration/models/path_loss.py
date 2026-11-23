"""Log-Distance Path Loss model for radio frequency signal propagation."""
import math
from typing import Union, List
import numpy as np


def rssi_to_distance(
    rssi: Union[float, np.ndarray],
    ref_rssi_1m: float = -58.0,
    path_loss_n: float = 2.5,
    min_dist: float = 0.05,
    max_dist: float = 100.0,
) -> Union[float, np.ndarray]:
    """Convert RSSI (dBm) to estimated distance (meters) using the Log-Distance Path Loss model.
    
    Formula:
        RSSI = A - 10 * n * log10(d)
        d = 10 ** ((A - RSSI) / (10 * n))
    
    Args:
        rssi: Received Signal Strength Indicator in dBm.
        ref_rssi_1m: Measured RSSI at 1 meter distance (parameter A).
        path_loss_n: Path loss exponent (parameter n), typically 2.0 - 3.5 indoors.
        min_dist: Lower bound clamp in meters to avoid zero/negative singularity.
        max_dist: Upper bound clamp in meters to discard absurd distances.
        
    Returns:
        Estimated distance in meters.
    """
    if path_loss_n <= 0:
        raise ValueError(f"Path loss exponent must be strictly positive, got {path_loss_n}")

    exponent = (ref_rssi_1m - rssi) / (10.0 * path_loss_n)
    dist = np.power(10.0, exponent)
    return np.clip(dist, min_dist, max_dist)


def distance_to_rssi(
    distance: Union[float, np.ndarray],
    ref_rssi_1m: float = -58.0,
    path_loss_n: float = 2.5,
) -> Union[float, np.ndarray]:
    """Convert true distance (meters) to theoretical RSSI (dBm).
    
    Formula:
        RSSI = A - 10 * n * log10(d)
    """
    if path_loss_n <= 0:
        raise ValueError(f"Path loss exponent must be positive, got {path_loss_n}")

    d_safe = np.maximum(distance, 1e-4)
    rssi = ref_rssi_1m - 10.0 * path_loss_n * np.log10(d_safe)
    return rssi


class LogDistancePathLoss:
    """Configurable path loss model instance for an anchor."""

    def __init__(
        self,
        ref_rssi_1m: float = -58.0,
        path_loss_n: float = 2.5,
        min_dist: float = 0.05,
        max_dist: float = 100.0,
    ):
        self.ref_rssi_1m = ref_rssi_1m
        self.path_loss_n = path_loss_n
        self.min_dist = min_dist
        self.max_dist = max_dist

    def to_distance(self, rssi: Union[float, np.ndarray]) -> Union[float, np.ndarray]:
        return rssi_to_distance(
            rssi,
            ref_rssi_1m=self.ref_rssi_1m,
            path_loss_n=self.path_loss_n,
            min_dist=self.min_dist,
            max_dist=self.max_dist,
        )

    def to_rssi(self, distance: Union[float, np.ndarray]) -> Union[float, np.ndarray]:
        return distance_to_rssi(
            distance,
            ref_rssi_1m=self.ref_rssi_1m,
            path_loss_n=self.path_loss_n,
        )
