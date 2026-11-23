"""Confidence, GDOP, and residual metrics for trilateration results."""
import math
from typing import Dict, List, Tuple
import numpy as np


def calculate_residuals(
    point: Tuple[float, float],
    anchors: List[Tuple[float, float]],
    distances: List[float],
) -> Tuple[np.ndarray, float]:
    """Calculate distance error residuals for each anchor and the root mean square error (RMSE).
    
    Residual r_i = sqrt((x - x_i)^2 + (y - y_i)^2) - d_i
    
    Returns:
        (residuals_array, rmse)
    """
    x, y = point
    pts = np.array(anchors, dtype=np.float64)
    dists = np.array(distances, dtype=np.float64)

    dx = x - pts[:, 0]
    dy = y - pts[:, 1]
    geom_dists = np.sqrt(dx * dx + dy * dy)
    residuals = geom_dists - dists
    rmse = float(np.sqrt(np.mean(residuals * residuals)))
    return residuals, rmse


def calculate_gdop(
    point: Tuple[float, float],
    anchors: List[Tuple[float, float]],
) -> float:
    """Calculate Geometric Dilution of Precision (GDOP).
    
    GDOP reflects how the physical geometry of the anchors magnifies measurement noise.
    Ideal values are between 1.0 and 2.5; values > 5.0 indicate poor collinear geometry.
    
    Formula:
        Design matrix H has rows: [ (x - x_i) / d_i, (y - y_i) / d_i ]
        Covariance C = (H^T * H)^(-1)
        GDOP = sqrt(trace(C))
    """
    x, y = point
    pts = np.array(anchors, dtype=np.float64)
    
    # 1. Check anchor spatial dimension: if anchors are strictly collinear in 2D
    centered_anchors = pts - np.mean(pts, axis=0)
    _, s_anchors, _ = np.linalg.svd(centered_anchors)
    if len(s_anchors) >= 2 and s_anchors[1] < 0.2:
        # Anchors lie on a 1D line; 2D localization has mirror ambiguity
        return 99.0

    dx = x - pts[:, 0]
    dy = y - pts[:, 1]
    geom_dists = np.sqrt(dx * dx + dy * dy)
    
    # Avoid zero division
    geom_dists = np.maximum(geom_dists, 1e-3)
    
    # Unit direction vectors
    H = np.column_stack([dx / geom_dists, dy / geom_dists])
    
    try:
        HTH = H.T @ H
        cond = np.linalg.cond(HTH)
        if cond > 50.0:
            return 99.0
            
        cov = np.linalg.inv(HTH)
        trace = np.trace(cov)
        if trace <= 0 or np.isnan(trace):
            return 99.0
        return float(np.sqrt(trace))
    except (np.linalg.LinAlgError, ValueError):
        return 99.0


def calculate_confidence(rmse: float, gdop: float) -> float:
    """Compute normalized confidence score in range [0.0, 1.0].
    
    Higher confidence means low residual error and favorable geometric distribution.
    
    Formula:
        confidence = (1 / (1 + 0.8 * rmse)) * exp(-max(0, gdop - 1.0) / 4.0)
    """
    err_factor = 1.0 / (1.0 + 0.8 * max(0.0, rmse))
    gdop_penalty = math.exp(-max(0.0, gdop - 1.0) / 4.0)
    conf = float(err_factor * gdop_penalty)
    return max(0.01, min(conf, 1.0))
