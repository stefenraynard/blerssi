"""Trilateration algorithms: Non-linear Least Squares (Huber/Soft L1) and Closed-Form Linear."""
import math
from typing import Dict, List, Optional, Tuple, Union
import numpy as np

try:
    from ..models.schemas import TrilaterationResult
    from ..models.path_loss import rssi_to_distance
    from ..config.settings import AnchorConfig
    from .confidence import calculate_residuals, calculate_gdop, calculate_confidence
except ImportError:  # Flat deployment (e.g. /app/solvers/trilateration.py).
    from models.schemas import TrilaterationResult
    from models.path_loss import rssi_to_distance
    from config.settings import AnchorConfig
    from solvers.confidence import calculate_residuals, calculate_gdop, calculate_confidence

# Attempt to import scipy.optimize for production container
try:
    from scipy.optimize import least_squares
    SCIPY_AVAILABLE = True
except ImportError:
    SCIPY_AVAILABLE = False


def solve_linear_trilateration(
    anchors: List[Tuple[float, float]],
    distances: List[float],
) -> Tuple[float, float]:
    """Closed-form Linear Algebraic Trilateration solver.
    
    Linearizes circle equations by subtracting anchor 1 from anchor i (i >= 2):
        2*(x_i - x_1)*x + 2*(y_i - y_1)*y = (x_i^2 + y_i^2 - d_i^2) - (x_1^2 + y_1^2 - d_1^2)
        
    Solves A * [x, y]^T = b using Moore-Penrose pseudo-inverse / least squares.
    Fast and deterministic O(M) complexity.
    """
    n = len(anchors)
    if n < 3:
        raise ValueError(f"Linear trilateration requires at least 3 anchors, got {n}")

    x1, y1 = anchors[0]
    d1 = distances[0]

    A = []
    b = []
    r1_sq = x1 * x1 + y1 * y1 - d1 * d1

    for i in range(1, n):
        xi, yi = anchors[i]
        di = distances[i]
        
        A.append([2.0 * (xi - x1), 2.0 * (yi - y1)])
        b.append((xi * xi + yi * yi - di * di) - r1_sq)

    A_mat = np.array(A, dtype=np.float64)
    b_vec = np.array(b, dtype=np.float64)

    # Solve A * p = b
    sol, residuals, rank, s = np.linalg.lstsq(A_mat, b_vec, rcond=None)
    return float(sol[0]), float(sol[1])


def solve_two_anchor_trilateration(
    anchors: List[Tuple[float, float]],
    distances: List[float],
) -> Tuple[float, float]:
    """Exact two-circle intersection.

    Two ranges constrain the tag to two mirror points about the baseline, so
    the position is ambiguous off the line joining the anchors. This returns
    the upper half-plane solution (y >= 0) to keep the sign stable. When the
    ranges are consistent with a tag on the baseline the two solutions
    collapse and the unique on-line point is returned.
    """
    (x1, y1), (x2, y2) = anchors[0], anchors[1]
    d1, d2 = float(distances[0]), float(distances[1])

    baseline = math.hypot(x2 - x1, y2 - y1)
    if baseline < 1e-6:
        return x1, y1

    ux = (x2 - x1) / baseline
    uy = (y2 - y1) / baseline

    # Distance from anchor 1 to the foot of the perpendicular.
    a = (d1 * d1 - d2 * d2 + baseline * baseline) / (2.0 * baseline)
    h_sq = d1 * d1 - a * a
    h = math.sqrt(h_sq) if h_sq > 0.0 else 0.0

    bx = x1 + a * ux
    by = y1 + a * uy
    px, py = -uy, ux  # unit perpendicular

    cand_a = (bx + h * px, by + h * py)
    cand_b = (bx - h * px, by - h * py)
    return cand_a if cand_a[1] >= cand_b[1] else cand_b


def _solve_nls_numpy_huber(
    anchors: List[Tuple[float, float]],
    distances: List[float],
    x0: Tuple[float, float],
    huber_delta: float = 1.0,
    max_iter: int = 50,
    tol: float = 1e-5,
) -> Tuple[float, float]:
    """Pure-NumPy robust Non-linear Least Squares solver using Levenberg-Marquardt with Huber weighting.
    
    Used as an embedded high-performance fallback when SciPy is not present.
    """
    pts = np.array(anchors, dtype=np.float64)
    dists = np.array(distances, dtype=np.float64)
    p = np.array(x0, dtype=np.float64)

    lambda_param = 1e-2

    for _ in range(max_iter):
        dx = p[0] - pts[:, 0]
        dy = p[1] - pts[:, 1]
        geom_dists = np.sqrt(dx * dx + dy * dy)
        geom_dists_safe = np.maximum(geom_dists, 1e-4)

        # Residuals: f_i = d_geom - d_meas
        residuals = geom_dists - dists

        # Huber loss weights: w_i = 1.0 if |r| <= delta else delta / |r|
        abs_r = np.abs(residuals)
        weights = np.where(abs_r <= huber_delta, 1.0, huber_delta / np.maximum(abs_r, 1e-6))
        
        # Jacobian: J_i = [ dx / d_geom, dy / d_geom ]
        J = np.column_stack([dx / geom_dists_safe, dy / geom_dists_safe])

        # Weighted normal equations: (J^T * W * J + lambda * I) * dp = - J^T * W * r
        W = np.diag(weights)
        JT_W = J.T @ W
        H = JT_W @ J
        g = JT_W @ residuals

        H_damped = H + lambda_param * np.eye(2)
        try:
            dp = np.linalg.solve(H_damped, -g)
        except np.linalg.LinAlgError:
            dp = np.linalg.lstsq(H_damped, -g, rcond=None)[0]

        step_norm = np.linalg.norm(dp)
        if step_norm < tol:
            p = p + dp
            break

        # Candidate step
        p_new = p + dp
        dx_new = p_new[0] - pts[:, 0]
        dy_new = p_new[1] - pts[:, 1]
        new_res = np.sqrt(dx_new * dx_new + dy_new * dy_new) - dists
        
        # Huber cost evaluation
        cost_old = np.sum(np.where(abs_r <= huber_delta, 0.5 * abs_r**2, huber_delta * (abs_r - 0.5 * huber_delta)))
        abs_new = np.abs(new_res)
        cost_new = np.sum(np.where(abs_new <= huber_delta, 0.5 * abs_new**2, huber_delta * (abs_new - 0.5 * huber_delta)))

        if cost_new < cost_old:
            p = p_new
            lambda_param = max(1e-5, lambda_param * 0.5)
        else:
            lambda_param = min(1e4, lambda_param * 3.0)

    return float(p[0]), float(p[1])


def solve_nls_trilateration(
    anchors: List[Tuple[float, float]],
    distances: List[float],
    solver: str = "least_squares_huber",
    huber_delta: float = 1.0,
    initial_guess: Optional[Tuple[float, float]] = None,
    bounds: Optional[Tuple[Tuple[float, float], Tuple[float, float]]] = None,
) -> Tuple[float, float, str]:
    """Non-linear Least Squares Trilateration solver with robust M-estimators.
    
    Minimizes: sum( rho( sqrt((x - xi)^2 + (y - yi)^2) - di ) )
    
    Robust loss choices:
    - 'least_squares_huber' : Huber loss (quadratic near 0, linear for large errors)
    - 'least_squares_soft_l1': Smooth approximation of L1 norm
    
    Returns:
        (x, y, solver_name)
    """
    pts = np.array(anchors, dtype=np.float64)
    dists = np.array(distances, dtype=np.float64)

    # Compute warm-start initial guess if not provided
    if initial_guess is None:
        try:
            x0, y0 = solve_linear_trilateration(anchors, distances)
            # Sanity check initial guess
            if np.isnan(x0) or np.isnan(y0) or abs(x0) > 1000 or abs(y0) > 1000:
                x0, y0 = float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))
        except Exception:
            x0, y0 = float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))
    else:
        x0, y0 = initial_guess

    loss_type = "huber" if "huber" in solver else "soft_l1"

    if SCIPY_AVAILABLE:
        def residuals_fun(p: np.ndarray) -> np.ndarray:
            dx = p[0] - pts[:, 0]
            dy = p[1] - pts[:, 1]
            return np.sqrt(dx * dx + dy * dy) - dists

        res_bounds = (-np.inf, np.inf)
        if bounds is not None:
            res_bounds = bounds

        try:
            res = least_squares(
                residuals_fun,
                x0=[x0, y0],
                loss=loss_type,
                f_scale=huber_delta,
                bounds=res_bounds,
                max_nfev=100,
                method="trf" if bounds is not None else "lm",
            )
            return float(res.x[0]), float(res.x[1]), f"scipy_{loss_type}"
        except Exception:
            # Fallback to pure numpy solver
            x_opt, y_opt = _solve_nls_numpy_huber(anchors, distances, (x0, y0), huber_delta=huber_delta)
            return x_opt, y_opt, f"numpy_{loss_type}_fallback"
    else:
        # SciPy not installed, use embedded pure-numpy robust solver
        x_opt, y_opt = _solve_nls_numpy_huber(anchors, distances, (x0, y0), huber_delta=huber_delta)
        return x_opt, y_opt, f"numpy_{loss_type}"


def solve_trilateration(
    tag_id: str,
    raw_rssi: Dict[str, float],
    filtered_rssi: Dict[str, float],
    anchors_config: Dict[str, AnchorConfig],
    solver: str = "least_squares_huber",
    huber_delta: float = 1.0,
    timestamp: Optional[float] = None,
) -> TrilaterationResult:
    """End-to-end trilateration solving for a tag reading batch.
    
    1. Converts filtered RSSI to estimated distance per anchor using log-distance path loss.
    2. Runs selected solver (NLS Huber / Soft L1 / Linear).
    3. Computes residual errors, RMSE, GDOP, and confidence score.
    """
    # Find common anchors present in both readings and config
    common_anchors = [aid for aid in filtered_rssi if aid in anchors_config]
    if len(common_anchors) < 2:
        raise ValueError(
            f"Trilateration requires at least 2 valid anchors, found {len(common_anchors)}: {common_anchors}"
        )

    anchor_pts: List[Tuple[float, float]] = []
    distances: List[float] = []
    dist_map: Dict[str, float] = {}

    for aid in common_anchors:
        cfg = anchors_config[aid]
        anchor_pts.append((cfg.x, cfg.y))
        
        d = rssi_to_distance(
            rssi=filtered_rssi[aid],
            ref_rssi_1m=cfg.ref_rssi_1m,
            path_loss_n=cfg.path_loss_n,
        )
        distances.append(float(d))
        dist_map[aid] = float(d)

    # Solve coordinates
    if len(common_anchors) == 2:
        # Two ranges can only intersect at two mirror points about the anchor
        # baseline. The geometry is degenerate for 2D (GDOP below reports 99),
        # but this still yields a usable position estimate along the line the
        # tag actually lies on.
        sol_x, sol_y = solve_two_anchor_trilateration(anchor_pts, distances)
        solver_name = "two_anchor_intersection"
    elif solver == "linear":
        sol_x, sol_y = solve_linear_trilateration(anchor_pts, distances)
        solver_name = "linear_closed_form"
    else:
        sol_x, sol_y, solver_name = solve_nls_trilateration(
            anchors=anchor_pts,
            distances=distances,
            solver=solver,
            huber_delta=huber_delta,
        )

    # Calculate residuals and metrics
    res_arr, rmse = calculate_residuals((sol_x, sol_y), anchor_pts, distances)
    gdop = calculate_gdop((sol_x, sol_y), anchor_pts)
    confidence = calculate_confidence(rmse, gdop)

    residual_dict = {aid: float(res_arr[i]) for i, aid in enumerate(common_anchors)}

    return TrilaterationResult(
        tag_id=tag_id,
        x=sol_x,
        y=sol_y,
        confidence=confidence,
        residuals=residual_dict,
        rmse_residual=rmse,
        gdop=gdop,
        solver_used=solver_name,
        raw_rssi=raw_rssi,
        filtered_rssi=filtered_rssi,
        estimated_distances=dist_map,
        timestamp=timestamp or 0.0,
    )
