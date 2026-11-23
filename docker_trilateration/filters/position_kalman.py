"""2D State-Space Kinematic Kalman Filter for Tag Position & Velocity."""
import math
import time
from typing import Dict, Optional, Tuple
import numpy as np


class PositionKalmanFilter:
    """4-State Kinematic Kalman Filter: [x, y, vx, vy]^T.
    
    Models asset movement using a Constant Velocity (CV) kinematic motion model
    with Continuous White Noise Acceleration (CWNA).
    
    Key features:
    - Adaptive measurement noise scaling based on trilateration residual.
    - Physical velocity clamping and innovation gating to eliminate teleportation jumps.
    - Handles variable time intervals (dt) between MQTT updates.
    """

    def __init__(
        self,
        q_accel: float = 0.25,       # Acceleration variance intensity q ((m/s^2)^2)
        r_base: float = 1.0,         # Base measurement error variance (m^2)
        max_velocity: float = 4.0,   # Maximum allowed speed (m/s) before velocity clamping
        initial_pos: Optional[Tuple[float, float]] = None,
    ):
        self.q_accel = float(q_accel)
        self.r_base = float(r_base)
        self.max_velocity = float(max_velocity)

        # State vector: [x, y, vx, vy]^T
        self.x = np.zeros(4, dtype=np.float64)
        
        # State covariance matrix P
        self.P = np.diag([r_base, r_base, 2.0, 2.0]).astype(np.float64)

        # Measurement matrix H: maps [x, y, vx, vy] -> [x, y]
        self.H = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
        ], dtype=np.float64)

        self.last_timestamp: Optional[float] = None
        self.is_initialized = False

        if initial_pos is not None:
            self.initialize(initial_pos[0], initial_pos[1])

    def initialize(self, x: float, y: float, timestamp: Optional[float] = None):
        """Seed the filter with an initial position measurement."""
        self.x[0] = x
        self.x[1] = y
        self.x[2] = 0.0
        self.x[3] = 0.0
        self.P = np.diag([self.r_base, self.r_base, 2.0, 2.0]).astype(np.float64)
        self.last_timestamp = timestamp or time.time()
        self.is_initialized = True

    def _build_transition_matrix(self, dt: float) -> np.ndarray:
        """Construct F(dt) matrix."""
        return np.array([
            [1.0, 0.0, dt,  0.0],
            [0.0, 1.0, 0.0, dt ],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=np.float64)

    def _build_process_noise(self, dt: float) -> np.ndarray:
        """Construct Continuous White Noise Acceleration Q(dt) matrix."""
        dt2 = dt * dt
        dt3 = dt2 * dt
        q = self.q_accel
        return q * np.array([
            [dt3 / 3.0, 0.0,       dt2 / 2.0, 0.0      ],
            [0.0,       dt3 / 3.0, 0.0,       dt2 / 2.0],
            [dt2 / 2.0, 0.0,       dt,        0.0      ],
            [0.0,       dt2 / 2.0, 0.0,       dt       ],
        ], dtype=np.float64)

    def predict(self, dt: float):
        """Kalman Prediction step using elapsed time dt."""
        if dt <= 0.0:
            return

        F = self._build_transition_matrix(dt)
        Q = self._build_process_noise(dt)

        # x_prior = F * x
        self.x = F @ self.x
        
        # P_prior = F * P * F^T + Q
        self.P = F @ self.P @ F.T + Q

    def update(
        self,
        meas_x: float,
        meas_y: float,
        timestamp: Optional[float] = None,
        residual_rmse: float = 0.0,
    ) -> Tuple[float, float, float, float]:
        """Kalman Update step with trilateration position measurement.
        
        Args:
            meas_x: Trilaterated x coordinate.
            meas_y: Trilaterated y coordinate.
            timestamp: Epoch seconds of measurement.
            residual_rmse: Geometric residual from trilateration solver (scales R).
            
        Returns:
            Tuple of (x, y, vx, vy)
        """
        now = timestamp or time.time()

        if not self.is_initialized:
            self.initialize(meas_x, meas_y, timestamp=now)
            return float(self.x[0]), float(self.x[1]), float(self.x[2]), float(self.x[3])

        prev_pos = (float(self.x[0]), float(self.x[1]))

        # Compute dt
        dt = now - self.last_timestamp if self.last_timestamp else 1.0
        # Guard against zero or negative or gigantic intervals
        dt = max(0.01, min(dt, 5.0))
        self.last_timestamp = now

        # 1. Prediction step
        self.predict(dt)

        # 2. Measurement adaptive noise covariance R
        # Inflate R if trilateration had poor geometric convergence
        adaptive_scale = 1.0 + max(0.0, residual_rmse) ** 2
        R = np.eye(2, dtype=np.float64) * (self.r_base * adaptive_scale)

        # 3. Measurement innovation
        z = np.array([meas_x, meas_y], dtype=np.float64)
        y = z - (self.H @ self.x)  # Innovation vector

        # Teleportation innovation gating
        # Maximum plausible displacement between samples: max_velocity * dt + 3 * sigma
        meas_sigma = math.sqrt(self.r_base * adaptive_scale)
        max_allowed_jump = self.max_velocity * dt + 3.0 * meas_sigma
        jump_dist = float(np.linalg.norm(y))

        if jump_dist > max_allowed_jump:
            # Scale innovation vector down to boundary and inflate measurement noise R
            scale = max_allowed_jump / jump_dist
            y = y * scale
            R = R * ((jump_dist / max_allowed_jump) ** 2)

        # Innovation covariance S = H * P * H^T + R
        S = self.H @ self.P @ self.H.T + R
        
        # Kalman Gain K = P * H^T * inv(S)
        try:
            K = self.P @ self.H.T @ np.linalg.inv(S)
        except np.linalg.LinAlgError:
            K = self.P @ self.H.T @ np.linalg.pinv(S)

        # State update: x = x + K * y
        self.x = self.x + (K @ y)

        # Covariance update: Joseph form P = (I - KH)P(I - KH)^T + KRK^T for numerical stability
        I = np.eye(4, dtype=np.float64)
        I_KH = I - (K @ self.H)
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        # 4. Strict Kinematic Displacement & Velocity Clamping
        # Ensure position displacement cannot exceed max_velocity * dt
        dx = self.x[0] - prev_pos[0]
        dy = self.x[1] - prev_pos[1]
        step_disp = math.hypot(dx, dy)
        max_physical_disp = self.max_velocity * dt + 0.5 * meas_sigma
        if step_disp > max_physical_disp:
            disp_scale = max_physical_disp / step_disp
            self.x[0] = prev_pos[0] + dx * disp_scale
            self.x[1] = prev_pos[1] + dy * disp_scale

        speed = math.hypot(self.x[2], self.x[3])
        if speed > self.max_velocity:
            scale = self.max_velocity / speed
            self.x[2] *= scale
            self.x[3] *= scale

        return float(self.x[0]), float(self.x[1]), float(self.x[2]), float(self.x[3])

    @property
    def position(self) -> Tuple[float, float]:
        return float(self.x[0]), float(self.x[1])

    @property
    def velocity(self) -> Tuple[float, float]:
        return float(self.x[2]), float(self.x[3])

    @property
    def speed(self) -> float:
        return math.hypot(self.x[2], self.x[3])


class PositionKalmanBank:
    """Registry of 2D Position Kalman Filters for multiple tags."""

    def __init__(self, q_accel: float = 0.25, r_base: float = 1.0, max_velocity: float = 4.0):
        self.q_accel = q_accel
        self.r_base = r_base
        self.max_velocity = max_velocity
        self._filters: Dict[str, PositionKalmanFilter] = {}

    def get_filter(self, tag_id: str) -> PositionKalmanFilter:
        if tag_id not in self._filters:
            self._filters[tag_id] = PositionKalmanFilter(
                q_accel=self.q_accel,
                r_base=self.r_base,
                max_velocity=self.max_velocity,
            )
        return self._filters[tag_id]

    def update(
        self,
        tag_id: str,
        meas_x: float,
        meas_y: float,
        timestamp: Optional[float] = None,
        residual_rmse: float = 0.0,
    ) -> Tuple[float, float, float, float]:
        kf = self.get_filter(tag_id)
        return kf.update(meas_x, meas_y, timestamp=timestamp, residual_rmse=residual_rmse)

    def remove_tag(self, tag_id: str):
        if tag_id in self._filters:
            del self._filters[tag_id]
