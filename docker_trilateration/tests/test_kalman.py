"""Unit tests for Stage 1 RSSI and Stage 2 Kinematic Position Kalman Filters."""
import unittest
import numpy as np
from docker_trilateration.filters.rssi_kalman import RssiKalmanFilter, RssiKalmanBank
from docker_trilateration.filters.position_kalman import PositionKalmanFilter, PositionKalmanBank


class TestKalmanFilters(unittest.TestCase):

    def test_rssi_kalman_gaussian_noise_reduction(self):
        """Verify 1D Kalman filter reduces variance of a noisy stationary RSSI signal."""
        np.random.seed(42)
        true_rssi = -65.0
        n_samples = 150
        noise = np.random.normal(0.0, 3.0, n_samples)
        raw_signals = true_rssi + noise

        kf = RssiKalmanFilter(q=0.05, r=9.0, outlier_sigma=3.0)
        filtered_signals = []

        for val in raw_signals:
            filtered_signals.append(kf.update(val))

        raw_std = float(np.std(raw_signals))
        # Exclude initial transient convergence phase
        filtered_std = float(np.std(filtered_signals[30:]))

        self.assertLess(filtered_std, raw_std * 0.5, "Kalman filter should reduce noise standard deviation by > 50%")
        self.assertAlmostEqual(float(np.mean(filtered_signals[30:])), true_rssi, delta=0.5)

    def test_rssi_kalman_multipath_spike_rejection(self):
        """Verify innovation thresholding rejects/damps sudden multipath spikes."""
        kf = RssiKalmanFilter(q=0.05, r=4.0, outlier_sigma=2.5)

        # Feed steady measurements around -60 dBm
        for _ in range(25):
            kf.update(-60.0)

        # Inject a massive +25 dBm multipath reflection spike
        spike_val = -35.0
        filtered_spike = kf.update(spike_val)

        # The filtered value should be strongly damped, not jumping immediately to -35
        self.assertLess(filtered_spike, -50.0, "Multipath spike must be damped by Kalman innovation clamp")
        self.assertGreater(kf.outlier_count, 0, "Outlier count should be incremented")

    def test_position_kalman_constant_velocity_tracking(self):
        """Verify 2D position Kalman filter tracks moving tag along a line with velocity."""
        # Simulated tag moving along x-axis from x=0 to x=10 at 1 m/s (y=5.0)
        kf = PositionKalmanFilter(q_accel=0.2, r_base=0.5, max_velocity=3.0)
        kf.initialize(0.0, 5.0, timestamp=0.0)

        dt = 0.5  # 2 Hz updates
        t = 0.0
        for step in range(1, 21):
            t += dt
            true_x = 1.0 * t  # 1 m/s
            true_y = 5.0
            noisy_x = true_x + np.random.normal(0, 0.2)
            noisy_y = true_y + np.random.normal(0, 0.2)

            est_x, est_y, vx, vy = kf.update(noisy_x, noisy_y, timestamp=t)

        self.assertAlmostEqual(est_x, 10.0, delta=0.6)
        self.assertAlmostEqual(est_y, 5.0, delta=0.5)
        self.assertAlmostEqual(vx, 1.0, delta=0.3)
        self.assertAlmostEqual(vy, 0.0, delta=0.3)

    def test_position_kalman_teleport_clamping(self):
        """Verify physical velocity clamping prevents sudden teleportation jumps."""
        max_v = 3.0
        kf = PositionKalmanFilter(q_accel=0.1, r_base=1.0, max_velocity=max_v)
        kf.initialize(0.0, 0.0, timestamp=0.0)

        # Sudden anomalous teleport reading to (100.0, 100.0) after 0.5s
        x, y, vx, vy = kf.update(100.0, 100.0, timestamp=0.5)

        speed = np.hypot(vx, vy)
        self.assertLessEqual(speed, max_v + 1e-4, "Estimated speed must not exceed maximum physical velocity")
        self.assertLess(x, 15.0, "Position must not teleport to 100m on single outlier update")


if __name__ == "__main__":
    unittest.main()
