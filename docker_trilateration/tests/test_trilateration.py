"""Comprehensive test suite for Trilateration Algorithms, Kalman Filtering, and Robust Loss."""
import math
import unittest
import numpy as np

from docker_trilateration.config.settings import AnchorConfig
from docker_trilateration.models.path_loss import distance_to_rssi, rssi_to_distance
from docker_trilateration.filters.rssi_kalman import RssiKalmanFilter
from docker_trilateration.filters.position_kalman import PositionKalmanFilter
from docker_trilateration.solvers.confidence import calculate_gdop, calculate_residuals, calculate_confidence
from docker_trilateration.solvers.trilateration import (
    solve_linear_trilateration,
    solve_nls_trilateration,
    solve_trilateration,
    solve_two_anchor_trilateration,
    SCIPY_AVAILABLE,
)


class TestTrilaterationSuite(unittest.TestCase):

    def setUp(self):
        # 3 Anchor triangular layout
        # Anchor 1: (0, 0)
        # Anchor 2: (10, 0)
        # Anchor 3: (5, 8.66) [Equilateral triangle side 10m]
        self.anchors_config = {
            "anchor_1": AnchorConfig(anchor_id="anchor_1", x=0.0, y=0.0, ref_rssi_1m=-58.0, path_loss_n=2.5),
            "anchor_2": AnchorConfig(anchor_id="anchor_2", x=10.0, y=0.0, ref_rssi_1m=-58.0, path_loss_n=2.5),
            "anchor_3": AnchorConfig(anchor_id="anchor_3", x=5.0, y=8.66, ref_rssi_1m=-58.0, path_loss_n=2.5),
        }
        self.anchor_coords = [(0.0, 0.0), (10.0, 0.0), (5.0, 8.66)]
        self.ground_truth = (4.0, 3.5)

    def _generate_distances(self, true_x: float, true_y: float) -> list[float]:
        distances = []
        for ax, ay in self.anchor_coords:
            d = math.hypot(true_x - ax, true_y - ay)
            distances.append(d)
        return distances

    def test_exact_geometry_linear_solver(self):
        """Closed-form linear solver reconstructs ground truth with zero noise."""
        distances = self._generate_distances(*self.ground_truth)
        x_est, y_est = solve_linear_trilateration(self.anchor_coords, distances)
        
        self.assertAlmostEqual(x_est, self.ground_truth[0], places=3)
        self.assertAlmostEqual(y_est, self.ground_truth[1], places=3)

    def test_exact_geometry_nls_huber_solver(self):
        """NLS Huber solver reconstructs ground truth with zero noise."""
        distances = self._generate_distances(*self.ground_truth)
        x_est, y_est, solver_name = solve_nls_trilateration(
            self.anchor_coords, distances, solver="least_squares_huber"
        )
        
        self.assertAlmostEqual(x_est, self.ground_truth[0], places=3)
        self.assertAlmostEqual(y_est, self.ground_truth[1], places=3)
        self.assertTrue("huber" in solver_name)

    def test_noisy_rssi_and_kalman_trilateration(self):
        """Simulate realistic noisy RSSI across 3 anchors and verify filtered accuracy."""
        np.random.seed(123)
        true_x, true_y = self.ground_truth
        distances = self._generate_distances(true_x, true_y)

        # Theoretical RSSI at ground truth
        theoretical_rssi = {
            "anchor_1": distance_to_rssi(distances[0], ref_rssi_1m=-58.0, path_loss_n=2.5),
            "anchor_2": distance_to_rssi(distances[1], ref_rssi_1m=-58.0, path_loss_n=2.5),
            "anchor_3": distance_to_rssi(distances[2], ref_rssi_1m=-58.0, path_loss_n=2.5),
        }

        # Initialize Kalman filters for each anchor
        kalman_filters = {
            aid: RssiKalmanFilter(q=0.1, r=4.0, outlier_sigma=3.0)
            for aid in self.anchors_config
        }

        # Simulate 20 time steps with Gaussian channel noise sigma = 2.0 dBm
        last_filtered_rssi = {}
        for step in range(20):
            step_raw = {}
            for aid, base_rssi in theoretical_rssi.items():
                noise = np.random.normal(0.0, 2.0)
                noisy_rssi = float(base_rssi + noise)
                step_raw[aid] = noisy_rssi
                last_filtered_rssi[aid] = kalman_filters[aid].update(noisy_rssi)

        # Solve trilateration using filtered RSSI
        result = solve_trilateration(
            tag_id="tag_test_01",
            raw_rssi=step_raw,
            filtered_rssi=last_filtered_rssi,
            anchors_config=self.anchors_config,
            solver="least_squares_huber",
        )

        error_m = math.hypot(result.x - true_x, result.y - true_y)
        self.assertLess(error_m, 0.75, f"Filtered localization error {error_m:.2f}m should be sub-meter (< 0.75m)")
        self.assertGreater(result.confidence, 0.5, "Confidence score should be high for good geometry")
        self.assertLess(result.rmse_residual, 1.0, "Residual RMSE should be low")

    def test_multipath_outlier_rejection_huber_vs_linear(self):
        """Simulate a severe multipath reflection spike on an overdetermined anchor network (M=4).
        
        Verify that Non-linear Least Squares with Huber loss significantly outperforms
        the standard closed-form linear algebraic solver.
        """
        anchors_4 = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
        true_x, true_y = 4.0, 3.0
        clean_distances = [math.hypot(true_x - px, true_y - py) for px, py in anchors_4]

        # Anchor 4 suffers an 8-meter multipath reflection error
        corrupted_distances = [
            clean_distances[0],
            clean_distances[1],
            clean_distances[2],
            clean_distances[3] + 8.0,  # Multipath reflection outlier
        ]

        # 1. Closed-form Linear solver
        lin_x, lin_y = solve_linear_trilateration(anchors_4, corrupted_distances)
        lin_err = math.hypot(lin_x - true_x, lin_y - true_y)

        # 2. Robust Huber NLS solver
        huber_x, huber_y, _ = solve_nls_trilateration(
            anchors_4,
            corrupted_distances,
            solver="least_squares_huber",
            huber_delta=1.0,
            initial_guess=(5.0, 5.0),
        )
        huber_err = math.hypot(huber_x - true_x, huber_y - true_y)

        # The robust Huber M-estimator should reject the outlier and achieve significantly lower error
        self.assertLess(
            huber_err,
            lin_err * 0.3,
            f"Huber error ({huber_err:.2f}m) must be > 3x lower than linear solver error ({lin_err:.2f}m)",
        )

    def test_three_anchor_stage1_kalman_outlier_suppression(self):
        """Verify that Stage 1 RSSI Kalman filtering dampens a multipath spike on 3-anchor setups."""
        true_x, true_y = self.ground_truth
        clean_dists = self._generate_distances(true_x, true_y)
        clean_rssi = {
            aid: distance_to_rssi(clean_dists[i], ref_rssi_1m=-58.0, path_loss_n=2.5)
            for i, aid in enumerate(self.anchors_config)
        }

        # Initialize Kalman bank
        kf_bank = {aid: RssiKalmanFilter(q=0.1, r=4.0, outlier_sigma=2.5) for aid in self.anchors_config}
        for _ in range(10):
            for aid, rssi in clean_rssi.items():
                kf_bank[aid].update(rssi)

        # Sudden massive +18 dBm multipath reflection spike on anchor 3
        corrupted_raw = dict(clean_rssi)
        corrupted_raw["anchor_3"] += 18.0

        # Filtered readings
        filtered = {aid: kf_bank[aid].update(corrupted_raw[aid]) for aid in self.anchors_config}

        # Trilateration with raw vs filtered
        raw_res = solve_trilateration(
            tag_id="tag_raw",
            raw_rssi=corrupted_raw,
            filtered_rssi=corrupted_raw,
            anchors_config=self.anchors_config,
            solver="least_squares_huber",
        )
        filtered_res = solve_trilateration(
            tag_id="tag_filtered",
            raw_rssi=corrupted_raw,
            filtered_rssi=filtered,
            anchors_config=self.anchors_config,
            solver="least_squares_huber",
        )

        raw_err = math.hypot(raw_res.x - true_x, raw_res.y - true_y)
        filtered_err = math.hypot(filtered_res.x - true_x, filtered_res.y - true_y)

        self.assertLess(filtered_err, raw_err * 0.5, "Stage 1 Kalman filtering must reduce outlier error by > 50%")

    def test_four_anchors_overdetermined_system(self):
        """Test with 4 anchors (overdetermined system M=4)."""
        four_anchors_config = dict(self.anchors_config)
        four_anchors_config["anchor_4"] = AnchorConfig(
            anchor_id="anchor_4", x=10.0, y=8.66, ref_rssi_1m=-58.0, path_loss_n=2.5
        )

        true_x, true_y = 5.0, 4.0
        pts = [(cfg.x, cfg.y) for cfg in four_anchors_config.values()]
        dists = [math.hypot(true_x - px, true_y - py) for px, py in pts]

        rssi_dict = {
            aid: distance_to_rssi(dists[i], ref_rssi_1m=-58.0, path_loss_n=2.5)
            for i, aid in enumerate(four_anchors_config)
        }

        res = solve_trilateration(
            tag_id="tag_4anchors",
            raw_rssi=rssi_dict,
            filtered_rssi=rssi_dict,
            anchors_config=four_anchors_config,
            solver="least_squares_huber",
        )

        self.assertAlmostEqual(res.x, true_x, places=2)
        self.assertAlmostEqual(res.y, true_y, places=2)
        self.assertEqual(len(res.residuals), 4)

    def test_collinear_geometry_high_gdop(self):
        """Verify that degenerate collinear anchor geometry yields high GDOP and low confidence."""
        collinear_anchors = [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)]
        point = (5.0, 5.0)

        gdop = calculate_gdop(point, collinear_anchors)
        conf = calculate_confidence(rmse=1.0, gdop=gdop)

        # Collinear layout produces degenerate 2D geometry
        self.assertGreater(gdop, 5.0, f"Collinear geometry must have poor GDOP, got {gdop}")
        self.assertLess(conf, 0.35, f"Confidence should be low for poor GDOP, got {conf}")

    def test_two_anchor_baseline_solver(self):
        """Two anchors 2 m apart, tag 1 m from each -> unique on-baseline midpoint."""
        x_est, y_est = solve_two_anchor_trilateration([(0.0, 0.0), (2.0, 0.0)], [1.0, 1.0])
        self.assertAlmostEqual(x_est, 1.0, places=6)
        self.assertAlmostEqual(y_est, 0.0, places=6)

    def test_two_anchor_off_baseline_mirror_resolution(self):
        """Off-baseline ranges are mirror-ambiguous; the solver must return y >= 0."""
        # Tag at (1.0, 0.5): distances to (0,0) and (2,0) are equal.
        expected = math.hypot(1.0, 0.5)
        x_est, y_est = solve_two_anchor_trilateration(
            [(0.0, 0.0), (2.0, 0.0)], [expected, expected]
        )
        self.assertAlmostEqual(x_est, 1.0, places=6)
        self.assertAlmostEqual(y_est, 0.5, places=6)

    def test_two_anchor_pipeline_configuration(self):
        """solve_trilateration accepts 2 anchors and reports the two-anchor solver.

        Mirrors the live deployment: anchor_1 at (0,0), anchor_2 at (2,0), tag
        1 m from each. Feed RSSI equal to each anchor's ref_rssi_1m so the
        path-loss model yields exactly 1.0 m.
        """
        two_anchor_config = {
            "anchor_1": AnchorConfig(anchor_id="anchor_1", x=0.0, y=0.0, ref_rssi_1m=-76.0, path_loss_n=2.5),
            "anchor_2": AnchorConfig(anchor_id="anchor_2", x=2.0, y=0.0, ref_rssi_1m=-77.0, path_loss_n=2.5),
        }
        rssi = {"anchor_1": -76.0, "anchor_2": -77.0}

        res = solve_trilateration(
            tag_id="tag_two_anchor",
            raw_rssi=rssi,
            filtered_rssi=rssi,
            anchors_config=two_anchor_config,
            solver="least_squares_huber",
        )

        self.assertEqual(res.solver_used, "two_anchor_intersection")
        self.assertAlmostEqual(res.x, 1.0, places=3)
        self.assertAlmostEqual(res.y, 0.0, places=3)
        self.assertAlmostEqual(res.estimated_distances["anchor_1"], 1.0, places=6)
        self.assertAlmostEqual(res.estimated_distances["anchor_2"], 1.0, places=6)
        # Collinear anchors are a degenerate 2D geometry, so confidence is low.
        self.assertGreater(res.gdop, 5.0)
        self.assertLess(res.confidence, 0.5)

    def test_two_anchor_requires_two(self):
        """A single anchor must still be rejected."""
        one_anchor = {
            "anchor_1": AnchorConfig(anchor_id="anchor_1", x=0.0, y=0.0, ref_rssi_1m=-76.0, path_loss_n=2.5),
        }
        with self.assertRaises(ValueError):
            solve_trilateration(
                tag_id="tag_one_anchor",
                raw_rssi={"anchor_1": -76.0},
                filtered_rssi={"anchor_1": -76.0},
                anchors_config=one_anchor,
            )

    def test_full_two_stage_pipeline_teleport_prevention(self):
        """Verify full two-stage pipeline eliminates teleportation jumps while maintaining tracking."""
        pos_kf = PositionKalmanFilter(q_accel=0.2, r_base=1.0, max_velocity=3.5)
        pos_kf.initialize(2.0, 2.0, timestamp=0.0)

        # 5 seconds of stationary tag at (2.0, 2.0)
        t = 0.0
        for _ in range(5):
            t += 1.0
            pos_kf.update(2.0, 2.0, timestamp=t, residual_rmse=0.2)

        # In step 6, a rogue multipath packet causes raw trilateration to spike to (40.0, 40.0)
        t += 1.0
        smooth_x, smooth_y, vx, vy = pos_kf.update(40.0, 40.0, timestamp=t, residual_rmse=8.5)

        # Check that the position didn't teleport to 40, 40
        self.assertLess(smooth_x, 6.0, "PositionKalmanFilter must suppress teleport jump")
        self.assertLess(smooth_y, 6.0, "PositionKalmanFilter must suppress teleport jump")
        self.assertLessEqual(math.hypot(vx, vy), 3.51, "Velocity must be bounded by max_velocity")


if __name__ == "__main__":
    unittest.main()
