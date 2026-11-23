"""Unit tests for Log-Distance Path Loss model."""
import unittest
import numpy as np
from docker_trilateration.models.path_loss import rssi_to_distance, distance_to_rssi, LogDistancePathLoss


class TestPathLoss(unittest.TestCase):

    def setUp(self):
        self.ref_rssi = -58.0
        self.n = 2.5
        self.model = LogDistancePathLoss(ref_rssi_1m=self.ref_rssi, path_loss_n=self.n)

    def test_one_meter_calibration(self):
        """At 1 meter, RSSI must equal ref_rssi_1m exactly."""
        dist = rssi_to_distance(self.ref_rssi, ref_rssi_1m=self.ref_rssi, path_loss_n=self.n)
        self.assertAlmostEqual(dist, 1.0, places=4)

        rssi_back = distance_to_rssi(1.0, ref_rssi_1m=self.ref_rssi, path_loss_n=self.n)
        self.assertAlmostEqual(rssi_back, self.ref_rssi, places=4)

    def test_distance_scaling(self):
        """At 10 meters, RSSI decreases by 10 * n = 25 dBm."""
        dist_10m = 10.0
        expected_rssi = self.ref_rssi - 10.0 * self.n * np.log10(10.0)  # -58 - 25 = -83 dBm
        calculated_rssi = distance_to_rssi(dist_10m, ref_rssi_1m=self.ref_rssi, path_loss_n=self.n)
        self.assertAlmostEqual(calculated_rssi, expected_rssi, places=4)

        recalc_dist = rssi_to_distance(expected_rssi, ref_rssi_1m=self.ref_rssi, path_loss_n=self.n)
        self.assertAlmostEqual(recalc_dist, 10.0, places=3)

    def test_clamping_boundaries(self):
        """Extreme values must be safely clamped."""
        # Extremely strong RSSI (e.g. +10 dBm)
        d_close = rssi_to_distance(10.0, ref_rssi_1m=-58.0, path_loss_n=2.5, min_dist=0.05)
        self.assertEqual(d_close, 0.05)

        # Extremely weak RSSI (e.g. -150 dBm)
        d_far = rssi_to_distance(-150.0, ref_rssi_1m=-58.0, path_loss_n=2.5, max_dist=100.0)
        self.assertEqual(d_far, 100.0)

    def test_array_vectorization(self):
        """Model supports vectorized numpy arrays."""
        rssi_array = np.array([-58.0, -83.0])
        dists = self.model.to_distance(rssi_array)
        self.assertEqual(len(dists), 2)
        self.assertAlmostEqual(dists[0], 1.0, places=3)
        self.assertAlmostEqual(dists[1], 10.0, places=2)


if __name__ == "__main__":
    unittest.main()
