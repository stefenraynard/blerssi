"""Root test entrypoint forwarding to docker_trilateration.tests.test_trilateration."""
import os
import sys
from pathlib import Path

# Add workspace and docker_trilateration to Python path
ROOT_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR))
sys.path.insert(0, str(ROOT_DIR / "docker_trilateration"))

from docker_trilateration.tests.test_trilateration import TestTrilaterationSuite
from docker_trilateration.tests.test_kalman import TestKalmanFilters
from docker_trilateration.tests.test_path_loss import TestPathLoss
from docker_trilateration.tests.test_aggregator import TestAggregatorAndPipeline
import unittest

if __name__ == "__main__":
    unittest.main()
