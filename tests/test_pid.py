
import unittest
import sys
from pathlib import Path

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1] / "src")
)

from pid_controller import PIDController


class TestPIDController(unittest.TestCase):

    def test_pid_output(self):
        pid = PIDController(2.0, 0.5, 0.1)
        output = pid.compute(100, 80, 0.1)
        self.assertAlmostEqual(output, 61.0)

    def test_zero_error(self):
        pid = PIDController(2.0, 0.5, 0.1)
        output = pid.compute(100, 100, 0.1)
        self.assertEqual(output, 0.0)

    def test_invalid_dt(self):
        pid = PIDController(2.0, 0.5, 0.1)

        with self.assertRaises(ValueError):
            pid.compute(100, 80, 0)

    def test_anti_windup_upper_limit(self):
        pid = PIDController(0.0, 1.0, 0.0, integral_limit=5.0)

        for _ in range(10):
            pid.compute(100, 0, 1.0)

        self.assertEqual(pid.integral, 5.0)

    def test_anti_windup_lower_limit(self):
        pid = PIDController(0.0, 1.0, 0.0, integral_limit=5.0)

        for _ in range(10):
            pid.compute(0, 100, 1.0)

        self.assertEqual(pid.integral, -5.0)


if __name__ == "__main__":
    unittest.main()
