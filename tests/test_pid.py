import os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "ros2_ws", "src", "robot_control"))
from pid import PID


class TestPID(unittest.TestCase):
    def test_proporsional(self):
        self.assertAlmostEqual(PID(2, 0, 0, 100).update(10, 4, 0.1), 12)

    def test_saturasi(self):
        self.assertEqual(PID(100, 0, 0, 80).update(10, 0, 0.1), 80)
        self.assertEqual(PID(100, 0, 0, 80).update(-10, 0, 0.1), -80)

    def test_dt_tidak_valid(self):
        with self.assertRaises(ValueError):
            PID(1, 0, 0, 1).update(1, 0, 0)

    def test_anti_windup(self):
        pid = PID(1, 1, 0, 5)
        for _ in range(100):
            pid.update(100, 0, 0.1)
        self.assertEqual(pid.integral, 0.0)


if __name__ == "__main__":
    unittest.main()
