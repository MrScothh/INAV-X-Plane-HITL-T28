"""The X-Plane proxy's own tests; tests/test_core.py is the core's, the same in the RealFlight repository."""
import argparse
import unittest

from inavsim import simframe as sf


class StandingStill(unittest.TestCase):
    def test_plugin_frame_standing_still(self):
        from inavsim.backends.xplane import standing_still
        f = sf.SimFrame(flags=sf.ENABLE | sf.HAS_NEW_GPS_DATA)
        f.roll_dd, f.gyro_dps, f.acc_mg = 0, [-77.0, 4.0, 1.0], [10.0, 20.0, 1300.0]
        f = standing_still(f)
        self.assertEqual((f.gyro_dps, f.flags & sf.HAS_NEW_GPS_DATA), ([0.0, 0.0, 0.0], 0))
        for a, b in zip(f.acc_mg, (0.0, 0.0, 1000.0)):
            self.assertAlmostEqual(a, b, 6)


class ProxyOptions(unittest.TestCase):
    def test_faults_without_a_plan(self):
        from inavsim import faults
        from inavsim.backends.xplane import check_options
        o = argparse.Namespace(sitl=None, sitl_port=5770, plugin_port=5760, tcp=None)
        check_options(o, None, faults.parse(["gps_lost@60"]))           # a manual flight with a fault: fine
        with self.assertRaises(SystemExit):
            check_options(o, None, faults.parse(["failsafe@20"]))      # failsafe acts on a plan's sticks
        with self.assertRaises(SystemExit):
            check_options(argparse.Namespace(sitl=None, sitl_port=5770, plugin_port=5760, tcp="127.0.0.1:5760"),
                          None, [])


if __name__ == "__main__":
    unittest.main()
