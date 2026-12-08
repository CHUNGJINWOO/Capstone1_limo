"""접촉 판정 단위 확인(ROS 없이). 실행: python3 -s -B tests/unit/test_contact_judge.py"""
import sys
import unittest
from pathlib import Path

GZ = Path(__file__).resolve().parents[1] / 'gazebo'
sys.path.insert(0, str(GZ))
import contact_judge as J  # noqa: E402


class T(unittest.TestCase):
    def test_single_values(self):
        self.assertFalse(J.clear_ok(0.0))
        self.assertFalse(J.clear_ok(None))
        self.assertTrue(J.clear_ok(0.02))
        for bad in (float('nan'), 0.01, 0.002):
            self.assertFalse(J.clear_ok(bad), bad)

    def test_box_lists(self):
        row = lambda v: {'whole_run_min_separation_m': v}
        self.assertTrue(J.boxes_clear([row(0.02), row(0.3)]))
        for rows in ([], [row(0.0)], [row(None)], [row(0.02), row(0.0)], [{}]):
            self.assertFalse(J.boxes_clear(rows), rows)

    def test_driver_uses_judge_in_both_checks(self):
        src = (GZ / 'automap_driver.py').read_text()
        self.assertIn("d.check('obstacle_footprint_clear', contact_judge.clear_ok(separation),", src)
        self.assertIn("d.check('boxes_footprint_clear_whole_run', contact_judge.boxes_clear(final_boxes), final_boxes)", src)
        self.assertNotIn('or 9) > 0.01', src)
        self.assertNotIn('separation is None or separation', src)


if __name__ == '__main__':
    unittest.main(verbosity=2)
