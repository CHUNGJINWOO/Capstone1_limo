"""Offline check of the stale-TF rule used by the depth filter (numpy-only module, no ROS)."""
import sys, unittest
sys.path.insert(0, __file__.rsplit('/tests/', 1)[0] + '/src/limo_depth_obstacles')
from limo_depth_obstacles.filtering import tf_stale


class TfPolicy(unittest.TestCase):
    def test_static_tf_never_stale(self): self.assertFalse(tf_stale(1000.0, 0.0, 2.0))
    def test_fresh_tf_ok(self): self.assertFalse(tf_stale(1000.0, 999.5, 2.0))
    def test_old_tf_stale(self): self.assertTrue(tf_stale(1000.0, 990.0, 2.0))
    def test_future_tf_stale(self): self.assertTrue(tf_stale(1000.0, 1010.0, 2.0))
    def test_nan_is_stale(self): self.assertTrue(tf_stale(float('nan'), 5.0, 2.0))


if __name__ == '__main__':
    unittest.main(verbosity=2)
