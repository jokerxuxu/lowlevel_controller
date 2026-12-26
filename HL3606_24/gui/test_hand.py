import unittest
import numpy as np
from hand_pose import Hand, CHAINS


class PoseTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = Hand()

    def test_rest(self):
        m = self.m
        self.assertEqual(m.faces.shape, (99990, 3))
        np.testing.assert_allclose(m.pose({k: (0,0,0,0) for k in CHAINS})[0], m.xyz, atol=1e-5)

    def test_independence(self):
        m = self.m
        for k, (_, bones, _) in CHAINS.items():
            x = m.pose({k: (0,0,35,0) if k == 'T' else (0,0,0,35)})[0]
            fixed = np.isin(m.parts, list(bones[:2])+[1,2])
            np.testing.assert_allclose(x[fixed], m.xyz[fixed], atol=1e-5)
            tip = m.indices[bones[2]]
            self.assertGreater(np.linalg.norm(x[tip]-m.xyz[tip]), 1.)

    def test_flexion(self):
        m = self.m
        x = m.pose({'I': (0,35,20,10)})[0]
        for part in (16,15,17):
            idx = m.indices[part]
            self.assertGreater(x[idx,1].mean(), m.xyz[idx,1].mean())
            for points in (x, m.xyz):
                self.assertTrue(np.isfinite(points).all())
            np.testing.assert_allclose(np.linalg.norm(x[idx]-x[idx[0]], axis=1),
                                       np.linalg.norm(m.xyz[idx]-m.xyz[idx[0]], axis=1), atol=3e-5)
