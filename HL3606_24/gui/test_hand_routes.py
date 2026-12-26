import json
import unittest
import numpy as np
from joint_controller import JointController, HERE
from hand_pose import Hand, CHAINS
from hand_sim import HandSim


class RouteTests(unittest.TestCase):
    def test_anchors_and_pose(self):
        mesh = Hand()
        c = JointController()
        cfg = json.loads((HERE/'hand_routes.json').read_text())
        q = (8, 35, 55, 23)
        xyz = mesh.pose({f:q for f in 'IMRL'})[0]
        paths = c.route_points(dict(zip(c.joints, q*4)))
        for f in 'IMRL':
            for i, pos in enumerate(cfg[f]['candidate_anchors_mm']):
                part = CHAINS[f][1][0 if i < 3 else 2]
                ids = mesh.indices[part]
                dist = np.linalg.norm(mesh.xyz[ids]-pos,axis=1)
                self.assertLess(dist.min(), .001)
                np.testing.assert_allclose(paths[f'{f}_T{i+1}'][-1], xyz[ids[dist.argmin()]],atol=.001)

    def test_lengths(self):
        c = JointController()
        rng = np.random.default_rng(2)
        for _ in range(100):
            paths = c.route_points({n:rng.uniform(-12,12) if n.endswith('sway')
                                    else rng.uniform(-20,95) for n in c.joints})
            lens = [np.linalg.norm(np.diff(p,axis=0),axis=1).sum() for p in paths.values()]
            np.testing.assert_allclose(lens,c.data.ten_length*1000,atol=.003)

    def test_rollout(self):
        sim = HandSim()
        self.assertEqual((sim.model.nq,sim.model.nu), (16,20))
        for _ in range(50):
            obs = sim.step([0,20,30,15]*4)
            self.assertTrue(np.isfinite(obs['q_deg']).all())
            self.assertTrue(((obs['tension_N']>=0)&(obs['tension_N']<=5)).all())
        self.assertGreater(obs['q_deg'][1], 1)
        self.assertAlmostEqual(sim.data.time,1)
        np.testing.assert_allclose(sim.reset()['q_deg'],0)
