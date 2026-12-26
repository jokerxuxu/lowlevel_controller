import unittest
import numpy as np
from hand_sim import HandSim
from routed_control import run


class RoutedTests(unittest.TestCase):
    def setUp(self):
        self.sim = HandSim.routed()
        self.c = self.sim.controller

    def test_order_and_guard(self):
        m = self.sim.model
        self.assertEqual((m.nq,m.ntendon,m.nu),(20,24,24))
        self.assertEqual([m.actuator(i).name for i in range(m.nu)], self.c.tendons)
        self.assertTrue(np.all(m.actuator_gear[:,0]==-1))
        with self.assertRaises(ValueError):
            self.c.positions({'I_MCP':5}, {})
        with self.assertRaises(ValueError):
            self.sim.step_angles({'I_MCP': 180})
        with self.assertRaises(ValueError):
            self.sim.step_tension([-1]*24)

    def test_moment_arms(self):
        for f in 'IMRL':
            for j in ('MCP','PIP','DIP'):
                r = self.c.takeup({f+'_'+j: 25})
                self.assertGreater(r[f+'_T4'],0)
                self.assertLess(r[f+'_T5'],0)
                self.assertTrue(all(abs(x)<1e-7 for n,x in r.items() if n[0]!=f))
        self.assertFalse(any(self.c.takeup({}).values()))

    def test_tension_response(self):
        for t,sign in [(3,1),(4,-1)]:
            self.sim.reset()
            force=np.zeros(24)
            force[t]=1.
            obs=self.sim.step_tension(force,1)
            self.assertGreater(sign*obs['ddq_rad_s2'][2],0)
            self.assertGreater(sign*obs['q_deg'][2],0)

    def test_takeup(self):
        angles={'M_MCP':10,'T_IP':10}
        expected=self.sim.step_angles(angles)['q_deg']
        self.sim.reset()
        obs=self.sim.step_takeup(list(self.c.takeup(angles).values()))
        np.testing.assert_allclose(expected,obs['q_deg'])
        with self.assertRaises(ValueError):
            self.sim.step_takeup([0]*23)

    def test_motion(self):
        out=run({'I_MCP':20,'I_PIP':30,'I_DIP':15,'T_IP':10})
        self.assertAlmostEqual(out['time_s'],1)
        self.assertGreater(out['simulated_deg']['I_MCP'],1.)
        self.assertTrue(all(0<=v<=5 for v in out['tension_N'].values()))
        self.assertTrue(all(np.isfinite(v) for v in out['simulated_deg'].values()))
