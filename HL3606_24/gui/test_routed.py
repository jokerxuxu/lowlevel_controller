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

    def test_initial_pose(self):
        q = {"I_MCP":12,"I_PIP":15,"I_DIP":6}
        out=run(q,seconds=.001,initial=q)
        self.assertFalse(any(out["target_takeup_mm"].values()))
        self.assertAlmostEqual(out["simulated_deg"]["I_MCP"],12,delta=1)

    def test_trial_interval(self):
        from index_travel import compare, interval_input
        trial = dict(reference_pos=1852,end_pos=1500,takeup_mm=1.3)
        self.assertAlmostEqual(interval_input(1676,trial),.65)
        for p in (1499,1853):
            with self.assertRaises(ValueError):
                interval_input(p,trial)
        def run_point(p,mm=None):
            return compare(self.sim,1852,-8,(0,0,0,0),(p,mm,()),trial=trial)
        middle = run_point(1676)
        self.assertIsNone(middle[4])
        self.assertEqual(middle[-1],.65)
        self.assertEqual(run_point(1676,.7)[-1],.7)
        end = run_point(1500)
        self.assertAlmostEqual(end[13],-2.40758,places=5)
        self.assertEqual(end[4],1.3)
        self.assertAlmostEqual(end[5],1.23,places=2)

    def test_index_only_travel(self):
        from index_travel import compare, parse_samples
        zero, pull, release, measured = parse_samples("1850\n1800\n1900\n1800 0.4 0 5 0 0")
        def result(point):
            return compare(self.sim,1850,-8,(0,0,0,0),point)
        self.assertEqual(result(zero)[5],0)
        row = result(pull)
        self.assertAlmostEqual(row[3],.6135923)
        self.assertIsNone(row[4])
        self.assertTrue(0 < row[5] < row[3])
        self.assertEqual(np.flatnonzero(self.sim.data.ctrl).tolist(),[4])
        self.assertEqual(result(release)[5],0)
        actual = result(measured)
        self.assertLess(actual[5],row[5])
        self.assertAlmostEqual(actual[11],self.c.finger_mm("I",0,5,0,0)["T5"])
        self.assertAlmostEqual(actual[13],-.4*4096/(50*2*np.pi))
        self.assertEqual(result(pull),row)
        for invalid in ("-1","4096","1850 nan","1800 1 2"):
            with self.assertRaises(ValueError):
                parse_samples(invalid)
