import unittest
from unittest.mock import Mock
from joint_controller import JointController
from joint_controller import HERE
import finger_calibration as fc


class FingerCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.c = JointController(HERE/"routed_profile.json")
        self.q = dict(I_MCP_sway=0, I_MCP=30, I_PIP=0, I_DIP=0)
        self.rows = [[sid, "5", "1000", "2048", "3000", "500"]
                     for sid in ("07", "21", "04", "19", "02")]
        self.ids = fc.ids_for(self.rows)
        self.profile = dict(finger="I", rows=self.rows,
                            verified_sha256=self.c.digest, id21_checked=True)

    def plan(self):
        return fc.targets(self.c, "I", self.q, self.profile)

    def test_signed_radii_and_limits(self):
        self.rows[0][1] = "-5"
        counts = self.plan()
        self.assertEqual(counts, {"7":1755,"21":2364,"4":1613,"19":2475,"2":1687})
        current = dict.fromkeys(self.ids, 2048)
        fc.check_motion(self.rows, current, counts)
        current["4"] = 2500
        with self.assertRaises(ValueError):
            fc.check_motion(self.rows, current, counts)
        self.rows[2][2] = "1800"
        with self.assertRaises(ValueError):
            self.plan()

    def test_lockouts(self):
        for key in ("verified_sha256", "id21_checked"):
            saved = self.profile.pop(key)
            with self.assertRaises(ValueError):
                self.plan()
            self.profile[key] = saved
        self.rows[0][0] = "21"
        with self.assertRaises(ValueError):
            fc.ids_for(self.rows)

    def test_coupled_motion_without_joint_bindings(self):
        baseline = self.plan()
        self.q["I_PIP"] = 15
        changed = self.plan()
        self.assertEqual({i for i in baseline if changed[i] != baseline[i]}, {"19", "2"})
        self.assertEqual(set(changed), set(self.ids))

    def test_feedback_gate(self):
        gui = Mock(feedback_data={})
        success, error = Mock(), Mock()
        def run(commands, done, reply):
            self.assertEqual(commands, ["read "+sid for sid in self.ids])
            for cmd in commands:
                reply(cmd, True)
            done(True, "")
            return True
        gui.run = run
        for sid in self.ids:
            gui.feedback_data[int(sid)] = dict(position="2048", moving="00", alarm="00", status="00")
        for field in ("alarm","status","moving","speed"):
            gui.feedback_data[21][field] = "01"
            fc.read_five(gui, self.rows, success, error)
            success.assert_not_called()
            gui.feedback_data[21][field] = "00"
        self.assertEqual(error.call_count, 4)
        fc.read_five(gui, self.rows, success, error)
        success.assert_called_once_with(dict.fromkeys(self.ids,2048))

    def test_natural_reference_and_travel(self):
        self.profile["natural_deg"] = [1, 12, 15, 6]
        self.profile["travel"] = {sid:[1848,4,2348,3] for sid in self.ids}
        self.q = fc.reference("I", self.profile)
        self.assertEqual(self.plan(),dict.fromkeys(self.ids,2048))
        self.q["I_MCP"] += 5
        delta = fc.relative_mm(self.c,"I",self.q,self.profile)
        self.assertGreater(delta["I_T4"],0)
        self.assertLess(delta["I_T5"],0)
        for i, sid in enumerate(self.ids,1):
            mm = delta[f"I_T{i}"]
            self.assertEqual(self.plan()[sid],2048+round(mm*(-50 if mm>0 else -100)))
        self.profile["travel"]["19"][1]=0.001
        with self.assertRaisesRegex(ValueError,"超出实测"):
            self.plan()

    def test_bad_calibration_never_falls_back(self):
        for sample in ([2048,1,2200,1],[2150,1,2200,1],[1900,0,2300,1],
                       [1900,1,3200,1],[1900,1,2300,"nan"],["",1,2200,1]):
            self.profile["travel"] = {sid:sample for sid in self.ids}
            with self.assertRaises(ValueError):
                self.plan()
        self.profile["travel"] = {}
        with self.assertRaises(ValueError):
            self.plan()
        self.profile["natural_deg"] = [0,float("nan"),0,0]
        with self.assertRaises(ValueError):
            self.plan()


class TestJointController(unittest.TestCase):
    def setUp(self):
        self.c = JointController()
        self.q = dict(I_MCP_sway=0, I_MCP=0, I_PIP=30, I_DIP=0)
        self.gui = Mock(joint_mapping={})
        for i, name in enumerate((t for t in self.c.tendons if t.startswith("I_")), 1):
            self.gui.joint_mapping[str(i)] = ["", "", 0, name]
            self.c.config["motors"].append(dict(
                id=i, binding=name, counts=[1000, 2048, 3000],
                signed_mm_per_rad={name: 5}, tolerance_mm=0.005))

    def test_geometry(self):
        delta = self.c.takeup(self.q)
        self.assertEqual(delta["I_T3"], 0)
        self.assertAlmostEqual(delta["I_T4"], 2.58797, places=4)
        self.assertAlmostEqual(delta["I_T5"], -1.75948, places=4)
        self.assertFalse(any(self.c.takeup({}).values()))
        for angle in (100, float("nan")):
            with self.assertRaises(ValueError):
                self.c.takeup({"I_DIP": angle})

    def test_coupling(self):
        for f in "IMRL":
            for i in (1, 2, 3):
                q = [0]*4
                q[i] = 10
                mm = self.c.finger_mm(f, *q)
                self.assertGreater(mm["T4"], 0)
                self.assertLess(mm["T5"], 0)
                if i > 1:
                    self.assertEqual([mm[t] for t in ("T1", "T2", "T3")], [0]*3)

    def test_dispatch(self):
        with self.assertRaises(ValueError):
            self.c.move(self.q, self.gui, None)
        self.gui.restore_pose.assert_not_called()
        self.c.config["verified_sha256"] = self.c.digest
        self.c.move(self.q, self.gui, None)
        args, kwargs = self.gui.restore_pose.call_args
        self.assertTrue(kwargs["sync"])
        self.assertEqual(len(args[0]), 5)
        self.assertEqual(args[0]["4"], 2385)

    def test_interlocks(self):
        self.c.config["verified_sha256"] = self.c.digest
        motors = self.c.config["motors"]
        for change in ({"counts": [1000, 2048, 2050]}, {"binding": "wrong"},
                       {"tolerance_mm": 0}, {"signed_mm_per_rad": {}}):
            original = motors[3]
            motors[3] = dict(original, **change)
            with self.assertRaises(ValueError):
                self.c.move(self.q, self.gui, None)
            motors[3] = original
        self.gui.restore_pose.assert_not_called()
