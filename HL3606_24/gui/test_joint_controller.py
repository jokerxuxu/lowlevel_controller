import unittest
from unittest.mock import Mock
from joint_controller import JointController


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
