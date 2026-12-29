"""Absolute joint targets (deg) -> take-up (mm) -> absolute servo counts."""
import hashlib
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent


class JointController:
    def __init__(self, profile=HERE / "joint_profile.json"):
        import mujoco
        self.mj = mujoco
        profile = Path(profile)
        self.config = json.loads(profile.read_text(encoding="utf8"))
        xml = (profile.parent / self.config["model"]).read_bytes()
        self.digest = hashlib.sha256(xml).hexdigest()
        self.model = m = mujoco.MjModel.from_xml_path(str(profile.parent / self.config["model"]))
        self.data = mujoco.MjData(m)
        self.joints = [m.joint(i).name for i in range(m.njnt)]
        self.tendons = [m.tendon(i).name for i in range(m.ntendon)]
        if not m.ntendon or any(t != mujoco.mjtJoint.mjJNT_HINGE for t in m.jnt_type):
            raise ValueError("模型需要铰链关节和肌腱")
        self.routed = self.config.get("simulation_only", False)
        self.reference = self._length({})

    def _length(self, angles):
        m, d = self.model, self.data
        d.qpos[:] = m.qpos0
        for name, angle in angles.items():
            i = self.joints.index(name)
            q = math.radians(float(angle) * (1 if self.routed or name.endswith("_sway") else -1))
            lo, hi = m.jnt_range[i]
            if not math.isfinite(q) or not m.jnt_limited[i] or not lo <= q <= hi:
                raise ValueError(f"{name} 角度超限或缺少限位")
            d.qpos[i] = q
        self.mj.mj_fwdPosition(m, d)
        return d.ten_length * 1000

    def takeup(self, angles):
        delta = self.reference - self._length(angles)
        if not all(map(math.isfinite, delta)):
            raise ValueError("无效腱长")
        return dict(zip(self.tendons, map(float, delta)))

    def route_points(self, angles):
        """Actual MuJoCo route vertices, including tangent points, in Hand mm."""
        self._length(angles)
        d = self.data
        pts = d.wrap_xpos.reshape(-1, 3)
        import numpy as np
        objects = d.wrap_obj.ravel()
        paths = {}
        for name, start, n in zip(self.tendons, d.ten_wrapadr, d.ten_wrapnum):
            line = []
            for i in range(start, start+n):
                g = objects[i]
                if i > start and g >= 0 and objects[i-1] == g:
                    # Sample the short cylindrical arc between MuJoCo tangencies.
                    center = d.geom_xpos[g]
                    rotation = d.geom_xmat[g].reshape(3, 3)
                    a, b = (pts[i-1:i+1]-center) @ rotation
                    if self.model.geom_type[g] == self.mj.mjtGeom.mjGEOM_SPHERE:
                        r = self.model.geom_size[g, 0]
                        end = b / r
                        start_vec = a / r
                        cross = np.cross(start_vec, end)
                        sweep = np.arctan2(np.linalg.norm(cross), start_vec @ end)
                        if sweep > 1e-9:
                            perp = np.cross(cross / np.linalg.norm(cross), start_vec)
                            phase = sweep * np.arange(1,48)[:,None] / 48
                            arc = r * (np.cos(phase)*start_vec + np.sin(phase)*perp)
                            line.extend(arc @ rotation.T + center)
                        line.append(pts[i])
                        continue
                    angle = math.atan2(a[1], a[0])
                    sweep = math.remainder(math.atan2(b[1], b[0])-angle, math.tau)
                    r = self.model.geom_size[g, 0]
                    t = np.arange(1, 24)/24
                    arc = np.column_stack((r*np.cos(angle+sweep*t), r*np.sin(angle+sweep*t),
                                           a[2]+t*(b[2]-a[2])))
                    line.extend(arc @ rotation.T + center)
                line.append(pts[i])
            paths[name] = np.asarray(line)*1000
        return paths

    def finger_mm(self, finger, sway, mcp, pip, dip):
        """Return T1..T5 in mm, including all cross-joint length changes."""
        if finger not in ("I", "M", "R", "L"):
            raise ValueError("长指代码应为 I、M、R 或 L")
        angles = {finger+"_"+k: v for k, v in zip(
            ("MCP_sway", "MCP", "PIP", "DIP"), (sway, mcp, pip, dip))}
        values = self.takeup(angles)
        return {f"T{i}": values[f"{finger}_T{i}"] for i in range(1, 6)}

    def positions(self, angles, mapping):
        """Command a complete finger, leaving other fingers untouched."""
        if self.routed:
            raise ValueError("Blender 仿真配置不允许发送电机命令")
        lengths = self.takeup(angles)
        cfg = self.config
        if cfg["verified_sha256"] != self.digest:
            raise ValueError("仅预览，尚未核对模型与标定")
        return self._motor_counts(angles, lengths, cfg["motors"], legacy_mapping=mapping)

    def _motor_counts(self, angles, lengths, motors, *, legacy_mapping=None):
        fingers = {name.split("_")[0] for name in angles}
        required = {name for name in self.joints if name.split("_")[0] in fingers}
        if not fingers or set(angles) != required:
            raise ValueError("需给出所选手指全部关节角")
        needed = {t for t in lengths if t.split("_")[0] in fingers}
        if any(abs(v) > 1e-6 for t, v in lengths.items() if t not in needed):
            raise ValueError("存在跨指耦合，请同时指定相关手指")
        if "T" in fingers:
            raise ValueError("拇指沿用旧几何，仅供预览")
        if needed != {f"{f}_T{i}" for f in fingers for i in range(1, 6)}:
            raise ValueError("每根长指需要 T1 至 T5 五条腱路")
        ids = [motor["id"] for motor in motors]
        if len(set(ids)) != len(ids):
            raise ValueError("不同肌腱不能共用电机 ID")
        covered, result = set(), {}
        for motor in motors:
            radii = motor["signed_mm_per_rad"]
            if not needed.intersection(radii):
                continue
            sid = motor["id"]
            key = str(sid)
            if type(sid) is not int or not 1 <= sid <= 24 or key in result:
                raise ValueError(f"ID {sid} 无效或重复")
            if not self.routed:
                if (not legacy_mapping or key not in legacy_mapping or not motor["binding"]
                        or legacy_mapping[key][3] != motor["binding"]):
                    raise ValueError(f"ID {sid} 绑定异常")
            if len(radii) != 1 or not set(radii) <= needed - covered:
                raise ValueError("配绳重复或跨越所选手指")
            covered.update(radii)
            lo, zero, hi = motor["counts"]
            tol = motor["tolerance_mm"]
            if (any(type(x) is not int for x in (lo, zero, hi))
                    or not 0 <= lo <= zero <= hi <= 4095
                    or not math.isfinite(tol) or tol < 0
                    or any(not math.isfinite(r) or r == 0 for r in radii.values())):
                raise ValueError(f"ID {sid} 标定无效")
            tendon, radius = next(iter(radii.items()))
            theta = lengths[tendon] / radius
            count = zero + round(theta * 4096 / math.tau)
            if not lo <= count <= hi:
                raise ValueError(f"ID {sid} 目标超限")
            actual = (count - zero) * math.tau / 4096
            if any(abs(actual*r - lengths[t]) > tol for t, r in radii.items()):
                raise ValueError(f"ID {sid} 配绳行程误差超限")
            result[key] = count
        if needed != covered:
            raise ValueError("缺少标定 " + ", ".join(sorted(needed - covered)))
        return result

    def move(self, angles, gui, done):
        return gui.restore_pose(self.positions(angles, gui.joint_mapping), done, sync=True)


if __name__ == "__main__":
    import sys
    controller = JointController()
    print(json.dumps(controller.takeup(json.loads(sys.argv[1])), indent=2))
