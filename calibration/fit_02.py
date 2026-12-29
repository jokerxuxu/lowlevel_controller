"""Fit index poses in two side views; all coordinates in mm and pixels."""

from pathlib import Path
import sys
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "logs" / "02_geometry"
sys.path.insert(0, str(ROOT / "HL3606_24/gui"))
from joint_controller import JointController, HERE

c = JointController(HERE / "routed_profile.json")
m, d = c.model, c.data
names = c.joints[:4]


def vertices(name):
    i = m.geom(name).id
    k = m.geom_dataid[i]
    a = m.mesh_vertadr[k]
    return (
        m.mesh_vert[a : a + m.mesh_vertnum[k]] @ d.geom_xmat[i].reshape(3, 3).T
        + d.geom_xpos[i]
    ) * 1000


# Top plate F06 theoretical corners, then centers of screw heads ~3mm above plate.
plate = np.array(
    [[x, y, 209.75] for x in [-33.75, 33.75] for y in [43, -43]]
    + [[x, y, 212.75] for x in [-29.5] for y in [19, -19]]
)
imgs = [(1280, 1707), (1080, 1920)]
plate_obs = np.array(
    [
        [[298, 1671], [926, 1670], [362, 1448], [827, 1454], [480, 1633], [753, 1634]],
        [[202, 1731], [814, 1732], [261, 1557], [726, 1559], [378, 1696], [644, 1697]],
    ]
)
obs = np.array(
    [[[574, 884], [467, 582], [352, 438]], [[471, 972], [387, 673], [291, 536]]], float
)


def proj(x, p, i):
    R = Rotation.from_rotvec(np.radians(p[:3])).as_matrix()
    v = (x - [0, 0, 310]) @ R.T
    u = np.array(imgs[i]) / 2
    return u + ((p[3:5] - u) * p[5] - v[:, 1:] * p[6]) / (p[5] + v[:, 0, None])


def camera(i, base=plate_obs):
    setq([0] * 4)

    def fun(p):
        a = proj(plate, p, i)[:6] - base[i]
        return np.r_[
            a.ravel() / 4,
            (proj(d.xanchor[1:2] * 1000, p, i)[0] - obs[i, 0]) / 60,
            p[:3] / 10,
        ]

    return least_squares(fun, [0, 0, 0, *obs[i, 0], 240, 1500]).x


def setq(q):
    c._length(dict(zip(names, q)))
    return float(d.ten_length[m.tendon("I_T5").id] * 1000)


# Dorsal guide corners (proximal, middle), fingertip and dorsal and volar lugs
# Lateral tendon hole close to MCP, axis centres and outer guide corners are manually picked.
land = np.array(
    [
        [
            [556, 834],
            [538, 602],
            [625, 820],
            [398, 422],
            [498, 535],
            [231, 329],
            [348, 381],
            [276, 405],
        ],
        [
            [454, 920],
            [450, 700],
            [518, 915],
            [339, 519],
            [419, 637],
            [185, 416],
            [294, 471],
            [216, 498],
        ],
    ],
    float,
)
features = [("H16_01", [184, 93]), ("H15_01", [317, 125]), ("H17_01", [269, 98, 197])]


def points():
    return np.vstack(
        [d.xanchor[1:4] * 1000, d.site("I_T1_27").xpos * 1000]
        + [vertices(name)[idx] for name, idx in features]
    )


def one(i, p, obs2, roll=0.0, sway=0, fit_sway=False, extra=1.0):
    def evalpose(v):
        q = np.r_[v[3] if fit_sway else sway, v[:3]]
        length = setq(q)
        xyz = points()
        # Share pinhole depth/angle with base; local scale & translation to register MCP.
        centre = xyz[0]
        xyz = (xyz - centre) @ Rotation.from_rotvec(
            [np.deg2rad(roll), 0, 0]
        ).as_matrix().T + centre
        xy = proj(xyz, p, i)
        return (xy - xy[0]) * v[4] + v[5:], q, length

    def res(v):
        xy, q, L = evalpose(v)
        weights = np.array([11, 10, 11, 7, 7, 7, 7, 7, 5, 8, 9], float)
        weights[4:] *= extra
        return np.r_[
            ((xy - obs2) / weights[:, None]).ravel(),
            (v[4] - 1) / 0.06,
            (v[3] - sway) / 3,
            q[1:] / 20,
        ]

    fit = least_squares(
        res,
        [0, 0, 0, sway, 1, *obs2[0]],
        bounds=([-15, -5, -5, -12, 0.8, 0, 0], [75, 90, 65, 12, 1.2, 1280, 1800]),
    )
    xy, q, L = evalpose(fit.x)
    return q, L, xy, fit.x


data = np.concatenate([obs[:, :3], land], axis=1)


def solve():
    # No measured displacement, motor position or drum radius enters either fit.
    cams = [camera(i) for i in range(2)]

    def pair(cameras=cams, marks=data, **kw):
        return [one(i, cameras[i], marks[i], **kw) for i in range(2)]

    def delta(results):
        return results[0][1] - results[1][1]

    poses = pair()
    checks = {
        "fixed_sway": delta(poses),
        "regularized_sway": delta(pair(fit_sway=True)),
        "shared_mount_minus6deg": delta(pair(roll=-6)),
        "downweight_guides": delta(pair(extra=2)),
    }
    for angle in (-3, 3):
        checks[f"end_sway_{angle}deg"] = (
            poses[0][1] - one(1, cams[1], data[1], sway=angle)[1]
        )
    rng = np.random.default_rng(20261228)
    # Independent pixel jitter as a sensitivity exercise, not a confidence interval.
    trials = []
    for _ in range(100):
        base = plate_obs + rng.normal(0, 3, plate_obs.shape)
        marks = data + rng.normal(0, 5, data.shape)
        trials.append(delta(pair([camera(i, base) for i in range(2)], marks)))
    checks["pixel_jitter_p05_p50_p95"] = np.percentile(trials, [5, 50, 95]).tolist()
    out = []
    for i, (q, L, xy, v) in enumerate(poses):
        setq(q)
        rms = np.sqrt(np.mean(np.sum((xy - data[i]) ** 2, axis=1)))
        out.append(
            dict(
                pos=[1852, 1500][i],
                angles_deg=dict(zip(names, q.tolist())),
                length_mm=L,
                rms_px=float(rms),
                camera=cams[i].tolist(),
                local_scale=float(v[4]),
                local_shift_px=(v[5:] - proj(points(), cams[i], i)[0]).tolist(),
                observed=data[i].tolist(),
                projected=xy.tolist(),
                base_observed=plate_obs[i].tolist(),
                base_projected=proj(plate, cams[i], i).tolist(),
            )
        )
    return dict(
        model_sha256=c.digest,
        poses=out,
        shortening_mm=delta(poses),
        sensitivity_mm=checks,
    )


if __name__ == "__main__":
    import json

    OUT.mkdir(exist_ok=True, parents=True)
    result = solve()
    for row in result["poses"]:
        print(row["pos"], row["angles_deg"], row["length_mm"], row["rms_px"])
    print(result["sensitivity_mm"])
    (OUT / "fit.json").write_text(json.dumps(result, indent=2), encoding="utf8")
