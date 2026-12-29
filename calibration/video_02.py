from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / ".local"))
sys.path.insert(0, str(ROOT / "HL3606_24/gui"))
import cv2 as cv
import numpy as np

OUT = ROOT / "logs" / "02_video"
OUT.mkdir(parents=True, exist_ok=True)
files = [
    Path.home() / "Desktop" / ("微信视频2026-12-28_" + n + ".mp4")
    for n in ("162837_518", "162850_173")
]


def marks(frame):
    b, g, r = cv.split(frame[:920, :550])
    red = ((r > 132) & (cv.subtract(r, g) > 69) & (cv.subtract(r, b) > 59)).astype(
        "uint8"
    )
    contours, _ = cv.findContours(
        cv.morphologyEx(red, cv.MORPH_CLOSE, np.ones((3, 3), "uint8")),
        cv.RETR_EXTERNAL,
        cv.CHAIN_APPROX_SIMPLE,
    )
    centres = []
    for contour in contours:
        x, y, w, h = cv.boundingRect(contour)
        if not (
            15 < w < 42
            and 15 < h < 42
            and 220 < cv.contourArea(contour) < 990
            and y > 143
        ):
            continue
        mm = cv.moments(contour)
        u, v = mm["m10"] / mm["m00"], mm["m01"] / mm["m00"]
        dx, dy = np.meshgrid(np.arange(x, x + w) - u, np.arange(y, y + h) - v)
        weight = np.clip(g[y : y + h, x : x + w].astype(float) - 120, 0, 85) * (
            dx**2 + dy**2 < 9**2
        )
        if weight.sum() < 1300:
            continue
        centres.append(
            (
                u + (weight * dx).sum() / weight.sum(),
                v + (weight * dy).sum() / weight.sum(),
            )
        )
    return np.array(sorted(centres, key=lambda pt: pt[1]))


def frames(path):
    cap = cv.VideoCapture(str(path))
    assert cap.isOpened()
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        yield frame
    cap.release()


def track(f):
    rows = []
    for i, im in enumerate(frames(f)):
        p = marks(im)
        p = p[(p[:, 1] < 660) | (abs(p[:, 0] - p[5, 0]) < 30)]
        if len(p) != 7:
            raise ValueError((i, p.tolist()))

        patch = cv.getRectSubPix(
            cv.cvtColor(im, cv.COLOR_BGR2GRAY),
            (161, 161),
            tuple(p[0].astype("float32")),
        )
        rows.append((i, p, patch))
    return rows


def rot(a, b):
    y, x = np.mgrid[-80:81, -80:81]
    mask = ((x + y < 25) & (abs(x - y - 12) < 37) & (x + y > -110)).astype("uint8")
    p = cv.goodFeaturesToTrack(a, 80, 0.01, 5, mask=mask)
    q, ok, _ = cv.calcOpticalFlowPyrLK(a, b, p, None, winSize=(15, 15), maxLevel=2)
    back, rev, _ = cv.calcOpticalFlowPyrLK(b, a, q, None, winSize=(15, 15), maxLevel=2)
    keep = ((ok * rev).ravel() > 0) & (np.linalg.norm((p - back)[:, 0], axis=1) < 0.8)
    m, inliers = cv.estimateAffinePartial2D(
        p[keep], q[keep], ransacReprojThreshold=1.25
    )
    return -np.degrees(np.arctan2(m[1, 0], m[0, 0])), int(inliers.sum())


def calc(rows, ref):
    result = []
    for i, p, b in rows:
        tip, n = rot(rows[ref][2], b)
        x, y = np.diff(p, axis=0).T
        ang = np.degrees(np.arctan2(x, y))
        result.append(
            [
                i,
                ang[3] - ang[5],
                ang[1] - ang[3],
                tip - ang[1],
                tip,
                ang[0],
                ang[1],
                ang[3],
                ang[5],
                n,
            ]
        )
    return np.array(result)


windows = [(85, 117, 151, 180), (5, 34, 63, 79)]


def main():
    from joint_controller import JointController, HERE

    controller = JointController(HERE / "routed_profile.json")

    def length(q):
        return controller.finger_mm("I", 0, *q)["T5"]

    report = [
        """<!doctype html><meta charset="utf-8"><title>02 号单腱行程复核</title>
    <style>body{max-width:880px;margin:auto;padding:32px;color:#143447;font:16px/1.65 system-ui;background:#f4f7fa}
    section{padding:20px;background:white;border-radius:14px;margin:18px 0}svg{width:100%}h2{margin:0}b{margin-right:24px}p{color:#465d68}</style>
    <h1>02 号 · 食指背侧远端腱</h1>侧视角度变化，屈曲为正。每段以起始稳定区间的中位数为基准，浅绿色是取样区间。
    <p>手掌、近节、中节各用两点确定朝向，取相邻段相对转角。末节以单点定位，用局部光流估算旋转。侧摆暂按 0°。两个 pos 及约 2.4 mm 来自实验记录，未用来拟合模型。</p>"""
    ]
    colors = ["#1263ad", "#bb490b", "#00816c"]
    data = []
    for j, (f, (a, b, c, d)) in enumerate(zip(files, windows)):
        rows = track(f)
        assert len(rows) == [184, 80][j]
        r = calc(rows, a)
        rev = calc(rows, c)
        q = r[:, 1:4] - np.median(r[a:b, 1:4], axis=0)
        delta = np.median(q[c:d], axis=0)
        check = np.median(rev[c:d, 3]) - np.median(rev[a:b, 3])
        data.extend(
            np.column_stack(
                (
                    np.full(len(q), j + 1),
                    r[:, 0],
                    r[:, 0] / 30,
                    q,
                    r[:, 9],
                    np.array([p.flatten() for _, p, _ in rows]),
                )
            )
        )
        heading = ["收绳　1852 → 1500", "放绳　1500 → 1852"][j]
        report.append(
            f"<section><h2>{heading}</h2><p>{a/30:.2f}–{(b-1)/30:.2f} s　与　{c/30:.2f}–{(d-1)/30:.2f} s</p>"
        )

        def X(i):
            return 44 + 740 * i / (len(q) - 1)

        def Y(v):
            return 117 - 20 * v

        svg = '<svg viewBox="0 0 810 267" font-size="13" fill="#456">'
        for left, right in [(a, b), (c, d)]:
            svg += f'<rect x="{X(left)}" y="7" width="{X(right-1)-X(left)}" height="220" fill="#e1f4ee"/>'
        for v in range(-4, 5, 2):
            svg += f'<text x="10" y="{Y(v)+4}">{v}°</text><path d="M44 {Y(v)}h740" stroke="#cad6dd"/>'
        for t in range((len(q) - 1) // 30 + 1):
            svg += f'<text x="{X(t*30)}" y="251">{t}s</text>'
        for k, name in enumerate(["MCP", "PIP", "DIP"]):
            report.append(f'<b style="color:{colors[k]}">{name} {delta[k]:+.2f}°</b>')
            pts = " ".join(f"{X(i):.1f},{Y(v):.1f}" for i, v in enumerate(q[:, k]))
            svg += f'<polyline points="{pts}" fill="none" stroke="{colors[k]}" stroke-width="2"/>'
        report.append(svg + "</svg>")
        report.append(f"改用结束窗口首帧跟踪，DIP 变化为 {check:+.2f}°。<br>")
        travel = []
        for start in np.array([[0, 0, 0], [10, -1, 1], [15, 5, 5]]):
            mm = length(start + (-1) ** j * delta) - length(start)
            travel.append(mm)
            report.append(
                f"假设 1852 时屈曲角为 {start.tolist()}°，对应模型收绳量 {(-1)**j*mm:+.3f} mm。<br>"
            )
        report.append("</section>")
        print(heading, delta, check, travel)
    report.append(
        "以上三组起始姿态仅用于检查敏感性，结果不代表误差上下限。模型 I_T5 按起点路径长度减终点路径长度计算。未标定绝对零位，未写入真机参数。"
    )
    (OUT / "report.html").write_text("".join(report), encoding="utf8")
    np.savetxt(
        OUT / "angles.csv",
        data,
        delimiter=",",
        fmt="%.5f",
        comments="",
        header="clip,frame,time_s,dMCP_deg,dPIP_deg,dDIP_deg,tip_inliers,"
        + ",".join(f"{k}{n}_px" for n in range(1, 8) for k in "xy"),
    )


if __name__ == "__main__":
    main()
