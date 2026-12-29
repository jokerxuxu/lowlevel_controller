"""Export a local, standalone inspection report after the independent geometry fit."""

from pathlib import Path
import base64
import csv
import json
from fit_02 import OUT, imgs, c, m, d


def render():
    result = json.loads((OUT / "fit.json").read_text(encoding="utf8"))
    assert result["model_sha256"] == c.digest
    a, b = result["poses"]
    delta = result["shortening_mm"]
    measured = 2.4  # user estimate at the guide, held out from fitting
    for row in (a, b):
        angles = row["angles_deg"]
        c.takeup(angles)
        assert abs(row["length_mm"] - 1000 * d.ten_length[m.tendon("I_T5").id]) < 1e-7
    assert (
        abs(
            c.takeup(b["angles_deg"])["I_T5"]
            - c.takeup(a["angles_deg"])["I_T5"]
            - delta
        )
        < 1e-7
    )
    with (OUT / "poses.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "pos",
                *a["angles_deg"],
                "I_T5_mm",
                "shortening_mm",
                "guide_approx_mm",
                "residual_guide_minus_geometry_mm",
                "rms_px",
                "sway_fixed",
            ]
        )
        for row in (a, b):
            travel = a["length_mm"] - row["length_mm"]
            observed = 0 if row == a else measured
            w.writerow(
                [
                    row["pos"],
                    *row["angles_deg"].values(),
                    row["length_mm"],
                    travel,
                    observed,
                    observed - travel,
                    row["rms_px"],
                    True,
                ]
            )
    cards = ""
    for i, row in enumerate((a, b)):
        pos = row["pos"]
        photo = Path.home() / "Desktop" / f"02_{pos}.jpg"
        img = base64.b64encode(photo.read_bytes()).decode()
        width, height = imgs[i]
        x, y = (130, 240) if i == 0 else (65, 325)
        dots = ""
        labels = [
            "MCP",
            "PIP",
            "DIP",
            "侧腱孔",
            "近节导槽上缘",
            "近节导槽下缘",
            "中节导槽上缘",
            "中节导槽下缘",
            "指尖",
            "末节背侧",
            "末节掌侧",
        ] + ["底板"] * 6
        for name, (u, v), (h, k) in zip(
            labels,
            row["observed"] + row["base_observed"],
            row["projected"] + row["base_projected"],
        ):
            dots += f'<g><title>{name} · 残差 {((u-h)**2+(v-k)**2)**.5:.1f} px</title><path class="line" d="M{u},{v} L{h},{k}" stroke="white" stroke-width="2"/><circle class="picked" cx="{u}" cy="{v}" r="7" stroke="#ffbd45" fill="none" stroke-width="3"/><circle class="fit" cx="{h}" cy="{k}" r="4" fill="#00fff0" stroke="#09484a" stroke-width="1.5"/></g>'
        line = " ".join(
            f'{row["projected"][j][0]},{row["projected"][j][1]}' for j in [0, 1, 2, 8]
        )
        cards += f"""<article><header><strong>pos {pos}</strong><span>投影误差 {row['rms_px']:.1f} px</span></header>
<svg viewBox="{x} {y} 620 720" data-crop="{x} {y} 620 720" data-full="0 0 {width} {height}">
<image width="{width}" height="{height}" href="data:image/jpeg;base64,{img}"/>
<polyline class="fit" points="{line}" fill="none" stroke="#00fff0" stroke-width="2.5" stroke-dasharray="8 5"/>{dots}</svg></article>"""
    rows = ""
    for label, u, v in [
        *((k, a["angles_deg"][k], b["angles_deg"][k]) for k in a["angles_deg"]),
        ("I_T5 腱长 / mm", a["length_mm"], b["length_mm"]),
    ]:
        rows += f"<tr><td>{label}</td><td>{u:.2f}</td><td>{v:.2f}</td><td>{v-u:+.2f}</td></tr>"
    low, _, high = result["sensitivity_mm"]["pixel_jitter_p05_p50_p95"]
    shifts = [r["local_shift_px"] for r in (a, b)]
    html = f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>02 食指背侧远端腱 · 几何标定</title><style>
*{{box-sizing:border-box}}body{{max-width:980px;margin:24px auto;background:#f1f4f6;color:#163240;font:16px/1.6 system-ui,'Microsoft YaHei';padding:0 18px}}h1{{font-size:26px;margin:4px 0}}h2{{font-size:19px}}small{{color:#067870;font-weight:bold}}section,article{{background:white;border-radius:12px;padding:16px;margin-bottom:16px}}.pair,.stats,header,nav{{display:flex;gap:12px;justify-content:space-between}}article,.stats>div{{flex:1;min-width:0}}svg{{width:100%;display:block;background:#172d35;border-radius:6px}}header,nav{{margin-bottom:12px}}nav{{justify-content:flex-start;flex-wrap:wrap}}span,p{{color:#476170}}b{{display:block;font-size:24px;color:#066a64}}table{{width:100%;border-collapse:collapse;text-align:right;font-variant-numeric:tabular-nums}}td,th{{padding:6px;border-bottom:1px solid #dfebec}}td:first-child,th:first-child{{text-align:left}}button{{cursor:pointer;border:1px solid #94aeae;background:white;border-radius:6px;padding:5px 12px}}@media(max-width:650px){{.pair{{display:block}}.stats{{font-size:13px}}b{{font-size:18px}}td,th{{padding:3px;font-size:13px}}}}</style>
<small>食指 · I_T5　/　双姿态几何标定 01</small><h1>02 号背侧远端腱收绳对照</h1>
<section class="stats"><div>模型几何缩短<b>{delta:.2f} mm</b></div><div>导向孔标记位移<b>约 {measured:.1f} mm</b></div><div>实测减模型<b>约 {measured-delta:.2f} mm</b></div></section>
<nav><label><input type="checkbox" checked id="pick">橙圈 · 人工标点</label><label><input type="checkbox" checked id="model">青点 · 模型投影</label><button id="zoom">全图 / 局部</button></nav>
<div class="pair">{cards}</div>
<section><h2>关节角估计与 MuJoCo 几何腱长</h2><table><tr><th>屈曲为正 / °</th><th>1852</th><th>1500</th><th>后减前</th></tr>{rows}</table>
<p>侧摆固定为 0°。虚线连接模型关节中心与指尖，仅表示指骨方向。每张照片使用 11 个手部特征点，悬停查看残差。两张图独立拟合，未用 2.4 mm 约束角度。姿态为模型坐标，不能作为真机运动指令。</p></section>
<section><h2>结果的适用范围</h2>
<p>用 F06 底板四角和两颗螺钉估计各自的针孔相机，假定主点在图像中心且不校正畸变。因掌部与底板投影存在偏移，食指另拟合局部尺度和平移。水平平移分别为 {shifts[0][0]:.0f} 和 {shifts[1][0]:.0f} px。关节中心位置存在遮挡，绝对关节角尤其依赖手掌朝向假设。</p>
<p>给底板点和手部点分别加入标准差 3 px、5 px 的独立扰动，100 次重新拟合的缩短量第 5 至 95 百分位为 {low:.2f}～{high:.2f} mm。这只反映标点扰动，未涵盖系统误差。DIP 的小幅变化不宜单独解释。</p>
<p>几何腱长只取决于模型路径与姿态。导向孔的标记位移还可能受初始松弛、绳索伸长、导向件变形和测量偏差影响。仅凭这一对照片无法分离各项。未修改关节、腱路或真机零位。</p></section>
<script>
const el=id=>document.getElementById(id);
for(const id of ['pick','model'])el(id).onchange=()=>{{for(const [cls,on] of [['picked',el('pick').checked],['fit',el('model').checked],['line',el('pick').checked&&el('model').checked]])document.querySelectorAll('.'+cls).forEach(x=>x.style.display=on?'':'none')}};
el('zoom').onclick=()=>document.querySelectorAll('svg').forEach(s=>s.setAttribute('viewBox',s.getAttribute('viewBox')===s.dataset.crop?s.dataset.full:s.dataset.crop));
</script></html>"""
    (OUT / "report.html").write_text(html, encoding="utf8")


if __name__ == "__main__":
    render()
