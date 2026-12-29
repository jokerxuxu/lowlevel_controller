"""Offline comparison for the index distal extensor. No serial or motor writes."""
import csv
import json
import math
from datetime import datetime
from pathlib import Path

import numpy as np

from hand_sim import HandSim

TRIAL = Path(__file__).with_name("index_travel_trial.json")


def interval_input(pos, trial):
    """Relative displacement on the observed branch only, never a motor target."""
    start = position(trial["reference_pos"])
    end = position(trial["end_pos"])
    mm = float(trial["takeup_mm"])
    if start == end or not math.isfinite(mm) or mm == 0:
        raise ValueError("请核对两点计数和实测行程。")
    fraction = (position(pos)-start)/(end-start)
    if not 0 <= fraction <= 1:
        raise ValueError(f"pos {pos} 超出试验区间 {start} 至 {end}，不外推。")
    return fraction*mm


HEADERS = ("pos", "相对计数", "轴角变化°", "估算卷绳mm", "实测位移mm", "仿真腱路缩短mm",
           "仿真侧摆°", "仿真MCP°", "仿真PIP°", "仿真DIP°", "仿真张力N",
           "实测姿态对应腱路缩短mm", "实测减估算mm", "区间等效半径mm", "仿真输入来源", "距限位≤0.2°", "仿真输入mm")


def position(value):
    n = int(value)
    if not 0 <= n <= 4095 or float(value) != n:
        raise ValueError("仅支持同一单圈内的实际 pos，范围 0～4095。")
    return n


def parse_samples(text):
    samples = []
    for i, line in enumerate(text.splitlines(), 1):
        parts = line.replace("，", " ").replace(",", " ").split()
        if not parts:
            continue
        try:
            if len(parts) not in (1, 2, 6):
                raise ValueError
            pos = position(parts[0])
            mm = None if len(parts)==1 or parts[1]=="-" else float(parts[1])
            q = tuple(map(float, parts[2:]))
            if not all(math.isfinite(x) for x in (*q, mm if mm is not None else 0)):
                raise ValueError
        except (ValueError, OverflowError):
            raise ValueError(f"第 {i} 行格式错误，请填 pos、可选毫米数和四个角度。") from None
        samples.append((pos, mm, q))
    if not samples:
        raise ValueError("请先录入照片中的 pos。")
    return samples


def compare(sim, zero, radius, natural, sample, *, trial=None):
    pos, measured, pose = sample
    c = sim.controller
    tid = c.tendons.index("I_T5")
    if not math.isfinite(radius) or not radius:
        raise ValueError("带符号半径应为非零有限值。")
    delta = position(pos)-position(zero)
    radians = delta*math.tau/4096
    estimate = radians*radius
    drive = estimate if measured is None else measured
    source = "半径估算" if measured is None else "实测卷绳"
    if trial is not None:
        if zero != trial["reference_pos"]:
            raise ValueError("试验参考点与零位不一致。")
        interpolated = interval_input(pos, trial)
        if measured is None:
            drive = interpolated
            source = "区间线性插值"
            if pos in (zero, trial["end_pos"]):
                measured = drive
                source = "参考点" if pos == zero else trial.get("measurement", "实测约值")
    ref = c.finger_mm("I", *natural)["T5"]
    geometry = c.finger_mm("I", *pose)["T5"]-ref if pose else None
    sim.reset()
    joints = [c.joints.index("I_"+k) for k in ("MCP_sway","MCP","PIP","DIP")]
    sim.data.qpos[joints] = np.deg2rad(natural)
    sim.mj.mj_forward(sim.model, sim.data)
    takeup = np.zeros(sim.model.ntendon)
    steps = round(1/sim.model.opt.timestep)
    for i in range(steps):
        takeup[tid] = ref + drive*min(1., 2*(i+1)/steps)
        obs = sim.step_takeup(takeup, 1, isolated="I_T5")
    margin = np.abs(np.rad2deg(sim.model.jnt_range[joints])-obs["q_deg"][joints,None])
    near = " ".join(c.joints[j] for j,dist in zip(joints, margin.min(axis=1)) if dist <= .2)
    return (pos, delta, math.degrees(radians), estimate, measured,
            obs["takeup_mm"][tid]-ref, *obs["q_deg"][joints], obs["tension_N"][tid],
            geometry, None if measured is None else measured-estimate,
            measured/radians if measured is not None and radians else None,
            source, near, drive)


def export(rows, zero, radius, natural, digest):
    folder = Path(__file__).resolve().parents[2]/"logs"
    folder.mkdir(exist_ok=True)
    path = folder / datetime.now().strftime("ID02_T5_%Y%m%d_%H%M%S_%f.csv")
    with path.open("x", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow((*HEADERS, "零位pos","假设半径mm","初始侧摆°","初始MCP°","初始PIP°","初始DIP°",
                         "模型SHA256","输入侧摆°","输入MCP°","输入PIP°","输入DIP°"))
        for result, pose in rows:
            writer.writerow((*result,zero,radius,*natural,digest,*(pose or [None]*4)))
    return path


def open_comparison(parent):
    import tkinter as tk
    from tkinter import ttk
    from finger_calibration import load

    profile = load("I")
    row = profile["rows"][4]
    if row[0].lstrip("0") != "2":
        raise ValueError("当前 I_T5 未配置为 02，请核对腱路。")
    sim = HandSim.routed()
    win = tk.Toplevel(parent)
    win.title("02 · 食指背侧远端 I_T5 · 离线行程对比")
    box = ttk.Frame(win,padding=12)
    box.pack(fill="both",expand=True)
    ttk.Label(box,text="只模拟 02，其他腱张力为零。每个点从同一自然位独立起步，0.5 秒收放，1 秒取值。").pack(anchor="w")
    config = ttk.Frame(box)
    config.pack(anchor="w",pady=8)
    fields = []
    for label,value in zip(("零位 pos","半径 mm ±","侧摆°","MCP°","PIP°","DIP°"),
                           (row[3],row[1],*profile.get("natural_deg",[0]*4))):
        ttk.Label(config,text=label).pack(side="left")
        var = tk.StringVar(win,value)
        fields.append(var)
        ttk.Entry(config,textvariable=var,width=7).pack(side="left",padx=(3,9))
    ttk.Label(box,text="上方角度为初始模型姿态。每行填一个停稳 pos，可追加相对零位的卷绳 mm（收正放负）及侧摆、MCP、PIP、DIP 角。\n"
              "用空格分隔。缺毫米数时可填 - 。只填 pos 时使用假设半径，不能据此验证真实绳长。").pack(anchor="w")
    entry = tk.Text(box,height=5,width=85)
    entry.pack(fill="x",pady=6)
    trial = json.loads(TRIAL.read_text(encoding="utf8")) if TRIAL.exists() else None
    use_trial = tk.BooleanVar(win,False)
    if trial:
        def select_trial():
            fields[0].set(trial["reference_pos"] if use_trial.get() else row[3])
            fields[1].set(trial.get("signed_radius_mm", row[1]) if use_trial.get() else row[1])
        ttk.Checkbutton(box,variable=use_trial,command=select_trial,
                        text=f"使用 02 试验参考点 {trial['reference_pos']} → {trial['end_pos']}，"
                             f"{trial.get('measurement','收绳')}约 {trial['takeup_mm']} mm。仅区间内插值，手填毫米数优先。").pack(anchor="w")
        entry.insert("1.0",f"{trial['reference_pos']}\n{trial['end_pos']}")
        use_trial.set(True)
        select_trial()
    info = tk.StringVar(win,"结果保存到项目 logs 目录，不修改标定或发送串口指令。")
    order = (0,1,2,3,4,16,14,5,6,7,8,9,10,11,12,13,15)
    table = ttk.Treeview(box,columns=HEADERS,displaycolumns=[HEADERS[i] for i in order],show="headings",height=9)
    for i,h in enumerate(HEADERS):
        table.heading(h,text=h)
        table.column(h,width=max(68,len(h)*15),anchor="center",stretch=False)
    def calculate():
        try:
            zero = position(fields[0].get())
            radius = float(fields[1].get())
            natural = tuple(float(v.get()) for v in fields[2:])
            samples = parse_samples(entry.get("1.0","end"))
            rows = [(compare(sim,zero,radius,natural,s,trial=trial if use_trial.get() else None),s[2]) for s in samples]
            path = export(rows,zero,radius,natural,sim.controller.digest)
            table.delete(*table.get_children())
            for result,_ in rows:
                table.insert("","end",values=["—" if x is None else f"{x:.3f}" if isinstance(x,float)
                                              else str(x) for x in result])
            info.set(f"已保存 {len(rows)} 个点 · logs/{path.name}")
        except (ValueError, OSError, OverflowError) as exc:
            info.set(str(exc))
    ttk.Button(box,text="计算并保存 CSV",command=calculate).pack(anchor="w")
    ttk.Label(box,textvariable=info,wraplength=850).pack(anchor="w",pady=6)
    scroll = ttk.Scrollbar(box,orient="horizontal",command=table.xview)
    table.configure(xscrollcommand=scroll.set)
    table.pack(fill="both",expand=True)
    scroll.pack(fill="x")
    win.geometry("960x540")
    return win
