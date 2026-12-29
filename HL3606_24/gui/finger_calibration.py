"""Local five-spool calibration, independent of the simulation profile."""
import json
import math
from tkinter import ttk, messagebox
import tkinter as tk
from joint_controller import HERE

FINGERS = dict(I="index", M="middle", R="ring", L="little")
LABELS = ("掌心看右侧", "掌心看左侧", "背侧近端", "掌侧远端屈曲", "背侧远端")
JOINTS = ("MCP_sway", "MCP", "PIP", "DIP")


def reference(code, profile):
    values = profile.get("natural_deg", [0]*4)
    if len(values) != 4 or not all(math.isfinite(float(v)) for v in values):
        raise ValueError("请填齐自然姿态的四个关节角。")
    return {f"{code}_{name}": float(v) for name, v in zip(JOINTS, values)}


def relative_mm(controller, code, angles, profile):
    base = controller.takeup(reference(code, profile))
    return {k: v-base[k] for k, v in controller.takeup(angles).items()}


def measured_radius(row, sample, delta):
    """Two linear segments through the measured reference, one per direction."""
    sid = row[0]
    lo, zero, hi = map(int, row[2:5])
    try:
        pull, release = int(sample[0]), int(sample[2])
        a, b = float(sample[1]), float(sample[3])
    except (IndexError, ValueError, TypeError):
        raise ValueError(f"ID {sid} 请填齐收、放两端的计数与毫米数。") from None
    if not (lo <= min(pull, release) < zero < max(pull, release) <= hi):
        raise ValueError(f"ID {sid} 收放端点须在零位两侧且不超限。")
    if not all(math.isfinite(x) and x > 0 for x in (a,b)):
        raise ValueError(f"ID {sid} 收放量均填正的实测毫米数。")
    if not -b <= delta <= a:
        raise ValueError(f"ID {sid} 目标 {delta:+.3f} mm 超出实测范围 [-{b:g}, +{a:g}] mm。")
    count, mm = (pull, a) if delta >= 0 else (release, -b)
    return mm * 4096 / (math.tau * (count-zero))


def path(code):
    return HERE / f"finger_calibration_{code}.json"


def load(code):
    if not path(code).exists():
        return dict(finger=code, rows=[[""]*6 for _ in LABELS])
    return json.loads(path(code).read_text(encoding="utf8"))


def ids_for(rows):
    try:
        ids = [str(int(row[0])) for row in rows]
    except (ValueError, TypeError, IndexError):
        raise ValueError("请填齐五个舵机 ID。") from None
    if len(ids) != 5 or len(set(ids)) != 5 or any(not 1 <= int(i) <= 24 for i in ids):
        raise ValueError("需要五个不同的 ID，范围 1～24。")
    return ids


def targets(controller, code, angles, profile):
    if code == "I" and profile.get("id21_checked") is not True:
        raise ValueError("食指标定尚未保存确认。请核对 21 号并保存标定。")
    if code not in FINGERS or set(angles) != {n for n in controller.joints if n.startswith(code+"_")}:
        raise ValueError("仅支持一根长指的四个关节角。")
    if not controller.routed or profile.get("verified_sha256") != controller.digest or profile["finger"] != code:
        raise ValueError("标定未确认或模型已变化，请重新核对五腱标定。")
    rows = profile["rows"]
    lengths = relative_mm(controller, code, angles, profile)
    measured = profile.get("travel")
    if "travel" in profile and (not isinstance(measured, dict) or set(measured) != set(ids_for(rows))):
        raise ValueError("五路实测行程与 ID 不匹配。")
    motors = []
    for j, sid in enumerate(ids_for(rows)):
        if sid == "21" and profile.get("id21_checked") is not True:
            raise ValueError("21 号待排障。")
        _, radius, low, zero, high, step = rows[j]
        try:
            lo, z, hi, limit = map(int, (low, zero, high, step))
            r = float(radius) if measured is None else None
        except (TypeError, ValueError):
            raise ValueError(f"请填齐 ID {sid} 的半径和整数计数。") from None
        if measured is not None:
            r = measured_radius(rows[j], measured[sid], lengths[f"{code}_T{j+1}"])
        if not math.isfinite(r) or not r or not 0 <= lo <= z <= hi <= 4095 or not 0 < limit <= hi-lo:
            raise ValueError(f"ID {sid} 半径、行程或单次限幅无效。")
        motors.append(dict(id=int(sid), counts=[lo,z,hi],
                           signed_mm_per_rad={f"{code}_T{j+1}": r},
                           tolerance_mm=abs(r)*math.pi/4096 + 1e-9))
    return controller._motor_counts(angles, lengths, motors)


def check_motion(rows, current, counts):
    for sid, row in zip(ids_for(rows), rows):
        if not int(row[2]) <= current[sid] <= int(row[4]):
            raise ValueError(f"ID {sid} 当前位置超出标定行程。")
        if abs(counts[sid]-current[sid]) > int(row[5]):
            raise ValueError(f"ID {sid} 超出单次限幅，请缩小目标变化。")


def read_five(gui, rows, success, error):
    ids = ids_for(rows)
    readings = {}

    def reply(command, ok):
        sid = command.split()[1]
        data = gui.feedback_data.get(int(sid))
        if ok and data:
            readings[sid] = data.copy()

    def finished(ok, msg):
        if not ok:
            error(msg)
            return
        current = {}
        for sid in ids:
            d = readings.get(sid)
            if (not d or int(d["alarm"], 16) or int(d["status"], 16)
                    or int(d["moving"], 16) & 3 or int(d.get("speed") or 0)
                    or not 0 <= int(d["position"]) <= 4095):
                error(f"ID {sid} 缺少有效回读、未停稳或存在告警。")
                return
            current[sid] = int(d["position"])
        success(current)

    if not gui.run([f"read {sid}" for sid in ids], finished, reply):
        error(gui.notice.get())


def edit_calibration(parent, gui, code, controller, preview=None):
    if gui.job is not None:
        raise ValueError("请等待当前操作结束后再打开标定。")
    if code not in FINGERS:
        raise ValueError("拇指不适用五腱标定。")
    profile = load(code)
    win = tk.Toplevel(parent)
    win.title(f"{code} · 五腱标定")
    tabs = ttk.Notebook(win)
    tabs.pack(fill="both", expand=True, padx=8, pady=6)
    box = ttk.Frame(tabs, padding=12)
    travel = ttk.Frame(tabs, padding=12)
    tabs.add(box, text="1  零位对齐")
    tabs.add(travel, text="2  行程对齐")
    footer = ttk.Frame(win, padding=8)
    footer.pack(fill="x")
    for col, name in enumerate(("腱路", "ID", "带符号半径 mm", "下限", "零位", "上限", "单次限幅")):
        ttk.Label(box, text=name).grid(row=0, column=col)
    cells = []
    for j, label in enumerate(LABELS, 1):
        ttk.Label(box, text=f"T{j}  {label}").grid(row=j, column=0, sticky="w")
        row = [tk.StringVar(win, value) for value in profile["rows"][j-1]]
        cells.append(row)
        for col, var in enumerate(row, 1):
            ttk.Entry(box, textvariable=var, width=12 if col==2 else 8).grid(row=j, column=col, padx=3, pady=3)
    ttk.Label(box, text="自然姿态角度（模型坐标 °，屈曲为正）").grid(row=6,columnspan=7,sticky="w",pady=(12,4))
    pose = ttk.Frame(box)
    pose.grid(row=7, columnspan=7, sticky="w")
    natural = [tk.StringVar(win, v) for v in profile.get("natural_deg", [0]*4)]
    for name, var in zip(("MCP 侧摆","MCP 屈曲","PIP 屈曲","DIP 屈曲"), natural):
        ttk.Label(pose, text=name).pack(side="left")
        ttk.Entry(pose, textvariable=var, width=7).pack(side="left",padx=(3,10))
    ttk.Label(box, text="核对预览与真手自然姿态、预紧状态，再回读同一姿态的五路零位。回读只读编码器。\n"
              "改变 ID、零位或自然角会清空对应行程样本。上下限和单次限幅为计数，独立于毫米标定。",
              wraplength=700).grid(row=8,columnspan=7,sticky="w",pady=6)
    checked = tk.BooleanVar(win, profile.get("id21_checked") is True)
    if code == "I":
        ttk.Checkbutton(footer, text="已排除 21 号故障并核对左侧摆", variable=checked).grid(
            row=0, columnspan=3, sticky="w")
    hint = "保存草稿会锁定该指。已有标定在保存前保持有效。"
    if code == "I" and not profile.get("id21_checked"):
        hint = "食指标定尚未确认。核对 21 号后请保存标定。"
    notice = tk.StringVar(win, hint)
    ttk.Label(footer, textvariable=notice, wraplength=700, foreground="#a04618").grid(
        row=1, columnspan=3, sticky="w", pady=6)

    def fields():
        return [[v.get().strip() for v in row] for row in cells]

    def pose_values():
        return [v.get().strip() for v in natural]

    def show_pose():
        try:
            angles = reference(code, dict(natural_deg=pose_values()))
            controller.takeup(angles)
            preview(tuple(angles.values()))
        except ValueError as exc:
            notice.set(str(exc))

    measured = tk.BooleanVar(win, "travel" in profile)
    ttk.Checkbutton(travel, text="启用实测行程（五路填齐后生效，替代带符号半径）",
                    variable=measured).grid(row=0,columnspan=7,sticky="w")
    ttk.Label(travel, text="每根绳在自然位做标记。分别从自然位量到收、放端点，两个距离均填正数。\n"
              "端点计数填实测绝对值。可在主窗口单路调试，停稳后点对应行的回读按钮。此页不发运动指令。",
              wraplength=700).grid(row=1,columnspan=7,sticky="w",pady=8)
    for i,title in enumerate(("腱 / ID","零位","收端计数","收绳 mm","放端计数","放绳 mm","读取端点")):
        ttk.Label(travel,text=title).grid(row=2,column=i)
    samples = []

    def invalidate(index):
        for var in samples[index]:
            var.set("")

    def endpoint(index, column):
        rows = fields()
        before = pose_values()
        def received(current):
            if win.winfo_exists() and rows == fields() and before == pose_values():
                sid = ids_for(rows)[index]
                samples[index][column].set(current[sid])
                notice.set(f"ID {sid} 已读取计数 {current[sid]}，请填写对应的实际绳长变化。")
        try:
            read_five(gui, rows, received, notice.set)
        except ValueError as exc:
            notice.set(str(exc))

    for j, row in enumerate(cells):
        line = j+3
        header = ttk.Frame(travel)
        header.grid(row=line,column=0,sticky="w")
        ttk.Label(header,text=f"T{j+1} / ").pack(side="left")
        ttk.Label(header,textvariable=row[0]).pack(side="left")
        ttk.Label(travel,textvariable=row[3],width=7).grid(row=line,column=1)
        sid = row[0].get().lstrip("0")
        values = profile.get("travel",{}).get(sid, [""]*4)
        samples.append([tk.StringVar(win,v) for v in values])
        for col,var in enumerate(samples[-1],2):
            ttk.Entry(travel,textvariable=var,width=10).grid(row=line,column=col,padx=4,pady=4)
        buttons = ttk.Frame(travel)
        buttons.grid(row=line,column=6)
        for title,idx in (("读收",0),("读放",2)):
            ttk.Button(buttons,text=title,width=5,command=lambda i=j,k=idx:endpoint(i,k)).pack(side="left")
        for var in (row[0],row[3]):
            var.trace_add("write",lambda *_,i=j:invalidate(i))
    def clear_samples(*_):
        for i in range(5):
            invalidate(i)
    for var in natural:
        var.trace_add("write",clear_samples)
    ttk.Label(travel,text="实测区间内按收、放两个方向分别线性换算，区间外禁止下发。未启用时按旧半径换算。",
              wraplength=690).grid(row=8,columnspan=7,sticky="w",pady=8)

    def capture():
        rows = fields()
        before = pose_values()
        def received(current):
            if not win.winfo_exists() or rows != fields() or before != pose_values():
                return
            for row, sid in zip(cells, ids_for(rows)):
                if row[3].get() != str(current[sid]):
                    row[3].set(current[sid])
            notice.set("已填入五路实测计数，请核对自然姿态和预紧后保存。")
        try:
            read_five(gui, rows, received, notice.set)
        except ValueError as exc:
            notice.set(str(exc))

    def save(verify):
        if gui.job is not None:
            notice.set("请等待本次回读结束。")
            return
        try:
            rows = fields()
            if load(code) != profile:
                raise ValueError("标定文件已变化，请重新打开。")
            data = dict(finger=code, rows=rows, natural_deg=pose_values())
            if measured.get():
                data["travel"] = {sid:[v.get().strip() for v in sample]
                                  for sid,sample in zip(ids_for(rows),samples)}
            elif any(v.get().strip() for sample in samples for v in sample):
                if not messagebox.askyesno("使用旧半径", "未勾选实测行程，保存将丢弃实测端点并使用旧半径。继续？",parent=win,default="no"):
                    return
            if verify:
                data.update(verified_sha256=controller.digest, id21_checked=checked.get())
                angles = reference(code, data)
                targets(controller, code, angles, data)
                if not messagebox.askyesno("确认标定", "已核对当前模型的五条腱路、收放方向、零位和实测行程，且固件限位已配置？\n保存后可申请同步下发。", parent=win, default="no"):
                    return
            if profile.get("verified_sha256"):
                path(code).with_name(f"finger_calibration_{code}_previous.json").write_text(
                    json.dumps(profile,indent=2), encoding="utf8")
            tmp = path(code).with_suffix(".tmp")
            tmp.write_text(json.dumps(data, indent=2), encoding="utf8")
            tmp.replace(path(code))
            win.destroy()
            if preview and verify:
                preview(tuple(angles.values()))
        except (ValueError, OSError, OverflowError) as exc:
            notice.set(str(exc))

    ttk.Button(box, text="回读五路填零位", command=capture).grid(row=9,column=0,columnspan=2)
    if preview:
        ttk.Button(box,text="预览自然姿态",command=show_pose).grid(row=9,column=2,columnspan=3)
    ttk.Button(footer, text="保存草稿并锁定", command=lambda:save(False)).grid(row=2,column=0)
    ttk.Button(footer, text="核对并保存标定", command=lambda:save(True)).grid(row=2,column=1)
    win.transient(parent.winfo_toplevel())
    return win
