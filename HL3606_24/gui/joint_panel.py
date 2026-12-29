import finger_calibration as calibration
import math
import time
import tkinter as tk
from tkinter import ttk, messagebox
from joint_controller import JointController
from hand_view import add_view, joint_names
from joint_controller import HERE

ZERO = (0., 0., 0., 0.)


def add_joint_panel(gui, tabs):
    frame = ttk.Frame(tabs, padding=10)
    tabs.add(frame, text="目标关节角")
    view = add_view(frame)
    finger = ttk.Combobox(frame, state="readonly", width=14, values=[
        "I 食指", "M 中指", "R 无名指", "L 小指", "T 拇指"])
    finger.current(0)
    finger.grid(row=0, column=0, sticky="w")
    ttk.Label(frame, text="绝对角度 (°)  ·  屈曲为正").grid(row=0, column=1)
    entries, variables = [], []
    drafts, sent = {}, {}
    code = 'I'
    timer = None
    controller = None
    editor = None
    labels=[]
    for i, label in enumerate(["MCP 侧摆", "MCP 屈曲", "PIP 屈曲", "DIP 屈曲"]):
        labels.append(ttk.Label(frame,text=label))
        labels[-1].grid(row=i+1,column=0,pady=3)
        var = tk.StringVar(frame, '0')
        variables.append(var)
        low, high = (-12, 12) if i == 0 else (-20, 95)
        entry = ttk.Spinbox(frame, from_=low, to=high, increment=1, textvariable=var, width=10)
        entry.grid(row=i+1, column=1, sticky="w")
        entries.append(entry)
    output = ttk.Label(frame, justify="left", wraplength=315, anchor="nw")
    output.grid(row=6, column=0, columnspan=2, sticky="nsew", pady=6)
    frame.rowconfigure(6, weight=1)

    def cancel():
        nonlocal timer
        if timer is not None:
            frame.after_cancel(timer)
            timer = None

    def edit(*args):
        nonlocal timer
        cancel()
        timer = frame.after(90, plan)

    def fill(values):
        for var, value in zip(variables, values):
            var.set(str(value))
        plan()

    def natural_pose():
        try:
            fill(tuple(calibration.reference(code, calibration.load(code)).values()) if code != "T" else ZERO)
        except (ValueError, OSError, TypeError) as exc:
            output.configure(text=str(exc))

    def limits():
        return [(-12,12),(-15,40),(-15,75),(-5,60)] if code=='T' else [(-12,12),(-15,75),(-5,90),(-5,65)]

    def update_fields():
        titles = ["CMC 侧摆","CMC 屈曲","MCP 屈曲","IP 屈曲"] if code=="T" else ["MCP 侧摆","MCP 屈曲","PIP 屈曲","DIP 屈曲"]
        for label,entry,title,(lo,hi) in zip(labels,entries,titles,limits()):
            label.configure(text=title)
            entry.configure(from_=lo,to=hi)

    def combined(pose):
        all_values={**drafts,code:pose}
        return {n:float(v) for f,values in all_values.items() for n,v in zip(joint_names(f),values)}

    def read_targets():
        angles=combined([v.get() for v in variables])
        (controller or JointController(HERE/'routed_profile.json')).takeup(angles)
        return angles

    def switch(event):
        nonlocal code
        drafts[code] = [view.angles.get(n,0.) for n in joint_names(code)]
        code = finger.get()[0]
        update_fields()
        if code in drafts:
            fill(drafts[code])
        else:
            natural_pose()

    def animate(target):
        nonlocal timer
        start = time.monotonic()
        origin = sent.get(code, ZERO)
        def tick():
            nonlocal timer
            u = min(1., (time.monotonic()-start)/1.1)
            a = u*u*(3-2*u)
            pose = tuple(x+(y-x)*a for x, y in zip(origin, target))
            view.set_pose(code, combined(pose))
            timer = frame.after(25, tick) if u < 1 else None
        tick()

    def plan(send=False, demo=False):
        nonlocal controller
        cancel()
        try:
            values = tuple(float(v.get()) for v in variables)
            if not all(math.isfinite(v) and lo <= v <= hi for v, (lo, hi) in
                       zip(values, limits())):
                raise ValueError("侧摆范围 −12° 至 12°，屈伸范围 −20° 至 95°")
        except ValueError:
            output.configure(text="角度无效，各行范围为 "+str(limits()))
            return
        angles=dict(zip(joint_names(code),values))
        try:
            if controller is None:
                controller=JointController(HERE/"routed_profile.json")
            controller.takeup(combined(values))
            profile = calibration.load(code) if code != "T" else {}
            mm = (controller.takeup(angles) if code == "T" else
                  calibration.relative_mm(controller, code, angles, profile))
            if demo:
                animate(values)
            else:
                view.set_pose(code,combined(values))
            lines=["相对自然位 · 正收负放" if "natural_deg" in profile else "相对模型零位 · 正收负放"]
            for t,v in mm.items():
                if t.startswith(code+"_"):
                    lines.append(f"{t}    {v:+.3f} mm")
            mode = "实测行程" if "travel" in profile else "半径换算"
            status = mode if profile.get("verified_sha256")==controller.digest else "仅预览，标定未确认"
            output.configure(text="\n".join(lines+[status if code!="T" else "拇指仅预览"]))
        except Exception as exc:
            output.configure(text=str(exc))
            return
        if not send:
            return
        selected = code
        try:
            if editor is not None and editor.winfo_exists():
                raise ValueError("请先保存或关闭标定窗口。")
            counts = calibration.targets(controller, selected, angles, profile)
        except (OSError, ValueError, TypeError, KeyError, IndexError, OverflowError) as exc:
            output.configure(text="\n".join(lines + [str(exc)]))
            return

        def done(ok, msg, failed):
            if ok and not failed:
                sent[selected] = values
                msg += " 仅确认舵机位置，关节角未实测。"
            gui.notice.set(msg)

        def ready(current):
            try:
                if editor is not None and editor.winfo_exists():
                    raise ValueError("请先保存或关闭标定窗口。")
                if selected != code or tuple(float(v.get()) for v in variables) != values:
                    raise ValueError("目标已变化，请重新下发。")
                calibration.check_motion(profile["rows"], current, counts)
                if profile != calibration.load(selected) or counts != calibration.targets(
                        controller, selected, angles, profile):
                    raise ValueError("标定已变化，请重新下发。")
            except (OSError, ValueError, TypeError, KeyError, IndexError, OverflowError) as exc:
                gui.notice.set(str(exc))
                return
            gui.restore_pose(counts, done, sync=True)

        detail = [f"{mode} · 目标角使用模型坐标"] + [f"{name}  {angle:g}°" for name, angle in angles.items()]
        for j, sid in enumerate(calibration.ids_for(profile["rows"]), 1):
            name = f"{selected}_T{j}"
            detail.append(f"{name}  {mm[name]:+.3f} mm   →   ID {sid}  目标 {counts[sid]}")
        detail.append(f"速度参数 {gui.speed.get()}，加速度参数 {gui.acceleration.get()}")
        detail.append("确认后回读五路，检查通过即运动。关节角为开环目标。")
        if messagebox.askyesno("真机同步下发", "\n".join(detail), parent=frame, default="no"):
            calibration.read_five(gui, profile["rows"], ready, gui.notice.set)

    def configure():
        nonlocal editor
        try:
            if editor is not None and editor.winfo_exists():
                editor.lift()
                return
            selected = code
            def preview(values):
                if selected != code:
                    raise ValueError("请先切回正在标定的手指。")
                fill(values)
            editor = calibration.edit_calibration(frame, gui, code, JointController(HERE/"routed_profile.json"), preview)
            editor.bind("<Destroy>", lambda event: edit() if event.widget is editor else None)
        except (OSError, ValueError, TypeError, KeyError, IndexError) as exc:
            output.configure(text=str(exc))

    def compare_index():
        try:
            from index_travel import open_comparison
            open_comparison(frame)
        except (OSError, ValueError, KeyError, IndexError) as exc:
            output.configure(text=str(exc))

    update_fields()
    for var in variables:
        var.trace_add('write', edit)
    finger.bind("<<ComboboxSelected>>", switch)
    ttk.Button(frame, text="仅演示动作", command=lambda: plan(demo=True)).grid(row=5, column=0)
    ttk.Button(frame, text="填入自然位", command=natural_pose).grid(row=5, column=1)
    ttk.Button(frame, text="五腱标定", command=configure).grid(row=7, column=0, sticky="ew")
    gui.action(frame, "真机同步下发", lambda: plan(send=True)).grid(row=7, column=1, sticky="ew")
    ttk.Button(frame,text="02 食指单腱行程对比（离线）",command=compare_index).grid(
        row=8,column=0,columnspan=2,sticky="ew",pady=4)
    frame.bind("<Map>", lambda event: edit() if event.widget is frame else None)
    natural_pose()
    return read_targets
