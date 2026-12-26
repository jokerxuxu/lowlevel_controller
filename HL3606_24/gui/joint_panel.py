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
        fill(drafts.get(code, ZERO))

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
            mm=controller.takeup(combined(values))
            if demo:
                animate(values)
            else:
                view.set_pose(code,combined(values))
            lines=["目标收绳量 · 正收负放"]
            for t,v in mm.items():
                if t.startswith(code+"_"):
                    lines.append(f"{t}    {v:+.3f} mm")
            output.configure(text="\n".join(lines+["预览使用当前模型，不发送指令。"]))
        except Exception as exc:
            output.configure(text=str(exc))
            return
        if not send:
            return
        if code=="T":
            output.configure(text="旧硬件配置不支持拇指下发")
            return
        hardware=JointController()
        try:
            counts = hardware.positions(angles, gui.joint_mapping)
        except Exception as exc:
            output.configure(text="\n".join(lines + [str(exc)]))
            return
        output.configure(text="\n".join(lines + [str(counts)]))
        if send:
            if view.pending is not None:
                view.after_cancel(view.pending)
            view.draw()
            view.update_idletasks()
            if not messagebox.askokcancel("同步下发", f"下发使用独立旧硬件标定，不使用当前仿真模型。\n{angles}\n目标计数 {counts}", parent=frame):
                return
            selected = code
            def done(ok, msg, failed):
                if ok and not failed:
                    sent[selected] = values
                    plan()
                gui.notice.set(msg)
            gui.restore_pose(counts, done, sync=True)

    update_fields()
    for var in variables:
        var.trace_add('write', edit)
    finger.bind("<<ComboboxSelected>>", switch)
    ttk.Button(frame, text="仅演示动作", command=lambda: plan(demo=True)).grid(row=5, column=0)
    ttk.Button(frame, text="目标归零", command=lambda: fill(ZERO)).grid(row=5, column=1)
    gui.action(frame, "旧硬件标定下发", lambda: plan(send=True)).grid(
        row=7, column=0, columnspan=2, sticky="ew")
    frame.bind("<Map>", lambda event: edit() if event.widget is frame else None)
    return read_targets
