"""Offline forward dynamics. No serial imports or hardware commands."""
import argparse
import json
import math
import time
from pathlib import Path


def run(angles, viewer=False, seconds=1., logfile=None, *, initial=None):
    from hand_sim import HandSim
    import numpy as np
    import csv
    from contextlib import ExitStack
    sim=HandSim.routed()
    c=sim.controller
    initial = initial or {}
    base = c.takeup(initial)
    mm = {n:v-base[n] for n,v in c.takeup(angles).items()}
    start_deg = np.array([float(initial.get(j,0)) for j in c.joints])
    sim.data.qpos[:] = np.deg2rad(start_deg)
    sim.mj.mj_forward(sim.model, sim.data)
    target=np.array([float(angles.get(n,0)) for n in c.joints])
    if not math.isfinite(seconds) or seconds<=0:
        raise ValueError("seconds must be positive")
    dt=sim.model.opt.timestep
    steps=max(1,round(.02/dt))
    with ExitStack() as stack:
        if logfile:
            f=stack.enter_context(open(logfile,'w',newline=''))
            writer=csv.writer(f)
            writer.writerow(['s']+[j+'_deg' for j in c.joints]+[t+'_N' for t in c.tendons])
        if viewer:
            import mujoco.viewer
            win=stack.enter_context(mujoco.viewer.launch_passive(sim.model,sim.data))
            win.cam.azimuth=120
            win.cam.elevation=-15
            win.cam.distance=.62
            win.cam.lookat[:]=[0,0,.21]
        start=time.monotonic()
        obs=sim.observe()
        while viewer or sim.data.time<seconds-dt*.5:
            if viewer and not win.is_running():break
            fraction=min(1.,(sim.data.time+steps*dt)/.35)
            sub=steps if viewer else min(steps,max(1,round((seconds-sim.data.time)/dt)))
            obs=sim.step(start_deg+(target-start_deg)*fraction,sub)
            if logfile:writer.writerow([obs['time_s'],*obs['q_deg'],*obs['tension_N']])
            if viewer:
                win.sync()
                time.sleep(max(0.,start+sim.data.time-time.monotonic()))
    return dict(time_s=obs['time_s'],target_deg=dict(zip(c.joints,target.tolist())),
                simulated_deg=dict(zip(c.joints,obs['q_deg'].tolist())),
                target_takeup_mm=mm, tension_N=dict(zip(c.tendons,obs['tension_N'].tolist())))


def panel(tabs, read_targets=None):
    import tkinter as tk
    from tkinter import ttk
    frame=ttk.Frame(tabs,padding=10)
    tabs.add(frame,text="关节动力学")
    ttk.Label(frame,text="仅仿真 · 角度 ° · 正值收绳 · 未标定").grid(row=0,column=0,columnspan=5)
    from hand_view import add_view
    view=add_view(frame,actual=True)
    frame.rowconfigure(8,weight=1)
    vars={}
    for i,(code,label) in enumerate(zip('IMRLT',['食指','中指','无名指','小指','拇指']),2):
        ttk.Label(frame,text=label).grid(row=i,column=0)
        for j,key in enumerate(['CMC_sway','CMC','MCP','IP'] if code=='T' else ['MCP_sway','MCP','PIP','DIP'],1):
            var=vars[code+'_'+key]=tk.StringVar(frame,'0')
            ttk.Entry(frame,textvariable=var,width=8).grid(row=i,column=j,padx=2,pady=2)
    for j,label in enumerate(['侧摆','MCP / CMC','PIP / MCP','DIP / IP'],1):
        ttk.Label(frame,text=label).grid(row=1,column=j)
    result=ttk.Label(frame,justify='left',wraplength=600)
    result.grid(row=8,column=0,columnspan=5,sticky='w')
    def clear(*_):
        result.configure(text="点击计算，比较目标角与 1 秒后的仿真角。")
        view.set_pose('I',{})
    for var in vars.values():
        var.trace_add('write',clear)
    clear()
    def simulate(show):
        try:
            angles={n:float(v.get()) for n,v in vars.items()}
            initial = {}
            if read_targets:
                import finger_calibration as fc
                from joint_controller import JointController, HERE
                model = JointController(HERE/"routed_profile.json")
                for finger in fc.FINGERS:
                    profile = fc.load(finger)
                    if profile.get("verified_sha256") == model.digest and profile.get("finger") == finger:
                        initial.update(fc.reference(finger,profile))
            out=run(angles,initial=initial)
            view.set_pose('I',out['simulated_deg'])
            out['error']={n:v-angles[n] for n,v in out['simulated_deg'].items()}
            lines=['1 s 仿真角 (°)    |    仿真角 − 目标角 (°)']
            for code in 'IMRLT':
                def fmt(field):
                    return '  '.join(f'{v:.1f}' for n,v in out[field].items() if n.startswith(code+'_'))
                lines.append(f"{code}  {fmt('simulated_deg')}   |   {fmt('error')}")
            result.configure(text='\n'.join(lines))
            if show:
                import subprocess,sys
                subprocess.Popen([sys.executable,str(Path(__file__).resolve()),'--viewer','--angles',json.dumps(angles),
                                  '--initial',json.dumps(initial)])
        except Exception as exc:
            result.configure(text=str(exc))
    if read_targets:
        def transfer():
            try:
                target=read_targets()
                for key,var in vars.items():var.set(str(target.get(key,0)))
                simulate(False)
            except Exception as exc:
                result.configure(text=str(exc))
        ttk.Button(frame,text="读取目标关节角并计算",command=transfer).grid(row=9,column=0,columnspan=5,sticky="ew")
    ttk.Button(frame,text="计算 1 秒",command=lambda:simulate(False)).grid(row=7,column=0,columnspan=2)
    ttk.Button(frame,text="打开 MuJoCo",command=lambda:simulate(True)).grid(row=7,column=2,columnspan=2)
    ttk.Button(frame,text="归零",command=lambda:[v.set('0') for v in vars.values()]).grid(row=7,column=4)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--angles',type=json.loads,default={'I_MCP':20,'I_PIP':30,'I_DIP':15})
    parser.add_argument('--seconds',type=float,default=1.)
    parser.add_argument('--initial',type=json.loads,default={})
    parser.add_argument('--panel',action='store_true')
    parser.add_argument('--viewer',action='store_true')
    parser.add_argument('--log')
    args=parser.parse_args()
    if args.panel:
        from simulation_profile import simulation_version
        model_name = simulation_version()
        if model_name == "V2-wrist":
            parser.error("活动腕请使用 --viewer 或 --angles")
        import tkinter as tk
        from tkinter import ttk
        root=tk.Tk()
        root.title(f'lowlevel · MuJoCo 离线关节控制 · {model_name}')
        tabs=ttk.Notebook(root)
        tabs.pack(fill='both',expand=True)
        panel(tabs)
        root.minsize(920,445)
        root.mainloop()
        raise SystemExit
    print(json.dumps(run(args.angles,args.viewer,args.seconds,args.log,initial=args.initial),indent=2))
