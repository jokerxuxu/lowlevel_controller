"""Render target and simulated poses from the same routed MJCF."""
import tkinter as tk
from tkinter import ttk
from hand_diagram import HandDiagram, VIEWS
from joint_controller import JointController
from simulation_profile import simulation_profile


def joint_names(code):
    suffixes = ("CMC_sway", "CMC", "MCP", "IP") if code == "T" else ("MCP_sway", "MCP", "PIP", "DIP")
    return [code+"_"+s for s in suffixes]


class RoutedImage:
    def __init__(self):
        self.c = JointController(simulation_profile())
        m = self.c.model
        m.vis.global_.offwidth = 800
        m.vis.global_.offheight = 640
        m.vis.quality.offsamples = 2
        self.renderer = self.c.mj.Renderer(m, height=640, width=800)
        self.camera = self.c.mj.MjvCamera()
        self.opt = self.c.mj.MjvOption()
        self.opt.geomgroup[3] = 0
        self.opt.geomgroup[5] = 0
        self.opt.sitegroup[:] = 0
        self.colors = m.tendon_rgba.copy()
        self.frame_ids = [i for i in range(m.ngeom) if m.geom(i).name.startswith("F")]

    def render(self, angles, code='I', mode='全部腱路', full=True, yaw=12, pitch=-9, zoom=1, actual=False):
        import numpy as np
        m, d, mj = self.c.model, self.c.data, self.c.mj
        if actual:
            d.qpos[:] = np.deg2rad([angles[n] for n in self.c.joints])
        else:
            self.c.takeup(angles)
        mj.mj_forward(m,d)
        cam = self.camera
        cam.lookat[:] = [0,0,.206 if full else .306]
        cam.distance = (.57 if full else .325)/zoom
        cam.azimuth, cam.elevation = yaw-90, pitch
        m.tendon_rgba[:] = self.colors
        m.geom_group[self.frame_ids] = 1 if full else 5
        for i,name in enumerate(self.c.tendons):
            if mode != '全部腱路' and not (name.startswith(code+'_') and mode in ('当前手指',name.split('_')[1])):
                m.tendon_rgba[i,3] = 0
        self.renderer.update_scene(d, camera=cam, scene_option=self.opt)
        rgb = self.renderer.render()
        rgb[rgb.max(axis=2)==0] = [240,245,250]
        return rgb


class TargetView(HandDiagram):
    def __init__(self,parent,actual):
        super().__init__(parent,None)
        self.configure(width=330,height=295,bg='#f0f5fa')
        self.actual = actual
        self.engine = None
        self.angles = {}
        self.current = 'I'
        self.filter = tk.StringVar(self,'全部腱路')
        self.filter.trace_add('write',lambda *_:self.schedule())
        self.full = tk.BooleanVar(self,True)
        self.bind('<Button-4>',self.linux_wheel)
        self.bind('<Button-5>',self.linux_wheel)
        self.bind('<Destroy>',self.close)

    def close(self,event):
        if self.pending is not None:
            self.after_cancel(self.pending)
            self.pending = None
        if self.engine:
            self.engine.renderer.close()
            self.engine = None

    def linux_wheel(self,event):
        event.delta=120 if event.num==4 else -120
        self.wheel(event)

    def set_pose(self,code,angles):
        self.current,self.angles=code,angles.copy()
        self.schedule()

    def reset_view(self,name):
        self.yaw,self.pitch=VIEWS[name]
        self.pan,self.zoom=(0,0),1
        self.schedule()

    def draw(self):
        self.pending=None
        w,h=self.winfo_width(),self.winfo_height()
        if min(w,h)<50:return
        self.view_width=w
        self.delete('all')
        try:
            if self.engine is None:self.engine=RoutedImage()
            if self.actual and not self.angles:
                self.angles=dict.fromkeys(self.engine.c.joints,0.)
            rgb=self.engine.render(self.angles,self.current,self.filter.get(),self.full.get(),
                                   self.yaw,self.pitch,self.zoom,self.actual)
            import numpy as np
            scale=min(h/640,w/500)
            rows=np.arange(int(640*scale))/scale
            cols=np.arange(int(800*scale))/scale
            pixels=rgb[rows.astype(int)[:,None],cols.astype(int)]
            header=f'P6\n{len(cols)} {len(rows)}\n255\n'.encode()
            self.image=tk.PhotoImage(master=self,format='PPM',data=header+pixels.tobytes())
            self.create_image(w/2+self.pan[0],h/2+self.pan[1],image=self.image)
        except Exception as exc:
            self.create_text(w/2,h/2,width=w-24,text=f'模型渲染不可用\n{exc}',fill='#a04325')


def add_view(frame,actual=False):
    panel=ttk.Frame(frame)
    col=5 if actual else 2
    panel.grid(row=0,column=col,rowspan=10,sticky='nsew',padx=(10,0))
    frame.columnconfigure(col,weight=1)
    panel.columnconfigure(0,weight=1)
    panel.rowconfigure(1,weight=1)
    bar=ttk.Frame(panel)
    bar.grid(row=0,column=0,sticky='ew')
    view=TargetView(panel,actual)
    view.grid(row=1,column=0,sticky='nsew')
    ttk.Checkbutton(bar,text='含电机架',variable=view.full,command=lambda:view.reset_view('掌心')).pack(side='left')
    ttk.Combobox(bar,textvariable=view.filter,state='readonly',width=9,
                 values=('全部腱路','隐藏') if actual else ('全部腱路','当前手指','T1','T2','T3','T4','T5','隐藏')).pack(side='left')
    for name in reversed(VIEWS):
        ttk.Button(bar,text=name,width=5,command=lambda n=name:view.reset_view(n)).pack(side='right')
    caption='仿真姿态 · 非实测' if actual else '目标姿态 · 非实测'
    ttk.Label(panel,text=caption+'    左键旋转 · 右键平移 · 滚轮缩放').grid(row=2,column=0)
    return view
