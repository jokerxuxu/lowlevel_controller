"""Rotatable right-hand joint selector shared by jogging and position memory."""

from itertools import combinations
from math import cos, hypot, radians, sin
import tkinter as tk


# Joint centres and tips in the Hand assembly frame (mm). +Y faces the palm, +Z points up.
FINGERS = {
    "thumb": ("拇指", (-25.49, 11.60, 71.36), (-46.83, 23.14, 104.04),
              (-56.44, 30.98, 133.91), (-62, 38, 159)),
    "index": ("食指", (-28.02, 1.48, 141.83), (-38.81, 9.70, 183.25),
              (-44.28, 22.63, 204.17), (-47, 35, 220)),
    "middle": ("中指", (-9.07, 0.06, 138.77), (-11.84, 13.16, 185.17),
               (-12.53, 25.54, 212.99), (-13, 38, 229)),
    "ring": ("无名指", (9.57, -1.41, 134.01), (12.68, 10.23, 177.76),
             (13.37, 24.48, 204.11), (15, 39, 216)),
    "little": ("小指", (27.31, 1.48, 127.13), (35.12, 9.72, 162.89),
               (40.40, 18.08, 182.92), (43, 26, 199)),
}
WRIST = (-2.8, 0.9, 66.2)
ORIGIN = (-8, 12, 133)
WRIST_MARKERS = {"wrist_flexion": "屈伸", "wrist_deviation": "侧偏"}
SIDE_MARKERS = {}
JOINTS = {}
for finger, (name, base, middle, end, tip) in FINGERS.items():
    labels = (("腕掌关节 CMC", "掌指关节 MCP", "指间关节 IP") if finger == "thumb" else
              ("掌指关节 MCP", "近端指间关节 PIP", "远端指间关节 DIP"))
    for label, point in zip(labels, (base, middle, end)):
        JOINTS[f"{finger}_{label.split()[-1].lower()}"] = (f"{name} · {label}", point)
    for suffix, title, symbol in (("left", "左摆", "←"), ("right", "右摆", "→")):
        key = f"{finger}_side_{suffix}"
        JOINTS[key] = (f"{name} · {title}", base)
        SIDE_MARKERS[key] = symbol
JOINTS["wrist_flexion"] = ("手腕 · 屈伸", WRIST)
JOINTS["wrist_deviation"] = ("手腕 · 左右侧偏", WRIST)

VIEWS = {"掌心": (12, -9), "手背": (180, 9), "侧面": (90, 0)}
BLUE, TEAL, INK, MUTED = "#1066ae", "#087c78", "#193750", "#4c667c"
BACKGROUND = "#f2f7fb"
HINT = "左拖旋转 · 右拖平移 · 滚轮缩放 · 点「掌心」复位 · 数字为舵机 ID"


def camera(yaw, pitch):
    a, b = radians(yaw), radians(pitch)
    return ((-cos(a), sin(a), 0),
            (-sin(a) * sin(b), -cos(a) * sin(b), cos(b)),
            (sin(a) * cos(b), cos(a) * cos(b), sin(b)))


def spread_markers(points, gap):
    """Separate overlapping markers in screen space, leaving their 3D anchors fixed."""
    placed = {key: list(point) for key, point in points.items()}
    for _ in range(20):
        changed = False
        for a, b in combinations(placed.values(), 2):
            dx, dy = b[0] - a[0], b[1] - a[1]
            distance = hypot(dx, dy)
            if distance >= gap - 0.1:
                continue
            shift = (gap - distance) / 2
            ux, uy = (dx / distance, dy / distance) if distance else (1, 0)
            a[0] -= ux * shift
            a[1] -= uy * shift
            b[0] += ux * shift
            b[1] += uy * shift
            changed = True
        if not changed:
            break
    return placed


class HandDiagram(tk.Canvas):
    def __init__(self, parent, select):
        super().__init__(parent, width=450, height=385, bg=BACKGROUND, highlightthickness=0)
        self.select = select
        self.selected_joints = set()
        self.joint_servos = {}
        self.caption = tk.StringVar(self, HINT)
        self.yaw, self.pitch = VIEWS["掌心"]
        self.zoom = 1
        self.pan = (0, 0)
        self.markers = True
        self.view_width = 0
        self.targets = {}
        self.press = None
        self.dragged = False
        self.pending = None
        self.mesh_error = ""
        self.bind("<Configure>", self.schedule)
        self.bind("<ButtonPress-1>", self.begin)
        self.bind("<ButtonPress-3>", self.begin)
        self.bind("<B1-Motion>", self.drag)
        self.bind("<B3-Motion>", self.drag)
        self.bind("<ButtonRelease-1>", self.release)
        self.bind("<ButtonRelease-3>", self.release)
        self.bind("<MouseWheel>", self.wheel)
        self.bind("<Motion>", self.hover)
        self.bind("<Leave>", lambda _event: self.caption.set(HINT))

    def set_bindings(self, bindings):
        self.joint_servos = {}
        for servo, joint in bindings:
            if joint:
                self.joint_servos.setdefault(joint, []).append(str(servo))

    def schedule(self, _event=None):
        if self.pending is None:
            self.pending = self.after(16, self.draw)

    def project(self, point):
        offset = [value - base for value, base in zip(point, ORIGIN)]
        x, y = (sum(a * b for a, b in zip(row, offset)) for row in self.rotation[:2])
        return self.center[0] + x * self.scale, self.center[1] - y * self.scale

    def draw(self):
        if self.pending is not None:
            self.after_cancel(self.pending)
            self.pending = None
        w, h = self.winfo_width(), self.winfo_height()
        if w < 200 or h < 100:
            return
        self.delete("all")
        self.targets.clear()
        self.view_width = w - 126
        self.rotation = camera(self.yaw, self.pitch)
        self.center = (self.view_width / 2 + 18 + self.pan[0], h / 2 + 7 + self.pan[1])
        self.scale = min((self.view_width - 94) / 126, (h - 42) / 196) * self.zoom
        self.draw_model(self.view_width, h)
        if self.markers:
            self.draw_markers(h)
        self.draw_controls(w, h)

    def draw_model(self, w, h):
        if not self.mesh_error:
            try:
                from hand_mesh import hand_mesh
                pixels = hand_mesh().render(w, h, ORIGIN, self.rotation, self.center,
                                            self.scale, self.selected_joints)
                self.image = tk.PhotoImage(master=self, format="PPM",
                                           data=f"P6\n{w} {h}\n255\n".encode() + pixels)
                self.create_image(0, 0, image=self.image, anchor="nw")
                return
            except Exception as exc:
                # Keep the controller usable if another PC lacks OpenGL or its Python packages.
                self.mesh_error = str(exc) or type(exc).__name__
                print("3D 模型加载失败，使用关节简图。", exc)
        for _, base, middle, end, tip in FINGERS.values():
            path = [self.project(p) for p in (WRIST, base, middle, end, tip)]
            for color, width in (("#98b4c9", 12), ("#d5e4ee", 10)):
                self.create_line(*path, width=width * self.scale, fill=color, capstyle="round", joinstyle="round")

    def text(self, x, y, label, size=14, color=INK, bold=False, anchor="center"):
        self.create_text(x, y, text=label, font=(self.tk.call("font", "actual", "TkDefaultFont", "-family"), -size, "bold" if bold else "normal"),
                         fill=color, anchor=anchor)

    def draw_markers(self, h):
        r = min(14, max(11, round(h / 36)))
        points = {}
        for key, (_, point) in JOINTS.items():
            if key in SIDE_MARKERS or key in WRIST_MARKERS:
                continue
            x, y = self.project(point)
            if 0 < x < self.view_width and 0 < y < h:
                points[key] = (x, y)
        placed = spread_markers(points, 2 * r + 5)
        if abs(cos(radians(self.yaw))) > 0.74 and abs(self.pitch) < 35:
            for name, *_, tip in FINGERS.values():
                x, y = self.project(tip)
                if all(abs(x - px) > 27 or abs(y - 13 - py) > 18 for px, py in placed.values()):
                    self.text(x, y - 13, name, color=MUTED)
        for key, (x, y) in placed.items():
            px, py = points[key]
            if hypot(px - x, py - y) > 3:
                self.create_line(px, py, x, y, width=2, fill="#7492a9")
        for key, (x, y) in placed.items():
            servos = self.joint_servos.get(key, [])
            selected = key in self.selected_joints
            fill = BLUE if selected else TEAL if servos else "white"
            color = "white" if selected or servos else MUTED
            if selected:
                self.create_oval(x-r-4, y-r-4, x+r+4, y+r+4, fill="#cde9ff", outline=BLUE)
            self.create_oval(x-r, y-r, x+r, y+r, fill=fill,
                             outline="white" if servos or selected else "#819db2", width=2)
            if servos:
                self.text(x, y, servos[0] if len(servos) == 1 else f"×{len(servos)}", r+2, color, True)
            else:
                self.create_oval(x-3, y-3, x+3, y+3, fill=color, outline="")
            self.targets[key] = (x, y, r + 2, r + 2)

    def button(self, key, x, y, label, active=False):
        bound = self.joint_servos.get(key)
        fill = BLUE if active else "#d7eeeb" if bound else "white"
        color = "white" if active else "#066862" if bound else INK
        self.create_line(x-13, y, x+13, y, width=27, capstyle="round", fill=fill)
        self.text(x, y, label, 14, color, True)
        self.targets[key] = (x, y, 26, 14)

    def draw_controls(self, w, h):
        self.text(37, 20, "右手简图" if self.mesh_error else "右手 3D", 16, bold=True)
        for i, (name, angles) in enumerate(VIEWS.items()):
            self.button(name, 37, 54 + i * 33, name, (self.yaw, self.pitch) == angles)
        self.button("markers", 37, 162, "隐藏点" if self.markers else "显示点")
        for i, (label, fill) in enumerate((("已选中", BLUE), ("已绑定", TEAL), ("未绑定", "white"))):
            y = h - 61 + 21 * i
            self.create_oval(14, y-5, 24, y+5, fill=fill, outline="#90aabb" if fill == "white" else "")
            self.text(31, y, label, color=MUTED, anchor="w")

        cx = w - 63
        self.create_rectangle(w-126, 0, w, h, fill="#e5eef5", outline="")
        self.text(cx, 19, "手指侧摆", 15, bold=True)
        step = (h - 101) / len(FINGERS)
        for i, (finger, (name, *_)) in enumerate(FINGERS.items()):
            y = 43 + i * step
            self.text(cx, y, name, color=MUTED)
            for side, dx in (("left", -29), ("right", 29)):
                key = f"{finger}_side_{side}"
                servo = self.joint_servos.get(key, [""])[0]
                label = f"← {servo}" if dx < 0 else f"{servo} →"
                self.button(key, cx + dx, y + 23, label.strip(), key in self.selected_joints)
        self.create_line(cx-52, h-68, cx+52, h-68, fill="#c7d8e5")
        self.text(cx, h-51, "手腕", 15, bold=True)
        for (key, label), dx in zip(WRIST_MARKERS.items(), (-29, 29)):
            self.button(key, cx + dx, h - 24, label, key in self.selected_joints)

    def hit(self, event):
        for key, (x, y, rx, ry) in reversed(self.targets.items()):
            in_rail = key in SIDE_MARKERS or key in WRIST_MARKERS
            if in_rail == (event.x >= self.view_width) and abs(event.x - x) <= rx and abs(event.y - y) <= ry:
                return key
        return None

    def hover(self, event):
        key = self.hit(event)
        self.configure(cursor="hand2" if key else "fleur" if event.x < self.view_width else "")
        if key in JOINTS:
            servos = self.joint_servos.get(key)
            info = "舵机 ID " + "、".join(servos) if servos else "未绑定"
            self.caption.set(f"{JOINTS[key][0]}    ·    {info}")
        else:
            self.caption.set(HINT)

    def begin(self, event):
        key = self.hit(event)
        if event.x < self.view_width or key:
            self.press = (event.x, event.y, event.num, key, self.yaw, self.pitch, self.pan)
            self.dragged = False

    def drag(self, event):
        if not self.press:
            return
        x, y, button, key, yaw, pitch, pan = self.press
        dx, dy = event.x - x, event.y - y
        if not self.dragged and dx * dx + dy * dy < 25:
            return
        self.dragged = True
        if x >= self.view_width or key in VIEWS or key == "markers":
            return
        if button == 1:
            self.yaw = (yaw + dx * 0.65) % 360
            self.pitch = max(-75, min(75, pitch + dy * 0.55))
        else:
            self.pan = (pan[0] + dx, pan[1] + dy)
        self.caption.set(HINT)
        self.schedule()

    def release(self, event):
        press, self.press = self.press, None
        if not press or self.dragged or event.num != 1 or press[2] != 1:
            return
        key = press[3]
        if key is None or self.hit(event) != key:
            return
        if key in JOINTS:
            self.select(key)
        elif key in VIEWS:
            self.yaw, self.pitch = VIEWS[key]
            self.pan = (0, 0)
            self.zoom = 1
            self.draw()
        else:
            self.markers = not self.markers
            self.draw()
        self.hover(event)

    def wheel(self, event):
        if event.x >= self.view_width or not event.delta:
            return
        zoom = max(0.7, min(4, self.zoom * (1.15 if event.delta > 0 else 1 / 1.15)))
        ratio = zoom / self.zoom
        cx, cy = self.view_width / 2 + 18, self.winfo_height() / 2 + 7
        self.pan = (self.pan[0] * ratio + (event.x - cx) * (1 - ratio),
                    self.pan[1] * ratio + (event.y - cy) * (1 - ratio))
        self.zoom = zoom
        self.schedule()
