"""Windows serial control panel for the HL3606_24 firmware."""

from collections import deque
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import re
import sys
import time
import tkinter as tk
from tkinter import font as tkfont
from tkinter import messagebox, scrolledtext, ttk
from typing import Callable

try:
    import serial
except ModuleNotFoundError as exc:
    if exc.name != "serial":
        raise
    # Reuse PlatformIO's pySerial with the desktop Python's Tk.
    core_dir = Path(os.environ.get("PLATFORMIO_CORE_DIR", Path.home() / ".platformio"))
    packages = core_dir / "penv" / "Lib" / "site-packages"
    if not (packages / "serial" / "__init__.py").is_file():
        sys.exit("找不到 pySerial。请运行 python -m pip install pyserial 后重试。")
    sys.path.append(str(packages))
    import serial

from serial.tools import list_ports
from hand_diagram import HandDiagram, JOINTS, SIDE_MARKERS


BAUD_RATE = 115200
SERVO_IDS = range(1, 25)
MAX_POSITION = 4095
DEGREES_PER_COUNT = 360 / 4096
RESTORE_TOLERANCE = int(1 / DEGREES_PER_COUNT)
RESTORE_READ_INTERVAL_MS = 400
RESTORE_READ_TIMEOUT_S = 90
MAX_WAIT_MS = 600000
DEFAULT_JOG_DEGREES = 20
DEFAULT_JOG_COUNTS = round(DEFAULT_JOG_DEGREES / DEGREES_PER_COUNT)
MAX_STEP_DEGREES = 30
MAX_STEP = int(MAX_STEP_DEGREES / DEGREES_PER_COUNT)
MAX_SPEED = 32767
RPM_PER_SPEED_UNIT = 0.732
MAX_ACCELERATION = 254
ACCELERATION_UNIT_DEG_S2 = 8.79
DATA_DIR = Path(__file__).resolve().parent
BG = "#edf2f7"
NAVY = "#15263a"
TEXT = "#1f3247"
MUTED = "#566a80"
FONT = "Noto Sans CJK SC" if sys.platform.startswith("linux") else "Microsoft YaHei UI"
FONT_SIZE = 10 if sys.platform.startswith("linux") else 11
ID_REPORT = re.compile(r"ID (\d+) (?:status=0x([\da-fA-F]{2})|no valid reply)")
SCAN_REPORT = re.compile(r"Scan: (\d+)/24 IDs responded")
FEEDBACK = re.compile(
    r"ID (?P<id>\d+) pos=(?P<position>-?\d+) voltage=(?P<voltage>\d+\.\d)V "
    r"temp=(?P<temperature>\d+)C moving=0x(?P<moving>[\da-fA-F]{2}) "
    r"current_raw=(?P<current>-?\d+) alarm=0x(?P<alarm>[\da-fA-F]{2}) "
    r"status=0x(?P<status>[\da-fA-F]{2})(?: speed_raw=(?P<speed>-?\d+))?"
)
MOTION_ACK = re.compile(r"ACK ID (\d+) target=(\d+) status=0x([\da-fA-F]{2})")
SERVO_ERROR = re.compile(r"ERROR ID (\d+) (.+)")
UNCONFIRMED_MOVE_ERRORS = {
    "could not verify position mode",
    "current setting unconfirmed; target not written",
    "speed unconfirmed; target not written",
    "motion parameters unconfirmed",
    "motion parameters unconfirmed; torque not enabled",
    "TX failed",
}
STOP_REPORT = re.compile(r"(SENT|ERROR) bus ([AB]) torque off")


def read_integer(value, label, minimum, maximum):
    try:
        number = int(value)
    except ValueError:
        raise ValueError(f"{label}请输入整数。") from None
    if not minimum <= number <= maximum:
        raise ValueError(f"{label}范围为 {minimum}～{maximum}。")
    return number


def angle_to_counts(value, label, maximum_degrees=MAX_POSITION * DEGREES_PER_COUNT):
    try:
        angle = float(value)
    except ValueError:
        raise ValueError(f"{label}请输入数值。") from None
    if not math.isfinite(angle) or not 0 <= angle <= maximum_degrees:
        raise ValueError(f"{label}范围为 0～{maximum_degrees:.3f}°。")
    return round(angle / DEGREES_PER_COUNT)


def servo_stopped(feedback):
    return (int(feedback["moving"], 16) & 0x03) == 0 and int(feedback.get("speed") or 0) == 0


def read_joint_row(name, direction, step, joint="", legacy_side=""):
    if not isinstance(name, str) or not name.strip() or direction not in ("正向", "反向"):
        raise ValueError("请输入关节名称并选择方向。")
    if not isinstance(joint, str):
        raise ValueError("请选择示意图上的关节。")
    if f"{joint}_left" in SIDE_MARKERS:
        # 旧版将两侧存为同一个关节，只有明确分过左右的绑定能自动关联。
        suffix = {"左摆": "_left", "右摆": "_right"}.get(legacy_side)
        joint = joint + suffix if suffix else ""
        if joint:
            label = JOINTS[joint][0]
            if name.strip() == label.removesuffix(legacy_side) + "左右摆动":
                name = label
    if joint and joint not in JOINTS:
        raise ValueError("请选择示意图上的关节。")
    return name.strip(), direction, read_integer(str(step), "步长", 1, MAX_STEP), joint


def validate_side_bindings(mapping):
    assigned = set()
    for _, _, _, joint in mapping.values():
        if joint in SIDE_MARKERS:
            if joint in assigned:
                raise ValueError(f"「{JOINTS[joint][0]}」已有舵机绑定。")
            assigned.add(joint)


def parse_steps(text):
    id_range = ("舵机 ID", 1, 24)
    position_range = ("目标位置", 0, MAX_POSITION)
    rules = {
        "read": (id_range,),
        "move": (id_range, position_range),
        "jog": (id_range, ("步长", -MAX_STEP, MAX_STEP)),
        "sync": (position_range,) * len(SERVO_IDS),
        "wait": (("等待毫秒数", 0, MAX_WAIT_MS),),
        "scan": (),
        "stop": (),
    }
    steps = []
    for row, line in enumerate(text.splitlines(), 1):
        fields = line.partition("#")[0].split()
        if not fields:
            continue
        verb, *args = fields
        try:
            if verb not in rules or len(args) != len(rules[verb]):
                raise ValueError("检查指令名称和参数个数。")
            values = [read_integer(arg, *limits) for arg, limits in zip(args, rules[verb])]
            if verb == "jog" and values[1] == 0:
                raise ValueError("点动步长需要非零。")
        except ValueError as exc:
            raise ValueError(f"第 {row} 行。{exc}") from exc
        steps.append(" ".join([verb, *map(str, values)]))
    if not steps:
        raise ValueError("请输入至少一条指令。")
    return steps


def read_saved(path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}
    if not isinstance(data, dict):
        raise ValueError("保存文件格式有误。")
    return data


def read_positions(path):
    records = read_saved(path)
    valid_ids = {str(servo) for servo in SERVO_IDS}
    for name, positions in records.items():
        if not name.strip() or not isinstance(positions, dict) or not positions:
            raise ValueError("位置记录需要名称和至少一路舵机位置。")
        for servo, position in positions.items():
            if servo not in valid_ids or type(position) is not int or not 0 <= position <= MAX_POSITION:
                raise ValueError(f"「{name}」中的舵机 ID 或编码器位置无效。")
    return records


def write_saved(path, data):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    temporary.replace(path)


def dialog(app, title, width, height):
    window = tk.Toplevel(app.root)
    window.title(title)
    window.geometry(f"{width}x{height}")
    window.minsize(width, height)
    window.protocol("WM_DELETE_WINDOW", window.withdraw)
    panel = ttk.Frame(window, padding=16)
    panel.pack(fill="both", expand=True)
    return window, panel


@dataclass
class Job:
    commands: deque[str]
    done: Callable[[bool, str], None] | None
    on_reply: Callable[[str, bool], None] | None
    keep_reading: bool
    retry_moves: bool = False
    follow_up: Callable[[], list[str]] | None = None
    retried_ids: set[str] = field(default_factory=set)
    unconfirmed_ids: list[str] = field(default_factory=list)
    last_message: str = ""
    failures: int = 0


class ServoGUI:
    def __init__(self, root):
        self.root = root
        self.link = None
        self.received = bytearray()
        self.port_options = {}
        self.actions = []
        self.dialogs = {}
        self.feedback_data = {}
        self.motion_targets = {}
        self.job = None
        self.pending = None
        self.timer = None
        self.stop_results = {}
        self.mapping_path = DATA_DIR / "joint_mapping.json"
        self.joint_mapping = {}
        mapping_error = ""
        try:
            mapping = {str(read_integer(servo, "舵机 ID", 1, 24)): read_joint_row(*row)
                       for servo, row in read_saved(self.mapping_path).items()}
            validate_side_bindings(mapping)
            self.joint_mapping = mapping
        except (OSError, ValueError, TypeError) as exc:
            mapping_error = f"读取关节分配失败。{exc}"

        self.port_choice = tk.StringVar(root)
        self.connection = tk.StringVar(root, "串口未连接")
        self.notice = tk.StringVar(root)
        self.scan_status = tk.StringVar(root, "等待扫描")
        self.servo_id = tk.StringVar(root, "1")
        self.target = tk.StringVar(root)
        self.step = tk.StringVar(root, str(DEFAULT_JOG_COUNTS))
        self.speed = tk.StringVar(root, "20")
        self.speed_rpm = tk.StringVar(root, "上限约 14.64 RPM")
        self.speed.trace_add("write", self.show_speed)
        self.acceleration = tk.StringVar(root, "20")
        self.acceleration_display = tk.StringVar(root, "175.8 °/s²")
        self.acceleration.trace_add("write", self.show_acceleration)
        self.feedback = tk.StringVar(root, "请回读选中舵机的位置。")
        self.servo_id.trace_add("write", self.show_feedback)

        root.title("灵巧手 · HL3606 舵机控制台")
        root.geometry("1180x860")
        root.minsize(1000, 800)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.configure_style()
        self.build_window()
        self.set_connected(False)
        self.refresh_ports()
        if mapping_error:
            self.append_log(mapping_error, "error")
            self.notice.set(mapping_error)
        root.after(40, self.poll_serial)

    def configure_style(self):
        style = ttk.Style(self.root)
        style.theme_use("clam")
        for name in ("TkDefaultFont", "TkTextFont"):
            tkfont.nametofont(name, root=self.root).configure(family=FONT, size=FONT_SIZE)
        self.root.option_add("*TCombobox*Listbox.font", "TkTextFont")
        style.configure(".", font="TkDefaultFont", foreground=TEXT)
        line_height = tkfont.nametofont("TkDefaultFont", root=self.root).metrics("linespace")
        style.configure("Treeview", rowheight=line_height + 6)
        style.configure("Treeview.Heading", font=(FONT, FONT_SIZE, "bold"))
        style.configure("TFrame", background=BG)
        style.configure("TLabel", background=BG)
        style.configure("Panel.TFrame", background="white")
        style.configure("Panel.TLabel", background="white")
        style.configure("PanelTitle.TLabel", background="white", font=(FONT, 13, "bold"))
        style.configure("Muted.TLabel", background="white", foreground=MUTED)
        style.configure("Online.TLabel", background="#e2f3ec", foreground="#116747")
        style.configure("Offline.TLabel", background="#fae9ec", foreground="#982e3d")
        style.configure("Alarm.TLabel", background="#fff1d6", foreground="#795008")
        style.configure("Unknown.TLabel", background="#edf2f7", foreground=MUTED)
        style.configure("TButton", padding=(9, 4), width=-8)
        for name, color, hover in (
            ("Primary.TButton", "#176383", "#124e69"),
            ("Stop.TButton", "#a32f40", "#812435"),
        ):
            style.configure(name, background=color, foreground="white", borderwidth=0)
            style.map(name, background=[("disabled", "#dfe5eb"), ("pressed", hover), ("active", hover)],
                      foreground=[("disabled", MUTED), ("!disabled", "white")])

    def build_window(self):
        header = tk.Frame(self.root, bg=NAVY, padx=20, pady=8)
        header.pack(fill="x")
        title = tk.Frame(header, bg=NAVY)
        title.pack(side="left")
        tk.Label(title, text="灵巧手 · 舵机控制台", bg=NAVY, fg="white",
                 font=(FONT, 20, "bold")).pack(anchor="w")
        tk.Label(title, text="HL3606 × 24  /  XIAO ESP32-S3", bg=NAVY, fg="#c6d7e8",
                 font="TkDefaultFont").pack(anchor="w")
        tk.Label(header, textvariable=self.connection, bg="#243b53", fg="white",
                 padx=12, pady=6, font="TkDefaultFont").pack(side="right")

        body = ttk.Frame(self.root, padding=(16, 8))
        body.pack(fill="both", expand=True)
        connection = ttk.Frame(body, style="Panel.TFrame", padding=(12, 6))
        connection.pack(fill="x")
        ttk.Label(connection, text="USB 串口", style="Panel.TLabel").pack(side="left")
        self.port_menu = ttk.Combobox(connection, textvariable=self.port_choice, state="readonly")
        self.port_menu.pack(side="left", fill="x", expand=True, padx=8)
        self.refresh_button = ttk.Button(connection, text="刷新", command=self.refresh_ports)
        self.refresh_button.pack(side="left", padx=(0, 6))
        self.connect_button = ttk.Button(connection, text="连接", command=self.toggle_connection,
                                         style="Primary.TButton")
        self.connect_button.pack(side="left")
        self.action(connection, "停止输出", self.stop, "Stop.TButton").pack(side="left", padx=(6, 0))
        ttk.Label(connection, text=f"{BAUD_RATE} baud", style="Muted.TLabel").pack(side="left", padx=(10, 0))

        speed_panel = ttk.Frame(body, style="Panel.TFrame", padding=(12, 6))
        speed_panel.pack(fill="x", pady=(8, 0))
        ttk.Label(speed_panel, text="速度上限参数", style="Panel.TLabel").pack(side="left")
        ttk.Spinbox(speed_panel, from_=1, to=MAX_SPEED, textvariable=self.speed, width=8).pack(
            side="left", padx=8)
        ttk.Label(speed_panel, textvariable=self.speed_rpm, style="Panel.TLabel").pack(side="left")
        ttk.Label(speed_panel, text="加速度参数", style="Panel.TLabel").pack(side="left", padx=(20, 0))
        ttk.Spinbox(speed_panel, from_=0, to=MAX_ACCELERATION, textvariable=self.acceleration, width=6).pack(
            side="left", padx=8)
        ttk.Label(speed_panel, textvariable=self.acceleration_display, style="Panel.TLabel").pack(side="left")
        ttk.Label(speed_panel, text="下批动作生效", style="Muted.TLabel").pack(side="left", padx=(16, 0))

        tabs = ttk.Notebook(body)
        tabs.pack(fill="both", expand=True, pady=(8, 0))
        scan = ttk.Frame(tabs, style="Panel.TFrame", padding=(12, 8))
        tabs.add(scan, text="总线状态")
        scan_header = ttk.Frame(scan, style="Panel.TFrame")
        scan_header.pack(fill="x", pady=(0, 5))
        ttk.Label(scan_header, text="舵机在线状态", style="PanelTitle.TLabel").pack(side="left")
        ttk.Label(scan_header, textvariable=self.scan_status, style="Muted.TLabel").pack(side="left", padx=12)
        self.action(scan_header, "扫描总线", lambda: self.run(["scan"])).pack(side="right")
        self.action(scan_header, "设置 ID", lambda: self.open_dialog(SetId)).pack(side="right", padx=6)
        statuses = ttk.Frame(scan, style="Panel.TFrame")
        statuses.pack(fill="x")
        self.id_labels = {}
        for servo in SERVO_IDS:
            row, column = divmod(servo - 1, 8)
            statuses.columnconfigure(column, weight=1, uniform="servo")
            label = ttk.Label(statuses, anchor="center", padding=(3, 2))
            label.grid(row=row, column=column, sticky="ew", padx=2, pady=2)
            self.id_labels[servo] = label

        self.hand = HandPanel(self, tabs)
        tabs.insert(0, self.hand, text="手部关节")
        tabs.select(self.hand)
        controls = ttk.Frame(tabs, padding=10)
        tabs.add(controls, text="单路与同步")
        from joint_panel import add_joint_panel
        read_targets = add_joint_panel(self, tabs)
        from routed_control import panel as add_dynamics_panel
        add_dynamics_panel(tabs, read_targets)
        controls.columnconfigure(0, weight=3)
        controls.columnconfigure(1, weight=2)
        single = ttk.Frame(controls, style="Panel.TFrame", padding=(12, 8))
        single.grid(row=0, column=0, sticky="nsew", padx=(0, 4))
        single.columnconfigure(1, weight=1)
        ttk.Label(single, text="单路调节", style="PanelTitle.TLabel").grid(row=0, column=0, sticky="w")
        for row, label, value, minimum, maximum in (
            (1, "舵机 ID", self.servo_id, 1, 24),
            (2, "目标位置", self.target, 0, MAX_POSITION),
            (3, "点动步长", self.step, 1, MAX_STEP),
        ):
            ttk.Label(single, text=label, style="Panel.TLabel").grid(row=row, column=0, sticky="w", pady=2)
            ttk.Spinbox(single, from_=minimum, to=maximum, textvariable=value, width=9).grid(
                row=row, column=1, sticky="ew", padx=8, pady=2
            )
        self.action(single, "回读状态", lambda: self.single("read")).grid(row=1, column=2, sticky="ew", pady=2)
        self.action(single, "移动到目标", lambda: self.single("move"), "Primary.TButton").grid(
            row=2, column=2, sticky="ew", pady=2
        )
        jog = ttk.Frame(single, style="Panel.TFrame")
        jog.grid(row=3, column=2, sticky="ew", pady=2)
        self.action(jog, "−", lambda: self.single("jog", -1)).pack(side="left", fill="x", expand=True)
        self.action(jog, "+", lambda: self.single("jog", 1)).pack(side="left", fill="x", expand=True, padx=(4, 0))
        ttk.Label(single, text="位置和步长单位为编码器计数", style="Muted.TLabel").grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(3, 0)
        )

        status = ttk.Frame(controls, style="Panel.TFrame", padding=(12, 8))
        status.grid(row=0, column=1, sticky="nsew", padx=(4, 0))
        ttk.Label(status, text="最近回读", style="PanelTitle.TLabel").pack(anchor="w")
        ttk.Label(status, textvariable=self.feedback, style="Panel.TLabel", justify="left").pack(
            anchor="w", pady=(4, 8), fill="both", expand=True
        )
        self.action(status, "24 路同步…", lambda: self.open_dialog(SyncPanel), "Primary.TButton").pack(fill="x")
        self.action(status, "停止输出 · 卸力", self.stop, "Stop.TButton").pack(fill="x", pady=(5, 0))

        ttk.Label(body, textvariable=self.notice, foreground=MUTED, wraplength=765).pack(anchor="w", pady=(6, 4))
        log_panel = ttk.Frame(body, style="Panel.TFrame", padding=(10, 6))
        log_panel.pack(fill="x")
        log_header = ttk.Frame(log_panel, style="Panel.TFrame")
        log_header.pack(fill="x", pady=(0, 4))
        ttk.Label(log_header, text="串口日志", style="PanelTitle.TLabel").pack(side="left")
        ttk.Button(log_header, text="指令库", command=lambda: self.open_dialog(CommandLibrary)).pack(side="right")
        ttk.Button(log_header, text="位置记忆", command=lambda: self.open_dialog(PositionMemory)).pack(side="right")
        ttk.Button(log_header, text="关节微调", command=lambda: self.open_dialog(JointJog)).pack(side="right", padx=6)
        self.log = scrolledtext.ScrolledText(log_panel, height=4, width=48, wrap="word", font=("Consolas", FONT_SIZE),
                                             bg="#f6f8fb", fg=TEXT, padx=7, pady=4, relief="flat", state="disabled")
        self.log.pack(fill="both", expand=True)
        self.log.tag_configure("send", foreground="#176383")
        self.log.tag_configure("error", foreground="#a32f40")

    def action(self, parent, label, handler, style="TButton"):
        button = ttk.Button(parent, text=label, command=handler, style=style)
        self.actions.append(button)
        return button

    def append_log(self, line, tag=""):
        follow = self.log.yview()[1] >= 0.99
        self.log.configure(state="normal")
        self.log.insert("end", f"[{time.strftime('%H:%M:%S')}] {line}\n", tag)
        lines = int(self.log.index("end-1c").split(".", 1)[0]) - 1
        if lines > 500:
            self.log.delete("1.0", f"{lines - 499}.0")
        self.log.configure(state="disabled")
        if follow:
            self.log.see("end")

    def refresh_ports(self):
        try:
            ports = sorted(list_ports.comports())
        except OSError as exc:
            self.notice.set(f"读取串口列表失败。{exc}")
            return
        self.port_options = {f"{port.device}    {port.description}": port.device for port in ports}
        self.port_menu.configure(values=list(self.port_options))
        if self.port_choice.get() not in self.port_options:
            self.port_choice.set(next(iter(self.port_options)) if len(ports) == 1 else "")
        self.notice.set("选择 XIAO 所在的 COM 口。" if ports else "未找到串口。插入 XIAO 后点击刷新。")

    def set_connected(self, connected):
        for button in self.actions:
            button.configure(state="normal" if connected else "disabled")
        self.port_menu.configure(state="disabled" if connected else "readonly")
        self.refresh_button.configure(state="disabled" if connected else "normal")
        self.connect_button.configure(text="断开" if connected else "连接")
        self.clear_feedback()
        self.clear_scan()
        self.hand.update_actions()

    def toggle_connection(self):
        if self.link is not None:
            self.disconnect("串口已断开。")
            return
        port = self.port_options.get(self.port_choice.get())
        if not port:
            self.notice.set("请先选择 XIAO 所在的 COM 口。")
            return
        link = serial.Serial(baudrate=BAUD_RATE, timeout=0, write_timeout=0.25)
        link.port = port
        link.dtr = False
        link.rts = False
        try:
            link.open()
        except (serial.SerialException, OSError) as exc:
            self.notice.set(f"无法打开 {port}。请检查连接并关闭 PlatformIO 串口监视器。")
            self.append_log(str(exc), "error")
            return
        self.link = link
        self.connection.set(f"已连接  {port}")
        self.set_connected(True)
        self.run(["scan"])

    def disconnect(self, message):
        if self.link is not None:
            try:
                self.link.close()
            except OSError:
                pass
            self.link = None
        self.finish(False, message)
        self.received.clear()
        self.connection.set("串口未连接")
        self.set_connected(False)
        self.append_log(message)

    def show_speed(self, *_args):
        try:
            speed = read_integer(self.speed.get(), "速度参数", 1, MAX_SPEED)
        except ValueError:
            self.speed_rpm.set(f"请输入 1～{MAX_SPEED} 的整数")
            return
        self.speed_rpm.set(f"上限约 {speed * RPM_PER_SPEED_UNIT:.2f} RPM")

    def show_acceleration(self, *_args):
        try:
            acceleration = read_integer(self.acceleration.get(), "加速度参数", 0, MAX_ACCELERATION)
        except ValueError:
            self.acceleration_display.set(f"请输入 0～{MAX_ACCELERATION} 的整数")
            return
        self.acceleration_display.set(
            f"{acceleration * ACCELERATION_UNIT_DEG_S2:g} °/s²"
            if acceleration else "舵机最大加速度")

    def restore_pose(self, positions, done, *, pause_ms=0, on_read=None, on_verify=None,
                     sync=False, verify_positions=None):
        commands = [f"wait {pause_ms}"] if pause_ms else []
        if sync:
            commands.append("sync " + " ".join(str(positions.get(str(i), "-")) for i in SERVO_IDS))
        else:
            commands.extend(f"move {servo} {positions[servo]}" for servo in sorted(positions, key=int))

        # 重叠动作只等本批下发回执。到停稳点再核对各路最后一次下发的目标。
        targets = positions if verify_positions is None else verify_positions
        if not targets:
            return self.run(commands, lambda ok, message: done(ok, message, ()), retry_moves=not sync)

        servos = sorted(targets, key=int)
        pending = set(servos)
        readings = {}
        failures = {}
        off_target = set()
        deadline = None
        checked = False

        def check_reading(command, ok):
            if not command.startswith("read "):
                return
            servo = command.split()[1]
            feedback = self.feedback_data.get(int(servo)) if ok else None
            actual = int(feedback["position"]) if feedback else -1
            measured = 0 <= actual <= MAX_POSITION
            already_read = servo in readings
            previous = readings.get(servo)
            readings[servo] = feedback if measured else None
            if on_read is not None:
                on_read(servo, actual if measured else None)

            if not measured:
                if not already_read or previous is not None:
                    return
                failures[servo] = "连续两次无有效位置回读"
            elif int(feedback["alarm"], 16) or int(feedback["status"], 16):
                failures[servo] = f"告警 0x{feedback['alarm']}，状态 0x{feedback['status']}"
            elif not servo_stopped(feedback):
                return
            elif abs(actual - targets[servo]) > RESTORE_TOLERANCE:
                if (previous is None or not servo_stopped(previous)
                        or abs(actual - int(previous["position"])) > RESTORE_TOLERANCE):
                    return
                failures[servo] = "舵机已停止，角度偏离目标"
                off_target.add(servo)
            pending.remove(servo)

        def read_remaining():
            nonlocal deadline, checked
            if verify_positions is not None and self.job.unconfirmed_ids:
                return []
            now = time.monotonic()
            if deadline is None:
                deadline = now + RESTORE_READ_TIMEOUT_S
                if on_verify is not None:
                    on_verify()
            if not pending or now >= deadline:
                failures.update(dict.fromkeys(pending, "等待到位超时"))
                checked = True
                return []
            return [f"wait {RESTORE_READ_INTERVAL_MS}", *(f"read {servo}" for servo in servos if servo in pending)]

        def complete(_ok, message):
            if not checked:
                done(False, f"恢复中断。{message}", ())
                return
            failed_ids = tuple(servo for servo in servos if servo in failures)
            for servo in failed_ids:
                target = targets[servo] * DEGREES_PER_COUNT
                feedback = readings.get(servo)
                actual = f"实测 {int(feedback['position']) * DEGREES_PER_COUNT:.3f}°" if feedback else "无有效回读"
                self.append_log(f"恢复 ID {servo} · 目标 {target:.3f}° · {actual}。{failures[servo]}。", "error")
            arrived = len(targets) - len(failed_ids)
            issues = f"需核对 ID {'、'.join(failed_ids)}。" if failed_ids else ""
            stopped = len(off_target) == len(failed_ids)
            done(stopped, f"已确认到位 {arrived}/{len(targets)} 路。{issues}", failed_ids)

        return self.run(commands, complete, check_reading, retry_moves=not sync, follow_up=read_remaining)

    def run(self, commands, done=None, on_reply=None, keep_reading=False, *, retry_moves=False, follow_up=None):
        if self.link is None:
            self.notice.set("请先连接串口。")
            return False
        if self.job is not None:
            self.notice.set("当前操作正在进行。可点击「停止输出」取消后续指令。")
            return False
        commands = list(commands)
        if any(command.startswith(("move ", "jog ", "sync ")) for command in commands):
            try:
                speed = read_integer(self.speed.get(), "速度参数", 1, MAX_SPEED)
                acceleration = read_integer(self.acceleration.get(), "加速度参数", 0, MAX_ACCELERATION)
            except ValueError as exc:
                self.notice.set(str(exc))
                return False
            # 每批运动前重发设置，固件重启或串口重连后也使用界面选定的参数。
            commands.insert(0, f"speed {speed} {acceleration}")
        self.job = Job(deque(commands), done, on_reply, keep_reading, retry_moves=retry_moves, follow_up=follow_up)
        self.advance()
        return self.job is not None

    def advance(self):
        self.timer = None
        if not self.job.commands and self.job.follow_up is not None:
            self.job.commands.extend(self.job.follow_up())
        if not self.job.commands:
            message = self.job.last_message or "序列运行完成。"
            if self.job.unconfirmed_ids:
                ids = "、".join(sorted(self.job.unconfirmed_ids, key=int))
                message = f"ID {ids} 的目标未确认，请查看串口日志。"
            elif self.job.failures:
                message = f"回读结束，{self.job.failures} 路无有效回执。"
            self.finish(self.job.failures == 0, message)
            return
        command = self.job.commands.popleft()
        if command.startswith("wait "):
            delay = int(command.split()[1])
            self.notice.set(f"序列等待 {delay} 毫秒。")
            self.timer = self.root.after(delay, self.advance)
            return
        self.pending = command
        if command == "scan":
            self.clear_scan()
            self.scan_status.set("正在扫描…")
        # The final help line marks the end of the one or two stop reports.
        payload = (command + ("\nhelp" if command == "stop" else "") + "\n").encode("ascii")
        if command == "stop":
            self.stop_results.clear()
        try:
            if self.link.write(payload) != len(payload):
                raise serial.SerialTimeoutException("指令未完整发送")
        except (serial.SerialException, OSError) as exc:
            self.disconnect(f"发送失败。{exc}")
            return
        self.append_log(f"发送  {command}", "send")
        label = "同步下发目标" if command.startswith("sync ") else command
        self.notice.set(f"等待回执 · {label}")
        self.timer = self.root.after(3000, self.reply_timeout)

    def reply_timeout(self):
        self.timer = None
        verb = self.pending.split()[0]
        retry_move = self.job.retry_moves and verb == "move"
        verify_read = self.job.follow_up is not None and verb == "read"
        if retry_move or verify_read:
            message = f"{self.pending} 等待回执超时。"
            self.append_log(message, "error")
            self.complete_step(False, message, retryable=retry_move)
            return
        if verb == "scan":
            self.scan_status.set("扫描回执超时")
        self.finish(False, f"等待回执超时。{verb}")

    def finish(self, ok, message):
        if self.timer is not None:
            self.root.after_cancel(self.timer)
            self.timer = None
        job, self.job = self.job, None
        self.pending = None
        self.notice.set(message)
        if job is not None and job.done is not None:
            job.done(ok, message)

    def complete_step(self, ok, message, *, retryable=False):
        command, self.pending = self.pending, None
        if self.timer is not None:
            self.root.after_cancel(self.timer)
            self.timer = None
        job = self.job
        if job.on_reply is not None:
            job.on_reply(command, ok)
        if not ok:
            if job.retry_moves and command.startswith("move "):
                servo = command.split()[1]
                if retryable and servo not in job.retried_ids:
                    job.retried_ids.add(servo)
                    job.commands.append(command)
                    self.append_log(f"ID {servo} 的目标未确认，将自动补发一次。")
                else:
                    job.unconfirmed_ids.append(servo)
                    job.failures += 1
            elif job.keep_reading:
                job.failures += 1
            elif job.follow_up is None or not command.startswith("read "):
                self.finish(False, message)
                return
        job.last_message = message
        self.timer = self.root.after(0, self.advance)

    def stop(self):
        if self.pending == "stop":
            if self.job.commands:
                self.job.commands.clear()
                if self.job.done is not None:
                    self.job.done(False, "已取消后续指令。")
                    self.job.done = None
            return
        if self.job is not None:
            if self.pending == "scan":
                self.scan_status.set("扫描已取消")
            self.finish(False, "已取消后续指令。")
        self.run(["stop"])

    def single(self, verb, sign=1):
        try:
            servo = read_integer(self.servo_id.get(), "舵机 ID", 1, 24)
            command = f"{verb} {servo}"
            if verb == "move":
                command += f" {read_integer(self.target.get(), '目标位置', 0, MAX_POSITION)}"
            elif verb == "jog":
                command += f" {sign * read_integer(self.step.get(), '点动步长', 1, MAX_STEP)}"
        except ValueError as exc:
            self.notice.set(str(exc))
            return
        self.run([command])

    def clear_scan(self):
        self.scan_status.set("等待扫描")
        for servo, label in self.id_labels.items():
            label.configure(text=f"{servo:02d} 未查", style="Unknown.TLabel")

    def mark_servo(self, servo, state):
        if servo not in self.id_labels:
            return
        text, style = {
            "online": ("在线", "Online.TLabel"),
            "alarm": ("告警", "Alarm.TLabel"),
            "offline": ("无应答", "Offline.TLabel"),
        }[state]
        self.id_labels[servo].configure(text=f"{servo:02d} {text}", style=style)

    def clear_feedback(self):
        self.feedback_data.clear()
        self.motion_targets.clear()
        self.hand.angle_edited = False
        self.show_feedback()

    def show_feedback(self, *_args):
        if hasattr(self, "hand"):
            self.hand.show_feedback()
        try:
            servo = int(self.servo_id.get())
        except ValueError:
            servo = None
        data = self.feedback_data.get(servo)
        if data is None:
            self.feedback.set("请回读选中舵机的位置。")
            return
        position = int(data["position"])
        speed_text = "速度回读需更新固件"
        if data.get("speed") is not None:
            speed_text = f"本次回读速度 {int(data['speed']) * RPM_PER_SPEED_UNIT:g} RPM"
        self.feedback.set(
            f"ID {servo} · {position} 计数 / {position * 360 / 4096:.2f}°\n"
            f"{data['voltage']} V   {data['temperature']} °C   相电流 {int(data['current']) * 6.5:g} mA\n"
            f"{speed_text}\n"
            f"运动 0x{data['moving']}   告警 0x{data['alarm']}   状态 0x{data['status']}"
        )

    def save_joint_mapping(self, mapping):
        try:
            validate_side_bindings(mapping)
            write_saved(self.mapping_path, mapping)
        except (OSError, ValueError) as exc:
            self.notice.set(f"保存关节分配失败。{exc}")
            return False
        self.joint_mapping = mapping
        self.hand.refresh()
        joints = self.dialogs.get(JointJog)
        if joints is not None:
            joints.refresh()
        memory = self.dialogs.get(PositionMemory)
        if memory is not None:
            memory.refresh_bindings()
        return True

    def receive_line(self, line):
        is_error = line.startswith("ERROR") or "no valid reply" in line
        self.append_log(line, "error" if is_error else "")
        verb, *args = self.pending.split() if self.pending else ("",)
        id_report = ID_REPORT.fullmatch(line)
        scan_report = SCAN_REPORT.fullmatch(line)
        feedback = FEEDBACK.fullmatch(line)
        if id_report and verb == "scan":
            servo, status = int(id_report[1]), id_report[2]
            state = "offline" if status is None else ("alarm" if int(status, 16) else "online")
            self.mark_servo(servo, state)
            if state == "offline":
                self.feedback_data.pop(servo, None)
                self.motion_targets.pop(servo, None)
                self.show_feedback()
        if feedback:
            data = feedback.groupdict()
            servo = int(data["id"])
            self.feedback_data[servo] = data
            healthy = data["alarm"] == "00" and data["status"] == "00"
            self.mark_servo(servo, "online" if healthy else "alarm")
            self.show_feedback()
        if not self.pending:
            return
        if verb == "stop":
            report = STOP_REPORT.fullmatch(line)
            if report:
                result, bus = report.groups()
                self.stop_results[bus] = result == "SENT"
            elif line == "help" and self.stop_results:
                ok = all(self.stop_results.values())
                self.complete_step(ok, "已下发卸力指令。" if ok else "总线卸力指令发送失败，查看日志。")
            return
        if line.startswith("ERROR"):
            if (verb == "sync" and "-" in args
                    and line == f"ERROR ID {args.index('-') + 1} expects position 0..4095"):
                self.complete_step(False, "当前固件不支持部分舵机同步。请更新固件，或将同步连线改为重叠。")
                return
            retryable = False
            servo_error = SERVO_ERROR.fullmatch(line) if self.job.retry_moves else None
            if servo_error:
                servo, reason = servo_error.groups()
                if verb not in ("move", "read") or servo != args[0]:
                    return
                retryable = (reason in UNCONFIRMED_MOVE_ERRORS
                             or reason == f"torque enable unconfirmed; use read {servo}")
            if verb == "read" and line == f"ERROR ID {args[0]} no valid feedback":
                servo = int(args[0])
                self.feedback_data.pop(servo, None)
                self.mark_servo(servo, "offline")
                self.show_feedback()
            self.complete_step(False, line, retryable=retryable)
        elif verb == "speed" and len(args) == 2 and line == f"OK SPEED {args[0]} ACC {args[1]}":
            self.complete_step(True, "ESP32 已接收速度上限和加速度，舵机参数见 MOTION 回读。")
        elif verb == "scan" and scan_report:
            message = f"{scan_report[1]} / 24 有应答"
            self.scan_status.set(message)
            self.complete_step(True, message)
        elif verb == "read" and feedback and feedback["id"] == args[0]:
            self.complete_step(True, f"已回读 ID {args[0]} 的状态。")
        elif verb in ("move", "jog"):
            ack = MOTION_ACK.fullmatch(line)
            if ack and ack[1] == args[0] and (verb == "jog" or ack[2] == args[1]):
                ok = int(ack[3], 16) == 0
                if ok:
                    self.motion_targets[int(ack[1])] = int(ack[2])
                    self.hand.show_feedback()
                self.complete_step(ok, f"ID {ack[1]} 已应答，目标 {ack[2]}。" if ok else line)
            elif line.startswith(f"SENT ID {args[0]} target="):
                self.complete_step(False, f"ID {args[0]} 目标已发送，舵机回执缺失。请回读状态。",
                                   retryable=True)
        elif verb == "sync" and line == ("SENT sync selected" if "-" in args else "SENT sync ID 1..24"):
            targets = {i: int(value) for i, value in zip(SERVO_IDS, args) if value != "-"}
            self.motion_targets.update(targets)
            self.hand.show_feedback()
            self.complete_step(True, f"{len(targets)} 路目标已下发，可回读核对实际位置。")
        elif verb == "id" and line.startswith(f"OK ID {args[0]} -> {args[1]} on bus A, "):
            self.clear_feedback()
            self.clear_scan()
            self.complete_step(True, f"主 ID 已改为 {args[1]}。请重上电核对，副 ID 见日志。")

    def poll_serial(self):
        if self.link is not None:
            try:
                self.received.extend(self.link.read(min(self.link.in_waiting, 8192)))
            except (serial.SerialException, OSError) as exc:
                self.disconnect(f"串口连接中断。{exc}")
            else:
                lines = self.received.split(b"\n")
                self.received = lines.pop()
                for raw in lines:
                    line = raw.decode("utf-8", errors="replace").strip()
                    if line:
                        self.receive_line(line)
                if len(self.received) > 8192:
                    self.received.clear()
        self.root.after(40, self.poll_serial)

    def open_dialog(self, factory):
        if factory not in self.dialogs:
            self.dialogs[factory] = factory(self)
        window = self.dialogs[factory].window
        window.deiconify()
        window.lift()

    def close(self):
        self.disconnect("串口已断开。")
        self.root.destroy()


class HandPanel(ttk.Frame):
    def __init__(self, app, parent):
        super().__init__(parent, style="Panel.TFrame", padding=10)
        self.app = app
        self.selected_joint = "index_mcp"
        self.active_servo = None
        self.binding_ids = []
        self.joint_choice = tk.StringVar(self)
        self.binding_choice = tk.StringVar(self)
        self.servo_id = tk.StringVar(self)
        self.name = tk.StringVar(self)
        self.direction = tk.StringVar(self, "正向")
        self.step_angle = tk.StringVar(self, str(DEFAULT_JOG_DEGREES))
        self.angle = tk.StringVar(self)
        self.slider_angle = tk.DoubleVar(self, 0)
        self.angle_edited = False
        self.angle.trace_add("write", self.angle_changed)
        self.measured = tk.StringVar(self)
        self.status = tk.StringVar(self, "选择关节并保存舵机绑定。")
        self.columnconfigure(0, weight=1)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)

        picture = ttk.Frame(self, style="Panel.TFrame")
        picture.grid(row=0, column=0, sticky="nsew", padx=(0, 12))
        self.diagram = HandDiagram(picture, self.select_joint)
        self.diagram.pack(fill="both", expand=True)
        ttk.Label(picture, textvariable=self.diagram.caption, style="Muted.TLabel",
                  anchor="center", width=1).pack(fill="x", pady=(4, 0))

        form = ttk.Frame(self, style="Panel.TFrame")
        form.grid(row=0, column=1, sticky="nsew")
        form.columnconfigure(1, weight=1)
        ttk.Label(form, text="选中关节", style="Panel.TLabel").grid(row=0, column=0, sticky="w", pady=3)
        joint_menu = ttk.Combobox(form, textvariable=self.joint_choice,
                                  values=[row[0] for row in JOINTS.values()], state="readonly", width=27)
        joint_menu.grid(row=0, column=1, sticky="ew", padx=(8, 0), pady=3)
        joint_menu.bind("<<ComboboxSelected>>", lambda _event: self.select_joint(list(JOINTS)[joint_menu.current()]))
        ttk.Label(form, text="已绑定舵机", style="Panel.TLabel").grid(row=1, column=0, sticky="w", pady=3)
        self.bindings = ttk.Combobox(form, textvariable=self.binding_choice, state="readonly", width=27)
        self.bindings.grid(row=1, column=1, sticky="ew", padx=(8, 0), pady=3)
        self.bindings.bind("<<ComboboxSelected>>", self.select_binding)

        binding = ttk.Frame(form, style="Panel.TFrame")
        binding.grid(row=2, column=0, columnspan=2, sticky="ew", pady=(5, 0))
        binding.columnconfigure(3, weight=1)
        ttk.Label(binding, text="舵机 ID", style="Panel.TLabel").grid(row=0, column=0, sticky="w")
        ttk.Spinbox(binding, from_=1, to=24, textvariable=self.servo_id, width=5).grid(row=0, column=1, padx=8)
        ttk.Label(binding, text="点动方向", style="Panel.TLabel").grid(row=0, column=2, sticky="w")
        ttk.Combobox(binding, textvariable=self.direction, values=("正向", "反向"), state="readonly",
                     width=7).grid(row=0, column=3, sticky="ew", padx=(8, 0))
        ttk.Label(binding, text="绑定名称", style="Panel.TLabel").grid(row=1, column=0, sticky="w", pady=5)
        ttk.Entry(binding, textvariable=self.name).grid(row=1, column=1, columnspan=3, sticky="ew", padx=(8, 0))
        buttons = ttk.Frame(form, style="Panel.TFrame")
        buttons.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(0, 6))
        ttk.Button(buttons, text="保存绑定", command=self.save).pack(side="left")
        self.add_binding = ttk.Button(buttons, text="新增绑定", command=self.new_binding)
        self.add_binding.pack(side="left", padx=6)
        ttk.Button(buttons, text="解除绑定", command=self.remove).pack(side="left")
        ttk.Separator(form).grid(row=4, column=0, columnspan=2, sticky="ew", pady=5)

        ttk.Label(form, text="舵机目标角度 (°)", style="PanelTitle.TLabel").grid(
            row=5, column=0, columnspan=2, sticky="w", pady=(2, 4)
        )
        angle_controls = ttk.Frame(form, style="Panel.TFrame")
        angle_controls.grid(row=6, column=0, columnspan=2, sticky="ew")
        ttk.Entry(angle_controls, textvariable=self.angle, width=10, font=(FONT, 12, "bold")).pack(side="left")
        self.motion_buttons = [
            app.action(angle_controls, "读取并填入", lambda: self.request("read")),
            app.action(angle_controls, "发送角度", lambda: self.request("move"), "Primary.TButton"),
        ]
        for button in self.motion_buttons:
            button.pack(side="left", padx=(6, 0))
        self.scale = ttk.Scale(form, from_=0, to=MAX_POSITION * DEGREES_PER_COUNT,
                               variable=self.slider_angle, command=lambda value: self.angle.set(f"{float(value):.3f}"))
        self.scale.bind("<Button-1>", self.seek_angle)
        self.scale.bind("<B1-Motion>", self.seek_angle)
        self.scale.grid(row=7, column=0, columnspan=2, sticky="ew", pady=(4, 0))
        ttk.Label(form, text="0～359.912° · 点击或拖动滑条后，点「发送角度」执行", style="Muted.TLabel").grid(
            row=8, column=0, columnspan=2, sticky="w"
        )
        jog = ttk.Frame(form, style="Panel.TFrame")
        jog.grid(row=9, column=0, columnspan=2, sticky="ew", pady=7)
        ttk.Label(jog, text="点动步长 (°)", style="Panel.TLabel").pack(side="left")
        ttk.Entry(jog, textvariable=self.step_angle, width=7).pack(side="left", padx=6)
        for label, sign in (("−", -1), ("+", 1)):
            button = app.action(jog, label, lambda delta=sign: self.request("jog", delta))
            button.pack(side="left", padx=(0, 5))
            self.motion_buttons.append(button)
        ttk.Label(jog, text=f"上限 {MAX_STEP_DEGREES}°", style="Muted.TLabel").pack(side="left", padx=(4, 0))
        ttk.Label(form, textvariable=self.measured, style="Panel.TLabel", wraplength=405).grid(
            row=10, column=0, columnspan=2, sticky="w", pady=(1, 4)
        )
        ttk.Label(form, textvariable=self.status, style="Muted.TLabel", wraplength=405).grid(
            row=11, column=0, columnspan=2, sticky="w"
        )
        self.servo_id.trace_add("write", lambda *_args: self.update_actions())
        self.refresh()

    def select_joint(self, joint):
        self.selected_joint = joint
        self.refresh()
        self.status.set("可填写或修改当前关节的舵机 ID。" if joint in SIDE_MARKERS
                        else "选择已绑定舵机调节，或新增一个舵机绑定。")

    def refresh(self):
        self.joint_choice.set(JOINTS[self.selected_joint][0])
        self.diagram.selected_joints = {self.selected_joint}
        self.diagram.set_bindings((servo, row[3]) for servo, row in self.app.joint_mapping.items())
        self.diagram.draw()
        self.binding_ids = sorted((servo for servo, row in self.app.joint_mapping.items()
                                   if row[3] == self.selected_joint), key=int)
        self.add_binding.configure(state="disabled" if self.selected_joint in SIDE_MARKERS else "normal")
        self.bindings.configure(values=[f"ID {servo} · {self.app.joint_mapping[servo][0]}"
                                        for servo in self.binding_ids])
        if self.binding_ids:
            chosen = self.active_servo if self.active_servo in self.binding_ids else self.binding_ids[0]
            self.bindings.current(self.binding_ids.index(chosen))
            self.select_binding()
        else:
            self.new_binding()

    def select_binding(self, _event=None):
        self.active_servo = self.binding_ids[self.bindings.current()]
        name, direction, step, _joint = self.app.joint_mapping[self.active_servo]
        self.servo_id.set(self.active_servo)
        self.name.set(name)
        self.direction.set(direction)
        self.step_angle.set(f"{step * DEGREES_PER_COUNT:.3f}")
        self.angle_edited = False
        self.app.servo_id.set(self.active_servo)
        self.show_feedback()
        self.update_actions()

    def new_binding(self):
        self.active_servo = None
        self.binding_choice.set("")
        if self.selected_joint in SIDE_MARKERS:
            self.servo_id.set("")
        else:
            free = next((servo for servo in SERVO_IDS if str(servo) not in self.app.joint_mapping), 1)
            self.servo_id.set(str(free))
        self.name.set(JOINTS[self.selected_joint][0])
        self.direction.set("正向")
        self.step_angle.set(str(DEFAULT_JOG_DEGREES))
        self.angle.set("")
        self.angle_edited = False
        self.show_feedback()
        self.update_actions()

    def bound_servo(self):
        row = self.app.joint_mapping.get(self.active_servo)
        if row and row[3] == self.selected_joint and self.servo_id.get() == self.active_servo:
            return self.active_servo
        return None

    def update_actions(self):
        state = "normal" if self.app.link is not None and self.bound_servo() else "disabled"
        for button in self.motion_buttons:
            button.configure(state=state)

    def step_counts(self):
        counts = angle_to_counts(self.step_angle.get(), "点动步长", MAX_STEP_DEGREES)
        if counts == 0:
            raise ValueError("点动步长至少为 0.088°。")
        return counts

    def save(self):
        try:
            servo = str(read_integer(self.servo_id.get(), "舵机 ID", 1, 24))
            row = read_joint_row(self.name.get(), self.direction.get(), self.step_counts(), self.selected_joint)
        except ValueError as exc:
            self.status.set(str(exc))
            return
        if servo in self.app.joint_mapping and servo != self.active_servo:
            self.status.set("该 ID 已有绑定，请在「关节微调」中选择对应行编辑。")
            return
        mapping = self.app.joint_mapping.copy()
        if self.active_servo is not None:
            del mapping[self.active_servo]
        mapping[servo] = row
        if self.app.save_joint_mapping(mapping):
            self.bindings.current(self.binding_ids.index(servo))
            self.select_binding()
            self.status.set(f"已保存 ID {servo} 的关节绑定。")
        else:
            self.status.set(self.app.notice.get())

    def remove(self):
        if self.active_servo is None:
            self.status.set("请选择要解除的舵机绑定。")
            return
        mapping = self.app.joint_mapping.copy()
        del mapping[self.active_servo]
        if self.app.save_joint_mapping(mapping):
            self.status.set("已解除选中的舵机绑定。")
        else:
            self.status.set(self.app.notice.get())

    def seek_angle(self, event):
        # Suppress Tk's one-degree auto-repeat on the trough, including while dragging.
        if (event.type == tk.EventType.Motion or not self.angle.get()
                or not self.scale.identify(event.x, event.y).endswith("slider")):
            self.scale.set(self.scale.get(event.x, event.y))
        return "break"

    def angle_changed(self, *_args):
        self.angle_edited = True
        try:
            value = float(self.angle.get().strip() or 0)
        except ValueError:
            return
        if 0 <= value <= MAX_POSITION * DEGREES_PER_COUNT:
            self.slider_angle.set(value)

    def show_feedback(self):
        if self.active_servo is None:
            self.measured.set("角度以舵机轴编码器为准。")
            return
        servo = int(self.active_servo)
        data = self.app.feedback_data.get(servo)
        # The first read after a move can still be in transit. Keep the setpoint
        # separate from measured position and protect newer edits from late replies.
        if not self.angle_edited:
            counts = self.app.motion_targets.get(servo)
            if counts is None and data:
                counts = int(data["position"])
            value = (f"{counts * DEGREES_PER_COUNT:.3f}"
                     if counts is not None and 0 <= counts <= MAX_POSITION else "")
            if self.angle.get() != value:
                self.angle.set(value)
                self.angle_edited = False
        if data is None:
            self.measured.set(f"ID {self.active_servo} · 点击「读取并填入」查看实测角度。")
        else:
            angle = int(data["position"]) * DEGREES_PER_COUNT
            speed_text = "速度回读需更新固件"
            if data.get("speed") is not None:
                speed_text = f"本次回读速度 {int(data['speed']) * RPM_PER_SPEED_UNIT:g} RPM"
            self.measured.set(f"ID {self.active_servo} 最近回读 {angle:.3f}° · {data['position']} 计数\n"
                              f"{data['voltage']} V  {data['temperature']} °C  "
                              f"运动 0x{data['moving']}  告警 0x{data['alarm']}\n{speed_text}")

    def request(self, verb, sign=1):
        servo = self.bound_servo()
        if servo is None:
            self.status.set("请先保存当前舵机绑定。")
            return
        try:
            command = f"{verb} {servo}"
            if verb == "move":
                command += f" {angle_to_counts(self.angle.get(), '目标角度')}"
            elif verb == "jog":
                direction = self.direction.get()
                command += f" {sign * self.step_counts() * (-1 if direction == '反向' else 1)}"
        except ValueError as exc:
            self.status.set(str(exc))
            return
        joint = self.selected_joint

        def done(ok, text):
            if self.selected_joint == joint and self.bound_servo() == servo:
                if ok and verb == "read":
                    self.app.motion_targets.pop(int(servo), None)
                    self.show_feedback()
                self.status.set(text)

        commands = [command] if verb == "read" else [command, f"read {servo}"]
        self.status.set(f"等待 ID {servo} 的回执。")
        if self.app.run(commands, done):
            self.angle_edited = False
        else:
            self.status.set(self.app.notice.get())


class SyncPanel:
    def __init__(self, app):
        self.app = app
        self.window, panel = dialog(app, "24 路同步", 660, 375)
        self.targets = {servo: tk.StringVar(self.window) for servo in SERVO_IDS}
        self.status = tk.StringVar(self.window, "填写各路目标，或先回读全部位置。")
        ttk.Label(panel, text="同步目标（0～4095 计数）").pack(anchor="w")
        fields = ttk.Frame(panel)
        fields.pack(fill="both", expand=True, pady=8)
        for servo, target in self.targets.items():
            row, column = divmod(servo - 1, 6)
            fields.columnconfigure(column, weight=1)
            fields.rowconfigure(row, weight=1)
            cell = ttk.Frame(fields, padding=(4, 3))
            cell.grid(row=row, column=column, sticky="ew")
            ttk.Label(cell, text=f"ID {servo:02d}").pack(anchor="w")
            ttk.Entry(cell, textvariable=target, width=7).pack(fill="x")
        controls = ttk.Frame(panel)
        controls.pack(fill="x", pady=(0, 8))
        ttk.Button(controls, text="回读全部位置", command=self.read_all).pack(side="left")
        ttk.Button(controls, text="同步下发", command=self.send, style="Primary.TButton").pack(side="left", padx=8)
        ttk.Button(controls, text="停止输出", command=app.stop, style="Stop.TButton").pack(side="right")
        ttk.Label(panel, textvariable=self.status, wraplength=600).pack(anchor="w")

    def read_all(self):
        self.status.set("正在回读 24 路位置…")
        if self.app.run([f"read {servo}" for servo in SERVO_IDS], self.read_done, self.fill, keep_reading=True):
            for target in self.targets.values():
                target.set("")
        else:
            self.status.set(self.app.notice.get())

    def fill(self, command, ok):
        if ok:
            servo = int(command.split()[1])
            position = int(self.app.feedback_data[servo]["position"])
            if 0 <= position <= MAX_POSITION:
                self.targets[servo].set(str(position))

    def read_done(self, _ok, message):
        count = sum(bool(field.get()) for field in self.targets.values())
        self.status.set(f"已填入 {count}/24 个位置。{message}")

    def send(self):
        try:
            values = [read_integer(field.get(), f"ID {servo} 目标", 0, MAX_POSITION)
                      for servo, field in self.targets.items()]
        except ValueError as exc:
            self.status.set(str(exc))
            return
        command = "sync " + " ".join(map(str, values))
        self.status.set("正在下发 24 路目标…")
        if not self.app.run([command], lambda _ok, text: self.status.set(text)):
            self.status.set(self.app.notice.get())


class PositionMemory:
    def __init__(self, app):
        self.app = app
        self.path = DATA_DIR / "saved_positions.json"
        self.window, panel = dialog(app, "舵机位置记忆", 1160, 640)
        self.name = tk.StringVar(self.window)
        self.status = tk.StringVar(self.window, "点选需要记忆的关节，输入名称后点击「回读并保存」。")
        self.selected = {str(servo): tk.BooleanVar(self.window) for servo in SERVO_IDS}
        self.saved = {}
        self.loaded_record = None
        self.busy = False

        toolbar = ttk.Frame(panel)
        toolbar.pack(fill="x")
        ttk.Label(toolbar, text="记录名称").pack(side="left")
        self.names = ttk.Combobox(toolbar, textvariable=self.name)
        self.names.pack(side="left", fill="x", expand=True, padx=8)
        self.names.bind("<<ComboboxSelected>>", self.load_selected)
        self.delete_button = ttk.Button(toolbar, text="删除记录", state="disabled", command=self.delete_record)
        self.delete_button.pack(side="right", padx=(6, 0))
        ttk.Button(toolbar, text="读取记录", command=self.load_selected).pack(side="right")
        ttk.Button(toolbar, text="动作链", command=lambda: app.open_dialog(MotionChain)).pack(
            side="right", padx=(0, 6)
        )

        content = ttk.Frame(panel)
        content.pack(fill="both", expand=True, pady=8)
        content.columnconfigure(0, weight=1)
        content.columnconfigure(1, weight=1)
        content.rowconfigure(0, weight=1)

        picture = ttk.Frame(content, style="Panel.TFrame", padding=8)
        picture.grid(row=0, column=0, sticky="nsew", padx=(0, 12))
        ttk.Label(picture, text="关节选择", style="PanelTitle.TLabel").pack(anchor="w", pady=(0, 4))
        self.diagram = HandDiagram(picture, self.toggle_joint)
        self.diagram.pack(fill="both", expand=True)
        ttk.Label(picture, textvariable=self.diagram.caption, style="Muted.TLabel",
                  anchor="center", width=1).pack(fill="x", pady=(4, 0))

        details = ttk.Frame(content)
        details.grid(row=0, column=1, sticky="nsew")
        servos = ttk.LabelFrame(details, text="舵机 ID（也可直接勾选）", padding=(8, 4))
        servos.pack(fill="x")
        for column in range(6):
            servos.columnconfigure(column, weight=1, uniform="memory_id")
        for servo, checked in self.selected.items():
            row, column = divmod(int(servo) - 1, 6)
            ttk.Checkbutton(servos, text=f"ID {servo.zfill(2)}", variable=checked,
                            command=self.refresh_selection).grid(row=row, column=column, sticky="w")

        table = ttk.LabelFrame(details, text="记录位置与恢复回读", padding=(8, 4))
        table.pack(fill="both", expand=True, pady=(8, 0))
        self.rows = ttk.Treeview(table, columns=("joint", "id", "angle", "position", "actual"),
                                 show="headings", height=6)
        scroll = ttk.Scrollbar(table, orient="vertical", command=self.rows.yview)
        self.rows.configure(yscrollcommand=scroll.set)
        self.rows.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        for column, label, width in (("joint", "关节", 215), ("id", "ID", 45), ("angle", "保存角度 (°)", 100),
                                     ("position", "编码器计数", 90), ("actual", "实测角度 (°)", 100)):
            self.rows.heading(column, text=label)
            self.rows.column(column, width=width, anchor="w" if column == "joint" else "center")

        controls = ttk.Frame(panel)
        controls.pack(fill="x")
        self.save_button = ttk.Button(controls, text="回读并保存", command=self.capture)
        self.save_button.pack(side="left")
        self.restore_button = ttk.Button(controls, text="恢复记录位置", style="Primary.TButton",
                                         state="disabled", command=self.restore)
        self.restore_button.pack(side="left", padx=8)
        ttk.Button(controls, text="停止输出", style="Stop.TButton", command=app.stop).pack(side="right")
        ttk.Label(panel, textvariable=self.status, wraplength=1050).pack(anchor="w", pady=(8, 0))
        self.name.trace_add("write", self.clear_changed_record)
        self.refresh_selection()

        try:
            self.refresh_names(read_positions(self.path))
        except (OSError, ValueError) as exc:
            self.status.set(f"读取位置记录失败。{exc}")

    def selected_ids(self):
        return {servo for servo, checked in self.selected.items() if checked.get()}

    def refresh_selection(self):
        selected = self.selected_ids()
        self.diagram.set_bindings((servo, row[3]) for servo, row in self.app.joint_mapping.items())
        self.diagram.selected_joints = {row[3] for servo, row in self.app.joint_mapping.items()
                                        if row[3] and servo in selected}
        self.diagram.draw()

    def refresh_bindings(self):
        self.refresh_selection()
        if self.loaded_record:
            self.show_positions(*self.loaded_record)

    def toggle_joint(self, joint):
        servos = [servo for servo, row in self.app.joint_mapping.items() if row[3] == joint]
        if not servos:
            self.status.set(f"请先在主界面为「{JOINTS[joint][0]}」绑定舵机。")
            return
        select = not any(self.selected[servo].get() for servo in servos)
        for servo in servos:
            self.selected[servo].set(select)
        self.refresh_selection()

    def refresh_names(self, records):
        self.saved = records
        self.names.configure(values=sorted(records))
        chain = self.app.dialogs.get(MotionChain)
        if chain is not None:
            chain.update_library(records)

    def update_buttons(self):
        record_state = "normal" if self.loaded_record and not self.busy else "disabled"
        self.restore_button.configure(state=record_state)
        self.delete_button.configure(state=record_state)
        self.save_button.configure(state="disabled" if self.busy else "normal")

    def show_positions(self, name, positions):
        self.loaded_record = (name, positions.copy()) if positions else None
        self.update_buttons()
        self.rows.delete(*self.rows.get_children())
        for servo in sorted(positions, key=int):
            position = positions[servo]
            binding = self.app.joint_mapping.get(servo)
            joint = JOINTS[binding[3]][0] if binding and binding[3] else "未关联"
            self.rows.insert("", "end", iid=servo, values=(joint, servo, f"{position * DEGREES_PER_COUNT:.3f}",
                                                         position, ""))

    def clear_changed_record(self, *_args):
        if self.loaded_record and self.name.get().strip() != self.loaded_record[0]:
            self.show_positions("", {})

    def load_selected(self, _event=None):
        name = self.name.get().strip()
        if name not in self.saved:
            self.status.set("请从下拉框选择一条已保存的记录。")
            return
        positions = self.saved[name]
        for servo, checked in self.selected.items():
            checked.set(servo in positions)
        self.refresh_selection()
        self.show_positions(name, positions)
        self.status.set(f"已读取「{name}」的 {len(positions)} 路位置。")

    def delete_record(self):
        if not self.loaded_record or self.busy:
            return
        name, _positions = self.loaded_record
        if not messagebox.askyesno("删除位置记录", f"删除「{name}」？", parent=self.window, default=messagebox.NO):
            return
        try:
            records = read_positions(self.path)
            if name in records:
                del records[name]
                write_saved(self.path, records)
        except (OSError, ValueError) as exc:
            self.status.set(f"删除「{name}」失败。{exc}")
            return
        self.refresh_names(records)
        self.name.set("")
        for checked in self.selected.values():
            checked.set(False)
        self.refresh_selection()
        self.status.set(f"已删除「{name}」。")

    def restore(self):
        if self.loaded_record is None:
            self.status.set("请先读取要恢复的位置记录。")
            return
        name, positions = self.loaded_record

        def show_reading(servo, actual):
            if self.loaded_record == (name, positions):
                value = f"{actual * DEGREES_PER_COUNT:.3f}" if actual is not None else "无回读"
                self.rows.set(servo, "actual", value)

        def done(_checked, message, _failed_ids):
            self.busy = False
            self.update_buttons()
            self.status.set(f"「{name}」{message}")

        if self.app.restore_pose(positions, done, on_read=show_reading,
                                  on_verify=lambda: self.status.set(f"正在回读「{name}」的实测角度…")):
            self.busy = True
            self.update_buttons()
            for servo in positions:
                self.rows.set(servo, "actual", "")
            self.status.set(f"正在恢复「{name}」的 {len(positions)} 路位置…")
        else:
            self.status.set(self.app.notice.get())

    def capture(self):
        name = self.name.get().strip()
        servos = sorted(self.selected_ids(), key=int)
        if not name or not servos:
            self.status.set("请填写记录名称并选择要保存的关节或舵机。")
            return
        positions = {}

        def collect(command, ok):
            if ok:
                servo = command.split()[1]
                position = int(self.app.feedback_data[int(servo)]["position"])
                if 0 <= position <= MAX_POSITION:
                    positions[servo] = position

        def done(ok, message):
            self.busy = False
            self.update_buttons()
            missing = [servo for servo in servos if servo not in positions]
            if not ok or missing:
                unavailable = f"缺少有效位置的 ID {'、'.join(missing)}。" if missing else ""
                self.status.set(f"「{name}」保存失败。{unavailable}{message if not ok else ''}")
                return
            try:
                records = read_positions(self.path)
                records[name] = positions
                write_saved(self.path, records)
            except (OSError, ValueError) as exc:
                self.status.set(f"保存位置记录失败。{exc}")
                return
            self.refresh_names(records)
            if self.name.get().strip() == name:
                self.show_positions(name, positions)
            self.status.set(f"已保存「{name}」的 {len(positions)} 路位置。")

        if self.app.run([f"read {servo}" for servo in servos], done, collect, keep_reading=True):
            self.busy = True
            self.update_buttons()
            self.status.set(f"正在回读「{name}」选中的 {len(servos)} 路位置…")
        else:
            self.status.set(self.app.notice.get())


class MotionChain:
    OVERLAP = "重叠"
    SYNC = "同步"
    WAIT = "等停稳"
    MODES = (OVERLAP, SYNC, WAIT)
    CARD_WIDTH = 174
    CARD_HEIGHT = 90
    GAP = 88
    STRIDE = CARD_WIDTH + GAP
    MARGIN = 30

    def __init__(self, app):
        self.app = app
        self.path = DATA_DIR / "motion_chains.json"
        self.positions_path = DATA_DIR / "saved_positions.json"
        self.window, panel = dialog(app, "舵机动作链", 1050, 550)
        self.name = tk.StringVar(self.window)
        self.filter = tk.StringVar(self.window)
        self.pause = tk.StringVar(self.window)
        self.status = tk.StringVar(self.window)
        self.saved = {}
        self.poses = {}
        self.loaded_name = ""
        self.steps = []
        self.selected = None
        self.active = None
        self.drag = None

        toolbar = ttk.Frame(panel)
        toolbar.pack(fill="x")
        ttk.Label(toolbar, text="动作链名称").pack(side="left")
        self.names = ttk.Combobox(toolbar, textvariable=self.name)
        self.names.pack(side="left", fill="x", expand=True, padx=8)
        self.names.bind("<<ComboboxSelected>>", self.load_selected)
        self.new_button = ttk.Button(toolbar, text="新建", command=self.new)
        self.new_button.pack(side="left")
        self.save_button = ttk.Button(toolbar, text="保存动作链", command=self.save)
        self.save_button.pack(side="left", padx=(6, 0))

        body = ttk.Frame(panel)
        body.pack(fill="both", expand=True, pady=10)
        catalog = ttk.Frame(body, style="Panel.TFrame", padding=8)
        catalog.pack(side="left", fill="y", padx=(0, 10))
        ttk.Label(catalog, text="已保存动作", style="PanelTitle.TLabel").pack(anchor="w")
        search = ttk.Frame(catalog, style="Panel.TFrame")
        search.pack(fill="x", pady=(6, 8))
        ttk.Label(search, text="筛选", style="Panel.TLabel").pack(side="left")
        ttk.Entry(search, textvariable=self.filter, width=18).pack(side="left", fill="x", expand=True, padx=(6, 0))
        items = ttk.Frame(catalog)
        items.pack(fill="both", expand=True)
        self.library = ttk.Treeview(items, show="tree", selectmode="browse")
        self.library.column("#0", width=192, stretch=False)
        self.library.pack(side="left", fill="both", expand=True)
        scroll = ttk.Scrollbar(items, orient="vertical", command=self.library.yview)
        scroll.pack(side="right", fill="y")
        self.library.configure(yscrollcommand=scroll.set)
        self.add_button = ttk.Button(catalog, text="添加到链尾", command=self.append_selected)
        self.add_button.pack(anchor="w", pady=(8, 0))
        self.library.bind("<ButtonPress-1>", self.press_record)
        self.library.bind("<Double-Button-1>", lambda _event: self.append_selected())
        self.library.bind("<Return>", lambda _event: self.append_selected())

        board = ttk.Frame(body, style="Panel.TFrame", padding=8)
        board.pack(side="left", fill="both", expand=True)
        ttk.Label(board, text="点连线设置衔接。重叠从收到回执起计时，等停稳从停止后计时，同步合并下发。",
                  style="Muted.TLabel", wraplength=670).pack(
            anchor="w", pady=(0, 6)
        )
        self.canvas = tk.Canvas(board, bg="#f6f9fb", highlightthickness=0, height=230, xscrollincrement=24)
        self.canvas.pack(fill="both", expand=True)
        horizontal = ttk.Scrollbar(board, orient="horizontal", command=self.canvas.xview)
        horizontal.pack(fill="x", pady=(4, 0))
        self.canvas.configure(xscrollcommand=horizontal.set)
        self.canvas.bind("<Configure>", lambda _event: self.draw())
        self.canvas.bind("<ButtonPress-1>", self.press_card)
        self.canvas.bind("<MouseWheel>", lambda event: self.canvas.xview_scroll(-1 if event.delta > 0 else 1, "units"))
        for widget in (self.library, self.canvas):
            widget.bind("<B1-Motion>", self.drag_motion)
            widget.bind("<ButtonRelease-1>", self.drop)

        controls = ttk.Frame(panel)
        controls.pack(fill="x")
        self.play_button = ttk.Button(controls, text="播放动作链", style="Primary.TButton", command=self.play)
        self.play_button.pack(side="left")
        ttk.Label(controls, text="与下一动作").pack(side="left", padx=(14, 6))
        self.mode = ttk.Combobox(controls, values=self.MODES, width=8, state="readonly")
        self.mode.pack(side="left")
        self.mode.bind("<<ComboboxSelected>>", self.change_mode)
        ttk.Label(controls, text="停顿（秒）").pack(side="left", padx=(14, 6))
        self.pause_entry = ttk.Entry(controls, textvariable=self.pause, width=8)
        self.pause_entry.pack(side="left")
        self.remove_button = ttk.Button(controls, text="移除动作", command=self.remove)
        self.remove_button.pack(side="left", padx=8)
        ttk.Button(controls, text="停止输出", style="Stop.TButton", command=app.stop).pack(side="right")
        ttk.Label(panel, textvariable=self.status, wraplength=980).pack(anchor="w", pady=(8, 0))
        self.filter.trace_add("write", self.filter_library)
        self.pause.trace_add("write", self.change_pause)
        self.select(None)

        try:
            self.saved = self.load()
            self.names.configure(values=sorted(self.saved))
            self.update_library(read_positions(self.positions_path))
        except (OSError, ValueError) as exc:
            self.status.set(f"读取动作链或位置记录失败。{exc}")

    @classmethod
    def default_mode(cls, pause_ms):
        return cls.WAIT if pause_ms else cls.OVERLAP

    def load(self):
        chains = read_saved(self.path)
        for name, steps in chains.items():
            if not name.strip() or not isinstance(steps, list) or not steps:
                raise ValueError("动作链需要名称和至少一个动作。")
            for step in steps:
                if (not isinstance(step, list) or len(step) not in (2, 3) or not isinstance(step[0], str)
                        or not step[0].strip() or type(step[1]) is not int or not 0 <= step[1] <= MAX_WAIT_MS):
                    raise ValueError(f"「{name}」中的动作名称或停顿时间无效。")
                if len(step) == 2:
                    step.append(self.default_mode(step[1]))
                if step[2] not in self.MODES or (step[2] == self.SYNC and step[1]):
                    raise ValueError(f"「{name}」中的衔接方式无效。")
        return {name: [tuple(step) for step in steps] for name, steps in chains.items()}

    def update_library(self, records):
        self.poses = records
        self.filter_library()
        self.draw()

    def filter_library(self, *_args):
        pattern = self.filter.get().strip().casefold()
        self.library.delete(*self.library.get_children())
        for name in sorted(self.poses):
            if pattern in name.casefold():
                self.library.insert("", "end", iid=name, text=name)

    def can_edit_pause(self):
        return self.active is None and self.selected is not None and self.selected < len(self.steps) - 1

    def select(self, index):
        self.selected = index
        state = "normal" if self.active is None else "disabled"
        for widget in (self.names, self.new_button, self.save_button, self.add_button):
            widget.configure(state=state)
        self.play_button.configure(state=state if self.steps else "disabled")
        self.remove_button.configure(state=state if index is not None else "disabled")
        can_edit_pause = self.can_edit_pause()
        mode = self.steps[index][2] if can_edit_pause else ""
        self.mode.configure(state="readonly" if can_edit_pause else "disabled")
        self.mode.set(mode)
        timed = can_edit_pause and mode != self.SYNC
        self.pause_entry.configure(state="normal" if timed else "disabled")
        self.pause_entry.state(("!invalid",))
        self.pause.set(f"{self.steps[index][1] / 1000:g}" if timed else "")
        self.draw()

    def change_mode(self, _event):
        if not self.can_edit_pause():
            return
        name, pause_ms, _mode = self.steps[self.selected]
        mode = self.mode.get()
        self.steps[self.selected] = (name, 0 if mode == self.SYNC else pause_ms, mode)
        self.select(self.selected)
        if mode == self.SYNC:
            self.status.set("同步组只下发组内目标。部分舵机同步需要支持跳过未选 ID 的固件。")
        elif mode == self.OVERLAP:
            self.status.set("收到本步下发回执后开始计时。若下一步也控制同一舵机，新目标会覆盖原目标。")
        else:
            self.status.set("等本步和前面重叠动作的舵机都停稳后开始计时。填 0 可在核对后立即继续。")

    def change_pause(self, *_args):
        if not self.can_edit_pause() or self.mode.get() == self.SYNC:
            return
        try:
            seconds = float(self.pause.get())
        except ValueError:
            seconds = math.nan
        if not 0 <= seconds <= MAX_WAIT_MS / 1000:
            self.pause_entry.state(("invalid",))
            return
        self.pause_entry.state(("!invalid",))
        name, _pause, mode = self.steps[self.selected]
        self.steps[self.selected] = (name, round(seconds * 1000), mode)
        self.draw()

    def card_top(self):
        return max(24, (self.canvas.winfo_height() - self.CARD_HEIGHT) // 2)

    def draw(self):
        canvas = self.canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), 2 * self.MARGIN + len(self.steps) * self.STRIDE - self.GAP)
        height = canvas.winfo_height()
        canvas.configure(scrollregion=(0, 0, width, height))
        top = self.card_top()
        center = top + self.CARD_HEIGHT / 2
        if not self.steps:
            mid = width / 2
            canvas.create_rectangle(mid - 102, top, mid + 102, top + self.CARD_HEIGHT,
                                    outline="#8da7b7", dash=(5, 4), width=2)
            canvas.create_text(mid, center, text="将动作拖到这里", fill=MUTED, font=(FONT, 12))
            return

        for index, (name, pause_ms, mode) in enumerate(self.steps):
            left = self.MARGIN + index * self.STRIDE
            right = left + self.CARD_WIDTH
            if index < len(self.steps) - 1:
                canvas.create_line(right + 3, center, right + self.GAP - 3, center,
                                   fill="#71899b", width=2, arrow="last")
                canvas.create_text(right + self.GAP / 2, center - 16, text=mode,
                                   fill="#176383", font="TkDefaultFont")
                if mode != self.SYNC:
                    canvas.create_text(right + self.GAP / 2, center + 16, text=f"{pause_ms / 1000:g} 秒",
                                       fill=MUTED, font="TkDefaultFont")
            fill, outline, text = "white", "#a0b5c4", NAVY
            if self.active is not None and index in self.active:
                fill, outline, text = "#176383", "#176383", "white"
            elif name not in self.poses:
                fill, outline, text = "#fae9ec", "#a32f40", "#982e3d"
            elif index == self.selected:
                fill, outline = "#d2edf5", "#176383"
            canvas.create_rectangle(left, top, right, top + self.CARD_HEIGHT, fill=fill, outline=outline, width=2)
            label = name if len(name) <= 26 else name[:25] + "…"
            if name not in self.poses:
                label += "\n记录缺失"
            canvas.create_text((left + right) / 2, center, text=label, width=self.CARD_WIDTH - 20,
                               justify="center", fill=text, font=(FONT, 12, "bold"))
        if self.active is not None:
            left = self.MARGIN + self.active.start * self.STRIDE
            if left < canvas.canvasx(0) or left + self.CARD_WIDTH > canvas.canvasx(canvas.winfo_width()):
                canvas.xview_moveto((left - self.MARGIN) / width)

    def press_record(self, event):
        name = self.library.identify_row(event.y)
        self.drag = (name, event.x_root, event.y_root) if name and self.active is None else None

    def press_card(self, event):
        if self.active is not None:
            return
        self.drag = None
        index, offset = divmod(self.canvas.canvasx(event.x) - self.MARGIN, self.STRIDE)
        index = int(index)
        top = self.card_top()
        if (not top <= event.y <= top + self.CARD_HEIGHT or not 0 <= index < len(self.steps)
                or (index == len(self.steps) - 1 and offset > self.CARD_WIDTH)):
            self.select(None)
            return
        self.select(index)
        if offset <= self.CARD_WIDTH:
            self.drag = (index, event.x_root, event.y_root)
        elif self.mode.get() == self.SYNC:
            self.mode.focus_set()
        elif self.can_edit_pause():
            self.pause_entry.focus_set()
            self.pause_entry.selection_range(0, "end")

    def drop_slot(self, event, *, scroll=False):
        if self.drag is None or self.active is not None:
            return None
        _, start_x, start_y = self.drag
        if abs(event.x_root - start_x) + abs(event.y_root - start_y) < 6:
            return None
        x = event.x_root - self.canvas.winfo_rootx()
        y = event.y_root - self.canvas.winfo_rooty()
        width = self.canvas.winfo_width()
        if not (0 <= x < width and 0 <= y < self.canvas.winfo_height()):
            return None
        if scroll and (x < 20 or x >= width - 20):
            self.canvas.xview_scroll(-1 if x < 20 else 1, "units")
        slot = (self.canvas.canvasx(x) - self.MARGIN + self.STRIDE - self.CARD_WIDTH / 2) // self.STRIDE
        return min(len(self.steps), max(0, int(slot)))

    def drag_motion(self, event):
        slot = self.drop_slot(event, scroll=True)
        self.canvas.delete("insertion")
        if slot is None:
            return
        x = self.MARGIN + slot * self.STRIDE - self.GAP / 2
        if slot == 0:
            x = self.MARGIN - 16
        elif slot == len(self.steps):
            x = self.MARGIN + slot * self.STRIDE - self.GAP + 16
        y = self.card_top()
        self.canvas.create_line(x, y - 10, x, y + self.CARD_HEIGHT + 10, fill="#176383",
                                width=3, tags="insertion")

    def drop(self, event):
        slot = self.drop_slot(event)
        drag, self.drag = self.drag, None
        self.canvas.delete("insertion")
        if slot is None:
            return
        source = drag[0]
        if isinstance(source, int):
            step = self.steps.pop(source)
            slot -= int(source < slot)
        else:
            step = (source, 0, self.OVERLAP)
        self.steps.insert(slot, step)
        self.select(slot)

    def append_selected(self):
        names = self.library.selection()
        if self.active is None and names:
            self.steps.append((names[0], 0, self.OVERLAP))
            self.select(len(self.steps) - 1)
            self.canvas.xview_moveto(1)

    def remove(self):
        if self.active is None and self.selected is not None:
            index = self.selected
            self.steps.pop(index)
            self.select(min(index, len(self.steps) - 1) if self.steps else None)

    def discard_changes(self):
        return self.steps == self.saved.get(self.loaded_name, []) or messagebox.askyesno(
            "未保存的动作链", "放弃当前未保存的修改？", parent=self.window, default=messagebox.NO
        )

    def load_selected(self, _event=None):
        name = self.name.get().strip()
        if name not in self.saved or not self.discard_changes():
            self.name.set(self.loaded_name)
            return
        self.loaded_name = name
        self.steps = self.saved[name].copy()
        self.select(None)
        self.canvas.xview_moveto(0)
        self.status.set(f"已读取「{name}」。")

    def new(self):
        if not self.discard_changes():
            return
        self.loaded_name = ""
        self.name.set("")
        self.steps.clear()
        self.select(None)
        self.status.set("")
        self.names.focus_set()

    def save(self):
        name = self.name.get().strip()
        if not name or not self.steps:
            self.status.set("请输入动作链名称并添加动作。")
            return
        if not self.valid_pause():
            return
        try:
            chains = self.load()
            if name in chains and name != self.loaded_name and not messagebox.askyesno(
                "覆盖动作链", f"用当前编排替换「{name}」？", parent=self.window, default=messagebox.NO
            ):
                return
            chains[name] = self.steps.copy()
            write_saved(self.path, {
                key: [step[:2] if step[2] == self.default_mode(step[1]) else step for step in steps]
                for key, steps in chains.items()
            })
        except (OSError, ValueError) as exc:
            self.status.set(f"保存动作链失败。{exc}")
            return
        self.saved = chains
        self.loaded_name = name
        self.names.configure(values=sorted(chains))
        self.name.set(name)
        self.status.set(f"已保存「{name}」。")

    def valid_pause(self):
        if self.pause_entry.instate(("invalid",)):
            self.status.set(f"请输入 0～{MAX_WAIT_MS / 1000:g} 秒的停顿。")
            return False
        return True

    def play(self):
        if self.active is not None or not self.steps or not self.valid_pause():
            return
        try:
            self.update_library(read_positions(self.positions_path))
        except (OSError, ValueError) as exc:
            self.status.set(f"读取位置记录失败。{exc}")
            return
        # 先检查整条链，避免已经开始运动才发现某组同步目标冲突。
        steps = self.steps.copy()
        batches = []
        start = 0
        positions = {}
        for index, (name, _pause, mode) in enumerate(steps):
            if name not in self.poses:
                self.select(index)
                self.status.set(f"第 {index + 1} 步「{name}」缺少位置记录。")
                return
            for servo, target in self.poses[name].items():
                if servo in positions and positions[servo] != target:
                    self.select(index)
                    self.status.set(f"第 {start + 1}～{index + 1} 步同步时 ID {servo} 目标冲突，请改用重叠或等停稳。")
                    return
                positions[servo] = target
            if mode != self.SYNC or index == len(steps) - 1:
                batches.append((range(start, index + 1), positions))
                start, positions = index + 1, {}

        outstanding = {}
        unconfirmed = set()

        def play_batch(index):
            group, positions = batches[index]
            self.active = group
            self.select(group.start)
            pause_ms = steps[group.start - 1][1] if group.start else 0
            sync = len(group) > 1
            label = (f"{group.start + 1}～{group.stop}/{len(steps)} · 同步" if sync
                     else f"{group.start + 1}/{len(steps)} · {steps[group.start][0]}")
            self.status.set(f"停顿 {pause_ms / 1000:g} 秒后播放 {label}" if pause_ms else f"正在下发 {label}")
            outstanding.update(positions)
            verify = group.stop == len(steps) or steps[group.stop - 1][2] == self.WAIT

            def done(ok, message, failed_ids):
                if failed_ids:
                    unconfirmed.update(failed_ids)
                    self.app.append_log(f"动作链 {label}。{message}", "error")
                if ok and index + 1 < len(batches):
                    if verify:
                        outstanding.clear()
                    play_batch(index + 1)
                    return
                self.active = None
                self.select(group.stop - 1)
                if not ok:
                    self.status.set(f"动作链停在 {label}。{message}")
                elif unconfirmed:
                    ids = "、".join(sorted(unconfirmed, key=int))
                    self.status.set(f"动作链已播完 {len(steps)} 步。未确认到位的舵机 ID {ids}。")
                else:
                    self.status.set(f"动作链播放完成，共 {len(steps)} 步，已核对各组最终目标。")

            if not self.app.restore_pose(
                positions, done, pause_ms=pause_ms, sync=sync,
                verify_positions=outstanding.copy() if verify else {},
                on_verify=lambda: self.status.set(f"正在核对 {label}，共 {len(outstanding)} 路最终位置")
            ) and self.active is not None:
                done(False, self.app.notice.get(), ())

        play_batch(0)


class SetId:
    def __init__(self, app):
        self.app = app
        self.window, panel = dialog(app, "设置舵机 ID", 520, 355)
        self.old = tk.StringVar(self.window, "1")
        self.new = tk.StringVar(self.window, "2")
        self.status = tk.StringVar(self.window, "改完重上电核对。")
        self.single_servo = tk.BooleanVar(self.window, False)
        self.written_id = None
        ttk.Label(panel, text="改 ID 时在 A 总线上只接一只舵机。", foreground=MUTED).pack(anchor="w", pady=(0, 8))
        form = ttk.Frame(panel)
        form.pack(fill="x")
        for row, label, value, low, high in (
            (0, "当前 ID", self.old, 0, 253), (1, "新 ID", self.new, 1, 24)
        ):
            ttk.Label(form, text=label).grid(row=row, column=0, sticky="w", pady=4)
            ttk.Spinbox(form, from_=low, to=high, textvariable=value, width=8).grid(row=row, column=1, padx=10)
        ttk.Checkbutton(panel, text="当前总线上只连接了一只舵机", variable=self.single_servo).pack(anchor="w", pady=8)
        controls = ttk.Frame(panel)
        controls.pack(fill="x", pady=8)
        ttk.Button(controls, text="写入并保存 ID", command=self.write, style="Primary.TButton").pack(side="left")
        ttk.Button(controls, text="断电重上电后核对", command=self.verify).pack(side="left", padx=8)
        ttk.Button(controls, text="下一只", command=self.next_servo).pack(side="left")
        ttk.Label(panel, textvariable=self.status, wraplength=470).pack(anchor="w", pady=8)
        ttk.Label(panel, text="扫描无法区分同 ID 的多只舵机，请逐只接线编号。", foreground=MUTED).pack(anchor="w")

    def write(self):
        if not self.single_servo.get():
            self.status.set("请先只连接一只舵机，再勾选确认。")
            return
        try:
            old = read_integer(self.old.get(), "当前 ID", 0, 253)
            new = read_integer(self.new.get(), "新 ID", 1, 24)
            if old == new:
                raise ValueError("请选择不同的新 ID。")
        except ValueError as exc:
            self.status.set(str(exc))
            return
        self.status.set("正在写入…")
        self.written_id = None

        def done(ok, text):
            if ok:
                self.written_id = new
            self.single_servo.set(False)
            self.status.set(text)

        if not self.app.run([f"id {old} {new}"], done):
            self.status.set(self.app.notice.get())

    def verify(self):
        try:
            servo = self.written_id if self.written_id is not None else read_integer(self.new.get(), "新 ID", 1, 24)
        except ValueError as exc:
            self.status.set(str(exc))
            return
        self.status.set(f"正在回读 ID {servo}…")
        if not self.app.run([f"read {servo}"], lambda ok, text: self.status.set(
                f"ID {servo} 已应答。若已完成断电重上电，则掉电保存验证通过。" if ok else text)):
            self.status.set(self.app.notice.get())

    def next_servo(self):
        if self.app.job is not None:
            self.status.set("请等待当前操作完成。")
            return
        if self.written_id is None:
            self.status.set("请先完成写入。保留出厂 ID 1 的舵机可直接贴标。")
            return
        if self.written_id >= 24:
            self.status.set("已写入 ID 24，可进行整组扫描。")
            return
        self.old.set("1")
        self.new.set(str(self.written_id + 1))
        self.written_id = None
        self.single_servo.set(False)
        self.status.set("先断开上一只，再连接下一只出厂 ID 为 1 的舵机。")


class CommandLibrary:
    def __init__(self, app):
        self.app = app
        self.path = DATA_DIR / "command_library.json"
        self.window, panel = dialog(app, "舵机指令库", 620, 450)
        self.name = tk.StringVar(self.window)
        self.status = tk.StringVar(self.window, "每行一条指令，wait 500 表示等待 500 毫秒。")
        self.saved = {}
        toolbar = ttk.Frame(panel)
        toolbar.pack(fill="x")
        ttk.Label(toolbar, text="序列名称").pack(side="left")
        self.names = ttk.Combobox(toolbar, textvariable=self.name)
        self.names.pack(side="left", fill="x", expand=True, padx=8)
        self.names.bind("<<ComboboxSelected>>", self.load_selected)
        ttk.Button(toolbar, text="新建", command=self.new).pack(side="left")
        ttk.Label(panel, text="read · jog · move · sync · scan · wait · stop", foreground=MUTED).pack(
            anchor="w", pady=(8, 4)
        )
        self.editor = scrolledtext.ScrolledText(panel, height=9, width=46, font=("Consolas", 12), undo=True)
        self.editor.pack(fill="both", expand=True)
        self.editor.insert("1.0", "read 1\nwait 500\nread 1")
        controls = ttk.Frame(panel)
        controls.pack(fill="x", pady=8)
        ttk.Button(controls, text="保存", command=self.save).pack(side="left")
        ttk.Button(controls, text="运行", command=self.run, style="Primary.TButton").pack(side="left", padx=8)
        ttk.Button(controls, text="停止输出", command=app.stop, style="Stop.TButton").pack(side="right")
        ttk.Label(panel, textvariable=self.status, wraplength=555).pack(anchor="w")
        try:
            self.saved = self.load()
        except (OSError, ValueError) as exc:
            self.status.set(f"读取指令库失败。{exc}")
        self.names.configure(values=sorted(self.saved))

    def load(self):
        data = read_saved(self.path)
        if any(not isinstance(value, str) for value in data.values()):
            raise ValueError("序列内容应为文本。")
        return data

    def load_selected(self, _event=None):
        self.editor.delete("1.0", "end")
        self.editor.insert("1.0", self.saved[self.name.get()])
        self.editor.edit_reset()

    def new(self):
        self.name.set("")
        self.editor.delete("1.0", "end")
        self.editor.edit_reset()
        self.editor.focus_set()

    def save(self):
        name = self.name.get().strip()
        if not name:
            self.status.set("请输入序列名称。")
            return
        text = self.editor.get("1.0", "end-1c").strip()
        try:
            parse_steps(text)
            saved = self.load()
            saved[name] = text
            write_saved(self.path, saved)
        except (OSError, ValueError) as exc:
            self.status.set(f"保存失败。{exc}")
            return
        self.saved = saved
        self.names.configure(values=sorted(saved))
        self.name.set(name)
        self.status.set(f"已保存「{name}」。")

    def run(self):
        try:
            steps = parse_steps(self.editor.get("1.0", "end-1c"))
        except ValueError as exc:
            self.status.set(str(exc))
            return
        self.status.set(f"正在运行 {len(steps)} 步。")
        if not self.app.run(steps, lambda ok, text: self.status.set("序列运行完成。" if ok else text)):
            self.status.set(self.app.notice.get())


class JointJog:
    def __init__(self, app):
        self.app = app
        self.window, panel = dialog(app, "关节微调", 950, 470)
        self.name = tk.StringVar(self.window)
        self.servo_id = tk.StringVar(self.window, "1")
        self.direction = tk.StringVar(self.window, "正向")
        self.step = tk.StringVar(self.window, str(DEFAULT_JOG_COUNTS))
        self.joint_choice = tk.StringVar(self.window, "待关联")
        self.status = tk.StringVar(self.window, "保存关节分配后，选中对应行进行微调。")

        table = ttk.Frame(panel)
        table.pack(fill="both", expand=True)
        self.rows = ttk.Treeview(table, columns=("name", "id", "direction", "step", "joint"), show="headings",
                                 selectmode="browse", height=7)
        scroll = ttk.Scrollbar(table, orient="vertical", command=self.rows.yview)
        self.rows.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.rows.pack(side="left", fill="both", expand=True)
        for column, title, width in (("name", "关节名称", 215), ("id", "舵机 ID", 85),
                                     ("direction", "方向", 80), ("step", "步长（计数）", 105),
                                     ("joint", "示意图关节", 230)):
            self.rows.heading(column, text=title)
            self.rows.column(column, width=width, anchor="w" if column == "name" else "center")
        self.rows.bind("<<TreeviewSelect>>", self.select_row)

        form = ttk.Frame(panel)
        form.pack(fill="x", pady=(10, 5))
        form.columnconfigure(0, weight=1)
        for column, label in enumerate(("关节名称", "舵机 ID", "方向", "步长（计数）", "示意图关节")):
            ttk.Label(form, text=label).grid(row=0, column=column, sticky="w", padx=(0, 8))
        ttk.Entry(form, textvariable=self.name, width=18).grid(row=1, column=0, sticky="ew", padx=(0, 8))
        ttk.Spinbox(form, from_=1, to=24, textvariable=self.servo_id, width=6).grid(row=1, column=1, padx=(0, 8))
        ttk.Combobox(form, textvariable=self.direction, values=("正向", "反向"), state="readonly",
                     width=7).grid(row=1, column=2, padx=(0, 8))
        ttk.Spinbox(form, from_=1, to=MAX_STEP, textvariable=self.step, width=7).grid(row=1, column=3, padx=(0, 8))
        ttk.Combobox(form, textvariable=self.joint_choice, values=["待关联", *[row[0] for row in JOINTS.values()]],
                     state="readonly", width=23).grid(row=1, column=4, padx=(0, 8))
        ttk.Button(form, text="保存分配", command=self.save).grid(row=1, column=5)
        ttk.Button(form, text="新建", command=self.new).grid(row=1, column=6, padx=(5, 0))

        controls = ttk.Frame(panel)
        controls.pack(fill="x", pady=8)
        ttk.Button(controls, text="−", command=lambda: self.move(-1)).pack(side="left")
        ttk.Button(controls, text="+", command=lambda: self.move(1), style="Primary.TButton").pack(side="left", padx=5)
        ttk.Button(controls, text="移除分配", command=self.remove).pack(side="right")
        ttk.Button(controls, text="停止输出", command=app.stop, style="Stop.TButton").pack(side="right", padx=6)
        ttk.Label(panel, textvariable=self.status, wraplength=630).pack(anchor="w")
        self.refresh()

    @property
    def mapping(self):
        return self.app.joint_mapping

    def refresh(self, selected=None):
        if selected is None:
            selected = next(iter(self.rows.selection()), None)
        self.rows.delete(*self.rows.get_children())
        for servo in sorted(self.mapping, key=int):
            name, direction, step, joint = self.mapping[servo]
            label = JOINTS[joint][0] if joint else "待关联"
            self.rows.insert("", "end", iid=servo, values=(name, servo, direction, step, label))
        if selected in self.mapping:
            self.rows.selection_set(selected)
            self.rows.see(selected)

    def select_row(self, _event=None):
        if self.rows.selection():
            servo = self.rows.selection()[0]
            name, direction, step, joint = self.mapping[servo]
            self.name.set(name)
            self.servo_id.set(servo)
            self.direction.set(direction)
            self.step.set(str(step))
            self.joint_choice.set(JOINTS[joint][0] if joint else "待关联")

    def new(self):
        self.rows.selection_remove(self.rows.selection())
        self.name.set("")
        self.direction.set("正向")
        self.step.set(str(DEFAULT_JOG_COUNTS))
        self.joint_choice.set("待关联")

    def persist(self, mapping, selected, message):
        if self.app.save_joint_mapping(mapping):
            self.refresh(selected)
            self.status.set(message)
        else:
            self.status.set(self.app.notice.get())

    def save(self):
        try:
            servo = str(read_integer(self.servo_id.get(), "舵机 ID", 1, 24))
            joint = next((key for key, row in JOINTS.items() if row[0] == self.joint_choice.get()), "")
            row = read_joint_row(self.name.get(), self.direction.get(), self.step.get(), joint)
        except ValueError as exc:
            self.status.set(str(exc))
            return
        previous = next(iter(self.rows.selection()), None)
        if servo in self.mapping and servo != previous:
            self.status.set("该 ID 已有分配，请选中对应行编辑。")
            return
        mapping = self.mapping.copy()
        if previous is not None:
            del mapping[previous]
        mapping[servo] = row
        self.persist(mapping, servo, f"已将「{row[0]}」分配到 ID {servo}。")

    def remove(self):
        selected = self.rows.selection()
        if selected:
            mapping = self.mapping.copy()
            del mapping[selected[0]]
            self.persist(mapping, None, "已移除选中的关节分配。")

    def move(self, sign):
        selected = self.rows.selection()
        if not selected:
            self.status.set("请选择要微调的关节。")
            return
        servo = selected[0]
        _, direction, step, _joint = self.mapping[servo]
        delta = sign * step * (-1 if direction == "反向" else 1)
        self.app.servo_id.set(servo)
        self.status.set(f"等待 ID {servo} 的点动回执。")
        if not self.app.run([f"jog {servo} {delta}"], lambda _ok, text: self.status.set(text)):
            self.status.set(self.app.notice.get())


if __name__ == "__main__":
    root = tk.Tk()
    app = ServoGUI(root)
    if "--set-id" in sys.argv:
        root.after(200, lambda: app.open_dialog(SetId))
    root.mainloop()
