from __future__ import annotations

import math
import os
import platform
import shlex
import shutil
import struct
import subprocess
import time
import tkinter as tk
from ctypes import Structure, Union, c_int16, c_uint16, c_uint32, c_int32, c_long, c_void_p, sizeof
from datetime import datetime
from tkinter import messagebox, ttk
from typing import Any

from fw_mini_controller import BodyCommand, FWMiniController, IOCommand, SteeringCommand, auto_park, default_can_channel, default_can_interface
from fw_mini_status_reader import build_snapshot


def now_text() -> str:
    return datetime.now().strftime("%H:%M:%S")


class FFReplay(Structure):
    _fields_ = [("length", c_uint16), ("delay", c_uint16)]


class FFTrigger(Structure):
    _fields_ = [("button", c_uint16), ("interval", c_uint16)]


class FFEnvelope(Structure):
    _fields_ = [
        ("attack_length", c_uint16),
        ("attack_level", c_uint16),
        ("fade_length", c_uint16),
        ("fade_level", c_uint16),
    ]


class FFRumble(Structure):
    _fields_ = [("strong_magnitude", c_uint16), ("weak_magnitude", c_uint16)]


class FFConstant(Structure):
    _fields_ = [("level", c_int16), ("envelope", FFEnvelope)]


class FFRamp(Structure):
    _fields_ = [("start_level", c_int16), ("end_level", c_int16), ("envelope", FFEnvelope)]


class FFCondition(Structure):
    _fields_ = [
        ("right_saturation", c_uint16),
        ("left_saturation", c_uint16),
        ("right_coeff", c_int16),
        ("left_coeff", c_int16),
        ("deadband", c_uint16),
        ("center", c_int16),
    ]


class FFPeriodic(Structure):
    _fields_ = [
        ("waveform", c_uint16),
        ("period", c_uint16),
        ("magnitude", c_int16),
        ("offset", c_int16),
        ("phase", c_uint16),
        ("envelope", FFEnvelope),
        ("custom_len", c_uint32),
        ("custom_data", c_void_p),
    ]


class FFUnion(Union):
    _fields_ = [
        ("rumble", FFRumble),
        ("constant", FFConstant),
        ("ramp", FFRamp),
        ("periodic", FFPeriodic),
        ("condition", FFCondition * 2),
    ]


class FFEffect(Structure):
    _fields_ = [
        ("type", c_uint16),
        ("id", c_int16),
        ("direction", c_uint16),
        ("trigger", FFTrigger),
        ("replay", FFReplay),
        ("u", FFUnion),
    ]


class InputEvent(Structure):
    _fields_ = [
        ("tv_sec", c_long),
        ("tv_usec", c_long),
        ("type", c_uint16),
        ("code", c_uint16),
        ("value", c_int32),
    ]


class ControlApp:
    SPEED_LIMITS = {
        "low": {"vx": 0.50, "vy": 0.50, "wz": 50.0},
        "medium": {"vx": 1.00, "vy": 1.00, "wz": 100.0},
        "high": {"vx": 2.00, "vy": 2.00, "wz": 150.0},
    }
    TURN_WHEELBASE_M = 0.65
    MIN_TURN_SPEED_MPS = 0.05
    MAX_STEER_ANGLE_DEG = 35.0
    CRAB_DEADBAND_MPS = 0.02
    CRAB_ALIGN_TOL_DEG = 6.0
    CRAB_ALIGN_HARD_TOL_DEG = 18.0
    CRAB_ALIGN_MIN_SPEED_RATIO = 0.65
    CRAB_STEER_SLEW_DEG_PER_SEC = 70.0
    CRAB_TRANSITION_ALIGN_TOL_DEG = 20.0
    CRAB_TRANSITION_MIN_SPEED_RATIO = 0.35
    FOUR_WHEEL_MAX_ANGLE_DEG = 22.0
    FOUR_WHEEL_LOW_SPEED_MAX_ANGLE_DEG = 15.0
    FOUR_WHEEL_LOW_SPEED_WZ_GAIN = 2.5
    FOUR_WHEEL_STEER_SLEW_DEG_PER_SEC = 45.0
    FOUR_WHEEL_RELEASE_STEER_SLEW_DEG_PER_SEC = 120.0
    FOUR_WHEEL_RELEASE_HOLD_VX_MPS = 0.03
    FOUR_WHEEL_RELEASE_HOLD_WZ_DPS = 1.5
    FOUR_WHEEL_RELEASE_HOLD_WHEEL_MPS = 0.03
    FOUR_WHEEL_RELEASE_CMD_VX_MPS = 0.04
    FOUR_WHEEL_RELEASE_CMD_WZ_DPS = 1.5
    CRAB_KEYBOARD_MAX_ANGLE_DEG = 90.0
    CRAB_MOVING_MAX_ANGLE_DEG = 35.0
    FOUR_WHEEL_KEYBOARD_ANGLE_STEP_DEG = 2.0
    CRAB_KEYBOARD_ANGLE_STEP_DEG = 4.0
    FOUR_WHEEL_ALIGN_TOL_DEG = 4.0
    FOUR_WHEEL_ALIGN_HARD_TOL_DEG = 16.0
    FOUR_WHEEL_MIN_SPEED_RATIO = 0.35
    FOUR_WHEEL_CRAWL_MPS = 0.08
    FOUR_WHEEL_TURN_ASSIST_MAX_MPS = 0.18
    FOUR_WHEEL_TURN_ASSIST_GAIN = 0.001
    STEER_IDLE_HOLD_DEG = 3.0
    BODY_LINEAR_ACCEL_MPS2 = 1.2
    BODY_LINEAR_DECEL_MPS2 = 2.4
    BODY_YAW_ACCEL_DPS2 = 120.0
    BODY_YAW_DECEL_DPS2 = 240.0
    GAMEPAD_STEER_GAIN = 0.85
    GAMEPAD_DRIVE_GAIN = 0.75
    FOUR_WHEEL_LEFT_WZ_GAIN = 1.00
    FOUR_WHEEL_RIGHT_WZ_GAIN = 1.30
    CRAB_LEFT_VY_GAIN = 1.00
    CRAB_RIGHT_VY_GAIN = 1.15
    GAMEPAD_DEADZONE = 0.12
    GAMEPAD_AXIS_MAX = 32767.0
    GAMEPAD_SEND_TRIGGER_THRESHOLD = 0.35
    GAMEPAD_SEND_RELEASE_THRESHOLD = 0.20
    FF_RUMBLE = 0x50
    EV_FF = 0x15
    IOC_NRBITS = 8
    IOC_TYPEBITS = 8
    IOC_SIZEBITS = 14
    IOC_DIRBITS = 2
    IOC_NRSHIFT = 0
    IOC_TYPESHIFT = IOC_NRSHIFT + IOC_NRBITS
    IOC_SIZESHIFT = IOC_TYPESHIFT + IOC_TYPEBITS
    IOC_DIRSHIFT = IOC_SIZESHIFT + IOC_SIZEBITS
    IOC_WRITE = 1
    EVIOCSFF = (
        (IOC_WRITE << IOC_DIRSHIFT)
        | (ord("E") << IOC_TYPESHIFT)
        | (0x80 << IOC_NRSHIFT)
        | (sizeof(FFEffect) << IOC_SIZESHIFT)
    )
    EVIOCRMFF = (
        (IOC_WRITE << IOC_DIRSHIFT)
        | (ord("E") << IOC_TYPESHIFT)
        | (0x81 << IOC_NRSHIFT)
        | (sizeof(c_int32) << IOC_SIZESHIFT)
    )

    def _ensure_socketcan_ready(self, interface: str, channel: str, bitrate: int) -> str | None:
        if interface != "socketcan":
            return None
        ip_cmd = shutil.which("ip") or "/sbin/ip"
        commands = [
            [ip_cmd, "link", "set", channel, "down"],
            [ip_cmd, "link", "set", channel, "type", "can", "bitrate", str(bitrate)],
            [ip_cmd, "link", "set", channel, "up"],
        ]
        need_privileged_retry = False
        last_detail = ""
        for cmd in commands:
            try:
                subprocess.run(cmd, check=True, capture_output=True, text=True)
            except FileNotFoundError:
                return f"自动配置 {channel} 失败: 未找到 ip 命令"
            except subprocess.CalledProcessError as exc:
                stderr = (exc.stderr or "").strip()
                stdout = (exc.stdout or "").strip()
                detail = stderr or stdout or "未知错误"
                if "Operation not permitted" in detail:
                    need_privileged_retry = True
                    last_detail = detail
                    break
                return f"自动配置 {channel} 失败: {detail}"
        if not need_privileged_retry:
            return None
        helper = shutil.which("pkexec")
        if not helper:
            return f"自动配置 {channel} 失败: {last_detail}"
        shell_cmd = " && ".join(" ".join(shlex.quote(part) for part in cmd) for cmd in commands)
        try:
            subprocess.run(
                [helper, "/bin/sh", "-lc", shell_cmd],
                check=True,
                capture_output=True,
                text=True,
            )
        except subprocess.CalledProcessError as exc:
            stderr = (exc.stderr or "").strip()
            stdout = (exc.stdout or "").strip()
            detail = stderr or stdout or "权限认证失败"
            return f"自动配置 {channel} 失败: {detail}"
        return None

    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("FW-mini 控制面板")
        self.root.geometry("1320x860")
        self.root.minsize(1180, 760)

        self.controller: FWMiniController | None = None
        self.connected = False
        self.latest: dict[str, Any] = {}
        self.last_feedback_ts = 0.0
        self.unlock_sequence: list[bool] = []
        self.unlock_request_active = False
        self.motion_unlock_armed = True
        self.last_unlock_retry_log_ts = 0.0
        self.unlock_confirmed_until = 0.0
        self.unlock_seen_state = False
        self.motion_unlocked_session = False
        self.last_logged_feedback: dict[str, dict[str, Any]] = {}
        self.last_logged_command: dict[str, Any] | None = None
        self.last_command_log_ts = 0.0
        self.last_crab_angle_deg = 0.0
        self.last_4t4d_angle_deg = 0.0
        now = time.monotonic()
        self.last_steer_cmd_angle_deg = {"4t4d": 0.0, "crab": 0.0}
        self.last_steer_cmd_ts = {"4t4d": now, "crab": now}
        self.last_body_cmd = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
        self.last_body_cmd_ts = now
        self.last_motion_active = False
        self.four_wheel_release_hold_active = False
        self.four_wheel_release_hold_angle_deg = 0.0
        self.four_wheel_release_send_active = False
        self.keyboard_4t4d_angle_deg = 0.0
        self.keyboard_crab_angle_deg = 0.0
        self.keyboard_4t4d_angle_mode = False
        self.keyboard_crab_angle_mode = False
        self.pressed_keys: set[str] = set()
        self.keyboard_override_axes: set[str] = set()
        self._constraint_update_guard = False

        self.interface_var = tk.StringVar(value=default_can_interface())
        self.channel_var = tk.StringVar(value=default_can_channel(default_can_interface()))
        self.bitrate_var = tk.StringVar(value="500000")
        self.period_ms_var = tk.IntVar(value=20)
        self.send_enabled_var = tk.BooleanVar(value=True)
        self.gamepad_enabled_var = tk.BooleanVar(value=False)
        self.status_var = tk.StringVar(value="未连接")
        self.last_update_var = tk.StringVar(value="--")
        self.gamepad_device_var = tk.StringVar(value="/dev/input/js0")
        self.gamepad_status_var = tk.StringVar(value="手柄未启用")

        self.gear_var = tk.StringVar(value="park")
        self.speed_mode_var = tk.StringVar(value="low")
        self.vx_var = tk.DoubleVar(value=0.0)
        self.vy_var = tk.DoubleVar(value=0.0)
        self.wz_var = tk.DoubleVar(value=0.0)

        self.low_beam_var = tk.BooleanVar(value=False)
        self.feedback_motion_vars = {k: tk.StringVar(value="--") for k in ("gear", "vx_mps", "vy_mps", "wz_dps")}
        self.feedback_battery_vars = {k: tk.StringVar(value="--") for k in ("soc_pct", "voltage_v", "current_a", "capacity_ah")}
        self.feedback_io_vars = {k: tk.StringVar(value="--") for k in ("estop", "remote_control", "charge_dock", "manual_charger", "light_mode", "unlock_ok")}
        self.feedback_error_vars = {k: tk.StringVar(value="--") for k in ("level", "type", "component", "code")}
        self.keymap_var = tk.StringVar(
            value="键盘: 1/2/3/4 档位  4T4D 用 W/S 前后+A/D 转向  Crab 用 W/S 行走+A/D 或 Q/E 摆轮  Shift 加快  Ctrl 精细  空格 停止  U 解锁  H 近光灯"
        )
        self.axis_scales: dict[str, tk.Scale] = {}
        self.gamepad_fd: int | None = None
        self.gamepad_event_fd: int | None = None
        self.gamepad_event_path: str | None = None
        self.gamepad_axes: dict[int, float] = {}
        self.gamepad_buttons: dict[int, int] = {}
        self.gamepad_dpad_y = 0
        self.pending_gamepad_gear: str | None = None
        self.last_feedback_gear: str | None = None
        self.last_speed_mode: str = "low"
        self.gamepad_send_latched = True
        self.gamepad_rumble_cleanup_job: str | None = None
        self.gamepad_rumble_active: tuple[int, int] | None = None

        self._build_ui()
        self.apply_platform_defaults(log=False)
        self.gear_var.trace_add("write", self._on_gear_changed)
        self.speed_mode_var.trace_add("write", self._on_speed_mode_changed)
        self.send_enabled_var.trace_add("write", self._on_send_enabled_changed)
        self.vx_var.trace_add("write", self._on_motion_var_changed)
        self.vy_var.trace_add("write", self._on_motion_var_changed)
        self.wz_var.trace_add("write", self._on_motion_var_changed)
        self._apply_gear_constraints()
        self._bind_hotkeys()
        self.root.after(50, self._keyboard_control_loop)
        self.root.after(50, self._gamepad_poll_loop)
        self.root.after(50, self._poll_feedback)
        self.root.after(20, self._send_loop)
        self.root.after(500, self._tick_status)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(2, weight=1)

        top = ttk.Frame(self.root, padding=12)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(1, weight=1)
        top.columnconfigure(3, weight=1)

        ttk.Label(top, text="接口").grid(row=0, column=0, sticky="w")
        ttk.Entry(top, textvariable=self.interface_var, width=12).grid(row=0, column=1, sticky="ew", padx=(6, 12))
        ttk.Label(top, text="通道").grid(row=0, column=2, sticky="w")
        ttk.Entry(top, textvariable=self.channel_var, width=18).grid(row=0, column=3, sticky="ew", padx=(6, 12))
        ttk.Label(top, text="波特率").grid(row=0, column=4, sticky="w")
        ttk.Entry(top, textvariable=self.bitrate_var, width=10).grid(row=0, column=5, sticky="w", padx=(6, 12))
        ttk.Label(top, text="周期(ms)").grid(row=0, column=6, sticky="w")
        ttk.Spinbox(top, from_=10, to=50, increment=1, textvariable=self.period_ms_var, width=6).grid(row=0, column=7, sticky="w", padx=(6, 12))

        self.connect_btn = ttk.Button(top, text="连接", command=self.connect)
        self.connect_btn.grid(row=0, column=8, padx=6)
        self.disconnect_btn = ttk.Button(top, text="断开", command=self.disconnect, state="disabled")
        self.disconnect_btn.grid(row=0, column=9, padx=6)
        ttk.Button(top, text="填入默认", command=self.apply_platform_defaults).grid(row=0, column=10, padx=6)
        ttk.Checkbutton(top, text="手柄", variable=self.gamepad_enabled_var).grid(row=0, column=11, sticky="w", padx=(12, 4))
        ttk.Entry(top, textvariable=self.gamepad_device_var, width=16).grid(row=0, column=12, sticky="w")

        bar = ttk.Frame(self.root, padding=(12, 0, 12, 8))
        bar.grid(row=1, column=0, sticky="ew")
        ttk.Label(bar, text="状态").grid(row=0, column=0, sticky="w")
        ttk.Label(bar, textvariable=self.status_var).grid(row=0, column=1, sticky="w", padx=(6, 16))
        ttk.Label(bar, text="最近反馈").grid(row=0, column=2, sticky="w")
        ttk.Label(bar, textvariable=self.last_update_var).grid(row=0, column=3, sticky="w", padx=(6, 16))
        ttk.Checkbutton(bar, text="启用持续发送", variable=self.send_enabled_var).grid(row=0, column=4, sticky="w")
        ttk.Label(bar, textvariable=self.gamepad_status_var).grid(row=0, column=5, sticky="w", padx=(12, 0))
        ttk.Label(bar, textvariable=self.keymap_var).grid(row=1, column=0, columnspan=6, sticky="w", pady=(6, 0))

        main = ttk.Panedwindow(self.root, orient=tk.HORIZONTAL)
        main.grid(row=2, column=0, sticky="nsew", padx=12, pady=(0, 12))

        left = ttk.Frame(main, padding=8)
        left.columnconfigure(0, weight=1)
        main.add(left, weight=2)

        right = ttk.Frame(main, padding=8)
        right.columnconfigure(0, weight=1)
        main.add(right, weight=2)

        gear_frame = ttk.LabelFrame(left, text="档位与运动控制", padding=10)
        gear_frame.grid(row=0, column=0, sticky="ew", pady=(0, 10))
        for idx, gear in enumerate(("park", "neutral", "4t4d", "crab")):
            ttk.Radiobutton(gear_frame, text=gear, value=gear, variable=self.gear_var).grid(row=0, column=idx, sticky="w", padx=6)

        ttk.Label(gear_frame, text="速度档位").grid(row=1, column=0, sticky="w", pady=(10, 4))
        speed_mode_frame = ttk.Frame(gear_frame)
        speed_mode_frame.grid(row=1, column=1, columnspan=3, sticky="w", pady=(10, 4))
        ttk.Radiobutton(speed_mode_frame, text="低速", value="low", variable=self.speed_mode_var).pack(side=tk.LEFT, padx=(0, 12))
        ttk.Radiobutton(speed_mode_frame, text="中速", value="medium", variable=self.speed_mode_var).pack(side=tk.LEFT, padx=(0, 12))
        ttk.Radiobutton(speed_mode_frame, text="高速", value="high", variable=self.speed_mode_var).pack(side=tk.LEFT)

        self._build_axis_control(gear_frame, row=2, label="X 速度 vx (m/s)", var=self.vx_var, low=-1.2, high=1.2, step=0.01)
        self._build_axis_control(gear_frame, row=3, label="Y 速度 vy (m/s)", var=self.vy_var, low=-1.2, high=1.2, step=0.01)
        self._build_axis_control(gear_frame, row=4, label="角速度 wz (deg/s)", var=self.wz_var, low=-90.0, high=90.0, step=1.0)

        motion_buttons = ttk.Frame(gear_frame)
        motion_buttons.grid(row=5, column=0, columnspan=4, sticky="ew", pady=(10, 0))
        ttk.Button(motion_buttons, text="速度清零", command=self.zero_motion).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Button(motion_buttons, text="立即驻车", command=self.park_now).pack(side=tk.LEFT, padx=(0, 8))
        ttk.Button(motion_buttons, text="解锁车辆", command=self.trigger_unlock).pack(side=tk.LEFT)

        io_frame = ttk.LabelFrame(left, text="灯光", padding=10)
        io_frame.grid(row=1, column=0, sticky="ew", pady=(0, 10))
        ttk.Checkbutton(io_frame, text="近光灯", variable=self.low_beam_var).grid(row=0, column=0, sticky="w", padx=(0, 12))
        ttk.Label(io_frame, text="转向灯和刹车灯由程序自动控制").grid(row=1, column=0, columnspan=2, sticky="w", pady=(10, 0))

        feedback_frame = ttk.LabelFrame(right, text="反馈状态", padding=10)
        feedback_frame.grid(row=0, column=0, sticky="nsew", pady=(0, 10))
        feedback_frame.columnconfigure(0, weight=1)
        feedback_frame.columnconfigure(1, weight=1)
        self._section(feedback_frame, "运动状态", 0, 0, self.feedback_motion_vars, [("档位", "gear"), ("vx", "vx_mps"), ("vy", "vy_mps"), ("wz", "wz_dps")])
        self._section(feedback_frame, "电池状态", 0, 1, self.feedback_battery_vars, [("电量", "soc_pct"), ("电压", "voltage_v"), ("电流", "current_a"), ("容量", "capacity_ah")])
        self._section(feedback_frame, "I/O 状态", 1, 0, self.feedback_io_vars, [("急停", "estop"), ("遥控器", "remote_control"), ("充电桩", "charge_dock"), ("手充", "manual_charger"), ("灯控模式", "light_mode"), ("解锁确认", "unlock_ok")])
        self._section(feedback_frame, "故障状态", 1, 1, self.feedback_error_vars, [("等级", "level"), ("类型", "type"), ("部件", "component"), ("故障码", "code")])

        log_frame = ttk.LabelFrame(right, text="日志", padding=10)
        log_frame.grid(row=1, column=0, sticky="nsew")
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = tk.Text(log_frame, wrap="none", height=18)
        self.log_text.grid(row=0, column=0, sticky="nsew")
        self.log_text.bind("<Key>", self._block_log_edit, add="+")
        self.log_text.bind("<Control-a>", self._select_all_log, add="+")
        self.log_text.bind("<Control-A>", self._select_all_log, add="+")
        self.log_text.bind("<Control-c>", self._copy_log_selection, add="+")
        self.log_text.bind("<Control-C>", self._copy_log_selection, add="+")
        y_scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        y_scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=y_scroll.set)

        right.rowconfigure(1, weight=1)

    def _build_axis_control(self, parent, row: int, label: str, var: tk.DoubleVar, low: float, high: float, step: float) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", padx=(0, 8), pady=(10, 4))
        scale = tk.Scale(
            parent,
            variable=var,
            from_=low,
            to=high,
            resolution=step,
            orient=tk.HORIZONTAL,
            length=320,
            showvalue=0,
        )
        scale.grid(row=row, column=1, columnspan=2, sticky="ew", pady=(10, 4))
        if var is self.vx_var:
            self.axis_scales["vx"] = scale
        elif var is self.vy_var:
            self.axis_scales["vy"] = scale
        elif var is self.wz_var:
            self.axis_scales["wz"] = scale
        ttk.Label(parent, textvariable=var, width=8).grid(row=row, column=3, sticky="w", padx=(8, 0), pady=(10, 4))

    def _section(self, parent, title: str, row: int, col: int, vars_map: dict[str, tk.StringVar], fields: list[tuple[str, str]]) -> None:
        frame = ttk.LabelFrame(parent, text=title, padding=8)
        frame.grid(row=row, column=col, sticky="nsew", padx=6, pady=6)
        frame.columnconfigure(1, weight=1)
        for idx, (label, key) in enumerate(fields):
            ttk.Label(frame, text=label).grid(row=idx, column=0, sticky="w", padx=(0, 8), pady=3)
            ttk.Label(frame, textvariable=vars_map[key]).grid(row=idx, column=1, sticky="w", pady=3)

    def append_log(self, text: str) -> None:
        self.log_text.insert(tk.END, text + "\n")
        line_count = int(self.log_text.index("end-1c").split(".")[0])
        if line_count > 5000:
            self.log_text.delete("1.0", f"{line_count - 4000}.0")
        self.log_text.see(tk.END)

    def _block_log_edit(self, event: tk.Event | None = None) -> str | None:
        if event is not None and (event.state & 0x4):
            keysym = (event.keysym or "").lower()
            if keysym in {"a", "c"}:
                return None
        return "break"

    def _select_all_log(self, _event: tk.Event | None = None) -> str:
        self.log_text.focus_set()
        self.log_text.tag_remove(tk.SEL, "1.0", tk.END)
        self.log_text.tag_add(tk.SEL, "1.0", "end-1c")
        self.log_text.mark_set(tk.INSERT, "1.0")
        self.log_text.see(tk.INSERT)
        return "break"

    def _copy_log_selection(self, _event: tk.Event | None = None) -> str:
        try:
            selected = self.log_text.get(tk.SEL_FIRST, tk.SEL_LAST)
        except tk.TclError:
            return "break"
        self.root.clipboard_clear()
        self.root.clipboard_append(selected)
        return "break"

    def _format_feedback_log(self, name: str, data: dict[str, Any]) -> str:
        if name == "ctrl_fb":
            return (
                f"车体反馈 gear={data.get('gear', '--')} "
                f"vx={float(data.get('vx_mps', 0.0)):.2f} "
                f"vy={float(data.get('vy_mps', 0.0)):.2f} "
                f"wz={float(data.get('wz_dps', 0.0)):.1f}"
            )
        if name == "steering_ctrl_fb":
            return (
                f"转向反馈 gear={data.get('gear', '--')} "
                f"speed={float(data.get('wheel_speed_mps', 0.0)):.2f} "
                f"angle={float(data.get('wheel_angle_deg', 0.0)):.1f}"
            )
        if name == "front_angle_fb":
            return (
                f"前轮角 lf={float(data.get('left_front_angle_deg', 0.0)):.1f} "
                f"rf={float(data.get('right_front_angle_deg', 0.0)):.1f}"
            )
        if name == "rear_angle_fb":
            return (
                f"后轮角 lr={float(data.get('left_rear_angle_deg', 0.0)):.1f} "
                f"rr={float(data.get('right_rear_angle_deg', 0.0)):.1f}"
            )
        if name == "io_fb":
            return (
                f"IO unlock_ok={data.get('unlock_ok', False)} "
                f"brake={data.get('brake', False)} "
                f"turn={data.get('turn', 'off')} "
                f"light={data.get('light_mode', '--')}"
            )
        if name == "error_fb":
            return (
                f"故障 level={data.get('error_level', '--')} "
                f"type={data.get('component_type', '--')} "
                f"id={data.get('component_id', '--')} "
                f"code={data.get('error_code', '--')}"
            )
        return f"{name} {data}"

    def _normalize_feedback_for_log(self, name: str, data: dict[str, Any]) -> dict[str, Any]:
        if name == "ctrl_fb":
            return {
                "gear": data.get("gear"),
                "vx_mps": round(float(data.get("vx_mps", 0.0)), 2),
                "vy_mps": round(float(data.get("vy_mps", 0.0)), 2),
                "wz_dps": round(float(data.get("wz_dps", 0.0)), 1),
            }
        if name == "steering_ctrl_fb":
            return {
                "gear": data.get("gear"),
                "wheel_speed_mps": round(float(data.get("wheel_speed_mps", 0.0)), 2),
                "wheel_angle_deg": round(float(data.get("wheel_angle_deg", 0.0)), 1),
            }
        if name == "front_angle_fb":
            return {
                "left_front_angle_deg": round(float(data.get("left_front_angle_deg", 0.0)), 1),
                "right_front_angle_deg": round(float(data.get("right_front_angle_deg", 0.0)), 1),
            }
        if name == "rear_angle_fb":
            return {
                "left_rear_angle_deg": round(float(data.get("left_rear_angle_deg", 0.0)), 1),
                "right_rear_angle_deg": round(float(data.get("right_rear_angle_deg", 0.0)), 1),
            }
        return {key: value for key, value in data.items() if key != "alive_counter"}

    def _maybe_log_feedback(self, name: str, data: dict[str, Any]) -> None:
        normalized = self._normalize_feedback_for_log(name, data)
        if self.last_logged_feedback.get(name) == normalized:
            return
        self.last_logged_feedback[name] = normalized
        self.append_log(f"{now_text()} {self._format_feedback_log(name, normalized)}")

    def _maybe_log_command(
        self,
        gear: str,
        vx: float,
        vy: float,
        wz: float,
        waiting_unlock: bool,
        unlock_now: bool,
        steering: SteeringCommand | None = None,
        *,
        target_vx: float | None = None,
        target_vy: float | None = None,
        target_wz: float | None = None,
    ) -> None:
        payload = {
            "gear": gear,
            "vx": round(vx, 2),
            "vy": round(vy, 2),
            "wz": round(wz, 1),
            "waiting_unlock": waiting_unlock,
            "unlock": unlock_now,
        }
        if steering is not None:
            payload["steer_speed"] = round(float(steering.speed), 2)
            payload["steer_angle"] = round(float(steering.angle), 1)
        if target_vx is not None and abs(target_vx - vx) >= 0.01:
            payload["target_vx"] = round(float(target_vx), 2)
        if target_vy is not None and abs(target_vy - vy) >= 0.01:
            payload["target_vy"] = round(float(target_vy), 2)
        if target_wz is not None and abs(target_wz - wz) >= 0.5:
            payload["target_wz"] = round(float(target_wz), 1)
        if self.last_logged_command == payload:
            return
        now = time.monotonic()
        if now - self.last_command_log_ts < 0.05:
            self.last_logged_command = payload
            return
        self.last_logged_command = payload
        self.last_command_log_ts = now
        parts = [
            f"命令 gear={gear}",
            f"vx={payload['vx']:.2f}",
            f"vy={payload['vy']:.2f}",
            f"wz={payload['wz']:.1f}",
        ]
        if waiting_unlock:
            parts.append("等待解锁")
        if unlock_now:
            parts.append("unlock=1")
        if steering is not None:
            parts.append(f"steer_speed={payload['steer_speed']:.2f}")
            parts.append(f"steer_angle={payload['steer_angle']:.1f}")
        if "target_vx" in payload:
            parts.append(f"target_vx={payload['target_vx']:.2f}")
        if "target_vy" in payload:
            parts.append(f"target_vy={payload['target_vy']:.2f}")
        if "target_wz" in payload:
            parts.append(f"target_wz={payload['target_wz']:.1f}")
        self.append_log(f"{now_text()} {' '.join(parts)}")

    def _current_steer_feedback_angle(self) -> float:
        return float(self.latest.get("steering_ctrl_fb", {}).get("wheel_angle_deg", 0.0))

    def _current_steer_feedback_speed(self) -> float:
        return float(self.latest.get("steering_ctrl_fb", {}).get("wheel_speed_mps", 0.0))

    def _current_body_feedback_speed(self) -> float:
        return float(self.latest.get("ctrl_fb", {}).get("vx_mps", 0.0))

    def _current_body_feedback_wz(self) -> float:
        return float(self.latest.get("ctrl_fb", {}).get("wz_dps", 0.0))

    def _should_hold_4t4d_release_angle(self) -> bool:
        return (
            abs(self._current_body_feedback_speed()) > self.FOUR_WHEEL_RELEASE_HOLD_VX_MPS
            or abs(self._current_body_feedback_wz()) > self.FOUR_WHEEL_RELEASE_HOLD_WZ_DPS
            or abs(self._current_steer_feedback_speed()) > self.FOUR_WHEEL_RELEASE_HOLD_WHEEL_MPS
        )

    def _same_sign_pair_angle(self, first: float, second: float) -> float | None:
        active = [value for value in (first, second) if abs(value) >= 0.5]
        if not active:
            return 0.0
        sign = 1.0 if active[0] >= 0.0 else -1.0
        if any((1.0 if value >= 0.0 else -1.0) != sign for value in active[1:]):
            return None
        return sign * (sum(abs(value) for value in active) / len(active))

    def _current_4t4d_feedback_angle(self) -> float:
        front = self.latest.get("front_angle_fb", {})
        rear = self.latest.get("rear_angle_fb", {})
        front_angle = self._same_sign_pair_angle(
            float(front.get("left_front_angle_deg", 0.0)),
            float(front.get("right_front_angle_deg", 0.0)),
        )
        rear_angle = self._same_sign_pair_angle(
            float(rear.get("left_rear_angle_deg", 0.0)),
            float(rear.get("right_rear_angle_deg", 0.0)),
        )

        virtual_samples: list[float] = []
        if front_angle is not None and abs(front_angle) >= 0.5:
            virtual_samples.append(front_angle)
        if rear_angle is not None and abs(rear_angle) >= 0.5:
            # 4T4D 下前后桥方向相反，折算成统一“转向目标角”时后桥需要反号。
            virtual_samples.append(-rear_angle)
        if virtual_samples:
            virtual_angle = sum(virtual_samples) / len(virtual_samples)
            return max(-self.FOUR_WHEEL_MAX_ANGLE_DEG, min(self.FOUR_WHEEL_MAX_ANGLE_DEG, virtual_angle))

        fallback = self._current_steer_feedback_angle()
        if abs(fallback) <= self.FOUR_WHEEL_MAX_ANGLE_DEG + 2.0:
            return fallback

        last_cmd = self.last_steer_cmd_angle_deg.get("4t4d", 0.0)
        if abs(last_cmd) <= self.FOUR_WHEEL_MAX_ANGLE_DEG + 2.0:
            return last_cmd
        return 0.0

    def _hold_current_steer_angle(self, gear: str) -> float:
        angle = self._current_4t4d_feedback_angle() if gear == "4t4d" else self._current_steer_feedback_angle()
        now = time.monotonic()
        self.last_steer_cmd_angle_deg[gear] = angle
        self.last_steer_cmd_ts[gear] = now
        return angle

    def _begin_4t4d_release_hold(self) -> None:
        angle = self._current_4t4d_feedback_angle()
        now = time.monotonic()
        self.four_wheel_release_hold_active = True
        self.four_wheel_release_send_active = True
        self.four_wheel_release_hold_angle_deg = angle
        self.last_steer_cmd_angle_deg["4t4d"] = angle
        self.last_steer_cmd_ts["4t4d"] = now
        self.last_4t4d_angle_deg = angle

    def _clear_4t4d_release_hold(self) -> None:
        self.four_wheel_release_hold_active = False
        self.four_wheel_release_send_active = False
        self.four_wheel_release_hold_angle_deg = 0.0

    def _sync_steer_command_state_to_feedback(self, gear: str) -> None:
        if gear not in {"4t4d", "crab"}:
            return
        self._hold_current_steer_angle(gear)

    def _reset_steer_command_state(self, *gears: str) -> None:
        now = time.monotonic()
        targets = gears or ("4t4d", "crab")
        for gear in targets:
            self.last_steer_cmd_angle_deg[gear] = 0.0
            self.last_steer_cmd_ts[gear] = now
        if not gears or "4t4d" in gears:
            self._clear_4t4d_release_hold()

    def _reset_body_command_state(self) -> None:
        self.last_body_cmd = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
        self.last_body_cmd_ts = time.monotonic()

    def _should_continue_4t4d_release_send(self) -> bool:
        return (
            abs(self._current_body_feedback_speed()) > self.FOUR_WHEEL_RELEASE_CMD_VX_MPS
            or abs(self._current_body_feedback_wz()) > self.FOUR_WHEEL_RELEASE_CMD_WZ_DPS
            or abs(self._current_steer_feedback_speed()) > self.FOUR_WHEEL_RELEASE_HOLD_WHEEL_MPS
        )

    def _slew_axis(self, prev: float, target: float, accel: float, decel: float, dt: float) -> float:
        if abs(target) > abs(prev) and prev * target >= 0.0:
            step = accel * dt
        else:
            step = decel * dt
        if prev < target:
            value = min(prev + step, target)
        elif prev > target:
            value = max(prev - step, target)
        else:
            value = target
        if abs(value) < 1e-4 and abs(target) < 1e-4:
            return 0.0
        return value

    def _slew_limited_body_command(self, vx: float, vy: float, wz: float) -> tuple[float, float, float]:
        now = time.monotonic()
        dt = max(0.02, min(now - self.last_body_cmd_ts, 0.25))
        next_vx = self._slew_axis(
            self.last_body_cmd["vx"], vx, self.BODY_LINEAR_ACCEL_MPS2, self.BODY_LINEAR_DECEL_MPS2, dt
        )
        next_vy = self._slew_axis(
            self.last_body_cmd["vy"], vy, self.BODY_LINEAR_ACCEL_MPS2, self.BODY_LINEAR_DECEL_MPS2, dt
        )
        next_wz = self._slew_axis(
            self.last_body_cmd["wz"], wz, self.BODY_YAW_ACCEL_DPS2, self.BODY_YAW_DECEL_DPS2, dt
        )
        self.last_body_cmd = {"vx": next_vx, "vy": next_vy, "wz": next_wz}
        self.last_body_cmd_ts = now
        return next_vx, next_vy, next_wz

    def _normalize_crab_target(self, vx: float, vy: float) -> tuple[float, float]:
        speed = math.hypot(vx, vy)
        if speed < self.CRAB_DEADBAND_MPS:
            return 0.0, 0.0
        if abs(vx) < self.CRAB_DEADBAND_MPS:
            return (90.0 if vy >= 0.0 else -90.0), abs(vy)
        if abs(vy) < self.CRAB_DEADBAND_MPS:
            return 0.0, vx
        angle = math.degrees(math.atan2(vy, vx))
        wheel_speed = speed
        if angle > 90.0:
            angle -= 180.0
            wheel_speed = -wheel_speed
        elif angle < -90.0:
            angle += 180.0
            wheel_speed = -wheel_speed
        return angle, wheel_speed

    def _project_crab_body_velocity(self, speed: float, angle_deg: float) -> tuple[float, float]:
        if abs(speed) < self.CRAB_DEADBAND_MPS:
            return 0.0, 0.0
        angle_rad = math.radians(angle_deg)
        vx = speed * math.cos(angle_rad)
        vy = speed * math.sin(angle_rad)
        return vx, vy

    def _crab_motion_angle_limit(self, speed: float) -> float:
        vx_limit = max(self._speed_limit("vx"), 0.01)
        ratio = max(0.0, min(1.0, abs(speed) / vx_limit))
        return self.CRAB_KEYBOARD_MAX_ANGLE_DEG - (
            self.CRAB_KEYBOARD_MAX_ANGLE_DEG - self.CRAB_MOVING_MAX_ANGLE_DEG
        ) * ratio

    def _current_crab_target_angle(self) -> float:
        if self.keyboard_crab_angle_mode:
            return max(-self.CRAB_KEYBOARD_MAX_ANGLE_DEG, min(self.CRAB_KEYBOARD_MAX_ANGLE_DEG, self.keyboard_crab_angle_deg))
        if abs(self.last_crab_angle_deg) > 0.1:
            return self.last_crab_angle_deg
        return self._current_steer_feedback_angle()

    def _slew_limited_steer_angle(
        self, gear: str, target_angle: float, *, idle_hold: bool = False, rate_override: float | None = None
    ) -> float:
        now = time.monotonic()
        prev_angle = self.last_steer_cmd_angle_deg.get(gear, 0.0)
        prev_ts = self.last_steer_cmd_ts.get(gear, now)
        dt = max(0.02, min(now - prev_ts, 0.25))
        rate = rate_override if rate_override is not None else (
            self.CRAB_STEER_SLEW_DEG_PER_SEC if gear == "crab" else self.FOUR_WHEEL_STEER_SLEW_DEG_PER_SEC
        )
        max_delta = rate * dt
        angle = max(prev_angle - max_delta, min(prev_angle + max_delta, target_angle))
        feedback_angle = self._current_4t4d_feedback_angle() if gear == "4t4d" else self._current_steer_feedback_angle()
        if idle_hold and abs(target_angle) <= self.STEER_IDLE_HOLD_DEG and abs(feedback_angle) <= self.STEER_IDLE_HOLD_DEG:
            angle = feedback_angle
        if abs(angle) < 0.2 and abs(target_angle) <= self.STEER_IDLE_HOLD_DEG:
            angle = 0.0
        self.last_steer_cmd_angle_deg[gear] = angle
        self.last_steer_cmd_ts[gear] = now
        return angle

    def _build_steering_command(self, gear: str, vx: float, vy: float, wz: float) -> SteeringCommand:
        if gear in {"park", "neutral"}:
            self.last_crab_angle_deg = 0.0
            self.last_4t4d_angle_deg = 0.0
            self._reset_steer_command_state()
            return SteeringCommand(gear, 0.0, 0.0)
        if gear == "crab":
            if self.keyboard_crab_angle_mode:
                angle = max(-self.CRAB_KEYBOARD_MAX_ANGLE_DEG, min(self.CRAB_KEYBOARD_MAX_ANGLE_DEG, self.keyboard_crab_angle_deg))
                self.last_crab_angle_deg = angle
                speed = vx
                if abs(speed) < self.CRAB_DEADBAND_MPS and abs(angle) > 0.2:
                    return SteeringCommand(gear, 0.0, angle)
                return SteeringCommand(gear, speed, angle)
            target_angle, target_speed = self._normalize_crab_target(vx, vy)
            if abs(target_speed) < self.CRAB_DEADBAND_MPS:
                self.last_crab_angle_deg = 0.0
                return SteeringCommand(gear, 0.0, 0.0)
            angle = self._slew_limited_steer_angle(gear, target_angle)
            self.last_crab_angle_deg = angle
            return SteeringCommand(gear, target_speed, angle)
        # 4T4D 下低速转向用更保守的角度策略，避免原地附近大角度来回扫动。
        if self.keyboard_4t4d_angle_mode:
            angle = max(-self.FOUR_WHEEL_MAX_ANGLE_DEG, min(self.FOUR_WHEEL_MAX_ANGLE_DEG, self.keyboard_4t4d_angle_deg))
            self.last_4t4d_angle_deg = angle
            if abs(vx) < self.MIN_TURN_SPEED_MPS:
                if abs(angle) > 0.2:
                    return SteeringCommand(gear, 0.0, angle)
                return SteeringCommand(gear, 0.0, 0.0)
            return SteeringCommand(gear, vx, angle)
        idle_hold = abs(vx) < self.MIN_TURN_SPEED_MPS and abs(wz) < 0.2
        if idle_hold:
            # 零速阶段本身不应该再下发新的 4T4D 转向目标；实际发送层会直接跳过 steer 帧。
            # 这里仅返回一个占位值，避免调用方继续使用上一段运动中的 steering 命令。
            return SteeringCommand(gear, 0.0, 0.0)
        if abs(vx) < self.MIN_TURN_SPEED_MPS:
            low_speed_limit = self.FOUR_WHEEL_MAX_ANGLE_DEG if abs(wz) >= 20.0 else self.FOUR_WHEEL_LOW_SPEED_MAX_ANGLE_DEG
            target_angle = max(
                -low_speed_limit,
                min(low_speed_limit, wz * self.FOUR_WHEEL_LOW_SPEED_WZ_GAIN),
            )
            angle = self._slew_limited_steer_angle(gear, target_angle)
            self.last_4t4d_angle_deg = angle
            # 持续按 A/D 时始终发一个很小的 steering speed，用来把轮角稳定顶在目标上。
            return SteeringCommand(gear, self.FOUR_WHEEL_CRAWL_MPS, angle)
        else:
            yaw_rate_rad_s = math.radians(wz)
            target_angle = math.degrees(math.atan2(self.TURN_WHEELBASE_M * yaw_rate_rad_s, abs(vx)))
            target_angle = max(-self.FOUR_WHEEL_MAX_ANGLE_DEG, min(self.FOUR_WHEEL_MAX_ANGLE_DEG, target_angle))
            if vx < 0:
                target_angle = -target_angle
        if abs(target_angle) < 0.3 and abs(wz) < 0.2:
            target_angle = 0.0
        angle = self._slew_limited_steer_angle(gear, target_angle)
        self.last_4t4d_angle_deg = angle
        wheel_speed = vx if abs(vx) > 1e-6 else 0.0
        return SteeringCommand(gear, wheel_speed, angle)

    def apply_platform_defaults(self, log: bool = True) -> None:
        interface = default_can_interface()
        channel = default_can_channel(interface)
        self.interface_var.set(interface)
        self.channel_var.set(channel)
        if log:
            self.append_log(f"{now_text()} 已填入当前平台默认参数: {interface} / {channel}")

    def _bind_hotkeys(self) -> None:
        self.root.bind_all("<KeyPress>", self._on_key_press, add="+")
        self.root.bind_all("<KeyRelease>", self._on_key_release, add="+")

    def _focused_on_text_input(self, widget: Any) -> bool:
        try:
            widget_class = widget.winfo_class()
        except Exception:
            return False
        return widget_class in {"Entry", "TEntry", "Spinbox", "TSpinbox", "Text"}

    def _adjust_var(self, var: tk.DoubleVar, delta: float, low: float, high: float) -> None:
        value = float(var.get()) + float(delta)
        value = max(low, min(high, value))
        var.set(round(value, 3))

    def _keyboard_target_ratio(self) -> float:
        ratio = 0.6
        if "shift_l" in self.pressed_keys or "shift_r" in self.pressed_keys:
            ratio = 1.0
        if "control_l" in self.pressed_keys or "control_r" in self.pressed_keys:
            ratio = 0.3
        return ratio

    def _close_gamepad(self) -> None:
        self._clear_pending_gamepad_rumble()
        if self.gamepad_fd is not None:
            try:
                os.close(self.gamepad_fd)
            except OSError:
                pass
            self.gamepad_fd = None
        if self.gamepad_event_fd is not None:
            try:
                os.close(self.gamepad_event_fd)
            except OSError:
                pass
            self.gamepad_event_fd = None
        self.gamepad_event_path = None

    def _gamepad_fail_safe_stop(self, reason: str) -> None:
        gear = self.gear_var.get()
        self.gamepad_send_latched = True
        self.send_enabled_var.set(True)
        self.vx_var.set(0.0)
        self.vy_var.set(0.0)
        self.wz_var.set(0.0)
        self.keyboard_crab_angle_mode = False
        self.keyboard_crab_angle_deg = 0.0
        self.last_crab_angle_deg = 0.0
        self.keyboard_4t4d_angle_mode = False
        self.keyboard_4t4d_angle_deg = 0.0
        self.last_4t4d_angle_deg = 0.0
        self._reset_body_command_state()
        self._clear_4t4d_release_hold()
        self._reset_steer_command_state()
        if self.connected and self.controller is not None and gear in {"park", "neutral", "4t4d", "crab"}:
            try:
                self.controller.send_body(BodyCommand(gear=gear, vx=0.0, vy=0.0, wz=0.0))
                if gear in {"neutral", "4t4d", "crab", "park"}:
                    self.controller.send_steering(SteeringCommand(gear=gear, wheel_speed=0.0, wheel_angle=0.0))
                self._maybe_log_command(
                    gear,
                    0.0,
                    0.0,
                    0.0,
                    False,
                    False,
                    SteeringCommand(gear=gear, wheel_speed=0.0, wheel_angle=0.0),
                )
            except Exception as exc:
                self.append_log(f"{now_text()} 手柄断链急停发送失败: {exc}")
        self.append_log(f"{now_text()} {reason}，已保持当前档位并清零速度")
        self.status_var.set(f"手柄链路异常，保持 {gear} 档并清零速度")

    def _detect_gamepad_event_path(self, js_path: str) -> str | None:
        try:
            resolved_js = os.path.realpath(js_path)
            by_id_dir = "/dev/input/by-id"
            if not os.path.isdir(by_id_dir):
                raise FileNotFoundError
            for name in os.listdir(by_id_dir):
                if not name.endswith("-joystick") or name.endswith("-event-joystick"):
                    continue
                full = os.path.join(by_id_dir, name)
                if os.path.realpath(full) != resolved_js:
                    continue
                event_link = full.replace("-joystick", "-event-joystick")
                if os.path.exists(event_link):
                    return os.path.realpath(event_link)
        except OSError:
            pass
        try:
            js_name = os.path.basename(os.path.realpath(js_path))
            sys_input = os.path.join("/sys/class/input", js_name, "device")
            if os.path.isdir(sys_input):
                for name in os.listdir(sys_input):
                    if name.startswith("event"):
                        candidate = os.path.join("/dev/input", name)
                        if os.path.exists(candidate):
                            return candidate
        except OSError:
            pass
        return None

    def _open_gamepad_rumble_fd(self) -> int | None:
        path = self.gamepad_device_var.get().strip() or "/dev/input/js0"
        event_path = self.gamepad_event_path or self._detect_gamepad_event_path(path)
        self.gamepad_event_path = event_path
        if not event_path:
            self.append_log(f"{now_text()} 手柄震动失败: 未找到对应 event 设备")
            return None
        try:
            try:
                fd = os.open(event_path, os.O_RDWR | os.O_NONBLOCK)
            except OSError:
                fd = os.open(event_path, os.O_WRONLY | os.O_NONBLOCK)
            if self.gamepad_fd is not None and self.gamepad_status_var.get().startswith("手柄已连接:"):
                self.gamepad_status_var.set(f"手柄已连接: {path} / rumble {os.path.basename(event_path)}")
            return fd
        except OSError as exc:
            self.append_log(f"{now_text()} 手柄震动失败: {type(exc).__name__}: {exc}")
            return None

    def _erase_gamepad_rumble_effect(self, fd: int, effect_id: int) -> None:
        try:
            import fcntl
            fcntl.ioctl(fd, self.EVIOCRMFF, c_int32(effect_id))
        except Exception:
            pass
        try:
            os.close(fd)
        except OSError:
            pass
        if self.gamepad_rumble_active == (fd, effect_id):
            self.gamepad_rumble_active = None
        self.gamepad_rumble_cleanup_job = None

    def _clear_pending_gamepad_rumble(self) -> None:
        if self.gamepad_rumble_cleanup_job is not None:
            try:
                self.root.after_cancel(self.gamepad_rumble_cleanup_job)
            except Exception:
                pass
            self.gamepad_rumble_cleanup_job = None
        if self.gamepad_rumble_active is not None:
            fd, effect_id = self.gamepad_rumble_active
            self.gamepad_rumble_active = None
            self._erase_gamepad_rumble_effect(fd, effect_id)

    def _trigger_gamepad_rumble(self, *, strong: int, weak: int, duration_ms: int) -> bool:
        self._clear_pending_gamepad_rumble()
        fd = self._open_gamepad_rumble_fd()
        if fd is None:
            return False
        try:
            effect = FFEffect()
            effect.type = self.FF_RUMBLE
            effect.id = -1
            effect.direction = 0
            effect.trigger.button = 0
            effect.trigger.interval = 0
            effect.replay.length = duration_ms
            effect.replay.delay = 0
            effect.u.rumble.strong_magnitude = strong
            effect.u.rumble.weak_magnitude = weak
            import fcntl
            fcntl.ioctl(fd, self.EVIOCSFF, effect)

            event = InputEvent()
            now = time.time()
            event.tv_sec = int(now)
            event.tv_usec = int((now - int(now)) * 1_000_000)
            event.type = self.EV_FF
            event.code = effect.id
            event.value = 1
            os.write(fd, bytes(event))
            self.gamepad_rumble_active = (fd, int(effect.id))
            self.gamepad_rumble_cleanup_job = self.root.after(
                duration_ms + 50,
                lambda effect_fd=fd, effect_id=int(effect.id): self._erase_gamepad_rumble_effect(effect_fd, effect_id),
            )
            return True
        except Exception as exc:
            try:
                os.close(fd)
            except OSError:
                pass
            self.append_log(f"{now_text()} 手柄震动失败: {type(exc).__name__}: {exc}")
            return False

    def _open_gamepad_if_needed(self) -> None:
        if not self.gamepad_enabled_var.get():
            self._close_gamepad()
            self.gamepad_status_var.set("手柄未启用")
            return
        if self.gamepad_fd is not None:
            return
        path = self.gamepad_device_var.get().strip() or "/dev/input/js0"
        try:
            self.gamepad_fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            self.gamepad_event_path = self._detect_gamepad_event_path(path)
            self.gamepad_axes.clear()
            self.gamepad_buttons.clear()
            self.gamepad_dpad_y = 0
            self.gamepad_send_latched = self.send_enabled_var.get()
            if self.gamepad_event_path:
                self.gamepad_status_var.set(f"手柄已连接: {path} / rumble {os.path.basename(self.gamepad_event_path)}")
            else:
                self.gamepad_status_var.set(f"手柄已连接: {path}")
            self.append_log(f"{now_text()} 手柄已连接 {path}")
        except OSError as exc:
            self.gamepad_status_var.set(f"手柄未连接: {path}")
            if "未连接" not in self.status_var.get():
                self.status_var.set(f"手柄打开失败: {exc}")

    def _normalize_gamepad_axis(self, raw: int) -> float:
        value = max(-1.0, min(1.0, raw / self.GAMEPAD_AXIS_MAX))
        if abs(value) < self.GAMEPAD_DEADZONE:
            return 0.0
        return value

    def _step_speed_mode(self, delta: int) -> None:
        modes = ["low", "medium", "high"]
        current = self.speed_mode_var.get()
        try:
            idx = modes.index(current)
        except ValueError:
            idx = 0
        next_idx = max(0, min(len(modes) - 1, idx + delta))
        if next_idx != idx:
            self.speed_mode_var.set(modes[next_idx])
            self.append_log(f"{now_text()} 手柄震动触发: 速度档切换到 {modes[next_idx]}")
            self._trigger_gamepad_rumble(strong=0xF000, weak=0xD000, duration_ms=320)

    def _handle_gamepad_button(self, number: int, pressed: int) -> None:
        self.gamepad_buttons[number] = pressed
        if not pressed:
            return
        if number == 0:
            self.gear_var.set("4t4d")
            self.pending_gamepad_gear = "4t4d"
            self._trigger_gamepad_rumble(strong=0xE000, weak=0xC000, duration_ms=180)
        elif number == 1:
            self.gear_var.set("crab")
            self.pending_gamepad_gear = "crab"
            self._trigger_gamepad_rumble(strong=0xE000, weak=0xC000, duration_ms=180)
        elif number == 2:
            self.gear_var.set("park")
            self.pending_gamepad_gear = "park"
            self._trigger_gamepad_rumble(strong=0xE000, weak=0xC000, duration_ms=180)
        elif number == 3:
            self.gear_var.set("neutral")
            self.pending_gamepad_gear = "neutral"
            self._trigger_gamepad_rumble(strong=0xE000, weak=0xC000, duration_ms=180)

    def _handle_gamepad_axis(self, number: int, value: float) -> None:
        self.gamepad_axes[number] = value
        if number == 7:
            dpad_y = -1 if value <= -0.5 else 1 if value >= 0.5 else 0
            if dpad_y != self.gamepad_dpad_y:
                if dpad_y == -1:
                    self._step_speed_mode(+1)
                elif dpad_y == 1:
                    self._step_speed_mode(-1)
                self.gamepad_dpad_y = dpad_y

    def _apply_gamepad_motion(self) -> None:
        rt_axis_raw = self.gamepad_axes.get(5, -1.0)
        rt_axis = max(0.0, min(1.0, (rt_axis_raw + 1.0) * 0.5))
        if self.gamepad_send_latched:
            self.gamepad_send_latched = rt_axis >= self.GAMEPAD_SEND_RELEASE_THRESHOLD
        else:
            self.gamepad_send_latched = rt_axis >= self.GAMEPAD_SEND_TRIGGER_THRESHOLD
        self.send_enabled_var.set(self.gamepad_send_latched)

        gear = self.gear_var.get()
        if gear not in {"4t4d", "crab"}:
            self.vx_var.set(0.0)
            self.vy_var.set(0.0)
            self.wz_var.set(0.0)
            return

        left_x = self.gamepad_axes.get(0, 0.0)
        right_y = self.gamepad_axes.get(4, 0.0)

        speed_limit = self._speed_limit("vx")
        vx = -right_y * speed_limit * self.GAMEPAD_DRIVE_GAIN
        self.vx_var.set(round(vx, 3))
        if gear == "4t4d":
            wz = self._clamp_axis_to_speed_mode("wz", -left_x * self._speed_limit("wz") * self.GAMEPAD_STEER_GAIN)
            self.wz_var.set(round(wz, 3))
            self.vy_var.set(0.0)
        elif gear == "crab":
            # Crab 手柄模式：
            # 1. 静止时左摇杆只线性摆轮，速度保持 0
            # 2. 先静止打满轮角再走时，保持该轮角
            # 3. 已经在行走时再左右打角，则按速度自动收角，不会硬顶到 90 度
            self.keyboard_crab_angle_mode = True
            if abs(vx) < self.CRAB_DEADBAND_MPS:
                self.keyboard_crab_angle_deg = max(
                    -self.CRAB_KEYBOARD_MAX_ANGLE_DEG,
                    min(self.CRAB_KEYBOARD_MAX_ANGLE_DEG, -left_x * self.CRAB_KEYBOARD_MAX_ANGLE_DEG),
                )
                self.vy_var.set(0.0)
            else:
                motion_limit = self._crab_motion_angle_limit(vx)
                if abs(self.last_crab_angle_deg) > motion_limit and abs(left_x) > 0.05:
                    self.keyboard_crab_angle_deg = self.last_crab_angle_deg
                else:
                    self.keyboard_crab_angle_deg = max(-motion_limit, min(motion_limit, -left_x * motion_limit))
                self.vy_var.set(0.0)
            self.wz_var.set(0.0)
        self._enforce_motion_constraints()

    def _gamepad_poll_loop(self) -> None:
        self._open_gamepad_if_needed()
        if self.gamepad_fd is not None:
            path = self.gamepad_device_var.get().strip() or "/dev/input/js0"
            if not os.path.exists(path):
                self._close_gamepad()
                self.gamepad_status_var.set("手柄已断开")
                self._gamepad_fail_safe_stop("检测到手柄接收器断链")
                self.root.after(50, self._gamepad_poll_loop)
                return
            while True:
                try:
                    data = os.read(self.gamepad_fd, 8)
                except BlockingIOError:
                    break
                except OSError:
                    self._close_gamepad()
                    self.gamepad_status_var.set("手柄已断开")
                    self._gamepad_fail_safe_stop("检测到手柄发送器信号丢失")
                    break
                if len(data) < 8:
                    break
                _ts, value, event_type, number = struct.unpack("IhBB", data)
                event_type &= ~0x80
                if event_type == 0x02:
                    self._handle_gamepad_axis(number, self._normalize_gamepad_axis(value))
                elif event_type == 0x01:
                    self._handle_gamepad_button(number, int(value))
            if self.gamepad_fd is not None:
                self._apply_gamepad_motion()
        self.root.after(50, self._gamepad_poll_loop)

    def _keyboard_axis_gain(self, axis: str, direction: int) -> float:
        if axis == "wz":
            return self.FOUR_WHEEL_LEFT_WZ_GAIN if direction > 0 else self.FOUR_WHEEL_RIGHT_WZ_GAIN
        if axis == "vy":
            return self.CRAB_LEFT_VY_GAIN if direction > 0 else self.CRAB_RIGHT_VY_GAIN
        return 1.0

    def _approach_value(self, current: float, target: float, step: float) -> float:
        if current < target:
            return min(current + step, target)
        if current > target:
            return max(current - step, target)
        return current

    def _speed_limit(self, axis: str) -> float:
        return float(self.SPEED_LIMITS[self.speed_mode_var.get()][axis])

    def _clamp_axis_to_speed_mode(self, axis: str, value: float) -> float:
        limit = self._speed_limit(axis)
        return max(-limit, min(limit, value))

    def _apply_speed_limits(self) -> None:
        self.vx_var.set(round(self._clamp_axis_to_speed_mode("vx", float(self.vx_var.get())), 3))
        self.vy_var.set(round(self._clamp_axis_to_speed_mode("vy", float(self.vy_var.get())), 3))
        self.wz_var.set(round(self._clamp_axis_to_speed_mode("wz", float(self.wz_var.get())), 3))

        self.axis_scales["vx"].configure(from_=-self._speed_limit("vx"), to=self._speed_limit("vx"))
        self.axis_scales["vy"].configure(from_=-self._speed_limit("vy"), to=self._speed_limit("vy"))
        self.axis_scales["wz"].configure(from_=-self._speed_limit("wz"), to=self._speed_limit("wz"))
        self._sync_scale_positions()

    def _clamped_motion_values(self) -> tuple[float, float, float]:
        vx = float(self.vx_var.get()) if self._axis_allowed("vx") else 0.0
        vy = float(self.vy_var.get()) if self._axis_allowed("vy") else 0.0
        wz = float(self.wz_var.get()) if self._axis_allowed("wz") else 0.0
        gear = self.gear_var.get()
        return (
            round(self._clamp_axis_to_speed_mode("vx", vx), 3),
            round(self._clamp_axis_to_speed_mode("vy", vy), 3),
            round(self._clamp_axis_to_speed_mode("wz", wz), 3),
        )

    def _enforce_motion_constraints(self) -> None:
        if self._constraint_update_guard:
            return
        vx, vy, wz = self._clamped_motion_values()
        self._constraint_update_guard = True
        try:
            self.vx_var.set(vx)
            self.vy_var.set(vy)
            self.wz_var.set(wz)
        finally:
            self._constraint_update_guard = False
        self._sync_scale_positions()

    def _sync_scale_positions(self) -> None:
        for axis, var in (("vx", self.vx_var), ("vy", self.vy_var), ("wz", self.wz_var)):
            scale = self.axis_scales.get(axis)
            if scale is not None:
                scale.set(float(var.get()))
        self.root.update_idletasks()

    def _axis_allowed(self, axis: str) -> bool:
        gear = self.gear_var.get()
        if gear in {"park", "neutral"}:
            return False
        if gear == "4t4d":
            return axis in {"vx", "wz"}
        if gear == "crab":
            return axis in {"vx", "vy"}
        return False

    def _apply_gear_constraints(self) -> None:
        self._apply_speed_limits()
        self._enforce_motion_constraints()

        for axis, scale in self.axis_scales.items():
            scale.configure(state=tk.NORMAL if self._axis_allowed(axis) else tk.DISABLED)

        gear = self.gear_var.get()
        if gear == "park":
            self.status_var.set("当前为驻车档，仅允许保持静止")
        elif gear == "neutral":
            self.status_var.set("当前为空挡，仅用于过渡/保持不驱动")
        elif gear == "4t4d":
            self.status_var.set("当前为 4T4D：W/S 控速度，A/D 控角速度")
        elif gear == "crab":
            self.status_var.set("当前为 Crab：A/D 或 Q/E 摆轮，W/S 沿当前轮角行走")

    def _on_gear_changed(self, *_args: object) -> None:
        self._reset_body_command_state()
        self._reset_steer_command_state()
        self.last_crab_angle_deg = 0.0
        self.last_4t4d_angle_deg = 0.0
        self.keyboard_4t4d_angle_deg = 0.0
        self.keyboard_crab_angle_deg = 0.0
        self.keyboard_4t4d_angle_mode = False
        self.keyboard_crab_angle_mode = False
        self._apply_gear_constraints()

    def _on_speed_mode_changed(self, *_args: object) -> None:
        self._apply_gear_constraints()

    def _on_send_enabled_changed(self, *_args: object) -> None:
        if self.send_enabled_var.get():
            return
        if self.connected and self.controller is not None:
            gear = self.gear_var.get()
            if gear in {"4t4d", "crab"}:
                try:
                    self.controller.send_body(BodyCommand(gear=gear, vx=0.0, vy=0.0, wz=0.0))
                    self._maybe_log_command(
                        gear,
                        0.0,
                        0.0,
                        0.0,
                        False,
                        False,
                        None,
                    )
                    self.append_log(f"{now_text()} 已停止持续发送，保持当前档位 {gear}")
                except Exception as exc:
                    self.append_log(f"{now_text()} 停止持续发送失败: {exc}")
        self.vx_var.set(0.0)
        self.vy_var.set(0.0)
        self.wz_var.set(0.0)
        self._reset_body_command_state()

    def _on_motion_var_changed(self, *_args: object) -> None:
        self._enforce_motion_constraints()

    def _on_key_press(self, event: tk.Event) -> None:
        if self._focused_on_text_input(event.widget):
            return
        key = (event.keysym or "").lower()
        if not key:
            return
        first_press = key not in self.pressed_keys
        self.pressed_keys.add(key)

        handled = True
        if key == "1":
            self.gear_var.set("park")
        elif key == "2":
            self.gear_var.set("neutral")
        elif key == "3":
            self.gear_var.set("4t4d")
        elif key == "4":
            self.gear_var.set("crab")
        elif key in {"w", "s", "q", "e", "a", "d"}:
            if key in {"w", "s"}:
                self.keyboard_override_axes.add("vx")
            elif key in {"q", "a"} and self.gear_var.get() == "crab":
                self.keyboard_crab_angle_mode = False
                self.keyboard_crab_angle_deg = 0.0
                self.keyboard_override_axes.add("vy")
            elif key in {"e", "d"} and self.gear_var.get() == "crab":
                self.keyboard_crab_angle_mode = False
                self.keyboard_crab_angle_deg = 0.0
                self.keyboard_override_axes.add("vy")
            elif key in {"a", "d"}:
                self.keyboard_4t4d_angle_mode = False
                self.keyboard_4t4d_angle_deg = 0.0
                self.keyboard_override_axes.add("wz")
        elif key == "space":
            if first_press:
                self.zero_motion()
        elif key == "u":
            if first_press:
                self.trigger_unlock()
        elif key == "h":
            if first_press:
                self.low_beam_var.set(not self.low_beam_var.get())
        else:
            handled = False

        if handled:
            self.status_var.set(
                f"键盘控制 gear={self.gear_var.get()} vx={self.vx_var.get():.2f} vy={self.vy_var.get():.2f} wz={self.wz_var.get():.1f}"
            )

    def _on_key_release(self, event: tk.Event) -> None:
        key = (event.keysym or "").lower()
        if key:
            self.pressed_keys.discard(key)

    def _keyboard_control_loop(self) -> None:
        self._enforce_motion_constraints()
        updated = False
        target_ratio = self._keyboard_target_ratio()

        def update_axis(axis: str, positive_key: str, negative_key: str, var: tk.DoubleVar, step: float) -> None:
            nonlocal updated
            direction = int(positive_key in self.pressed_keys) - int(negative_key in self.pressed_keys)
            axis_allowed = self._axis_allowed(axis)
            current = float(var.get())
            if direction and axis_allowed:
                self.keyboard_override_axes.add(axis)
                gain = self._keyboard_axis_gain(axis, direction)
                target = direction * self._speed_limit(axis) * target_ratio * gain
                target = self._clamp_axis_to_speed_mode(axis, target)
                new_value = target
                if abs(new_value - current) > 1e-9:
                    var.set(round(new_value, 3))
                    updated = True
                return
            if axis in self.keyboard_override_axes:
                new_value = 0.0
                if abs(new_value - current) > 1e-9:
                    var.set(round(new_value, 3))
                    updated = True
                else:
                    self.keyboard_override_axes.discard(axis)

        gear = self.gear_var.get()
        update_axis("vx", "w", "s", self.vx_var, 0.01)
        if gear == "4t4d":
            update_axis("wz", "a", "d", self.wz_var, 0.1)
        elif gear == "crab":
            update_axis("vy", "q", "e", self.vy_var, 0.01)
            if "a" in self.pressed_keys and "q" not in self.pressed_keys:
                if abs(float(self.vy_var.get()) - self._speed_limit("vy") * target_ratio) > 1e-9:
                    self.vy_var.set(round(self._speed_limit("vy") * target_ratio, 3))
                    self.keyboard_override_axes.add("vy")
                    updated = True
            elif "d" in self.pressed_keys and "e" not in self.pressed_keys:
                if abs(float(self.vy_var.get()) + self._speed_limit("vy") * target_ratio) > 1e-9:
                    self.vy_var.set(round(-self._speed_limit("vy") * target_ratio, 3))
                    self.keyboard_override_axes.add("vy")
                    updated = True
            if abs(float(self.wz_var.get())) > 1e-9:
                self.wz_var.set(0.0)
                updated = True

        if updated:
            self.status_var.set(
                f"键盘按住控制 gear={self.gear_var.get()} speed={self.speed_mode_var.get()} vx={self.vx_var.get():.2f} vy={self.vy_var.get():.2f} wz={self.wz_var.get():.1f}"
            )

        self._enforce_motion_constraints()
        self.root.after(50, self._keyboard_control_loop)

    def connect(self) -> None:
        if self.connected:
            return
        try:
            bitrate = int(self.bitrate_var.get().strip())
        except ValueError:
            messagebox.showerror("参数错误", "波特率必须是整数")
            return
        interface = self.interface_var.get().strip() or default_can_interface()
        channel = self.channel_var.get().strip() or default_can_channel(interface)
        try:
            setup_error = self._ensure_socketcan_ready(interface, channel, bitrate)
            if setup_error:
                self.status_var.set(setup_error)
                self.append_log(f"{now_text()} {setup_error}")
            self.controller = FWMiniController(interface, channel, bitrate)
        except Exception as exc:
            messagebox.showerror("连接失败", str(exc))
            self.status_var.set(f"连接失败: {exc}")
            return
        self.connected = True
        self.latest.clear()
        self.last_logged_feedback.clear()
        self.last_logged_command = None
        self.last_command_log_ts = 0.0
        self.last_feedback_ts = 0.0
        self.unlock_sequence = []
        self.unlock_request_active = False
        self.motion_unlock_armed = True
        self.last_unlock_retry_log_ts = 0.0
        self.unlock_confirmed_until = 0.0
        self.unlock_seen_state = False
        self.motion_unlocked_session = False
        self.last_crab_angle_deg = 0.0
        self.last_4t4d_angle_deg = 0.0
        self._reset_body_command_state()
        self._reset_steer_command_state()
        self.connect_btn.configure(state="disabled")
        self.disconnect_btn.configure(state="normal")
        self.interface_var.set(interface)
        self.channel_var.set(channel)
        self.status_var.set("已连接，可开始控制")
        self.append_log(f"{now_text()} 已连接 {interface} / {channel}")

    def disconnect(self) -> None:
        self._close_gamepad()
        if self.controller is not None:
            try:
                auto_park(self.controller, max(0.01, self.period_ms_var.get() / 1000.0))
            except Exception as exc:
                self.append_log(f"{now_text()} 自动驻车失败: {exc}")
            try:
                self.controller.close()
            except Exception:
                pass
        self.controller = None
        self.connected = False
        self.send_enabled_var.set(False)
        self.connect_btn.configure(state="normal")
        self.disconnect_btn.configure(state="disabled")
        self.status_var.set("已断开")
        self.gamepad_status_var.set("手柄未启用" if not self.gamepad_enabled_var.get() else "手柄已断开")

    def zero_motion(self) -> None:
        gear = self.gear_var.get()
        self.vx_var.set(0.0)
        self.vy_var.set(0.0)
        self.wz_var.set(0.0)
        self._reset_body_command_state()
        self._clear_4t4d_release_hold()
        if gear != "4t4d":
            self._sync_steer_command_state_to_feedback(gear)
        self.motion_unlock_armed = True
        self.append_log(f"{now_text()} 已清零速度")

    def park_now(self) -> None:
        self.gear_var.set("park")
        self.zero_motion()
        self.last_crab_angle_deg = 0.0
        self.last_4t4d_angle_deg = 0.0
        self._reset_body_command_state()
        self._reset_steer_command_state()
        self.unlock_request_active = False
        self.unlock_confirmed_until = 0.0
        self.motion_unlocked_session = False
        self.append_log(f"{now_text()} 已切换到驻车档")

    def trigger_unlock(self) -> None:
        self.unlock_request_active = True
        self._queue_unlock_sequence()
        self.append_log(f"{now_text()} 已触发解锁车辆序列")

    def _queue_unlock_sequence(self) -> None:
        # 手册要求按 20ms 发送 unlock=1,1,0,0，利用下降沿请求解锁。
        sequence = [True, True, False, False]
        if not self.unlock_sequence:
            self.unlock_sequence = sequence.copy()
        else:
            # 若当前还有未发完的解锁帧，只补尾部下降沿序列，避免无限堆积。
            self.unlock_sequence.extend(sequence)

    def apply_motion(self, vx: float, vy: float, wz: float, gear: str) -> None:
        self.gear_var.set(gear)
        self.vx_var.set(vx)
        self.vy_var.set(vy)
        self.wz_var.set(wz)
        self._enforce_motion_constraints()
        self.append_log(f"{now_text()} 已设置动作 gear={gear} vx={vx:.2f} vy={vy:.2f} wz={wz:.1f}")

    def _effective_turn_signal(self) -> str:
        wz = float(self.wz_var.get())
        if wz >= 5.0:
            return "left"
        if wz <= -5.0:
            return "right"
        return "off"

    def _effective_brake_light(self) -> bool:
        if self.gear_var.get() == "park":
            return True
        return (
            abs(float(self.vx_var.get())) < 1e-6
            and abs(float(self.vy_var.get())) < 1e-6
            and abs(float(self.wz_var.get())) < 1e-6
        )

    def _keyboard_angle_active(self) -> bool:
        return False

    def _send_loop(self) -> None:
        if self.connected and self.controller is not None and self.send_enabled_var.get():
            try:
                raw_vx, raw_vy, raw_wz = self._clamped_motion_values()
                motion_active = self.gear_var.get() not in {"park", "neutral"} and (
                    any(abs(v) > 1e-6 for v in (raw_vx, raw_vy, raw_wz)) or self._keyboard_angle_active()
                )
                io_feedback = self.latest.get("io_fb", {})
                reported_unlock_ok = bool(io_feedback.get("unlock_ok", False))
                now = time.monotonic()
                if reported_unlock_ok:
                    self.unlock_confirmed_until = now + 2.0
                    self.motion_unlocked_session = True
                    self.unlock_request_active = False
                # 当前车的 unlock_ok 表现为短脉冲，而不是稳定保持的电平。
                # 一旦本次会话里收过确认，就持续视为已解锁，直到驻车/断连再清除。
                effective_unlock_ok = self.motion_unlocked_session or reported_unlock_ok or now < self.unlock_confirmed_until
                waiting_unlock = motion_active and not effective_unlock_ok
                if motion_active and self.motion_unlock_armed:
                    self.unlock_request_active = True
                    self._queue_unlock_sequence()
                    self.motion_unlock_armed = False
                    self.append_log(f"{now_text()} 检测到运动指令，自动发送一次解锁序列")
                elif self.unlock_request_active and not effective_unlock_ok and not self.unlock_sequence:
                    self._queue_unlock_sequence()
                    if now - self.last_unlock_retry_log_ts >= 1.0:
                        self.append_log(f"{now_text()} 解锁未确认，继续重试解锁序列")
                        self.last_unlock_retry_log_ts = now
                elif not motion_active:
                    self.motion_unlock_armed = True
                gear = self.gear_var.get()
                steering: SteeringCommand | None = None
                if gear != "4t4d":
                    self._clear_4t4d_release_hold()
                stop_transition = gear == "4t4d" and self.last_motion_active and not motion_active
                keyboard_angle_active = self._keyboard_angle_active()
                if waiting_unlock:
                    self._reset_body_command_state()
                    self._clear_4t4d_release_hold()
                    body_vx, body_vy, body_wz = (0.0, 0.0, 0.0)
                elif gear == "4t4d" and not motion_active:
                    self._clear_4t4d_release_hold()
                    self._reset_body_command_state()
                    body_vx, body_vy, body_wz = (0.0, 0.0, 0.0)
                elif gear == "crab":
                    self._reset_body_command_state()
                    body_vx, body_vy, body_wz = (0.0, 0.0, 0.0)
                    steering = self._build_steering_command(gear, raw_vx, raw_vy, 0.0)
                else:
                    if gear == "4t4d":
                        self._clear_4t4d_release_hold()
                        self.last_body_cmd = {"vx": raw_vx, "vy": raw_vy, "wz": raw_wz}
                        self.last_body_cmd_ts = time.monotonic()
                        body_vx, body_vy, body_wz = raw_vx, raw_vy, raw_wz
                    else:
                        body_vx, body_vy, body_wz = self._slew_limited_body_command(raw_vx, raw_vy, raw_wz)
                if self.unlock_request_active and not effective_unlock_ok:
                    self.status_var.set("已连接，正在请求解锁")
                elif waiting_unlock:
                    self.status_var.set("已连接，等待解锁确认")
                elif motion_active:
                    self.status_var.set("已连接，解锁成功，正在发送运动控制")
                body_gear = gear
                body = BodyCommand(
                    gear=body_gear,
                    vx=body_vx,
                    vy=body_vy,
                    wz=body_wz,
                )
                if gear == "4t4d":
                    steering = None
                elif gear != "crab":
                    steering = self._build_steering_command(gear, body_vx, body_vy, body_wz)
                if gear != "crab":
                    self.controller.send_body(body)
                if steering is not None:
                    self.controller.send_steering(steering)
                turn_signal = self._effective_turn_signal()
                brake_light = self._effective_brake_light()
                unlock_now = self.unlock_sequence.pop(0) if self.unlock_sequence else False
                self._maybe_log_command(
                    gear,
                    body_vx,
                    body_vy,
                    body_wz,
                    waiting_unlock,
                    unlock_now,
                    steering,
                    target_vx=raw_vx,
                    target_vy=raw_vy,
                    target_wz=raw_wz,
                )
                io_cmd = IOCommand(
                    light_mode="free" if (self.low_beam_var.get() or brake_light or turn_signal != "off") else "auto",
                    unlock=unlock_now,
                    low_beam=self.low_beam_var.get(),
                    turn=turn_signal,
                    brake=brake_light,
                )
                force_io_send = unlock_now or bool(self.unlock_sequence)
                if io_cmd.active() or force_io_send:
                    self.controller.send_io(io_cmd)
                self.last_motion_active = motion_active
            except Exception as exc:
                self.append_log(f"{now_text()} 发送失败: {exc}")
                self.status_var.set(f"发送失败: {exc}")
                self.disconnect()
        self.root.after(max(10, int(self.period_ms_var.get())), self._send_loop)

    def _poll_feedback(self) -> None:
        if self.connected and self.controller is not None:
            try:
                msgs = self.controller.poll(limit=50)
                updated = False
                for msg in msgs:
                    previous = self.latest.get(msg["name"])
                    self.latest[msg["name"]] = msg["data"]
                    updated = True
                    self.last_feedback_ts = time.monotonic()
                    if msg["name"] == "ctrl_fb":
                        feedback_gear = str(msg["data"].get("gear", ""))
                        if feedback_gear != self.last_feedback_gear:
                            self.last_feedback_gear = feedback_gear
                        if self.pending_gamepad_gear and feedback_gear == self.pending_gamepad_gear:
                            self.append_log(f"{now_text()} 模式切换已确认 {feedback_gear}")
                            self.pending_gamepad_gear = None
                    if msg["name"] == "io_fb":
                        unlock_ok = bool(msg["data"].get("unlock_ok", False))
                        if unlock_ok and not self.unlock_seen_state:
                            self.append_log(f"{now_text()} 解锁确认已收到")
                        self.unlock_seen_state = unlock_ok
                    if msg["name"] in {"io_fb", "error_fb", "ctrl_fb", "steering_ctrl_fb", "front_angle_fb", "rear_angle_fb"}:
                        self._maybe_log_feedback(msg["name"], msg["data"])
                if updated:
                    snapshot = build_snapshot(self.latest)
                    self.last_update_var.set(snapshot["time"])
                    for key, var in self.feedback_motion_vars.items():
                        value = snapshot["motion"].get(key)
                        var.set("--" if value is None else str(value))
                    for key, var in self.feedback_battery_vars.items():
                        value = snapshot["battery"].get(key)
                        var.set("--" if value is None else str(value))
                    for key, var in self.feedback_io_vars.items():
                        value = snapshot["io"].get(key)
                        var.set("--" if value is None else str(value))
                    for key, var in self.feedback_error_vars.items():
                        value = snapshot["error"].get(key)
                        var.set("--" if value is None else str(value))
            except Exception as exc:
                self.append_log(f"{now_text()} 读取反馈失败: {exc}")
                self.status_var.set(f"读取反馈失败: {exc}")
                self.disconnect()
        self.root.after(50, self._poll_feedback)

    def _tick_status(self) -> None:
        if self.connected:
            if self.last_feedback_ts <= 0:
                self.status_var.set("已连接，等待反馈")
            else:
                age = time.monotonic() - self.last_feedback_ts
                if age <= 2.0:
                    if self.send_enabled_var.get():
                        self.status_var.set("已连接，正在发送控制")
                    else:
                        self.status_var.set("已连接，发送未启用")
                else:
                    self.status_var.set(f"已连接，但 {age:.1f}s 没有新反馈")
        self.root.after(500, self._tick_status)

    def on_close(self) -> None:
        self._close_gamepad()
        self.disconnect()
        self.root.destroy()


def main() -> int:
    root = tk.Tk()
    style = ttk.Style()
    available_themes = set(style.theme_names())
    preferred_theme = "vista" if platform.system().lower() == "windows" else "clam"
    if preferred_theme in available_themes:
        style.theme_use(preferred_theme)
    elif "default" in available_themes:
        style.theme_use("default")
    ControlApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
