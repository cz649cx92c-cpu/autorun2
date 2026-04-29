from __future__ import annotations

from collections import deque
import platform
import time
import tkinter as tk
from datetime import datetime
from tkinter import messagebox, ttk
from typing import Any

from fw_mini_controller import decode_msg
from fw_mini_status_reader import build_snapshot, default_can_channel, default_can_interface, open_can_bus


def require_can() -> Any:
    try:
        import can  # type: ignore
    except ImportError as exc:
        raise RuntimeError("python-can is required: python -m pip install python-can") from exc
    return can


def now_text() -> str:
    return datetime.now().strftime("%H:%M:%S")


class StatusApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("FW-mini 状态监视器")
        self.root.geometry("1200x780")
        self.root.minsize(1100, 720)

        self.can_module: Any | None = None
        self.bus: Any | None = None
        self.connected = False
        self.latest: dict[str, Any] = {}
        self.last_decoded_ts = 0.0
        self.raw_count = 0
        self.decoded_count = 0
        self.unknown_count = 0
        self.last_rate_check = time.monotonic()
        self.last_raw_count_snapshot = 0
        self.last_decoded_count_snapshot = 0
        self.message_counts: dict[str, int] = {}
        self.message_count_snapshots: dict[str, int] = {}
        self.rate_window_s = 3.0
        self.raw_timestamps: deque[float] = deque()
        self.decoded_timestamps: deque[float] = deque()
        self.message_timestamps = {
            "ctrl_fb": deque(),
            "bms_fb": deque(),
            "bms_flag_fb": deque(),
            "io_fb": deque(),
            "error_fb": deque(),
            "front_ultrasonic_fb": deque(),
            "rear_ultrasonic_fb": deque(),
        }

        self.interface_var = tk.StringVar(value=default_can_interface())
        self.channel_var = tk.StringVar(value=default_can_channel(default_can_interface()))
        self.bitrate_var = tk.StringVar(value="500000")
        self.status_var = tk.StringVar(value="未连接")
        self.last_update_var = tk.StringVar(value="--")
        self.raw_count_var = tk.StringVar(value="0")
        self.decoded_count_var = tk.StringVar(value="0")
        self.unknown_count_var = tk.StringVar(value="0")
        self.last_raw_id_var = tk.StringVar(value="--")
        self.raw_rate_var = tk.StringVar(value="0.0 Hz")
        self.decoded_rate_var = tk.StringVar(value="0.0 Hz")
        self.message_rate_vars = {
            "ctrl_fb": tk.StringVar(value="0.0 Hz"),
            "bms_fb": tk.StringVar(value="0.0 Hz"),
            "bms_flag_fb": tk.StringVar(value="0.0 Hz"),
            "io_fb": tk.StringVar(value="0.0 Hz"),
            "error_fb": tk.StringVar(value="0.0 Hz"),
            "front_ultrasonic_fb": tk.StringVar(value="0.0 Hz"),
            "rear_ultrasonic_fb": tk.StringVar(value="0.0 Hz"),
        }

        self.motion_vars = {k: tk.StringVar(value="--") for k in ("gear", "vx_mps", "vy_mps", "wz_dps")}
        self.battery_vars = {k: tk.StringVar(value="--") for k in ("soc_pct", "voltage_v", "current_a", "capacity_ah", "charging", "max_temp_c", "min_temp_c")}
        self.io_vars = {k: tk.StringVar(value="--") for k in ("estop", "remote_control", "charge_dock", "manual_charger", "light_mode")}
        self.error_vars = {k: tk.StringVar(value="--") for k in ("level", "type", "component", "code")}
        self.ultrasonic_vars = {f"sensor_{idx}_mm": tk.StringVar(value="--") for idx in range(1, 9)}

        self._build_ui()
        self.root.after(50, self.poll_bus)
        self.root.after(500, self.tick_status)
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

        self.connect_btn = ttk.Button(top, text="连接", command=self.connect)
        self.connect_btn.grid(row=0, column=6, padx=6)
        self.disconnect_btn = ttk.Button(top, text="断开", command=self.disconnect, state="disabled")
        self.disconnect_btn.grid(row=0, column=7, padx=6)
        ttk.Button(top, text="清空日志", command=self.clear_log).grid(row=0, column=8, padx=6)
        ttk.Button(top, text="填入默认", command=self.apply_platform_defaults).grid(row=0, column=9, padx=6)

        bar = ttk.Frame(self.root, padding=(12, 0, 12, 8))
        bar.grid(row=1, column=0, sticky="ew")
        bar.columnconfigure(1, weight=1)
        bar.columnconfigure(5, weight=1)

        ttk.Label(bar, text="状态").grid(row=0, column=0, sticky="w")
        ttk.Label(bar, textvariable=self.status_var).grid(row=0, column=1, sticky="w")
        ttk.Label(bar, text="最近解码").grid(row=0, column=2, sticky="e", padx=(16, 0))
        ttk.Label(bar, textvariable=self.last_update_var).grid(row=0, column=3, sticky="w", padx=(6, 0))
        ttk.Label(bar, text="最近原始 ID").grid(row=0, column=4, sticky="e", padx=(16, 0))
        ttk.Label(bar, textvariable=self.last_raw_id_var).grid(row=0, column=5, sticky="w", padx=(6, 0))

        ttk.Label(bar, text="原始帧").grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Label(bar, textvariable=self.raw_count_var).grid(row=1, column=1, sticky="w", pady=(6, 0))
        ttk.Label(bar, text="已识别").grid(row=1, column=2, sticky="e", padx=(16, 0), pady=(6, 0))
        ttk.Label(bar, textvariable=self.decoded_count_var).grid(row=1, column=3, sticky="w", padx=(6, 0), pady=(6, 0))
        ttk.Label(bar, text="未知帧").grid(row=1, column=4, sticky="e", padx=(16, 0), pady=(6, 0))
        ttk.Label(bar, textvariable=self.unknown_count_var).grid(row=1, column=5, sticky="w", padx=(6, 0), pady=(6, 0))
        ttk.Label(bar, text="原始频率").grid(row=2, column=0, sticky="w", pady=(6, 0))
        ttk.Label(bar, textvariable=self.raw_rate_var).grid(row=2, column=1, sticky="w", pady=(6, 0))
        ttk.Label(bar, text="识别频率").grid(row=2, column=2, sticky="e", padx=(16, 0), pady=(6, 0))
        ttk.Label(bar, textvariable=self.decoded_rate_var).grid(row=2, column=3, sticky="w", padx=(6, 0), pady=(6, 0))

        pane = ttk.Panedwindow(self.root, orient=tk.VERTICAL)
        pane.grid(row=2, column=0, sticky="nsew", padx=12, pady=(0, 12))

        info = ttk.Frame(pane)
        info.columnconfigure(0, weight=1)
        info.columnconfigure(1, weight=1)
        pane.add(info, weight=3)

        self.section(info, "运动状态", 0, 0, self.motion_vars, [("档位", "gear"), ("X 速度(m/s)", "vx_mps"), ("Y 速度(m/s)", "vy_mps"), ("角速度(deg/s)", "wz_dps")])
        self.section(info, "电池状态", 0, 1, self.battery_vars, [("电量(%)", "soc_pct"), ("电压(V)", "voltage_v"), ("电流(A)", "current_a"), ("容量(Ah)", "capacity_ah"), ("充电中", "charging"), ("最高温(℃)", "max_temp_c"), ("最低温(℃)", "min_temp_c")])
        self.section(info, "I/O 状态", 1, 0, self.io_vars, [("急停", "estop"), ("遥控器接管", "remote_control"), ("充电桩接入", "charge_dock"), ("手充接入", "manual_charger"), ("灯控模式", "light_mode")])
        self.section(info, "故障状态", 1, 1, self.error_vars, [("故障等级", "level"), ("故障类型", "type"), ("故障部件", "component"), ("故障码", "code")])

        bottom = ttk.Panedwindow(pane, orient=tk.HORIZONTAL)
        pane.add(bottom, weight=2)

        ultra = ttk.LabelFrame(bottom, text="超声波(mm)", padding=10)
        ultra.columnconfigure(0, weight=1)
        ultra.columnconfigure(1, weight=1)
        for idx in range(1, 9):
            row = (idx - 1) % 4
            col = 0 if idx <= 4 else 2
            ttk.Label(ultra, text=f"{idx} 号").grid(row=row, column=col, sticky="w", padx=(0, 6), pady=4)
            ttk.Label(ultra, textvariable=self.ultrasonic_vars[f"sensor_{idx}_mm"]).grid(row=row, column=col + 1, sticky="w", pady=4)
        bottom.add(ultra, weight=1)

        log_frame = ttk.LabelFrame(bottom, text="日志", padding=10)
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        self.log_text = tk.Text(log_frame, wrap="none", height=18)
        self.log_text.grid(row=0, column=0, sticky="nsew")
        y_scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_text.yview)
        y_scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=y_scroll.set)
        bottom.add(log_frame, weight=2)

        rate_frame = ttk.LabelFrame(bottom, text="状态消息频率", padding=10)
        rate_frame.columnconfigure(1, weight=1)
        rate_fields = [
            ("运动状态 ctrl_fb", "ctrl_fb"),
            ("电池数据 bms_fb", "bms_fb"),
            ("电量标志 bms_flag_fb", "bms_flag_fb"),
            ("I/O 状态 io_fb", "io_fb"),
            ("故障状态 error_fb", "error_fb"),
            ("前超声波 front_ultrasonic_fb", "front_ultrasonic_fb"),
            ("后超声波 rear_ultrasonic_fb", "rear_ultrasonic_fb"),
        ]
        for idx, (label, key) in enumerate(rate_fields):
            ttk.Label(rate_frame, text=label).grid(row=idx, column=0, sticky="w", padx=(0, 8), pady=3)
            ttk.Label(rate_frame, textvariable=self.message_rate_vars[key]).grid(row=idx, column=1, sticky="w", pady=3)
        bottom.add(rate_frame, weight=1)

    def section(self, parent: ttk.Frame, title: str, row: int, col: int, vars_map: dict[str, tk.StringVar], fields: list[tuple[str, str]]) -> None:
        frame = ttk.LabelFrame(parent, text=title, padding=10)
        frame.grid(row=row, column=col, sticky="nsew", padx=6, pady=6)
        frame.columnconfigure(1, weight=1)
        for idx, (label, key) in enumerate(fields):
            ttk.Label(frame, text=label).grid(row=idx, column=0, sticky="w", padx=(0, 8), pady=4)
            ttk.Label(frame, textvariable=vars_map[key]).grid(row=idx, column=1, sticky="w", pady=4)

    def connect(self) -> None:
        if self.connected:
            return
        try:
            bitrate = int(self.bitrate_var.get().strip())
        except ValueError:
            messagebox.showerror("参数错误", "波特率必须是整数")
            return

        try:
            interface = self.interface_var.get().strip() or default_can_interface()
            channel = self.channel_var.get().strip() or default_can_channel(interface)
            self.can_module, self.bus = open_can_bus(interface, channel, bitrate, passive=True)
        except Exception as exc:
            messagebox.showerror("连接失败", str(exc))
            self.status_var.set(f"连接失败: {exc}")
            return

        self.connected = True
        self.latest.clear()
        self.last_decoded_ts = 0.0
        self.raw_count = 0
        self.decoded_count = 0
        self.unknown_count = 0
        self.last_rate_check = time.monotonic()
        self.last_raw_count_snapshot = 0
        self.last_decoded_count_snapshot = 0
        self.message_counts = {}
        self.message_count_snapshots = {}
        self.raw_timestamps.clear()
        self.decoded_timestamps.clear()
        for timestamps in self.message_timestamps.values():
            timestamps.clear()
        self.raw_count_var.set("0")
        self.decoded_count_var.set("0")
        self.unknown_count_var.set("0")
        self.last_update_var.set("--")
        self.last_raw_id_var.set("--")
        self.raw_rate_var.set("0.0 Hz")
        self.decoded_rate_var.set("0.0 Hz")
        for var in self.message_rate_vars.values():
            var.set("0.0 Hz")
        self.status_var.set("已连接，等待数据...")
        self.connect_btn.configure(state="disabled")
        self.disconnect_btn.configure(state="normal")
        self.interface_var.set(interface)
        self.channel_var.set(channel)
        self.append_log(f"{now_text()} 已连接 {interface} / {channel}")

    def disconnect(self) -> None:
        if self.bus is not None:
            try:
                self.bus.shutdown()
            except Exception:
                pass
        self.bus = None
        self.connected = False
        self.connect_btn.configure(state="normal")
        self.disconnect_btn.configure(state="disabled")
        self.status_var.set("已断开")

    def clear_log(self) -> None:
        self.log_text.delete("1.0", tk.END)

    def append_log(self, text: str) -> None:
        self.log_text.insert(tk.END, text + "\n")
        line_count = int(self.log_text.index("end-1c").split(".")[0])
        if line_count > 500:
            self.log_text.delete("1.0", f"{line_count - 350}.0")
        self.log_text.see(tk.END)

    def update_snapshot(self) -> None:
        snapshot = build_snapshot(self.latest)
        for key, var in self.motion_vars.items():
            value = snapshot["motion"].get(key)
            var.set("--" if value is None else str(value))
        for key, var in self.battery_vars.items():
            value = snapshot["battery"].get(key)
            var.set("--" if value is None else str(value))
        for key, var in self.io_vars.items():
            value = snapshot["io"].get(key)
            var.set("--" if value is None else str(value))
        for key, var in self.error_vars.items():
            value = snapshot["error"].get(key)
            var.set("--" if value is None else str(value))
        for key, var in self.ultrasonic_vars.items():
            value = snapshot["ultrasonic_mm"].get(key)
            var.set("--" if value is None else str(value))
        self.last_update_var.set(snapshot["time"])

    def trim_old_timestamps(self, timestamps: deque[float], now: float) -> None:
        threshold = now - self.rate_window_s
        while timestamps and timestamps[0] < threshold:
            timestamps.popleft()

    def calc_rate(self, timestamps: deque[float], now: float) -> float:
        self.trim_old_timestamps(timestamps, now)
        return len(timestamps) / self.rate_window_s

    def poll_bus(self) -> None:
        if self.connected and self.bus is not None:
            try:
                for _ in range(100):
                    msg = self.bus.recv(timeout=0.0)
                    if msg is None:
                        break
                    now = time.monotonic()
                    self.raw_count += 1
                    self.raw_count_var.set(str(self.raw_count))
                    self.last_raw_id_var.set(f"0x{msg.arbitration_id:08X}")
                    self.raw_timestamps.append(now)
                    if self.raw_count <= 20 or self.raw_count % 50 == 0:
                        self.append_log(
                            f"{now_text()} RAW id=0x{msg.arbitration_id:08X} ext={msg.is_extended_id} dlc={msg.dlc} data={bytes(msg.data).hex(' ').upper()}"
                        )

                    decoded = decode_msg(msg.arbitration_id, bytes(msg.data))
                    if decoded is not None:
                        self.latest[decoded["name"]] = decoded["data"]
                        self.decoded_count += 1
                        self.decoded_count_var.set(str(self.decoded_count))
                        self.message_counts[decoded["name"]] = self.message_counts.get(decoded["name"], 0) + 1
                        self.last_decoded_ts = now
                        self.decoded_timestamps.append(now)
                        if decoded["name"] in self.message_timestamps:
                            self.message_timestamps[decoded["name"]].append(now)
                        self.update_snapshot()
                        if decoded["name"] in {"bms_fb", "bms_flag_fb", "io_fb", "error_fb"}:
                            self.append_log(f"{now_text()} {decoded['name']} {decoded['data']}")
            except Exception as exc:
                self.append_log(f"{now_text()} 读取失败: {exc}")
                self.status_var.set(f"读取失败: {exc}")
                self.disconnect()
        self.root.after(50, self.poll_bus)

    def tick_status(self) -> None:
        if self.connected:
            self.unknown_count = max(0, self.raw_count - self.decoded_count)
            self.unknown_count_var.set(str(self.unknown_count))
            now = time.monotonic()
            elapsed = now - self.last_rate_check
            if elapsed >= 1.0:
                raw_rate = self.calc_rate(self.raw_timestamps, now)
                decoded_rate = self.calc_rate(self.decoded_timestamps, now)
                self.raw_rate_var.set(f"{raw_rate:.1f} Hz")
                self.decoded_rate_var.set(f"{decoded_rate:.1f} Hz")
                for key, var in self.message_rate_vars.items():
                    var.set(f"{self.calc_rate(self.message_timestamps[key], now):.1f} Hz")
                self.last_rate_check = now
                self.last_raw_count_snapshot = self.raw_count
                self.last_decoded_count_snapshot = self.decoded_count
            if self.raw_count == 0:
                self.status_var.set("已连接，等待数据...")
            elif self.decoded_count == 0:
                self.status_var.set("已连接，收到原始帧，但还没有识别到手册反馈帧")
            else:
                age = time.monotonic() - self.last_decoded_ts
                if age <= 2.0:
                    self.status_var.set("已连接，状态正常刷新")
                else:
                    self.status_var.set(f"已连接，但 {age:.1f}s 没有新状态")
        self.root.after(500, self.tick_status)

    def on_close(self) -> None:
        self.disconnect()
        self.root.destroy()

    def apply_platform_defaults(self) -> None:
        interface = default_can_interface()
        channel = default_can_channel(interface)
        self.interface_var.set(interface)
        self.channel_var.set(channel)
        self.append_log(f"{now_text()} 已填入当前平台默认参数: {interface} / {channel}")


def main() -> int:
    root = tk.Tk()
    style = ttk.Style()
    available_themes = set(style.theme_names())
    preferred_theme = "vista" if platform.system().lower() == "windows" else "clam"
    if preferred_theme in available_themes:
        style.theme_use(preferred_theme)
    elif "default" in available_themes:
        style.theme_use("default")
    StatusApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
