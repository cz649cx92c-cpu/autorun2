from __future__ import annotations

import argparse
import json
import os
import platform
import select
import struct
import sys
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

TX_IDS = {"ctrl": 0x18C4D1D0, "steer": 0x18C4D2D0, "io": 0x18C4D7D0}
RX_IDS = {
    0x18C4D1EF: "ctrl_fb",
    0x18C4D2EF: "steering_ctrl_fb",
    0x18C4D6EF: "lf_wheel_fb",
    0x18C4D7EF: "lr_wheel_fb",
    0x18C4D8EF: "rr_wheel_fb",
    0x18C4D9EF: "rf_wheel_fb",
    0x18C4DCEF: "front_angle_fb",
    0x18C4DDEF: "rear_angle_fb",
    0x18C4DAEF: "io_fb",
    0x18C4E1EF: "bms_fb",
    0x18C4E2EF: "bms_flag_fb",
    0x18C4E8EF: "front_ultrasonic_fb",
    0x18C4E9EF: "rear_ultrasonic_fb",
    0x18C4EAEF: "error_fb",
}
BODY_GEAR_TX = {"disable": 0, "park": 1, "neutral": 2, "4t4d": 6, "crab": 8}
STEER_GEAR_TX = {"disable": 0, "park": 1, "neutral": 2, "4t4d": 5, "crab": 7}
BODY_GEAR_FB = {0: "disable", 1: "park", 2: "neutral", 5: "4t4d", 6: "4t4d", 7: "crab", 8: "crab"}
STEER_GEAR_FB = {0: "disable", 1: "park", 2: "neutral", 5: "4t4d", 6: "4t4d", 7: "crab", 8: "crab"}
TURN_CODES = {"off": 0, "left": 1, "right": 2}
ERROR_LEVELS = {0x00: "none", 0xE0: "minor", 0xE1: "normal", 0xE2: "serious", 0xE3: "fatal"}
ERROR_TYPES = {
    0x00: "none",
    0x80: "other",
    0xB0: "battery",
    0xC0: "vcu",
    0xD1: "drive_system",
    0xD2: "steering_system",
    0xD3: "brake_system",
    0xF0: "sensor",
}
ERROR_IDS = {0x00: "default", 0x06: "left_front", 0x07: "left_rear", 0x08: "right_front", 0x09: "right_rear"}
SPEED_LIMITS = {
    "low": {"vx": 0.3, "vy": 0.25, "wz": 25.0},
    "medium": {"vx": 0.6, "vy": 0.5, "wz": 45.0},
    "high": {"vx": 1.0, "vy": 0.8, "wz": 70.0},
}
GAMEPAD_DEADZONE = 0.12
GAMEPAD_AXIS_MAX = 32767.0
GAMEPAD_SEND_TRIGGER_THRESHOLD = 0.35
GAMEPAD_SEND_RELEASE_THRESHOLD = 0.20
GAMEPAD_DRIVE_GAIN = 0.75
GAMEPAD_STEER_GAIN = 0.85


@dataclass
class BodyCommand:
    gear: str = "park"
    vx: float = 0.0
    wz: float = 0.0
    vy: float = 0.0


@dataclass
class SteeringCommand:
    gear: str = "park"
    speed: float = 0.0
    angle: float = 0.0


@dataclass
class IOCommand:
    light_mode: str = "auto"
    unlock: bool = False
    low_beam: bool = False
    turn: str = "off"
    brake: bool = False

    def active(self) -> bool:
        return self.light_mode == "free" or self.unlock or self.low_beam or self.turn != "off" or self.brake


def bits_get(data: bytes, start: int, size: int) -> int:
    return (int.from_bytes(data, "little") >> start) & ((1 << size) - 1)


def bits_set(buf: bytearray, start: int, size: int, raw: int) -> None:
    mask = ((1 << size) - 1) << start
    value = int.from_bytes(buf, "little")
    value = (value & ~mask) | ((raw << start) & mask)
    buf[:] = value.to_bytes(8, "little")


def s_encode(value: float, scale: float, size: int) -> int:
    raw = int(round(value / scale))
    low, high = -(1 << (size - 1)), (1 << (size - 1)) - 1
    if raw < low or raw > high:
        raise ValueError(f"value {value} out of range")
    return raw if raw >= 0 else raw + (1 << size)


def s_decode(raw: int, scale: float, size: int) -> float:
    if raw & (1 << (size - 1)):
        raw -= 1 << size
    return raw * scale


def bcc(data: bytes) -> int:
    out = 0
    for value in data[:7]:
        out ^= value
    return out


def finalize(buf: bytearray) -> bytes:
    buf[7] = bcc(buf)
    return bytes(buf)


def bcc_ok(data: bytes) -> bool:
    return len(data) == 8 and bcc(data) == data[7]


def encode_body(cmd: BodyCommand, counter: int) -> bytes:
    buf = bytearray(8)
    bits_set(buf, 0, 4, BODY_GEAR_TX[cmd.gear])
    bits_set(buf, 4, 16, s_encode(cmd.vx, 0.001, 16))
    bits_set(buf, 20, 16, s_encode(cmd.wz, 0.01, 16))
    bits_set(buf, 36, 16, s_encode(cmd.vy, 0.001, 16))
    bits_set(buf, 52, 4, counter & 0x0F)
    return finalize(buf)


def encode_steering(cmd: SteeringCommand, counter: int) -> bytes:
    buf = bytearray(8)
    bits_set(buf, 0, 4, STEER_GEAR_TX[cmd.gear])
    bits_set(buf, 4, 16, s_encode(cmd.speed, 0.001, 16))
    bits_set(buf, 20, 16, s_encode(cmd.angle, 0.01, 16))
    bits_set(buf, 52, 4, counter & 0x0F)
    return finalize(buf)


def encode_io(cmd: IOCommand, counter: int) -> bytes:
    buf = bytearray(8)
    bits_set(buf, 0, 1, 1 if cmd.light_mode == "free" else 0)
    bits_set(buf, 1, 1, 1 if cmd.unlock else 0)
    bits_set(buf, 8, 1, 1 if cmd.low_beam else 0)
    bits_set(buf, 10, 2, TURN_CODES[cmd.turn])
    bits_set(buf, 12, 1, 1 if cmd.brake else 0)
    bits_set(buf, 52, 4, counter & 0x0F)
    return finalize(buf)


def _wheel_fb(data: bytes, wheel: str) -> dict[str, Any]:
    return {
        "wheel": wheel,
        "speed_mps": round(s_decode(bits_get(data, 0, 16), 0.001, 16), 3),
        "pulse_count": int(s_decode(bits_get(data, 16, 32), 1.0, 32)),
        "alive_counter": bits_get(data, 52, 4),
    }


def _angle_fb(data: bytes, left: str, right: str) -> dict[str, Any]:
    return {
        left: round(s_decode(bits_get(data, 0, 16), 0.01, 16), 2),
        right: round(s_decode(bits_get(data, 16, 16), 0.01, 16), 2),
        "alive_counter": bits_get(data, 52, 4),
    }


def decode_msg(arb_id: int, data: bytes) -> dict[str, Any] | None:
    name = RX_IDS.get(arb_id)
    if name is None or len(data) != 8:
        return None
    if name == "ctrl_fb":
        gear = bits_get(data, 0, 4)
        body = {
            "gear_code": gear,
            "gear": BODY_GEAR_FB.get(gear, f"unknown_0x{gear:X}"),
            "vx_mps": round(s_decode(bits_get(data, 4, 16), 0.001, 16), 3),
            "wz_dps": round(s_decode(bits_get(data, 20, 16), 0.01, 16), 2),
            "vy_mps": round(s_decode(bits_get(data, 36, 16), 0.001, 16), 3),
            "alive_counter": bits_get(data, 52, 4),
        }
    elif name == "steering_ctrl_fb":
        gear = bits_get(data, 0, 4)
        body = {
            "gear_code": gear,
            "gear": STEER_GEAR_FB.get(gear, f"unknown_0x{gear:X}"),
            "wheel_speed_mps": round(s_decode(bits_get(data, 4, 16), 0.001, 16), 3),
            "wheel_angle_deg": round(s_decode(bits_get(data, 20, 16), 0.01, 16), 2),
            "alive_counter": bits_get(data, 52, 4),
        }
    elif name == "lf_wheel_fb":
        body = _wheel_fb(data, "left_front")
    elif name == "lr_wheel_fb":
        body = _wheel_fb(data, "left_rear")
    elif name == "rr_wheel_fb":
        body = _wheel_fb(data, "right_rear")
    elif name == "rf_wheel_fb":
        body = _wheel_fb(data, "right_front")
    elif name == "front_angle_fb":
        body = _angle_fb(data, "left_front_angle_deg", "right_front_angle_deg")
    elif name == "rear_angle_fb":
        body = _angle_fb(data, "left_rear_angle_deg", "right_rear_angle_deg")
    elif name == "io_fb":
        turn = bits_get(data, 10, 2)
        body = {
            "light_mode": "free" if bits_get(data, 0, 1) else "auto",
            "unlock_ok": bool(bits_get(data, 1, 1)),
            "low_beam": bool(bits_get(data, 8, 1)),
            "turn": {0: "off", 1: "left", 2: "right"}.get(turn, f"unknown_0x{turn:X}"),
            "brake": bool(bits_get(data, 12, 1)),
            "estop": bool(bits_get(data, 40, 1)),
            "remote_control": bool(bits_get(data, 41, 1)),
            "charge_dock": bool(bits_get(data, 42, 1)),
            "manual_charger": bool(bits_get(data, 43, 1)),
            "alive_counter": bits_get(data, 52, 4),
        }
    elif name == "bms_fb":
        body = {
            "voltage_v": round(bits_get(data, 0, 16) * 0.01, 2),
            "current_a": round(s_decode(bits_get(data, 16, 16), 0.01, 16), 2),
            "capacity_ah": round(bits_get(data, 32, 16) * 0.01, 2),
            "alive_counter": bits_get(data, 52, 4),
        }
    elif name == "bms_flag_fb":
        body = {
            "soc_pct": bits_get(data, 0, 8),
            "single_cell_over_voltage": bool(bits_get(data, 8, 1)),
            "single_cell_under_voltage": bool(bits_get(data, 9, 1)),
            "pack_over_voltage": bool(bits_get(data, 10, 1)),
            "pack_under_voltage": bool(bits_get(data, 11, 1)),
            "charge_over_temperature": bool(bits_get(data, 12, 1)),
            "charge_low_temperature": bool(bits_get(data, 13, 1)),
            "discharge_over_temperature": bool(bits_get(data, 14, 1)),
            "discharge_low_temperature": bool(bits_get(data, 15, 1)),
            "charge_over_current": bool(bits_get(data, 16, 1)),
            "discharge_over_current": bool(bits_get(data, 17, 1)),
            "short_circuit": bool(bits_get(data, 18, 1)),
            "front_end_ic_error": bool(bits_get(data, 19, 1)),
            "mos_locked": bool(bits_get(data, 20, 1)),
            "charging": bool(bits_get(data, 21, 1)),
            "max_temp_c": round(s_decode(bits_get(data, 28, 12), 0.1, 12), 1),
            "min_temp_c": round(s_decode(bits_get(data, 40, 12), 0.1, 12), 1),
            "alive_counter": bits_get(data, 52, 4),
        }
    elif name == "front_ultrasonic_fb":
        body = {f"sensor_{i}_mm": bits_get(data, p, 12) for i, p in zip((1, 2, 3, 4), (0, 12, 24, 36))}
        body["alive_counter"] = bits_get(data, 52, 4)
    elif name == "rear_ultrasonic_fb":
        body = {f"sensor_{i}_mm": bits_get(data, p, 12) for i, p in zip((5, 6, 7, 8), (0, 12, 24, 36))}
        body["alive_counter"] = bits_get(data, 52, 4)
    else:
        level = bits_get(data, 0, 8)
        etype = bits_get(data, 8, 8)
        eid = bits_get(data, 16, 8)
        body = {
            "error_level_code": f"0x{level:02X}",
            "error_level": ERROR_LEVELS.get(level, "unknown"),
            "component_type_code": f"0x{etype:02X}",
            "component_type": ERROR_TYPES.get(etype, "unknown"),
            "component_id_code": f"0x{eid:02X}",
            "component_id": ERROR_IDS.get(eid, "unknown"),
            "error_code": f"0x{bits_get(data, 24, 24):06X}",
            "alive_counter": bits_get(data, 52, 4),
        }
    return {"name": name, "id": f"0x{arb_id:08X}", "bcc_ok": bcc_ok(data), "data": body}


def _require_can() -> Any:
    try:
        import can  # type: ignore
    except ImportError as exc:
        raise RuntimeError("python-can is required: python -m pip install python-can") from exc
    return can


def default_can_interface() -> str:
    if platform.system().lower() == "windows":
        return "pcan"
    return "socketcan"


def _default_socketcan_channel() -> str:
    sys_class_net = Path("/sys/class/net")
    if sys_class_net.exists():
        candidates = sorted(
            path.name
            for path in sys_class_net.iterdir()
            if path.name.startswith("can") or path.name.startswith("vcan")
        )
        if candidates:
            return candidates[0]
    return "can0"


def default_can_channel(interface: str | None = None) -> str:
    iface = (interface or default_can_interface()).strip().lower()
    if iface == "pcan":
        return "PCAN_USBBUS1"
    if iface == "socketcan":
        return _default_socketcan_channel()
    return "can0"


def open_can_bus(interface: str, channel: str, bitrate: int, passive: bool = False):
    can = _require_can()
    kwargs: dict[str, Any] = {
        "interface": interface,
        "channel": channel,
        "bitrate": bitrate,
    }
    if passive and hasattr(can, "BusState"):
        kwargs["state"] = can.BusState.PASSIVE
    try:
        bus = can.Bus(**kwargs)
    except TypeError:
        kwargs.pop("state", None)
        bus = can.Bus(**kwargs)
    return can, bus


class FWMiniController:
    def __init__(self, interface: str, channel: str, bitrate: int = 500000) -> None:
        can, bus = open_can_bus(interface, channel, bitrate, passive=False)
        self._can = can
        self.bus = bus
        self._counters = {"ctrl": 0, "steer": 0, "io": 0}

    def close(self) -> None:
        self.bus.shutdown()

    def __enter__(self) -> "FWMiniController":
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def _send(self, arb_id: int, data: bytes) -> None:
        self.bus.send(self._can.Message(arbitration_id=arb_id, is_extended_id=True, data=data))

    def send_body(self, cmd: BodyCommand) -> None:
        self._send(TX_IDS["ctrl"], encode_body(cmd, self._counters["ctrl"]))
        self._counters["ctrl"] = (self._counters["ctrl"] + 1) & 0x0F

    def send_steering(self, cmd: SteeringCommand) -> None:
        self._send(TX_IDS["steer"], encode_steering(cmd, self._counters["steer"]))
        self._counters["steer"] = (self._counters["steer"] + 1) & 0x0F

    def send_io(self, cmd: IOCommand) -> None:
        self._send(TX_IDS["io"], encode_io(cmd, self._counters["io"]))
        self._counters["io"] = (self._counters["io"] + 1) & 0x0F

    def poll(self, limit: int = 50) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        for _ in range(limit):
            msg = self.bus.recv(timeout=0.0)
            if msg is None:
                break
            decoded = decode_msg(msg.arbitration_id, bytes(msg.data))
            if decoded:
                out.append(decoded)
        return out

    def recv(self, timeout: float = 1.0) -> dict[str, Any] | None:
        msg = self.bus.recv(timeout=timeout)
        return None if msg is None else decode_msg(msg.arbitration_id, bytes(msg.data))


def ts() -> str:
    return datetime.now().strftime("%H:%M:%S.%f")[:-3]


def _maybe_log_battery_summary(state: dict[str, Any]) -> None:
    bms = state.get("bms_fb")
    bms_flag = state.get("bms_flag_fb")
    if not bms or not bms_flag:
        return

    now = time.monotonic()
    last_text = state.get("_battery_log_text")
    last_time = float(state.get("_battery_log_time", 0.0))
    text = (
        f"soc={bms_flag.get('soc_pct')}% "
        f"voltage={bms.get('voltage_v')}V "
        f"current={bms.get('current_a')}A "
        f"capacity={bms.get('capacity_ah')}Ah "
        f"charging={bms_flag.get('charging')}"
    )
    if text != last_text or (now - last_time) >= 5.0:
        print(f"{ts()} battery {text}")
        state["_battery_log_text"] = text
        state["_battery_log_time"] = now


def log_feedback(msgs: list[dict[str, Any]], state: dict[str, Any]) -> None:
    for msg in msgs:
        state[msg["name"]] = msg["data"]
        if not msg["bcc_ok"]:
            print(f"{ts()} warning invalid_bcc {msg['id']}")
        if msg["name"] == "io_fb":
            if msg["data"]["remote_control"]:
                print(f"{ts()} warning remote_control_has_priority")
            if msg["data"]["estop"]:
                print(f"{ts()} warning emergency_stop_is_active")
        if msg["name"] in {"bms_fb", "bms_flag_fb"}:
            _maybe_log_battery_summary(state)


def periodic(duration_s: float, period_s: float, send_fn: Any, poll_fn: Any) -> None:
    end_at = time.monotonic() + duration_s
    next_at = time.monotonic()
    while time.monotonic() < end_at:
        if time.monotonic() >= next_at:
            send_fn()
            next_at += period_s
        poll_fn()
        delay = min(0.005, max(0.0, next_at - time.monotonic()))
        if delay:
            time.sleep(delay)


def auto_park(controller: FWMiniController, period_s: float = 0.02) -> None:
    state: dict[str, Any] = {}
    body_cmd = BodyCommand("park", 0.0, 0.0, 0.0)
    steer_cmd = SteeringCommand("park", 0.0, 0.0)

    def send_fn() -> None:
        controller.send_body(body_cmd)
        controller.send_steering(steer_cmd)

    periodic(0.3, period_s, send_fn, lambda: log_feedback(controller.poll(), state))


def _teleop_help() -> None:
    print("1 park  2 neutral  3 4t4d  4 crab")
    print("w/s vx  a/d wz  q/e vy  x stop  u unlock")
    print("h low beam  j left  k right  l signal off  b brake  Esc quit")


def _teleop_state(cmd: BodyCommand, io_cmd: IOCommand) -> None:
    print(
        f"state gear={cmd.gear} vx={cmd.vx:.3f} vy={cmd.vy:.3f} wz={cmd.wz:.2f} "
        f"low_beam={io_cmd.low_beam} turn={io_cmd.turn} brake={io_cmd.brake}"
    )


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _normalize_gamepad_axis(raw: int) -> float:
    value = max(-1.0, min(1.0, raw / GAMEPAD_AXIS_MAX))
    if abs(value) < GAMEPAD_DEADZONE:
        return 0.0
    return value


def _speed_limit(mode: str, axis: str) -> float:
    return float(SPEED_LIMITS.get(mode, SPEED_LIMITS["low"])[axis])


def _detect_event_gamepad() -> str | None:
    try:
        from evdev import InputDevice, list_devices  # type: ignore
    except ImportError:
        return None

    preferred_keywords = ("x-box", "xbox", "gamepad", "joystick", "pad")
    candidates: list[tuple[int, str]] = []
    for path in list_devices():
        try:
            dev = InputDevice(path)
            name = (dev.name or "").lower()
            if any(keyword in name for keyword in preferred_keywords):
                score = 0 if ("x-box" in name or "xbox" in name) else 1
                candidates.append((score, path))
        except Exception:
            continue

    if not candidates:
        return None
    candidates.sort()
    return candidates[0][1]


def _open_event_rumble(path: str):
    try:
        from evdev import InputDevice  # type: ignore
    except ImportError:
        return None
    try:
        dev = InputDevice(path)
        caps = dev.capabilities()
        ff_supported = any(str(key).endswith("21") or key == 21 for key in caps.keys())
        if not ff_supported:
            dev.close()
            return None
        return dev
    except Exception:
        return None


def cmd_body(args: argparse.Namespace) -> int:
    state: dict[str, Any] = {}
    body_cmd = BodyCommand(args.gear, args.vx, args.wz, args.vy)
    steer_cmd = SteeringCommand(args.gear, 0.0, 0.0)
    with FWMiniController(args.interface, args.channel, args.bitrate) as controller:
        try:
            periodic(
                args.duration,
                args.period_ms / 1000.0,
                lambda: (controller.send_body(body_cmd), controller.send_steering(steer_cmd)),
                lambda: log_feedback(controller.poll(), state),
            )
        finally:
            auto_park(controller, args.period_ms / 1000.0)
    return 0


def cmd_steering(args: argparse.Namespace) -> int:
    state: dict[str, Any] = {}
    cmd = SteeringCommand(args.gear, args.wheel_speed, args.wheel_angle)
    with FWMiniController(args.interface, args.channel, args.bitrate) as controller:
        try:
            periodic(args.duration, args.period_ms / 1000.0, lambda: controller.send_steering(cmd), lambda: log_feedback(controller.poll(), state))
        finally:
            auto_park(controller, args.period_ms / 1000.0)
    return 0


def cmd_io(args: argparse.Namespace) -> int:
    state: dict[str, Any] = {}
    cmd = IOCommand(args.light_mode, args.unlock, args.low_beam == "on", args.turn_signal, args.brake_light == "on")
    with FWMiniController(args.interface, args.channel, args.bitrate) as controller:
        periodic(args.duration, args.period_ms / 1000.0, lambda: controller.send_io(cmd), lambda: log_feedback(controller.poll(), state))
    return 0


def cmd_listen(args: argparse.Namespace) -> int:
    allow = set(args.only) if args.only else None
    end_at = time.monotonic() + args.duration if args.duration > 0 else None
    with FWMiniController(args.interface, args.channel, args.bitrate) as controller:
        while end_at is None or time.monotonic() < end_at:
            msg = controller.recv(1.0)
            if not msg:
                continue
            if allow and msg["name"] not in allow:
                continue
            print(f"{ts()} {msg['name']} {json.dumps(msg['data'], ensure_ascii=False)}")
    return 0


def cmd_teleop(args: argparse.Namespace) -> int:
    cmd = BodyCommand()
    io_cmd = IOCommand()
    unlock_left = 0
    state: dict[str, Any] = {}
    period_s = args.period_ms / 1000.0
    _teleop_help()
    _teleop_state(cmd, io_cmd)

    def handle_key(key: bytes) -> None:
        nonlocal unlock_left
        if key == b"1":
            cmd.gear = "park"
        elif key == b"2":
            cmd.gear = "neutral"
        elif key == b"3":
            cmd.gear = "4t4d"
        elif key == b"4":
            cmd.gear = "crab"
        elif key in (b"w", b"W"):
            cmd.vx = _clamp(cmd.vx + args.vx_step, -args.max_vx, args.max_vx)
        elif key in (b"s", b"S"):
            cmd.vx = _clamp(cmd.vx - args.vx_step, -args.max_vx, args.max_vx)
        elif key in (b"a", b"A"):
            cmd.wz = _clamp(cmd.wz + args.wz_step, -args.max_wz, args.max_wz)
        elif key in (b"d", b"D"):
            cmd.wz = _clamp(cmd.wz - args.wz_step, -args.max_wz, args.max_wz)
        elif key in (b"q", b"Q"):
            cmd.vy = _clamp(cmd.vy + args.vy_step, -args.max_vy, args.max_vy)
        elif key in (b"e", b"E"):
            cmd.vy = _clamp(cmd.vy - args.vy_step, -args.max_vy, args.max_vy)
        elif key in (b"x", b"X"):
            cmd.vx = cmd.vy = cmd.wz = 0.0
        elif key in (b"u", b"U"):
            unlock_left = max(unlock_left, 8)
        elif key in (b"h", b"H"):
            io_cmd.light_mode = "free"
            io_cmd.low_beam = not io_cmd.low_beam
        elif key in (b"j", b"J"):
            io_cmd.light_mode = "free"
            io_cmd.turn = "left"
        elif key in (b"k", b"K"):
            io_cmd.light_mode = "free"
            io_cmd.turn = "right"
        elif key in (b"l", b"L"):
            io_cmd.light_mode = "free"
            io_cmd.turn = "off"
        elif key in (b"b", b"B"):
            io_cmd.light_mode = "free"
            io_cmd.brake = not io_cmd.brake
        else:
            return
        _teleop_state(cmd, io_cmd)

    def windows_key_iter():
        import msvcrt

        while True:
            if msvcrt.kbhit():
                key = msvcrt.getch()
                if key in (b"\x1b", b"\x03"):
                    raise KeyboardInterrupt
                handle_key(key)
            yield

    def posix_key_iter():
        import termios
        import tty

        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            while True:
                ready, _, _ = select.select([sys.stdin], [], [], 0.0)
                if ready:
                    key = os.read(fd, 1)
                    if key in (b"\x1b", b"\x03"):
                        raise KeyboardInterrupt
                    handle_key(key)
                yield
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    key_iter = windows_key_iter() if os.name == "nt" else posix_key_iter()
    with FWMiniController(args.interface, args.channel, args.bitrate) as controller:
        try:
            next_at = time.monotonic()
            while True:
                next(key_iter)
                if time.monotonic() >= next_at:
                    controller.send_body(cmd)
                    controller.send_steering(SteeringCommand(cmd.gear, 0.0, 0.0))
                    if io_cmd.active() or unlock_left > 0:
                        io_now = IOCommand(io_cmd.light_mode, unlock_left > 0, io_cmd.low_beam, io_cmd.turn, io_cmd.brake)
                        controller.send_io(io_now)
                    unlock_left = max(0, unlock_left - 1)
                    next_at += period_s
                log_feedback(controller.poll(), state)
                delay = min(0.005, max(0.0, next_at - time.monotonic()))
                if delay:
                    time.sleep(delay)
        except KeyboardInterrupt:
            pass
        finally:
            auto_park(controller, period_s)
    return 0


def cmd_gamepad(args: argparse.Namespace) -> int:
    cmd = BodyCommand()
    io_cmd = IOCommand()
    unlock_left = 0
    state: dict[str, Any] = {}
    axes: dict[int, float] = {}
    dpad_y = 0
    period_s = args.period_ms / 1000.0
    speed_mode = args.speed_mode
    send_latched = True
    pending_gear = None

    path = args.device
    if path == "auto":
        if Path("/dev/input/js0").exists():
            path = "/dev/input/js0"
        else:
            detected = _detect_event_gamepad()
            if detected:
                path = detected

    if path.startswith("/dev/input/event"):
        try:
            from evdev import InputDevice, ecodes  # type: ignore
        except ImportError as exc:
            print("error: event gamepad mode requires python3-evdev", file=sys.stderr)
            return 1
        try:
            event_dev = InputDevice(path)
            event_dev.grab()
        except OSError as exc:
            print(f"error: cannot open gamepad {path}: {exc}", file=sys.stderr)
            return 1
        gamepad_mode = "event"
    else:
        try:
            fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        except OSError as exc:
            print(f"error: cannot open gamepad {path}: {exc}", file=sys.stderr)
            return 1
        event_dev = None
        ecodes = None  # type: ignore
        gamepad_mode = "js"

    print(f"gamepad={path} mode={gamepad_mode}")
    print("buttons: A=4t4d B=crab X=park Y=neutral")
    print("right trigger: enable sending")
    print("left stick X: steer/side motion, right stick Y: forward/back")
    print("dpad up/down: speed mode high/medium/low")
    print("Ctrl+C to quit")
    _teleop_state(cmd, io_cmd)

    rumble_dev = _open_event_rumble(path) if path.startswith("/dev/input/event") else None

    def trigger_rumble(strong: int, weak: int, duration_ms: int) -> None:
        if rumble_dev is None:
            return
        try:
            from evdev import ecodes, ff  # type: ignore

            effect = ff.Effect(
                ecodes.FF_RUMBLE,
                -1,
                0,
                ff.Trigger(0, 0),
                ff.Replay(duration_ms, 0),
                ff.EffectType(ff_rumble_effect=ff.Rumble(strong, weak)),
            )
            effect_id = rumble_dev.upload_effect(effect)
            rumble_dev.write(ecodes.EV_FF, effect_id, 1)
        except Exception:
            return

    def step_speed_mode(delta: int) -> None:
        nonlocal speed_mode
        modes = ["low", "medium", "high"]
        try:
            idx = modes.index(speed_mode)
        except ValueError:
            idx = 0
        next_idx = max(0, min(len(modes) - 1, idx + delta))
        if next_idx != idx:
            speed_mode = modes[next_idx]
            print(f"speed_mode={speed_mode}")
            trigger_rumble(0xF000, 0xD000, 250)

    def handle_button(number: int, pressed: int) -> None:
        nonlocal unlock_left, pending_gear
        if not pressed:
            return
        if number == 0:
            cmd.gear = "4t4d"
            pending_gear = "4t4d"
        elif number == 1:
            cmd.gear = "crab"
            pending_gear = "crab"
        elif number == 2:
            cmd.gear = "park"
            cmd.vx = cmd.vy = cmd.wz = 0.0
            pending_gear = "park"
        elif number == 3:
            cmd.gear = "neutral"
            cmd.vx = cmd.vy = cmd.wz = 0.0
            pending_gear = "neutral"
        elif number == 4:
            unlock_left = max(unlock_left, 8)
            trigger_rumble(0xC000, 0x8000, 180)
        elif number == 5:
            io_cmd.light_mode = "free"
            io_cmd.low_beam = not io_cmd.low_beam
        elif number == 6:
            io_cmd.light_mode = "free"
            io_cmd.turn = "left"
        elif number == 7:
            io_cmd.light_mode = "free"
            io_cmd.turn = "right"
        elif number == 8:
            io_cmd.light_mode = "free"
            io_cmd.turn = "off"
        _teleop_state(cmd, io_cmd)
        if pending_gear is not None:
            trigger_rumble(0xE000, 0xC000, 180)

    def handle_axis(number: int, value: float) -> None:
        nonlocal dpad_y
        axes[number] = value
        if number == 7:
            next_dpad_y = -1 if value <= -0.5 else 1 if value >= 0.5 else 0
            if next_dpad_y != dpad_y:
                if next_dpad_y == -1:
                    step_speed_mode(+1)
                elif next_dpad_y == 1:
                    step_speed_mode(-1)
                dpad_y = next_dpad_y

    def apply_motion() -> None:
        nonlocal send_latched
        if gamepad_mode == "event":
            rt_axis = max(0.0, min(1.0, axes.get(5, 0.0)))
        else:
            rt_axis_raw = axes.get(5, -1.0)
            rt_axis = max(0.0, min(1.0, (rt_axis_raw + 1.0) * 0.5))
        if send_latched:
            send_latched = rt_axis >= GAMEPAD_SEND_RELEASE_THRESHOLD
        else:
            send_latched = rt_axis >= GAMEPAD_SEND_TRIGGER_THRESHOLD

        if cmd.gear not in {"4t4d", "crab"}:
            cmd.vx = cmd.vy = cmd.wz = 0.0
            return

        left_x = axes.get(0, 0.0)
        right_y = axes.get(4, 0.0)
        left_y_fallback = axes.get(1, 0.0)
        drive_y = right_y if abs(right_y) > 0.05 else left_y_fallback
        cmd.vx = round(-drive_y * _speed_limit(speed_mode, "vx") * GAMEPAD_DRIVE_GAIN, 3)
        if cmd.gear == "4t4d":
            cmd.wz = round(-left_x * _speed_limit(speed_mode, "wz") * GAMEPAD_STEER_GAIN, 3)
            cmd.vy = 0.0
        else:
            cmd.vy = round(-left_x * _speed_limit(speed_mode, "vy") * GAMEPAD_DRIVE_GAIN, 3)
            cmd.wz = 0.0

    with FWMiniController(args.interface, args.channel, args.bitrate) as controller:
        try:
            next_at = time.monotonic()
            while True:
                if gamepad_mode == "event":
                    assert event_dev is not None
                    while True:
                        event = event_dev.read_one()
                        if event is None:
                            break
                        if event.type == ecodes.EV_ABS:
                            value = event.value
                            if event.code == ecodes.ABS_X:
                                handle_axis(0, _normalize_gamepad_axis(int(value)))
                            elif event.code == ecodes.ABS_Y:
                                handle_axis(1, _normalize_gamepad_axis(int(value)))
                            elif event.code == ecodes.ABS_RY:
                                handle_axis(4, _normalize_gamepad_axis(int(value)))
                            elif event.code == ecodes.ABS_RZ:
                                handle_axis(5, max(0.0, min(1.0, float(value) / 255.0)))
                            elif event.code == ecodes.ABS_HAT0Y:
                                handle_axis(7, float(value))
                        elif event.type == ecodes.EV_KEY:
                            mapping = {
                                ecodes.BTN_A: 0,
                                ecodes.BTN_B: 1,
                                ecodes.BTN_X: 2,
                                ecodes.BTN_Y: 3,
                                ecodes.BTN_TL: 4,
                                ecodes.BTN_TR: 5,
                                ecodes.BTN_SELECT: 6,
                                ecodes.BTN_START: 7,
                                ecodes.BTN_MODE: 8,
                            }
                            if event.code in mapping:
                                handle_button(mapping[event.code], int(event.value))
                else:
                    while True:
                        try:
                            data = os.read(fd, 8)
                        except BlockingIOError:
                            break
                        if len(data) < 8:
                            break
                        _ts, value, event_type, number = struct.unpack("IhBB", data)
                        event_type &= ~0x80
                        if event_type == 0x02:
                            handle_axis(number, _normalize_gamepad_axis(value))
                        elif event_type == 0x01:
                            handle_button(number, int(value))

                apply_motion()
                if time.monotonic() >= next_at:
                    if send_latched:
                        controller.send_body(cmd)
                        controller.send_steering(SteeringCommand(cmd.gear, 0.0, 0.0))
                        if io_cmd.active() or unlock_left > 0:
                            io_now = IOCommand(io_cmd.light_mode, unlock_left > 0, io_cmd.low_beam, io_cmd.turn, io_cmd.brake)
                            controller.send_io(io_now)
                    unlock_left = max(0, unlock_left - 1)
                    next_at += period_s
                log_feedback(controller.poll(), state)
                time.sleep(0.005)
        except KeyboardInterrupt:
            pass
        finally:
            if gamepad_mode == "event":
                try:
                    assert event_dev is not None
                    event_dev.ungrab()
                    event_dev.close()
                except Exception:
                    pass
            else:
                try:
                    os.close(fd)
                except OSError:
                    pass
            auto_park(controller, period_s)
    return 0


def cmd_self_test(_: argparse.Namespace) -> int:
    data = encode_body(BodyCommand("4t4d", 0.123, -12.34, 0.0), 5)
    assert bcc_ok(data)
    assert bits_get(data, 0, 4) == 6
    assert abs(s_decode(bits_get(data, 4, 16), 0.001, 16) - 0.123) < 1e-9
    assert abs(s_decode(bits_get(data, 20, 16), 0.01, 16) + 12.34) < 1e-9
    io = encode_io(IOCommand("free", True, True, "right", True), 9)
    assert bcc_ok(io) and bits_get(io, 10, 2) == 2 and bits_get(io, 52, 4) == 9
    buf = bytearray(8)
    bits_set(buf, 0, 8, 66)
    bits_set(buf, 8, 1, 1)
    bits_set(buf, 21, 1, 1)
    bits_set(buf, 28, 12, s_encode(32.5, 0.1, 12))
    bits_set(buf, 40, 12, s_encode(-5.0, 0.1, 12))
    bits_set(buf, 52, 4, 3)
    dec = decode_msg(0x18C4E2EF, finalize(buf))
    assert dec and dec["data"]["soc_pct"] == 66 and dec["data"]["charging"] and dec["data"]["max_temp_c"] == 32.5
    print("self-test passed")
    return 0


def add_bus_args(p: argparse.ArgumentParser) -> None:
    default_interface = default_can_interface()
    p.add_argument(
        "--interface",
        default=default_interface,
        help="python-can interface, for example pcan or socketcan",
    )
    p.add_argument(
        "--channel",
        default=default_can_channel(default_interface),
        help="python-can channel, for example PCAN_USBBUS1 or can0",
    )
    p.add_argument("--bitrate", type=int, default=500000)


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="FW-mini wired CAN controller")
    sub = p.add_subparsers(dest="cmd", required=True)
    q = sub.add_parser("body", help="send body motion command")
    add_bus_args(q)
    q.add_argument("--gear", choices=sorted(BODY_GEAR_TX), required=True)
    q.add_argument("--vx", type=float, default=0.0)
    q.add_argument("--wz", type=float, default=0.0)
    q.add_argument("--vy", type=float, default=0.0)
    q.add_argument("--duration", type=float, default=1.0)
    q.add_argument("--period-ms", type=int, default=20)
    q.set_defaults(func=cmd_body)
    q = sub.add_parser("steering", help="send steering command")
    add_bus_args(q)
    q.add_argument("--gear", choices=sorted(STEER_GEAR_TX), required=True)
    q.add_argument("--wheel-speed", type=float, default=0.0)
    q.add_argument("--wheel-angle", type=float, default=0.0)
    q.add_argument("--duration", type=float, default=1.0)
    q.add_argument("--period-ms", type=int, default=20)
    q.set_defaults(func=cmd_steering)
    q = sub.add_parser("io", help="send IO frame")
    add_bus_args(q)
    q.add_argument("--light-mode", choices=["auto", "free"], default="auto")
    q.add_argument("--unlock", action="store_true")
    q.add_argument("--low-beam", choices=["off", "on"], default="off")
    q.add_argument("--turn-signal", choices=["off", "left", "right"], default="off")
    q.add_argument("--brake-light", choices=["off", "on"], default="off")
    q.add_argument("--duration", type=float, default=0.3)
    q.add_argument("--period-ms", type=int, default=20)
    q.set_defaults(func=cmd_io)
    q = sub.add_parser("listen", help="listen and decode feedback")
    add_bus_args(q)
    q.add_argument("--duration", type=float, default=0.0, help="0 means forever")
    q.add_argument("--only", nargs="*", choices=sorted(set(RX_IDS.values())))
    q.set_defaults(func=cmd_listen)
    q = sub.add_parser("teleop", help="keyboard teleop on Windows")
    add_bus_args(q)
    q.add_argument("--period-ms", type=int, default=20)
    q.add_argument("--vx-step", type=float, default=0.05)
    q.add_argument("--vy-step", type=float, default=0.05)
    q.add_argument("--wz-step", type=float, default=5.0)
    q.add_argument("--max-vx", type=float, default=1.0)
    q.add_argument("--max-vy", type=float, default=1.0)
    q.add_argument("--max-wz", type=float, default=60.0)
    q.set_defaults(func=cmd_teleop)
    q = sub.add_parser("gamepad", help="joystick/gamepad teleop on Linux")
    add_bus_args(q)
    q.add_argument("--device", default="auto")
    q.add_argument("--period-ms", type=int, default=20)
    q.add_argument("--speed-mode", choices=["low", "medium", "high"], default="low")
    q.set_defaults(func=cmd_gamepad)
    q = sub.add_parser("self-test", help="protocol self-test")
    q.set_defaults(func=cmd_self_test)
    return p


def main() -> int:
    args = build_parser().parse_args()
    if hasattr(args, "period_ms") and not 10 <= args.period_ms <= 50:
        raise SystemExit("error: period-ms must stay within 10-50 ms")
    try:
        return int(args.func(args))
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
