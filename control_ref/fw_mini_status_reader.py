from __future__ import annotations

import argparse
import json
import platform
import time
from datetime import datetime
from pathlib import Path
from typing import Any

from fw_mini_controller import decode_msg


def _require_can() -> Any:
    try:
        import can  # type: ignore
    except ImportError as exc:
        raise RuntimeError("python-can is required: python -m pip install python-can") from exc
    return can


def ts() -> str:
    return datetime.now().strftime("%H:%M:%S")


def default_can_interface() -> str:
    system = platform.system().lower()
    if system == "windows":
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


def open_can_bus(interface: str, channel: str, bitrate: int, passive: bool = True):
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


def build_snapshot(latest: dict[str, Any]) -> dict[str, Any]:
    ctrl = latest.get("ctrl_fb", {})
    bms = latest.get("bms_fb", {})
    bms_flag = latest.get("bms_flag_fb", {})
    io_fb = latest.get("io_fb", {})
    err = latest.get("error_fb", {})
    front_ultra = latest.get("front_ultrasonic_fb", {})
    rear_ultra = latest.get("rear_ultrasonic_fb", {})
    return {
        "time": ts(),
        "motion": {
            "gear": ctrl.get("gear"),
            "vx_mps": ctrl.get("vx_mps"),
            "vy_mps": ctrl.get("vy_mps"),
            "wz_dps": ctrl.get("wz_dps"),
        },
        "battery": {
            "soc_pct": bms_flag.get("soc_pct"),
            "voltage_v": bms.get("voltage_v"),
            "current_a": bms.get("current_a"),
            "capacity_ah": bms.get("capacity_ah"),
            "charging": bms_flag.get("charging"),
            "max_temp_c": bms_flag.get("max_temp_c"),
            "min_temp_c": bms_flag.get("min_temp_c"),
        },
        "io": {
            "estop": io_fb.get("estop"),
            "remote_control": io_fb.get("remote_control"),
            "charge_dock": io_fb.get("charge_dock"),
            "manual_charger": io_fb.get("manual_charger"),
            "light_mode": io_fb.get("light_mode"),
            "unlock_ok": io_fb.get("unlock_ok"),
        },
        "error": {
            "level": err.get("error_level"),
            "type": err.get("component_type"),
            "component": err.get("component_id"),
            "code": err.get("error_code"),
        },
        "ultrasonic_mm": {
            **{k: v for k, v in front_ultra.items() if k.startswith("sensor_")},
            **{k: v for k, v in rear_ultra.items() if k.startswith("sensor_")},
        },
    }


def print_snapshot(snapshot: dict[str, Any], as_json: bool) -> None:
    if as_json:
        print(json.dumps(snapshot, ensure_ascii=False))
        return
    motion = snapshot["motion"]
    battery = snapshot["battery"]
    io_state = snapshot["io"]
    err = snapshot["error"]
    ultra = snapshot["ultrasonic_mm"]
    print(
        f"[{snapshot['time']}] "
        f"gear={motion['gear']} vx={motion['vx_mps']} vy={motion['vy_mps']} wz={motion['wz_dps']} | "
        f"soc={battery['soc_pct']}% voltage={battery['voltage_v']}V current={battery['current_a']}A "
        f"cap={battery['capacity_ah']}Ah charging={battery['charging']} | "
        f"estop={io_state['estop']} remote={io_state['remote_control']} charger={io_state['manual_charger']} dock={io_state['charge_dock']} | "
        f"error={err['level']}/{err['type']}/{err['component']}/{err['code']}"
    )
    if ultra:
        print("ultrasonic:", " ".join(f"{key}={value}" for key, value in sorted(ultra.items())))


def main() -> int:
    parser = argparse.ArgumentParser(description="Read FW-mini feedback only. This script never sends control frames.")
    parser.add_argument(
        "--interface",
        default=default_can_interface(),
        help="python-can interface, for example pcan or socketcan",
    )
    parser.add_argument(
        "--channel",
        default=None,
        help="python-can channel, for example PCAN_USBBUS1 or can0",
    )
    parser.add_argument("--bitrate", type=int, default=500000)
    parser.add_argument("--duration", type=float, default=0.0, help="0 means forever")
    parser.add_argument("--refresh", type=float, default=1.0, help="summary print period in seconds")
    parser.add_argument("--json", action="store_true", help="print summary as JSON")
    parser.add_argument("--raw", action="store_true", help="also print each decoded frame")
    parser.add_argument("--show-unknown", action="store_true", help="also print raw frames that do not match the manual")
    args = parser.parse_args()

    channel = args.channel or default_can_channel(args.interface)
    latest: dict[str, Any] = {}
    last_print = 0.0
    end_at = time.monotonic() + args.duration if args.duration > 0 else None

    _, bus = open_can_bus(args.interface, channel, args.bitrate, passive=True)
    with bus:
        while end_at is None or time.monotonic() < end_at:
            msg = bus.recv(timeout=0.2)
            if msg is not None:
                decoded = decode_msg(msg.arbitration_id, bytes(msg.data))
                if decoded:
                    latest[decoded["name"]] = decoded["data"]
                    if args.raw:
                        print(f"{ts()} {decoded['name']} {json.dumps(decoded['data'], ensure_ascii=False)}")
                elif args.show_unknown:
                    print(
                        f"{ts()} unknown id=0x{msg.arbitration_id:08X} "
                        f"ext={msg.is_extended_id} dlc={msg.dlc} data={bytes(msg.data).hex(' ').upper()}"
                    )
            if time.monotonic() - last_print >= args.refresh and latest:
                print_snapshot(build_snapshot(latest), args.json)
                last_print = time.monotonic()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
