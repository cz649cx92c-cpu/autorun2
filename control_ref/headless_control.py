#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path


SCRIPT_DIR = Path(__file__).resolve().parent
CONTROLLER = SCRIPT_DIR / "fw_mini_controller.py"
STATUS_READER = SCRIPT_DIR / "fw_mini_status_reader.py"
HEADLESS_GAMEPAD = SCRIPT_DIR / "fw_mini_headless_gamepad.py"
SYSTEM_PYTHON = "/usr/bin/python3"


def run_command(args):
    return subprocess.call(args, cwd=str(SCRIPT_DIR))


def can_exists(channel: str) -> bool:
    return Path("/sys/class/net", channel).exists()


def build_can_setup_cmds(channel: str, bitrate: int) -> list[list[str]]:
    return [
        ["ip", "link", "set", channel, "down"],
        ["ip", "link", "set", channel, "type", "can", "bitrate", str(bitrate)],
        ["ip", "link", "set", channel, "up"],
    ]


def can_is_up(channel: str) -> bool:
    result = subprocess.run(
        ["ip", "-details", "link", "show", channel],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        cwd=str(SCRIPT_DIR),
    )
    if result.returncode != 0:
        return False
    return " state UP " in result.stdout or "<NOARP,UP" in result.stdout


def can_bitrate_matches(channel: str, bitrate: int) -> bool:
    result = subprocess.run(
        ["ip", "-details", "link", "show", channel],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        cwd=str(SCRIPT_DIR),
    )
    if result.returncode != 0:
        return False
    return f"bitrate {bitrate} " in result.stdout


def cmd_setup_can(args: argparse.Namespace) -> int:
    if can_exists(args.channel):
        print(f"正在配置 {args.channel}，bitrate={args.bitrate}")
    else:
        print(f"未找到网卡 {args.channel}，请先确认 CAN 设备名。", file=sys.stderr)
        return 1
    if can_is_up(args.channel) and can_bitrate_matches(args.channel, args.bitrate):
        print(f"{args.channel} 已经处于 UP 状态，且 bitrate={args.bitrate}，跳过重复配置。")
        return 0
    for cmd in build_can_setup_cmds(args.channel, args.bitrate):
        result = run_command(cmd)
        if result != 0:
            return result
    return 0


def controller_base_args(args: argparse.Namespace) -> list[str]:
    return [
        SYSTEM_PYTHON,
        str(CONTROLLER),
    ]


def controller_bus_args(args: argparse.Namespace) -> list[str]:
    return [
        "--interface",
        args.interface,
        "--channel",
        args.channel,
        "--bitrate",
        str(args.bitrate),
    ]


def cmd_teleop(args: argparse.Namespace) -> int:
    gamepad_args = argparse.Namespace(
        interface=args.interface,
        channel=args.channel,
        bitrate=args.bitrate,
        device=getattr(args, "device", "auto"),
        period_ms=args.period_ms,
        speed_mode=getattr(args, "speed_mode", "low"),
    )
    return cmd_gamepad(gamepad_args)


def cmd_gamepad(args: argparse.Namespace) -> int:
    cmd = [
        SYSTEM_PYTHON,
        str(HEADLESS_GAMEPAD),
        "--interface",
        args.interface,
        "--channel",
        args.channel,
        "--bitrate",
        str(args.bitrate),
    ]
    cmd.extend(
        [
            "--device",
            args.device,
            "--period-ms",
            str(args.period_ms),
            "--speed-mode",
            args.speed_mode,
        ]
    )
    return run_command(cmd)


def cmd_listen(args: argparse.Namespace) -> int:
    cmd = controller_base_args(args)
    cmd.append("listen")
    cmd.extend(controller_bus_args(args))
    cmd.extend(["--duration", str(args.duration)])
    if args.only:
        cmd.extend(["--only", *args.only])
    return run_command(cmd)


def cmd_status(args: argparse.Namespace) -> int:
    cmd = [
        SYSTEM_PYTHON,
        str(STATUS_READER),
        "--interface",
        args.interface,
        "--channel",
        args.channel,
        "--bitrate",
        str(args.bitrate),
    ]
    if args.duration is not None:
        cmd.extend(["--duration", str(args.duration)])
    return run_command(cmd)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="FW-mini OrangePi 无窗口控制入口")
    parser.add_argument("--interface", default="socketcan", help="python-can interface，OrangePi 默认 socketcan")
    parser.add_argument("--channel", default="can0", help="CAN 网卡名，默认 can0")
    parser.add_argument("--bitrate", type=int, default=500000, help="CAN 速率，默认 500000")

    subparsers = parser.add_subparsers(dest="command", required=True)

    setup_parser = subparsers.add_parser("setup-can", help="启用 CAN 设备")
    setup_parser.set_defaults(func=cmd_setup_can)

    teleop_parser = subparsers.add_parser("teleop", help="终端手柄遥控底盘")
    teleop_parser.add_argument("--period-ms", type=int, default=20)
    teleop_parser.add_argument("--device", default="auto", help="Linux 手柄设备，默认自动探测")
    teleop_parser.add_argument("--speed-mode", choices=["low", "medium", "high"], default="low")
    teleop_parser.set_defaults(func=cmd_teleop)

    gamepad_parser = subparsers.add_parser("gamepad", help="终端手柄遥控底盘")
    gamepad_parser.add_argument("--device", default="auto", help="Linux 手柄设备，默认自动探测")
    gamepad_parser.add_argument("--period-ms", type=int, default=20)
    gamepad_parser.add_argument("--speed-mode", choices=["low", "medium", "high"], default="low")
    gamepad_parser.set_defaults(func=cmd_gamepad)

    listen_parser = subparsers.add_parser("listen", help="监听并打印底盘反馈")
    listen_parser.add_argument("--duration", type=float, default=0.0, help="0 表示持续监听")
    listen_parser.add_argument("--only", nargs="*", help="只看指定反馈名，例如 io_fb bms_fb")
    listen_parser.set_defaults(func=cmd_listen)

    status_parser = subparsers.add_parser("status", help="运行只读状态监视器")
    status_parser.add_argument("--duration", type=float, default=None)
    status_parser.set_defaults(func=cmd_status)

    return parser


def main() -> int:
    args = build_parser().parse_args()
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
