#!/usr/bin/env python3
from __future__ import annotations

import argparse
import os
import re
import signal
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import autorun.backend as core  # noqa: E402

PROJECT_ROOT = Path(__file__).resolve().parent
CATKIN_WS = Path("/root/catkin_ws")
ODIN_ROOT = CATKIN_WS / "src" / "odin_ros_driver"
ODIN_MAP_DIR = ODIN_ROOT / "map"
VENDOR_ROOT = PROJECT_ROOT / "vendor"
SHADOW_ODIN_ROOT = VENDOR_ROOT / "odin_ros_driver"
SHADOW_ODIN_CONFIG = SHADOW_ODIN_ROOT / "config" / "control_command.yaml"
SHADOW_ODIN_LAUNCH = SHADOW_ODIN_ROOT / "launch_ROS1" / "odin1_ros1.launch"
MISSIONS_DIR = PROJECT_ROOT / "missions"
LOG_DIR = PROJECT_ROOT / "logs"
ROS_LOG_DIR = LOG_DIR / "ros"
RUNTIME_DIR = PROJECT_ROOT / "runtime"
TEMP_CONFIG_DIR = RUNTIME_DIR / "configs"
for path in (MISSIONS_DIR, LOG_DIR, ROS_LOG_DIR, RUNTIME_DIR, TEMP_CONFIG_DIR, VENDOR_ROOT):
    path.mkdir(parents=True, exist_ok=True)

core.PROJECT_ROOT = PROJECT_ROOT
core.MISSIONS_DIR = MISSIONS_DIR
core.LOG_DIR = LOG_DIR


def install_signal_handlers() -> None:
    def _handler(signum, frame):
        del signum, frame
        core.STOP_REQUESTED = True
        core.log("Stop requested. Finishing the current stage safely...")

    signal.signal(signal.SIGTERM, _handler)
    signal.signal(signal.SIGINT, _handler)


def _replace_yaml_scalar(text: str, key: str, value: str) -> str:
    pattern = rf"(^\s*{re.escape(key)}:\s*).*$"
    repl = rf"\g<1>{value}"
    new_text, count = re.subn(pattern, repl, text, flags=re.MULTILINE)
    if count == 0:
        raise RuntimeError(f"Key not found in Odin config: {key}")
    return new_text


def sync_shadow_package() -> None:
    if SHADOW_ODIN_ROOT.exists():
        shutil.rmtree(SHADOW_ODIN_ROOT)
    shutil.copytree(
        ODIN_ROOT,
        SHADOW_ODIN_ROOT,
        ignore=shutil.ignore_patterns(
            ".git",
            "__pycache__",
            "build",
            "devel",
            "log",
            "recorddata",
            "map",
            "*.pyc",
            "*.o",
        ),
    )
    launch_text = SHADOW_ODIN_LAUNCH.read_text(encoding="utf-8")
    launch_text, count = re.subn(
        r"\s*<!-- Launch RViz with configuration -->\s*<node name=\"rviz\" pkg=\"rviz\" type=\"rviz\" args=\"-d \$\(arg rviz_config\)\" output=\"screen\"/>\s*",
        "\n",
        launch_text,
        flags=re.MULTILINE,
    )
    if count:
        SHADOW_ODIN_LAUNCH.write_text(launch_text, encoding="utf-8")
        core.log("RViz launch node removed from the shadow odin_ros_driver launch file.")
    core.log(f"Shadow odin_ros_driver prepared: {SHADOW_ODIN_ROOT}")


def write_odin_config(mode: int, *, map_path: Path | None = None, map_name: str = "") -> Path:
    sync_shadow_package()
    text = SHADOW_ODIN_CONFIG.read_text(encoding="utf-8")
    text = _replace_yaml_scalar(text, "custom_map_mode", str(mode))
    # Align device data onto the host time axis so IMU / odom / TF timestamps
    # are easier to compare consistently in autorun.
    text = _replace_yaml_scalar(text, "use_host_ros_time", "2")
    text = _replace_yaml_scalar(text, "sendimu", "1")
    # Enable SDK-side smooth IMU sending at the vendor-recommended rate.
    text = _replace_yaml_scalar(text, "enable_imu_smooth", "1")
    text = _replace_yaml_scalar(text, "imu_smooth_frequency", "400")
    text = _replace_yaml_scalar(text, "showpath", "1")
    text = _replace_yaml_scalar(text, "showcamerapose", "1")
    if mode == 1:
        map_dir = PROJECT_ROOT / "maps" / map_name
        map_dir.mkdir(parents=True, exist_ok=True)
        text = _replace_yaml_scalar(text, "relocalization_map_abs_path", '""')
        text = _replace_yaml_scalar(text, "mapping_result_dest_dir", f'"{map_dir}"')
        text = _replace_yaml_scalar(text, "mapping_result_file_name", f'"{map_name}.bin"')
        text = _replace_yaml_scalar(text, "resetalgo", "1")
    elif mode == 2:
        if map_path is None:
            raise RuntimeError("Relocalization mode requires a map path.")
        text = _replace_yaml_scalar(text, "relocalization_map_abs_path", f'"{map_path}"')
        text = _replace_yaml_scalar(text, "mapping_result_dest_dir", '""')
        text = _replace_yaml_scalar(text, "mapping_result_file_name", '""')
        text = _replace_yaml_scalar(text, "resetalgo", "0")
    temp_path = TEMP_CONFIG_DIR / f"odin_mode_{mode}_{int(time.time() * 1000)}.yaml"
    temp_path.write_text(text, encoding="utf-8")
    return temp_path


def request_map_save(target_file: Path, timeout_sec: float = 25.0, raw_log: Path | None = None) -> bool:
    command_file = Path("/tmp/odin_command.txt")

    def _send_save_command() -> None:
        command_file.write_text("set save_map 1\n", encoding="utf-8")

    _send_save_command()
    core.log("Sent Odin save_map=1 command.")
    deadline = time.monotonic() + timeout_sec
    last_size = -1
    stable_hits = 0
    last_send_at = time.monotonic()
    command_ack = False
    transfer_started = False
    while time.monotonic() < deadline:
        if raw_log is not None and raw_log.exists():
            try:
                log_text = raw_log.read_text(encoding="utf-8", errors="ignore")
            except Exception:
                log_text = ""
            if "Successfully set save_map = 1" in log_text:
                command_ack = True
            if "Map is saved on device" in log_text or "map get start success" in log_text:
                transfer_started = True
        if not command_ack and not command_file.exists():
            command_ack = True
            core.log("Odin consumed the save_map command file.")
        if not command_ack and (time.monotonic() - last_send_at) >= 3.0:
            _send_save_command()
            last_send_at = time.monotonic()
            core.log("Resent Odin save_map=1 command.")
        if target_file.exists():
            size = target_file.stat().st_size
            if size > 0 and size == last_size:
                stable_hits += 1
            else:
                stable_hits = 0
            last_size = size
            if size > 0 and stable_hits >= 3:
                core.log(f"Map file saved: {target_file} ({size} bytes)")
                return True
            if transfer_started and size > 0 and stable_hits >= 1:
                core.log(f"Map file transfer started and file is present: {target_file} ({size} bytes)")
                return True
        time.sleep(1.0)
    return target_file.exists() and target_file.stat().st_size > 0


def cleanup_stale_odin_processes() -> None:
    patterns = [
        "host_sdk_sample",
        "odin1_ros1.launch",
        "pcd2depth_node",
        "cloud_reprojection_node",
        "image_overlay_node",
        "rviz",
        "rosmaster",
        "roscore",
    ]
    found: list[str] = []
    for pattern in patterns:
        result = subprocess.run(
            ["pgrep", "-af", pattern],
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        lines = [
            line.strip()
            for line in result.stdout.splitlines()
            if line.strip() and "pgrep -af" not in line and "autorun2/backend.py" not in line
        ]
        if not lines:
            continue
        found.append(pattern)
        core.log(f"Cleaning stale process pattern '{pattern}': {len(lines)} match(es)")
        subprocess.run(["pkill", "-f", pattern], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if found:
        time.sleep(2.0)
        core.log("Stale Odin/ROS processes were cleaned before startup.")
    else:
        core.log("No stale Odin/ROS processes were found before startup.")


class OdinConfigOverride:
    def __init__(self, config_path: Path) -> None:
        self.config_path = config_path
        self.target_config = SHADOW_ODIN_CONFIG

    def apply(self) -> None:
        if not self.target_config.exists():
            raise RuntimeError(f"Shadow Odin config file does not exist: {self.target_config}")
        if not os.access(self.target_config, os.W_OK):
            raise RuntimeError(f"Shadow Odin config file is not writable: {self.target_config}")
        shutil.copy2(self.config_path, self.target_config)
        core.log(f"Odin config override applied: {self.config_path}")

    def restore(self) -> None:
        return


class OdinLaunchProcess(core.ManagedProcess):
    def __init__(self, config_path: Path, log_path: Path) -> None:
        del config_path
        cmd = [
            "/bin/bash",
            "-lc",
            (
                f"source /opt/ros/noetic/setup.bash && "
                f"source {CATKIN_WS / 'devel' / 'setup.bash'} && "
                f"export ROS_PACKAGE_PATH={VENDOR_ROOT}:$ROS_PACKAGE_PATH && "
                f"export ROS_LOG_DIR={ROS_LOG_DIR} && "
                f"exec roslaunch {SHADOW_ODIN_LAUNCH}"
            ),
        ]
        super().__init__(cmd, PROJECT_ROOT, log_path)


class LocalizationSession:
    def __init__(self, map_path: Path, *, viz: str = "off") -> None:
        del viz
        self.map_path = map_path
        self.raw_log = LOG_DIR / f"localization_{time.strftime('%Y%m%d_%H%M%S')}.log"
        self.config_path = write_odin_config(2, map_path=map_path)
        self.override = OdinConfigOverride(self.config_path)
        self.proc = OdinLaunchProcess(self.config_path, self.raw_log)

    def start(self) -> None:
        cleanup_stale_odin_processes()
        self.override.apply()
        self.proc.start()
        core.log(f"Localization process started. Raw log: {self.raw_log}")

    def poll(self) -> int | None:
        return self.proc.poll()

    def stop(self) -> None:
        self.proc.stop()
        self.override.restore()
        self.config_path.unlink(missing_ok=True)


def cmd_map(args: argparse.Namespace) -> int:
    map_name = args.map_name or core.generated_name("map")
    log_path = LOG_DIR / f"mapping_{time.strftime('%Y%m%d_%H%M%S')}.log"
    config_path = write_odin_config(1, map_name=map_name)
    override = OdinConfigOverride(config_path)
    proc = OdinLaunchProcess(config_path, log_path)
    target_file = PROJECT_ROOT / "maps" / map_name / f"{map_name}.bin"
    core.log(f"Starting Odin SLAM session: {map_name}")
    core.log(f"Target map file: {target_file}")
    cleanup_stale_odin_processes()
    override.apply()
    proc.start()
    core.log(f"Mapping raw log: {log_path}")
    try:
        while not core.STOP_REQUESTED:
            code = proc.poll()
            if code is not None:
                return code
            time.sleep(0.2)
        core.log("Stop requested. Saving the current map before shutdown...")
        saved = request_map_save(target_file, timeout_sec=60.0, raw_log=log_path)
        if saved:
            core.log("Map save completed successfully.")
        else:
            core.log("Map save did not complete before timeout. Check USB link speed and Odin logs.")
        return 0
    finally:
        proc.stop()
        override.restore()
        config_path.unlink(missing_ok=True)


core.LocalizationSession = LocalizationSession


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="UGV autorun2: build map, record path, and replay path using control + /root/catkin_ws/odin_ros_driver"
    )
    parser.add_argument("--interface", default="socketcan")
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--bitrate", type=int, default=500000)
    parser.add_argument("--sensor-height-m", type=float, default=1.2)
    parser.add_argument("--body-x-offset-m", type=float, default=0.0)
    parser.add_argument("--body-y-offset-m", type=float, default=0.0)
    parser.add_argument("--roll-gain", type=float, default=0.65)
    parser.add_argument("--pitch-gain", type=float, default=1.0)
    sub = parser.add_subparsers(dest="command", required=True)

    map_p = sub.add_parser("map", help="Start Odin SLAM mapping and save a .bin map")
    map_p.add_argument("--map-name", default="")
    map_p.add_argument("--viz", choices=["on", "off"], default="off")
    map_p.set_defaults(func=cmd_map)

    loc_p = sub.add_parser("localization", help="Run Odin relocalization only")
    loc_p.add_argument("--db", required=True, help="Path to the Odin .bin map file")
    loc_p.add_argument("--map-frame", default="map")
    loc_p.add_argument("--base-frame", default="odin1_base_link")
    loc_p.add_argument("--localization-wait-sec", type=float, default=30.0)
    loc_p.set_defaults(func=core.cmd_localization)

    rec_p = sub.add_parser("record", help="Relocalize first, then record a taught path")
    rec_p.add_argument("--db", required=True, help="Path to the Odin .bin map file")
    rec_p.add_argument("--mission-name", default="")
    rec_p.add_argument("--map-frame", default="map")
    rec_p.add_argument("--base-frame", default="odin1_base_link")
    rec_p.add_argument("--sample-period", type=float, default=0.2)
    rec_p.add_argument("--localization-wait-sec", type=float, default=30.0)
    rec_p.add_argument("--reuse-localization", action="store_true")
    rec_p.set_defaults(func=core.cmd_record)

    replay_p = sub.add_parser("replay", help="Relocalize, drive to path start, then replay the mission")
    replay_p.add_argument("--db", required=True, help="Path to the Odin .bin map file")
    replay_p.add_argument("--mission", required=True)
    replay_p.add_argument("--map-frame", default="map")
    replay_p.add_argument("--base-frame", default="odin1_base_link")
    replay_p.add_argument("--localization-wait-sec", type=float, default=30.0)
    replay_p.add_argument("--reuse-localization", action="store_true")
    replay_p.set_defaults(func=core.cmd_autorun)

    autorun_p = sub.add_parser("autorun", help="Alias of replay")
    autorun_p.add_argument("--db", required=True, help="Path to the Odin .bin map file")
    autorun_p.add_argument("--mission", required=True)
    autorun_p.add_argument("--map-frame", default="map")
    autorun_p.add_argument("--base-frame", default="odin1_base_link")
    autorun_p.add_argument("--localization-wait-sec", type=float, default=30.0)
    autorun_p.add_argument("--reuse-localization", action="store_true")
    autorun_p.set_defaults(func=core.cmd_autorun)

    return parser


def main() -> int:
    install_signal_handlers()
    args = build_parser().parse_args()
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
