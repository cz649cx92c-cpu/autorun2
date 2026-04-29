from __future__ import annotations

import argparse
import errno
import math
import os
import struct
import sys
import time
from ctypes import Structure, Union, c_int16, c_uint16, c_uint32, c_int32, c_long, c_void_p, sizeof
from datetime import datetime
from pathlib import Path
from typing import Any

from fw_mini_controller import (
    BodyCommand,
    FWMiniController,
    IOCommand,
    SteeringCommand,
    auto_park,
    default_can_channel,
    default_can_interface,
)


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


class HeadlessGamepadRunner:
    SPEED_LIMITS = {
        "low": {"vx": 0.50, "vy": 0.50, "wz": 50.0},
        "medium": {"vx": 1.00, "vy": 1.00, "wz": 100.0},
        "high": {"vx": 2.00, "vy": 2.00, "wz": 150.0},
    }
    TURN_WHEELBASE_M = 0.65
    MIN_TURN_SPEED_MPS = 0.05
    CRAB_DEADBAND_MPS = 0.02
    CRAB_STEER_SLEW_DEG_PER_SEC = 70.0
    FOUR_WHEEL_MAX_ANGLE_DEG = 22.0
    FOUR_WHEEL_LOW_SPEED_MAX_ANGLE_DEG = 15.0
    FOUR_WHEEL_LOW_SPEED_WZ_GAIN = 2.5
    FOUR_WHEEL_STEER_SLEW_DEG_PER_SEC = 45.0
    FOUR_WHEEL_RELEASE_HOLD_WHEEL_MPS = 0.03
    FOUR_WHEEL_RELEASE_CMD_VX_MPS = 0.04
    FOUR_WHEEL_RELEASE_CMD_WZ_DPS = 1.5
    CRAB_KEYBOARD_MAX_ANGLE_DEG = 90.0
    CRAB_MOVING_MAX_ANGLE_DEG = 35.0
    FOUR_WHEEL_CRAWL_MPS = 0.08
    STEER_IDLE_HOLD_DEG = 3.0
    BODY_LINEAR_ACCEL_MPS2 = 1.2
    BODY_LINEAR_DECEL_MPS2 = 2.4
    BODY_YAW_ACCEL_DPS2 = 120.0
    BODY_YAW_DECEL_DPS2 = 240.0
    GAMEPAD_STEER_GAIN = 0.85
    GAMEPAD_DRIVE_GAIN = 0.75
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

    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.interface = args.interface
        self.channel = args.channel
        self.bitrate = args.bitrate
        self.period_s = args.period_ms / 1000.0
        self.device = args.device

        self.controller: FWMiniController | None = None
        self.connected = False
        self.latest: dict[str, Any] = {}
        self.last_feedback_ts = 0.0
        self.last_logged_feedback: dict[str, dict[str, Any]] = {}
        self.last_logged_command: dict[str, Any] | None = None
        self.last_command_log_ts = 0.0

        self.unlock_sequence: list[bool] = []
        self.unlock_request_active = False
        self.motion_unlock_armed = True
        self.last_unlock_retry_log_ts = 0.0
        self.unlock_confirmed_until = 0.0
        self.unlock_seen_state = False
        self.motion_unlocked_session = False

        self.last_crab_angle_deg = 0.0
        self.last_4t4d_angle_deg = 0.0
        now = time.monotonic()
        self.last_steer_cmd_angle_deg = {"4t4d": 0.0, "crab": 0.0}
        self.last_steer_cmd_ts = {"4t4d": now, "crab": now}
        self.last_body_cmd = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
        self.last_body_cmd_ts = now
        self.last_motion_active = False
        self.keyboard_crab_angle_mode = False
        self.keyboard_crab_angle_deg = 0.0
        self.pending_gamepad_gear: str | None = None

        self.gear = "park"
        self.speed_mode = args.speed_mode
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.low_beam = False
        self.send_enabled = True
        self.last_send_enabled = True
        self.status = "未连接"

        self.gamepad_js_fd: int | None = None
        self.gamepad_evdev = None
        self.gamepad_rumble = None
        self.gamepad_event_path: str | None = None
        self.gamepad_axes: dict[int, float] = {}
        self.gamepad_buttons: dict[int, int] = {}
        self.gamepad_dpad_y = 0
        self.gamepad_send_latched = True
        self.gamepad_rumble_active: tuple[int, int] | None = None
        self.gamepad_rumble_cleanup_at = 0.0
        self.gamepad_rumble_supported: bool | None = None
        self.next_gamepad_reopen_at = 0.0
        self.gamepad_link_lost = False

    def append_log(self, text: str) -> None:
        print(text, flush=True)

    def _normalize_gamepad_axis(self, raw: int) -> float:
        value = max(-1.0, min(1.0, raw / self.GAMEPAD_AXIS_MAX))
        if abs(value) < self.GAMEPAD_DEADZONE:
            return 0.0
        return value

    def _speed_limit(self, axis: str) -> float:
        return float(self.SPEED_LIMITS[self.speed_mode][axis])

    def _clamp_axis_to_speed_mode(self, axis: str, value: float) -> float:
        limit = self._speed_limit(axis)
        return max(-limit, min(limit, value))

    def _axis_allowed(self, axis: str) -> bool:
        if self.gear in {"park", "neutral"}:
            return False
        if self.gear == "4t4d":
            return axis in {"vx", "wz"}
        if self.gear == "crab":
            return axis in {"vx", "vy"}
        return False

    def _clamped_motion_values(self) -> tuple[float, float, float]:
        vx = self.vx if self._axis_allowed("vx") else 0.0
        vy = self.vy if self._axis_allowed("vy") else 0.0
        wz = self.wz if self._axis_allowed("wz") else 0.0
        return (
            round(self._clamp_axis_to_speed_mode("vx", vx), 3),
            round(self._clamp_axis_to_speed_mode("vy", vy), 3),
            round(self._clamp_axis_to_speed_mode("wz", wz), 3),
        )

    def _enforce_motion_constraints(self) -> None:
        self.vx, self.vy, self.wz = self._clamped_motion_values()

    def _current_steer_feedback_angle(self) -> float:
        return float(self.latest.get("steering_ctrl_fb", {}).get("wheel_angle_deg", 0.0))

    def _current_steer_feedback_speed(self) -> float:
        return float(self.latest.get("steering_ctrl_fb", {}).get("wheel_speed_mps", 0.0))

    def _current_body_feedback_speed(self) -> float:
        return float(self.latest.get("ctrl_fb", {}).get("vx_mps", 0.0))

    def _current_body_feedback_wz(self) -> float:
        return float(self.latest.get("ctrl_fb", {}).get("wz_dps", 0.0))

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

    def _sync_steer_command_state_to_feedback(self, gear: str) -> None:
        if gear in {"4t4d", "crab"}:
            self._hold_current_steer_angle(gear)

    def _reset_steer_command_state(self, *gears: str) -> None:
        now = time.monotonic()
        for gear in gears or ("4t4d", "crab"):
            self.last_steer_cmd_angle_deg[gear] = 0.0
            self.last_steer_cmd_ts[gear] = now

    def _reset_body_command_state(self) -> None:
        self.last_body_cmd = {"vx": 0.0, "vy": 0.0, "wz": 0.0}
        self.last_body_cmd_ts = time.monotonic()

    def _slew_axis(self, prev: float, target: float, accel: float, decel: float, dt: float) -> float:
        step = accel * dt if abs(target) > abs(prev) and prev * target >= 0.0 else decel * dt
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
        next_vx = self._slew_axis(self.last_body_cmd["vx"], vx, self.BODY_LINEAR_ACCEL_MPS2, self.BODY_LINEAR_DECEL_MPS2, dt)
        next_vy = self._slew_axis(self.last_body_cmd["vy"], vy, self.BODY_LINEAR_ACCEL_MPS2, self.BODY_LINEAR_DECEL_MPS2, dt)
        next_wz = self._slew_axis(self.last_body_cmd["wz"], wz, self.BODY_YAW_ACCEL_DPS2, self.BODY_YAW_DECEL_DPS2, dt)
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

    def _crab_motion_angle_limit(self, speed: float) -> float:
        vx_limit = max(self._speed_limit("vx"), 0.01)
        ratio = max(0.0, min(1.0, abs(speed) / vx_limit))
        return self.CRAB_KEYBOARD_MAX_ANGLE_DEG - (
            self.CRAB_KEYBOARD_MAX_ANGLE_DEG - self.CRAB_MOVING_MAX_ANGLE_DEG
        ) * ratio

    def _slew_limited_steer_angle(self, gear: str, target_angle: float, *, idle_hold: bool = False) -> float:
        now = time.monotonic()
        prev_angle = self.last_steer_cmd_angle_deg.get(gear, 0.0)
        prev_ts = self.last_steer_cmd_ts.get(gear, now)
        dt = max(0.02, min(now - prev_ts, 0.25))
        rate = self.CRAB_STEER_SLEW_DEG_PER_SEC if gear == "crab" else self.FOUR_WHEEL_STEER_SLEW_DEG_PER_SEC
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
        if abs(vx) < self.MIN_TURN_SPEED_MPS:
            if abs(wz) < 0.2:
                return SteeringCommand(gear, 0.0, 0.0)
            low_speed_limit = self.FOUR_WHEEL_MAX_ANGLE_DEG if abs(wz) >= 20.0 else self.FOUR_WHEEL_LOW_SPEED_MAX_ANGLE_DEG
            target_angle = max(-low_speed_limit, min(low_speed_limit, wz * self.FOUR_WHEEL_LOW_SPEED_WZ_GAIN))
            angle = self._slew_limited_steer_angle(gear, target_angle)
            self.last_4t4d_angle_deg = angle
            return SteeringCommand(gear, self.FOUR_WHEEL_CRAWL_MPS, angle)
        yaw_rate_rad_s = math.radians(wz)
        target_angle = math.degrees(math.atan2(self.TURN_WHEELBASE_M * yaw_rate_rad_s, abs(vx)))
        target_angle = max(-self.FOUR_WHEEL_MAX_ANGLE_DEG, min(self.FOUR_WHEEL_MAX_ANGLE_DEG, target_angle))
        if vx < 0:
            target_angle = -target_angle
        if abs(target_angle) < 0.3 and abs(wz) < 0.2:
            target_angle = 0.0
        angle = self._slew_limited_steer_angle(gear, target_angle)
        self.last_4t4d_angle_deg = angle
        return SteeringCommand(gear, vx if abs(vx) > 1e-6 else 0.0, angle)

    def _effective_turn_signal(self) -> str:
        if self.wz >= 5.0:
            return "left"
        if self.wz <= -5.0:
            return "right"
        return "off"

    def _effective_brake_light(self) -> bool:
        if self.gear == "park":
            return True
        return abs(self.vx) < 1e-6 and abs(self.vy) < 1e-6 and abs(self.wz) < 1e-6

    def _queue_unlock_sequence(self) -> None:
        sequence = [True, True, False, False]
        if not self.unlock_sequence:
            self.unlock_sequence = sequence.copy()
        else:
            self.unlock_sequence.extend(sequence)

    def _handle_send_disabled(self) -> None:
        if not self.connected or self.controller is None:
            return
        gear = self.gear
        if gear in {"4t4d", "crab"}:
            try:
                self.controller.send_body(BodyCommand(gear=gear, vx=0.0, vy=0.0, wz=0.0))
                self._maybe_log_command(gear, 0.0, 0.0, 0.0, False, False, None)
                self.append_log(f"{now_text()} 已停止持续发送，保持当前档位 {gear}")
            except Exception as exc:
                self.append_log(f"{now_text()} 停止持续发送失败: {exc}")
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self._reset_body_command_state()

    def _gamepad_fail_safe_stop(self, reason: str) -> None:
        gear = self.gear
        self.gamepad_send_latched = True
        self.send_enabled = True
        self.last_send_enabled = True
        self.gamepad_axes.clear()
        self.gamepad_buttons.clear()
        self.gamepad_dpad_y = 0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.keyboard_crab_angle_mode = False
        self.keyboard_crab_angle_deg = 0.0
        self.last_crab_angle_deg = 0.0
        self.last_4t4d_angle_deg = 0.0
        self._reset_body_command_state()
        self._reset_steer_command_state()
        steering = SteeringCommand(gear, 0.0, 0.0)
        if self.connected and self.controller is not None and gear in {"park", "neutral", "4t4d", "crab"}:
            try:
                self.controller.send_body(BodyCommand(gear=gear, vx=0.0, vy=0.0, wz=0.0))
                self.controller.send_steering(steering)
                self._maybe_log_command(gear, 0.0, 0.0, 0.0, False, False, steering)
            except Exception as exc:
                self.append_log(f"{now_text()} 手柄断链急停发送失败: {exc}")
        self.append_log(f"{now_text()} {reason}，已保持当前档位并清零速度，转向回正")
        self.status = f"手柄链路异常，保持 {gear} 档并清零速度"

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
        parts = [f"命令 gear={gear}", f"vx={payload['vx']:.2f}", f"vy={payload['vy']:.2f}", f"wz={payload['wz']:.1f}"]
        if waiting_unlock:
            parts.append("等待解锁")
        if unlock_now:
            parts.append("unlock=1")
        if steering is not None:
            parts.append(f"steer_speed={payload['steer_speed']:.2f}")
            parts.append(f"steer_angle={payload['steer_angle']:.1f}")
        self.append_log(f"{now_text()} {' '.join(parts)}")

    def _detect_gamepad_event_path(self, js_path: str) -> str | None:
        try:
            resolved_js = os.path.realpath(js_path)
            by_id_dir = "/dev/input/by-id"
            if os.path.isdir(by_id_dir):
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
        return None

    def _auto_detect_device(self) -> str:
        if Path("/dev/input/js0").exists():
            return "/dev/input/js0"
        try:
            from evdev import InputDevice, list_devices  # type: ignore

            for path in list_devices():
                dev = InputDevice(path)
                name = (dev.name or "").lower()
                if any(keyword in name for keyword in ("x-box", "xbox", "gamepad", "joystick", "pad")):
                    return path
        except Exception:
            pass
        return "/dev/input/js0"

    def _open_gamepad_rumble_fd(self) -> int | None:
        if self.gamepad_rumble_supported is False:
            return None
        event_path = self.gamepad_event_path
        if not event_path and self.device.startswith("/dev/input/js"):
            event_path = self._detect_gamepad_event_path(self.device)
            self.gamepad_event_path = event_path
        if not event_path:
            self.append_log(f"{now_text()} 手柄震动失败: 未找到对应 event 设备")
            self.gamepad_rumble_supported = False
            return None
        ff_caps_path = Path(f"/sys/class/input/{Path(event_path).name}/device/capabilities/ff")
        try:
            ff_caps = ff_caps_path.read_text(encoding="utf-8").strip()
            if ff_caps in {"", "0"}:
                self.append_log(f"{now_text()} 当前手柄设备不支持震动: {event_path}")
                self.gamepad_rumble_supported = False
                return None
        except OSError:
            pass
        try:
            try:
                return os.open(event_path, os.O_RDWR | os.O_NONBLOCK)
            except OSError:
                return os.open(event_path, os.O_WRONLY | os.O_NONBLOCK)
        except OSError as exc:
            self.append_log(f"{now_text()} 手柄震动失败: {type(exc).__name__}: {exc}")
            self.gamepad_rumble_supported = False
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
        self.gamepad_rumble_cleanup_at = 0.0

    def _clear_pending_gamepad_rumble(self) -> None:
        if self.gamepad_rumble_active is not None:
            fd, effect_id = self.gamepad_rumble_active
            self.gamepad_rumble_active = None
            self._erase_gamepad_rumble_effect(fd, effect_id)

    def _service_gamepad_rumble_cleanup(self) -> None:
        if self.gamepad_rumble_active is None:
            return
        if time.monotonic() < self.gamepad_rumble_cleanup_at:
            return
        fd, effect_id = self.gamepad_rumble_active
        self.gamepad_rumble_active = None
        self._erase_gamepad_rumble_effect(fd, effect_id)

    def _trigger_gamepad_rumble(self, strong: int, weak: int, duration_ms: int) -> None:
        self._clear_pending_gamepad_rumble()
        fd = self._open_gamepad_rumble_fd()
        if fd is None:
            return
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
            self.gamepad_rumble_cleanup_at = time.monotonic() + duration_ms / 1000.0 + 0.05
            self.gamepad_rumble_supported = True
        except Exception as exc:
            if isinstance(exc, OSError) and exc.errno == errno.ENOSYS:
                self.append_log(f"{now_text()} 当前手柄/驱动未实现震动功能")
                self.gamepad_rumble_supported = False
            else:
                self.append_log(f"{now_text()} 手柄震动失败: {type(exc).__name__}: {exc}")
            try:
                os.close(fd)
            except OSError:
                pass

    def _open_gamepad(self) -> None:
        path = self.device if self.device != "auto" else self._auto_detect_device()
        self.device = path
        self.gamepad_rumble_supported = None
        if path.startswith("/dev/input/event"):
            from evdev import InputDevice  # type: ignore

            self.gamepad_evdev = InputDevice(path)
            self.gamepad_event_path = path
            self.gamepad_rumble = None
            self.append_log(f"{now_text()} 手柄已连接 {path}")
            return

        self.gamepad_js_fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        event_path = self._detect_gamepad_event_path(path)
        self.gamepad_event_path = event_path
        self.gamepad_rumble = None
        self.append_log(f"{now_text()} 手柄已连接 {path}")

    def _close_gamepad(self) -> None:
        self._clear_pending_gamepad_rumble()
        if self.gamepad_js_fd is not None:
            try:
                os.close(self.gamepad_js_fd)
            except OSError:
                pass
            self.gamepad_js_fd = None
        if self.gamepad_evdev is not None:
            try:
                self.gamepad_evdev.close()
            except Exception:
                pass
            self.gamepad_evdev = None
        if self.gamepad_rumble is not None:
            try:
                self.gamepad_rumble.close()
            except Exception:
                pass
            self.gamepad_rumble = None

    def _schedule_gamepad_reopen(self, reason: str) -> None:
        self._close_gamepad()
        if not self.gamepad_link_lost:
            self.append_log(f"{now_text()} 手柄已断开")
            self._gamepad_fail_safe_stop(reason)
            self.gamepad_link_lost = True
        self.next_gamepad_reopen_at = time.monotonic() + 0.5

    def _maybe_reopen_gamepad(self) -> None:
        if self.gamepad_evdev is not None or self.gamepad_js_fd is not None:
            return
        if time.monotonic() < self.next_gamepad_reopen_at:
            return
        try:
            self._open_gamepad()
        except Exception:
            self.next_gamepad_reopen_at = time.monotonic() + 0.5
            return
        self.gamepad_link_lost = False
        self.next_gamepad_reopen_at = 0.0
        self.append_log(f"{now_text()} 手柄已重新连接")

    def _step_speed_mode(self, delta: int) -> None:
        modes = ["low", "medium", "high"]
        try:
            idx = modes.index(self.speed_mode)
        except ValueError:
            idx = 0
        next_idx = max(0, min(len(modes) - 1, idx + delta))
        if next_idx != idx:
            self.speed_mode = modes[next_idx]
            self.append_log(f"{now_text()} 速度档切换到 {self.speed_mode}")
            self._trigger_gamepad_rumble(0xF000, 0xD000, 320)

    def _handle_gamepad_button(self, number: int, pressed: int) -> None:
        self.gamepad_buttons[number] = pressed
        if not pressed:
            return
        if number == 0:
            self.gear = "4t4d"
            self.pending_gamepad_gear = "4t4d"
            self._trigger_gamepad_rumble(0xE000, 0xC000, 180)
        elif number == 1:
            self.gear = "crab"
            self.pending_gamepad_gear = "crab"
            self._trigger_gamepad_rumble(0xE000, 0xC000, 180)
        elif number == 2:
            self.gear = "park"
            self.pending_gamepad_gear = "park"
            self._trigger_gamepad_rumble(0xE000, 0xC000, 180)
        elif number == 3:
            self.gear = "neutral"
            self.pending_gamepad_gear = "neutral"
            self._trigger_gamepad_rumble(0xE000, 0xC000, 180)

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
        self.send_enabled = self.gamepad_send_latched
        if self.last_send_enabled and not self.send_enabled:
            self._handle_send_disabled()
        self.last_send_enabled = self.send_enabled

        if self.gear not in {"4t4d", "crab"}:
            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0
            return

        left_x = self.gamepad_axes.get(0, 0.0)
        right_y = self.gamepad_axes.get(4, 0.0)
        speed_limit = self._speed_limit("vx")
        vx = -right_y * speed_limit * self.GAMEPAD_DRIVE_GAIN
        self.vx = round(vx, 3)
        if self.gear == "4t4d":
            self.wz = round(self._clamp_axis_to_speed_mode("wz", -left_x * self._speed_limit("wz") * self.GAMEPAD_STEER_GAIN), 3)
            self.vy = 0.0
        elif self.gear == "crab":
            self.keyboard_crab_angle_mode = True
            if abs(vx) < self.CRAB_DEADBAND_MPS:
                self.keyboard_crab_angle_deg = max(
                    -self.CRAB_KEYBOARD_MAX_ANGLE_DEG,
                    min(self.CRAB_KEYBOARD_MAX_ANGLE_DEG, -left_x * self.CRAB_KEYBOARD_MAX_ANGLE_DEG),
                )
                self.vy = 0.0
            else:
                motion_limit = self._crab_motion_angle_limit(vx)
                if abs(self.last_crab_angle_deg) > motion_limit and abs(left_x) > 0.05:
                    self.keyboard_crab_angle_deg = self.last_crab_angle_deg
                else:
                    self.keyboard_crab_angle_deg = max(-motion_limit, min(motion_limit, -left_x * motion_limit))
                self.vy = 0.0
            self.wz = 0.0
        self._enforce_motion_constraints()

    def _poll_gamepad(self) -> None:
        self._service_gamepad_rumble_cleanup()
        self._maybe_reopen_gamepad()
        if self.device and not os.path.exists(self.device):
            self._schedule_gamepad_reopen("检测到手柄接收器断链")
            return
        if self.gamepad_evdev is not None:
            from evdev import ecodes  # type: ignore

            while True:
                try:
                    event = self.gamepad_evdev.read_one()
                except OSError as exc:
                    if exc.errno in {errno.ENODEV, errno.EIO, errno.ENOENT}:
                        self._schedule_gamepad_reopen("检测到手柄接收器断链")
                        return
                    break
                if event is None:
                    break
                if event.type == ecodes.EV_ABS:
                    if event.code == ecodes.ABS_X:
                        self._handle_gamepad_axis(0, self._normalize_gamepad_axis(int(event.value)))
                    elif event.code == ecodes.ABS_RY:
                        self._handle_gamepad_axis(4, self._normalize_gamepad_axis(int(event.value)))
                    elif event.code == ecodes.ABS_RZ:
                        self._handle_gamepad_axis(5, float(event.value) / 32767.0 if event.value > 255 else float(event.value) / 255.0 * 2.0 - 1.0)
                    elif event.code == ecodes.ABS_HAT0Y:
                        self._handle_gamepad_axis(7, float(event.value))
                elif event.type == ecodes.EV_KEY:
                    mapping = {
                        ecodes.BTN_A: 0,
                        ecodes.BTN_B: 1,
                        ecodes.BTN_X: 2,
                        ecodes.BTN_Y: 3,
                    }
                    if event.code in mapping:
                        self._handle_gamepad_button(mapping[event.code], int(event.value))
            self._apply_gamepad_motion()
            return

        if self.gamepad_js_fd is None:
            return
        while True:
            try:
                data = os.read(self.gamepad_js_fd, 8)
            except BlockingIOError:
                break
            except OSError as exc:
                if exc.errno in {errno.ENODEV, errno.EIO, errno.ENOENT}:
                    self._schedule_gamepad_reopen("检测到手柄接收器断链")
                    return
                break
            if len(data) < 8:
                break
            _ts, value, event_type, number = struct.unpack("IhBB", data)
            event_type &= ~0x80
            if event_type == 0x02:
                self._handle_gamepad_axis(number, self._normalize_gamepad_axis(value))
            elif event_type == 0x01:
                self._handle_gamepad_button(number, int(value))
        self._apply_gamepad_motion()

    def connect(self) -> None:
        self.controller = FWMiniController(self.interface, self.channel, self.bitrate)
        self.connected = True
        self.append_log(f"{now_text()} 已连接 {self.interface} / {self.channel}")
        self.status = "已连接，可开始控制"

    def disconnect(self) -> None:
        self._close_gamepad()
        if self.controller is not None:
            try:
                auto_park(self.controller, max(0.01, self.period_s))
            except Exception:
                pass
            try:
                self.controller.close()
            except Exception:
                pass
        self.controller = None
        self.connected = False

    def _poll_feedback(self) -> None:
        if not self.connected or self.controller is None:
            return
        msgs = self.controller.poll(limit=50)
        for msg in msgs:
            self.latest[msg["name"]] = msg["data"]
            self.last_feedback_ts = time.monotonic()
            if msg["name"] == "ctrl_fb":
                feedback_gear = str(msg["data"].get("gear", ""))
                if self.pending_gamepad_gear and feedback_gear == self.pending_gamepad_gear:
                    self.append_log(f"{now_text()} 模式切换已确认 {feedback_gear}")
                    self.pending_gamepad_gear = None
            if msg["name"] == "io_fb":
                unlock_ok = bool(msg["data"].get("unlock_ok", False))
                if unlock_ok and not self.unlock_seen_state:
                    self.append_log(f"{now_text()} 解锁确认已收到")
                self.unlock_seen_state = unlock_ok

    def _send_loop_once(self) -> None:
        if not self.connected or self.controller is None:
            return
        if not self.send_enabled:
            gear = self.gear
            body = BodyCommand(gear=gear, vx=0.0, vy=0.0, wz=0.0)
            steering: SteeringCommand | None = None
            if gear == "crab":
                hold_angle = self._current_steer_feedback_angle()
                if abs(hold_angle) < 0.2:
                    hold_angle = self.last_crab_angle_deg
                steering = SteeringCommand(gear, 0.0, hold_angle)
            try:
                if gear != "crab":
                    self.controller.send_body(body)
                if steering is not None:
                    self.controller.send_steering(steering)
                self._maybe_log_command(gear, 0.0, 0.0, 0.0, False, False, steering)
            except Exception as exc:
                self.append_log(f"{now_text()} 保持当前档位失败: {exc}")
            return
        raw_vx, raw_vy, raw_wz = self._clamped_motion_values()
        motion_active = self.gear not in {"park", "neutral"} and any(abs(v) > 1e-6 for v in (raw_vx, raw_vy, raw_wz))
        io_feedback = self.latest.get("io_fb", {})
        reported_unlock_ok = bool(io_feedback.get("unlock_ok", False))
        now = time.monotonic()
        if reported_unlock_ok:
            self.unlock_confirmed_until = now + 2.0
            self.motion_unlocked_session = True
            self.unlock_request_active = False
        effective_unlock_ok = self.motion_unlocked_session or reported_unlock_ok or now < self.unlock_confirmed_until
        waiting_unlock = motion_active and not effective_unlock_ok
        if motion_active and self.motion_unlock_armed:
            self.unlock_request_active = True
            self._queue_unlock_sequence()
            self.motion_unlock_armed = False
            self.append_log(f"{now_text()} 检测到运动指令，自动发送一次解锁序列")
        elif self.unlock_request_active and not effective_unlock_ok and not self.unlock_sequence:
            self._queue_unlock_sequence()
        elif not motion_active:
            self.motion_unlock_armed = True

        steering: SteeringCommand | None = None
        if self.gear == "4t4d" and not motion_active:
            self._reset_body_command_state()
            body_vx, body_vy, body_wz = (0.0, 0.0, 0.0)
        elif self.gear == "crab":
            self._reset_body_command_state()
            body_vx, body_vy, body_wz = (0.0, 0.0, 0.0)
            steering = self._build_steering_command(self.gear, raw_vx, raw_vy, 0.0)
        else:
            if self.gear == "4t4d":
                self.last_body_cmd = {"vx": raw_vx, "vy": raw_vy, "wz": raw_wz}
                self.last_body_cmd_ts = time.monotonic()
                body_vx, body_vy, body_wz = raw_vx, raw_vy, raw_wz
            else:
                body_vx, body_vy, body_wz = self._slew_limited_body_command(raw_vx, raw_vy, raw_wz)

        body = BodyCommand(gear=self.gear, vx=body_vx, vy=body_vy, wz=body_wz)
        if self.gear == "4t4d":
            steering = None
        elif self.gear != "crab":
            steering = self._build_steering_command(self.gear, body_vx, body_vy, body_wz)

        if self.gear != "crab":
            self.controller.send_body(body)
        if steering is not None:
            self.controller.send_steering(steering)

        turn_signal = self._effective_turn_signal()
        brake_light = self._effective_brake_light()
        unlock_now = self.unlock_sequence.pop(0) if self.unlock_sequence else False
        if self.send_enabled and self.gear in {"4t4d", "crab"}:
            unlock_now = True
        self._maybe_log_command(self.gear, body_vx, body_vy, body_wz, waiting_unlock, unlock_now, steering)

        io_cmd = IOCommand(
            light_mode="free" if (self.low_beam or brake_light or turn_signal != "off") else "auto",
            unlock=unlock_now,
            low_beam=self.low_beam,
            turn=turn_signal,
            brake=brake_light,
        )
        force_io_send = unlock_now or bool(self.unlock_sequence)
        if io_cmd.active() or force_io_send:
            self.controller.send_io(io_cmd)
        self.last_motion_active = motion_active

    def run(self) -> int:
        self.connect()
        self._open_gamepad()
        self.append_log(f"{now_text()} 无界面手柄控制已启动")
        self.append_log("A=4t4d B=crab X=park Y=neutral RT=使能发送 右摇杆前后=前进后退 左摇杆左右=转向/横移")
        next_send_at = time.monotonic()
        try:
            while True:
                self._poll_gamepad()
                self._poll_feedback()
                now = time.monotonic()
                if now >= next_send_at:
                    self._send_loop_once()
                    next_send_at += self.period_s
                time.sleep(0.005)
        except KeyboardInterrupt:
            return 0
        finally:
            self.disconnect()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="FW-mini headless gamepad runner using the original GUI control logic")
    parser.add_argument("--interface", default=default_can_interface())
    parser.add_argument("--channel", default=default_can_channel(default_can_interface()))
    parser.add_argument("--bitrate", type=int, default=500000)
    parser.add_argument("--device", default="auto")
    parser.add_argument("--period-ms", type=int, default=20)
    parser.add_argument("--speed-mode", choices=["low", "medium", "high"], default="low")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    runner = HeadlessGamepadRunner(args)
    return runner.run()


if __name__ == "__main__":
    raise SystemExit(main())
