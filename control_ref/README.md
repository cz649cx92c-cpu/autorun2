# FW-mini wired CAN controller

This folder now contains a Python CAN controller built from the protocol in the PDF manual.

## Protocol used

- CAN2.0B
- 500 Kbps
- 29-bit extended identifiers
- Intel little-endian bit layout
- Control frame period: 10-50 ms
- Checksum: `Byte0 XOR Byte1 XOR Byte2 XOR Byte3 XOR Byte4 XOR Byte5 XOR Byte6`

## Important

- If the remote is connected, it has priority. Set `SWA` to command mode or power the remote off.
- CAN pins are on the top panel: `CAN-H`, `CAN-L`.
- The script sends a short park command on exit.

## Install

```bash
python3 -m pip install -r requirements.txt
```

Ubuntu with `socketcan` usually also needs the CAN device up first:

```bash
sudo ip link set can0 up type can bitrate 500000
```

## Self-test

```bash
python3 ./fw_mini_controller.py self-test
```

Read status only, no write:

```bash
python3 ./fw_mini_status_reader.py
```

Open the desktop status window:

```bash
python3 ./fw_mini_status_gui.py
```

Open the desktop control panel:

```bash
python3 ./fw_mini_control_gui.py
```

## Control on Ubuntu

Read-only status and active control can now use Linux defaults directly:

```bash
python3 ./fw_mini_controller.py listen
python3 ./fw_mini_controller.py teleop
```

Linux keyboard teleop keys:

- `1`: park
- `2`: neutral
- `3`: 4t4d
- `4`: crab
- `w/s`: X speed
- `q/e`: Y speed
- `a/d`: yaw rate
- `x`: stop
- `u`: unlock pulse
- `h`: low beam
- `j/k/l`: left / right / off
- `b`: brake light
- `Esc` or `Ctrl+C`: quit

The controller sends a short park command on exit.

## Control GUI

`fw_mini_control_gui.py` is the Ubuntu-friendly control panel.

Features:

- connect/disconnect CAN
- gear selection: `park / neutral / 4t4d / crab`
- continuous control sending with adjustable period
- live sliders for `vx / vy / wz`
- light / brake / turn signal control
- unlock pulse button
- quick action buttons for forward/back/left/right/turn
- right-side feedback panel showing motion, battery, I/O, and error status
- keyboard control inside the GUI: `1/2/3/4/W/S/Q/E/A/D/X/U/H/J/K/L/B`

Recommended usage:

```bash
sudo ip link set can0 up type can bitrate 500000
python3 ./fw_mini_control_gui.py
```

Platform defaults:

- Windows: `pcan / PCAN_USBBUS1`
- Ubuntu/Linux: `socketcan / can0` if available, otherwise the first `can*` / `vcan*` device found

## Examples

Listen to feedback:

```bash
python3 ./fw_mini_controller.py listen --interface socketcan --channel can0
```

Drive forward for 2 seconds in 4T4D:

```bash
python3 ./fw_mini_controller.py body --interface socketcan --channel can0 --gear 4t4d --vx 0.30 --duration 2
```

Crab move:

```bash
python3 ./fw_mini_controller.py body --interface socketcan --channel can0 --gear crab --vy 0.20 --duration 1.5
```

Safety unlock:

```bash
python3 ./fw_mini_controller.py io --interface socketcan --channel can0 --unlock --duration 0.3
```

Windows keyboard teleop:

```bash
python3 ./fw_mini_controller.py teleop
```

## Keyboard

- `1`: park
- `2`: neutral
- `3`: 4T4D
- `4`: crab
- `w/s`: adjust X speed
- `a/d`: adjust yaw rate
- `q/e`: adjust Y speed
- `x`: stop motion
- `u`: safety unlock pulse
- `h`: low beam
- `j/k/l`: left, right, off
- `b`: brake light
- `Esc`: quit

## Notes

- `steering_ctrl_cmd` is implemented separately because the manual lists a different gear code set for that frame.
- Feedback decoding covers the tables from pages 21-35.
- `fw_mini_status_gui.py` and `fw_mini_status_reader.py` are read-only tools. They do not send control frames.
- `fw_mini_status_gui.py` now falls back to a Linux-friendly ttk theme on Ubuntu instead of requiring the Windows `vista` theme.
- `fw_mini_controller.py teleop` now works on Ubuntu terminals too, not only on Windows.
