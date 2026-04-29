# FW-mini OrangePi 无窗口使用说明

这个目录里的桌面 GUI 不适合无窗口 OrangePi。  
在 Pi 上建议直接使用新的命令行入口：

```bash
cd /root/ugv/control
python3 headless_control.py --help
```

## 1. 启用 CAN

先把 `can0` 拉起：

```bash
sudo python3 headless_control.py setup-can
```

默认参数：

- interface: `socketcan`
- channel: `can0`
- bitrate: `500000`

如果你的网卡名不是 `can0`，可以改成：

```bash
sudo python3 headless_control.py --channel can1 setup-can
```

## 2. 终端遥控底盘

```bash
python3 headless_control.py gamepad
```

默认会自动探测手柄设备；如果系统没有 `js0`、只有 `event` 设备，也会自动读取。

手柄说明：

- `A`: 4t4d
- `B`: crab
- `X`: park
- `Y`: neutral
- `右扳机 RT`: 允许发送运动指令
- `左摇杆 X`: 转向或侧移
- `右摇杆 Y`: 前后速度
- `十字键上下`: 切换低/中/高速
- `Ctrl+C`: 退出

退出时程序会自动发送一小段 `park` 命令。

## 3. 查看反馈

监听全部反馈：

```bash
python3 headless_control.py listen
```

查看整理后的状态摘要：

```bash
python3 headless_control.py status
```

只看某些反馈：

```bash
python3 headless_control.py listen --only io_fb bms_fb error_fb
```

## 4. 依赖

安装 Python 依赖：

```bash
python3 -m pip install -r requirements.txt
```

主要依赖是：

- `python-can`

## 说明

- 适合 OrangePi / Ubuntu Server / SSH 终端使用
- 不依赖 Tk 桌面窗口
- 底层仍然复用原来的 `fw_mini_controller.py` 和 `fw_mini_status_reader.py`
