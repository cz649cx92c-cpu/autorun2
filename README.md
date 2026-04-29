# autorun2

Project path: `/root/ugv/autorun2`

This project now uses:

- `/root/ugv/control` for chassis CAN control
- `/root/catkin_ws` for Odin SLAM mapping and relocalization

The current scope is focused on:

- mapping
- taught-path recording
- taught-path replay

## Runtime Data

- missions: `/root/ugv/autorun2/missions`
- logs: `/root/ugv/autorun2/logs`
- generated map output: `/root/ugv/autorun2/maps`

## Start the GUI

```bash
cd /root/ugv/autorun2
./run_gui.sh
```

The GUI contains:

- `Mapping`
- `Path Recording`
- `Path Replay`
- `Vehicle Status`

## Start the CLI

```bash
cd /root/ugv/autorun2
./run_cli.sh --help
```

## Mapping

```bash
./run_cli.sh map --map-name lab_map
```

This starts Odin SLAM mode from `/root/catkin_ws/src/odin_ros_driver`.

When you stop the task, `autorun2` requests the driver to save the current map.

The expected saved map path is:

```text
/root/ugv/autorun2/maps/lab_map/lab_map.bin
```

## Record a Path

```bash
./run_cli.sh record \
  --db /root/ugv/autorun2/maps/lab_map/lab_map.bin \
  --mission-name patrol_a
```

Flow:

1. load the selected Odin map
2. wait for relocalization to become stable
3. drive manually
4. record the path into `missions/`

Outputs:

- `missions/patrol_a.json`
- `missions/patrol_a.csv`

## Replay a Path

```bash
./run_cli.sh replay \
  --db /root/ugv/autorun2/maps/lab_map/lab_map.bin \
  --mission /root/ugv/autorun2/missions/patrol_a.json
```

Flow:

1. load the selected Odin map
2. wait for relocalization to become stable
3. drive to the recorded start point
4. replay the taught path
5. auto-park at the end

## Notes

- Mapping and relocalization are driven directly from `/root/catkin_ws/src/odin_ros_driver`
- Map files are Odin `.bin` files
