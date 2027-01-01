# Room-scale self-driving car in Isaac Sim

A small self-driving robot car, developed in NVIDIA Isaac Sim and ROS 2 before any hardware is bought. It starts in one room, moves to a whole house, and is built only if both simulations go well.

See [implementation.md](implementation.md) for the plan, decisions and current status.

## Requirements

- Linux with an NVIDIA RTX GPU and a recent driver
- Docker with Compose and the NVIDIA Container Toolkit
- About 40 GB of free disk for the container images

Developed on EndeavourOS with an 8 GB RTX 4060 Laptop GPU and 16 GB of RAM, which is below NVIDIA's minimum for Isaac Sim.

## License notice

`docker/compose.yaml` sets `ACCEPT_EULA=Y`. Running the Isaac Sim container through it **accepts NVIDIA's Isaac Sim license**. Read the license before you run it.

## Getting started

```bash
docker pull nvcr.io/nvidia/isaac-sim:6.2.0
scripts/dc build ros

scripts/sim      # terminal 1: simulator, headless
scripts/rviz     # terminal 2: lidar and camera view (X11 or XWayland)
scripts/teleop   # terminal 3: keyboard driving
```

`scripts/sim --scene myroom` loads the model of the real room ([sim/myroom.py](sim/myroom.py)) instead of the box test room.

`scripts/reset` returns the robot to its start, and `scripts/stop` stops the simulator, RViz, odometry and mapping. `scripts/phase0` runs the benchmark and writes logs to `results/`.

## Mapping

```bash
scripts/sim         # terminal 1
scripts/odom        # terminal 2: position estimate from encoders and gyro
scripts/map         # terminal 3: slam_toolbox
scripts/rviz map    # terminal 4: watch the map
scripts/teleop      # terminal 5: drive slowly and avoid bumping into things
scripts/savemap     # when the map looks right: writes maps/room.png and maps/room.yaml
```

If you restart the simulator or use `scripts/reset`, restart `scripts/odom` and `scripts/map` too.

## Driving by itself

```bash
scripts/sim --scene myroom   # terminal 1
scripts/nav                  # terminal 2: odometry, turning controller and Nav2 on maps/myroom
scripts/rviz nav             # terminal 3: choose "2D Goal Pose", then click and drag on the map
```

`scripts/nav` assumes the car is where mapping started (`scripts/reset` puts it there). Do not run `scripts/odom`, `scripts/turn` or `scripts/map` alongside it.

## Mapping by itself

```bash
scripts/sim 180 --scene office   # terminal 1: minutes, so a large area has time
scripts/explore office_auto      # terminal 2: drives to unexplored edges, saves maps/office_auto
scripts/rviz nav                 # terminal 3: watch
```

The simulator is closed when exploring finishes (`scripts/explore NAME keep` leaves it open). Obstacles lower than the lidar (19 cm) are not seen and can trap the car.

## Tests

```bash
pytest
```

Needs `pytest`, `numpy` and Pillow on your machine (Arch: `sudo pacman -S python-pytest`); no ROS or simulator.

## Layout

| Path | Contents |
|---|---|
| `docker/` | Compose file, ROS 2 image, DDS and RViz settings |
| `sim/` | Isaac Sim scripts and the car model |
| `ros/roomcar/nodes/` | ROS 2 nodes that will also run on the real car |
| `ros/roomcar/core/` | Their maths and logic, with no ROS imports |
| `ros/launch/`, `ros/config/` | Launch file and Nav2 / mapping settings |
| `tests/` | Tests for `ros/roomcar/core/` |
| `maps/` | Saved maps |
| `scripts/` | Commands for running the project |

`pyrightconfig.json` points editors at a local `.isaac-stubs/` folder of Isaac Sim's Python sources, used only for code navigation. That folder is not part of the repository.
