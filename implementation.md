# Implementation plan: room-scale self-driving car

A small self-driving robot car, tested in NVIDIA Isaac Sim before any hardware is bought. It starts in one 12 x 12 ft room, moves to a whole house (about 1,000 sq ft, no stairs), and is built only if both simulations go well.

Two goals: a car that drives reliably, and learning Isaac Sim, Omniverse and reinforcement learning (RL).

## Phases

| Phase | Work | Move on when | Status |
|---|---|---|---|
| 0. Feasibility | Add swap, install, run a sample robot with lidar, one camera and the ROS 2 bridge | Stable for 30 min, usable frame rate, memory to spare | In progress |
| 1. Parts and robot model | Pick parts, then build the robot description (URDF to USD) with real dimensions, mass and sensor specs | Teleoperation and sensor topics work | Not started |
| 2. Room | Measure and model walls and furniture with simple collision shapes | The map matches the room | Not started |
| 3. Room driving | Mapping, localization, goal navigation, then moved chairs, clutter and sensor noise | e.g. at least 90% of 50 goals reached, no hard collisions | Not started |
| 4. House | Add rooms one at a time, with doorways and thresholds | Same bar across rooms | Not started |
| 5. Build | Buy parts, bring up motors and sensors, calibrate, tune on the real floor | Same test on the real car | Not started |

## Approach

- **Driving:** `slam_toolbox` for mapping and Nav2 for navigation first.
- **RL (after Nav2 works):** train a policy on lidar distances only, with Isaac Lab, then compare it with Nav2 on the same test course. Camera-based RL is unlikely to fit in 8 GB of GPU memory.
- **ROS 2** is the robot's software layer, used alongside Isaac Sim, so the same code can later run on the real car.

## Development setup

| Item | Choice |
|---|---|
| Machine | i7-13700H, RTX 4060 Laptop (8 GB), 16 GB RAM, EndeavourOS |
| Simulator | Isaac Sim 6.2.0 container, run headless |
| Robot software | ROS 2 Jazzy container with Nav2, `slam_toolbox` and RViz |
| Swap | 16 GB swap file |

This machine is below NVIDIA's minimum for Isaac Sim (16 GB GPU memory, 32 GB RAM). A RAM upgrade and dual boot are ruled out for now.

## Hardware (target build, bought in Phase 5)

Jetson Orin Nano Super, RPLIDAR C1, SSD, a low-cost camera, microcontroller, motor driver, IMU, differential-drive chassis and battery. Rough budget: ₹40,000 to 60,000. Prices and stock need rechecking before purchase, as does Isaac ROS support on the Orin Nano.

## Notes for Phase 1

- Mount the lidar above every other part of the car. On the JetBot model its view is blocked by the body at two narrow angles behind.
- Check the simulated lidar's range and noise against the RPLIDAR C1 datasheet.

## Phase 0 so far

Test scene: a box model of the room, NVIDIA's JetBot, an example 2D lidar and a 640x360 camera.

| Check | Result |
|---|---|
| Frame rate | about 58 to 64 FPS average |
| Simulation speed | about real time |
| Peak GPU memory | about 1.9 GB |
| Swap use | peaked at 6.7 GB during the first startup |
| Longest benchmark | about 9 minutes, stable |
| Driving | keyboard control works, walls stop the robot |

Remaining:

- [x] Fix the fragmented lidar scan. The example lidar ignored everything closer than 1 m; the scan now matches the room geometry to within a few mm, down to at least 0.24 m.
- [ ] Complete a 30-minute run, or decide the shorter run is enough.
- [ ] Test a house-sized scene early, since GPU memory is the main risk for Phase 4.

## Running it

| Command | What it does |
|---|---|
| `scripts/sim [minutes]` | Start the simulator (default 60) |
| `scripts/rviz` | View lidar and camera |
| `scripts/teleop` | Drive with the keyboard (`i` forward, `,` reverse, `j`/`l` turn, `k` stop) |
| `scripts/reset` | Put the robot back at the start |
| `scripts/stop` | Stop the simulator and RViz |
| `scripts/phase0 [--minutes N]` | Run the benchmark and log to `results/` |

Running the Isaac Sim container sets `ACCEPT_EULA=Y`, which accepts NVIDIA's Isaac Sim license.
