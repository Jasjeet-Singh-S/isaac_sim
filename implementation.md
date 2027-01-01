# Implementation plan: room-scale self-driving car

A small self-driving robot car, tested in NVIDIA Isaac Sim before any hardware is bought. It starts in one room (182 x 160 in, about 15 x 13 ft), moves to a whole house (about 1,000 sq ft, no stairs), and is built only if both simulations go well.

Two goals: a car that drives reliably, and learning Isaac Sim, Omniverse and reinforcement learning (RL).

## Phases

| Phase | Work | Move on when | Status |
|---|---|---|---|
| 0. Feasibility | Add swap, install, run a sample robot with lidar, one camera and the ROS 2 bridge | Stable for 30 min, usable frame rate, memory to spare | Done |
| 1. Parts and robot model | Pick parts, then build the robot description (URDF to USD) with real dimensions, mass and sensor specs | Teleoperation and sensor topics work | Done; sensor realism still to refine |
| 2. Room | Measure and model walls and furniture with simple collision shapes | The map matches the room | Real room modelled (`--scene myroom`), not yet checked against measured heights or mapped |
| 3. Room driving | Mapping, localization, goal navigation, then moved chairs, clutter and sensor noise | e.g. at least 90% of 50 goals reached, no hard collisions | Mapping and goal navigation work in the simulated real room; not yet scored |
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

Jetson Orin Nano Super, RPLIDAR C1, SSD, a low-cost camera, three low distance sensors (VL53L5CX type), microcontroller, motor driver, IMU, differential-drive chassis and battery. Rough budget: ₹40,000 to 60,000. Prices and stock need rechecking before purchase, as does Isaac ROS support on the Orin Nano.

## Notes for Phase 1

Chassis chosen for the model: **Waveshare UGV02** (6 wheels, 4 driven, ESP32, IMU). Listed on Amazon.in by Robocraze at ₹22,141 (seen 2026-12-27); stock at other Indian sellers was poor, so confirm availability before Phase 5.

| Property | Value | Source |
|---|---|---|
| Length x width | 252 x about 230 mm | [drawing](https://files.waveshare.com/upload/a/a0/UGV02_PDF.zip), [product page](https://www.waveshare.com/ugv02.htm) |
| Top of rails / ground clearance | 94 mm / 25 mm | drawing |
| Wheel diameter / tyre width | 80 mm / 42 mm | product page |
| Track (left to right wheel centres) | about 175 mm | measured off the drawing |
| Wheelbase (front to rear axle) | about 171 mm, middle axle halfway | measured off the drawing |
| Motors | 4 x JGB37-520, 12 V, 1:30, 333 RPM no load, 3.5 kg.cm rated | [wiki](https://www.waveshare.com/wiki/UGV02) |
| Commanded speed | up to 0.5 m/s per the wiki (product page says 1.3) | wiki |
| Encoders | read on the front motors only; pulses per turn not published | wiki |
| Weight without added parts | 2 kg (one seller says 3.4 kg) | product page |
| Battery | 3 x 18650 (3S, about 9 to 12.6 V), cells not included | wiki |

Still to confirm before buying: how to power the Jetson from the chassis battery, and the real weight.

### Car model status

`sim/ugv02.py` holds the model (dimensions, masses, motor limits, sensor positions) and replaces the JetBot.

- Working: loads and sits level, drives forward and back, clean lidar (no hits on the car), camera.
- Turning: the tyres skid, so a direct command under-delivers (0.2 rad/s gives about 0.01, 0.5 gives 0.32, 1.0 gives 0.92). `ros/roomcar/nodes/turn_control.py` corrects this with gyro feedback (`scripts/turn`; maths in `ros/roomcar/core/turn_math.py`) and brought all of these within 0.01 of the command in the simulator. Re-measure and re-tune on the real car.
- Odometry: the simulator publishes front encoder angles, gyro (with assumed bias and noise) and the true pose for scoring. `ros/roomcar/nodes/odometry.py` turns them into `/odom` and TF; its maths is in `ros/roomcar/core/odom_math.py`. A test solution ended 9 cm and 6 degrees off after about 30 s of driving.
- To do: match lidar rate and noise to the C1, choose the camera and set its field of view, then score navigation over many goals.
- Exploring: `ros/roomcar/nodes/explore.py` mapped the simulated room by itself and most of the sample office. In the office a chair base below the lidar trapped the car and the position estimate was lost. Backing out when stuck is added but **not yet verified**.
- Low distance sensors: simulated (`sim/ugv02.py`, ray casts) and fed to Nav2 through `ros/roomcar/nodes/low_obstacles.py`. A 3 cm bar was avoided in every test run. The sensor noise is a guess, so expect worse from real sensors. Not yet tried in the office.
- Navigation: Nav2 (settings in `ros/config/nav2.yaml`) reached 11 of 12 test goals over two runs in the simulated room; the miss timed out 15 cm short. The car sometimes hunts around near a goal.
- Mapping: `slam_toolbox` (settings in `ros/config/slam.yaml`) ended three scripted laps of the simulated room 2 cm and 0.6 degrees off, where odometry alone was 71 cm and 36 degrees off. A drive that scraped furniture gave doubled walls.

- Mount the lidar above every other part of the car. On the JetBot model its view is blocked by the body at two narrow angles behind.
- Check the simulated lidar's range and noise against the RPLIDAR C1 datasheet.

## Phase 0 results

Test scene: a box model of the room, NVIDIA's JetBot, an example 2D lidar and a 640x360 camera.

| Check | Result |
|---|---|
| Frame rate | about 58 to 64 FPS average |
| Simulation speed | about real time |
| Peak GPU memory | about 1.9 GB |
| Swap use | peaked at 6.7 GB during the first startup |
| Longest benchmark | about 9 minutes, stable |
| Driving | keyboard control works, walls stop the robot |

Checklist:

- [x] Fix the fragmented lidar scan. The example lidar ignored everything closer than 1 m; the scan now matches the room geometry to within a few mm, down to at least 0.24 m.
- [x] Complete a 30-minute run, or decide the shorter run is enough. Shorter runs accepted.
- [x] Test larger scenes early, since GPU memory is the main risk for Phase 4 (3-minute runs, below).

| Scene | Average FPS | Peak GPU memory | Lowest free RAM |
|---|---|---|---|
| Single room (boxes) | 57 | 2.1 GB | 4.3 GB |
| House (boxes, made-up layout) | 57 | 2.1 GB | 4.6 GB |
| NVIDIA sample office (detailed) | 53 | 4.1 GB | 2.5 GB |

Scene detail costs far more than floor area. The office's first load took about 15 minutes.

The home is being renovated, so the larger target may be an office instead of the house.

## Running it

| Command | What it does |
|---|---|
| `scripts/sim [minutes] [--scene room\|myroom\|house\|office]` | Start the simulator (default 60 minutes, room) |
| `python3 sim/plan_view.py` | Draw the real room from above to `results/myroom_plan.png` |
| `scripts/rviz [map\|nav]` | View lidar and camera, the map being built, or click goals |
| `scripts/odom` | Run the odometry node |
| `scripts/map` | Build a map with `slam_toolbox` |
| `scripts/nav [map]` | Drive by itself on a saved map (odometry, turning controller and Nav2) |
| `scripts/explore [name] [keep]` | Map an area by itself, then close the simulator (`keep` leaves it open) |
| `scripts/score [goals] [label]` | Score navigation over many goals (needs `scripts/sim --scene myroom` and `scripts/nav`) |
| `scripts/turn` | Run the turning controller (drive with `scripts/teleop turn`) |
| `scripts/savemap [name]` | Save the map to `maps/` |
| `scripts/teleop` | Drive with the keyboard (`i` forward, `o` fast, `,` reverse, `j`/`l` turn, `k` stop) |
| `scripts/reset` | Put the robot back at the start |
| `scripts/stop` | Stop the simulator, RViz, odometry, mapping, turning controller and navigation |
| `scripts/phase0 [--minutes N]` | Run the benchmark and log to `results/` |

Running the Isaac Sim container sets `ACCEPT_EULA=Y`, which accepts NVIDIA's Isaac Sim license.
