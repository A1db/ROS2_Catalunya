<div align="center">

# 🏎️ CATALUNYA F1 — REACTIVE AUTONOMOUS RACING CONTROLLER

### Follow-the-Gap, swept-path safety, adaptive learning, and lap telemetry

![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-numerical-013243?logo=numpy&logoColor=white)
![RViz2](https://img.shields.io/badge/RViz2-visualization-orange)
![F1TENTH](https://img.shields.io/badge/F1TENTH-simulator-red)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)

**Course project:** Autonomous Vehicles (AV) · **Simulator:** F1TENTH Gym / ROS 2 · **Track:** Catalunya

</div>

---

## 📑 Table of Contents

1. [I. Project Overview and Objectives](#i-project-overview-and-objectives)
2. [II. Catalunya Circuit and Map](#ii-catalunya-circuit-and-map)
3. [III. ROS 2 System Architecture](#iii-ros-2-system-architecture)
4. [IV. Control Algorithm](#iv-control-algorithm)
5. [V. Lap and Run Telemetry](#v-lap-and-run-telemetry)
6. [VI. Repository Structure](#vi-repository-structure)
7. [VII. Parameters and Tuning](#vii-parameters-and-tuning)
8. [VIII. Installation and Execution](#viii-installation-and-execution)
9. [IX. Test Results and Evidence](#ix-test-results-and-evidence)

---

## I. Project Overview and Objectives

This project drives a simulated 1:10-scale Ackermann car around the Catalunya circuit using a reactive Follow-the-Gap (FTG) controller. The controller reads the current 2D LiDAR scan, proposes a steering direction, evaluates candidate paths for clearance, and selects a safe speed.

The standard driving configuration does not use a map or odometry heading to steer: `use_odom_heading` defaults to `false`. Wheel speed is used for the vehicle model and path-length-based trouble-spot memory. Odometry supplies pose and speed telemetry, checks lap crossings, and supports returning the vehicle to its configured start pose after a collision. The centerline CSV is used only to draw the road surface in RViz.

This is therefore reactive control with limited run memory, not a global map-based planner. `learn` mode tunes a speed-aggression factor, and `track_memory.json` stores local lane and speed adjustments for previously encountered trouble spots.

### Objectives

| Objective | How this project addresses it |
|---|---|
| Reactive driving | LiDAR gap selection plus swept-path clearance evaluation |
| Safe speed selection | Distance profile, obstacle braking, lateral acceleration and clearance constraints |
| Lap counting and timing | Direction-aware start/finish gate and ROS clock |
| Collision handling | Count the event, update learning/memory, and reset to the start pose |
| Run evidence | Per-lap CSV, terminal summary, HUD, and speed-colored RViz trail |
| Clean 10-lap attempt | Available in `race` and `fixed` modes; must be demonstrated by a complete run |

The controller is designed to prioritize clean laps before raising speed. A short smoke test is not evidence that the full 10-lap challenge has been passed; see [Section IX](#ix-test-results-and-evidence).

---

## II. Catalunya Circuit and Map

The bridge is configured for the `Catalunya_obstacles` map. Its map image is 2000 × 2000 cells at 0.06016 m/cell. The start pose in the current `sim.yaml` is `(x, y, yaw) = (0.0 m, 0.0 m, -2.14363 rad)`.

The supplied [centerline CSV](./catalunya_ftg/Catalunya_centerline.csv) contains 931 samples. Summing consecutive centerline segments, including the closing segment, gives an approximate polyline length of **416.8 m**. This is a geometric estimate from the CSV, not a measured lap distance from the vehicle. The CSV also contains left/right track-width values used to draw the surface.

![Catalunya obstacles map](./src/f1tenth_gym_ros/maps/Catalunya_obstacles.png)

### Track-related design considerations

| Situation | Perception/control consideration |
|---|---|
| Long straight | Prefer a forward free-space direction while preserving stopping distance |
| Sweeper | Keep a smooth target and account for path curvature in the lateral-speed limit |
| Tight turn | Evaluate candidate arcs and brake for clearance along the selected arc |
| Narrow passage into a turn | Widen obstacles, retain body clearance, and avoid committing to an unsafe arc |

The controller also keeps limited path-length-indexed trouble-spot memory. A collision can shift the preferred lane before the affected section and lower local speed. This memory complements LiDAR; it is not a map or a planned racing line.

---

## III. ROS 2 System Architecture

### Node and topic flow

```mermaid
flowchart LR
    SIM[F1TENTH Gym bridge] -- "/scan · LaserScan" --> FTG[follow_the_gap]
    SIM -- "/ego_racecar/odom · Odometry" --> FTG
    FTG -- "/drive · AckermannDriveStamped" --> SIM
    FTG -- "/initialpose · PoseWithCovarianceStamped" --> SIM
    FTG -- "/start_finish_line · Marker" --> RVIZ[RViz2]
    FTG -- "/track_surface · Marker" --> RVIZ
    FTG -- "/car_trail · Marker" --> RVIZ
    FTG -- "/race_hud · Image" --> RVIZ
    FTG -- "/race_hud_text · Marker (fallback)" --> RVIZ
    MAP[Nav2 map_server] -- "/map · OccupancyGrid" --> RVIZ
```

The bridge is launched from the `f1tenth_gym_ros` package. The launch file also starts the map server and robot-state publisher, and starts RViz by default.

### Interfaces

| Direction | Topic | Message | Purpose |
|---|---|---|---|
| Subscribe | `/scan` | `sensor_msgs/LaserScan` | Driving perception |
| Subscribe | `/ego_racecar/odom` | `nav_msgs/Odometry` | Pose, lap gate, speed telemetry and reset readiness |
| Publish | `/drive` | `ackermann_msgs/AckermannDriveStamped` | Steering and speed commands |
| Publish | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | Teleport/reset to the configured start pose |
| Publish | `/start_finish_line` | `visualization_msgs/Marker` | Start/finish line and label |
| Publish | `/track_surface` | `visualization_msgs/Marker` | Centerline-derived road surface |
| Publish | `/car_trail` | `visualization_msgs/Marker` | Speed-colored 2D trajectory (`LINE_STRIP`) |
| Publish | `/race_hud` | `sensor_msgs/Image` | HUD image when Pillow is available |
| Publish | `/race_hud_text` | `visualization_msgs/Marker` | Text HUD fallback |

The trajectory is drawn on the map plane and colored by speed; it is not a 3D speed-height plot or a `MarkerArray`.

### Control cycle

```mermaid
sequenceDiagram
    participant Gym as Simulator bridge
    participant Node as follow_the_gap
    Gym->>Node: LaserScan
    Node->>Node: Preprocess and select a gap target
    Node->>Node: Evaluate candidate swept arcs
    Node->>Node: Apply clearance and speed constraints
    Node->>Gym: AckermannDriveStamped
    Gym->>Node: Odometry
    Node->>Node: Update lap gate, HUD and trail
```

---

## IV. Control Algorithm

### Why not choose a single farthest ray?

A LiDAR ray is not a vehicle path: it does not account for the car's width, steering limits, or turning radius. Pointing directly at the farthest ray can produce abrupt steering or a path that clips a wall. This controller uses a gap target as a preference, then checks candidate curved paths against sensed free space.

### Driving pipeline

```mermaid
flowchart TD
    A[LaserScan] --> B[Clip and preprocess ranges]
    B --> C[Limit field of view]
    C --> D[Disparity extension and safety bubble]
    D --> E[Select a free-space gap and target]
    E --> F[Propose pure-pursuit steering]
    F --> G[Score 41 swept steering arcs]
    G --> H[Choose safe steering command]
    H --> I[Apply speed profile and safety limits]
    I --> J[Publish AckermannDriveStamped]
```

The implementation resides in `FTGDriver.drive()` and the planning helpers in [`catalunya_ftg/follow_the_gap.py`](./catalunya_ftg/follow_the_gap.py). At a high level:

1. Invalid and out-of-range readings are bounded, then a forward field of view is selected.
2. Close obstacles and disparity boundaries are widened to account for the car body and safety margin.
3. A free-space gap is chosen and a target direction is selected from its deep, usable region.
4. Pure-pursuit steering provides a proposal. Steering is smoothed and constrained by the configured steering limit.
5. The controller evaluates **41** candidate swept arcs. The score balances the FTG target, lane centering, clearance, speed, and steering continuity.
6. The chosen speed is limited by the distance/speed profile, braking and obstacle clearance, lateral acceleration, and `v_max`.

### Speed constraints

The configured defaults include:

- LiDAR and planning horizon: `12.0 m`
- Requested maximum speed: `v_max = 12.0 m/s`
- Race speed cap: `req_speed_cap = 11.6 m/s`
- Requested braking deceleration: `a_dec = 6.0 m/s²`
- Requested lateral acceleration: `a_lat = 7.0 m/s²`
- Clearance retained beyond the predicted stop point: `stop_dist = 0.35 m`

These are configured limits, not a guarantee of collision-free behavior under every simulator condition. The controller selects the most restrictive applicable speed limit at each scan.

### Learning and recovery behavior

| Mode/feature | Behavior |
|---|---|
| `learn` | Runs until interrupted, adjusts aggression from completed laps/collisions, and saves `learned_params.json` |
| `race` | Loads learned aggression, subtracts `race_margin`, then keeps it fixed for the attempt |
| `fixed` | Uses the supplied `aggr` value without lap-by-lap aggression learning |
| Trouble-spot memory | Uses wheel-speed-derived path length to index local lane preference and speed caps |
| Collision handling | Counts collision, updates learning/memory, and by default teleports back to the start pose |
| Physical recovery manoeuvre | Disabled by default (`recovery = false`); collision reset is separate |

---

## V. Lap and Run Telemetry

Telemetry is handled by the ROS node's odometry callback. Odometry is not used for steering when the default `use_odom_heading = false` is retained.

### A. Lap counter

The start/finish gate is placed at the configured start pose. A lap is recorded only after the car has moved beyond the arming distance and then crosses the gate in the forward direction within its lateral width.

| Setting | Default | Purpose |
|---|---:|---|
| `start_x`, `start_y`, `start_yaw` | `0.0`, `0.0`, `-2.14363` | Gate and reset pose |
| `arm_distance` | `10.0 m` | Require the car to leave the start area before counting a crossing |
| `line_half_width` | `3.0 m` | Lateral tolerance for crossing the line |
| `min_lap_time` | `5.0 s` | Reject implausibly short laps |
| `target_laps` | `10` | Race/fixed completion target |

The gate checks crossing direction and re-arms after each lap. `learn` mode continues rather than finishing at the target lap count; `race` and `fixed` finish after the configured target.

### B. Lap timer and log

Lap times use the ROS node clock (`self.now()`), not the odometry message's header timestamp. After each crossing, the node logs lap time, fastest lap, collisions in that lap, clean-lap streak, and aggression. It writes:

```text
lap,lap_time_s,collisions_in_lap
```

to `lap_log.csv` (or the path selected by `log_file`). The file is rewritten with the current run's lap history after every completed lap. In race/fixed mode, a collision restarts the lap attempt and clears the current attempt's lap times; total session collisions remain separately counted.

At the end of a race/fixed attempt, the terminal summary reports the lap times, fastest lap, total collisions, collisions in the final attempt, and whether the final attempt met the zero-collision condition.

### C. Other telemetry and visualization

The HUD includes lap state, current/last/best lap time, speed, acceleration, steering, collision count, clean streak, and aggression. It is published as an image on `/race_hud` when Pillow is available; otherwise a text marker is published on `/race_hud_text`.

The car trail is a `LINE_STRIP` on `/car_trail`, with color varying according to vehicle speed. The `Catalunya_centerline.csv` file is used to create the cosmetic `/track_surface` road marker.

**A per-lap odometry-distance tracker and distance/average-speed CSV fields are not currently implemented.** The current lap CSV contains lap number, time, and collisions only; do not infer per-lap distance from the memory path-length bucket.

---

## VI. Repository Structure

```text
F1Tenth-Repository/
├── README.md
├── README_es.md
├── catalunya_ftg/
│   ├── follow_the_gap.py        # standalone FTG node (tracked controller copy)
│   ├── hud.py                   # HUD renderer
│   ├── Catalunya_centerline.csv # visualization surface and track geometry
│   ├── catalunya.rviz           # RViz configuration for controller displays
│   ├── learned_params.json      # learned aggression data
│   ├── track_memory.json        # trouble-spot memory
│   ├── lap_log.csv              # example/persisted lap log; overwritten by runs
│   └── ftg_debug.csv            # controller diagnostics; overwritten when enabled
├── src/
│   ├── f1tenth_gym_ros/
│   │   ├── config/sim.yaml
│   │   ├── launch/gym_bridge_launch.py
│   │   └── maps/Catalunya_obstacles.{yaml,png}
│   ├── controllers/
│   └── path_planning/
├── videos/                      # project setup and simulator walkthroughs
└── Laboratories/                # course laboratory material
```

The repository-root `follow_the_gap.py`, `hud.py`, and data files may exist in a development checkout, but the standalone controller copy intended to be run from a clone is in `catalunya_ftg/`. Run it from that directory so its companion JSON and CSV files resolve there.

### Main code responsibilities

| Code | Responsibility |
|---|---|
| `FTGDriver.drive()` | ROS-independent LiDAR planning, steering, speed selection and safety state |
| `FollowTheGap.scan_cb()` | Calls the driver, publishes commands, handles collision events |
| `FollowTheGap.odom_cb()` | Updates speed/pose telemetry and counts lap crossings |
| `FollowTheGap.publish_marker()` / visualization callbacks | Start/finish line, road surface, trail and HUD |
| `AggressionLearner` | Persists aggression and lap/collision learning state |
| `gym_bridge_launch.py` | Loads simulator configuration, validates map assets, launches bridge/map server/robot publisher and optional RViz |
| `gym_bridge.py` | Connects ROS topics to the F1TENTH Gym environment |

---

## VII. Parameters and Tuning

The controller defaults are in the `PARAMS` dictionary near the top of `catalunya_ftg/follow_the_gap.py`. They can be overridden with ROS arguments. The simulator's map, spawn pose, scan configuration, and topics are in `src/f1tenth_gym_ros/config/sim.yaml`.

### Selected controller defaults

| Group | Parameter | Default | Effect |
|---|---|---:|---|
| Vehicle | `wheelbase` | `0.3302 m` | Bicycle-model geometry |
| Vehicle | `half_len`, `half_w` | `0.29 m`, `0.155 m` | Swept-path vehicle footprint |
| Safety | `safety_margin` | `0.10 m` | Extra body clearance |
| Perception | `fov_deg` | `90°` | Forward planning field of view |
| Perception | `max_range`, `d_look` | `12.0 m`, `12.0 m` | LiDAR planning horizon |
| Perception | `smooth_window` | `5` | Range smoothing width |
| Perception | `disparity_thresh` | `0.5 m` | Disparity extension threshold |
| Gap | `bubble_radius` | `0.35 m` | Obstacle bubble radius |
| Steering | `n_candidates` | `41` | Odd number keeps a straight candidate |
| Steering | `max_steer` | `0.42 rad` | Requested steering bound; Gym may apply a physical bound |
| Steering | `steer_gain` | `0.9` | Steering proposal gain |
| Steering | `steer_smooth` | `0.7` | Weight on the new steering command |
| Speed | `a_dec` | `6.0 m/s²` | Requested deceleration limit |
| Speed | `a_lat` | `7.0 m/s²` | Requested lateral-acceleration limit |
| Speed | `v_max` | `12.0 m/s` | Maximum requested speed |
| Speed | `req_speed_cap` | `11.6 m/s` | Cap used to respect the configured horizon |
| Speed | `stop_dist` | `0.35 m` | Clearance beyond predicted stopping point |
| Learning | `aggr` | `1.0` | Scale for target speed and lateral budget |
| Learning | `race_margin` | `0.08` | Margin below best learned aggression in race mode |
| Memory | `mem_bucket` | `5.0 m` | Path-length interval per memory bucket |
| Memory | `mem_back` | `6` buckets | Apply changes before a trouble spot |

These parameters describe requested behavior. In particular, `max_steer` is not a promise that the simulator will physically accept the entire requested range.

### Practical tuning sequence

```mermaid
flowchart TD
    A[Confirm map, start pose and topics] --> B[Run a low-aggression fixed test]
    B --> C[Check clearances and collision logs]
    C --> D[Tune safety footprint and gap behavior]
    D --> E[Tune steering smoothness and candidate scoring]
    E --> F[Tune braking and lateral-speed limits]
    F --> G[Use learn mode to update aggression]
    G --> H[Validate with race mode over a full clean attempt]
```

| Symptom | Check first |
|---|---|
| Car does not move | Confirm controller is running and `/drive` has a publisher/subscriber |
| Car crawls | Inspect `ftg_debug.csv` columns `limiter`, `d_arc`, and `d_straight` |
| Car clips a wall | Review obstacle widening, safety margins, candidate clearance, and speed |
| Repeated oscillatory steering | Review target selection, steering smoothing, and candidate weights |
| Lap not counted | Verify configured start pose, `/ego_racecar/odom`, forward crossing and gate width |
| Lap counter restarts | In race/fixed mode, check whether a collision reset the current attempt |

Change one related group at a time, retain the matching configuration and run log, and verify a full race attempt before claiming a performance improvement.

---

## VIII. Installation and Execution

### A. Requirements

| Requirement | Project configuration |
|---|---|
| Operating system | Ubuntu 22.04 |
| ROS 2 | Humble |
| Python | Python 3.10 (Ubuntu 22.04 default) |
| Build | `colcon` with `ament_python` |
| Simulator | F1TENTH Gym and this repository's `f1tenth_gym_ros` bridge |
| ROS dependencies | Package dependencies declared in `src/f1tenth_gym_ros/package.xml` |
| Map files | `Catalunya_obstacles.yaml` and `Catalunya_obstacles.png` |

The F1TENTH Gym Python package must also be installed in the Python environment used by the ROS bridge. If it is checked out separately, install it using the upstream simulator's instructions before launching this workspace.

### B. Build the workspace

From the repository root:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

The launch file reads the installed `sim.yaml` and expects the configured map image and YAML to be installed in the package share directory. The package setup installs `.yaml` and `.png` files from `src/f1tenth_gym_ros/maps/`.

### C. Start the simulator

In terminal 1, from the workspace root:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

RViz starts by default using the package's `catalunya.rviz` configuration. For a headless run or when opening RViz separately:

```bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py use_rviz:=false
```

The launch file validates the map YAML and image before starting the nodes. If either is missing, it raises a `FileNotFoundError`. The map server loads the occupancy grid; the gym bridge loads the image map for vehicle simulation.

### D. Start the controller

In terminal 2, run the tracked standalone controller from its directory:

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
cd ~/F1Tenth-Repository/catalunya_ftg
python3 follow_the_gap.py --ros-args -p mode:=race
```

The supplied learned aggression data is used in race mode, with `race_margin` subtracted from the best clean aggression value. If no learned value is available, the node warns and uses the `aggr` parameter.

Other useful modes:

```bash
# Learn/update aggression; continues until Ctrl-C
python3 follow_the_gap.py

# Test a fixed aggression value
python3 follow_the_gap.py --ros-args -p mode:=fixed -p aggr:=1.2
```

Use decimal notation for floating-point ROS parameters. Run from `catalunya_ftg/` so `hud.py`, `Catalunya_centerline.csv`, `learned_params.json`, `track_memory.json`, and the default output files are found in the same directory.

### E. Verify the system

In another terminal, with the workspace sourced:

| Check | Command | Expected result |
|---|---|---|
| Nodes started | `ros2 node list` | `/bridge`, `/follow_the_gap`, and supporting map/state nodes |
| Topics present | `ros2 topic list -t` | `/scan`, `/ego_racecar/odom`, `/drive`, `/map` |
| Scan rate | `ros2 topic hz /scan` | A live stream; about 250 Hz was observed in the smoke test |
| Controller output | `ros2 topic info /drive --verbose` | Controller publisher and bridge subscriber |
| Map server | `ros2 topic echo --once /map` | Occupancy grid message |

To inspect a run, check `lap_log.csv` and `ftg_debug.csv` in the current working directory. Debug CSV writing can be disabled with `-p debug_file:=''`.

### F. Competition run procedure

1. Start the bridge and wait for scan and odometry topics.
2. Start the controller in `race` mode with the final parameters.
3. Record the terminal output (and RViz if visual evidence is required).
4. Allow the node to complete the configured 10-lap race attempt.
5. Save the final `lap_log.csv` and the terminal summary.
6. If the run reports a collision and restarts the attempt, treat the earlier partial attempt as unsuccessful; verify the final attempt summary separately.

For a fair comparison, keep controller parameters, map, start pose, and run mode fixed between recorded attempts.

### G. Shutdown and troubleshooting

Stop the controller with `Ctrl+C` first, then stop the launch process with `Ctrl+C`. On a normal system, the bridge stops applying stale commands after its `command_timeout` (default `0.5 s`). In one test environment, ROS launch shutdown escalated to SIGTERM/SIGKILL after SIGINT; this was observed both with and without the controller, so it was not isolated to controller shutdown.

| Problem | Checks |
|---|---|
| `ros2: command not found` | Source `/opt/ros/humble/setup.bash` |
| Package not found | Build from workspace root and source `install/setup.bash` |
| Missing map asset | Confirm both configured `Catalunya_obstacles.yaml` and `.png` are in the installed package share |
| Bridge fails importing Gym | Install F1TENTH Gym into the same Python environment |
| Controller waits at start | Confirm bridge publishes odometry and the configured initial pose is valid |
| Car does not move | Check controller logs, `/scan`, and `/drive`; ensure no competing publisher owns `/drive` |
| No lap events | Confirm gate pose, travel direction, arming distance, and `/ego_racecar/odom` |
| No HUD image | Install Pillow; the node otherwise publishes a text-marker fallback |
| No road surface | Confirm the centerline CSV is available; surface display is cosmetic |
| RViz does not open | Use a graphical session, or pass `use_rviz:=false` for headless operation |

---

## IX. Test Results and Evidence

### Smoke test

The ROS 2 Humble package was rebuilt and the simulator was launched headlessly using the configured Catalunya obstacle map. The bridge published `/scan` and `/ego_racecar/odom`; `/scan` was measured at approximately 250 Hz. The controller connected to the bridge through `/drive`.

| Run | Mode | Completed laps | Lap time | Collisions | Result |
|---|---|---:|---:|---:|---|
| Local smoke test | `fixed`, `aggr=1.12` | 1 | 62.893 s | 0 | One clean lap observed; not a 10-lap challenge result |

This confirms basic startup, topic wiring, controller movement, and lap detection in this environment. It does **not** establish completion of a 10-lap run, repeatability, or a competition-best lap. Simulator shutdown in this environment required escalation after SIGINT; see [Section VIII](#viii-installation-and-execution).

### Challenge results

No complete 10-lap evidence set is currently documented here. Record measured run data before reporting a pass or a fastest-lap result.

| Lap | Time (s) | Collisions in lap | Collision-free |
|---:|---:|---:|---|
| 1–10 | Not yet recorded | Not yet recorded | Not yet verified |

| Metric | Result |
|---|---|
| 10 consecutive collision-free laps | Not yet verified |
| Fastest lap among a verified 10-lap attempt | Not yet recorded |
| Lap distance | Not recorded; no per-lap distance tracker is implemented |

### Evidence to retain

| Evidence | What it demonstrates | Suggested file |
|---|---|---|
| `lap_log.csv` from the final run | Lap times and collisions per lap | `catalunya_ftg/lap_log.csv` |
| Terminal finish summary | Attempt-level collision verdict and fastest time | Screenshot or run transcript |
| RViz capture | Map, start/finish line and speed-colored trail | Screenshot |
| Full run recording | Continuous 10-lap behavior | Video file/link |

### Discussion and limitations

- The swept-arc safety layer evaluates paths rather than steering at a single farthest LiDAR ray.
- Learning and trouble-spot memory provide limited adaptation but do not perform global trajectory planning.
- Lap timing, collision counts, and the final-attempt verdict are implemented. Per-lap distance and average speed reporting are not.
- The smoke-test result above is a single lap only; do not describe it as a 10-lap pass.

---

<div align="center">

**Catalunya F1 autonomous racing controller** · ROS 2 Humble · F1TENTH Gym

</div>
