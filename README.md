# Catalunya F1 Autonomous Racing Controller

This repository contains a ROS 2 F1TENTH controller for the Catalunya circuit in the F1TENTH simulation gym. It combines disparity extension and Follow-The-Gap with swept-path arc selection, clearance scoring, braking limits, lateral-acceleration limits, lap telemetry, collision recovery, and optional trouble-spot learning.

## Controller approach

For each LiDAR scan, the controller:

1. Filters invalid readings and limits the forward field of view.
2. Widens close obstacles and disparity boundaries into a safety bubble.
3. Finds free-space gaps and selects the deepest usable part of a gap.
4. Generates a pure-pursuit steering proposal.
5. Evaluates 41 swept steering arcs for clearance, progress, lane centering, continuity, and allowed speed.
6. Sets speed to the minimum of the distance profile, braking limit, lateral-acceleration limit, and race speed cap.

The perception and control pipeline uses LiDAR plus wheel speed only; `use_odom_heading` is false by default. Odometry is used for lap scoring, HUD telemetry, and reset handling. `Catalunya_centerline.csv` is used only to draw the track surface in RViz.

The requested braking limit is `a_dec = 6.0 m/s^2`, the lateral limit is `a_lat = 7.0 m/s^2`, and the race speed cap is `req_speed_cap = 11.6 m/s`. With a 12 m LiDAR horizon, this cap remains compatible with approximately 12 m of stopping distance from 12 m/s. It should not be assumed to stop the car safely from 15 m/s.

## Learning and memory

The controller is not purely memoryless:

- `learn` mode updates aggression after laps and collisions and saves `learned_params.json`.
- `race` mode loads the learned aggression, applies `race_margin`, and keeps that setting fixed for the attempt.
- `track_memory.json` stores trouble-spot speed and lane preferences keyed by wheel-speed-derived path length.
- The supplied JSON files prevent an empty-data fallback on the grader's machine.

This auxiliary memory does not replace LiDAR perception or provide a global racing plan.

## Lap and collision telemetry

The start/finish gate uses the Catalunya start pose, direction checking, a 10 m arming distance, a 3 m lateral half-width, and a 5 s minimum lap time.

After each lap, the node:

- prints lap number, lap time, and fastest lap,
- writes lap number, lap time, and collisions in lap to `lap_log.csv`,
- updates clean-lap streak and optional learning state.

Lap timing uses the ROS node clock (`self.now()`), not the odometry message header stamp.

In race/fixed mode, a collision resets the 10-lap attempt to zero and teleports the car to the start line. The final verdict distinguishes collisions in the final attempt from collisions accumulated across earlier attempts.

## ROS interfaces

| Interface | Topic | Purpose |
|---|---|---|
| Subscription | `/scan` | LiDAR perception |
| Subscription | `/ego_racecar/odom` | Lap scoring and HUD telemetry |
| Publication | `/drive` | `AckermannDriveStamped` command |
| Publication | `/start_finish_line` | Start/finish visualization |
| Publication | `/track_surface` | Centerline and track visualization |
| Publication | `/car_trail` | Vehicle trajectory visualization |
| Publication | `/race_hud` | Race status image |
| Publication | `/race_hud_text` | Race status text marker |
| Publication | `/initialpose` | Start-pose reset |

## Repository files

- `follow_the_gap.py`: standalone ROS 2 controller and lap telemetry.
- `hud.py`: race HUD renderer.
- `learned_params.json`: learned aggression and lap history.
- `track_memory.json`: trouble-spot memory.
- `Catalunya_centerline.csv`: track visualization centerline.
- `lap_log.csv`: lap evidence written by the node.
- `src/f1tenth_gym_ros/config/sim.yaml`: simulator map and ego start configuration.
- `src/f1tenth_gym_ros/launch/gym_bridge_launch.py`: gym bridge and optional RViz launch.
- `src/f1tenth_gym_ros/launch/catalunya.rviz`: supplied RViz layout.

## Build and run

Source ROS 2 and build the workspace:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Start the simulation bridge. The launch file starts the supplied RViz layout by default:

```bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

To run headlessly or avoid a duplicate RViz window:

```bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py use_rviz:=false
```

In a second terminal, run the competition race configuration from the repository root:

```bash
source /opt/ros/humble/setup.bash
source ~/F1Tenth-Repository/install/setup.bash
cd ~/F1Tenth-Repository
python3 follow_the_gap.py --ros-args -p mode:=race
```

Learning mode runs until interrupted:

```bash
python3 follow_the_gap.py
```

A fixed aggression can be tested with:

```bash
python3 follow_the_gap.py --ros-args -p mode:=fixed -p aggr:=1.2
```

Run the standalone script from the repository root because `hud.py`, `learned_params.json`, `track_memory.json`, and `Catalunya_centerline.csv` are resolved relative to the script.

## Map setup

The active configuration is `src/f1tenth_gym_ros/config/sim.yaml`. It selects the package-relative map basename `Catalunya_obstacles` and requires both:

- `src/f1tenth_gym_ros/maps/Catalunya_obstacles.yaml`
- `src/f1tenth_gym_ros/maps/Catalunya_obstacles.png`

The launch file raises `FileNotFoundError` if either asset is missing. Before recording evidence, confirm that `Catalunya_obstacles` is the intended competition Catalunya F1 map rather than a modified or training map.

## Submission evidence

Keep:

- a terminal screenshot showing lap numbers and lap times,
- `lap_log.csv` from the final run,
- a video of a clean 10-lap run,
- optional RViz output showing the track, start/finish line, and car trail,
- at least three race-mode 10-lap attempts if Challenge 1 validation requires repeated evidence.

Learning mode never produces a Challenge 1 PASS verdict. Use `mode:=race` for the submission run.
