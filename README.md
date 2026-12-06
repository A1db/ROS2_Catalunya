# F1Tenth Reactive Follow-the-Gap (ROS 2 — Catalunya)

A clean, student-friendly **Follow-the-Gap** reactive autonomous racing controller for the **F1Tenth Gym ROS 2** simulator (`f1tenth_gym_ros`), configured for the **Catalunya** circuit and parameterized so any track can be swapped in.

---

## 1. Approach (Follow-the-Gap in Plain Language)

Follow-the-Gap is a purely reactive LiDAR-based algorithm — it does not need a map or localization to steer:

1. **Preprocess LiDAR (`preprocess_lidar`)**: Clip the 270° scan to the forward field of view (`-90°` to `+90°`), replace `inf`/`NaN` values, cap ranges to `max_range`, and smooth with a small moving average to reduce single-beam jitter.
2. **Safety Bubble (`apply_safety_bubble`)**: Find the closest obstacle point and zero out all LiDAR beams within a `bubble_radius` around it. This accounts for the car's physical width (`0.31 m`) so it does not clip corners or obstacles.
3. **Largest Contiguous Gap (`find_max_gap`)**: Find the longest unbroken sequence of beams whose range exceeds `gap_threshold` (free space).
4. **Best Target Point (`find_best_point`)**: Pick the center beam of that largest gap so the car steers down the middle of the widest opening.
5. **Steering (`compute_steering`)**: Convert the target beam index to a steering angle and clamp it to `[-max_steer, +max_steer]`.
6. **Speed Schedule (`compute_speed`)**: Drive faster on straights (small steering angle, long forward clearance) and slow down smoothly in tight corners or when approaching obstacles.

**Lap Counter & Timer (`LapTracker`)**: Uses `/ego_racecar/odom` solely for scoring. A crossing is detected when the car passes forward (`s < 0` to `s >= 0`) across the start/finish line within `gate_half_width`, with time (`min_lap_time`) and distance (`min_lap_distance`) debounces to prevent double-counting. The node logs each lap to the terminal, publishes an RViz `TEXT_VIEW_FACING` marker (`/lap_hud_marker`), and stops the car after `target_laps` (10) completed laps.

---

## 2. File-by-File Code Structure

| File | Purpose |
|---|---|
| [`src/controllers/controllers/gap_node.py`](src/controllers/controllers/gap_node.py) | Classic Follow-the-Gap node + `LapTracker` + RViz HUD marker + heuristic collision counter |
| [`src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py`](src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py) | F1Tenth Gym ROS 2 bridge (extended to support `num_agent >= 1`, backward-compatible with 1 or 2 agents) |
| [`src/f1tenth_gym_ros/launch/gym_bridge_launch.py`](src/f1tenth_gym_ros/launch/gym_bridge_launch.py) | Simulator launch file supporting `config_file:=...` and `map_path:=...` overrides |
| [`src/f1tenth_gym_ros/launch/multi_agent_ftg_launch.py`](src/f1tenth_gym_ros/launch/multi_agent_ftg_launch.py) | Launches 4-agent sim + 3 slower opponent `gap_node`s + 1 ego `gap_node` |
| [`src/f1tenth_gym_ros/config/sim.yaml`](src/f1tenth_gym_ros/config/sim.yaml) | Default 1-agent simulator parameters |
| [`src/f1tenth_gym_ros/config/sim_4agents.yaml`](src/f1tenth_gym_ros/config/sim_4agents.yaml) | 4-agent simulator config with 5 m-spaced start poses along Catalunya |
| [`scripts/generate_obstacle_map.py`](scripts/generate_obstacle_map.py) | Draws 5 static obstacles into a copy of the map PNG (`Catalunya_5obs.png` + `.yaml`) |
| [`scripts/compute_start_poses.py`](scripts/compute_start_poses.py) | Computes `5 m`-spaced start poses along `Catalunya_centerline.csv` |
| [`scripts/record_bag.sh`](scripts/record_bag.sh) | Helper script to record all topics into `bags/f1tenth_run_01` |
| [`tests/test_follow_the_gap.py`](tests/test_follow_the_gap.py) | Unit tests for Follow-the-Gap functions, `LapTracker`, and map/pose utilities |

---

## 3. Install & Build Commands (In Order)

```bash
# 1. Source ROS 2 (Jazzy; or your installed ROS 2 distro)
source /opt/ros/jazzy/setup.bash

# 2. Build the workspace packages
cd /home/aldb/ROS2_Catalunya
colcon build --packages-select f1tenth_gym_ros controllers

# 3. Source the workspace overlay (in every new terminal)
source install/setup.bash
```

---

## 4. Tunable Parameters & How They Were Tuned

All parameters are declared as ROS 2 parameters at the top of [`gap_node.py`](src/controllers/controllers/gap_node.py):

| Parameter | Default | Role & Tuning Trade-off |
|---|---|---|
| `fov_deg` | `180.0` | Forward LiDAR FOV (`-90°` to `+90°`). Wide enough to see hairpins, ignores walls behind the car. |
| `max_range` | `10.0` | Caps LiDAR readings (m). Keeps distant straightaways from dominating gap widths. |
| `smooth_window` | `5` | Moving-average window. Smooths noisy beams without blurring sharp obstacle edges. |
| `bubble_radius` | `0.40` | Safety bubble radius (m). Slightly larger than half car width (`0.155 m`) + margin so turns clear walls. |
| `gap_threshold` | `1.20` | Minimum free-space range (m) for a valid gap. Higher = ignores narrow dead-ends; lower = squeezes through tighter gaps. |
| `max_steer` | `0.4189` | Steering clamp (~24°), matching F1Tenth physical limits. |
| `max_speed` | `6.0` | Straightaway speed (m/s). Increase for faster laps; decrease if understeering into turn 1. |
| `min_speed` | `1.8` | Cornering speed (m/s). Keeps momentum in hairpins without sliding out. |
| `slow_down_dist` | `3.5` | Front clearance (m) below which speed scales down. |
| `start_x`, `start_y`, `start_yaw` | `0.0, 0.0, -2.14363` | Start/finish gate pose. Change these 3 params to swap tracks! |
| `target_laps` | `10` | Stops the car cleanly after 10 laps. |

Override any parameter at runtime, for example:
```bash
ros2 run controllers gap_node --ros-args -p max_speed:=6.5 -p bubble_radius:=0.45
```

---

## 5. How to Run Each Challenge

### A. Clean Track (10 Laps)
Terminal 1 — Start simulator on clean `Catalunya_map`:
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py map_path:=Catalunya_map
```
Terminal 2 — Start Follow-the-Gap controller:
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run controllers gap_node
```
In RViz, add a **Marker** display subscribed to `/lap_hud_marker` to see the live lap timer on screen.

### B. Static Obstacle Challenge (5 Obstacles)
Generate the 5-obstacle map copy (does **not** modify `Catalunya_map.png`):
```bash
python3 scripts/generate_obstacle_map.py
```
Terminal 1 — Launch simulator with `Catalunya_5obs`:
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py map_path:=Catalunya_5obs
```
Terminal 2 — Run controller:
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run controllers gap_node --ros-args -p max_speed:=5.0 -p bubble_radius:=0.45
```

### C. Dynamic Obstacle Challenge (3 Extra Robots, 5 m Apart)
`sim_4agents.yaml` places ego at `s = 0 m` and 3 slower opponents at `s = 5 m, 10 m, 15 m` along `Catalunya_centerline.csv`.
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch f1tenth_gym_ros multi_agent_ftg_launch.py
```
Because `f110_gym` renders all agents in each car's LiDAR scan, the ego car sees the 3 slower cars ahead as moving obstacles and overtakes them using Follow-the-Gap.

---

## 6. Recording Rosbag & Video

```bash
# Record all topics into bags/f1tenth_run_01
chmod +x scripts/record_bag.sh
./scripts/record_bag.sh f1tenth_run_01

# Inspect recorded bag
ros2 bag info bags/f1tenth_run_01

# Replay at normal speed or half speed
ros2 bag play bags/f1tenth_run_01
ros2 bag play bags/f1tenth_run_01 --rate 0.5
```
For screen recording, start your screen recorder (e.g., OBS or Ubuntu built-in `Ctrl+Alt+Shift+R`) with RViz showing `/map`, `/scan`, robot models, and `/lap_hud_marker`.

---

## 7. Known Limitations

- **Collision detection is a heuristic**: `gym_bridge.py` does not publish `obs['collisions']` to ROS, so `gap_node.py` flags probable collisions when the minimum forward LiDAR range drops below `collision_range_thresh` (`0.18 m`).
- **4-agent mode depends on `f110_gym`**: `gym_bridge.py` and `gym_bridge_launch.py` were extended to `num_agent >= 1`; this assumes the installed `f110_gym` Python package supports `num_agents=4`.
- **Purely reactive local planning**: Follow-the-Gap does not know the global track layout, so very tight chicanes or two side-by-side cars blocking the entire track width can require tuning `gap_threshold` and `bubble_radius`.
