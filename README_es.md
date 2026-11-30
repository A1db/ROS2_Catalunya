<div align="center">

# 🏎️ CATALUNYA F1 — REACTIVE AUTONOMOUS RACING CONTROLLER

### Follow-the-Gap with Built-in Telemetry (Lap Counter · Lap Timer · Distance Tracker · 3D RViz Trajectory)

![Python](https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS_2-rclpy-22314E?logo=ros&logoColor=white)
![NumPy](https://img.shields.io/badge/NumPy-numerical-013243?logo=numpy&logoColor=white)
![RViz2](https://img.shields.io/badge/RViz2-visualization-orange)
![F1TENTH](https://img.shields.io/badge/F1TENTH-simulator-red)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![Markdown](https://img.shields.io/badge/Docs-Markdown%20%2B%20Mermaid-informational)

| | |
|---|---|
| **Author** | `<<Your Full Name>>` — `<<student ID / GitHub handle>>` |
| **Assessment** | Midterm Project |
| **Course** | Autonomous Vehicles (AV) |
| **Track** | Catalunya F1 (F1TENTH ROS 2 simulator) |

</div>

> **Fill-in notes:** items marked `<<like this>>` are values that depend on your own runs or code (names, measured numbers, links). Replace them before submitting.

---

## 📑 Table of Contents

1. [I. Project Overview and Objectives](#i-project-overview-and-objectives)
2. [II. Geometric Analysis of the Catalunya Circuit](#ii-geometric-analysis-of-the-catalunya-circuit)
3. [III. ROS 2 System Architecture](#iii-ros-2-system-architecture)
4. [IV. Mathematical formulation and Algorithmic Approach](#iv-mathematical-formulation-and-algorithmic-approach)
5. [V. Telemetry System: Lap Counter, Lap Timer, Distance Tracker and 3D RViz Trajectory](#v-telemetry-system-lap-counter-lap-timer-distance-tracker-and-3d-rviz-trajectory)
6. [VI. Detailed Code Structure](#vi-detailed-code-structure)
7. [VII. Hyperparameter Table and Tuning Strategy](#vii-hyperparameter-table-and-tuning-strategy)
8. [VIII. Installation, Configuration and Execution Instructions](#viii-installation-configuration-and-execution-instructions)
9. [IX. Experimental Results, Lap Distance and Video Evidence](#ix-experimental-results-lap-distance-and-video-evidence)

---

## I. Project Overview and Objectives

### What is this project?

A **purely reactive** controller that drives a 1:10 scale Ackermann race car around the **Catalunya F1** circuit in the F1TENTH ROS 2 simulator. It uses **no map and no localization for driving**: every steering and speed decision comes only from the current 2D LiDAR scan. The approach is **Follow-the-Gap (FTG)** with a safety bubble, a gap-centering target and a distance-based speed profile.

Odometry is used **only for telemetry** (lap counting, lap timing, distance and trajectory), never for steering.

### Why reactive?

| Approach | Needs map? | Needs localization? | Extra compute | Used here |
|---|:---:|:---:|:---:|:---:|
| Map-based trajectory planning | ✅ | ✅ | High | ❌ |
| Wall following | ❌ | ❌ | Very low | ❌ (fails in open/complex sections) |
| **Follow-the-Gap (reactive)** | ❌ | ❌ | **Low** | ✅ |
| Disparity Extender | ❌ | ❌ | Low | Ideas borrowed (see Section IV) |

### Objectives and grading map

| # | Requirement | Points | Where it is covered |
|:-:|---|:---:|---|
| 1 | GitHub documentation (approach, code structure, execution instructions) | 3 | This README — Sections IV, VI, VIII |
| 2 | **Lap counter** records laps automatically | 2 | Section V.A |
| 3 | **Lap timer** shows the time of every lap | 3 | Section V.B |
| — | **Challenge 1:** 10 consecutive laps, no wall collisions | competition | Section IX |
| — | **Challenge 2:** fastest lap among the 10 clean laps | competition | Section IX |

> **Design priority:** robustness first (10 clean laps), then lap-time optimization.

---

## II. Geometric Analysis of the Catalunya Circuit

Understanding the track explains why the controller is designed the way it is.

### Track characteristics

| Property | Value |
|---|---|
| Track length (simulator map) | `<<X.X m>>` |
| Typical corridor width (min / mean / max) | `<<min>>` / `<<mean>>` / `<<max>>` m |
| Number of turns (left / right) | `<<N_L>>` / `<<N_R>>` |
| Longest straight | `<<X m>>` |
| Tightest corner radius (approx.) | `<<X m>>` |
| Direction of travel | `<<clockwise / counter-clockwise>>` |

### Track image

<!-- Add a screenshot of the map with sections labelled -->
<p align="center">
  <img src="docs/images/catalunya_map_annotated.png" alt="Catalunya map with annotated sections" width="700"/>
</p>

### Section classification

| Section type | What the LiDAR sees | Risk | Controller response |
|---|---|---|---|
| **Long straight** | Very far readings ahead, walls parallel | Low | Raise speed to the maximum |
| **Fast sweeper** | Gap centre drifts gradually | Medium | Smooth steering, moderate speed |
| **Hairpin / tight corner** | Close wall ahead, gap to one side | High | Slow down, steer toward gap centre |
| **Narrow section → turn** ⚠️ | Narrow corridor, then an abrupt turn | **Highest** | See below |

### ⚠️ Critical section: narrow passage followed by a turn

The hardest part of the circuit is a **narrow section directly followed by a turn**. The naive FTG choice (farthest point) pulls the car toward the **inside** of the turn. The car then ends up very close to the inner wall and has to slow down almost to a stop.

```mermaid
flowchart LR
    A[Narrow corridor] --> B{Turn ahead}
    B -->|Naive: farthest point| C[Cuts inside of corner]
    C --> D[Wall too close]
    D --> E[Hard braking / near stop]
    B -->|Improved: gap centre + wide entry| F[Enters wide]
    F --> G[Rounds apex with clearance]
    G --> H[Accelerates on exit]
```

**Design consequences:**

1. Steer toward the **centre of the best gap**, not the single farthest ray.
2. Use a **safety bubble** sized to the car width plus margin.
3. Reduce speed **before** the turn, based on the distance ahead.
4. Smooth the steering output to avoid zigzag.

---

## III. ROS 2 System Architecture

### Node and topic graph

```mermaid
flowchart LR
    SIM[F1TENTH Simulator] -- "/scan  LaserScan" --> FTG
    SIM -- "/ego_racecar/odom  Odometry" --> FTG
    subgraph FTG [follow_the_gap node]
        direction TB
        P[Pre-processing] --> G[Gap search] --> S[Steering + Speed]
        T[Telemetry: laps, timer, distance]
    end
    FTG -- "/drive  AckermannDriveStamped" --> SIM
    FTG -- "/trajectory_markers  MarkerArray" --> RVIZ[RViz2]
    FTG -- "/lap_info  text/markers" --> RVIZ
```

> Topic names above are the F1TENTH defaults. Adjust them if your launch files use different names.

### Interfaces

| Direction | Topic | Message type | Purpose |
|---|---|---|---|
| Subscribe | `/scan` | `sensor_msgs/LaserScan` | Perception for driving |
| Subscribe | `/ego_racecar/odom` | `nav_msgs/Odometry` | Telemetry only (laps, distance, trajectory) |
| Publish | `/drive` | `ackermann_msgs/AckermannDriveStamped` | Steering angle and speed command |
| Publish | `/trajectory_markers` | `visualization_msgs/MarkerArray` | 3D speed-colored path in RViz |
| Publish | `/lap_info` | `visualization_msgs/Marker` (text) | Live lap/time overlay in RViz |

### Data flow per control cycle

```mermaid
sequenceDiagram
    participant Sim as Simulator
    participant Node as follow_the_gap
    Sim->>Node: LaserScan (every ~ms)
    Node->>Node: Clean + limit field of view
    Node->>Node: Closest point -> safety bubble
    Node->>Node: Largest gap -> target angle
    Node->>Node: Steering smoothing + speed profile
    Node->>Sim: AckermannDriveStamped
    Sim->>Node: Odometry
    Node->>Node: Update laps / timer / distance
    Node->>Sim: RViz markers
```

---

## IV. Mathematical formulation and Algorithmic Approach

### A. Why not the "naive" gap?

Choosing the widest or farthest gap fails for a car with **Ackermann steering (non-holonomic)**:

- LiDAR rays can pass through an opening that the car body **cannot** pass.
- Steering toward the farthest point causes **zigzag** on straights.
- A car cannot rotate in place, so late, sharp reactions lose speed or cause crashes.

The solution is to **inflate obstacles** by the car radius and to **follow the centre of the gap**.

### B. Algorithm pipeline

```mermaid
flowchart TD
    A[LaserScan ranges] --> B[1. Pre-process: clip, replace inf/nan, smooth]
    B --> C[2. Restrict field of view to front sector]
    C --> D[3. Find closest point d_min]
    D --> E[4. Safety bubble: zero out rays near it]
    E --> F[5. Find longest run of non-zero rays = max gap]
    F --> G[6. Choose target point: centre of gap]
    G --> H[7. Steering angle from target angle]
    H --> I[8. Low-pass filter + clamp steering]
    I --> J[9. Speed from distance ahead and steering]
    J --> K[Publish AckermannDriveStamped]
```

### C. Formulation

**1. Pre-processing.** For each range $r_i$ at angle $\theta_i = \theta_{min} + i\,\Delta\theta$:

$$
r_i' = \begin{cases} r_{max} & r_i = \infty \text{ or } r_i > r_{max} \\ 0 & r_i \text{ is NaN} \\ r_i & \text{otherwise} \end{cases}
$$

A moving average of window $w$ smooths noise.

**2. Closest obstacle.**

$$
k = \arg\min_i \, r_i' , \qquad d_{min} = r_k'
$$

**3. Safety bubble.** The bubble of radius $r_b$ (slightly larger than half the car width, plus margin) covers an angular half-width at distance $d_{min}$:

$$
\alpha = \arctan\!\left(\frac{r_b}{d_{min}}\right)
$$

All rays with $|\theta_i - \theta_k| \le \alpha$ are set to $0$. Non-zero rays are **free space**.

**4. Maximum gap.** Find the longest run of consecutive non-zero indices $[i_s, i_e]$ (optionally requiring $r_i' > t_{gap}$).

**5. Target point.** To avoid zigzag, use the **centre** of the gap rather than the farthest ray:

$$
i^* = \frac{i_s + i_e}{2}, \qquad \theta^* = \theta_{min} + i^*\,\Delta\theta
$$

An optional blend with the deepest point in the gap uses a weight $\lambda \in [0,1]$:

$$
\theta_{target} = (1-\lambda)\,\theta_{centre} + \lambda\,\theta_{deepest}
$$

**6. Steering with smoothing and saturation.**

$$
\delta_t = \mathrm{clip}\Big( \beta\,\delta_{t-1} + (1-\beta)\,K_s\,\theta_{target},\; -\delta_{max},\; \delta_{max} \Big)
$$

**7. Speed profile (piecewise linear in the distance ahead $d_{front}$, reduced by steering).**

$$
v_{base}(d_{front}) =
\begin{cases}
v_{min} & d_{front} \le d_1 \\
v_{min} + \dfrac{d_{front}-d_1}{d_2-d_1}\,(v_{max}-v_{min}) & d_1 < d_{front} < d_2 \\
v_{max} & d_{front} \ge d_2
\end{cases}
$$

$$
v = v_{base} \cdot \Big(1 - \kappa\,\frac{|\delta_t|}{\delta_{max}}\Big)
$$

Speed target: `v_max = 15 m/s` on straights. The car is not required to drive at maximum speed everywhere.

### D. Speed behaviour summary

| Situation | Distance ahead | Steering | Resulting speed |
|---|---|---|---|
| Straight | large | ≈ 0 | high (toward `v_max`) |
| Approaching corner | decreasing | small → growing | decreasing smoothly |
| Apex of tight corner | small | large | low (`v_min` region) |
| Corner exit | increasing | decreasing | accelerating |

### E. Optional: learn mode (progressive speed increase)

A **learn mode** raises the target speed after each completed clean lap, so the controller starts safe and approaches a faster lap in steps.

```mermaid
flowchart LR
    L0[Lap 1 at base speed] --> OK{Collision-free?}
    OK -->|yes| UP[Increase speed scale] --> L1[Next lap]
    OK -->|no| KEEP[Keep / reduce scale]
```

| Parameter | Meaning |
|---|---|
| `learn_mode` | Enable/disable progressive speed increase |
| `speed_step` | Increase per completed lap |
| `speed_cap` | Upper limit (15 m/s) |

---

## V. Telemetry System: Lap Counter, Lap Timer, Distance Tracker and 3D RViz Trajectory

Telemetry runs inside the same node using odometry. It never influences steering.

```mermaid
flowchart LR
    ODOM[Odometry x, y, t] --> LC[Lap counter]
    ODOM --> LT[Lap timer]
    ODOM --> DT[Distance tracker]
    ODOM --> TR[Trajectory markers]
    LC --> LOG[(Terminal log + CSV)]
    LT --> LOG
    DT --> LOG
    TR --> RV[RViz2 3D path]
```

### A. Lap Counter (2 pts)

**Idea:** define a virtual **start/finish line** at the initial pose. A lap is counted when the car crosses this line in the correct direction **after** having travelled a minimum distance.

```mermaid
stateDiagram-v2
    [*] --> Armed: start, lap = 0
    Armed --> Away: distance from line > d_arm
    Away --> Crossing: car within line gate
    Crossing --> Armed: direction OK -> lap += 1, log time
    Crossing --> Away: wrong direction or too short -> ignore
```

| Safeguard | Purpose |
|---|---|
| Minimum distance travelled `min_lap_dist` | Prevents counting several times at the start |
| Direction check (sign of velocity along the line normal) | Ignores backward crossings |
| Re-arm only after leaving the line area | Prevents double counts |
| Collision-lap flag | Marks a lap as invalid for Challenge 1 |

### B. Lap Timer (3 pts)

| Quantity | Definition |
|---|---|
| Lap time | `t_cross(n) − t_cross(n−1)` using the ROS clock (simulation time) |
| Best lap | `min` over valid laps |
| Average lap | mean over valid laps |
| Output | Printed in the terminal at every lap **and** saved to CSV |

Example terminal output (replace with a real screenshot/log):

```text
[follow_the_gap] Lap  1 | time: <<00:00.000>> | dist: <<0.0 m>> | best: <<-->>
[follow_the_gap] Lap  2 | time: <<00:00.000>> | dist: <<0.0 m>> | best: <<00:00.000>>
```

### C. Distance Tracker

Accumulates the Euclidean distance between consecutive odometry positions:

$$
D_{lap} = \sum_{k} \sqrt{(x_{k}-x_{k-1})^2 + (y_{k}-y_{k-1})^2}
$$

The total distance is reset at every lap, so `D_lap` gives the **lap distance** reported in Section IX. The average speed per lap is $\bar v = D_{lap} / T_{lap}$.

### D. 3D RViz Trajectory

The path is published as a `MarkerArray` (`LINE_STRIP` or sphere list). The third axis encodes **speed**, so slow zones (corners) and fast zones (straights) are visible in 3D.

| Visual element | Encoding |
|---|---|
| Position (x, y) | Car position on the map |
| Height (z) | Speed `v` scaled by `z_scale` |
| Colour | Green (fast) → yellow → red (slow) |
| Text marker | Current lap, last lap time, best lap time |

<p align="center">
  <img src="docs/images/rviz_3d_trajectory.png" alt="3D speed-colored trajectory in RViz" width="700"/>
</p>

---

## VI. Detailed Code Structure

### Repository layout

```text
<<repo-name>>/
├── README.md
├── docs/
│   ├── images/                 # screenshots, track map, RViz captures
│   └── videos/                 # or links to hosted videos
├── <<package_name>>/
│   ├── package.xml
│   ├── setup.py
│   ├── resource/<<package_name>>
│   ├── launch/
│   │   └── follow_the_gap.launch.py
│   ├── config/
│   │   └── params.yaml         # all hyperparameters
│   └── <<package_name>>/
│       ├── __init__.py
│       └── follow_the_gap.py   # main controller node
└── logs/
    └── laps_<<date>>.csv       # lap evidence
```

### Main node: `follow_the_gap.py`

```mermaid
classDiagram
    class FollowTheGap {
        +__init__()
        +scan_callback(msg)
        +odom_callback(msg)
        +preprocess(ranges)
        +find_max_gap(free_ranges)
        +choose_target(gap)
        +compute_steering(angle)
        +compute_speed(distance, steering)
        +publish_drive(angle, speed)
        +update_telemetry(x, y, t)
        +publish_markers()
    }
```

### Function reference

| Function | Input | Output | Responsibility |
|---|---|---|---|
| `scan_callback` | `LaserScan` | — | Main control loop; calls the pipeline and publishes `/drive` |
| `odom_callback` | `Odometry` | — | Stores pose/time and triggers telemetry |
| `preprocess` | raw ranges | clean ranges | Clip, remove `inf/nan`, smooth, limit field of view |
| `find_max_gap` | ranges with bubble | `(start, end)` | Longest consecutive free-space run |
| `choose_target` | gap indices | target angle | Gap centre (optionally blended with deepest point) |
| `compute_steering` | target angle | steering | Gain, low-pass filter, saturation |
| `compute_speed` | distance, steering | speed | Piecewise-linear profile with steering penalty |
| `update_telemetry` | pose, time | — | Lap counter, lap timer, distance tracker |
| `publish_markers` | path history | `MarkerArray` | 3D speed-colored path for RViz |

> Rename the functions in this table to match the actual names in your code.

---

## VII. Hyperparameter Table and Tuning Strategy

### Parameters

All parameters live in `config/params.yaml` (or at the top of `follow_the_gap.py`).

| Group | Parameter | Symbol | Typical range | **My value** | Effect when increased |
|---|---|:---:|---|:---:|---|
| Perception | `max_range` | $r_{max}$ | 3 – 10 m | `<<>>` | Sees further; more weight on distant gaps |
| Perception | `fov_deg` | — | 120° – 180° | `<<>>` | Wider view; may see rear walls |
| Perception | `smooth_window` | $w$ | 3 – 9 | `<<>>` | Less noise; slower reaction |
| Safety | `bubble_radius` | $r_b$ | 0.2 – 0.5 m | `<<>>` | Safer; narrower passages may close |
| Safety | `gap_threshold` | $t_{gap}$ | 1 – 3 m | `<<>>` | Fewer, deeper gaps |
| Steering | `steer_gain` | $K_s$ | 0.5 – 1.5 | `<<>>` | More aggressive turning |
| Steering | `steer_smooth` | $\beta$ | 0.2 – 0.7 | `<<>>` | Smoother, but slower response |
| Steering | `max_steer` | $\delta_{max}$ | 0.34 – 0.42 rad | `<<>>` | Tighter turns allowed |
| Speed | `v_min` | $v_{min}$ | 1 – 3 m/s | `<<>>` | Faster in corners; riskier |
| Speed | `v_max` | $v_{max}$ | up to 15 m/s | `<<>>` | Faster straights |
| Speed | `d_near`, `d_far` | $d_1, d_2$ | 1 – 3 m, 5 – 10 m | `<<>>` | Shifts the braking zone |
| Speed | `steer_speed_penalty` | $\kappa$ | 0.3 – 0.8 | `<<>>` | Slows down more while turning |
| Learn mode | `speed_step`, `speed_cap` | — | 0.2 – 1 m/s | `<<>>` | Faster progression |
| Telemetry | `min_lap_dist` | — | 50 – 90 % of lap | `<<>>` | Stricter lap detection |

### Tuning strategy

```mermaid
flowchart TD
    S1[1. Low speed, v_max = 3-4 m/s] --> S2[2. Fix bubble radius and FOV until no wall hits]
    S2 --> S3[3. Tune steering gain and smoothing: remove zigzag]
    S3 --> S4[4. Tune braking zone d1, d2 and steering penalty]
    S4 --> S5[5. Check the critical narrow-to-turn section]
    S5 --> S6[6. Raise v_max step by step]
    S6 --> S7{10 clean laps?}
    S7 -->|no| S2
    S7 -->|yes| S8[7. Optimize lap time]
```

| Symptom | Likely cause | Fix |
|---|---|---|
| Zigzag on straights | Targeting the farthest ray / low smoothing | Use gap centre, raise `steer_smooth`, cap `max_range` |
| Hits inner wall in a turn | Cuts the corner, bubble too small | Raise `bubble_radius`, lower speed at entry |
| Almost stops after a turn | Close wall ahead drives speed to `v_min` | Increase clearance, soften `d_near`, tune penalty |
| Rear clips wall | Turns while side is too close | Check side rays and limit steering when a wall is close |
| Car spins after collision | Collision is not recoverable | Restart the run; tune for robustness first |
| Lap counted twice | Line re-triggered | Increase `min_lap_dist`, re-arm only after leaving the line |

---

## VIII. Installation, Configuration and Execution Instructions

This section takes you from a clean machine to a running car. Follow the steps in order; each step ends with a **check** so you know it worked before moving on.

### A. What you need (prerequisites)

| Requirement | Version / detail | Why it is needed |
|---|---|---|
| Operating system | Ubuntu 22.04 LTS (native, dual-boot, or VM with 3D acceleration) | Matches ROS 2 Humble |
| ROS 2 | `<<Humble>>` (desktop install, includes RViz2) | Middleware, message types, RViz2 |
| Python | 3.10+ (ships with Ubuntu 22.04) | Controller language |
| Build tools | `colcon`, `rosdep`, `git`, `pip` | Build and dependency management |
| Python packages | `numpy`, `transforms3d`, `<<other imports from your code>>` | Math and quaternion conversion |
| ROS packages | `ackermann_msgs`, `sensor_msgs`, `nav_msgs`, `visualization_msgs`, `tf2_ros` | Message types used by the node |
| Simulator | F1TENTH Gym + `f1tenth_gym_ros` bridge (`<<version / commit>>`) | Simulates the car and the LiDAR |
| Track map | Catalunya F1 map files (`.yaml` + `.png`/`.pgm`) | The circuit the car drives on |
| Hardware (recommended) | 4+ CPU cores, 8 GB RAM, a GPU or fast integrated graphics | RViz2 and the simulator run at the same time |

> **Note:** the exact simulator version and the way you obtained the Catalunya map depend on your course setup. Replace the `<<...>>` items with what you actually used.

### B. One-time setup

#### Step 1 — Install ROS 2 and the build tools

```bash
# Follow the official ROS 2 Humble installation guide first, then:
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep python3-pip git \
                    ros-humble-ackermann-msgs ros-humble-rviz2

sudo rosdep init        # only the first time on this machine
rosdep update
```

**Check:** `ros2 --version` prints a version, and `printenv ROS_DISTRO` prints `humble` after you source ROS (next line).

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

#### Step 2 — Install Python dependencies

```bash
pip3 install numpy transforms3d
```

**Check:** `python3 -c "import numpy, transforms3d; print('ok')"` prints `ok`.

#### Step 3 — Create a workspace and install the simulator

```bash
mkdir -p ~/sim_ws/src && cd ~/sim_ws/src

# F1TENTH Gym (the physics/LiDAR engine)
git clone https://github.com/f1tenth/f1tenth_gym.git
cd f1tenth_gym && pip3 install -e . && cd ..

# ROS 2 bridge for the simulator
git clone https://github.com/f1tenth/f1tenth_gym_ros.git
```

**Check:** `python3 -c "import f1tenth_gym; print('gym ok')"` prints `gym ok`. If the import name differs in your version, check the simulator's README.

#### Step 4 — Add the Catalunya map to the simulator

1. Copy the map files to the simulator's `maps/` folder:

```bash
cp <<path>>/catalunya.yaml <<path>>/catalunya.png ~/sim_ws/src/f1tenth_gym_ros/maps/
```

2. Edit `~/sim_ws/src/f1tenth_gym_ros/config/sim.yaml`:

| Key | Value to set | Meaning |
|---|---|---|
| `map_path` | `'/home/<<user>>/sim_ws/src/f1tenth_gym_ros/maps/catalunya'` | Map path **without** file extension |
| `map_img_ext` | `'.png'` | Image extension of the map |
| `sx`, `sy`, `stheta` | `<<x>>`, `<<y>>`, `<<yaw>>` | Start pose of the car (must be on the track, facing the driving direction) |
| `num_agent` | `1` | Only your ego car |

> **Important:** the lap counter uses the **start pose** as the start/finish line. Always start the car from the same `sx, sy, stheta` so all laps are measured consistently.

#### Step 4b — Fetch and build this project

```bash
cd ~/sim_ws/src
git clone https://github.com/<<your-user>>/<<repo-name>>.git

cd ~/sim_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

**Check:** the build ends with `Summary: N packages finished` and no `failed` packages. Add this line to `~/.bashrc` to avoid forgetting it:

```bash
echo "source ~/sim_ws/install/setup.bash" >> ~/.bashrc
```

### C. Boot sequence (how to start everything)

You need **three terminals** (four if you record logs separately). Always start the simulator **first**, the controller **second**.

```mermaid
sequenceDiagram
    participant T1 as Terminal 1
    participant T2 as Terminal 2
    participant T3 as Terminal 3
    T1->>T1: Launch simulator + map
    Note over T1: Car appears at start pose,<br/>/scan and /odom start publishing
    T3->>T3: Open RViz2 (optional but recommended)
    T2->>T2: Run the controller node
    Note over T2: Telemetry arms on first odometry,<br/>car starts driving
    T2-->>T2: Lap counter, timer and distance printed
```

| Order | Terminal | Command | What you should see |
|:-:|:-:|---|---|
| 1 | **T1 — Simulator** | `ros2 launch f1tenth_gym_ros gym_bridge_launch.py` | RViz window (if enabled in the bridge) with the Catalunya map and the car at the start pose |
| 2 | **T2 — Controller** | `ros2 run <<package_name>> follow_the_gap` | Log line saying the node started, then lap messages as the car drives |
| 3 | **T3 — Extras** (optional) | `rviz2 -d <<package_name>>/config/catalunya.rviz` | LiDAR points, the map and the 3D speed-colored trajectory |

Launching with a parameter file instead of the defaults:

```bash
ros2 run <<package_name>> follow_the_gap --ros-args --params-file ~/sim_ws/src/<<repo-name>>/<<package_name>>/config/params.yaml
```

Overriding a single parameter without editing any file:

```bash
ros2 run <<package_name>> follow_the_gap --ros-args -p v_max:=8.0 -p bubble_radius:=0.35
```

### D. Verify that the system is healthy (before blaming the code)

Run these in a free terminal while the simulator and controller are running.

| What to verify | Command | Expected result |
|---|---|---|
| Topics exist | `ros2 topic list` | `/scan`, `/ego_racecar/odom`, `/drive` appear |
| LiDAR is publishing | `ros2 topic hz /scan` | A steady rate (`<<~X Hz>>`) |
| Odometry is publishing | `ros2 topic hz /ego_racecar/odom` | A steady rate |
| Controller is commanding | `ros2 topic echo /drive --once` | Non-zero `speed` and a `steering_angle` |
| Node is alive | `ros2 node list` | `/follow_the_gap` (or your node name) is listed |
| Markers published | `ros2 topic list \| grep marker` | `/trajectory_markers` is listed |

### E. Running the competition challenges

| Step | Action |
|:-:|---|
| 1 | Restart the simulator so the car is at the start pose. |
| 2 | Start the controller with the **final** parameter file (do not change parameters mid-run). |
| 3 | Start screen recording (terminal with lap output **and** RViz visible). |
| 4 | Let the car complete **10 consecutive laps**. If it hits a wall, stop and restart from step 1. |
| 5 | Copy the CSV log and screenshots into `logs/` and `docs/images/` (see Section IX). |
| 6 | The best lap among the 10 clean laps is your Challenge 2 result. |

### F. Shutting down cleanly

1. Press `Ctrl + C` in the **controller** terminal (the node prints the lap summary on exit, if implemented).
2. Press `Ctrl + C` in the **simulator** terminal.
3. Close RViz2.
4. If processes remain: `pkill -f gym_bridge; pkill -f rviz2`.

> After a wall collision the car spins and the LiDAR spins with it. This state is not recoverable: stop everything and restart from the boot sequence.

### G. Troubleshooting setup and boot problems

| Problem | Likely cause | Fix |
|---|---|---|
| `ros2: command not found` | ROS 2 not sourced | `source /opt/ros/humble/setup.bash` |
| `Package '<<package_name>>' not found` | Workspace not sourced or build failed | `source ~/sim_ws/install/setup.bash`, rebuild with `colcon build` |
| `ModuleNotFoundError: numpy / transforms3d / f1tenth_gym` | Python dependency missing | Re-run Step 2 / Step 3 |
| Simulator opens but the map is empty or wrong | Wrong `map_path` or `map_img_ext` in `sim.yaml` | Use the path **without** extension; check the image file exists |
| Car spawns inside a wall or off-track | Bad `sx, sy, stheta` | Pick a free cell on the track, facing the driving direction |
| Car does not move | Controller not running or wrong topic names | Check `ros2 topic list` and `ros2 topic echo /drive` |
| Car moves but laps are never counted | Wrong odometry topic, or `min_lap_dist` too large | Check the odometry topic name; lower `min_lap_dist` |
| Lap counted at the very start | Line gate re-triggered at spawn | Increase `min_lap_dist`; make sure arming happens after leaving the line |
| Trajectory not visible in RViz | Wrong fixed frame or marker topic | Set Fixed Frame to `map`; add a `MarkerArray` display for `/trajectory_markers` |
| RViz2 very slow or black | No GPU acceleration (VM) | Enable 3D acceleration, or close extra RViz displays |
| Two controllers fighting | An old node is still running | `ros2 node list`, then stop duplicates |

### H. Quick-start cheat sheet

```bash
# Terminal 1 — simulator
source ~/sim_ws/install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py

# Terminal 2 — controller
source ~/sim_ws/install/setup.bash
ros2 run <<package_name>> follow_the_gap

# Terminal 3 — visualization (optional)
source ~/sim_ws/install/setup.bash
rviz2 -d ~/sim_ws/src/<<repo-name>>/<<package_name>>/config/catalunya.rviz
```

---

## IX. Experimental Results, Lap Distance and Video Evidence

### Challenge 1 — 10 consecutive collision-free laps

| Lap | Time (s) | Lap distance (m) | Avg. speed (m/s) | Collision-free |
|:-:|:-:|:-:|:-:|:-:|
| 1 | `<<>>` | `<<>>` | `<<>>` | ✅ |
| 2 | `<<>>` | `<<>>` | `<<>>` | ✅ |
| 3 | `<<>>` | `<<>>` | `<<>>` | ✅ |
| 4 | `<<>>` | `<<>>` | `<<>>` | ✅ |
| 5 | `<<>>` | `<<>>` | `<<>>` | ✅ |
| 6 | `<<>>` | `<<>>` | `<<>>` | ✅ |
| 7 | `<<>>` | `<<>>` | `<<>>` | ✅ |
| 8 | `<<>>` | `<<>>` | `<<>>` | ✅ |
| 9 | `<<>>` | `<<>>` | `<<>>` | ✅ |
| 10 | `<<>>` | `<<>>` | `<<>>` | ✅ |

### Challenge 2 — Fastest lap

| Metric | Value |
|---|---|
| **Best lap time** | `<<>>` s (lap `<<n>>`) |
| Average lap time (10 laps) | `<<>>` s |
| Standard deviation | `<<>>` s |
| Mean lap distance | `<<>>` m |
| Maximum speed reached | `<<>>` m/s |

### Lap-time chart

```mermaid
xychart-beta
    title "Lap time per lap (replace with your data)"
    x-axis [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]
    y-axis "Time (s)" 0 --> 100
    bar [0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
```

### Evidence checklist

| Evidence | Required for | Link / file |
|---|---|---|
| Terminal screenshot with lap counter and per-lap times | Lap counter, lap timer | `docs/images/<<terminal_laps>>.png` |
| CSV log of the 10 laps | Lap timer, Challenge 1 | `logs/<<file>>.csv` |
| RViz 3D trajectory screenshot | Distance / trajectory | `docs/images/<<rviz>>.png` |
| Full video of the 10 clean laps | Challenge 1 | `<<video link>>` |
| Video of the fastest lap | Challenge 2 | `<<video link>>` |

### Video evidence

| Video | Description | Link |
|---|---|---|
| ▶️ Full run | 10 consecutive laps without collisions | `<<URL>>` |
| ▶️ Best lap | Fastest lap with timer visible | `<<URL>>` |
| ▶️ RViz view | 3D trajectory and lap overlay | `<<URL>>` |

### Discussion

- **What worked:** `<<e.g., gap-centre target removed zigzag>>`
- **Main difficulty:** the narrow section followed by a turn (Section II); `<<how you solved it>>`
- **Limitations:** purely reactive control has no memory, so it cannot plan the racing line ahead of time.
- **Future work:** remember difficult turns and enter them wide; predictive speed control; trajectory optimization after the first clean laps.

---

<div align="center">

**Author:** `<<Your Full Name>>` · **Midterm Project** · Autonomous Vehicles

</div>