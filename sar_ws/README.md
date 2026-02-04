# Multi-Robot Disaster Search-and-Rescue (SAR) — ROS 2 Humble + Gazebo Classic

This workspace implements a **two-robot** simulated SAR system for MSc-level evaluation:

- **Two robots** (`/robot1`, `/robot2`) with TF isolation and namespaced sensors
- **SLAM Toolbox** mapping (per robot) + **merged shared map** (`/shared_map`)
- **Nav2** navigation per robot (no pre-defined waypoints)
- **Autonomous exploration** (two locked algorithms)
- **Computer vision victim detection** (OpenCV via `cv_bridge`) + **structured metadata**
- **Hard autonomy enforcement** (map health + SLAM failure + collision halt)
- **Quantitative metrics** to CSV + **reproducible comparison mode**

## Architecture diagram (high-level)

```text
Gazebo Classic
  ├── robot1: /scan /camera/image_raw /cmd_vel /odom TF(robot1_*)
  ├── robot2: /scan /camera/image_raw /cmd_vel /odom TF(robot2_*)
  └── contact sensors: /robotX/contacts

SLAM Toolbox (per robot)
  ├── /robot1/map (frame robot1_map)
  └── /robot2/map (frame robot2_map)

Map merger (sar_coordination)
  └── /shared_map (frame robot1_map)

Exploration (sar_exploration)
  ├── Alg1: frontier_explorer.py  -> /robotX/goal_pose
  └── Alg2: coverage_explorer.py  -> /robotX/goal_pose

Nav2 bridge (sar_exploration)
  └── nav2_goal_bridge.py -> NavigateToPose action (per robot)
  └── rescue_approach.py  -> /robotX/rescue_goal_pose (approach victim, stop at safe distance)

Vision (sar_vision)
  ├── victim_detector.py  -> /robotX/victim_detections (Detection2DArray)
  └── victim_localizer.py -> /victim_detections (sar_msgs/VictimDetection) + RViz markers

Safety (sar_safety)
  ├── map_health_monitor.py (per robot) -> /system_state + /robotX/halt + /robotX/exploration_enabled
  ├── system_health_dashboard.py -> /sar_system_health
  └── run_config_snapshot.py -> results/run_config.yaml

Mission termination (sar_coordination)
  └── mission_coordinator.py -> /mission_state COMPLETE

Evaluation (sar_metrics)
  └── metrics_logger.py -> metrics/*.csv
```

## Packages

- `sar_robot_description`: robot URDFs (diff-drive + LiDAR + RGB camera + contact sensor)
- `sar_world`: Gazebo worlds (collapsed-building style)
- `sar_bringup`: single command launch for full system
- `sar_exploration`: exploration algorithms + Nav2 goal bridge
- `sar_vision`: OpenCV detection + TF localization
- `sar_coordination`: map merger + mission termination coordinator
- `sar_metrics`: CSV logging for algorithm comparison
- `sar_msgs`: custom messages (`VictimDetection`, `SARSystemHealth`)
- `sar_safety`: hard autonomy enforcement + parameter snapshot + comparison runner

## Install dependencies (Ubuntu 22.04 + ROS 2 Humble)

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-vision-msgs \
  ros-humble-cv-bridge
```

## Build

```bash
cd ~/sar_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Default run (autonomous rescue >95% integration)

The default launch uses **disaster_rescue_city.world** (two collapsed + two intact buildings, two human victims), **TurtleBot3 Waffle** robots spawned at (-7, 0) and (-6, 0), and **rescue_approach**: when a victim is detected by camera, the robot receives a Nav2 goal at a safe distance and approaches the victim.

## Run (full two-robot system)

Algorithm 1 (Frontier + Utility):

```bash
ros2 launch sar_bringup sar_system.launch.py algorithm:=frontier gui:=true rviz:=true
```

Algorithm 2 (NBV random sampling):

```bash
ros2 launch sar_bringup sar_system.launch.py algorithm:=nbv gui:=true rviz:=true
```

## Reproducible comparison mode (no manual steps)

Runs Alg1 then Alg2 headless, then produces `results/comparison_summary.csv`:

```bash
ros2 launch sar_safety comparison_run.launch.py
```

## Verification commands (examiner-facing)

### SLAM map updates

```bash
ros2 topic echo --once /robot1/map
ros2 topic echo --once /robot2/map
ros2 topic echo --once /shared_map
```

### Dynamic Nav2 goals (autonomy proof)

```bash
ros2 topic echo --once /robot1/goal_pose
ros2 topic echo --once /robot2/goal_pose
```

### Camera-dependent vision (must be empty if camera stops)

```bash
ros2 topic echo --once /robot1/camera/image_raw/header
ros2 topic echo --once /robot1/victim_detections
```

### Structured victim detections (MSc requirement)

```bash
ros2 topic echo --once /victim_detections
```

### System state + health dashboard

```bash
ros2 topic echo --once /system_state
ros2 topic echo --once /mission_state
ros2 topic echo --once /sar_system_health
```

## Failure definitions (enforced at runtime)

- **Map freeze**: if occupancy grid hash does not change for `stale_timeout_sec`  
  → `/system_state=STALLED`, goals canceled, exploration disabled, robot halted.
- **SLAM failure**: SLAM node death OR no map messages OR TF map→odom missing  
  → `/system_state=SLAM_FAILURE`, goals canceled, exploration disabled, robot halted.
- **Collision**: contact sensor triggers `/robotX/contacts`  
  → `/system_state=COLLISION`, goals canceled, exploration disabled, robot halted.
- **Mission complete**: coverage stops increasing OR no frontiers/candidates  
  → `/mission_state=COMPLETE`, exploration disabled.

## Metrics (CSV)

Per-robot CSVs are written to `metrics/`:

- `coverage_percent`: known cells / total cells in `/robotX/map`
- `path_length`: integrated base_link motion in map frame
- `goal_success_rate`: goals reached / (reached + failed)
- `near_collision_count`: scan min range below threshold events
- `collision_count`: contact sensor events
- `time_first_victim_sec`, `time_all_victims_sec`: from `/victim_detections`

Run configuration is snapshotted to:

- `results/run_config.yaml`

