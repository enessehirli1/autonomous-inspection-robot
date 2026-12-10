# LanderPi Inspection Robot: Autonomous Patrol & PPE Compliance Detection

![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue)
![Nav2](https://img.shields.io/badge/Nav2-custom%20controller-green)
![Gazebo](https://img.shields.io/badge/Gazebo-Classic%2011-orange)
![YOLOv8](https://img.shields.io/badge/YOLOv8-PPE%20detection-purple)
![License](https://img.shields.io/badge/License-Apache%202.0-lightgrey)

A simulated **"Mobile Inspector"** for factories: a mecanum-wheeled robot modelled on the [Hiwonder LanderPi](https://wiki.hiwonder.com/projects/LanderPi) patrols an 8 × 8 m factory, avoids static and moving obstacles with a **custom Nav2 local planner (PA-FGM)**, stops at inspection points and uses **YOLOv8** to check whether workers wear a hard hat. Every inspection produces a structured JSON report, and the whole cycle runs with **zero manual intervention**.

<p align="center">
  <img src="docs/full_patrol_cycle.gif" alt="Full patrol cycle in Gazebo and RViz2 (5× speed)" width="800">
  <br><em>A full patrol cycle: transit waypoints → two PPE inspection stations → loop (5× speed)</em>
</p>

> Final project at Łódź University of Technology (2026). All development and validation were done in simulation (Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11).

---

## ✨ Highlights

- **PA-FGM, a new local planner.** Path-Aware Follow-the-Gap: a Nav2 controller plugin (C++) that scores LiDAR gaps by width *and* alignment with the global path and the goal, then exploits mecanum wheels to strafe while keeping its heading
- **Full navigation stack.** SLAM Toolbox mapping, AMCL localization, EKF fusion of IMU + wheel odometry, Nav2 with a custom goal checker and behaviour-tree node that guarantee the robot is *facing* the target before an inspection
- **Dynamic obstacles.** A walking Gazebo actor with a synchronized collision proxy; the planner re-routes and stops safely when no gap remains
- **Trigger-based PPE inspection.** YOLOv8n hard-hat model runs only at inspection stations and publishes an annotated image plus a JSON report (`COMPLIANT` / `VIOLATION` / `NO_DETECTION`)

---

## 🤖 Simulation Model vs. Real Robot

The Gazebo robot is built on Hiwonder's official LanderPi description (mecanum chassis meshes and dimensions), but it is a **simplified model** of the real robot, tailored to the patrol task:

| | Real LanderPi | Simulation model |
|---|---|---|
| Manipulator | 5-DOF arm + gripper | **Removed** (out of scope for patrol) |
| Camera | 3D depth camera on the arm (eye-in-hand) | Depth camera **fixed on the chassis** (11 cm forward, 10 cm up), 640×480, 60° FOV |
| Drive | 4 motorized mecanum wheels | `gazebo_ros_planar_move`: idealized holonomic motion, wheel friction abstracted |
| LiDAR | TOF LiDAR | Generic 360° ray sensor: 450 samples, 10 Hz, 0.2–12 m, Gaussian noise |
| IMU | On-board IMU | Gazebo IMU plugin, 100 Hz |

Running the stack on the physical robot is listed under future work.

---

## 🏗️ Architecture

<p align="center"><img src="docs/architecture.png" alt="System architecture" width="800"></p>

| Node | Role | Key topics |
|---|---|---|
| SLAM / map server | Builds and serves the factory map | `/scan_raw` → map |
| EKF (`robot_localization`) | Fuses IMU + odometry into one pose | `/imu`, `/odom_raw` → `odom→base` |
| Nav2 + **PA-FGM** | Global planning + custom local control | `/cmd_vel` |
| `patrol_node` | 5-waypoint loop, sends goals, fires inspection triggers | `/yolo/inspection_trigger` |
| `yolo_detector_node` | Runs YOLOv8 on the latest camera frame when triggered | `/depth_cam/image_raw` → `/anomaly_report` |

---

## 🧭 PA-FGM: Path-Aware Follow-the-Gap

Classical Follow-the-Gap steers toward the widest opening, which can pull the robot away from its route. PA-FGM keeps the reactive gap idea but makes the choice **path-aware**:

<p align="center"><img src="docs/pa_fgm_pipeline.png" alt="PA-FGM five-stage pipeline" width="800"></p>

1. **Polar inflation:** obstacles are widened by the robot radius
2. **Gap detection:** free angular openings are found in each LiDAR scan
3. **Path-aware scoring** *(key novelty)*:

   ```
   score = w_W · width_norm + w_P · cos(gap − path_tangent) + w_G · cos(gap − goal_direction)
   ```
4. **Adaptive blending** of the best gap, path and goal headings
5. **Mecanum velocity allocation** into `vx`, `vy`, `ω`, so the robot can strafe while keeping the camera on target

The planner publishes its decision to RViz as colour-coded arrows: **red** best gap, **blue** path heading, **cyan** goal heading, **purple** final heading.

<p align="center">
  <img src="docs/pa_fgm_live_arrows.png" alt="PA-FGM arrows in RViz2" width="45%">
  <img src="docs/rviz_navigation.png" alt="Navigation in RViz2" width="50%">
</p>

---

## 🦺 PPE Inspection

The patrol is a 5-waypoint loop: three transit points and two inspection stations in front of billboards on the north wall (one compliant worker, one violation). At each station the robot turns north, waits for a fresh camera frame and triggers the detector.

<p align="center"><img src="docs/factory_layout.png" alt="Factory layout and patrol loop" width="520"></p>

| Station | Detected | Confidence | Report |
|---|---|---|---|
| WP4 (compliant) | Hardhat | 0.67 | `COMPLIANT` |
| WP5 (violation) | NO-Hardhat | 0.55 | `VIOLATION` |

<p align="center">
  <img src="docs/yolo_hardhat.png" alt="Hardhat detected" width="45%">
  <img src="docs/yolo_no_hardhat.png" alt="No hardhat detected" width="45%">
</p>

Example report on `/anomaly_report`:

```json
{"timestamp": "2026-05-13T22:22:23+00:00", "waypoint": "WP5_violation", "status": "VIOLATION",
 "detection_count": 1, "detections": [{"class": "NO-Hardhat", "confidence": 0.536, "bbox": [138, 50, 239, 163]}],
 "inference_ms": 363.9, "compliant_count": 0, "violation_count": 1}
```

**Performance notes:** the first inference takes ~13 s (model warm-up), later ones ~360 ms. Inside the VM the simulated camera ran at ~3 Hz, which is why inspection is trigger-based instead of continuous.

---

## 📦 Packages

| Package | Language | Contents |
|---|---|---|
| [`landerpi_fgm_planner`](landerpi_fgm_planner) | C++ | PA-FGM Nav2 controller plugin |
| [`landerpi_goal_checkers`](landerpi_goal_checkers) | C++ | Staged goal checker: position first, then heading |
| [`landerpi_bt_nodes`](landerpi_bt_nodes) | C++ | `IsGoalYawAligned` behaviour-tree condition that triggers an in-place spin |
| [`landerpi_description`](landerpi_description) | Python / XML | Patrol and YOLO nodes, actor collision proxy, Nav2 + EKF config, behaviour tree, launch files, factory worlds, billboard models |

Also included: the SLAM map of the factory ([`maps/`](maps)) and the RViz configuration ([`rviz/`](rviz)).

## 🚀 Running

**Requirements:** Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, Nav2, SLAM Toolbox, `robot_localization`, `ultralytics`, NumPy 1.26 (`cv_bridge` is not compatible with NumPy 2.x).

1. **Robot model:** this repository only contains the files written for the project. Copy the original `meshes/` and remaining `urdf/*.xacro` files from Hiwonder's LanderPi `landerpi_description` package into `landerpi_description/`.
2. **Detector weights:** download `best.pt` from [keremberke/yolov8n-hard-hat-detection](https://huggingface.co/keremberke/yolov8n-hard-hat-detection) and save it as `landerpi_description/models/hard_hat_yolov8n.pt`.
3. **Map:** copy `maps/` to `~/landerpi_ws/maps/` (the default path used by `nav2.launch.py`).
4. **Build and run** (one terminal each):

```bash
cd ~/landerpi_ws && colcon build && source install/setup.bash

ros2 launch landerpi_description gazebo.launch.py \
    world:=$(ros2 pkg prefix landerpi_description)/share/landerpi_description/worlds/factory_world_with_yolo_test.world
ros2 launch landerpi_description ekf.launch.py
ros2 launch landerpi_description nav2.launch.py
ros2 run landerpi_description yolo_detector_node
ros2 run landerpi_description patrol_node
```

For the dynamic-obstacle demo use `factory_world_with_actor.world` and also run `ros2 run landerpi_description actor_collision_publisher`.

> `config/simulation_nav2.yaml` points to the behaviour tree under `/home/ubuntu/landerpi_ws/install/...`. Adjust the path if your workspace lives elsewhere.

---

## 🔭 Future Work

- Predictive layer for fast-moving obstacles (PA-FGM is purely reactive)
- Model warm-up at start-up to remove the first-inference delay
- A single launch file for the whole stack
- Deployment on the physical LanderPi

<p align="center"><img src="docs/landerpi_real_robot.jpeg" alt="The physical LanderPi robot" width="320"><br><em>The physical LanderPi (with the arm that the simulation model leaves out)</em></p>

## 🙏 Credits

- Robot platform and base description: [Hiwonder LanderPi](https://wiki.hiwonder.com/projects/LanderPi)
- Hard-hat detector: [keremberke/yolov8n-hard-hat-detection](https://huggingface.co/keremberke/yolov8n-hard-hat-detection) (Ultralytics YOLOv8)
- Warehouse props: [AWS RoboMaker Small Warehouse World](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world) (MIT-0)
- Billboard worker photos: Pixabay
- Navigation: [Nav2](https://navigation.ros.org), [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
