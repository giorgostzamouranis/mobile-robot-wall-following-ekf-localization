# Mobile Robot: Wall Following & EKF Localization (ROS + Gazebo)

Semester project for the *Robotics II* course (Ρομποτική ΙΙ: Ευφυή Ρομποτικά Συστήματα, 8th semester, 2024–2025) at the School of Electrical and Computer Engineering, National Technical University of Athens (NTUA). Team 33.

A differential-drive mobile robot (`mymobibot`), equipped with **5 sonars** (front, front-left, front-right, left, right) and an **IMU**, is simulated in **Gazebo** and controlled through **ROS**. The project has two parts:

| Part | Task | Main code |
|---|---|---|
| **A** | Autonomous **wall following** around a closed area | [`follower.py`](catkin_ws/src/robo2_mobile/scripts/follower.py) |
| **B** | **Localization** with an **Extended Kalman Filter** that fuses sonar and IMU measurements | [`ekf_localization.py`](catkin_ws/src/robo2_mobile/scripts/ekf_localization.py) |

## Part A: Wall following

The robot starts at an initial orientation that depends on the team's student IDs (≈ 1.575 rad) and moves counter-clockwise along the walls, keeping them on its right. The controller is a **3-state machine**:

1. **Initial stage**: drive straight until the front sonar detects a wall
2. **Rotation stage**: rotate until the robot is aligned with the new wall
3. **Forward stage (wall following)**: a PD controller on the distance from the wall and on the alignment error, computed from the side and diagonal sonars, keeps the robot at the desired distance while moving forward

## Part B: EKF localization

The robot moves inside a known square arena with a random-walk controller ([`random_walker.cpp`](catkin_ws/src/robo2_mobile/src/random_walker.cpp)), and its pose `(x, y, θ)` is estimated online by an Extended Kalman Filter:

- **Prediction** from a motion model driven by the IMU linear acceleration and angular velocity
- **Update** with the sonar distances to the known walls and the IMU yaw
- The estimate is published on `/ekf_odom` and compared with the simulator's ground truth (`/true_odom`, republished by [`true_odom_repub.cpp`](catkin_ws/src/robo2_mobile/src/true_odom_repub.cpp))
- [`analyze.py`](catkin_ws/src/robo2_mobile/scripts/analyze.py) plots the true vs. estimated trajectory and the position error, and computes the RMSE

A recorded run is included as [`localization_run.bag`](catkin_ws/localization_run.bag).

## Repository structure

```
catkin_ws/
├── localization_run.bag            # recorded EKF run (Part B)
└── src/
    ├── mymobibot/                  # robot model, controllers & Gazebo worlds (provided by the course)
    │   ├── mymobibot_description/  # URDF / xacro
    │   ├── mymobibot_control/      # ros_control configuration
    │   └── mymobibot_gazebo/       # worlds & launch files
    └── robo2_mobile/               # our package
        ├── launch/                 # mobile_partA.launch, ekf.launch, random_walk.launch
        ├── scripts/                # follower.py, ekf_localization.py, analyze.py
        ├── src/                    # random_walker.cpp, true_odom_repub.cpp
        └── rviz/
docs/
├── report_partA_wall_following.pdf
└── report_partB_ekf_localization.pdf
```

## Requirements

- Ubuntu 20.04 with **ROS Noetic** and Gazebo
- `ros_control`, `gazebo_ros_control`, Eigen3
- Python 3 with `numpy`, `matplotlib`, `pandas`

## Build

```bash
cd catkin_ws
catkin_make
source devel/setup.bash
```

## Run

**Part A: wall following**

```bash
roslaunch mymobibot_gazebo mymobibot_world_wf.launch
roslaunch robo2_mobile mobile_partA.launch
```

**Part B: EKF localization** (starts Gazebo, the random walker, the EKF, RViz and a rosbag recorder)

```bash
roslaunch robo2_mobile ekf.launch
```

> The bag recorder in `ekf.launch` writes to a path from our setup (`/media/giorgos/Windows/localization_run`); change its `-O` argument before running.

**Analysis of a recorded run**

```bash
cd catkin_ws/src/robo2_mobile/scripts
./extract_and_analyze.sh
```

## Reports

Full theory, controller and filter design, and results (in Greek): [Part A](docs/report_partA_wall_following.pdf) · [Part B](docs/report_partB_ekf_localization.pdf)

## Credits

- The `mymobibot` robot model and simulation package is provided by the course ([oikonpar/mymobibot](https://github.com/oikonpar/mymobibot)).
- Developed by Team 33:
  - Georgios Tzamouranis (03121141)
  - Nikolaos Katsaidonis (03121868)
  - Kyriakos Katsiadramis (03121132)
