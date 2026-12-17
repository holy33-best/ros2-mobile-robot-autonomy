# Mobile Robot Autonomy with ROS 2

**From feedback control to autonomous search and localization**: four progressively harder autonomy projects on a TurtleBot3, built with **ROS 2 Humble**, **Nav2**, **TF2**, **OpenCV** and **Gazebo**, and tested in simulation and on a physical robot.

<p align="center"><img src="media/real_robot_square.gif" width="300" alt="Physical TurtleBot3 running the closed-loop square controller"><br><em>Physical TurtleBot3 running the odometry feedback controller (5× speed)</em></p>

## Highlights

- **Autonomous search and localization:** localized and approached 4 of 5 targets in 283 s with no duplicate detections. All 13 accepted approaches across five test runs stopped 0.44–0.74 m from a 0.5 m target.
- **Time-consistent perception:** camera detections are transformed into the map frame with TF2 at the image timestamp, then filtered by viewing-angle and range gates.
- **Information-driven exploration:** viewpoints are scored by ray-cast visibility of unobserved cells against travel cost, with asynchronous Nav2 goals and timeouts so the robot never stalls.
- **Systematic evaluation:** custom telemetry, live monitoring and offline analysis tools, plus a one-factor parameter study of the perception thresholds.

## Projects

| # | Project | What the robot does | Key techniques |
|---|---------|---------------------|----------------|
| 01 | [Odometry Feedback Control](01_odometry_feedback_control) | Drives a precise 1 m square, on a real robot and in simulation | `/cmd_vel`, open-loop vs closed-loop control, odometry, quaternion → yaw |
| 02 | [LiDAR Reactive Navigation](02_lidar_reactive_navigation) | Explores safely by avoiding obstacles, following walls and wandering | LiDAR processing, median filtering, finite state machine, hysteresis |
| 03 | [Vision-Guided Navigation](03_vision_guided_navigation) | Solves a maze by reading ArUco marker signs | OpenCV ArUco detection, 3D pose estimation, detection confirmation, rosbag2 analysis |
| 04 | [Autonomous Search and Localization](04_autonomous_search_and_localization) | Explores an unknown layout, finds targets, localizes them on a map and approaches each one | Nav2 action client, TF2, ray-cast exploration, RViz2 markers, telemetry |

## Repository structure

```
01_odometry_feedback_control/          open-loop and closed-loop motion control
02_lidar_reactive_navigation/          obstacle avoidance, wall following, random walk + state machine
03_vision_guided_navigation/           ArUco detection + marker-guided maze navigation
04_autonomous_search_and_localization/ exploration, target localization and approach
media/                                 demo recordings
```

Each folder holds the Python modules of one ROS 2 `ament_python` package (package names: `motion_control`, `reactive_behaviors`, `aruco_perception`, `treasure_hunt`). To run one, create a package with that name (`ros2 pkg create --build-type ament_python <name>`), copy the modules in, add the entry points to `setup.py`, then `colcon build` and `ros2 run`.

## Tech stack

ROS 2 Humble · Python (`rclpy`) · Nav2 · TF2 · OpenCV · NumPy · SciPy · Matplotlib · Gazebo · RViz2 · rosbag2 · TurtleBot3 (Waffle / Burger)
