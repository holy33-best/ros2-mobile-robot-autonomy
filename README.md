# Autonomous Mobile Robotics with ROS 2 and TurtleBot3

Four hands-on robotics projects with a TurtleBot3 in Gazebo simulation, using **ROS 2 Humble** and Python (`rclpy`). Each project builds on the last, from basic motion control to a fully autonomous treasure-hunting robot.

| Project | Goal | Key techniques |
|-----------|------|----------------|
| [Motion Control](motion_control) | Drive a square with 1 m sides | `/cmd_vel` Twist commands, open-loop vs closed-loop control, `/odom`, quaternion → Euler |
| [Reactive Behaviours](reactive_behaviours) | Explore safely with reactive behaviours | LiDAR `LaserScan`, obstacle avoidance, wall following, random walk, finite state machine |
| [ArUco Perception](aruco_perception) | Traverse a maze by reading ArUco marker signs | OpenCV ArUco detection, camera pose estimation, marker confirmation, rosbag2 plotting |
| [Autonomous Treasure Hunt](treasure_hunt) | Autonomously find, localise and approach treasures in 5 minutes | Nav2 action client, TF2, zone-based exploration, RViz2 markers, evaluation tooling |

## Repository structure

```
motion_control/        open-loop and closed-loop square driving
reactive_behaviours/   obstacle avoidance, wall following, random walk + state machine
aruco_perception/      ArUco detection + marker-guided navigation
treasure_hunt/         autonomous exploration, treasure localisation and approach
```

Each folder holds the Python modules of one ROS 2 `ament_python` package. To run one, place it in a package of the same name in your workspace (`ros2 pkg create --build-type ament_python <name>`), add the entry points to `setup.py`, then `colcon build` and `ros2 run`.

## Requirements

Ubuntu 22.04, ROS 2 Humble, Gazebo, TurtleBot3 packages (`turtlebot3_gazebo`, `turtlebot3_navigation2`), Nav2, OpenCV with ArUco, NumPy, SciPy, Matplotlib.
