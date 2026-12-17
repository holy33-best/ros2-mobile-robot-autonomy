# Autonomous Mobile Robotics with ROS 2 and TurtleBot3

Four hands-on robotics experiments with a TurtleBot3 in Gazebo simulation, using **ROS 2 Humble** and Python (`rclpy`). Each one builds on the last, from basic motion control to a fully autonomous treasure-hunting robot.

| Experiment | Goal | Key techniques |
|-----------|------|----------------|
| [Practical 1: Motion Control](practical_1) | Drive a square with 1 m sides | `/cmd_vel` Twist commands, open-loop vs closed-loop control, `/odom`, quaternion → Euler |
| [Practical 2: Behavioural Robotics](practical_2) | Explore safely with reactive behaviours | LiDAR `LaserScan`, obstacle avoidance, wall following, random walk, finite state machine |
| [Practical 3: Perception](practical_3) | Navigate by reading ArUco marker signs | OpenCV ArUco detection, camera pose estimation, marker confirmation, rosbag2 plotting |
| [Practical 4: Treasure Hunt](practical_4) | Autonomously find, localise and approach treasures in 5 minutes | Nav2 action client, TF2, zone-based exploration, RViz2 markers, evaluation tooling |

## Repository structure

```
practical_1/   motion control (open loop and closed loop)
practical_2/   reactive behaviours + state machine
practical_3/   ArUco perception + marker-guided navigation
practical_4/   autonomous treasure hunt
```

Each folder holds the Python modules of one ROS 2 `ament_python` package. To run one, place it in a package of the same name in your workspace (`ros2 pkg create --build-type ament_python <name>`), add the entry points to `setup.py`, then `colcon build` and `ros2 run`.

## Requirements

Ubuntu 22.04, ROS 2 Humble, Gazebo, TurtleBot3 packages (`turtlebot3_gazebo`, `turtlebot3_navigation2`), Nav2, OpenCV with ArUco, NumPy, SciPy, Matplotlib.

## Team

These experiments were developed in a team. Practical 4 was built together with **Cristoval Sasono**, who wrote the exploration, navigation and evaluation modules. Practical 3 includes contributions from **Myo**. Authorship is also noted in the source files.

## Acknowledgements

Experiment briefs, simulation worlds and starter code snippets are adapted from the open [RobotTeaching](https://github.com/RobotTeaching) materials (CC BY-NC 4.0).
