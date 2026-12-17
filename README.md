# Autonomous Mobile Robotics with ROS 2 and TurtleBot3

Four ROS 2 projects that build up, step by step, from basic motion control to a fully autonomous **treasure-hunting robot** that explores an indoor arena, finds visual targets with its camera, localises them on a map and drives up to each one, all within five minutes.

All projects run on a simulated TurtleBot3 in Gazebo with **ROS 2 Humble**, written in Python with `rclpy`.

| # | Package | What the robot does | Key techniques |
|---|---------|---------------------|----------------|
| 1 | [`motion_control`](src/motion_control) | Drives a 1 m square | Velocity commands, open-loop timing vs closed-loop odometry feedback, quaternion → yaw |
| 2 | [`reactive_behaviours`](src/reactive_behaviours) | Wanders, follows walls and avoids obstacles | LiDAR processing, median filtering, priority-based behaviour arbitration, hysteresis |
| 3 | [`aruco_perception`](src/aruco_perception) | Reads ArUco "road signs" and obeys them | OpenCV ArUco detection, pose estimation, multi-frame confirmation, rosbag2 analysis |
| 4 | [`treasure_hunt`](src/treasure_hunt) | Autonomously explores, finds and approaches treasures | Nav2 action client, TF2 time-consistent localisation, ray-cast viewpoint scoring, state machines, telemetry |

---

## Featured project: Autonomous Treasure Hunt

The robot has five minutes to explore a partly known arena, find every treasure marked with **ArUco ID 10**, report each one's map position in RViz2 and stop about **0.5 m** from it, without collisions or duplicate reports.

<p align="center"><img src="docs/treasure_hunt/architecture.png" width="560" alt="System architecture"></p>

**How it works**

- **Exploration:** the map is split into seven zones. Candidate viewpoints on a 0.5 m grid are scored by how many unobserved cells they can see (ray casting) minus a travel-cost penalty. Rooms that cannot be entered are observed from a neighbouring zone through an opening.
- **Navigation:** an asynchronous Nav2 `NavigateToPose` client. Goals that fail or time out are marked unreachable, so the robot never waits indefinitely.
- **Perception:** each camera frame is processed once. The marker pose is transformed into the `map` frame with TF2 **at the image timestamp**, not the latest transform, and then has to pass three ordered gates: transform available → viewing angle ≤ θ<sub>max</sub> → range ≤ d<sub>max</sub>. Every rejection reason is counted.
- **Treasure tracking:** all treasures share one ID, so they are told apart by position (0.5 m merge radius). Each treasure moves through `detected → approaching → completed / unreachable`, so it is approached at most once.
- **Scan and approach:** at each viewpoint the robot spins in place (odometry-integrated sweep), stops as soon as a treasure is confirmed, drives to 0.5 m in front of it, waits for localisation to settle and verifies the final distance.
- **Evaluation tooling:** a runner, a live monitor and offline graphing record telemetry, events and parameters for every run.

**Results (simulation)**

| | |
|---|---|
| Typical run | 5 treasures detected, 4 completed, 1 detected but unreachable (narrow doorway) in 283 s |
| Stopping accuracy | 13 accepted approaches across five runs ended 0.44–0.74 m from the target (mean 0.58 m) |
| Duplicate reports | none observed |

<p align="center">
<img src="docs/treasure_hunt/r0_coverage.png" width="420" alt="Coverage map and trajectory">
<img src="docs/treasure_hunt/r0_approach.png" width="380" alt="Final approach distances">
</p>

**Parameter study.** I ran a one-factor study of the two vision thresholds (θ<sub>max</sub> = 20°, 40°, 60°; d<sub>max</sub> = 2.0, 4.5, 6.0 m). A 20° angle limit rejected 75% of usable observations and a 2.0 m range limit rejected markers at 2.2 m, while relaxing either threshold produced no duplicate reports. The largest source of lost detections, however, was transform delay rather than either threshold, which points to TF availability and navigation reliability as the next things to improve.

<p align="center"><img src="docs/treasure_hunt/observation_outcomes.png" width="480" alt="Outcome of every raw marker observation"></p>

**My role:** I designed and wrote the perception and decision-making side: `image_node.py` (ArUco detection, TF2 localisation, camera sweep), `treasure_tracker.py` and `scan_approach.py`, plus their integration hooks, and I ran the parameter study. Exploration, navigation and the evaluation tooling were written by my teammate (see Team below).

---

## Repository structure

```
src/
├── motion_control/        # Project 1: square driving
├── reactive_behaviours/   # Project 2: reactive behaviours
├── aruco_perception/      # Project 3: ArUco-guided navigation
└── treasure_hunt/         # Project 4: autonomous treasure hunt
docs/treasure_hunt/        # figures used in this README
```

Each folder under `src/` is an `ament_python` package.

## Getting started

**Requirements:** Ubuntu 22.04, ROS 2 Humble, Gazebo, the TurtleBot3 packages (`turtlebot3`, `turtlebot3_simulations`, `turtlebot3_navigation2`), Nav2, OpenCV with the ArUco module, NumPy, SciPy and Matplotlib.

```bash
mkdir -p ~/ros2_ws && cd ~/ros2_ws
git clone https://github.com/holy33-best/turtlebot3-ros2-autonomy.git
mv turtlebot3-ros2-autonomy/src . && rm -rf turtlebot3-ros2-autonomy
colcon build --symlink-install
source install/setup.bash
export TURTLEBOT3_MODEL=waffle
```

Launch a TurtleBot3 Gazebo world first, then run one of the nodes:

```bash
ros2 run motion_control closed_loop_square
ros2 run reactive_behaviours reactive_controller
ros2 run aruco_perception marker_guided_controller
```

For the treasure hunt, start Nav2 with the world's map, then run the controller, or run it through the evaluation runner to record telemetry:

```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=<path/to/map.yaml>
ros2 run treasure_hunt treasure_hunt
# or: ros2 run treasure_hunt evaluation
```

The Gazebo worlds with ArUco markers and their maps are not included in this repository. Any TurtleBot3 world with 200 mm `DICT_4X4_50` markers (ID 10 for treasures, IDs 0–3 for signs) and a matching occupancy map will work.

## Team

These were team projects. The treasure hunt was built with **Cristoval Sasono**, who wrote the exploration, navigation and evaluation-tooling modules. The ArUco perception project includes contributions from **Myo**. Authorship is also noted in the source files.

## Acknowledgements

Simulation environments and the starter TF2 transformation snippet were adapted from the open [RobotTeaching](https://github.com/RobotTeaching) teaching materials, licensed under [CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/).
