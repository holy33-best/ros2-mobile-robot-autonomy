# Vision-Guided Navigation

**Goal:** guide a robot through a maze using visual information. The maze contains ArUco fiducial markers that act as road signs. The robot detects them with its camera, estimates their 3D position from the known marker size and the calibrated camera, and changes its behaviour to follow them. When no marker is in view, it falls back on wall following, obstacle avoidance and random walk. No positions or movements are hard-coded.

| Marker ID | Command |
|-----------|---------|
| 0 | Approach this marker |
| 1 | Turn left |
| 2 | Turn right |
| 3 | Turn around (dead end) |
| 4 | Exit (stop) |

For markers 1–3 the robot first approaches the sign, performs the command at about 0.45 m from it, and then continues forward or returns to wall following.

| File | Role |
|------|------|
| `image_node.py` | Subscribes to the `CompressedImage` and `CameraInfo` topics, detects `DICT_4X4_50` markers (200 mm) with OpenCV, estimates each marker's pose and distance, and drives the approach and the turn for each command |
| `marker_guided_controller.py` | State machine combining marker approach and turns with obstacle avoidance, wall following and random walk. A marker is acted on only after several consecutive stable detections, the robot commits to one marker at a time, and a 3 s cooldown stops the same sign from triggering twice |
| `graphing.py` | Reads a recorded rosbag2 file and plots the commanded linear and angular velocity over time |
| `obstacle_avoidance.py`, `wall_following.py`, `random_walk.py` | Reactive behaviors reused from the LiDAR reactive navigation project |

**Skills:** OpenCV image processing, ROS 2 `CompressedImage` and `CameraInfo` messages, fiducial-marker pose estimation, and vision-driven behaviour switching.
