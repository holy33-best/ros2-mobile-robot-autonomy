# ArUco Perception

**Goal:** extend the reactive robot with a camera so that it detects ArUco markers and obeys them as road signs, while LiDAR safety always keeps priority.

| Marker ID | Action |
|-----------|--------|
| 1 | Turn left 90° |
| 2 | Turn right 90° |
| 3 | Turn around (dead end) |
| 4 | Exit |

| File | Role |
|------|------|
| `image_node.py` | Detects `DICT_4X4_50` markers (200 mm) in the compressed camera stream, estimates pose and distance, and handles the marker actions |
| `marker_guided_controller.py` | State machine combining marker approach/turns with obstacle avoidance, wall following and random walk. A marker is acted on only after several consecutive stable detections, and a 3 s cooldown stops the same sign from triggering twice |
| `graphing.py` | Reads a recorded rosbag2 file and plots the commanded linear and angular velocity over time |
| `obstacle_avoidance.py`, `wall_following.py`, `random_walk.py` | Reactive behaviours reused from the reactive behaviours project |
