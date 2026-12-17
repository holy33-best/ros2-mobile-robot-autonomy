# aruco_perception: following ArUco road signs

Extends the reactive controller with camera perception. ArUco markers act as road signs that the robot detects, approaches and obeys:

| Marker ID | Action |
|-----------|--------|
| 1 | Turn left 90° |
| 2 | Turn right 90° |
| 3 | Turn around (dead end) |
| 4 | Exit |

- `image_node.py`: detects `DICT_4X4_50` markers in the compressed camera stream, estimates their pose and range, and transforms the marker position with TF2.
- `marker_guided_controller.py`: a marker is acted on only after it has been seen stably in front of the robot for several consecutive frames (about 0.5 s). After each instruction a 3 s cooldown stops the same sign from triggering twice. LiDAR obstacle avoidance always keeps priority.
- `graphing.py`: reads a recorded rosbag2 file and plots the commanded linear and angular velocity over time.

```bash
ros2 run aruco_perception marker_guided_controller
```
