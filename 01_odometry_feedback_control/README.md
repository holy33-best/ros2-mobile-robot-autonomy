# Odometry Feedback Control

<img src="../media/real_robot_square.gif" width="280" align="right" alt="Real-robot demo">

**Goal:** drive the TurtleBot3 along a square with 1 m sides, first with open-loop control and then with closed-loop control.

| File | Approach |
|------|----------|
| `open_loop_square.py` | Publishes `Twist` messages on `/cmd_vel`. Each side and turn is timed: time = distance ÷ speed (1 m at 0.2 m/s) and angle ÷ angular speed (π/2 at 0.5 rad/s). Errors build up with every side. |
| `closed_loop_square.py` | Subscribes to `/odom`, converts the quaternion orientation to yaw with `quat_to_euler()`, and stops each side or turn when the measured distance or angle is reached. The control loop runs at 100 Hz for accuracy. |

Both nodes use a small `forward` ↔ `turn` state machine and stop after four sides.
