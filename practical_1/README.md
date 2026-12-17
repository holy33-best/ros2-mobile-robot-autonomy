# Practical 1: Motion Control

**Goal:** drive the TurtleBot3 along a square with 1 m sides, first with open-loop control and then with closed-loop control.

| File | Approach |
|------|----------|
| `practical_1 open loop.py` | Publishes `Twist` messages on `/cmd_vel`. Each side and turn is timed: time = distance ÷ speed (1 m at 0.2 m/s) and angle ÷ angular speed (π/2 at 0.5 rad/s). Errors build up with every side. |
| `practical_1 close loop.py` | Subscribes to `/odom`, converts the quaternion orientation to yaw with `quat_to_euler()`, and stops each side or turn when the measured distance or angle is reached. The control loop runs at 100 Hz for accuracy. |

Both nodes use a small `forward` ↔ `turn` state machine and stop after four sides.
