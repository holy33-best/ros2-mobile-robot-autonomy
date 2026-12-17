# motion_control: driving a square

Drives a TurtleBot3 along a 1 m × 1 m square with `/cmd_vel` and compares two control strategies.

| Node | Strategy |
|------|----------|
| `open_loop_square` | Timed motion: time = distance ÷ speed (1 m at 0.2 m/s), then a timed 90° turn. Simple, but errors build up with every side. |
| `closed_loop_square` | Uses `/odom` feedback: measures distance travelled and converts the odometry quaternion to yaw, so each side and each turn stop when the measured target is reached. A faster 100 Hz loop improves accuracy. |

Both nodes are small state machines (`forward` ↔ `turn`) that count sides and stop after four.

```bash
ros2 run motion_control open_loop_square
ros2 run motion_control closed_loop_square
```
