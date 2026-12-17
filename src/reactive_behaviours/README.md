# reactive_behaviours: wander, follow walls, avoid obstacles

A reactive controller that switches between three LiDAR-driven behaviours by priority:

1. **Obstacle avoidance:** entered when the front distance drops below 0.4 m and held until it clears 0.6 m. The gap between the two thresholds (hysteresis) stops the robot flickering between states.
2. **Wall following:** keeps a wall parallel on the left or right when one is within 0.75 m.
3. **Random walk:** explores open space otherwise.

LiDAR sectors are median-filtered to suppress outliers. Each behaviour lives in its own class (`ObstacleAvoidance`, `WallFollowing`, `RandomWalk`) and is reset when the controller leaves or enters it.

```bash
ros2 run reactive_behaviours reactive_controller
```
