# Practical 2: Behavioural Robotics

**Goal:** let the robot explore safely using three reactive behaviours driven by LiDAR (`LaserScan`) data, combined by a finite state machine.

| File | Behaviour |
|------|-----------|
| `obstacle_avoidance.py` | Stops when an obstacle is close ahead and turns until the path is clear |
| `wall_following.py` | Detects a wall on the left or right and follows it at a safe distance with feedback control |
| `random_walk.py` | Drives a random distance forward, then turns a random angle in a random direction |
| `practical_2.py` | Main controller: sensor callbacks only process data and a timer callback runs the state machine |

**State machine priorities:** obstacle avoidance (enter below 0.4 m, leave above 0.6 m, so it does not flicker) → wall following (wall within 0.75 m) → random walk. LiDAR sectors are median-filtered, and each behaviour is reset on entry or exit.
