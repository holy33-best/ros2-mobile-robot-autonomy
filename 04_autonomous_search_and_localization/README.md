# Autonomous Search and Localization

**Goal:** within 5 minutes, autonomously explore an arena, detect targets marked with ArUco **ID 10**, transform their positions into the map frame with **TF2**, navigate with **Nav2** to stop **0.5 m** from each one, report it as an **RViz2 marker**, and never approach or report the same target twice, all without collisions and without hard-coded target locations.

| File | Responsibility |
|------|----------------|
| `treasure_hunt_node.py` | Main node: mission state machine, 300 s limit, RViz2 markers |
| `configuration.py` | Tunable parameters (angle/range limits, timeouts, approach distance, sweep speed) |
| `exploration.py` | Zone-based exploration: scores viewpoints by visible unobserved cells (ray casting) minus travel cost; observes unreachable rooms through openings |
| `navigation.py` | Asynchronous Nav2 `NavigateToPose` action client |
| `image_node.py` | ArUco detection, TF2 localization at the image timestamp with angle/range gates, in-place camera sweep |
| `treasure_tracker.py` | Confirmation, position-based deduplication (0.5 m radius), treasure status lifecycle |
| `scan_approach.py` | Scan → approach → verify coordinator with explicit timeouts and a final distance check |
| `eval_01`–`eval_04` | Evaluation runner, telemetry, live monitoring dashboard, offline graphs and summaries |

**Results in simulation:** a typical run detected 5 treasures and completed 4 in 283 s (the fifth was behind a doorway too narrow to enter). Across five test runs, all 13 accepted approaches stopped 0.44–0.74 m from the target, with no duplicate reports.

**How to run:**
```bash
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=<path/to/map.yaml>
ros2 run treasure_hunt treasure_hunt
```
