# treasure_hunt: autonomous exploration and target localisation

See the [main README](../../README.md#featured-project-autonomous-treasure-hunt) for the full description, architecture and results.

| File | Responsibility |
|------|----------------|
| `treasure_hunt_node.py` | Mission state machine, 300 s time limit, RViz2 markers |
| `configuration.py` | All tunable parameters in one place |
| `exploration.py` | Zone-based viewpoint selection and coverage tracking |
| `navigation.py` | Asynchronous Nav2 `NavigateToPose` client |
| `image_node.py` | ArUco detection, time-consistent TF2 localisation, camera sweep |
| `treasure_tracker.py` | Confirmation, spatial de-duplication, treasure status |
| `scan_approach.py` | Scan → approach → verify coordinator with timeouts |
| `eval_01`–`eval_04` | Evaluation runner, telemetry, live monitor, offline graphs |

```bash
ros2 run treasure_hunt treasure_hunt     # run the mission
ros2 run treasure_hunt evaluation        # run the mission and record telemetry
ros2 run treasure_hunt graphing <folder> # plot a recorded run
```
