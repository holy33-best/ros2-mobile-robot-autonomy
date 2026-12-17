"""Configuration for the robot. I could made this as the central but too much to change so is here just as a list."""

import math

# treasure_hunt_node.py
# Mission configuration and primary behavioural parameters

class MissionConfig:
    TIME_LIMIT = 300.0
    EXPLORATION_TIMEOUT = 20.0

    MAX_MARKER_ANGLE_DEG = 60
    MAX_DETECT_DISTANCE = 4.5
    CONFIRM_TICKS = 1
    SAME_DIST = 0.5
    SWEEP_SPEED = 0.8
    APPROACH_DIST = 0.5

    TREASURE_ID = 10

    CONTROL_INTERVAL = 0.1
    VISION_INTERVAL = 0.1
    MARKER_INTERVAL = 1.0


# exploration.py
# Zone-based exploration and raytracing

class ExplorationConfig:
    CELL_SPACING = 0.25
    VIEWPOINT_SPACING = 0.50

    OBSERVATION_RANGE = 1.50
    CAMERA_FOV = math.radians(60.0)

    COVERAGE_THRESHOLD = 0.80

    MAX_NAVIGATION_COST = 70
    DISTANCE_WEIGHT = 5.0
    MINIMUM_GAIN = 3

    MAX_ATTEMPTS_PER_ZONE = 3

    # Boundary exploration
    MAX_BOUNDARY_ATTEMPTS = 2
    BOUNDARY_VIEWPOINT_SPACING = 0.25
    MINIMUM_OPENING_WIDTH = 0.10
    BOUNDARY_CHECK_DEPTH = 0.15
    BOUNDARY_MIN_DISTANCE = 0.25
    BOUNDARY_MAX_DISTANCE = 1.00
    BOUNDARY_LATERAL_RANGE = 0.50
    BOUNDARY_SWEEP_ANGLE = math.radians(70)



# image_node.py
# Camera and ArUco configuration

class VisionConfig:
    MARKER_SIZE_M = 0.20

    CAMERA_FRAME = 'camera_rgb_optical_frame'
    MAP_FRAME = 'map'
    ROBOT_FRAME = 'base_link'

    DETECTION_INTERVAL = 0.1
    DISPLAY_INTERVAL = 0.5


# scan_approach.py
# Scanning, approach and verification

class ScanApproachConfig:
    SWEEP_START_TIMEOUT = 5.0
    SCAN_TIMEOUT = 20.0

    APPROACH_SEND_TIMEOUT = 5.0
    APPROACH_TIMEOUT = 25.0

    MIN_APPROACH_DIST = 0.30
    MAX_APPROACH_DIST = 1.00
    VERIFICATION_WAIT = 3.0


# eval_02_telemetry.py

class TelemetryConfig:
    PUBLISH_INTERVAL = 0.5


# eval_03_monitoring.py

class MonitoringConfig:
    REFRESH_INTERVAL = 0.5


# eval_04_graphing.py

class GraphingConfig:
    MAX_ANIMATION_FRAMES = 120
