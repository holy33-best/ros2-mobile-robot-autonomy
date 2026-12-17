# How to run (ROS 2 Humble, TurtleBot3 simulation):
#   1. Launch a TurtleBot3 Gazebo world that contains ArUco-marked treasures.
#   2. Launch Nav2 with the matching map:
#        ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=<path/to/map.yaml>
#   3. If the camera only publishes raw images, republish a compressed stream:
#        ros2 run image_transport republish raw compressed --ros-args \
#          -r in:=/camera_depth/image_raw -r out/compressed:=/camera_depth/image_raw/compressed
#   4. ros2 run treasure_hunt treasure_hunt

import math
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker

from .navigation import Navigation
from .image_node import ArucoVision, CameraSweep
from .scan_approach import ScanApproach
from .treasure_tracker import TreasureTracker

from . import scan_approach
from . import image_node

from .eval_02_telemetry import Telemetry

# from tf2_ros import TransformException

from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from .exploration import Exploration_V1, Exploration_V2

# Mission configuration.
TIME_LIMIT = 300 # In seconds

# Treasure detection and approach parameters.
MAX_MARKER_ANGLE_DEG = 60
MAX_DETECT_DISTANCE = 4.5
CONFIRM_TICKS = 1
SAME_DIST = 0.5
SWEEP_SPEED = 0.8
APPROACH_DIST = 0.5

EXPLORATION_TIMEOUT = 20.0 # So that it doesn't get stuck trying to get to a hard viewpoint

class TreasureHuntController(Node):

    def __init__(self):
        super().__init__('treasure_hunt')

        # Navigation and mission state.
        self.navigation = Navigation(self)
        self.state = 'initialising'
        # self.test_goal = (3.0, 0.0, 0.0)
        #self.exploration = Exploration_V1()

        # Vision and treasure tracking.
        self.vision = ArucoVision(self)
        self.tracker = TreasureTracker(treasure_id=10)
        self._last_vision_frame = 0
        self.viewpoint_position = None
        self.navigation_start_time = None
        self.exploration_timed_out = False
        
        # Scanning and treasure approach.
        self.sweep = CameraSweep(self)
        self.hunt = ScanApproach(self, self.navigation, self.vision, self.sweep, self.tracker)

        # Mission timing and termination.
        self.start_time = None
        self.summary_logged = False
        self.finish_time = None
        self.last_cancel_try = None

        # Apply experimental parameters.
        self.vision.max_marker_angle = math.radians(MAX_MARKER_ANGLE_DEG)
        self.vision.max_detect_distance = MAX_DETECT_DISTANCE
        self.tracker.confirm_ticks = CONFIRM_TICKS
        self.tracker.same_dist = SAME_DIST
        self.tracker.approach_dist = APPROACH_DIST
        self.sweep.speed = SWEEP_SPEED

        self.get_logger().info(
            f"Test settings: angle={MAX_MARKER_ANGLE_DEG} deg, "
            f"confirm={CONFIRM_TICKS}, same_dist={SAME_DIST}, "
            f"speed={SWEEP_SPEED}, approach={APPROACH_DIST}, "
            f"max_distance={MAX_DETECT_DISTANCE}"
        )

        # RViz treasure visualisation.
        self.marker_pub = self.create_publisher(Marker, '/treasure_markers', 10)

        # Controller timers.
        self.vision_timer = self.create_timer(0.1, self.update_treasures)
        self.marker_timer = self.create_timer(1.0, self.publish_markers)
        # self.timer = self.create_timer(0.1, self.test_control_loop)
        self.timer = self.create_timer(0.1, self.control_loop)
        
        # Exploration_V2 initializations
        self.exploration = Exploration_V2()

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        self.map_subscription = self.create_subscription(
            OccupancyGrid, '/map', self.exploration.update_map, map_qos
        )

        self.costmap_subscription = self.create_subscription(
            OccupancyGrid, '/global_costmap/costmap', self.exploration.update_costmap, map_qos
        )
        
        # Evaluation infrastructure.
        self.telemetry = Telemetry(self)
        self.telemetry_timer = self.create_timer(0.5, self.telemetry.publish)

        self.get_logger().info("Treasure hunt controller initialised.")
        
    def get_configuration(self):
        exploration_parameters = [
            'cell_spacing',
            'viewpoint_spacing',
            'observation_range',
            'camera_fov',
            'coverage_threshold',
            'max_navigation_cost',
            'distance_weight',
            'minimum_gain',
            'max_attempts_per_zone',
            'max_boundary_attempts',
            'boundary_viewpoint_spacing',
            'minimum_opening_width',
            'boundary_check_depth',
            'boundary_min_distance',
            'boundary_max_distance',
            'boundary_lateral_range',
            'boundary_sweep_angle'
        ]

        return {
            'mission': {
                'time_limit': TIME_LIMIT,
                'exploration_timeout': EXPLORATION_TIMEOUT,
                'use_sim_time': self.get_parameter('use_sim_time').value
            },

            'vision': {
                'marker_size': image_node.MARKER_SIZE_M,
                'max_marker_angle_deg': math.degrees(self.vision.max_marker_angle),
                'max_detect_distance': self.vision.max_detect_distance
            },

            'treasure_tracker': {
                'treasure_id': self.tracker.treasures_id,
                'confirm_ticks': self.tracker.confirm_ticks,
                'same_dist': self.tracker.same_dist,
                'approach_dist': self.tracker.approach_dist
            },

            'scanning': {
                'sweep_speed': self.sweep.speed,
                'sweep_start_timeout': scan_approach.SWEEP_START_TIMEOUT,
                'scan_timeout': scan_approach.SCAN_TIMEOUT
            },

            'approach': {
                'send_timeout': scan_approach.APPROACH_SEND_TIMEOUT,
                'approach_timeout': scan_approach.APPROACH_TIMEOUT,
                'min_approach_dist': scan_approach.MIN_APPROACH_DIST,
                'max_approach_dist': scan_approach.MAX_APPROACH_DIST,
                'verification_wait': scan_approach.VERIFICATION_WAIT
            },

            'exploration': {
                'algorithm': type(self.exploration).__name__,
                **{
                    name: getattr(self.exploration, name)
                    for name in exploration_parameters
                }
            }
        }
        
    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9
    
    def finish_mission(self, reason):
        """Stop mission activities and initiate safe termination."""

        if self.state == 'finished':
            return

        self.get_logger().info(reason)
        self.telemetry.event('mission_finished', reason=reason)

        self.finish_time = self.now_sec()
        self.state = 'finished'

        # Stop direct rotational movement.
        if self.sweep.active:
            self.sweep.stop()

        # Cancel active or pending Nav2 goals.
        if self.navigation.status in ('pending', 'navigating', 'canceling'):
            self.navigation.cancel_goal()
            self.last_cancel_try = self.now_sec()
            
    
    def handle_finished(self):
        """Wait for navigation termination and record the final summary."""

        if self.navigation.status in ('pending', 'navigating', 'canceling'):

            now = self.now_sec()

            if self.last_cancel_try is None or now - self.last_cancel_try >= 1.0:
                self.navigation.cancel_goal()
                self.last_cancel_try = now
            return

        # Publish zero velocity once Nav2 is no longer active.
        if not self.summary_logged:
            self.sweep.stop()
            self.log_summary()
            self.summary_logged = True
            self.telemetry.publish()

    def log_summary(self):
        states = self.tracker.states
        end_time = self.finish_time if self.finish_time is not None else self.now_sec()
        elapsed = 0.0 if self.start_time is None else end_time - self.start_time

        self.get_logger().info(
            f"SUMMARY: time={elapsed:.0f}s | "
            f"treasures={len(states)} | "
            f"completed={states.count('completed')} | "
            f"unreachable={states.count('unreachable')} | "
            f"viewpoints visited={len(self.exploration.visited)} | "
            f"viewpoints unreachable={len(self.exploration.unreachable)} | "
            f"scans interrupted={self.hunt.interrupted_count} | "
            f"marker IDs seen={sorted(self.vision.seen_marker_ids)}"
        )
        
    def get_robot_position(self):
        return self.vision.robot_xy()   # Now taken care of by robot_pos() from image_node.py
        
    def log_progress(self):
        progress = self.exploration.get_progress()

        coverage = " | ".join(f"Z{zone_id}: {value:.1f}%" for zone_id, value in progress.items())

        self.get_logger().info(coverage)

        self.get_logger().info(
            f"Visited: {len(self.exploration.visited)} | "
            f"Unreachable: {len(self.exploration.unreachable)}"
    )

    def update_treasures(self):
        if self.state == 'finished':
            return
        
        # Feed fresh vision observations into TreasureTracker.
        if self.vision.frame_index == self._last_vision_frame:
            return

        # Prevent processing the same camera frame twice.
        self._last_vision_frame = self.vision.frame_index

        for x, y in self.tracker.update(self.vision.map_markers):
            self.get_logger().info(f"New treasure detected at map = ({x:.2f}, {y:.2f})")
            self.telemetry.event('treasure_detected', x=float(x), y=float(y))

    def publish_markers(self):
        # Publish confirmed treasure positions to RViz.
        stamp = self.get_clock().now().to_msg()

        for marker in self.tracker.markers(stamp):
            self.marker_pub.publish(marker)
            

    def control_loop(self):

        if self.state == 'finished':
            self.handle_finished()
            return

        # Mission time limit.
        if (TIME_LIMIT is not None and self.start_time is not None and self.now_sec() - self.start_time >= TIME_LIMIT):

            self.finish_mission("Time limit reached, stopping.")
            return

        if self.state == 'initialising':

            if (self.navigation.is_available()
                and self.get_robot_position() is not None
                and self.exploration.is_ready()
                and self.vision.is_ready()):

                self.state = 'ready'
                self.start_time = self.now_sec()
                self.get_logger().info("Nav2, localisation, costmaps and vision ready.")

        elif self.state == 'ready':

            position = self.get_robot_position()

            if position is None:
                return

            robot_x, robot_y = position

            viewpoint = self.exploration.select_next(robot_x, robot_y)

            if viewpoint is None:
                self.finish_mission("Exploration finished.")
                return

            if self.navigation.send_goal(viewpoint.x, viewpoint.y, viewpoint.yaw):
                self.navigation_start_time = self.now_sec()
                self.exploration_timed_out = False
                self.state = 'navigating'
                self.get_logger().info(f"Navigating to {viewpoint.id}")

        elif self.state == 'navigating':

            if self.navigation.status == 'succeeded':

                position = self.get_robot_position()

                if position is None:
                    return

                self.viewpoint_position = position
                viewpoint = self.exploration.active_viewpoint

                sweep_angle = viewpoint.sweep_angle if viewpoint is not None else 2.0 * math.pi

                self.get_logger().info(f"Starting camera sweep: {math.degrees(sweep_angle):.1f} degrees")

                self.hunt.start(sweep_angle)
                self.state = 'hunting'

            elif self.navigation.status == 'failed':
                self.exploration.mark_unreachable()
                self.state = 'ready'
                self.log_progress()

            elif self.navigation.status == 'canceled':

                if self.exploration_timed_out:
                    self.exploration.mark_unreachable()
                else:
                    self.exploration.release_active()

                self.state = 'ready'
                self.log_progress()
                
            elif self.navigation.status in ('pending', 'navigating'):

                elapsed = self.now_sec() - self.navigation_start_time

                if elapsed >= EXPLORATION_TIMEOUT:

                    if not self.exploration_timed_out:
                        self.get_logger().warn("Exploration goal timed out.")
                        self.exploration_timed_out = True

                    self.navigation.cancel_goal()

        elif self.state == 'hunting':

            if self.hunt.step():

                if self.hunt.scan_pose is not None:
                    x, y, yaw = self.hunt.scan_pose
                    self.exploration.mark_visited(x, y, yaw, self.hunt.scan_angle)

                else:
                    x, y = self.viewpoint_position
                    self.exploration.mark_visited(x, y, 0.0, 0.0)

                self.viewpoint_position = None
                self.log_progress()
                self.state = 'ready'

    # def test_control_loop(self):
    #     # Initial navigation test using Nav2.
    #     if self.state == 'initialising':
    #         if self.navigation.is_available():
    #             self.state = 'ready'
    #             self.get_logger().info("Nav2 is available. Ready for navigation.")

    #     elif self.state == 'ready':
    #         x, y, yaw = self.test_goal

    #         if self.navigation.send_goal(x, y, yaw):
    #             self.state = 'navigating'
    #             self.get_logger().info(f"Sending test goal: x={x}, y={y}, yaw={yaw}")

    #     elif self.state == 'navigating':
    #         if self.navigation.status == 'succeeded':
    #             self.state = 'finished'
    #             self.get_logger().info("Test navigation completed successfully.")

    #         elif self.navigation.status == 'failed':
    #             self.state = 'finished'
    #             self.get_logger().warn("Test navigation failed.")

    #         elif self.navigation.status == 'canceled':
    #             self.state = 'finished'
    #             self.get_logger().info("Test navigation was canceled.")

import signal
import time

from rclpy.signals import SignalHandlerOptions

def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    mt = TreasureHuntController()
    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    try:
        while rclpy.ok():
            rclpy.spin_once(mt, timeout_sec=0.1)

            if stop_requested:
                mt.finish_mission("Manual termination requested.")

                deadline = time.monotonic() + 5.0

                while rclpy.ok() and not mt.summary_logged and time.monotonic() < deadline:
                    rclpy.spin_once(mt, timeout_sec=0.1)

                break

    finally:
        mt.sweep.stop()
        mt.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
