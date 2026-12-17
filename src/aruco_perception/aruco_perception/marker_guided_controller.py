import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

import math

from .random_walk import RandomWalk
from .wall_following import WallFollowing
from .obstacle_avoidance import ObstacleAvoidance
from .image_node import ArucoVision, MarkerNavigation

from rclpy.qos import QoSProfile, ReliabilityPolicy


# This python script will be the main control script later.
class MarkerGuidedController(Node):

    def __init__(self):
        super().__init__('marker_guided_controller')
        
        self.random_walk = RandomWalk()
        self.wall_following = WallFollowing()
        self.obstacle_avoidance = ObstacleAvoidance()
        self.vision = ArucoVision(self)
        self.marker_navigation = MarkerNavigation()
        
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        
        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )
        
        self.subscription = self.create_subscription(
            LaserScan, 
            '/scan', 
            self.scan_callback, 
            qos_profile)
        
        # Odom Subscriber
        self.subscription2 = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            10) 
        
        self.subscription  # prevent unused variable warning
        self.subscription2  # prevent unused variable warning
        
        # Initial State
        self.state = 'random_walk'
        
        # Robot space
        self.x = None
        self.y = None
        self.yaw = None
        
        # For calculating distance for foward movement later
        self.start_x = None
        self.start_y = None
        
        # For rotation during turn movement later
        self.start_angle = None

        # LiDAR variables
        self.front_distance = None
        self.left_distance = None
        self.right_distance = None
        self.has_scan = None
        # For paralel wall fallowing
        self.front_left_distance = None     
        self.front_right_distance = None
        
        # Aruco variables
        self.last_marker_id = None
        self.active_marker_id = None
        
        self.marker_locked = False
        self.marker_lock_time = None
        self.marker_cooldown = 3.0 
        
         # Marker confirmation
        self.candidate_id = None
        self.candidate_count = 0
        self.confirm_ticks = 5                    # about 0.5 s of stable detection
        self.max_marker_angle = math.radians(20)  # ignore markers seen from the side
        self.target_last_seen = None
        self.waiting_since = None
        self.ignored_until = {}

        
    def quat_to_euler(self, q):
        # Helper for converting the odometry quaternion to yaw
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return yaw
    
    
    def calculate_median(self, values):
        # Helper function for median calculation
        if not values:
            return None

        sorted_values = sorted(values)
        n = len(sorted_values)
        mid = n // 2

        if n % 2 == 1:
            return sorted_values[mid]
        else:
            return (sorted_values[mid - 1] + sorted_values[mid]) / 2.0
    
    
    def update_state(self):
        front_distance = self.front_distance
        left_distance = self.left_distance
        right_distance = self.right_distance

        # Approach and turn are managed by timer_callback().
        if self.state in ("marker_approach", "marker_turn", "exit"):
            return
        confirmed_marker = self.confirm_marker() #edit by Myo

        # Keep the existing obstacle avoidance hysteresis.
        if self.state == "obstacle_avoidance" and front_distance < 0.6:
            new_state = "obstacle_avoidance"
        elif front_distance < 0.4:
            new_state = "obstacle_avoidance"

        # edit by Myo: If a marker is confirmed and the marker detection is not locked, transition to marker_approach state.
        elif confirmed_marker is not None and not self.marker_locked:
            new_state = "marker_approach"
            self.active_marker_id = confirmed_marker
            self.target_last_seen = self.get_clock().now().nanoseconds / 1e9
            self.waiting_since = None

        # Existing wall following and random walk conditions.
        elif ((left_distance is not None and left_distance < 0.75) or (right_distance is not None and right_distance < 0.75)):
            new_state = "wall_following"
        else:
            new_state = "random_walk"

        if new_state != self.state:
            self.get_logger().info(f"State changed: {self.state} -> {new_state}")

            if self.state == "obstacle_avoidance":
                self.obstacle_avoidance.reset()
            if self.state == "wall_following":
                self.wall_following.reset()
            if new_state == "random_walk":
                self.random_walk.reset()

            self.state = new_state

        # Debug
        self.get_logger().info(
            f"State: {self.state.upper()} | "
            f"Front: {front_distance:.2f}m | "
            f"Left: {f'{left_distance:.2f}m' if left_distance is not None else 'N/A'} | "
            f"Right: {f'{right_distance:.2f}m' if right_distance is not None else 'N/A'}"
        )


    #edit by Myo
    def confirm_marker(self):
        # Return an ID only if the same marker, roughly in front of the robot,
        # has been seen on several ticks in a row.
        now_s = self.get_clock().now().nanoseconds / 1e9
        candidates = []
        for mid, (dist, x) in self.vision.markers.items():
            if mid not in (0, 1, 2, 3, 4):
                continue
            if now_s < self.ignored_until.get(mid, 0.0):
                continue
            if abs(math.atan2(x, dist)) < self.max_marker_angle:
                candidates.append((dist, mid))

        seen_id = min(candidates)[1] if candidates else None

        if seen_id is None:
            self.candidate_id = None
            self.candidate_count = 0
        elif seen_id == self.candidate_id:
            self.candidate_count = min(self.candidate_count + 1, 10)
        else:
            self.candidate_id = seen_id
            self.candidate_count = 1

        if self.candidate_count >= self.confirm_ticks:
            return self.candidate_id
        return None
    
    
    # edit by Myo: Add a log for the confirmed marker ID if it exists.
    def lock_marker_detection(self):
    # Helper function to lock all marker instructions temporarily, not a particular ID.
        if self.active_marker_id is not None:
        # Ignore the marker we just handled for a while, so it is not triggered twice
            self.ignored_until[self.active_marker_id] = self.get_clock().now().nanoseconds / 1e9 + 6.0
            self.marker_locked = True
            self.marker_lock_time = self.get_clock().now()
            self.active_marker_id = None
            self.candidate_id = None
            self.candidate_count = 0
            self.marker_navigation.last_marker_x = None
            self.marker_navigation.last_marker_distance = None
    
    
    def timer_callback(self):
        
        msg = Twist()
        # Linear Component
        l = Vector3()
        # Angular Compionent
        a = Vector3()
        
         # Seppuku state
        if self.state == "exit":
            self.publisher_.publish(Twist())
            return
        
        # If statement for halt goes here
        if self.x is None or self.y is None or self.yaw is None:
            return
        
        # Only require a valid front LiDAR reading for obstacle detection.
        # Left and right readings can be None, allowing the robot to operate even when no walls are detected on either side.
        if self.front_distance is None:
            self.get_logger().info("No valid front LiDAR reading")
            self.publisher_.publish(Twist())
            return
        
        # Retrieve ArUco marker information
        marker_id = self.vision.marker_id
        marker_distance = self.vision.marker_distance
        marker_x = self.vision.marker_x
            
        # Detection logs 
        if marker_id != self.last_marker_id:
            if marker_id is not None:
                self.get_logger().info(f"Received marker {marker_id} at {marker_distance:.2f} m")
            self.last_marker_id = marker_id

        # Three-second cooldown after each successfully completed instruction.
        if self.marker_locked and self.marker_lock_time is not None:
            elapsed = (self.get_clock().now() - self.marker_lock_time).nanoseconds / 1e9
            if elapsed >= self.marker_cooldown:
                self.marker_locked = False
                self.marker_lock_time = None
                self.get_logger().info("Marker detection unlocked")

        self.update_state()

        # Priority 1: Marker Approach
        if self.state == "marker_approach":
            #  edit by Myo: Follow only the marker we committed to, not whichever is closest
            now_s = self.get_clock().now().nanoseconds / 1e9
            target = self.vision.markers.get(self.active_marker_id)
            if target is not None:
                marker_distance, marker_x = target
                self.target_last_seen = now_s
            else:
                marker_distance, marker_x = None, None

            l, a, status = self.marker_navigation.marker_approach(marker_distance, marker_x, self.front_distance)
            
            self.get_logger().info(
                f"Marker Id: {self.active_marker_id} |"
                f"Camera: {marker_distance} |"
                f"LiDAR: {self.front_distance} |"
                f"Status: {status}"
            )

            # edit by Myo: If the robot is waiting for the marker to appear, and it has been waiting for more than 3 seconds, give up and return to random walk.
            if status == "waiting":
                if self.waiting_since is None:
                    self.waiting_since = now_s
                elif now_s - self.waiting_since > 8.0:
                    self.get_logger().info("Marker lost, giving up approach")
                    self.waiting_since = None
                    self.lock_marker_detection()
                    self.state = "random_walk"
            else:
                self.waiting_since = None

            # LiDAR says we are at something, but the camera has not seen our target lately.
            # Do not trust it, and never exit on this.
            if status == "reached" and not (
                    self.target_last_seen is not None
                    and now_s - self.target_last_seen < 8):
                self.get_logger().info(f"Marker {self.active_marker_id} not confirmed, aborting")
                self.lock_marker_detection()
                self.state = "random_walk"


            elif status == "reached": #edit by Myo
                self.get_logger().info(f"Reached marker {self.active_marker_id}")

                # Marker 4: Seppuku
                if self.active_marker_id == 4:
                    self.get_logger().info("EXIT marker reached. Stopping robot.")
                    self.state = "exit"
                    l = Vector3()
                    a = Vector3()

                # Markers 1, 2, 3: Execute turning instructions
                elif self.marker_navigation.start_turn(self.active_marker_id, self.yaw):
                    self.state = "marker_turn"

                # Marker 0: Approach only
                else:
                    self.lock_marker_detection()
                    self.state = "random_walk"
        
        # Priority 2: Marker Turn
        elif self.state == "marker_turn":
            l, a, finished = self.marker_navigation.marker_turn(self.yaw)

            if finished:
                self.get_logger().info(f"Completed turn for marker {self.active_marker_id}")
                self.lock_marker_detection()
                self.state = "random_walk"  

        # Priority 3: Avoid obstacles
        elif self.state == "obstacle_avoidance":
            l, a = self.obstacle_avoidance.obstacle_avoidance(self.front_distance, self.left_distance, self.right_distance)
        
        #Priority 4: Follow the wall
        elif self.state == "wall_following":
            l, a = self.wall_following.wall_following(self.left_distance, self.right_distance, self.front_distance,  self.front_left_distance, self.front_right_distance, 0.1)
        
        #Priority 5: Randomly walk
        elif self.state == "random_walk":
            l, a = self.random_walk.random_walk(self.front_distance)
            
        # Priority 6: Seppuku
        elif self.state == "exit":
            l = Vector3()
            a = Vector3()
        
        msg.linear = l
        msg.angular = a
        
        self.publisher_.publish(msg)


    def scan_callback(self, msg):
        front = []
        left = []
        right = []
        front_left = []
        front_right = []
        
        front_has_inf = False
        
        for i, distance in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            degrees = math.degrees(angle) % 360
            
            if math.isinf(distance) and distance > 0:
                if degrees >= 330.0 or degrees <= 30.0:
                    front_has_inf = True
                continue

            if not (math.isfinite(distance) and msg.range_min <= distance <= msg.range_max and distance > 0):
                continue
                        
            # Front cone of 60 deg
            if degrees >= 330.0 or degrees <= 30.0:
                front.append(distance)
                
            # Left and right cone 
            if 85.0 <= degrees <= 95.0:
                left.append(distance)
            if 265.0 <= degrees <= 275.0:
                right.append(distance)   
                
             # Front-left wall measurement around 60 degrees
            if 55.0 <= degrees <= 65.0:
                front_left.append(distance)

            # Front-right wall measurement around 300 degrees
            if 295.0 <= degrees <= 305.0:
                front_right.append(distance)
                            
        # Minimum distance for obstacle detection
        if front:
            self.front_distance = min(front)
        elif front_has_inf:
            self.front_distance = float('inf')
        else:
            self.front_distance = None

        # Median distance for wall following
        self.left_distance = self.calculate_median(left)
        self.right_distance = self.calculate_median(right)

        # Median additional measurements for wall angle estimation
        self.front_left_distance = self.calculate_median(front_left)
        self.front_right_distance = self.calculate_median(front_right)

        self.has_scan = True
        
    
    def odom_callback(self, msg):
        location = msg.pose.pose.position
        # self.get_logger().info('Robot is at: "%s"' % location)
        
        self.x = location.x
        self.y = location.y
        
        orientation = msg.pose.pose.orientation
        self.yaw = self.quat_to_euler(orientation)
        # print(f"Yaw = {self.yaw}")
        
        
def main(args=None):
    rclpy.init(args=args)

    mt = MarkerGuidedController()

    rclpy.spin(mt)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    mt.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
