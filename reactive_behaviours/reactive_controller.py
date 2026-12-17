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

from rclpy.qos import QoSProfile, ReliabilityPolicy

# This python script will be the main control script later.
class ReactiveController(Node):

    def __init__(self):
        super().__init__('reactive_controller')
        
        self.random_walk = RandomWalk()
        self.wall_following = WallFollowing()
        self.obstacle_avoidance = ObstacleAvoidance()
        
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        
        timer_period = 0.1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        # LaserScan Subscriber 
        # self.subscription = self.create_subscription(
        #     LaserScan,
        #     '/scan',
        #     self.scan_callback,
        #     10)
        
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

        # Priority 1: Obstacle Avoidance
        if self.state == "obstacle_avoidance" and front_distance < 0.6:
            new_state = "obstacle_avoidance"

        elif front_distance < 0.4:
            new_state = "obstacle_avoidance"

        # Priority 2: Wall Following
        elif ((left_distance is not None and left_distance < 0.75) or (right_distance is not None and right_distance < 0.75)):
            new_state = "wall_following"

        # Priority 3: Random Walk
        else:
            new_state = "random_walk"

        # Switch states only if necessary
        if new_state != self.state:
            self.get_logger().info(f"State changed: {self.state} -> {new_state}")
            
            # Reset obstacle avoidance when leaving that state
            if self.state == "obstacle_avoidance":      
                self.obstacle_avoidance.reset()

            # Reset wall selection when leaving wall following
            if self.state == "wall_following":
                self.wall_following.reset()

            # Restart random walk when entering it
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

    def timer_callback(self):
        
        msg = Twist()
        # Linear Component
        l = Vector3()
        # l.x = 0.2
        # l.y = 0.0
        # l.z = 0.0
        # Angular Compionent
        a = Vector3()
        # a.x = 0.0
        # a.y = 0.0
        # a.z = -0.2
        
        # If statement for halt goes here
        if self.x is None or self.y is None or self.yaw is None:
            return
        
        # Only require a valid front LiDAR reading for obstacle detection.
        # Left and right readings can be None, allowing the robot to operate even when no walls are detected on either side.
        if self.front_distance is None:
            self.get_logger().info("No valid front LiDAR reading")
            self.publisher_.publish(Twist())
            return
        
        self.update_state() # Update state from update_state function
        
        # Priority 1: Avoid obstacles
        if self.state == "obstacle_avoidance":
            l, a = self.obstacle_avoidance.obstacle_avoidance(self.front_distance, self.left_distance, self.right_distance)
        
        #Priority 2: Follow the wall
        elif self.state == "wall_following":
            l, a = self.wall_following.wall_following(self.left_distance, self.right_distance, self.front_distance,  self.front_left_distance, self.front_right_distance, 0.1)
        
        #Priority 3:
        elif self.state == "random_walk":
            l, a = self.random_walk.random_walk(self.front_distance)
        
        msg.linear = l
        msg.angular = a
        
        self.publisher_.publish(msg)


    def scan_callback(self, msg):
        # Debug: to see if LiDAR readings work as planned
        # self.get_logger().info(f"Number of readings: {len(msg.ranges)}")
        # self.get_logger().info(f"Angle minimum: {math.degrees(msg.angle_min):.1f}")
        # self.get_logger().info(f"Angle maximum: {math.degrees(msg.angle_max):1f}")
        # self.get_logger().info(f"Angle increment: {math.degrees(msg.angle_increment):1f}")
        
        # Debug: Testing out LiDAR information through a list
        # self.get_logger().info('Distance at forward_left: %s' % self.forward_left)
        # self.get_logger().info('Distance at forward_right: %s' % self.forward_right)
        
        # self.get_logger().info('Distance at left_up: %s' % self.left_up)
        # self.get_logger().info('Distance at left_down: %s' % self.left_down)
        
        # self.get_logger().info('Distance at back_left: %s' % self.back_left)
        # self.get_logger().info('Distance at back_right: %s' % self.back_right)
        
        # self.get_logger().info('Distance at right_down: %s' % self.right_down)
        # self.get_logger().info('Distance at right_up: %s' % self.right_up)
        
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
        
        # # Mean distance for wall following 
        # self.left_distance = sum(left) / len(left) if left else None
        # self.right_distance = sum(right) / len(right) if right else None

        # # Mean additional measurements for wall angle estimation
        # self.front_left_distance = sum(front_left) / len(front_left) if front_left else None
        # self.front_right_distance = sum(front_right) / len(front_right) if front_right else None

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

    mt = ReactiveController()

    rclpy.spin(mt)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    mt.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
