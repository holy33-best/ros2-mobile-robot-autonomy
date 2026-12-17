import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry

import time
import math

class SquareDriver(Node):

    def __init__(self):
        super().__init__('square_driver')
        #create the publisher
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10) # "Create a publisher that publishes a `Twist` message to the `/cmd_vel` topic"
        timer_period = 0.01  # seconds - made it faster to be more accurate
        self.timer = self.create_timer(timer_period, self.timer_callback) # "Run function `self.timercallback()` every `timer_period` seconds"

        #create the subscriber
        self.subscription = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            10) # "Subscribe to the topic `/odom` with message type `Odometry`, and run the function `self.odom_callback()` whenver data is received"
        
        self.sides = 0
        self.state = 'forward'
        # self.start_time = time.monotonic()
        
        # Current position from odom
        self.x = None
        self.y = None
        self.yaw = None
        
        # For calculating distance for foward movement later
        self.start_x = None
        self.start_y = None
        
        # For rotation during turn movement later
        self.start_angle = None
        
    def quat_to_euler(self, q):
        # Formula for Quaternion orientation into Euler angles.
        # Not gonna bother understanding this formula deeply, am just gonna use it.
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return yaw

    #publish a message every 0.5 seconds
    timer_count = 0
    def timer_callback(self):
        #create new message of type Twist
        msg = Twist()
        #create linear component (cartesian)
        l = Vector3()
        l.x = 0.2
        l.y = 0.0
        l.z = 0.0
        #create angular component (euler)
        a = Vector3()
        a.x = 0.0
        a.y = 0.0
        a.z = -0.2
        
        # Changed the time calculation with the odom information for calculation
        # elapsed_time = time.monotonic() - self.start_time
        if self.x is None or self.y is None or self.yaw is None:
            return
            
        if self.sides >= 4:
                self.publisher_.publish(msg)
                return
            
        elif self.state == 'forward':
            if self.start_x is None:
                self.start_x = self.x
                self.start_y = self.y
                
            distance = math.hypot(self.x - self.start_x, self.y - self.start_y)
            
            if distance < 1.0:
                msg.linear = l
            
            else:
                self.state = 'turn'
                
        elif self.state == 'turn':
            
            if self.start_angle is None:
                self.start_angle = self.yaw
                
            angle_difference = math.atan2(math.sin(self.yaw - self.start_angle), math.cos(self.yaw - self.start_angle))
            
            if angle_difference > -math.radians(87): # Setting it to 90 overshoots it
                msg.angular = a
                
            else:
                self.sides += 1
                print(f"Total sides: {self.sides}/4")
                self.start_x = None
                self.start_y = None
                self.start_angle = None
                self.state = 'forward'
                
                
        self.publisher_.publish(msg)        
        
        #set message linear and angular
        # msg.linear = l
        # msg.angular = a
        # #publish message
        # self.publisher_.publish(msg)
        # self.get_logger().info('Publishing Twist...')

    def odom_callback(self, msg):
        location = msg.pose.pose.position
        self.get_logger().info('Robot is at: "%s"' % location)
        
        self.x = location.x
        self.y = location.y
        
        orientation = msg.pose.pose.orientation
        self.yaw = self.quat_to_euler(orientation)
        print(f"Yaw = {self.yaw}")
        

def main(args=None):
    rclpy.init(args=args)

    mt = SquareDriver()

    rclpy.spin(mt)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    mt.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
