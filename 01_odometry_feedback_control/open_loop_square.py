import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry

import time

class SquareDriver(Node):

    def __init__(self):
        super().__init__('square_driver')
        #create the publisher
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10) # "Create a publisher that publishes a `Twist` message to the `/cmd_vel` topic"
        timer_period = 0.5  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback) # "Run function `self.timercallback()` every `timer_period` seconds"

        #create the subscriber
        self.subscription = self.create_subscription(
            Odometry,
            'odom',
            self.odom_callback,
            10) # "Subscribe to the topic `/odom` with message type `Odometry`, and run the function `self.odom_callback()` whenver data is received"
        
        self.sides = 0
        self.state = 'forward'
        self.start_time = time.monotonic()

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
        a.z = -0.5
        
        
        elapsed_time = time.monotonic() - self.start_time
            
        if self.sides >= 4:
                self.publisher_.publish(msg)
                return
        elif self.state == 'forward':
            # Time = Distance / Velocity = 1 meters / 0.2 m/s
            if elapsed_time < 5.0:
                msg.linear = l
            else:
                self.state = 'turn'
                self.start_time = time.monotonic()
        elif self.state == 'turn':
            # Time = Angle / Angular Velocity = (pi/2) / 0.5 m/s
            if elapsed_time <= 3.14:
                msg.angular = a
            else:
                self.sides += 1
                print(f"Total sides: 4")
                self.state = 'forward'
                self.start_time = time.monotonic()
                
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
