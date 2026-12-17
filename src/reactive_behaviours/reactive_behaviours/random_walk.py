import rclpy

import random
import math
import time

from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import LaserScan

# This python script will contain the class for the behaviour Random Walk

class RandomWalk:

    def __init__(self):

        # Internal movement state
        self.state_ = 'FORWARD'

        # Movement settings
        self.linear_speed_ = 0.2
        self.angular_speed_ = 0.5

        # Random forward duration
        self.forward_duration_ = random.uniform(2.0, 6.0)

        # Starting time
        self.start_time_ = time.monotonic()

        # Turning variables
        self.turn_direction_ = 1
        self.turn_duration_ = 0.0

    def reset(self):
        # Restart random walking when this behaviour is reactivated
        self.state_ = 'FORWARD'
        self.forward_duration_ = random.uniform(2.0, 6.0)
        self.start_time_ = time.monotonic()

    def random_walk(self, forward_range):

        l = Vector3()
        a = Vector3()

        elapsed_time = time.monotonic() - self.start_time_

        if self.state_ == 'FORWARD':

            if elapsed_time < self.forward_duration_:
                l.x = self.linear_speed_
                a.z = 0.0

            else:
                self.state_ = 'TURN'

                # Randomly choose left or right
                self.turn_direction_ = random.choice([-1, 1])

                # Random angle between 30 and 60 degrees
                angle = random.uniform(math.pi / 6, math.pi / 3)

                # Duration = angle / angular velocity
                self.turn_duration_ = angle / self.angular_speed_

                self.start_time_ = time.monotonic()

        elif self.state_ == 'TURN':

            if elapsed_time < self.turn_duration_:
                l.x = 0.0
                a.z = self.turn_direction_ * self.angular_speed_

            else:
                self.state_ = 'FORWARD'

                self.forward_duration_ = random.uniform(2.0, 6.0)
                self.start_time_ = time.monotonic()

        return l, a
