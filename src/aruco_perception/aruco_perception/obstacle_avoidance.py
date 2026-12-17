import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import LaserScan

import math

# This python script will contain the class for the behaviour Obstacle Avoidance 

class ObstacleAvoidance:

    def __init__(self):
        # Safety distance
        self.safe_distance = 0.6

        # Turning speed
        self.angular_speed = 0.4

        # Remember turning direction
        self.turn_direction = None

    def obstacle_avoidance(self, front_distance, left_distance, right_distance):

        l = Vector3()
        a = Vector3()

        # Choose turning direction only once. If we don't, it'll confuse itself switching left right as readings change.
        # Kinda funny cuz it makes it look drunk if we don't
        if self.turn_direction is None:
            if left_distance is None and right_distance is None:
                self.turn_direction = 1.0   # nothing seen on either side: turn left 
            elif left_distance is None:
                self.turn_direction = 1.0
            elif right_distance is None:
                self.turn_direction = -1.0
            elif left_distance >= right_distance:
                self.turn_direction = 1.0
            else:
                self.turn_direction = -1.0

        # Stop forward movement and rotate
        if front_distance < self.safe_distance:
            l.x = 0.0
            a.z = self.turn_direction * self.angular_speed
        else:
            # Forward path is clear
            l.x = 0.0
            a.z = 0.0
        return l, a


    def reset(self):
        self.turn_direction = None

        