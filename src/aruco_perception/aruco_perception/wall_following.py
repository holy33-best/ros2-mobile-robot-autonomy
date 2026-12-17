import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import LaserScan

import math

# This python script will contain the class for the behaviour Wall Following

class WallFollowing:
    
    def __init__(self):
        self.distance_from_wall = 0.25 # meters
        self.detection_threshold = 0.75
        
        # PiD variables
        self.kp = 0.2
        self.ki = 0.0
        self.kd = 0.03
        self.previous_error = None
        self.integral = 0.0
        
        # Trigonometric wall alignment
        self.k_angle = 0.8
        
        # Movement settings
        self.linear_speed = 0.10
        self.max_angular_speed = 0.4
        
        self.wall_side = None
        
        # Forward obstacle detection
        self.forward_detection_threshold = 1.0  
        
        
    def reset(self):
        self.wall_side = None
        self.previous_error = None
        self.integral = 0.0
        
        
    def wall_following(self, left_distance, right_distance, forward_distance, front_left_distance, front_right_distance, dt):
        
        l = Vector3()
        a = Vector3()
        
        # Safety stop for crashing if it suddently detects the wall its following in front of it.
        # It should shift into obstacle_avoidance later
        if forward_distance is None or forward_distance< 0.4:
            print("Imminent crash detected.")
            l.x = 0.0
            a.z = 0.0
            return l, a
        
        # Additional behaviour for the robot to book straight forward when it detects an obstacle infront of it. 
        # This prevents it from sticking to a wall and becoming stuck.
        if forward_distance < self.forward_detection_threshold:
            l.x = self.linear_speed
            a.z = 0.0

            print(f"Obstacle ahead at {forward_distance:.2f}m | Moving straight forward")

            return l, a
        
        left_detected = (left_distance is not None and left_distance < self.detection_threshold)
        right_detected = (right_distance is not None and right_distance < self.detection_threshold)

        # Wall selection
        if self.wall_side == None:
            if left_detected and right_detected:
                self.wall_side = ("left" if left_distance <= right_distance else "right")
            elif left_detected:
                self.wall_side = "left"
            elif right_detected:
                self.wall_side = "right"
                
        # If no wall detected:
        if self.wall_side == None:
            self.reset()
            return l, a
        
        print(f"Following Wall: {self.wall_side.capitalize()}") #Debug message
        
        if self.wall_side == "left":
            measured_distance = left_distance
            angled_distance = front_left_distance
            direction = -1.0

            side_angle = math.radians(90)
            front_angle = math.radians(60)

        else:
            measured_distance = right_distance
            angled_distance = front_right_distance
            direction = 1.0

            side_angle = math.radians(270)
            front_angle = math.radians(300)
            
        if measured_distance is None or not math.isfinite(measured_distance):
            self.reset()
            return l, a
            
        # PID Formula
        # Calculate distance error
        error = self.distance_from_wall - measured_distance
      
        self.integral += error * dt
        
        # Prevent derivative spikes on the first iteration
        if self.previous_error is None:
            derivative = 0.0
        else:
            derivative = (error - self.previous_error) / dt

        self.previous_error = error
        
        pid_formula = self.kp * error + self.ki * self.integral + self.kd * derivative
        
        distance_correction = direction * pid_formula
        
        # Trigonometric alignment
        # wall_angle = atan2(d2*sin(theta2) - d1*sin(theta1), d2*cos(theta2) - d1*cos(theta1))
        wall_angle = 0.0
        
        if angled_distance is not None and math.isfinite(angled_distance):

            # Side LiDAR point
            x1 = measured_distance * math.cos(side_angle)
            y1 = measured_distance * math.sin(side_angle)

            # Forward-side LiDAR point
            x2 = angled_distance * math.cos(front_angle)
            y2 = angled_distance * math.sin(front_angle)

            dx = x2 - x1
            dy = y2 - y1

            if dx > 1e-6:
                # Wall orientation relative to robot
                wall_angle = math.atan2(dy, dx)

                # Limit unrealistic angle corrections
                wall_angle = max(-0.5, min(0.5, wall_angle))

        angle_correction = self.k_angle * wall_angle
        
        # Combining both
        angular_velocity = (
            distance_correction + angle_correction
        )

        l.x = self.linear_speed

        a.z = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, angular_velocity)
        )

        # Debug
        print(
            f"Wall: {self.wall_side} | "
            f"Distance: {measured_distance:.3f}m | "
            f"Wall angle: {math.degrees(wall_angle):.1f}deg | "
            f"PID: {distance_correction:.3f} | "
            f"Angular: {a.z:.3f}"
        )

        return l, a
