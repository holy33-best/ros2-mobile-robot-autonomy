import rclpy
import math
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, CameraInfo
from cv_bridge import CvBridge
from tf2_ros import TransformListener, Buffer
from tf2_geometry_msgs import do_transform_point
import numpy as np
import cv2
#import pyrealsense2 as rs

from geometry_msgs.msg import Twist
from geometry_msgs.msg import Vector3
import math

ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
MARKER_SIZE_MM = 200  # size of marker in mm

class ImageSubscriber(Node):
    
    def __init__(self):
        super().__init__('image_subscriber')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.subscription_image = self.create_subscription(
            CompressedImage,
            # '/camera_depth/image_raw/compressed', # !! This topic is for the SIMULATED robot. You'll need to change it for real life
            '/camera/tb07_realsense/color/image_raw/compressed',
            self.image_callback,
            qos_profile_sensor_data)
        
        self.subscription_camerainfo = self.create_subscription(
                    CameraInfo,
                    # '/camera_depth/camera_info', # !! This topic is for the SIMULATED robot. You'll need to change it for real life
                    '/camera/tb07_realsense/color/camera_info',
                    self.camera_info_callback,
                    qos_profile_sensor_data)
        
        self.camera_matrix = None
        self.distortion_coefficients = None
        
        self.image = None   

        self.timer = self.create_timer(0.5, self.timer_callback)
        
    
    def image_callback(self, msg: CompressedImage):
        # self.get_logger().info('Receiving Compressed Image Frame')
        
        # Logic to convert Compressed Images to CV2
        np_arr = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
    
        if frame is None:
            self.get_logger().info('Failed to decode image')
            return
        
        self.image = frame
        
        
    def camera_info_callback(self, msg: CameraInfo):
        #self.get_logger().info('Receiving camera info')
    
        self.camera_matrix = np.array(msg.k).reshape((3,3))
        self.distortion_coefficients = np.array(msg.d)
        
    def timer_callback(self):
        current_frame = self.image
        if current_frame is None:
            return

        grey = cv2.cvtColor(current_frame, cv2.COLOR_BGR2GRAY) # aruco detection works better in grayscale!
        
        corners, marker_ids, _ = cv2.aruco.detectMarkers(current_frame, ARUCO_DICT) # Detect aurco markers
        current_frame = cv2.aruco.drawDetectedMarkers(current_frame, corners, marker_ids)
        
        if marker_ids is not None and self.camera_matrix is not None:
            for i in range(0, len(marker_ids)):
                rvec, tvec, markerpoints = cv2.aruco.estimatePoseSingleMarkers(corners[i], MARKER_SIZE_MM / 1000, self.camera_matrix, self.distortion_coefficients)
                translation = tvec.flatten()
                rotation = rvec.ravel()

                self.get_logger().info(f"Detected Aruco with ID {marker_ids[i]} at position {translation}, and rotation {rotation}")
                
                current_frame = cv2.aruco.drawAxis(current_frame, self.camera_matrix, self.distortion_coefficients, rvec, tvec, (MARKER_SIZE_MM / 1000)*0.5)
                
        
        cv2.imshow("ARUCO DETECTIONS", current_frame)
        cv2.waitKey(1)
    
    
# Camera detection helper for the marker-guided controller
class ArucoVision:
    def __init__(self, node):
        self.node = node

        # Camera image subscriber
        self.subscription_image = node.create_subscription(
            CompressedImage,
            # '/camera_depth/image_raw/compressed', # Simulation only
            '/camera/tb07_realsense/color/image_raw/compressed',
            self.image_callback,
            qos_profile_sensor_data
        )

        # Camera calibration subscriber
        self.subscription_camerainfo = node.create_subscription(
            CameraInfo,
            # '/camera_depth/camera_info',  # Simulation only
            '/camera/tb07_realsense/color/camera_info',
            self.camera_info_callback,
            qos_profile_sensor_data
        )

        self.camera_matrix = None
        self.distortion_coefficients = None
        self.image = None
        self.last_image_time = None

        # Marker information
        self.marker_id = None
        self.marker_distance = None
        self.marker_x = None
        self.markers = {}  # id -> (distance, x) # edit by Myo
        
        # Process images every 0.2 seconds
        self.timer = node.create_timer(0.2, self.timer_callback)

    def image_callback(self, msg: CompressedImage):

        # Convert compressed images to OpenCV
        np_arr = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

        if frame is None:
            return

        self.image = frame
        self.last_image_time = self.node.get_clock().now()

    def camera_info_callback(self, msg: CameraInfo):

        self.camera_matrix = np.array(msg.k).reshape((3, 3))
        self.distortion_coefficients = np.array(msg.d)

    def timer_callback(self):

        # Remember the previously detected marker
        previous_id = self.marker_id

        # Reset marker information
        self.marker_id = None
        self.marker_distance = None
        self.marker_x = None
        self.markers = {} #edit by Myo

        if self.image is None or self.camera_matrix is None:
            return

        current_frame = self.image.copy()

        grey = cv2.cvtColor(current_frame, cv2.COLOR_BGR2GRAY)

        # Detect ArUco markers
        corners, marker_ids, _ = cv2.aruco.detectMarkers(grey, ARUCO_DICT)

        if marker_ids is not None:

            for i in range(len(marker_ids)):
                
                rvec, tvec, markerpoints = cv2.aruco.estimatePoseSingleMarkers(corners[i], MARKER_SIZE_MM / 1000, self.camera_matrix, self.distortion_coefficients)
                translation = tvec.flatten()

                marker_id = int(marker_ids[i][0])
                marker_distance = float(translation[2])
                marker_x = float(translation[0])

                if not math.isfinite(marker_distance) or marker_distance <= 0:
                    continue

                # Keep every visible marker, indexed by ID
                old = self.markers.get(marker_id)
                if old is None or marker_distance < old[0]:
                    self.markers[marker_id] = (marker_distance, marker_x)

                # Select the closest visible marker
                if (self.marker_distance is None or marker_distance < self.marker_distance):
                    self.marker_id = marker_id
                    self.marker_distance = marker_distance
                    self.marker_x = marker_x

        # Debug for Detected Marker (Only once per detected marker that comes into view)
        if self.marker_id is not None:
        #     if self.marker_id != previous_id:
                self.node.get_logger().info(f"Detected marker {self.marker_id} | Distance: {self.marker_distance:.2f} m")


class MarkerNavigation:
    def __init__(self):
        # Initial test threshold; tune against LiDAR in Gazebo
        self.distance_from_marker = 0.45
        self.safe_distance = 0.4
        self.linear_speed = 0.08
        self.angular_speed = 0.4
        self.kp = 0.8
        self.turn_tolerance = math.radians(3)

        self.turn_direction = None
        self.target_angle = None
        self.previous_yaw = None
        self.angle_turned = 0.0
        
        self.last_marker_x = None
        self.last_marker_distance = None
        
    
    def marker_approach(self, marker_distance, marker_x, front_distance):
        l = Vector3()
        a = Vector3()

        # LiDAR determines when we reach the marker
        if front_distance is not None and front_distance <= self.distance_from_marker:
            self.last_marker_x = None
            self.last_marker_distance = None
            return l, a, "reached"

        # Remember the last valid camera measurement
        if marker_distance is not None and marker_x is not None:
            self.last_marker_distance = marker_distance
            self.last_marker_x = marker_x

        # Camera has lost the marker
        if marker_distance is None or marker_x is None:
            # Only continue if previously close to the marker
            if (self.last_marker_distance is not None
                and self.last_marker_distance <= 0.55
                and front_distance is not None
                and math.isfinite(front_distance)
                and front_distance <= 0.65):

                l.x = 0.04
                return l, a, "approaching"

            return l, a, "waiting"

        # Normal camera-guided approach
        marker_angle = math.atan2(marker_x, marker_distance)

        a.z = max(-self.angular_speed, min(self.angular_speed, -self.kp * marker_angle))
        l.x = self.linear_speed

        return l, a, "approaching"
    
    
    def start_turn(self, marker_id, current_yaw):
        if current_yaw is None:
            return False

        if marker_id == 1:  # Left 90 degrees
            self.turn_direction = 1.0
            self.target_angle = math.radians(90)
        elif marker_id == 2:  # Right 90 degrees
            self.turn_direction = -1.0
            self.target_angle = math.radians(90)
        elif marker_id == 3:  # Turn around
            self.turn_direction = 1.0
            self.target_angle = math.radians(180)
        else:  # Marker 0 (approach) or 4 (exit)
            return False

        self.previous_yaw = current_yaw
        self.angle_turned = 0.0
        
        return True
    
    
    def marker_turn(self, current_yaw):
            l = Vector3()
            a = Vector3()
    
            if (current_yaw is None or self.previous_yaw is None
                    or self.target_angle is None):
                return l, a, False
    
            # Wrap yaw increments to handle crossing -pi / +pi.
            angle_difference = current_yaw - self.previous_yaw
            angle_difference = math.atan2(math.sin(angle_difference), math.cos(angle_difference))
            self.angle_turned += self.turn_direction * angle_difference
            self.previous_yaw = current_yaw
    
            if self.angle_turned >= self.target_angle - self.turn_tolerance:
                self.reset()
                return l, a, True
    
            a.z = self.turn_direction * self.angular_speed
            return l, a, False
        
    
    def reset(self):
        self.turn_direction = None
        self.target_angle = None
        self.previous_yaw = None
        self.angle_turned = 0.0
        

def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ImageSubscriber()
    rclpy.spin(image_subscriber)
    image_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()