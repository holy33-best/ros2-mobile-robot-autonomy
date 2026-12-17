import math
import re

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import CameraInfo, CompressedImage
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry

from tf2_ros import Buffer, TransformException, TransformListener
from tf2_geometry_msgs import do_transform_pose

# ArUco settings for the simulated markers.
ARUCO_DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
MARKER_SIZE_M = 0.20

class ImageSubscriber(Node):
    
    def __init__(self):
        super().__init__('image_subscriber')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.reference_frame = 'camera_rgb_optical_frame' # We need to transform from the camera..
        self.target_frame = 'base_link'      # to the base of the robot!
        
        # Create a subscriber for the Compressed Images
        self.subscription_image = self.create_subscription(
            CompressedImage,
            '/camera_depth/image_raw/compressed', # !! This topic is for the SIMULATED robot. You'll need to change it for real life
            # '/camera/tb07_realsense/color/image_raw/compressed',  # For REAL robot
            self.image_callback,
            qos_profile_sensor_data)
        
        # Create a subscriber for the Camera Info (We need this for pose estimation)
        self.subscription_camerainfo = self.create_subscription(
                    CameraInfo,
                    '/camera_depth/camera_info', # !! This topic is for the SIMULATED robot. You'll need to change it for real life
                    # '/camera/tb07_realsense/color/camera_info',   # For REAL robot
                    self.camera_info_callback,
                    qos_profile_sensor_data)
        
        self.camera_matrix = None
        self.distortion_coefficients = None
        
        self.image = None

        # In this code, we use a timer to process the images every 0.5s
        # This is OK, but there may be a better way...
        self.timer = self.create_timer(0.5, self.timer_callback)
    
    def image_callback(self, msg: CompressedImage):
        # self.get_logger().info('Receiving Compressed Image Frame')
        
        # Logic to convert Compressed Images to CV2
        np_arr = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
    
        if frame is None: # Sometimes the decoding may fail, hence we catch the error here
            self.get_logger().info('Failed to decode image')
            return
        
        self.image = frame # Store the latest Image
        
        
    def camera_info_callback(self, msg: CameraInfo):
        #self.get_logger().info('Receiving camera info')
    
        # Here we are storing the camera intrinsics.
        # You don't need to understand exactly what these are or how they work
        # The only thing you need to know is that we need this to calculat the pose of the aruco,
        #  and they are unique for every camera
    
        self.camera_matrix = np.array(msg.k).reshape((3,3)) # (Camera Intrinsic Matrix)
        self.distortion_coefficients = np.array(msg.d) # (Lens Distorion)
        
    def timer_callback(self):
        # Here is where our processing is currently happening
        
        current_frame = self.image
        if current_frame is None:
            return

        # We use cv2 to detect the ARUCO markers (if any) in the image.
        # `corners` : the pixel values where the corners of the markers are
        # `marker_ids` : the id value of the detect markers
        corners, marker_ids, _ = cv2.aruco.detectMarkers(current_frame, ARUCO_DICT)
        
        
        # This function just draws on the image so we can display the detections
        current_frame = cv2.aruco.drawDetectedMarkers(current_frame, corners, marker_ids)
        
        try:
            #Find the transform that ROS2 provides (base from cam)
            cam_to_base = self.tf_buffer.lookup_transform(self.target_frame,self.reference_frame,rclpy.time.Time())
        
        except TransformException as ex:
            self.get_logger().info(f'Failed to get transform between {self.target_frame} and {self.reference_frame}: {ex}')
            return
        
        if marker_ids is not None and self.camera_matrix is not None:
            # Now with the corners of our markers, and the camera info, we can calculate the pose of the marker
            for i in range(0, len(marker_ids)):
                rvec, tvec, markerpoints = cv2.aruco.estimatePoseSingleMarkers(corners[i], MARKER_SIZE_M, self.camera_matrix, self.distortion_coefficients)
                # rvec is the ROTATION vector, tvec is the TRANSFORMATION vector
                
                translation = tvec.flatten()
                rotation = rvec.ravel()

                # Wrapping the pose information (`do_transform` expects a PoseStamped)
                mpose = PoseStamped()
                mpose.header.frame_id = self.reference_frame
                mpose.header.stamp = self.get_clock().now().to_msg()
                mpose.pose.position.x =  translation[0]
                mpose.pose.position.y =  translation[1]
                mpose.pose.position.z =  translation[2]
                
                rot_m, _ = cv2.Rodrigues(rvec)
                quat = Rotation.from_matrix(rot_m).as_quat()
                
                mpose.pose.orientation.x = quat[0]
                mpose.pose.orientation.y = quat[1]
                mpose.pose.orientation.z = quat[2]
                mpose.pose.orientation.w = quat[3]
                
                
                # Perform the transformation
                marker_in_robot_frame = do_transform_pose(mpose.pose, cam_to_base)
                marker_coords = marker_in_robot_frame.position
                
                # These are the coordinates relative to the center of the robot.
                # If you want these to be relative to odom, simply sum them!
                x,y,z = marker_coords.x, marker_coords.y, marker_coords.z
                
                # Print out some details
                self.get_logger().info(f"Detected Aruco with ID {marker_ids[i]}")
                self.get_logger().info(f"This Marker has coordinates {x} (forward),{y} (left), {z} (up)")
                # Draw the frame of the marker (its local axes) on the image
                current_frame = cv2.aruco.drawAxis(current_frame, self.camera_matrix, self.distortion_coefficients, rvec, tvec, (MARKER_SIZE_M)*0.5)
                
        cv2.imshow("ARUCO DETECTIONS", current_frame)
        cv2.waitKey(1)


class ArucoVision:
    """Detect ArUco markers and provide map-frame observations."""

    def __init__(self, node):
        self.node = node
        self.camera_frame = 'camera_rgb_optical_frame'
        self.map_frame = 'map'
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)

        self.image = None
        self.camera_matrix = None
        self.distortion_coefficients = None
        self.last_image_time = None
        self._image_sequence = 0
        self._processed_sequence = -1
        self.frame_index = 0

        # Evaluation statistics.
        self.evaluation_counts = {
            'raw': 0,
            'accepted': 0,
            'tf_rejected': 0,
            'angle_rejected': 0,
            'range_rejected': 0,
            'invalid_distance': 0
        }

        self.evaluation_tf_delay = None

        # Store only the latest observations.
        # Long-term storage and deduplication are handled by TreasureTracker.
        self.map_markers = []          # [(marker_id, map_x, map_y, map_z), ...]
        self.markers = {}              # {marker_id: (distance_m, image_x_m)}
        self.seen_marker_ids = set()   # All previously detected marker IDs

        self.marker_id = None
        self.marker_distance = None
        self.marker_x = None

        # Marker observation thresholds
        self.max_marker_angle = math.radians(20)
        self.max_detect_distance = 4.0

        # Subscribe to the simulated camera image and calibration.
        self.subscription_image = node.create_subscription(
            CompressedImage,
            '/camera_depth/image_raw/compressed', # SIMULATION only
            # '/camera/tb07_realsense/color/image_raw/compressed',  # For REAL robot
            self.image_callback,
            qos_profile_sensor_data
        )

        self.subscription_camerainfo = node.create_subscription(
            CameraInfo,
            '/camera_depth/camera_info',  # SIMULATION only
            # '/camera/tb07_realsense/color/camera_info',   # For REAL robot
            self.camera_info_callback,
            qos_profile_sensor_data
        )

        self.timer = node.create_timer(0.1, self.timer_callback)

    def image_callback(self, msg):
        # Decode and store the latest camera image.
        pixels = np.frombuffer(msg.data, dtype=np.uint8)
        frame = cv2.imdecode(pixels, cv2.IMREAD_COLOR)

        if frame is None:
            return

        self.image = frame
        self.last_image_time = rclpy.time.Time.from_msg(msg.header.stamp)
        self._image_sequence += 1

    def camera_info_callback(self, msg):
        # Store camera calibration for marker pose estimation.
        self.camera_matrix = np.asarray(msg.k, dtype=float).reshape((3, 3))
        self.distortion_coefficients = np.asarray(msg.d, dtype=float)

    def is_ready(self):
        # Check image, calibration and map TF availability.
        if self.image is None or self.camera_matrix is None:
            return False

        try:
            self.tf_buffer.lookup_transform(self.map_frame, self.camera_frame, rclpy.time.Time())
            return True
        except TransformException:
            return False
        
    def robot_xy(self):
        pose = self.robot_pose()
        return pose[:2] if pose is not None else None
        
    def robot_pose(self):
        # Get the robot's position and heading in the map frame.
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                'base_link',
                rclpy.time.Time()
            )

            x = transform.transform.translation.x
            y = transform.transform.translation.y

            q = transform.transform.rotation

            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),1.0 - 2.0 * (q.y * q.y + q.z * q.z))

            return x, y, yaw

        except TransformException:
            return None

    def angle_ok(self, rvec, tvec):
        # Reject markers observed at excessively oblique angles.
        rotation_matrix, _ = cv2.Rodrigues(np.asarray(rvec).reshape(3))
        marker_normal = rotation_matrix[:, 2]
        direction_to_camera = -np.asarray(tvec).reshape(3)

        distance = np.linalg.norm(direction_to_camera)

        if distance <= 0:
            return False

        cosine = abs(float(np.dot(marker_normal, direction_to_camera))) / distance
        angle = math.acos(max(-1.0, min(1.0, cosine)))

        return angle <= self.max_marker_angle

    def timer_callback(self):
        # Detect ArUco markers and transform observations into map coordinates.
        if self.image is None or self.camera_matrix is None:
            return

        # Prevent processing the same image more than once.
        if self._image_sequence == self._processed_sequence:
            return

        self._processed_sequence = self._image_sequence
        self.frame_index += 1

        # Clear observations from the previous frame.
        self.map_markers = []
        self.markers = {}
        self.marker_id = None
        self.marker_distance = None
        self.marker_x = None

        # Convert the image to greyscale and detect ArUco markers.
        frame = self.image.copy()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, marker_ids, _ = cv2.aruco.detectMarkers(gray, ARUCO_DICT)

        # Stop processing if no markers are visible.
        if marker_ids is None:
            return

        # Obtain the camera-to-map transform at the image capture time.
        self.evaluation_tf_delay = None
        
        try:
            camera_to_map = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.camera_frame,
                self.last_image_time
            )
            
            transform_time = rclpy.time.Time.from_msg(camera_to_map.header.stamp)

            self.evaluation_tf_delay = (self.last_image_time.nanoseconds - transform_time.nanoseconds) / 1e9
       
        except TransformException as e:
            camera_to_map = None
            
            match = re.search(r"Requested time ([\d.]+).*?latest data is at time ([\d.]+)", str(e))

            if match:
                self.evaluation_tf_delay = float(match.group(1)) - float(match.group(2))

            self.node.get_logger().warn(f"Camera-to-map TF2 failed: {e}")

        for i, marker_id_array in enumerate(marker_ids):
            marker_id = int(marker_id_array[0])
            self.seen_marker_ids.add(marker_id)
            
            # DEBUG
            if marker_id == 10:
                self.node.get_logger().info("Raw ArUco ID 10 detected.")
                self.evaluation_counts['raw'] += 1

            # Estimate the marker pose relative to the camera.
            rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners[i],
                MARKER_SIZE_M,
                self.camera_matrix,
                self.distortion_coefficients
            )

            translation = np.asarray(tvec).reshape(3)
            distance = float(translation[2])
            image_x = float(translation[0])

            # Reject invalid distance measurements.
            if not math.isfinite(distance) or distance <= 0:
                if marker_id == 10:
                    self.evaluation_counts['invalid_distance'] += 1
                continue

            # Store the closest relative observation for each marker ID.
            previous = self.markers.get(marker_id)

            if previous is None or distance < previous[0]:
                self.markers[marker_id] = (distance, image_x)

            # Identify the closest visible marker.
            if self.marker_distance is None or distance < self.marker_distance:
                self.marker_id = marker_id
                self.marker_distance = distance
                self.marker_x = image_x

            # Reject unreliable map observations.
            # if camera_to_map is None or not self.angle_ok(rvec, tvec):
            #     continue
            
            # DEBUG
            if camera_to_map is None:
                if marker_id == 10:
                    self.evaluation_counts['tf_rejected'] += 1
                    self.node.get_logger().warn("ID 10 rejected: TF2 unavailable.")
                continue

            if not self.angle_ok(rvec, tvec):
                if marker_id == 10:
                    self.evaluation_counts['angle_rejected'] += 1
                    self.node.get_logger().warn("ID 10 rejected: viewing angle.")
                continue
            
            # Reject markers beyond the maximum detection range.
            marker_range = float(np.linalg.norm(translation))

            if not math.isfinite(marker_range) or marker_range > self.max_detect_distance:
                # DEBUG
                if marker_id == 10:
                    self.evaluation_counts['range_rejected'] += 1
                    self.node.get_logger().warn(f"ID 10 rejected: range={marker_range:.2f} m")
                continue

            # Represent the marker centre in the camera optical frame.
            marker_pose = PoseStamped()
            marker_pose.header.frame_id = self.camera_frame
            marker_pose.header.stamp = self.last_image_time.to_msg()
            marker_pose.pose.position.x = float(translation[0])
            marker_pose.pose.position.y = float(translation[1])
            marker_pose.pose.position.z = float(translation[2])
            marker_pose.pose.orientation.w = 1.0

            # Transform the marker position into the map coordinate frame.
            transformed = do_transform_pose(marker_pose.pose, camera_to_map)
            position = transformed.position

            self.map_markers.append((marker_id, position.x, position.y, position.z))

            # DEBUG
            if marker_id == 10:
                self.evaluation_counts['accepted'] += 1
                self.node.get_logger().info(f"ID 10 accepted: map=({position.x:.2f}, {position.y:.2f})")

class CameraSweep:
    """
    Rotate the robot in place while detecting ArUco markers.

    Only start a sweep after Nav2 has finished or cancelled its active
    navigation goal to prevent conflicting /cmd_vel commands.
    """

    def __init__(self, node, speed=0.4):
        self.node = node
        self.speed = float(speed)

        self.yaw = None
        self.last_yaw = None
        self.turned = 0.0
        self.target_angle = 2.0 * math.pi
        self.active = False

        self.cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)

        self.odom_subscription = node.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

    def odom_callback(self, msg):
        # Convert the odometry quaternion into yaw.
        q = msg.pose.pose.orientation

        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def start(self, sweep_angle=2.0 * math.pi):
        """Initialise a camera scan with the requested rotation angle."""
        if self.active or self.yaw is None:
            return False

        self.target_angle = sweep_angle
        self.turned = 0.0
        self.last_yaw = self.yaw
        self.active = True

        return True

    def stop(self):
        # Stop rotation by publishing zero velocity.
        self.active = False
        self.cmd_pub.publish(Twist())

    def step(self):
        # Advance the scan and return True when the rotation is complete.
        if not self.active:
            return False

        if self.yaw is None:
            self.stop()
            return False

        if self.last_yaw is None:
            self.last_yaw = self.yaw

        # Calculate angular displacement while handling angle wraparound.
        delta = math.atan2(
            math.sin(self.yaw - self.last_yaw),
            math.cos(self.yaw - self.last_yaw)
        )

        self.turned += abs(delta)
        self.last_yaw = self.yaw

        # Stop once a complete revolution has been achieved.
        if self.turned >= self.target_angle - 0.1:
            self.stop()
            return True

        # Continue rotating at the configured angular velocity.
        cmd = Twist()
        cmd.angular.z = self.speed
        self.cmd_pub.publish(cmd)

        return False
    
    
def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ImageSubscriber()
    rclpy.spin(image_subscriber)
    image_subscriber.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
