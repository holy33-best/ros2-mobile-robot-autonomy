
"""
Runs as a separate ROS2 process to record mission data and optionally display a live evaluation dashboard.
"""

import argparse
import json
import math
import time
import numpy as np
import rclpy

from pathlib import Path

from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data

from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class Monitor(Node):

    def __init__(self, folder):
        super().__init__('treasure_hunt_monitor')

        # Evaluation directory.
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)

        # Map and telemetry data.
        self.samples = []
        self.map = None
        self.extent = None

        # Robot movement and sensor measurements.
        self.velocity = [None, None]
        self.clearance = None
        self.distance = 0.0
        self.last_odom = None

        # Mission status.
        self.started = False
        self.ended = False
        self.configuration_saved = False

        # Evaluation output files.
        self.data = (self.folder / 'telemetry.jsonl').open('a', buffering=1)
        self.events = (self.folder / 'events.jsonl').open('a', buffering=1)

        # Quality of Service configuration.
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # Map and mission telemetry subscribers.
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_subscription(String, '/treasure_hunt/telemetry', self.on_data, qos)
        self.create_subscription(String, '/treasure_hunt/events', self.on_event, 100)

        # Robot movement and sensor subscribers.
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.on_velocity, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)


    # Map Processing.

    # Store the original occupancy map and its physical dimensions.
    def on_map(self, msg):
        if self.map is not None:
            return

        info = msg.info

        self.map = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)

        # Convert the map dimensions from grid cells into metres.
        x, y = info.origin.position.x, info.origin.position.y

        self.extent = [
            x, x + info.width * info.resolution,
            y, y + info.height * info.resolution
        ]

        # Save the original map for offline graph generation.
        np.savez_compressed(self.folder / 'map_data.npz', grid=self.map, extent=self.extent)


    # Robot Movement and Sensor Measurements.

    # Record the commanded linear and angular velocities.
    def on_velocity(self, msg):
        self.velocity = [msg.linear.x, msg.angular.z]


    # Calculate the total distance travelled using odometry.
    def on_odom(self, msg):
        position = msg.pose.pose.position
        xy = (position.x, position.y)

        if self.started and not self.ended and self.last_odom is not None:
            self.distance += math.dist(xy, self.last_odom)

        self.last_odom = xy


    # Record the nearest valid obstacle distance.
    def on_scan(self, msg):
        valid = [
            distance for distance in msg.ranges
            if math.isfinite(distance) and msg.range_min <= distance <= msg.range_max
        ]

        self.clearance = min(valid) if valid else None


    # Mission Telemetry and Event Recording.

    # Save individual mission events.
    def on_event(self, msg):
        self.events.write(msg.data + '\n')


    # Process and save incoming mission telemetry.
    def on_data(self, msg):
        sample = json.loads(msg.data)

        # Save the experimental configuration once per evaluation.
        if not self.configuration_saved and 'configuration' in sample:
            with (self.folder / 'configuration.json').open('w') as file:
                json.dump(sample['configuration'], file, indent=4)

            self.configuration_saved = True

        # Ignore telemetry before the mission starts or after it ends.
        if not sample['started'] or self.ended:
            return

        # Initialise measurements at the beginning of the mission.
        if not self.started:
            self.started = True
            self.distance = 0.0
            self.last_odom = None

        # Include additional movement and sensor measurements.
        sample.update(
            linear=self.velocity[0],
            angular=self.velocity[1],
            clearance=self.clearance,
            distance=self.distance
        )

        # Store telemetry for live visualisation and offline analysis.
        self.samples.append(sample)
        self.data.write(json.dumps(sample) + '\n')

        # Notify the evaluation runner when the mission has finished.
        if sample['finished']:
            self.ended = True
            (self.folder / 'mission_finished').touch()


    # Close evaluation output files.
    def close(self):
        self.data.close()
        self.events.close()


def main():

    # Monitoring arguments.
    parser = argparse.ArgumentParser()

    parser.add_argument('folder', type=Path)
    parser.add_argument('--headless', action='store_true')

    args = parser.parse_args()

    # Initialise the monitoring node.
    rclpy.init()
    node = Monitor(args.folder)

    try:
        # Headless mode: record data without displaying graphs.
        if args.headless:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)

        # Live monitoring mode.
        else:
            import matplotlib.pyplot as plt
            from .eval_04_graphing import draw_dashboard

            # Initialise the interactive dashboard.
            plt.ion()
            fig, axes = plt.subplots(2, 2, figsize=(12, 8))

            last_update = 0.0

            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.03)

                # Refresh the dashboard every 0.5 seconds.
                if plt.fignum_exists(fig.number) and time.monotonic() - last_update >= 0.5:

                    # Draw the dashboard when map and telemetry are available.
                    if node.samples and node.map is not None:
                        draw_dashboard(axes, node.map, node.extent, node.samples)

                        fig.tight_layout()
                        fig.canvas.draw_idle()

                    # Allow Matplotlib to process graphical events.
                    plt.pause(0.001)

                    last_update = time.monotonic()

    # Handle manual termination or ROS2 shutdown.
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

    # Close files and destroy the monitoring node.
    finally:
        node.close()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
