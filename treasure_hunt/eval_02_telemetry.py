
"""
This script publishes read-only mission snapshots and structured evaluation events.
Provides information about exploration, navigation, vision, treasure tracking and system configuration.
"""

import json
import numpy as np

from std_msgs.msg import String
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy


# Convert NumPy data types into JSON-compatible Python data types. 
# It won't work without it cuz JSON can't directly serialise NumPy integers and arrays.
def numpy_to_json(value):
    if isinstance(value, np.generic):
        return value.item()

    if isinstance(value, np.ndarray):
        return value.tolist()

    raise TypeError(f"Unsupported JSON type: {type(value).__name__}")


class Telemetry:
    def __init__(self, node):
        self.node = node

        # Quality of Service configuration.
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # ROS2 publishers.
        self.publisher = node.create_publisher(String, '/treasure_hunt/telemetry', qos)
        self.events = node.create_publisher(String, '/treasure_hunt/events', 100)

        # Exploration geometry.
        self.geometry_sent = False
        self.geometry = None


    # Calculate elapsed mission time.
    def elapsed(self):
        node = self.node

        end = node.finish_time if node.finish_time is not None else node.now_sec()

        return max(0.0, end - node.start_time) if node.start_time is not None else 0.0


    # Publish an individual evaluation event.
    def event(self, kind, **data):
        event_data = dict(t=self.elapsed(), kind=kind, **data)

        self.events.publish(String(data=json.dumps(event_data, default=numpy_to_json)))


    # Publish a snapshot of the current mission.
    def publish(self):
        node = self.node
        exploration = node.exploration

        # Wait until the occupancy map is available.
        if exploration.map_info is None:
            return

        # Static exploration geometry.
        # Only needs to be calculated once.
        if self.geometry is None:
            self.geometry = [
                {
                    'id': zone.id,
                    'name': zone.name,
                    'bounds': [zone.x_min, zone.x_max, zone.y_min, zone.y_max],
                    'free': [list(cell) for cell in sorted(zone.free_cells)]
                }
                for zone in exploration.zones
            ]


        # Dynamic exploration coverage.
        zones = [
            {
                'id': zone.id,
                'observed': [list(cell) for cell in sorted(zone.observed_cells)],
                'counts': [
                    [int(row), int(col), int(count)]
                    for (row, col), count in sorted(getattr(zone, 'observation_counts', {}).items())
                ]
            }
            for zone in exploration.zones
        ]

        # Robot position and active navigation viewpoint.
        pose = node.vision.robot_pose()
        viewpoint = exploration.active_viewpoint

        # Treasure locations and collection statuses.
        treasures = [
            {
                'id': i,
                'x': x,
                'y': y,
                'status': status
            }
            for i, ((x, y), status) in enumerate(zip(node.tracker.treasures, node.tracker.states))
        ]

        # Current exploration zone.
        current_zone = (
            exploration.zones[exploration.current_zone_index].id
            if exploration.current_zone_index < len(exploration.zones)
            else None
        )

        # Construct mission telemetry.
        data = {

            # Mission status.
            't': self.elapsed(),
            'started': node.start_time is not None,
            'finished': node.summary_logged,
            'state': node.hunt.state if node.state == 'hunting' else node.state,

            # Robot position and navigation.
            'pose': pose,
            'viewpoint': None if viewpoint is None else [viewpoint.x, viewpoint.y, viewpoint.yaw],
            'visited': len(exploration.visited),
            'unreachable': len(exploration.unreachable),

            # Exploration geometry and coverage.
            'zones': zones,
            'geometry': self.geometry,
            'coverage': exploration.get_progress(),

            # Exploration strategy.
            'exploration_mode': 'boundary' if exploration.boundary_mode else 'normal',
            'current_zone': current_zone,
            'zone_attempts': exploration.zone_attempts,
            'boundary_attempts': exploration.boundary_attempts,
            'zone_results': exploration.zone_results,

            # Treasure tracking.
            'treasures': treasures,
            'interrupted': node.hunt.interrupted_count,

            # Vision and TF2 performance.
            'vision': getattr(node.vision, 'evaluation_counts', {}),
            'tf_delay': getattr(node.vision, 'evaluation_tf_delay', None),

            # Experimental configuration.
            'configuration': node.get_configuration()
        }

        # Serialise and publish telemetry.
        self.publisher.publish(String(data=json.dumps(data, default=numpy_to_json)))
