import rosbag2_py
import matplotlib.pyplot as plt

from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Twist

BAG_PATH = "bag_files/R2"  # path to a recorded rosbag2 folder

reader = rosbag2_py.SequentialReader()

storage_options = rosbag2_py.StorageOptions(
    uri=BAG_PATH,
    storage_id="sqlite3"
)

converter_options = rosbag2_py.ConverterOptions(
    input_serialization_format="cdr",
    output_serialization_format="cdr"
)

reader.open(storage_options, converter_options)

# Store data
timestamps = []
linear_velocities = []
angular_velocities = []

# Read recorded messages
while reader.has_next():
    topic, data, timestamp = reader.read_next()

    if topic != "/cmd_vel":
        continue

    msg = deserialize_message(data, Twist)

    timestamps.append(timestamp / 1e9)
    linear_velocities.append(msg.linear.x)
    angular_velocities.append(msg.angular.z)

if not timestamps:
    raise RuntimeError("No /cmd_vel messages found")

# Convert timestamps to relative seconds
start_time = timestamps[0]
timestamps = [t - start_time for t in timestamps]

# Plot linear velocity
plt.figure(figsize=(10, 5))

plt.plot(timestamps, linear_velocities)
plt.xlabel("Time (seconds)")
plt.ylabel("Linear velocity (m/s)")
plt.title("Robot Linear Velocity")
plt.grid(True)

plt.savefig("graphs/linear_velocity.png", dpi=300)
plt.close()

# Plot angular velocity
plt.figure(figsize=(10, 5))

plt.plot(timestamps, angular_velocities)
plt.xlabel("Time (seconds)")
plt.ylabel("Angular velocity (rad/s)")
plt.title("Robot Angular Velocity")
plt.grid(True)

plt.savefig("graphs/angular_velocity.png", dpi=300)
plt.close()

print("Graphs saved :3")
