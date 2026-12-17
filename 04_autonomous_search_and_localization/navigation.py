import math
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


class Navigation:
    def __init__(self, node):
        self.node = node
        
        self.action_client = ActionClient(
            self.node,
            NavigateToPose,
            '/navigate_to_pose'
        )
        
        self.goal_handle = None
        self.goal_future = None
        self.result_future = None
        self.cancel_future = None
        self.status = 'idle'
        self.cancel_requested = False
        
        self.distance_remaining = None

    def is_available(self):
        """Return True when Nav2's NavigateToPose action server is discoverable."""
        return self.action_client.server_is_ready()

    def send_goal(self, x, y, yaw):
        """Submit one map-frame navigation goal without waiting for completion."""
        
        if self.status in ('pending', 'navigating', 'canceling'):
            self.node.get_logger().warn("A navigation request is already active.")
            return False
        
        if not self.is_available():
            self.node.get_logger().warn("Nav2 action server is unavailable.")
            return False

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()

        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()

        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0

        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.status = 'pending'
        self.goal_handle = None
        # self.goal_future = self.action_client.send_goal_async(goal)
        self.cancel_requested = False
        self.cancel_future = None
        
        self.distance_remaining = None
        self.goal_future = self.action_client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )
        
        self.goal_future.add_done_callback(self.goal_response_callback)
        
        return True

    def goal_response_callback(self, future):
        """Read goal acceptance and subscribe to the final action result."""
        try:
            self.goal_handle = future.result()
        except Exception as e:
            self.status = 'failed'
            self.node.get_logger().error(f"Failed to send navigation goal: {e}")
            return

        if not self.goal_handle.accepted:
            self.status = 'failed'
            self.goal_handle = None
            self.node.get_logger().warn("Navigation goal rejected.")
            return

        self.status = 'navigating'
        self.node.get_logger().info("Navigation goal accepted.")

        self.result_future = self.goal_handle.get_result_async()
        self.result_future.add_done_callback(self.goal_result_callback)
        
        # Cancel immediately if cancellation was requested while pending.
        if self.cancel_requested:
            self.cancel_goal()

    def goal_result_callback(self, future):
        """Update navigation state based on success, cancellation, or failure."""
        try:
            result = future.result()
        except Exception as e:
            self.status = 'failed'
            self.node.get_logger().error(f"Navigation result error: {e}")
            self.goal_handle = None
            return

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.status = 'succeeded'
            self.node.get_logger().info("Navigation goal reached successfully.")

        elif result.status == GoalStatus.STATUS_CANCELED:
            self.status = 'canceled'
            self.node.get_logger().info("Navigation goal canceled.")

        else:
            self.status = 'failed'
            self.node.get_logger().warn(f"Navigation failed with status: {result.status}")
            
        self.goal_handle = None
        self.cancel_requested = False
        self.cancel_future = None

    def cancel_goal(self):
        """Request asynchronous cancellation of a navigation goal."""

        if self.status == 'pending':
            self.cancel_requested = True
            return True

        if self.status == 'canceling':
            return True

        if self.status != 'navigating' or self.goal_handle is None:
            return False

        self.cancel_requested = True
        self.status = 'canceling'

        try:
            self.cancel_future = self.goal_handle.cancel_goal_async()
            self.cancel_future.add_done_callback(self.cancel_response_callback)

        except Exception as e:
            self.status = 'navigating'
            self.node.get_logger().error(f"Failed to request cancellation: {e}")
            return False

        return True

    def cancel_response_callback(self, future):
        """Process Nav2's cancellation acknowledgment."""
        # Ignore outdated responses and completed goals.
        if future is not self.cancel_future or self.status != 'canceling':
            return
        
        try:
            response = future.result()
        except Exception as e:
            self.status = 'navigating'
            self.node.get_logger().error(f"Navigation cancellation error: {e}")
            return

        if len(response.goals_canceling) > 0:
            self.node.get_logger().info("Navigation cancellation accepted.")
        else:
            self.status = 'navigating'
            self.node.get_logger().warn("Navigation cancellation was not accepted.")

    def feedback_callback(self, feedback_msg):
        """Store updated remaining path distance supplied by Nav2."""
        if self.status != 'navigating': return

        feedback = feedback_msg.feedback
        self.distance_remaining = feedback.distance_remaining
