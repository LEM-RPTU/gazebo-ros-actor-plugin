#!/usr/bin/env python3
"""Asks an actor to walk a path: sends one goal to its follow_path action and waits for the result.

Run it in the actor's namespace, so the relative action name reaches the actor, e.g.
    ros2 run gazebo_ros_actor_plugin follow_path_client.py --ros-args -r __ns:=/DoctorFemaleWalk \
        --params-file config/follow_path_example.yaml

Parameters:
    waypoints    flat list [x0, y0, yaw0, x1, y1, yaw1, ...] in the world frame (m, rad)
    action_name  follow_path action of the actor (default: "follow_path")

The actor must already be spawned or spawn later: the client waits for the action server, so it
cannot send the path too early. Exits once the actor reached the last waypoint (or the goal was
rejected, aborted or canceled). Ctrl+C (also stopping the launch file) cancels the goal: the actor stops.
"""
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class FollowPathClient(Node):

    def __init__(self):
        super().__init__('follow_path_client')
        self.declare_parameter('waypoints', [0.0])  # dummy default, sets the type to a double array
        self.declare_parameter('action_name', 'follow_path')

        flat_waypoints = self.get_parameter('waypoints').value
        if len(flat_waypoints) < 3 or len(flat_waypoints) % 3 != 0:
            raise ValueError('Parameter waypoints must be a flat list [x0, y0, yaw0, x1, y1, yaw1, ...]')
        self.waypoints = [flat_waypoints[i:i + 3] for i in range(0, len(flat_waypoints), 3)]

        self.action_name = self.resolve_topic_name(self.get_parameter('action_name').value)
        self.action_client = ActionClient(self, FollowPath, self.action_name)
        self.last_feedback_log_time = None
        self.goal_handle = None  # goal being walked, to cancel it on Ctrl+C

    def make_goal(self):
        goal = FollowPath.Goal()
        goal.path.header.frame_id = 'world'  # the frame of the actor's published pose
        goal.path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in self.waypoints:
            pose = PoseStamped()
            pose.header = goal.path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            goal.path.poses.append(pose)
        return goal

    def on_feedback(self, feedback_msg):
        # Feedback comes at the actor's pose rate; log about once per second.
        now = self.get_clock().now()
        if self.last_feedback_log_time and (now - self.last_feedback_log_time).nanoseconds < 1e9:
            return
        self.last_feedback_log_time = now
        self.get_logger().info(f'{feedback_msg.feedback.distance_to_goal:.1f} m to go')

    def run(self):
        """Sends the path and blocks until the actor is done. Returns the final GoalStatus."""
        self.get_logger().info(f'Waiting for the actor\'s action server {self.action_name} ...')
        self.action_client.wait_for_server()

        self.get_logger().info(f'Sending a path with {len(self.waypoints)} waypoints')
        send_goal_future = self.action_client.send_goal_async(self.make_goal(), feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()
        self.goal_handle = goal_handle
        if not goal_handle.accepted:
            self.get_logger().error('The actor rejected the path (see the Gazebo output for the reason)')
            return GoalStatus.STATUS_ABORTED

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        status = result_future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('The actor reached the last waypoint')
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn('The path was aborted (a newer path or a cmd_vel command took over)')
        else:
            self.get_logger().warn(f'The path ended with status {status}')
        return status

    def cancel(self):
        """Cancels the goal (if one is being walked), so the actor stops where it is."""
        if self.goal_handle is None or not self.goal_handle.accepted:
            return
        self.get_logger().info('Interrupted: canceling the path, the actor stops')
        cancel_future = self.goal_handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=2.0)


def main(args=None):
    # No ROS signal handlers: by default they shut rclpy down on Ctrl+C, then the goal could no longer
    # be canceled. Python's own KeyboardInterrupt is used instead.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = FollowPathClient()
    try:
        node.run()
    except KeyboardInterrupt:
        node.cancel()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
