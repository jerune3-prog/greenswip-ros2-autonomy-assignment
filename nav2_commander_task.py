#!/usr/bin/env python3
"""Module C: Nav2 Simple Commander 3-waypoint mission with /pause_nav interrupt."""

import math
import rclpy
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(navigator: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    """Construct a PoseStamped in the map frame from (x, y, yaw)."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()

    pause_state = {'requested': False}

    def pause_callback(msg: Bool):
        if msg.data and not pause_state['requested']:
            pause_state['requested'] = True
            navigator.get_logger().warn(
                'PAUSE_NAV RECEIVED (True) — Interrupting and canceling active navigation task!'
            )

    # Subscribe directly on the BasicNavigator node so isTaskComplete() spins it automatically
    navigator.create_subscription(Bool, '/pause_nav', pause_callback, 10)

    # Note: Do not call waitUntilNav2Active() when using mock_nav2_server.py because
    # the mock server exposes the follow_waypoints action server without lifecycle AMCL/BT nodes.
    waypoints = [
        make_pose(navigator, 2.0, 0.0, 0.0),
        make_pose(navigator, 4.0, 2.0, math.pi / 2.0),
        make_pose(navigator, 2.0, 4.0, math.pi),
    ]

    navigator.get_logger().info(
        f'Starting 3-waypoint mission in map frame: '
        f'{[(w.pose.position.x, w.pose.position.y) for w in waypoints]}'
    )

    accepted = navigator.followWaypoints(waypoints)
    if not accepted:
        navigator.get_logger().error('Waypoint mission was rejected by action server.')
        navigator.destroy_node()
        rclpy.shutdown()
        return

    while not navigator.isTaskComplete():
        if pause_state['requested']:
            navigator.get_logger().warn(
                'Navigation interrupted by /pause_nav — canceling active FollowWaypoints goal.'
            )
            navigator.cancelTask()
            break

    # Resolve final status after cancellation or completion
    if pause_state['requested']:
        while not navigator.isTaskComplete():
            pass

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        navigator.get_logger().info('Waypoint mission succeeded!')
    elif result == TaskResult.CANCELED:
        navigator.get_logger().warn('Waypoint mission canceled safely via /pause_nav.')
    elif result == TaskResult.FAILED:
        navigator.get_logger().error('Waypoint mission failed!')
    else:
        navigator.get_logger().warn(f'Waypoint mission finished with status: {result}')

    navigator.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
