#!/usr/bin/env python3
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


WAYPOINTS = [(2.0, 0.0, 0.0), (4.0, 3.0, 0.0), (1.0, 5.0, 0.0)]  # x, y, z in map frame


class PauseMonitor(Node):
    def __init__(self):
        super().__init__('pause_monitor')
        self.pause_requested = False
        self.create_subscription(Bool, '/pause_nav', self.pause_cb, 10)

    def pause_cb(self, msg):
        if msg.data:
            self.pause_requested = True


def make_pose(navigator, x, y):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.w = 1.0
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator()
    monitor = PauseMonitor()

    goals = [make_pose(navigator, x, y) for x, y, _ in WAYPOINTS]
    navigator.get_logger().info(f'Starting mission with {len(goals)} waypoints')
    navigator.followWaypoints(goals)

    canceled_by_pause = False
    while not navigator.isTaskComplete():
        rclpy.spin_once(monitor, timeout_sec=0.05)
        if monitor.pause_requested and not canceled_by_pause:
            navigator.get_logger().warn('/pause_nav received: aborting active navigation task')
            navigator.cancelTask()
            canceled_by_pause = True
        time.sleep(0.05)

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        navigator.get_logger().info('Mission succeeded: all waypoints reached')
    elif result == TaskResult.CANCELED:
        navigator.get_logger().warn('Mission canceled')
    else:
        navigator.get_logger().error('Mission failed')

    monitor.destroy_node()
    navigator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
