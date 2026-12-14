#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import math


def make_pose(nav, x, y, yaw_deg):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    yaw = math.radians(yaw_deg)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def main():
    rclpy.init()
    nav = BasicNavigator()

    waypoints = [
        make_pose(nav, 2.0 , 0.0, 0),
        make_pose(nav, 2.0 , -2.0, -180),
        make_pose(nav, -2.0, -2.0, 90),
        make_pose(nav, 4.1, -4.0, 0),
    ]

    nav.followWaypoints(waypoints)
    while not nav.isTaskComplete():
        pass

    result = nav.getResult()
    if result == TaskResult.SUCCEEDED:
        print('Goal reached')
    else:
        print('Failed:', result)

    rclpy.shutdown()


if __name__ == '__main__':
    main()
