#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import math
from tf2_ros import Buffer, TransformListener
import time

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

def get_robot_xy(nav, tf_buffer, timeout = 5.0):
    deadline = time.time()+timeout
    while time.time() < deadline:
        rclpy.spin_once(nav, timeout_sec=0.1)
        try:
            t = tf_buffer.lookup_transform(
                'map', 'base_link',
                rclpy.time.Time()
            )
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            pass
    raise RuntimeError('Failed to read TF')

def make_path(nav, points, step=0.05):
    path = Path()
    path.header.frame_id = 'map'
    path.header.stamp = nav.get_clock().now().to_msg()

    for (x0, y0), (x1, y1) in zip(points[:-1], points[1:]):
        dist = math.hypot(x1 - x0, y1 - y0)
        yaw_deg = math.degrees(math.atan2(y1 - y0, x1 - x0))
        n = max(1, int(dist / step))
        for i in range(n):
            t = i / n
            path.poses.append(make_pose(nav, x0 + t*(x1-x0), y0 + t*(y1-y0), yaw_deg))
    x, y = points[-1]
    path.poses.append(make_pose(nav, x, y, 0))
    return path

def main():
    rclpy.init()
    nav = BasicNavigator()
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, nav)

    rx,ry = get_robot_xy(nav, tf_buffer)
    print(f'Robot at {rx:.2f}, {ry:.2f}')
    points = [
        (rx,ry),
        (0.0, 0.0),
        (3.0, 0.3),
        (3.0, -3.0),
        (0.0, -3.0),
    ]
    path = make_path(nav, points)

    nav.followPath(path)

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
