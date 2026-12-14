#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

import serial
import threading
import math
from tf2_ros import TransformBroadcaster


def rpy_to_quaternion(roll, pitch, yaw):
    cy, sy = math.cos(yaw * 0.5),   math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5),  math.sin(roll * 0.5)
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return qx, qy, qz, qw


class ESP32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')

        self.declare_parameter('port',         '/dev/ttyUSB1')
        self.declare_parameter('baudrate',     115200)
        self.declare_parameter('wheel_base',   0.179)
        self.declare_parameter('wheel_radius', 0.0325)
        self.declare_parameter('ppr',          4000)
        self.declare_parameter('odom_frame',   'odom')
        self.declare_parameter('base_frame',   'base_link')
        self.declare_parameter('imu_frame',    'imu_link')
        self.declare_parameter('publish_tf',   False)

        port      = self.get_parameter('port').value
        baudrate  = self.get_parameter('baudrate').value
        self.L    = self.get_parameter('wheel_base').value
        self.R    = self.get_parameter('wheel_radius').value
        self.PPR  = self.get_parameter('ppr').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.imu_frame  = self.get_parameter('imu_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value

        self.meters_per_tick = (2.0 * math.pi * self.R) / float(self.PPR)

        try:
            self.ser = serial.Serial()
            self.ser.port = port
            self.ser.baudrate = baudrate
            self.ser.timeout = 1.0
            self.ser.dtr = False
            self.ser.rts = False
            self.ser.exclusive = True
            self.ser.open()
            self.get_logger().info(f'Serial connected: {port} @ {baudrate}')
        except serial.SerialException as e:
            self.get_logger().error(f'Serial open failed: {e}')
            raise

        self.x     = 0.0
        self.y     = 0.0
        self.theta = 0.0
        self.vx    = 0.0
        self.vz    = 0.0
        self.enc_l = 0
        self.enc_r = 0

        self.last_enc_time = self.get_clock().now()
        self.odom_lock = threading.Lock()

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.pub_enc  = self.create_publisher(String,   '/wheel/encoder', qos)
        self.pub_vel  = self.create_publisher(Twist,    '/wheel/vel',     qos)
        self.pub_imu  = self.create_publisher(Imu,      '/imu/data',      qos)
        self.pub_odom = self.create_publisher(Odometry, '/odom/raw',          10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)

        self.odom_timer = self.create_timer(0.02, self.timer_odom_cb)

        self.running = True
        self.read_thread = threading.Thread(target=self._serial_read_loop, daemon=True)
        self.read_thread.start()

        self.get_logger().info('Tango SteveC2 bridge started. Odom fixed at 50Hz.')

    def cmd_vel_cb(self, msg: Twist):
        vx = msg.linear.x
        vz = msg.angular.z
        serial_cmd = f'VX:{vx:.4f},WY:{vz:.4f}\n'
        try:
            self.ser.write(serial_cmd.encode())
        except serial.SerialException as e:
            self.get_logger().warn(f'Serial write error: {e}')

    def send_pid(self, kp, ki, kd, kff):
        """option: ตั้ง PID gain ขณะรัน (เรียกจาก service/param ภายนอกได้)"""
        try:
            self.ser.write(f'PID:{kp:.3f},{ki:.3f},{kd:.3f},{kff:.3f}\n'.encode())
        except serial.SerialException as e:
            self.get_logger().warn(f'Serial write error: {e}')

    def _serial_read_loop(self):

        if self.ser.in_waiting > 0:
            self.ser.reset_input_buffer()

        while self.running:
            try:

                if self.ser.in_waiting > 2048:
                    self.get_logger().warn('Serial buffer bloat! Flushing to catch up...')
                    self.ser.reset_input_buffer()
                    continue

                raw = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not raw:
                    continue

                if raw.startswith('en:'):
                    parts = raw[3:].split(',')
                    if len(parts) == 2:
                        delta_l = int(parts[0])
                        delta_r = int(parts[1])
                        self._handle_encoder(delta_l, delta_r, raw)

                elif raw.startswith('sp:'):
                    parts = raw[3:].split(',')
                    if len(parts) == 2:
                        self._handle_wheel_speed(float(parts[0]), float(parts[1]))

                elif raw.startswith('im:'):
                    parts = raw[3:].split(',')
                    if len(parts) == 9:
                        self._handle_imu([float(p) for p in parts])

                elif raw.startswith('pid:'):
                    self.get_logger().info(f'Board PID set: {raw[4:]}')

                else:
                    self.get_logger().debug(f'board: {raw}')

            except (ValueError, UnicodeDecodeError):
                pass
            except serial.SerialException as e:
                self.get_logger().error(f'Serial read error: {e}')
                break

    def _handle_encoder(self, delta_l: int, delta_r: int, raw: str):
        now = self.get_clock().now()

        msg = String()
        msg.data = raw
        self.pub_enc.publish(msg)

        dt = (now - self.last_enc_time).nanoseconds / 1e9
        self.last_enc_time = now

        d_left  = delta_l * self.meters_per_tick
        d_right = delta_r * self.meters_per_tick

        d_s     = (d_right + d_left) / 2.0
        d_theta = (d_right - d_left) / self.L

        with self.odom_lock:
            self.enc_l += delta_l
            self.enc_r += delta_r
            mid_theta = self.theta + d_theta
            self.x    += d_s * math.cos(mid_theta)
            self.y    += d_s * math.sin(mid_theta)
            self.theta = self._wrap(self.theta + d_theta)

            if dt > 0.0:
                self.vx = d_s / dt
                self.vz = d_theta / dt
            else:
                self.vx = 0.0
                self.vz = 0.0

    def _handle_wheel_speed(self, sp_l: float, sp_r: float):
        msg = Twist()
        msg.linear.x  = (sp_r + sp_l) / 2.0
        msg.angular.z = (sp_r - sp_l) / self.L
        self.pub_vel.publish(msg)

    def _handle_imu(self, v):
        ax, ay, az, gx, gy, gz, roll, pitch, yaw = v
        imu = Imu()
        imu.header.stamp    = self.get_clock().now().to_msg()
        imu.header.frame_id = self.imu_frame

        qx, qy, qz, qw = rpy_to_quaternion(roll, pitch, yaw)
        imu.orientation.x = qx
        imu.orientation.y = qy
        imu.orientation.z = qz
        imu.orientation.w = qw

        imu.angular_velocity.x = gx
        imu.angular_velocity.y = gy
        imu.angular_velocity.z = gz

        imu.linear_acceleration.x = ax
        imu.linear_acceleration.y = ay
        imu.linear_acceleration.z = az

        imu.orientation_covariance[0]         = 0.01
        imu.orientation_covariance[4]         = 0.01
        imu.orientation_covariance[8]         = 0.02
        imu.angular_velocity_covariance[0]    = 0.001
        imu.angular_velocity_covariance[4]    = 0.001
        imu.angular_velocity_covariance[8]    = 0.001
        imu.linear_acceleration_covariance[0] = 0.04
        imu.linear_acceleration_covariance[4] = 0.04
        imu.linear_acceleration_covariance[8] = 0.04

        self.pub_imu.publish(imu)

    def timer_odom_cb(self):
        now = self.get_clock().now()

        with self.odom_lock:

            dt_last = (now - self.last_enc_time).nanoseconds / 1e9
            if dt_last > 0.5:
                self.vx = 0.0
                self.vz = 0.0

            x, y, theta = self.x, self.y, self.theta
            vx, vz = self.vx, self.vz

        qz = math.sin(theta / 2.0)
        qw = math.cos(theta / 2.0)

        if self.publish_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp    = now.to_msg()
            tf_msg.header.frame_id = self.odom_frame
            tf_msg.child_frame_id  = self.base_frame
            tf_msg.transform.translation.x = x
            tf_msg.transform.translation.y = y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            #self.tf_broadcaster.sendTransform(tf_msg)

        odom = Odometry()
        odom.header.stamp    = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id  = self.base_frame
        odom.pose.pose.position.x    = x
        odom.pose.pose.position.y    = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x    = vx
        odom.twist.twist.angular.z   = vz

        odom.pose.covariance[0]   = 0.01
        odom.pose.covariance[7]   = 0.01
        odom.pose.covariance[35]  = 0.05
        odom.twist.covariance[0]  = 0.01
        odom.twist.covariance[35] = 0.05

        self.pub_odom.publish(odom)

    @staticmethod
    def _wrap(a):
        """wrap มุมให้อยู่ใน (-pi, pi]"""
        return math.atan2(math.sin(a), math.cos(a))

    def destroy_node(self):
        self.running = False
        if hasattr(self, 'ser') and self.ser.is_open:
            try:
                self.ser.write(b'VX:0.0000,WY:0.0000\n')
            except serial.SerialException:
                pass
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ESP32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
