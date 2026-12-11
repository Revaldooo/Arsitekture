"""Sim glue nodes.

twist_stamper: Twist (/cmd_vel dari navigator) -> TwistStamped (untuk
    diff_drive_controller Gazebo yang versi ini hanya mendengar stamped).
odom_relay: /diff_drive_controller/odom -> /odom (topik konvensi ROS).
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class TwistStamper(Node):
    def __init__(self):
        super().__init__('twist_stamper')
        self.declare_parameter('in_topic', '/cmd_vel')
        self.declare_parameter('out_topic', '/diff_drive_controller/cmd_vel')
        self.declare_parameter('frame_id', 'base_footprint')
        in_t = self.get_parameter('in_topic').value
        out_t = self.get_parameter('out_topic').value
        self.sub = self.create_subscription(Twist, in_t, self.cb, 10)
        self.pub = self.create_publisher(TwistStamped, out_t, 10)

    def cb(self, msg: Twist):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.get_parameter('frame_id').value
        out.twist = msg
        self.pub.publish(out)


class OdomRelay(Node):
    def __init__(self):
        super().__init__('odom_relay')
        self.declare_parameter('log_interval', 1.0)
        self.sub_odom = self.create_subscription(
            Odometry, '/diff_drive_controller/odom', self.cb_odom, 10)
        self.sub_imu = self.create_subscription(
            Imu, '/imu', self.cb_imu, 10)
        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.last_imu = None
        self.last_log_time = 0.0

    def cb_imu(self, msg: Imu):
        self.last_imu = msg

    def cb_odom(self, msg: Odometry):
        self.pub.publish(msg)
        now = self.get_clock().now().nanoseconds * 1e-9
        interval = float(self.get_parameter('log_interval').value)
        if now - self.last_log_time >= interval:
            self.last_log_time = now
            pos = msg.pose.pose.position
            q = msg.pose.pose.orientation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))
            v_lin = msg.twist.twist.linear.x

            if self.last_imu is not None:
                gz = self.last_imu.angular_velocity.z
                ax = self.last_imu.linear_acceleration.x
                ay = self.last_imu.linear_acceleration.y
                az = self.last_imu.linear_acceleration.z
                imu_info = f"gyro_z={gz:+.2f} rad/s, accel=({ax:+.2f}, {ay:+.2f}, {az:+.2f}) m/s²"
            else:
                imu_info = "menunggu sensor IMU..."

            self.get_logger().info(
                f"[TELEMETRI] Odom: pos=({pos.x:+.3f}, {pos.y:+.3f})m, yaw={yaw_deg:+.1f}°, v={v_lin:.2f}m/s | IMU: {imu_info}"
            )


def main_stamper(args=None):
    rclpy.init(args=args)
    node = TwistStamper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


def main_relay(args=None):
    rclpy.init(args=args)
    node = OdomRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
