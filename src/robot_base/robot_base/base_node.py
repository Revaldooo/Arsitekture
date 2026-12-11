"""robot_base / base_node: jembatan Mini PC <-> ESP32 + wheel odometry.

Tugas ESP32 (lihat firmware/esp32_diffbot):
  - baca encoder kiri/kanan (ticks)
  - kontrol PWM + arah motor via motor driver
  - terima perintah kecepatan dari Mini PC
  - kirim data encoder ke Mini PC

Tugas node ini (Mini PC, ROS 2):
  - subscribe /cmd_vel (dari gate_navigator / teleop)
  - konversi ke (vl, vr) wheel speeds -> kirim serial "V,<vl>,<vr>\\n" ke ESP32
  - baca serial "E,<left_ticks>,<right_ticks>\\n" dari ESP32 (10-50 Hz)
  - hitung odometry differential-drive -> publish /odom (nav_msgs/Odometry)
    + TF odom->base_footprint + /wheel_ticks info

Mode tanpa hardware: set use_serial:=false -> odometry diintegrasi murni dari
/cmd_vel (berguna untuk test vision+nav di laptop tanpa ESP32).

Parameter via YAML: robot_bringup/config/base_params.yaml
"""
import math
import time
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32MultiArray
from tf2_ros import TransformBroadcaster


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class BaseNode(Node):
    def __init__(self):
        super().__init__('base_node')
        self.declare_parameter('use_serial', False)
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.30)
        self.declare_parameter('ticks_per_rev', 1320.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('loop_hz', 50.0)
        self.declare_parameter('max_wheel_speed', 2.0)

        self.x = self.y = self.th = 0.0
        self.v = self.w = 0.0
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd = time.time()
        self.prev_l = self.prev_r = None

        self.ser = None
        self.ser_lock = threading.Lock()
        if bool(self.get_parameter('use_serial').value):
            self._open_serial()

        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 20)
        self.pub_ticks = self.create_publisher(Int32MultiArray, '/wheel_ticks', 10)
        self.tf = TransformBroadcaster(self)

        hz = float(self.get_parameter('loop_hz').value)
        self.timer = self.create_timer(1.0 / hz, self.update)
        self.last_t = time.time()
        mode = 'SERIAL->ESP32' if self.ser else 'FAKE-ODOM (tanpa ESP32)'
        self.get_logger().info(f'base_node mode={mode}')

    # ---- serial ----
    def _open_serial(self):
        try:
            import serial
            port = self.get_parameter('serial_port').value
            baud = int(self.get_parameter('baud_rate').value)
            self.ser = serial.Serial(port, baud, timeout=0.05)
            time.sleep(1.5)
            self.get_logger().info(f'Serial terbuka: {port}@{baud}')
            threading.Thread(target=self._read_loop, daemon=True).start()
        except Exception as e:
            self.get_logger().warn(f'Serial gagal ({e}), fallback fake-odom')
            self.ser = None

    def _read_loop(self):
        buf = b''
        while rclpy.ok() and self.ser:
            try:
                chunk = self.ser.read(64)
                if not chunk:
                    continue
                buf += chunk
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    self._parse_encoder_line(line.decode(errors='ignore').strip())
            except Exception:
                time.sleep(0.05)

    def _parse_encoder_line(self, line: str):
        # format ESP32: "E,<left>,<right>"
        if not line.startswith('E,'):
            return
        try:
            _, ls, rs = line.split(',')
            self._on_ticks(int(ls), int(rs))
        except ValueError:
            pass

    # ---- callbacks ----
    def on_cmd(self, msg: Twist):
        self.cmd_v = float(msg.linear.x)
        self.cmd_w = float(msg.angular.z)
        self.last_cmd = time.time()
        # kirim ke ESP32: konversi unicycle -> wheel linear speeds
        r = float(self.get_parameter('wheel_radius').value)
        L = float(self.get_parameter('wheel_separation').value)
        vmax = float(self.get_parameter('max_wheel_speed').value)
        vl = clamp(self.cmd_v - self.cmd_w * L / 2.0, -vmax, vmax)
        vr = clamp(self.cmd_v + self.cmd_w * L / 2.0, -vmax, vmax)
        if self.ser:
            try:
                with self.ser_lock:
                    self.ser.write(f'V,{vl:.3f},{vr:.3f}\n'.encode())
            except Exception as e:
                self.get_logger().warn(f'tulis serial gagal: {e}')

    def _on_ticks(self, left: int, right: int):
        tpr = float(self.get_parameter('ticks_per_rev').value)
        r = float(self.get_parameter('wheel_radius').value)
        L = float(self.get_parameter('wheel_separation').value)
        if self.prev_l is None:
            self.prev_l, self.prev_r = left, right
            return
        dl = (left - self.prev_l) / tpr * 2 * math.pi * r
        dr = (right - self.prev_r) / tpr * 2 * math.pi * r
        # handle overflow kecil (32-bit) — abaikan loncatan raksasa
        if abs(dl) > 1.0 or abs(dr) > 1.0:
            self.prev_l, self.prev_r = left, right
            return
        self.prev_l, self.prev_r = left, right
        ds, dth = (dr + dl) / 2.0, (dr - dl) / L
        self.th += dth
        self.x += ds * math.cos(self.th)
        self.y += ds * math.sin(self.th)
        now = time.time()
        dt = max(1e-3, now - self.last_t)
        self.v, self.w = ds / dt, dth / dt
        self.pub_ticks.publish(Int32MultiArray(data=[left, right]))

    def update(self):
        now = time.time()
        dt = max(1e-3, now - self.last_t)
        self.last_t = now
        # cmd timeout -> stop
        if now - self.last_cmd > 0.5:
            self.cmd_v = self.cmd_w = 0.0
        # fake odom bila tanpa serial: integrasi cmd langsung
        if self.ser is None:
            self.v, self.w = self.cmd_v, self.cmd_w
            self.th += self.w * dt
            self.x += self.v * math.cos(self.th) * dt
            self.y += self.v * math.sin(self.th) * dt

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.get_parameter('odom_frame').value
        odom.child_frame_id = self.get_parameter('base_frame').value
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.th / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.th / 2.0)
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.w
        self.pub_odom.publish(odom)

        t = TransformStamped()
        t.header.stamp = odom.header.stamp
        t.header.frame_id = odom.header.frame_id
        t.child_frame_id = odom.child_frame_id
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = odom.pose.pose.orientation.z
        t.transform.rotation.w = odom.pose.pose.orientation.w
        self.tf.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = BaseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
