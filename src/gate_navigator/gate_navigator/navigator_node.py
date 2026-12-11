"""Navigator: melewati gate dengan mengikuti titik tengah box merah-hijau.

FSM:
  SEEK    : Tunggu pasangan gate muncul; setelah 1 detik tanpa deteksi, maju 5 detik.
  SEARCH_ROTATE : Rotasi kiri di tempat sampai pasangan gate terlihat.
  APPROACH: Pasangan merah-hijau terlihat -> P-control menuju titik tengah,
            simpan Waypoint Odom di balik pilar untuk antisipasi blind spot.
  PASS    : Robot menuju titik tengah pasangan selama masih terlihat, lalu
            mengikuti Waypoint Odom bila masuk blind spot.
            Gate dianggap dilewati ketika sudah maju >= pass_dist.
  FINAL_PAIR: Saat gate merah-hijau tidak terlihat, menuju midpoint pasangan
              box biru-hijau jika pasangan terdeteksi.
  START_BLUE: Setelah midpoint final dilalui, menuju balok biru start dan
              berhenti pada jarak aman.
  FINISH  : Robot sudah mencapai jarak berhenti -> stop total.

Input : /gate/target (PointStamped, z = err_x [-1..1] menuju titik tengah)
        /gate/red_centroid (PointStamped, z = area)
        /gate/gate_detected (Bool, true bila merah dan hijau terlihat)
        /odom (nav_msgs/Odometry)
Output: /cmd_vel (geometry_msgs/Twist)
"""
import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PointStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Int32, String


class NavigatorNode(Node):
    def __init__(self):
        super().__init__('navigator_node')

        # -- Kecepatan & kontrol --
        self.declare_parameter('linear_speed', 0.10)      # m/s saat mendekati merah
        self.declare_parameter('max_angular', 0.45)       # rad/s max belok
        self.declare_parameter('kp_angular', 1.2)         # gain P belok ke target
        self.declare_parameter('min_linear', 0.03)        # lantai kecepatan maju
        self.declare_parameter('err_deadband', 0.04)      # zona mati error kecil

        # -- SEARCH --
        self.declare_parameter('search_delay', 1.0)       # tunggu sebelum mulai mencari
        self.declare_parameter('search_forward_time', 5.0)
        self.declare_parameter('search_forward_speed', 0.10)
        self.declare_parameter('search_forward_angular', 0.08)  # sedikit serong kiri
        self.declare_parameter('search_angular', 0.25)    # rad/s rotasi kiri
        self.declare_parameter('object_pass_speed', 0.08)
        self.declare_parameter('object_detect_timeout', 0.7)
        self.declare_parameter('start_blue_stop_distance', 0.20)

        # -- PASS --
        self.declare_parameter('pass_speed', 0.10)        # m/s menembus celah
        self.declare_parameter('pass_dist', 0.50)         # jarak lurus (m) untuk lolos gate
        self.declare_parameter('pass_time', 6.0)          # batas waktu PASS (detik)
        # Ambang area bbox merah (piksel^2) untuk masuk PASS.
        # Semakin besar nilai = robot harus lebih dekat sebelum masuk PASS.
        self.declare_parameter('pass_area_thresh', 1800.0)

        # -- Misc --
        self.declare_parameter('total_gates', 10)
        self.declare_parameter('cmd_rate_hz', 20.0)
        self.declare_parameter('gate_lost_timeout', 0.5)  # toleransi flicker (detik)

        # -- State --
        self.err_x = 0.0           # dari /gate/target .point.z
        self.red_area = 0.0        # dari /gate/red_centroid .point.z
        self.gate_ok = False
        self.last_seen = 0.0
        self.last_red_area = 0.0   # area terakhir sebelum hilang (untuk blind spot)

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.have_odom = False

        self.state = 'SEEK'
        self.gates_passed = 0
        self.search_lost_since = 0.0
        self.search_forward_start = 0.0
        self.final_pair_detected = False
        self.final_pair_err_x = 0.0
        self.last_final_pair_seen = 0.0
        self.start_blue_detected = False
        self.start_blue_err_x = 0.0
        self.start_blue_distance = 0.0
        self.last_start_blue_seen = 0.0

        self.pass_entry_x = 0.0
        self.pass_entry_y = 0.0
        self.pass_start = 0.0

        # Waypoint Odom: proyeksi posisi di balik pilar merah (kebal blind spot)
        self.waypoint_x = 0.0
        self.waypoint_y = 0.0
        self.have_waypoint = False

        # Subscriptions
        self.create_subscription(PointStamped, '/gate/target',       self.on_target, 10)
        self.create_subscription(PointStamped, '/gate/red_centroid', self.on_red,    10)
        self.create_subscription(Bool,         '/gate/gate_detected', self.on_det,   10)
        self.create_subscription(PointStamped, '/object/final_target',
                                 self.on_final_pair_target, 10)
        self.create_subscription(Bool, '/object/final_detected',
                                 self.on_final_pair_det, 10)
        self.create_subscription(PointStamped, '/object/start_blue_target',
                                 self.on_start_blue_target, 10)
        self.create_subscription(Bool, '/object/start_blue_detected',
                                 self.on_start_blue_det, 10)
        self.create_subscription(Odometry,     '/odom',              self.on_odom,   10)

        # Publishers
        self.pub_cmd   = self.create_publisher(Twist,  '/cmd_vel',         10)
        self.pub_state = self.create_publisher(String, '/nav/state',        10)
        self.pub_count = self.create_publisher(Int32,  '/nav/gates_passed', 10)

        rate = float(self.get_parameter('cmd_rate_hz').value)
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            'navigator_node [Red-Green midpoint]: SEEK -> APPROACH -> PASS -> FINISH')

    # ---------- Callbacks ----------
    def on_target(self, msg: PointStamped):
        self.err_x = float(msg.point.z)     # err_x ternormalisasi [-1..1]
        self.last_seen = time.time()

    def on_red(self, msg: PointStamped):
        self.red_area = float(msg.point.z)  # luas kontur merah (piksel^2)
        if self.red_area > 0:
            self.last_red_area = self.red_area

    def on_det(self, msg: Bool):
        self.gate_ok = bool(msg.data)

    def on_final_pair_target(self, msg: PointStamped):
        self.final_pair_err_x = float(msg.point.z)
        self.last_final_pair_seen = time.time()

    def on_final_pair_det(self, msg: Bool):
        self.final_pair_detected = bool(msg.data)

    def on_start_blue_target(self, msg: PointStamped):
        self.start_blue_err_x = float(msg.point.x)
        self.start_blue_distance = float(msg.point.y)
        self.last_start_blue_seen = time.time()

    def on_start_blue_det(self, msg: Bool):
        self.start_blue_detected = bool(msg.data)

    def on_odom(self, msg: Odometry):
        self.robot_x = float(msg.pose.pose.position.x)
        self.robot_y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny, cosy)
        self.have_odom = True

    # ---------- Helper ----------
    def _enter_pass(self, reason: str):
        self.get_logger().info(f'[NAV] -> PASS ({reason})')
        self.state = 'PASS'
        self.pass_start = time.time()
        self.pass_entry_x = self.robot_x
        self.pass_entry_y = self.robot_y
        self.search_lost_since = 0.0
        self.search_forward_start = 0.0

    def _reset_after_pass(self):
        self.gate_ok = False
        self.have_waypoint = False
        self.last_seen = 0.0
        self.last_red_area = 0.0
        self.search_lost_since = 0.0
        self.search_forward_start = 0.0

    def _search_command(self, now, waiting_state, rotate_state, forward_state=None):
        cmd = Twist()
        search_states = (waiting_state, rotate_state)
        if forward_state is not None:
            search_states += (forward_state,)
        if self.state not in search_states:
            self.state = waiting_state
            self.search_lost_since = now
            self.search_forward_start = 0.0
        elif self.search_lost_since == 0.0:
            self.search_lost_since = now

        delay = float(self.get_parameter('search_delay').value)
        if self.state == waiting_state and now - self.search_lost_since >= delay:
            if forward_state is None:
                self.state = rotate_state
            else:
                self.state = forward_state
                self.search_forward_start = now

        if self.state == forward_state and forward_state is not None:
            forward_time = float(self.get_parameter('search_forward_time').value)
            if now - self.search_forward_start >= forward_time:
                self.state = rotate_state
            else:
                cmd.linear.x = float(self.get_parameter('search_forward_speed').value)
                cmd.angular.z = float(
                    self.get_parameter('search_forward_angular').value)

        if self.state == rotate_state:
            cmd.angular.z = abs(float(self.get_parameter('search_angular').value))
        return cmd

    def _object_tracking_command(self, err_x):
        cmd = Twist()
        cmd.linear.x = float(self.get_parameter('object_pass_speed').value)
        db = float(self.get_parameter('err_deadband').value)
        kp = float(self.get_parameter('kp_angular').value)
        vmax = float(self.get_parameter('max_angular').value)
        err = err_x if abs(err_x) > db else 0.0
        cmd.angular.z = max(-vmax, min(vmax, -kp * err))
        return cmd

    def _start_blue_tracking_command(self):
        stop_distance = float(self.get_parameter('start_blue_stop_distance').value)
        speed_limit = float(self.get_parameter('object_pass_speed').value)
        remaining = max(0.0, self.start_blue_distance - stop_distance)
        cmd = Twist()
        cmd.linear.x = min(speed_limit, max(0.02, remaining * 0.5))
        db = float(self.get_parameter('err_deadband').value)
        kp = float(self.get_parameter('kp_angular').value)
        vmax = float(self.get_parameter('max_angular').value)
        err = self.start_blue_err_x if abs(self.start_blue_err_x) > db else 0.0
        cmd.angular.z = max(-vmax, min(vmax, -kp * err))
        return cmd

    # ---------- Tick ----------
    def tick(self):
        now = time.time()
        timeout = float(self.get_parameter('gate_lost_timeout').value)
        seen   = (now - self.last_seen) < timeout and self.gate_ok
        total  = int(self.get_parameter('total_gates').value)
        cmd    = Twist()

        final_states = (
            'FINAL_PAIR_SEARCH', 'FINAL_PAIR_FORWARD',
            'FINAL_PAIR_ROTATE', 'FINAL_PAIR_PASS',
            'START_BLUE_SEARCH', 'START_BLUE_ROTATE',
            'START_BLUE_APPROACH', 'FINISH')
        object_timeout = float(self.get_parameter('object_detect_timeout').value)
        final_pair_seen = (
            self.final_pair_detected and
            now - self.last_final_pair_seen < object_timeout)
        start_blue_seen = (
            self.start_blue_detected and
            now - self.last_start_blue_seen < object_timeout)
        final_pair_states = (
            'FINAL_PAIR_SEARCH', 'FINAL_PAIR_FORWARD',
            'FINAL_PAIR_ROTATE', 'FINAL_PAIR_PASS')
        if seen and self.state in final_pair_states:
            self.get_logger().info(
                'Gate merah-hijau masih terlihat; prioritaskan midpoint gate.')
            self.state = 'APPROACH'
            self.search_lost_since = 0.0
            self.search_forward_start = 0.0
        elif (
            not seen
            and self.state not in final_states
            and self.state not in ('APPROACH', 'PASS', 'FINISH')
            and (self.gates_passed >= total or final_pair_seen)
        ):
            if final_pair_seen:
                self.get_logger().info(
                    'Pasangan box biru-hijau terdeteksi tanpa gate; '
                    'menuju midpoint pasangan.')
            else:
                self.get_logger().info(
                    'Semua gate selesai; mencari pasangan box biru-hijau.')
            self.state = 'FINAL_PAIR_SEARCH'
            self.search_lost_since = 0.0
            self.search_forward_start = 0.0

        # ============== FINISH ==============
        if self.state == 'FINISH':
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        # ============== PASS ==============
        elif self.state == 'PASS':
            cmd.linear.x = float(self.get_parameter('pass_speed').value)

            if seen:
                # Arahkan robot ke titik tengah merah-hijau yang dihitung vision.
                kp = float(self.get_parameter('kp_angular').value)
                vmax = float(self.get_parameter('max_angular').value)
                db = float(self.get_parameter('err_deadband').value)
                err = self.err_x if abs(self.err_x) > db else 0.0
                cmd.angular.z = max(-vmax, min(vmax, -kp * err))
            elif self.have_waypoint and self.have_odom:
                # Gunakan waypoint odometri saat kamera kehilangan salah satu box.
                dx = self.waypoint_x - self.robot_x
                dy = self.waypoint_y - self.robot_y
                target_yaw = math.atan2(dy, dx)
                yaw_err = (target_yaw - self.robot_yaw + math.pi) % (2.0 * math.pi) - math.pi
                cmd.angular.z = max(-0.25, min(0.25, 0.9 * yaw_err))
            else:
                cmd.angular.z = 0.0

            travelled  = math.hypot(self.robot_x - self.pass_entry_x,
                                    self.robot_y - self.pass_entry_y)
            pass_dist  = float(self.get_parameter('pass_dist').value)
            pass_time  = float(self.get_parameter('pass_time').value)

            if self.have_odom and travelled >= pass_dist:
                self.gates_passed += 1
                self.get_logger().info(
                    f'>>> Gate {self.gates_passed}/{total} DILEWATI (maju {travelled:.2f} m)')
                self.state = 'SEEK'
                self._reset_after_pass()
            elif (now - self.pass_start) > pass_time:
                self.get_logger().warn(
                    f'PASS timeout (maju {travelled:.2f} m), kembali SEEK')
                self.state = 'SEEK'
                self._reset_after_pass()

        # ============== FINAL BLUE-GREEN PAIR ==============
        elif self.state in ('FINAL_PAIR_SEARCH', 'FINAL_PAIR_FORWARD',
                            'FINAL_PAIR_ROTATE'):
            object_timeout = float(self.get_parameter('object_detect_timeout').value)
            final_pair_seen = (
                self.final_pair_detected and
                now - self.last_final_pair_seen < object_timeout)
            if final_pair_seen:
                self.state = 'FINAL_PAIR_PASS'
                self.search_lost_since = 0.0
                self.search_forward_start = 0.0
                cmd = self._object_tracking_command(self.final_pair_err_x)
            else:
                cmd = self._search_command(
                    now, 'FINAL_PAIR_SEARCH', 'FINAL_PAIR_ROTATE')

        elif self.state == 'FINAL_PAIR_PASS':
            if final_pair_seen:
                cmd = self._object_tracking_command(self.final_pair_err_x)
            elif now - self.last_final_pair_seen >= object_timeout:
                self.get_logger().info(
                    'Midpoint pasangan tercapai; mencari balok biru start.')
                self.state = 'START_BLUE_SEARCH'
                self.search_lost_since = 0.0
                self.search_forward_start = 0.0
                cmd = self._search_command(
                    now, 'START_BLUE_SEARCH', 'START_BLUE_ROTATE')
            else:
                cmd = self._object_tracking_command(self.final_pair_err_x)

        elif self.state in ('START_BLUE_SEARCH', 'START_BLUE_ROTATE'):
            if start_blue_seen:
                self.state = 'START_BLUE_APPROACH'
                self.search_lost_since = 0.0
                cmd = self._start_blue_tracking_command()
            else:
                cmd = self._search_command(
                    now, 'START_BLUE_SEARCH', 'START_BLUE_ROTATE')

        elif self.state == 'START_BLUE_APPROACH':
            if start_blue_seen:
                stop_distance = float(
                    self.get_parameter('start_blue_stop_distance').value)
                if self.start_blue_distance <= stop_distance:
                    self.get_logger().info(
                        f'Balok biru tercapai pada jarak '
                        f'{self.start_blue_distance:.2f} m; berhenti.')
                    self.state = 'FINISH'
                else:
                    cmd = self._start_blue_tracking_command()
            else:
                self.get_logger().warn(
                    'Balok biru hilang saat didekati; mencari ulang.')
                self.state = 'START_BLUE_SEARCH'
                self.search_lost_since = 0.0
                self.search_forward_start = 0.0
                cmd = self._search_command(
                    now, 'START_BLUE_SEARCH', 'START_BLUE_ROTATE')

        # ============== APPROACH ==============
        elif seen:
            self.state = 'APPROACH'
            self.search_lost_since = 0.0
            self.search_forward_start = 0.0
            kp   = float(self.get_parameter('kp_angular').value)
            vmax = float(self.get_parameter('max_angular').value)
            base = float(self.get_parameter('linear_speed').value)
            db   = float(self.get_parameter('err_deadband').value)

            # P-control belok menuju titik tengah pasangan merah-hijau.
            err = self.err_x if abs(self.err_x) > db else 0.0
            cmd.angular.z = max(-vmax, min(vmax, -kp * err))
            # Perlambat maju jika masih banyak koreksi belok
            cmd.linear.x  = max(
                float(self.get_parameter('min_linear').value),
                base * (1.0 - min(0.7, abs(err) * 1.5))
            )

            # Update Waypoint Odom: posisi melewati pilar (di sebelah kanannya)
            if self.have_odom and self.red_area > 0:
                # Estimasi jarak ke pilar dengan model pinhole (f≈554px, d_pilar=0.05m)
                # Area bbox ≈ (f * d_pilar / dist)^2 -> dist = f * d_pilar / sqrt(area)
                dist_est = max(0.05, (554.0 * 0.05) / math.sqrt(max(1.0, self.red_area)))
                # Waypoint: sedikit di sebelah kanan-belakang pilar
                side_offset = 0.18          # meter ke kanan pilar secara fisik
                pass_dist_p = float(self.get_parameter('pass_dist').value)
                # Arah kanan robot (yaw - 90°)
                right_yaw = self.robot_yaw - math.pi / 2.0
                self.waypoint_x = (self.robot_x
                                   + dist_est * math.cos(self.robot_yaw)
                                   + side_offset * math.cos(right_yaw)
                                   + pass_dist_p * math.cos(self.robot_yaw))
                self.waypoint_y = (self.robot_y
                                   + dist_est * math.sin(self.robot_yaw)
                                   + side_offset * math.sin(right_yaw)
                                   + pass_dist_p * math.sin(self.robot_yaw))
                self.have_waypoint = True

            # Cek kondisi masuk PASS: pilar merah sudah sangat besar (sangat dekat)
            area_thresh = float(self.get_parameter('pass_area_thresh').value)
            if self.red_area >= area_thresh:
                self._enter_pass(f'pilar dekat, area={self.red_area:.0f}px²')

        # ============== SEEK / SEARCH ==============
        else:
            # Pilar merah tiba-tiba hilang padahal sebelumnya sudah sangat dekat
            # -> Robot sudah sangat dekat, langsung PASS ke Waypoint
            if self.state == 'APPROACH' and self.last_red_area >= float(
                    self.get_parameter('pass_area_thresh').value) * 0.7 and self.have_waypoint:
                self._enter_pass('blind spot kamera')
                cmd.linear.x = float(self.get_parameter('pass_speed').value)
                cmd.angular.z = 0.0
            else:
                cmd = self._search_command(
                    now, 'SEEK', 'SEARCH_ROTATE', 'SEARCH_FORWARD')

        self.pub_cmd.publish(cmd)
        self.pub_state.publish(String(data=self.state))
        self.pub_count.publish(Int32(data=self.gates_passed))


def main(args=None):
    rclpy.init(args=args)
    node = NavigatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
