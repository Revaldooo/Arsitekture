"""Gate vision node: deteksi pasangan box MERAH-HIJAU dan target titik tengah.

Topik yang dipublish:
  /gate/red_centroid  (PointStamped)  cx, cy, area pilar merah
  /gate/green_centroid (PointStamped) cx, cy, area pilar hijau
  /gate/target        (PointStamped)  target_x, target_y, err_x [-1..1]
  /gate/gate_detected (Bool) true bila pasangan merah-hijau ditemukan
  /gate/debug_image   (Image)
"""
import cv2
import numpy as np
from datetime import datetime
from pathlib import Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PointStamped


# ---------- Konversi gambar tanpa cv_bridge_boost ----------
def imgmsg_to_cv2(msg: Image) -> np.ndarray:
    """sensor_msgs/Image -> OpenCV BGR8 (kebal crash ABI NumPy 1.x vs 2.x)."""
    img = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, -1))
    enc = msg.encoding.lower()
    if enc in ('rgb8', 'rgb'):
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    elif enc in ('mono8', 'gray'):
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    elif enc == 'rgba8':
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    elif enc == 'bgra8':
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    return img  # bgr8 / bgr


def cv2_to_imgmsg(cv_image: np.ndarray, encoding: str = 'bgr8', header=None) -> Image:
    """OpenCV BGR8 -> sensor_msgs/Image (tanpa cv_bridge_boost)."""
    msg = Image()
    if header is not None:
        msg.header = header
    msg.height, msg.width = cv_image.shape[:2]
    msg.encoding = encoding
    msg.is_bigendian = 0
    channels = 1 if len(cv_image.shape) == 2 else cv_image.shape[2]
    msg.step = msg.width * channels
    msg.data = cv_image.tobytes()
    return msg


# ---------- Node ----------
class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')

        # ---- Parameter ----
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('debug_topic', '/gate/debug_image')
        self.declare_parameter('show_window', False)
        self.declare_parameter('publish_debug', True)

        # HSV merah (2 range karena wrap hue 0/180)
        self.declare_parameter('red_h1_min', 0)
        self.declare_parameter('red_s1_min', 120)
        self.declare_parameter('red_v1_min', 70)
        self.declare_parameter('red_h1_max', 10)
        self.declare_parameter('red_s1_max', 255)
        self.declare_parameter('red_v1_max', 255)
        self.declare_parameter('red_h2_min', 170)
        self.declare_parameter('red_s2_min', 120)
        self.declare_parameter('red_v2_min', 70)
        self.declare_parameter('red_h2_max', 180)
        self.declare_parameter('red_s2_max', 255)
        self.declare_parameter('red_v2_max', 255)
        self.declare_parameter('green_h_min', 35)
        self.declare_parameter('green_s_min', 80)
        self.declare_parameter('green_v_min', 40)
        self.declare_parameter('green_h_max', 85)
        self.declare_parameter('green_s_max', 255)
        self.declare_parameter('green_v_max', 255)
        self.declare_parameter('blue_h_min', 95)
        self.declare_parameter('blue_s_min', 80)
        self.declare_parameter('blue_v_min', 40)
        self.declare_parameter('blue_h_max', 135)
        self.declare_parameter('blue_s_max', 255)
        self.declare_parameter('blue_v_max', 255)

        self.declare_parameter('min_contour_area', 150.0)
        self.declare_parameter('blur_kernel', 5)
        self.declare_parameter('morph_kernel', 5)
        self.declare_parameter('max_vertical_diff', 200.0)
        self.declare_parameter('object_box_aspect_min', 1.2)
        self.declare_parameter('final_green_box_aspect_min', 0.25)
        self.declare_parameter('final_green_box_aspect_max', 1.5)
        self.declare_parameter('final_green_box_min_rectangularity', 0.85)
        self.declare_parameter('blue_box_aspect_min', 0.25)
        self.declare_parameter('blue_box_aspect_max', 1.5)
        self.declare_parameter('blue_box_max_frame_fraction', 0.65)
        self.declare_parameter('start_blue_aspect_min', 1.2)
        self.declare_parameter('start_blue_aspect_max', 4.0)
        self.declare_parameter('start_blue_height_m', 0.25)
        self.declare_parameter('start_blue_depth_m', 0.08)
        self.declare_parameter('camera_horizontal_fov', 1.047)
        self.declare_parameter('capture_dir', 'box_captures')
        self.nav_state = ''

        cam_topic = self.get_parameter('camera_topic').value
        dbg_topic = self.get_parameter('debug_topic').value

        self.sub = self.create_subscription(Image, cam_topic, self.on_image, 10)
        self.create_subscription(String, '/nav/state', self.on_nav_state, 10)
        self.pub_red    = self.create_publisher(PointStamped, '/gate/red_centroid', 10)
        self.pub_green  = self.create_publisher(PointStamped, '/gate/green_centroid', 10)
        self.pub_target = self.create_publisher(PointStamped, '/gate/target', 10)
        self.pub_det    = self.create_publisher(Bool, '/gate/gate_detected', 10)
        self.pub_final_target = self.create_publisher(PointStamped, '/object/final_target', 10)
        self.pub_final_det = self.create_publisher(Bool, '/object/final_detected', 10)
        self.pub_start_blue_target = self.create_publisher(
            PointStamped, '/object/start_blue_target', 10)
        self.pub_start_blue_det = self.create_publisher(
            Bool, '/object/start_blue_detected', 10)
        self.pub_debug  = self.create_publisher(Image, dbg_topic, 10)

        self.get_logger().info(
            f'vision_node [gate midpoint + final boxes] subscribe {cam_topic}, debug->{dbg_topic}'
        )

    # ---------- Helpers ----------
    def on_nav_state(self, msg: String):
        self.nav_state = msg.data

    def _hsv_params(self):
        p = self.get_parameter
        lo1 = np.array([p('red_h1_min').value, p('red_s1_min').value, p('red_v1_min').value])
        hi1 = np.array([p('red_h1_max').value, p('red_s1_max').value, p('red_v1_max').value])
        lo2 = np.array([p('red_h2_min').value, p('red_s2_min').value, p('red_v2_min').value])
        hi2 = np.array([p('red_h2_max').value, p('red_s2_max').value, p('red_v2_max').value])
        return lo1, hi1, lo2, hi2

    def _green_hsv_range(self):
        p = self.get_parameter
        lower = np.array([p('green_h_min').value,
                          p('green_s_min').value,
                          p('green_v_min').value])
        upper = np.array([p('green_h_max').value,
                          p('green_s_max').value,
                          p('green_v_max').value])
        return lower, upper

    def _blue_hsv_range(self):
        p = self.get_parameter
        lower = np.array([p('blue_h_min').value,
                          p('blue_s_min').value,
                          p('blue_v_min').value])
        upper = np.array([p('blue_h_max').value,
                          p('blue_s_max').value,
                          p('blue_v_max').value])
        return lower, upper

    @staticmethod
    def _contour_candidates(mask, min_area):
        """Return semua kontur valid beserta centroid dan bounding box-nya."""
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        for c in contours:
            a = float(cv2.contourArea(c))
            if a < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            cx = x + bw / 2.0
            cy = y + bh / 2.0
            candidates.append((cx, cy, a, x, y, bw, bh))
        return candidates

    @staticmethod
    def _largest_box_candidate(candidates, min_aspect):
        box_candidates = [
            candidate for candidate in candidates
            if candidate[5] / max(1.0, candidate[6]) >= min_aspect
        ]
        return max(box_candidates, key=lambda item: item[2], default=None)

    @staticmethod
    def _final_green_box_candidates(candidates, min_aspect, max_aspect,
                                    min_rectangularity):
        return [
            candidate for candidate in candidates
            if min_aspect <= candidate[5] / max(1.0, candidate[6]) <= max_aspect
            and candidate[2] / (candidate[5] * candidate[6]) >= min_rectangularity
        ]

    @staticmethod
    def _blue_box_candidates(candidates, image_width, image_height,
                             min_aspect, max_aspect, max_frame_fraction):
        image_area = float(image_width * image_height)
        return [
            candidate for candidate in candidates
            if min_aspect <= candidate[5] / max(1.0, candidate[6]) <= max_aspect
            and candidate[5] * candidate[6] / image_area <= max_frame_fraction
        ]

    @staticmethod
    def _start_blue_candidates(candidates, image_width, image_height,
                               min_aspect, max_aspect, max_frame_fraction):
        image_area = float(image_width * image_height)
        return [
            candidate for candidate in candidates
            if min_aspect <= candidate[5] / max(1.0, candidate[6]) <= max_aspect
            and candidate[5] * candidate[6] / image_area <= max_frame_fraction
        ]

    @staticmethod
    def _match_pair(red_candidates, green_candidates, max_vertical_diff):
        pairs = [
            (red, green)
            for red in red_candidates
            for green in green_candidates
            if abs(red[1] - green[1]) <= max_vertical_diff
        ]
        if not pairs:
            return None
        return max(
            pairs,
            key=lambda pair: (min(pair[0][5] * pair[0][6],
                                  pair[1][5] * pair[1][6]),
                              pair[0][5] * pair[0][6] + pair[1][5] * pair[1][6],
                              -abs(pair[0][1] - pair[1][1]))
        )

    @staticmethod
    def _publish_centroid(publisher, candidate, stamp, frame):
        msg = PointStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        if candidate is not None:
            msg.point.x, msg.point.y, msg.point.z = candidate[:3]
        publisher.publish(msg)

    def _publish_final_pair_target(self, pair, image_width, stamp, frame):
        if pair is None:
            self.pub_final_det.publish(Bool(data=False))
            return
        self.pub_final_det.publish(Bool(data=True))
        blue_box, green_box = pair
        target_x = (blue_box[0] + green_box[0]) / 2.0
        target_y = (blue_box[1] + green_box[1]) / 2.0
        error = (target_x - image_width / 2.0) / (image_width / 2.0)
        target = PointStamped()
        target.header.stamp = stamp
        target.header.frame_id = frame
        target.point.x = target_x
        target.point.y = target_y
        target.point.z = max(-1.0, min(1.0, error))
        self.pub_final_target.publish(target)

    def _publish_start_blue_target(self, candidate, image_width, stamp, frame):
        if candidate is None:
            self.pub_start_blue_det.publish(Bool(data=False))
            return
        fx = image_width / (
            2.0 * np.tan(float(self.get_parameter('camera_horizontal_fov').value) / 2.0))
        box_height = max(1.0, float(candidate[6]))
        object_height = float(self.get_parameter('start_blue_height_m').value)
        object_depth = float(self.get_parameter('start_blue_depth_m').value)
        distance = max(0.0, fx * object_height / box_height - object_depth / 2.0)
        error = (candidate[0] - image_width / 2.0) / (image_width / 2.0)
        target = PointStamped()
        target.header.stamp = stamp
        target.header.frame_id = frame
        target.point.x = max(-1.0, min(1.0, error))
        target.point.y = distance
        self.pub_start_blue_target.publish(target)
        self.pub_start_blue_det.publish(Bool(data=True))

    def _capture_box(self, bgr, candidate, color):
        _, _, _, box_x, box_y, width, height = candidate
        margin = max(4, int(max(width, height) * 0.1))
        x0 = max(0, box_x - margin)
        y0 = max(0, box_y - margin)
        x1 = min(bgr.shape[1], box_x + width + margin)
        y1 = min(bgr.shape[0], box_y + height + margin)
        capture_dir = Path(str(self.get_parameter('capture_dir').value)).expanduser()
        if not capture_dir.is_absolute():
            capture_dir = Path.cwd() / capture_dir
        capture_dir.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        filename = capture_dir / f'{color}_box_{timestamp}.jpg'
        if not cv2.imwrite(str(filename), bgr[y0:y1, x0:x1]):
            raise OSError(f'OpenCV gagal menulis gambar ke {filename}')
        self.get_logger().debug(f'Gambar box {color} disimpan: {filename}')

    # ---------- Callback ----------
    def on_image(self, msg: Image):
        try:
            bgr = imgmsg_to_cv2(msg)
        except Exception as e:
            self.get_logger().warn(f'imgmsg_to_cv2 gagal: {e}')
            return

        h, w = bgr.shape[:2]
        k = int(self.get_parameter('blur_kernel').value)
        k = k + 1 if k % 2 == 0 else k
        k = max(1, k)
        blurred = cv2.GaussianBlur(bgr, (k, k), 0) if k > 1 else bgr
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)

        lo1, hi1, lo2, hi2 = self._hsv_params()
        mask_r = cv2.bitwise_or(cv2.inRange(hsv, lo1, hi1), cv2.inRange(hsv, lo2, hi2))
        green_lo, green_hi = self._green_hsv_range()
        mask_g = cv2.inRange(hsv, green_lo, green_hi)
        blue_lo, blue_hi = self._blue_hsv_range()
        mask_b = cv2.inRange(hsv, blue_lo, blue_hi)

        mk = int(self.get_parameter('morph_kernel').value)
        if mk > 1:
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (mk, mk))
            mask_r = cv2.morphologyEx(mask_r, cv2.MORPH_OPEN, kernel)
            mask_r = cv2.morphologyEx(mask_r, cv2.MORPH_CLOSE, kernel)
            mask_g = cv2.morphologyEx(mask_g, cv2.MORPH_OPEN, kernel)
            mask_g = cv2.morphologyEx(mask_g, cv2.MORPH_CLOSE, kernel)
            mask_b = cv2.morphologyEx(mask_b, cv2.MORPH_OPEN, kernel)
            mask_b = cv2.morphologyEx(mask_b, cv2.MORPH_CLOSE, kernel)

        min_area = float(self.get_parameter('min_contour_area').value)
        max_vertical_diff = float(self.get_parameter('max_vertical_diff').value)
        red_candidates = self._contour_candidates(mask_r, min_area)
        green_candidates = self._contour_candidates(mask_g, min_area)
        blue_candidates = self._contour_candidates(mask_b, min_area)
        box_aspect_min = float(self.get_parameter('object_box_aspect_min').value)
        blue_box_candidates = self._blue_box_candidates(
            blue_candidates, w, h,
            float(self.get_parameter('blue_box_aspect_min').value),
            float(self.get_parameter('blue_box_aspect_max').value),
            float(self.get_parameter('blue_box_max_frame_fraction').value))
        start_blue_candidates = self._start_blue_candidates(
            blue_candidates, w, h,
            float(self.get_parameter('start_blue_aspect_min').value),
            float(self.get_parameter('start_blue_aspect_max').value),
            float(self.get_parameter('blue_box_max_frame_fraction').value))
        green_box_candidates = self._final_green_box_candidates(
            green_candidates,
            float(self.get_parameter('final_green_box_aspect_min').value),
            float(self.get_parameter('final_green_box_aspect_max').value),
            float(self.get_parameter('final_green_box_min_rectangularity').value))
        blue_box = max(blue_box_candidates, key=lambda item: item[2], default=None)
        start_blue_box = max(
            start_blue_candidates, key=lambda item: item[2], default=None)
        green_box = max(green_box_candidates, key=lambda item: item[2], default=None)
        final_pair = (
            (blue_box, green_box)
            if blue_box is not None and green_box is not None
            else None
        )
        gate_green_candidates = [
            candidate for candidate in green_candidates
            if candidate[5] / max(1.0, candidate[6]) < box_aspect_min
        ]
        pair = self._match_pair(red_candidates, gate_green_candidates, max_vertical_diff)
        red = pair[0] if pair else max(red_candidates, key=lambda item: item[2], default=None)
        green = pair[1] if pair else max(
            green_candidates, key=lambda item: item[2], default=None)

        stamp = msg.header.stamp
        frame = msg.header.frame_id or 'camera_optical'

        self._publish_centroid(self.pub_red, red, stamp, frame)
        self._publish_centroid(self.pub_green, green, stamp, frame)
        self._publish_final_pair_target(final_pair, w, stamp, frame)
        self._publish_start_blue_target(start_blue_box, w, stamp, frame)

        if self.nav_state == 'FINAL_PAIR_PASS' and final_pair is not None:
            for color, candidate in (('blue', blue_box), ('green', green_box)):
                try:
                    self._capture_box(bgr, candidate, color)
                except (OSError, cv2.error) as error:
                    self.get_logger().error(
                        f'Gagal menyimpan gambar box {color}: {error}')

        if pair is not None:
            target_x = (red[0] + green[0]) / 2.0
            target_y = (red[1] + green[1]) / 2.0
            # Normalisasi error: [-1, 1] relatif terhadap tengah gambar
            err_x = (target_x - w / 2.0) / (w / 2.0)
            err_x = max(-1.0, min(1.0, err_x))

            tm = PointStamped()
            tm.header.stamp = stamp
            tm.header.frame_id = frame
            tm.point.x, tm.point.y, tm.point.z = target_x, target_y, err_x
            self.pub_target.publish(tm)
            self.pub_det.publish(Bool(data=True))
        else:
            self.pub_det.publish(Bool(data=False))

        # ---------- Debug image ----------
        if bool(self.get_parameter('publish_debug').value):
            dbg = bgr.copy()
            drawn_boxes = set()
            for candidate, color in (
                    (red, (0, 0, 255)),
                    (green, (0, 255, 0)),
                    (blue_box, (255, 0, 0)),
                    (green_box, (0, 200, 0)),
                    (start_blue_box, (255, 128, 0))):
                if candidate is None:
                    continue
                _, _, _, x, y, bw, bh = candidate
                box = (x, y, bw, bh)
                if box in drawn_boxes:
                    continue
                drawn_boxes.add(box)
                cv2.rectangle(dbg, (x, y), (x + bw, y + bh), color, 2)

            if pair is not None:
                tx = int(round((red[0] + green[0]) / 2.0))
                ty = int(round((red[1] + green[1]) / 2.0))
                cv2.circle(dbg, (tx, ty), 9, (0, 255, 255), -1)
            if final_pair is not None:
                tx = int(round((blue_box[0] + green_box[0]) / 2.0))
                ty = int(round((blue_box[1] + green_box[1]) / 2.0))
                cv2.circle(dbg, (tx, ty), 10, (255, 255, 0), 2)

            try:
                self.pub_debug.publish(cv2_to_imgmsg(dbg, encoding='bgr8', header=msg.header))
            except Exception as e:
                self.get_logger().warn(f'publish debug gagal: {e}')

            if bool(self.get_parameter('show_window').value):
                cv2.imshow('gate_debug', dbg)
                cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
