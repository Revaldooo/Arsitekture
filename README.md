# Autonomous Differential Drive Navigation (ROS 2 Jazzy)

Robot *differential-drive* otonom berbasis ROS 2 Jazzy dan Gazebo Harmonic untuk melewati *gate* merah–hijau secara berurutan, mendeteksi pasangan *box* akhir (biru–hijau), dan berhenti di depan balok biru *start*. Tersedia juga paket jembatan serial (`robot_base`) dan firmware ESP32 untuk implementasi robot fisik.

## Arsitektur Sistem

Alur data utama pada mode simulasi:

```text
Gazebo Harmonic (fisika, kamera, IMU)
  │
  ▼ (ros_gz_bridge)
/camera/image_raw, /imu, /clock
  │
  ▼
vision_node (OpenCV HSV)
  ├── /gate/target, /gate/gate_detected, /gate/red_centroid, /gate/green_centroid
  ├── /object/final_target, /object/final_detected
  ├── /object/start_blue_target, /object/start_blue_detected
  └── /gate/debug_image
  │
  ▼
navigator_node (FSM)
  │
  ▼
/cmd_vel (Twist)
  ├── [Simulasi]   twist_stamper -> /diff_drive_controller/cmd_vel -> Gazebo
  │                odom_relay    <- /diff_drive_controller/odom, /imu -> /odom
  └── [Robot Asli] base_node     -> Serial ("V,<vl>,<vr>") -> ESP32
                                 <- Serial ("E,<l>,<r>")   <- /odom + TF
```

Ringkasan tiap lapisan:
- **Persepsi (`vision_detector/vision_node.py`)**
  - Konversi `sensor_msgs/Image` langsung via `numpy` + `cv2` (tanpa `cv_bridge_boost`).
  - Segmentasi warna HSV: merah (2 rentang hue `0-10` dan `170-180`), hijau (`35-85`), dan biru (`95-135` dengan saturasi tinggi untuk memisahkan box dari lantai).
  - Menghitung titik tengah (*midpoint*) pasangan gate merah–hijau dan error horizontal ternormalisasi `[-1, 1]`.
  - Mendeteksi pasangan box final biru–hijau serta estimasi jarak balok biru start.
- **Navigasi (`gate_navigator/navigator_node.py`)**
  - FSM `20 Hz`: `SEEK` -> `SEARCH_FORWARD` -> `SEARCH_ROTATE` -> `APPROACH` -> `PASS`.
  - Setelah seluruh gate atau pasangan final terdeteksi: `FINAL_PAIR_*` -> `START_BLUE_*` -> `FINISH`.
  - Menyimpan *waypoint* odometri saat `APPROACH` untuk menjaga arah saat pilar masuk *blind spot* ketika `PASS`.
- **Kontrol & Hardware (`gate_navigator/sim_helpers.py`, `robot_base/base_node.py`)**
  - `twist_stamper`: konversi `/cmd_vel` (`Twist`) ke `TwistStamped` untuk `diff_drive_controller`.
  - `odom_relay`: meneruskan `/diff_drive_controller/odom` ke `/odom` dan log telemetri dengan `/imu`.
  - `base_node`: komunikasi serial `115200` baud ke ESP32 dan publikasi `/odom` + TF `odom -> base_footprint`.

## Struktur Workspace

```text
arsitektur/
├── firmware/esp32_diffbot/       # Firmware Arduino ESP32 (encoder + PWM motor)
└── src/
    ├── diffbot_description/      # URDF (diffbot.urdf.xacro), world (arena_30x30.sdf), RViz
    ├── vision_detector/          # Node deteksi warna & midpoint (vision_node.py)
    ├── gate_navigator/           # Node FSM navigasi & sim helpers (twist_stamper, odom_relay)
    ├── robot_base/               # Node serial ESP32 & wheel odometry (robot fisik)
    └── robot_bringup/            # Launch files & konfigurasi YAML
```

## Topik ROS 2 Penting

- `/camera/image_raw` (`Image`) — stream kamera depan.
- `/gate/target` (`PointStamped`) — target midpoint gate (`point.z` = `err_x`).
- `/gate/gate_detected` (`Bool`) — status deteksi pasangan merah–hijau.
- `/object/final_target`, `/object/start_blue_target` (`PointStamped`) — target box final dan balok start.
- `/cmd_vel` (`Twist`) — perintah kecepatan dari navigator.
- `/odom` (`Odometry`) — odometri robot.
- `/nav/state` (`String`), `/nav/gates_passed` (`Int32`) — status FSM dan jumlah gate terlewati.
- `/gate/debug_image` (`Image`) — overlay deteksi HSV untuk debugging.

## Instalasi & Build (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-image \
  ros-jazzy-diff-drive-controller ros-jazzy-joint-state-broadcaster \
  ros-jazzy-controller-manager ros-jazzy-cv-bridge ros-jazzy-image-transport \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  python3-opencv python3-numpy
```

Build workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd arsitektur
colcon build --symlink-install
source install/setup.bash
```

*(Hindari `pip install numpy opencv-python` di sistem agar tidak bentrok ABI dengan paket ROS 2 dari `apt`.)*

## Cara Menjalankan

**Simulasi Gazebo (utama):**
```bash
ros2 launch robot_bringup gazebo.launch.py
# opsi lain:
ros2 launch robot_bringup gazebo.launch.py rviz:=false
ros2 launch robot_bringup gazebo.launch.py headless:=true rviz:=false
```

**Simulasi ringan tanpa Gazebo (RViz + fake odom):**
```bash
ros2 launch robot_bringup sim.launch.py
```

**Robot fisik (ESP32 + webcam USB):**
```bash
ros2 launch robot_bringup real_robot.launch.py
```

**Monitoring:**
```bash
ros2 topic echo /nav/state
ros2 topic echo /nav/gates_passed
rqt_image_view /gate/debug_image
```

## Konfigurasi

Parameter disimpan di `src/robot_bringup/config/`:
- `vision_params.yaml` — threshold HSV, filter kontur, dan folder `capture_dir`.
- `nav_params.yaml` — kecepatan, gain P, `pass_dist`, `total_gates`, dan timeout FSM.
- `controllers.yaml` — konfigurasi `diff_drive_controller`.
- `gz_bridge.yaml` — mapping topik Gazebo ke ROS 2.
- `base_params.yaml` — port serial, baud rate, dan dimensi roda robot fisik.
