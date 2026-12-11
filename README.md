# Robot Mobile Autonomous Navigation — ROS 2 Differential Drive (Red/Green Gate)

Proyek navigasi otonom robot *differential-drive* berbasis **ROS 2 Jazzy** dan **Gazebo Harmonic** untuk melewati rangkaian *gate* merah–hijau secara berurutan di arena *loop* 30×30 meter, mendeteksi pasangan *box* final biru–hijau, hingga berhenti di depan balok biru *start*.

Proyek ini juga menyediakan paket jembatan serial (`robot_base`) dan *firmware* Arduino (`firmware/esp32_diffbot`) untuk tahap implementasi pada robot fisik berbasis ESP32.

---

## 1. Arsitektur Sistem

Sistem dibangun dengan arsitektur modular ROS 2 yang memisahkan **persepsi visual**, **pengambilan keputusan (FSM)**, **aktuasi kontroler**, dan **simulasi/hardware**.

### Diagram Alur Data (Mode Simulasi Utama)

```mermaid
flowchart LR
    GZ["Gazebo Harmonic<br/>(Fisika, Kamera, IMU)"] -->|"/camera, /camera_info,<br/>/clock, /imu"| BRIDGE["ros_gz_bridge<br/>(parameter_bridge)"]
    BRIDGE -->|"/camera/image_raw"| VISION["vision_detector<br/>(vision_node)"]
    VISION -->|"/gate/target, /gate/gate_detected,<br/>/gate/red_centroid, /object/*"| NAV["gate_navigator<br/>(navigator_node FSM)"]
    NAV -->|"/nav/state"| VISION
    NAV -->|"/cmd_vel (Twist)"| STAMPER["gate_navigator<br/>(twist_stamper)"]
    STAMPER -->|"/diff_drive_controller/cmd_vel<br/>(TwistStamped)"| CTRL["gz_ros2_control<br/>(diff_drive_controller)"]
    CTRL -->|"/diff_drive_controller/odom,<br/>TF odom->base_footprint"| RELAY["gate_navigator<br/>(odom_relay)"]
    BRIDGE -->|"/imu"| RELAY
    RELAY -->|"/odom"| NAV
```

### Alur Ringkas Komponen

```text
[Gazebo: fisika + kamera + IMU]
  │  (ros_gz_bridge)
  ▼
/camera/image_raw, /clock, /imu
  │
  ▼
[vision_node (OpenCV HSV)]
  ├─► /gate/target, /gate/gate_detected, /gate/red_centroid, /gate/green_centroid
  ├─► /object/final_target, /object/final_detected
  ├─► /object/start_blue_target, /object/start_blue_detected
  └─► /gate/debug_image (visualisasi bbox, centroid, midpoint, status)
  │
  ▼
[navigator_node (Finite State Machine)]
  │  (subscribe /gate/*, /object/*, /odom)
  ▼
/cmd_vel (geometry_msgs/Twist)
  │
  ├─► [Simulasi] twist_stamper ──► /diff_drive_controller/cmd_vel (TwistStamped)
  │                                  └──► diff_drive_controller ──► roda Gazebo
  │                                  └──► odom_relay ──► /odom
  │
  └─► [Robot Asli] base_node ──► Serial "V,<vl>,<vr>\n" ──► ESP32 ──► motor + encoder
                                  ◄── Serial "E,<l>,<r>\n" ◄── ESP32 ──► /odom + TF
```

---

## 2. Detail Arsitektur Per Lapisan

### A. Lapisan Persepsi (`vision_detector/vision_node.py`)
- **Konversi Gambar Aman NumPy:** Menggunakan fungsi `imgmsg_to_cv2` dan `cv2_to_imgmsg` langsung dengan `numpy` + `cv2` (tanpa `cv_bridge_boost`) untuk menghindari konflik ABI antara NumPy 1.x dan 2.x di Ubuntu 24.04 / ROS 2 Jazzy.
- **Segmentasi Warna HSV:**
  - **Merah:** Menggunakan 2 rentang Hue (`0–10` dan `170–180`) untuk menangani *hue wrap-around* di OpenCV.
  - **Hijau:** Rentang Hue `35–85` untuk pilar *gate* dan *box* hijau final (dengan filter bentuk/rectangularity terpisah untuk *box* final).
  - **Biru:** Saturasi lebih tinggi (`blue_s_min: 150`) dan batas fraksi frame (`blue_box_max_frame_fraction: 0.65`) agar lantai biru muda tidak terdeteksi sebagai *box*.
- **Perhitungan Target:**
  - Titik tengah (*midpoint*) *gate* dihitung dari centroid pilar merah dan hijau:
    $$\text{target}_x = \frac{\text{green}_x + \text{red}_x}{2}, \quad \text{target}_y = \frac{\text{green}_y + \text{red}_y}{2}$$
  - Error horizontal dinormalisasi ke rentang `[-1, 1]` dan dikirim pada `point.z` topik `/gate/target`.
  - Mendukung deteksi **pasangan *box* final (biru–hijau)** pada `/object/final_target` dan **balok biru *start*** (beserta estimasi jarak dari tinggi *bounding box* dan FOV kamera) pada `/object/start_blue_target`.
- **Debug & Capture:** Mempublikasikan overlay visual ke `/gate/debug_image` dan menyimpan *crop* gambar *box* akhir ke direktori `capture_dir`.

### B. Lapisan Navigasi & Pengambilan Keputusan (`gate_navigator/navigator_node.py`)
Menggunakan **Finite State Machine (FSM)** pada frekuensi `20 Hz` (`cmd_rate_hz`):

```mermaid
stateDiagram-v2
    [*] --> SEEK
    SEEK --> APPROACH: gate terdeteksi
    SEEK --> SEARCH_FORWARD: hilang >= search_delay
    SEARCH_FORWARD --> APPROACH: gate terdeteksi
    SEARCH_FORWARD --> SEARCH_ROTATE: waktu habis
    SEARCH_ROTATE --> APPROACH: gate terdeteksi

    APPROACH --> PASS: red_area >= pass_area_thresh
    PASS --> SEEK: maju >= pass_dist (gates_passed++)
    PASS --> APPROACH: keluar / timeout

    SEEK --> FINAL_PAIR_SEARCH: semua gate selesai / final_pair terlihat
    FINAL_PAIR_SEARCH --> FINAL_PAIR_FORWARD
    FINAL_PAIR_FORWARD --> FINAL_PAIR_ROTATE
    FINAL_PAIR_SEARCH --> FINAL_PAIR_PASS: final_pair terdeteksi
    FINAL_PAIR_ROTATE --> FINAL_PAIR_PASS: final_pair terdeteksi

    FINAL_PAIR_PASS --> START_BLUE_SEARCH: pasangan final terlewati
    START_BLUE_SEARCH --> START_BLUE_ROTATE
    START_BLUE_SEARCH --> START_BLUE_APPROACH: start_blue terdeteksi
    START_BLUE_ROTATE --> START_BLUE_APPROACH: start_blue terdeteksi
    START_BLUE_APPROACH --> FINISH: jarak <= start_blue_stop_distance
    FINISH --> [*]
```

- **Antisipasi *Blind Spot*:** Saat fase `APPROACH`, node menghitung proyeksi *waypoint* di balik pilar berdasarkan odometri (`/odom`). Ketika robot sangat dekat dengan *gate* dan pilar keluar dari bidang pandang kamera saat `PASS`, robot tetap melaju lurus/menuju *waypoint* hingga jarak tempuh mencapai `pass_dist`.
- **Prioritas Gate:** Jika *gate* merah–hijau masih terlihat saat fase pencarian pasangan final, FSM memprioritaskan kembali ke `APPROACH`.

### C. Lapisan Kontrol, Simulasi, & Hardware
- **Simulasi (`gazebo.launch.py` + `sim_helpers.py`):**
  - `diffbot.urdf.xacro` mendefinisikan robot *differential-drive* (2 roda penggerak, 1 *caster*, kamera depan, dan IMU) dengan plugin `gz_ros2_control`.
  - `twist_stamper` mengonversi `/cmd_vel` (`Twist`) menjadi `/diff_drive_controller/cmd_vel` (`TwistStamped`) sesuai kebutuhan `diff_drive_controller` di ROS 2 Jazzy.
  - `odom_relay` meneruskan `/diff_drive_controller/odom` ke `/odom` serta mencatat telemetri posisi, *yaw*, kecepatan, dan IMU (`/imu`).
- **Robot Fisik (`real_robot.launch.py` + `robot_base/base_node.py` + `firmware/esp32_diffbot`):**
  - `base_node` berkomunikasi dengan ESP32 via serial (`115200` baud) menggunakan protokol teks `V,<vl>,<vr>\n` (perintah kecepatan roda) dan `E,<left_ticks>,<right_ticks>\n` (umpan balik encoder) untuk menghitung odometri dan mempublikasikan TF `odom -> base_footprint`.
  - Jika `use_serial:=false`, `base_node` berjalan dalam mode *fake-odom* (integrasi langsung dari `/cmd_vel`).

---

## 3. Struktur Direktori Workspace

```text
arsitektur/
├── firmware/
│   └── esp32_diffbot/
│       └── esp32_diffbot.ino       # Firmware ESP32 (encoder, PWM motor, protokol serial)
└── src/
    ├── diffbot_description/
    │   ├── urdf/
    │   │   ├── diffbot.urdf.xacro  # Model URDF robot + sensor kamera/IMU + gz_ros2_control
    │   │   └── arena_30x30.sdf     # World Gazebo Harmonic (loop 30x30m, 10 gate, box final & start)
    │   └── rviz/
    │       └── view.rviz           # Konfigurasi tampilan RViz2
    ├── vision_detector/
    │   └── vision_detector/
    │       └── vision_node.py      # Deteksi warna HSV, centroid, midpoint, debug image
    ├── gate_navigator/
    │   └── gate_navigator/
    │       ├── navigator_node.py   # FSM navigasi otonom
    │       └── sim_helpers.py      # Node twist_stamper dan odom_relay
    ├── robot_base/
    │   └── robot_base/
    │       └── base_node.py        # Bridge serial ESP32 + wheel odometry (robot fisik)
    └── robot_bringup/
        ├── config/
        │   ├── vision_params.yaml  # Parameter HSV, kontur, dan deteksi box
        │   ├── nav_params.yaml     # Parameter PID/P-control, kecepatan, dan FSM
        │   ├── controllers.yaml    # Konfigurasi diff_drive_controller & joint_state_broadcaster
        │   ├── gz_bridge.yaml      # Mapping topik Gazebo <-> ROS 2
        │   └── base_params.yaml    # Parameter serial, kinematika roda, dan encoder
        └── launch/
            ├── gazebo.launch.py    # Launch utama simulasi Gazebo Harmonic + RViz + AI
            ├── sim.launch.py       # Launch ringan (RViz + fake odom, tanpa Gazebo)
            └── real_robot.launch.py# Launch untuk robot fisik (usb_cam + ESP32)
```

---

## 4. Topik ROS 2 Utama

| Topik | Tipe Pesan | Publisher → Subscriber | Keterangan |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `ros_gz_bridge` / `usb_cam` → `vision_node` | Citra kamera depan |
| `/imu` | `sensor_msgs/msg/Imu` | `ros_gz_bridge` → `odom_relay` | Data gyro & akselerometer |
| `/clock` | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` → seluruh node | Sinkronisasi `use_sim_time` |
| `/gate/red_centroid` | `geometry_msgs/msg/PointStamped` | `vision_node` → `navigator_node` | `(cx, cy, area)` kontur merah |
| `/gate/green_centroid` | `geometry_msgs/msg/PointStamped` | `vision_node` → `navigator_node` | `(cx, cy, area)` kontur hijau |
| `/gate/target` | `geometry_msgs/msg/PointStamped` | `vision_node` → `navigator_node` | Midpoint gate (`z = err_x [-1..1]`) |
| `/gate/gate_detected` | `std_msgs/msg/Bool` | `vision_node` → `navigator_node` | Status pasangan gate terdeteksi |
| `/object/final_target` | `geometry_msgs/msg/PointStamped` | `vision_node` → `navigator_node` | Midpoint pasangan *box* biru–hijau |
| `/object/final_detected` | `std_msgs/msg/Bool` | `vision_node` → `navigator_node` | Status deteksi *box* final |
| `/object/start_blue_target` | `geometry_msgs/msg/PointStamped` | `vision_node` → `navigator_node` | `x = err_x`, `y = estimasi jarak (m)` |
| `/object/start_blue_detected` | `std_msgs/msg/Bool` | `vision_node` → `navigator_node` | Status deteksi balok biru *start* |
| `/gate/debug_image` | `sensor_msgs/msg/Image` | `vision_node` → `rqt_image_view` / RViz | Overlay visualisasi deteksi |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `navigator_node` → `twist_stamper` / `base_node` | Perintah kecepatan linear & angular |
| `/diff_drive_controller/cmd_vel` | `geometry_msgs/msg/TwistStamped` | `twist_stamper` → `diff_drive_controller` | Perintah roda di Gazebo |
| `/odom` | `nav_msgs/msg/Odometry` | `odom_relay` / `base_node` → `navigator_node` | Odometri robot |
| `/nav/state` | `std_msgs/msg/String` | `navigator_node` → `vision_node` / monitor | State FSM aktif |
| `/nav/gates_passed` | `std_msgs/msg/Int32` | `navigator_node` → monitor | Jumlah *gate* yang telah dilewati |

---

## 5. Instalasi & Build (Ubuntu 24.04 + ROS 2 Jazzy)

### 1. Install Dependensi
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-image \
  ros-jazzy-diff-drive-controller ros-jazzy-joint-state-broadcaster \
  ros-jazzy-controller-manager ros-jazzy-cv-bridge ros-jazzy-image-transport \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  python3-opencv python3-numpy
```

> **Catatan:** Jangan menginstal `numpy` atau `opencv-python` via `pip` ke environment sistem (`~/.local`), karena paket pip dapat menimpa versi `apt` dan memicu error kompatibilitas ABI dengan ROS 2 Jazzy.

### 2. Build Workspace
```bash
source /opt/ros/jazzy/setup.bash
cd arsitektur
colcon build --symlink-install
source install/setup.bash
```

---

## 6. Cara Menjalankan

### Simulasi Utama (Gazebo Harmonic + RViz + Vision + Navigator)
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch robot_bringup gazebo.launch.py
```

Opsi argumen launch:
```bash
# Tanpa RViz
ros2 launch robot_bringup gazebo.launch.py rviz:=false

# Mode headless (server Gazebo saja, tanpa GUI & tanpa RViz)
ros2 launch robot_bringup gazebo.launch.py headless:=true rviz:=false

# Menggunakan world SDF kustom
ros2 launch robot_bringup gazebo.launch.py world:=/path/ke/custom.sdf
```

### Simulasi Ringan Tanpa Gazebo
Menjalankan `robot_state_publisher`, `base_node` (fake odom), `vision_node`, `navigator_node`, dan RViz2:
```bash
ros2 launch robot_bringup sim.launch.py
```

### Mode Robot Asli (ESP32 + Webcam USB)
```bash
ros2 launch robot_bringup real_robot.launch.py
```

### Monitoring di Terminal Lain
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 topic echo /nav/state            # pantau state FSM
ros2 topic echo /nav/gates_passed     # pantau jumlah gate (0..10)
ros2 topic echo /gate/gate_detected   # status deteksi pasangan gate
ros2 topic hz /camera/image_raw       # cek laju frame kamera
rqt_image_view /gate/debug_image      # lihat hasil deteksi HSV & midpoint
```

---

## 7. Kalibrasi Parameter

Seluruh parameter dapat disesuaikan langsung melalui file YAML di `src/robot_bringup/config/` tanpa mengubah kode Python:
- `vision_params.yaml` — threshold HSV (merah, hijau, biru), luas kontur minimum, parameter histeresis *multi-gate*, dan `capture_dir`.
- `nav_params.yaml` — `linear_speed`, `kp_angular`, `max_angular`, `pass_dist`, `total_gates`, serta timeout pencarian.
- `controllers.yaml` — parameter *wheel separation*, *wheel radius*, dan batas kecepatan kontroler Gazebo.
- `gz_bridge.yaml` — konfigurasi *bridge* topik Gazebo ↔ ROS 2.
- `base_params.yaml` — port serial, *baud rate*, dan parameter kinematika encoder untuk robot fisik.
