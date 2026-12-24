<div align="center">

# System Architecture — DT-14 Coast Guard ASV

[![Back to README](https://img.shields.io/badge/←_Back_to-README-0F1F3D?style=for-the-badge)](../README.md)
[![Navigation Stack](https://img.shields.io/badge/Next-Navigation_%26_Control-1E3A5F?style=for-the-badge)](NAVIGATION_AND_CONTROL.md)

</div>

---

## 1. High-Level Architectural Overview

Sistem simulasi dan kendali **DT-14 Coast Guard ASV** dibangun di atas arsitektur modular berbasis **ROS 2 Jazzy Jalisco** dan **Gazebo Harmonic**. Setiap fungsi utama—simulasi fisika, persepsi citra, perencanaan jalur, manajemen misi, visualisasi, hingga jembatan perangkat keras—dipisahkan menjadi *node* independen yang berkomunikasi melalui topik ROS 2 (*publish–subscribe*).

<p align="center">
  <img src="assets/rizky_ros2_architecture.svg" alt="Arsitektur Sistem DT-14 Coast Guard ASV" width="98%"/>
</p>

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic (coast_guard_field.sdf)"]
        WORLD["Arena 6×6 m<br/>46 Models • ODE 0.004s"]
        CAM["Overhead Camera<br/>1280×1280 px @ 10 Hz"]
        BOT["DT-14 URDF<br/>DiffDrive + IMU + PosePub"]
    end

    BRIDGE["ros_gz_bridge<br/>(bridge.yaml)"]

    subgraph PERC["Perception Layer"]
        DET["object_detector.py<br/>HSV Color Segmentation"]
        POSE["gt_pose.py / aruco_tracker.py<br/>Pose Localization"]
    end

    subgraph CTRL["Navigation & Mission Layer"]
        NAV["gate_navigator.py<br/>A* + Chaikin + Pure Pursuit + PID"]
        MIS["mission_manager.py<br/>Event & Mission Logger"]
    end

    subgraph VIZ["Visualization & Capture"]
        MRK["course_markers.py<br/>Arena & LED Markers"]
        RVIZ["RViz2 3D"]
        CAP["image_capture.py<br/>Auto Inspection Snapshot"]
    end

    HW["esp32_bridge.py<br/>UDP Port 8888 / 8889<br/>(Optional Physical Twin)"]

    CAM -->|Image Raw| BRIDGE
    BOT -->|Odometry & Pose| BRIDGE
    BRIDGE -->|Camera Feed| DET
    BRIDGE -->|Pose / Image| POSE
    DET -->|/objects/gates| NAV
    POSE -->|/robot/pose_gt or /robot/pose_aruco| NAV
    NAV -->|/cmd_vel| BRIDGE
    BRIDGE -->|Twist| BOT
    NAV -->|/navigator/state| MRK
    NAV -->|/navigator/state| CAP
    NAV -->|/navigator/planned_path| RVIZ
    MRK -->|/course/markers| RVIZ
    CAP -->|/mission/event| MIS
    NAV -.->|/cmd_vel & /robot/led_status| HW
```

---

## 2. ROS 2 Node & Topic Contract

Seluruh *node* dijalankan serentak oleh `src/coast_guard_sim/launch/sim.launch.py`:

| No. | Node / Executable | Paket | Topik Masuk (Subscribe) | Topik Keluar (Publish) | Tanggung Jawab Utama |
| :---: | :--- | :--- | :--- | :--- | :--- |
| 1 | `ros_gz_bridge` | `ros_gz_bridge` | `/cmd_vel` | Citra kamera, pose model, odometri, `/imu`, `/joint_states` | Jembatan komunikasi dua arah antara Gazebo Harmonic dan ROS 2. |
| 2 | `object_detector.py` | `coast_guard_sim` | Citra kamera overhead | `/objects/gates` | Mendeteksi 10 pasang bola gerbang (merah–hijau) serta objek 11–13 berbasis ruang warna HSV. |
| 3 | `gt_pose.py` / `aruco_tracker.py` | `coast_guard_sim` | Pose model / citra kamera | `/robot/pose_gt` / `/robot/pose_aruco` | Menyediakan pose robot $(x, y, \psi)$ secara *real-time* (Ground Truth atau ArUco `DICT_4X4_50`). |
| 4 | `gate_navigator.py` | `coast_guard_sim` | `/objects/gates`, pose robot, `/mission/command` | `/cmd_vel`, `/navigator/state`, `/navigator/planned_path` | Pemilihan gerbang, perencanaan jalur A* + Chaikin, kendali Pure Pursuit + PID, dan state machine misi. |
| 5 | `mission_manager.py` | `coast_guard_sim` | `/mission/event` | — | Mencatat status dan log kronologis misi. |
| 6 | `course_markers.py` | `coast_guard_sim` | `/navigator/state` | `/course/markers` | Membangun marker 3D lapangan, gerbang, objek inspeksi, dan indikator LED untuk RViz2. |
| 7 | `image_capture.py` | `coast_guard_sim` | `/navigator/state` | `/mission/event` | Mengambil serta menyimpan gambar otomatis saat robot berada di `OBJ_11_AT` dan `OBJ_12_AT`. |
| 8 | `rviz2` | `rviz2` | `/course/markers`, `/navigator/planned_path`, `/robot_description` | — | Visualisasi 3D model robot, jalur rencana kuning, TF, dan feed kamera beranotasi. |
| 9 | `esp32_bridge.py` *(opsional)* | `coast_guard_sim` | `/cmd_vel`, `/robot/led_status` | UDP ke ESP32 | Mengirim perintah gerak dan status LED ke mikrokontroler ESP32 robot fisik. |

---

## 3. Spesifikasi Model Robot DT-14 (`robot_ros.urdf`)

Model fisik robot didefinisikan pada `src/robot_dt14/urdf/robot_ros.urdf` dan disesuaikan untuk simulasi *Coast Guard*:

| Komponen | Jumlah | Spesifikasi Teknis | Joint / Plugin |
| :--- | :---: | :--- | :--- |
| **Badan Robot** | 1 | Dimensi $\pm 13 \times 13{,}6 \times 9\text{ cm}$, massa $0{,}422\text{ kg}$, lebar total $0{,}20\text{ m}$ | `base_link` |
| **Roda Penggerak** | 2 | Jari-jari $r = 0{,}03445\text{ m}$, jarak antar-roda $L = 0{,}166\text{ m}$, koefisien gesek $\mu = 2{,}5$ | `continuous` joint + Plugin `DiffDrive` |
| **Caster Bola** | 2 | Jari-jari $0{,}012\text{ m}$, koefisien gesek $\mu = 0{,}01$ (depan & belakang) | `fixed` joint |
| **Sensor IMU** | 1 | Frekuensi pembacaan $50\text{ Hz}$ | `fixed` joint + Plugin `IMU` (`/imu`) |
| **Marker ArUco** | 1 | Kamus `DICT_4X4_50`, ID `1`, ukuran $9\text{ cm} \times 9\text{ cm}$ di atas dek ($z = 0{,}131\text{ m}$) | `fixed` joint (disubstitusi dari `sim.launch.py`) |
| **LED Indikator** | 3 | Merah, Hijau, Biru (indikator state misi) | `fixed` joint + visualisasi RViz |
| **Kamera Overhead** | 1 | Resolusi $1280 \times 1280\text{ px}$ ($10\text{ Hz}$, $\text{HFOV} = 1{,}05\text{ rad}$, cakupan $6{,}8\text{ m}$) | Terpasang statis di atas pusat lapangan |
| **Telemetry Plugins** | 2 | Pelaporan sudut roda & *ground truth* | `JointStatePublisher` (`/joint_states`), `PosePublisher` |

---

## 4. Lingkungan Simulasi & Single Source of Truth (`course.yaml`)

Agar posisi arena di Gazebo, marker RViz2, detektor objek, dan perencana jalur selalu identik, seluruh geometri arena didefinisikan terpusat pada `src/coast_guard_sim/config/course.yaml` dan digenerate ke `/tmp/coast_guard_sim/coast_guard_field.sdf` oleh `tools/generate_world.py`:

* **Ukuran Arena:** $6{,}0\text{ m} \times 6{,}0\text{ m}$ (skala $0{,}2\text{ m}$ per *design unit* dari lapangan soal $30 \times 30$).
* **Physics Solver:** ODE dengan langkah waktu $\Delta t = 0{,}004\text{ s}$, total **46 model** (lantai *Coastal Beach Sand*, 4 dinding tinggi $0{,}15\text{ m}$ / tebal $0{,}05\text{ m}$, 4 tiang sudut oranye, 20 bola gerbang, 3 bola finish, dan 2 kotak inspeksi).
* **Stabilitas Bola Dinamis:** Bola gerbang diberi `velocity_decay = 100.0` sehingga tidak menggelinding liar saat disentuh atau digeser secara *real-time* di Gazebo.

<p align="center">
  <img src="assets/gazebo_field.png" alt="Lingkungan Arena Coast Guard di Gazebo Harmonic" width="82%"/>
</p>

---

## 5. Dukungan Perangkat Keras & Digital Twin ESP32 (Opsional)

Repositori juga menyertakan *firmware* penuh pada `firmware/dt14_coast_guard_esp32/dt14_coast_guard_esp32.ino` untuk menjembatani simulasi ROS 2 dengan robot fisik berbasis **ESP32 DevKit + Driver L298N + IMU GY-25** melalui protokol **UDP** (Port `8888` untuk perintah masuk, Port `8889` untuk telemetri `25 Hz`).

| Subsistem Hardware | Pinout ESP32 | Keterangan |
| :--- | :--- | :--- |
| **IMU GY-25 (UART2)** | `GPIO16` (RX2), `GPIO17` (TX2) | Pembacaan orientasi yaw/pitch/roll |
| **Motor Kiri (L298N)** | `GPIO25` (ENA PWM), `GPIO26` (IN1), `GPIO27` (IN2) | Lepas jumper ENA sebelum koneksi |
| **Motor Kanan (L298N)** | `GPIO14` (ENB PWM), `GPIO32` (IN3), `GPIO33` (IN4) | Lepas jumper ENB sebelum koneksi |
| **LED Status Misi** | `GPIO18` (Merah), `GPIO19` (Hijau), `GPIO23` (Biru) | Merah: `DONE`, Hijau: `OBJ_12_AT`, Biru: `OBJ_11_AT` |

> **Catatan:** Pada Project-1 fokus utama berada pada validasi simulasi Gazebo & RViz2; integrasi ke perangkat keras fisik disiapkan melalui argumen `use_esp32:=true esp32_ip:=<IP_ESP32>`.
