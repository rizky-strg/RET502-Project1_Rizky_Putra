<div align="center">

# Simulation Setup, Launch & Troubleshooting Guide

[![Back to README](https://img.shields.io/badge/←_Back_to-README-0F1F3D?style=for-the-badge)](../README.md)
[![Navigation](https://img.shields.io/badge/Prev-Navigation_%26_Control-1E3A5F?style=for-the-badge)](NAVIGATION_AND_CONTROL.md)
[![Testing Results](https://img.shields.io/badge/Next-Testing_%26_Results-1E3A5F?style=for-the-badge)](TESTING_AND_RESULTS.md)

</div>

---

## 1. Prasyarat Lingkungan Sistem

| Komponen | Versi Minimum / Target | Keterangan |
| :--- | :--- | :--- |
| **Sistem Operasi** | Ubuntu 24.04.4 LTS | Lingkungan desktop untuk Gazebo & RViz2 |
| **ROS Middleware** | ROS 2 Jazzy Jalisco | `/opt/ros/jazzy` |
| **Simulator 3D** | Gazebo Harmonic | Paket `ros-jazzy-ros-gz-sim` & `ros-jazzy-ros-gz-bridge` |
| **Visualisasi** | RViz2 | Bawaan `ros-jazzy-desktop` |
| **Python & Vision** | Python 3, OpenCV, NumPy, PyYAML | Pengolahan citra kamera overhead & konfigurasi YAML |
| **Build Tool** | `colcon` | Paket `python3-colcon-common-extensions` |

---

## 2. Instalasi Dependensi & Build Workspace

### Langkah 1 — Pasang Paket Pendukung
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-rviz2 \
  ros-jazzy-cv-bridge \
  ros-jazzy-tf2-ros \
  python3-opencv \
  python3-numpy \
  python3-yaml \
  python3-colcon-common-extensions
```

### Langkah 2 — Clone Repositori
> **Penting:** Pastikan direktori tempat *clone* **tidak mengandung spasi** (misalnya `~/RET502-Project1_Rizky_Putra`), karena `colcon` dan skrip CMake ROS 2 dapat gagal saat *path* mengandung spasi.

```bash
cd ~
git clone https://github.com/rizky-strg/RET502-Project1_Rizky_Putra.git
cd RET502-Project1_Rizky_Putra
```

### Langkah 3 — Build Paket `robot_dt14` dan `coast_guard_sim`
```bash
source /opt/ros/jazzy/setup.bash
rm -rf build install log
colcon build --packages-select robot_dt14 coast_guard_sim
source install/setup.bash
```

Build dinyatakan sukses apabila terminal menampilkan `Summary: 2 packages finished`:

<p align="center">
  <img src="assets/colcon_build.png" alt="Hasil build workspace ROS 2 dengan colcon" width="76%"/>
</p>

---

## 3. Menjalankan Simulasi

### Mode A — Otonom Penuh (Rekomendasi Demo)
1. **Terminal 1** — Jalankan Gazebo Harmonic, RViz2, dan OpenCV Overhead Camera:
   ```bash
   cd ~/RET502-Project1_Rizky_Putra
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch coast_guard_sim sim.launch.py localization:=ground_truth
   ```
2. Tunggu hingga ketiga jendela terbuka (**Gazebo**, **RViz2**, dan **Overhead Camera**) dan HUD pada jendela Overhead Camera menampilkan **`GATES: 10/10`** serta **`[READY] PRESS [ENTER]`**:
   <p align="center">
     <img src="assets/hud_ready.png" alt="Tampilan HUD Overhead Camera sebelum misi dimulai" width="58%"/>
   </p>
3. **Terminal 2** — Mulai misi robot (atau cukup tekan `ENTER` pada Terminal 1):
   ```bash
   chmod +x start_robot.sh   # cukup sekali
   ./start_robot.sh
   # Alternatif manual via topik ROS 2:
   # ros2 topic pub --once /mission/command std_msgs/msg/String "{data: start}"
   ```

### Mode B — Variasi Mode Peluncuran (`sim.launch.py`)
| Skenario | Perintah |
| :--- | :--- |
| **Lokalisasi ArUco + Auto-Start** | `ros2 launch coast_guard_sim sim.launch.py localization:=aruco auto_start:=true` |
| **Kendali Manual (Teleop)** | `ros2 launch coast_guard_sim sim.launch.py mode:=manual` lalu jalankan `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |
| **Headless Gazebo (Hemat GPU)** | `ros2 launch coast_guard_sim sim.launch.py gui:=false` |
| **Digital Twin dengan ESP32** | `ros2 launch coast_guard_sim sim.launch.py use_esp32:=true esp32_ip:=192.168.0.50` |

### Daftar Lengkap Argumen `sim.launch.py`

| Argumen | Nilai Default | Deskripsi |
| :--- | :--- | :--- |
| `localization` | `ground_truth` | `ground_truth` = pose Gazebo (`/robot/pose_gt`); `aruco` = deteksi marker ArUco (`/robot/pose_aruco`) |
| `mode` | `auto` | `auto` = navigator otonom aktif; `manual` = matikan `gate_navigator` untuk teleop |
| `auto_start` | `false` | `false` = tunggu perintah start; `true` = langsung jalankan misi saat pose valid |
| `webcam_window` | `true` | Menampilkan jendela *floating* OpenCV Overhead Camera |
| `rviz` | `true` | Membuka jendela visualisasi RViz2 |
| `gui` | `true` | Membuka antarmuka grafis Gazebo Harmonic |
| `capture_dir` | `~/coast_guard_captures` | Direktori penyimpanan foto inspeksi otomatis |
| `use_esp32` | `false` | Mengaktifkan jembatan UDP menuju mikrokontroler ESP32 fisik |
| `esp32_ip` / `esp32_port` | `192.168.0.50` / `8888` | Alamat IP dan port UDP target ESP32 |

---

## 4. Konfigurasi Display RViz2

Berkas konfigurasi `src/coast_guard_sim/rviz/coast_guard.rviz` memuat 5 *display* utama:

| No. | Display | Topik | Fungsi Visualisasi |
| :---: | :--- | :--- | :--- |
| 1 | `RobotModel` | `/robot_description` | Model 3D robot DT-14 bergerak di lapangan |
| 2 | `TF` | `/tf` | Transformasi koordinat tiap komponen robot |
| 3 | `MarkerArray` | `/course/markers` | Garis arena, 10 gerbang, objek 11–13, dan status nyala LED |
| 4 | `Path` | `/navigator/planned_path` | Lintasan rencana A* + Chaikin (garis kuning) |
| 5 | `Image` | `/overhead_camera/annotated` | Citra kamera overhead beserta HUD status misi |

---

## 5. Menghentikan Simulasi & Troubleshooting

Untuk menutup seluruh proses Gazebo, RViz2, dan node ROS 2 secara bersih setelah selesai:
```bash
pkill -9 -f "gz|rviz|ros2"
```

| Masalah yang Mungkin Muncul | Penyebab | Solusi |
| :--- | :--- | :--- |
| Build error akibat *path* tidak ditemukan | Nama folder workspace mengandung spasi | Pindahkan atau ubah nama folder tanpa spasi (mis. `RET502-Project1_Rizky_Putra`) |
| Build gagal karena cache komputer lain | Folder `build/`, `install/`, `log/` lama terbawa | Jalankan `rm -rf build install log` lalu `colcon build` ulang |
| `apt` menampilkan error `404` | Indeks paket server sedang diperbarui | Abaikan jika paket sudah terpasang, atau jalankan `sudo apt update` |
| `ros2: command not found` | Environment ROS 2 belum dimuat | Jalankan `source /opt/ros/jazzy/setup.bash` |
| `Package 'coast_guard_sim' not found` | Overlay workspace belum dimuat | Jalankan `source install/setup.bash` di root repositori |
| HUD menampilkan `GATES` kurang dari 10 | Gazebo/kamera masih memuat model | Tunggu beberapa detik hingga status HUD berubah menjadi `GATES: 10/10` |
| Simulasi baru macet/duplikat topik | Proses Gazebo/RViz lama masih aktif | Bersihkan proses dengan `pkill -9 -f "gz\|rviz\|ros2"` |
