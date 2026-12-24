<div align="center">

<img src="docs/assets/banner.svg" alt="DT-14 Coast Guard ASV — Autonomous Differential-Drive Navigation" width="100%"/>

<br/>

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-0F1F3D?style=for-the-badge&logo=ros&logoColor=38BDF8)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-1E293B?style=for-the-badge&logo=gazebo&logoColor=F59E0B)](https://gazebosim.org/)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04_LTS-2D1B2E?style=for-the-badge&logo=ubuntu&logoColor=F97316)](https://ubuntu.com/)
[![OpenCV](https://img.shields.io/badge/OpenCV-HSV_%2B_ArUco-1E1B4B?style=for-the-badge&logo=opencv&logoColor=A78BFA)](https://opencv.org/)
[![ESP32](https://img.shields.io/badge/ESP32-Digital_Twin-3B0D12?style=for-the-badge&logo=espressif&logoColor=F87171)](firmware/dt14_coast_guard_esp32/dt14_coast_guard_esp32.ino)

<p>
  <a href="#1-ringkasan-eksekutif--identitas-proyek"><b>Ringkasan</b></a> •
  <a href="#2-desain-arena--lintasan-coast-guard"><b>Arena 6×6 m</b></a> •
  <a href="#3-spesifikasi-robot-dt-14"><b>Robot DT-14</b></a> •
  <a href="#4-arsitektur-sistem-ros-2"><b>Arsitektur</b></a> •
  <a href="#5-algoritma-persepsi-navigasi--kendali"><b>Navigasi & Kendali</b></a> •
  <a href="#6-panduan-instalasi--menjalankan-simulasi"><b>Panduan Simulasi</b></a> •
  <a href="#7-hasil-pengujian--analisis-performa"><b>Pengujian</b></a> •
  <a href="#8-integrasi-robot-fisik-esp32--troubleshooting"><b>ESP32 & Troubleshooting</b></a>
</p>

</div>

---

## 1. Ringkasan Eksekutif & Identitas Proyek

Repositori ini merupakan dokumentasi teknis lengkap **Project-1** pada mata kuliah **Arsitektur Sistem Robot Cerdas (`RET-502`)** di **Program Studi Teknik Robotika, Politeknik Negeri Batam**. Proyek ini membangun sistem navigasi otonom pada robot beroda diferensial **DT-14** yang beroperasi di arena simulasi **Coast Guard** ($6{,}0\text{ m} \times 6{,}0\text{ m}$) menggunakan **ROS 2 Jazzy Jalisco**, **Gazebo Harmonic**, **RViz2**, dan **OpenCV**.

Setelah menerima perintah `start`, robot menjalankan empat fase misi secara otonom tanpa intervensi manual:
1. **Fase Gerbang (`GATES`):** Melintasi **10 pasang gerbang bola merah–hijau** (bola merah di sisi kiri dan bola hijau di sisi kanan arah gerak robot).
2. **Inspeksi Objek 11 (`OBJ_11_AT`):** Bergerak menuju **sisi luar** kotak biru, berhenti berdampingan, menyalakan **LED Biru**, dan mengambil foto otomatis.
3. **Inspeksi Objek 12 (`OBJ_12_AT`):** Bermanuver ke **sisi dalam** kotak hijau, berhenti berdampingan, menyalakan **LED Hijau**, dan mengambil foto otomatis.
4. **Docking Finish (`DONE`):** Melaju menuju titik akhir dan berhenti presisi tepat di depan bola tengah **Objek 13 (3 bola biru)** sambil menyalakan **LED Merah**.

### Indikator Pencapaian Utama

| Total Waktu Misi | Gerbang Terlewati | Dimensi Arena | Frekuensi Loop Kendali | Tingkat Kepatuhan |
| :---: | :---: | :---: | :---: | :---: |
| **`83 detik`** | **`10 / 10 Pasang`** | **`6,0 × 6,0 m`** | **`20 Hz`** | **`100% Berhasil`** |

### Identitas Proyek, Tim & Kepatuhan Tugas

| Informasi Proyek | Detail |
| :--- | :--- |
| **Pemilik Repositori** | **Rizky Putra Ramadhan** (`4222411010` • GitHub: [`rizky-strg`](https://github.com/rizky-strg)) |
| **Anggota Tim** | **Hafis Maulana Saputra** (`4222411001`) &nbsp;•&nbsp; **Ardiono** (`4222411022`) |
| **Kelas & Mata Kuliah** | Robotika Malam A &nbsp;•&nbsp; Arsitektur Sistem Robot Cerdas (`RET-502`) |
| **Dosen Pengampu** | Bapak **Ryan Satria Wijaya** |
| **Laporan Resmi (PDF)** | [`docs/LAPORAN_PROJEK_1.pdf`](docs/LAPORAN_PROJEK_1.pdf) |

| No. | Kriteria Tugas Project-1 | Status | Bukti Implementasi |
| :---: | :--- | :---: | :--- |
| 1 | Simulasi arsitektur robot dengan Gazebo dan ROS 2 | Lulus | Model DT-14 berjalan di Gazebo Harmonic dan dikendalikan 8+ *node* ROS 2 Jazzy |
| 2 | Melintas dari start hingga docking melewati seluruh rintangan | Lulus | 10 gerbang dilewati, Objek 11 & 12 diinspeksi, dan *docking* presisi di Objek 13 |
| 3 | Visualisasi pergerakan robot, jalur, dan LED pada RViz2 | Lulus | `RobotModel`, `TF`, `MarkerArray`, `Path` kuning, dan citra kamera tampil *real-time* |
| 4 | Berhenti di samping objek dan menyalakan LED sesuai warna | Lulus | LED Biru (`61 s`), LED Hijau (`70 s`), dan LED Merah saat finish (`83 s`) |
| 5 | Dokumentasi lengkap & laporan resmi dalam format PDF | Lulus | Repositori terstruktur + [`docs/LAPORAN_PROJEK_1.pdf`](docs/LAPORAN_PROJEK_1.pdf) |

---

## 2. Desain Arena & Lintasan Coast Guard

Arena dirancang dari gambar soal Project-1 yang memiliki dua lapangan berukuran $30 \times 30$ satuan. Simulasi ini menggunakan **lapangan sebelah kiri** dengan faktor skala **$1\text{ satuan} = 0{,}2\text{ m}$**, sehingga terbentuk arena persegi berukuran **$6{,}0\text{ m} \times 6{,}0\text{ m}$**.

Seluruh koordinat elemen arena didefinisikan pada satu berkas konfigurasi terpusat, yaitu [`src/coast_guard_sim/config/course.yaml`](src/coast_guard_sim/config/course.yaml), yang dibaca secara konsisten oleh generator *world* Gazebo (`generate_world.py`), visualisasi marker RViz2 (`course_markers.py`), dan perencana jalur (`gate_navigator.py`).

<table align="center">
  <tr>
    <td align="center" width="46%">
      <img src="docs/assets/problem_track.png" alt="Gambar Soal Lintasan Project-1 RET-502" width="100%"/>
      <br/><sub><b>Acuan Soal Project-1 (30 × 30 satuan)</b><br/>Menggunakan lapangan sebelah kiri dengan skala 0,2 m/satuan</sub>
    </td>
    <td align="center" width="54%">
      <img src="docs/assets/arena_map.png" alt="Peta Arena Simulasi 6x6 m dan Rute Misi" width="100%"/>
      <br/><sub><b>Peta Arena 6,0 × 6,0 m & Rute Misi Robot</b><br/>Start sisi kanan Objek 13 menghadap utara (berlawanan jarum jam)</sub>
    </td>
  </tr>
</table>

<p align="center">
  <img src="docs/assets/gazebo_field.png" alt="Tampilan Lingkungan Simulasi Arena Coast Guard di Gazebo Harmonic" width="84%"/>
  <br/><sub><i>Lingkungan 3D arena Coast Guard pada Gazebo Harmonic (46 model aktif, solver ODE Δt = 0,004 s, dan redaman bola <code>velocity_decay = 100</code>)</i></sub>
</p>

### Spesifikasi Elemen & Aturan Lintasan

| No. | Elemen Arena | Jumlah | Dimensi / Ukuran | Aturan Navigasi & Perilaku |
| :---: | :--- | :---: | :--- | :--- |
| 1 | **Gerbang Bola** | `10 pasang` | Bola $r = 0{,}07\text{ m}$, jarak merah–hijau $0{,}60\text{ m}$ | Bola **merah di kiri**, bola **hijau di kanan** arah laju robot; `velocity_decay = 100` agar bola tidak menggelinding saat tersentuh |
| 2 | **Objek 11 (Biru)** | `1 unit` | $0{,}50 \times 0{,}25 \times 0{,}12\text{ m}$ | Dilewati dari **sisi luar** lintasan, robot berhenti berdampingan, menyalakan LED Biru, dan mengambil foto |
| 3 | **Objek 12 (Hijau)** | `1 unit` | $0{,}50 \times 0{,}25 \times 0{,}12\text{ m}$ | Dilewati dari **sisi dalam** lintasan, robot berhenti berdampingan, menyalakan LED Hijau, dan mengambil foto |
| 4 | **Objek 13 (Finish)** | `3 bola biru` | Bola $r = 0{,}07\text{ m}$, jarak antarbola $0{,}30\text{ m}$ | Sisi kanan menjadi titik **start** ($X=5{,}08\text{ m}, Y=0{,}68\text{ m}$, $\text{HDG } 090^\circ$); depan bola tengah menjadi titik **docking** |
| 5 | **Dinding Batas** | `4 sisi` | Tinggi $0{,}15\text{ m}$, tebal $0{,}05\text{ m}$ | Pembatas fisik arena $6{,}0 \times 6{,}0\text{ m}$ |

**Urutan Rute Misi:** Start sisi kanan Objek 13 (menghadap utara) $\rightarrow$ Gerbang `1–3` (sisi kanan) $\rightarrow$ Gerbang `4–7` (sisi atas) $\rightarrow$ Gerbang `8–10` (sisi kiri) $\rightarrow$ Inspeksi luar Objek 11 $\rightarrow$ Inspeksi dalam Objek 12 $\rightarrow$ *Docking* di depan bola tengah Objek 13.

---

## 3. Spesifikasi Robot DT-14

Model 3D robot beroda diferensial **DT-14** didefinisikan dalam [`src/robot_dt14/urdf/robot_ros.urdf`](src/robot_dt14/urdf/robot_ros.urdf) dengan dua roda aktif di sisi kiri–kanan dan dua roda bebas (*caster*) di bagian depan–belakang sebagai penyeimbang.

### Persamaan Kinematika Differential Drive

$$v = \frac{r \cdot (\omega_R + \omega_L)}{2}, \qquad \omega = \frac{r \cdot (\omega_R - \omega_L)}{L}$$

Di mana $v$ adalah kecepatan linier robot ($\text{m/s}$), $\omega$ kecepatan sudut ($\text{rad/s}$), $r = 0{,}03445\text{ m}$ jari-jari roda, $L = 0{,}166\text{ m}$ jarak antar-roda, serta $\omega_R, \omega_L$ kecepatan sudut roda kanan dan kiri.

### Komponen URDF & Plugin Gazebo

| No. | Komponen / Plugin | Jumlah | Spesifikasi Teknis | Peran dalam Simulasi |
| :---: | :--- | :---: | :--- | :--- |
| 1 | **Badan Robot** | `1` | $\pm 13 \times 13{,}6 \times 9\text{ cm}$, massa $0{,}422\text{ kg}$, lebar total $0{,}20\text{ m}$ | Rangka utama (`base_link`) tempat sensor dan aktuator terpasang |
| 2 | **Roda Penggerak** | `2` | Jari-jari $0{,}03445\text{ m}$, jarak antar-roda $0{,}166\text{ m}$, gesekan $\mu = 2{,}5$ | Penggerak utama (*joint* `continuous`) agar roda tidak selip |
| 3 | **Caster Bola** | `2` | Jari-jari $0{,}012\text{ m}$, gesekan $\mu = 0{,}01$ (*joint* `fixed`) | Penyeimbang depan–belakang agar meluncur bebas |
| 4 | **Sensor IMU** | `1` | Frekuensi $50\text{ Hz}$ (plugin `IMU` $\rightarrow$ `/imu`) | Mengukur orientasi robot |
| 5 | **Marker ArUco** | `1` | Kamus `DICT_4X4_50`, ID `1`, ukuran $9\text{ cm}$ di atas dek | Penanda visual untuk pelacakan posisi berbasis kamera |
| 6 | **Lampu LED** | `3` | Merah, Hijau, Biru | Indikator status fase misi pada simulasi dan robot fisik |
| 7 | **Kamera Overhead** | `1` | $1280 \times 1280\text{ piksel}$, $10\text{ Hz}$, $\text{HFOV } 1{,}05\text{ rad}$ | Memantau seluruh area $6 \times 6\text{ m}$ secara tegak lurus dari atas |
| 8 | **Plugin Kontrol & Pose** | `3` | `DiffDrive`, `JointStatePublisher`, `PosePublisher` | Menerima `/cmd_vel`, mengirim `/joint_states`, serta menyediakan pose *ground truth* |

---

## 4. Arsitektur Sistem ROS 2

Seluruh subsistem dipecah menjadi beberapa *node* ROS 2 yang saling bertukar pesan lewat topik dan dijalankan bersamaan oleh [`src/coast_guard_sim/launch/sim.launch.py`](src/coast_guard_sim/launch/sim.launch.py).

<p align="center">
  <img src="docs/assets/system_architecture.png" alt="Diagram Arsitektur Sistem Robot DT-14 Coast Guard" width="94%"/>
</p>

```mermaid
flowchart LR
    GZ["Gazebo Harmonic<br/>World + DT-14 + Overhead Cam"] <-->|"ros_gz_bridge"| DET["object_detector.py<br/>Deteksi HSV"]
    GZ <-->|"ros_gz_bridge"| POSE["gt_pose.py / aruco_tracker.py<br/>Pose Robot"]
    DET -->|"/objects/gates"| NAV["gate_navigator.py<br/>A* + Pure Pursuit + PID + FSM"]
    POSE -->|"/robot/pose_gt"| NAV
    CMD_IN["./start_robot.sh<br/>/mission/command"] --> NAV
    NAV -->|"/cmd_vel"| GZ
    NAV -->|"/navigator/state & /planned_path"| VIZ["course_markers.py + RViz2"]
    NAV -->|"/navigator/state"| CAP["image_capture.py"]
    CAP -->|"/mission/event"| LOG["mission_manager.py"]
    NAV -.->|"/cmd_vel & /robot/led_status"| ESP["esp32_bridge.py<br/>UDP 8888/8889 (Opsional)"]
```

### Alur Kerja Data Sistem
1. Kamera overhead di Gazebo mengirim citra lapangan ($1280 \times 1280\text{ px}$) dan model robot mengirim data posisi ke `ros_gz_bridge`.
2. `ros_gz_bridge` meneruskan citra ke `object_detector.py` dan data posisi ke `gt_pose.py` / `aruco_tracker.py`.
3. `object_detector.py` memublikasikan posisi gerbang dan objek ke `/objects/gates`, sedangkan node pose mengirim koordinat robot ke `/robot/pose_gt` (atau `/robot/pose_aruco`).
4. Pengguna memulai misi dengan `./start_robot.sh` (atau menekan `ENTER`) yang mengirim perintah `start` ke `/mission/command`.
5. `gate_navigator.py` merencanakan jalur dan menerbitkan perintah kecepatan ke `/cmd_vel` melalui `ros_gz_bridge` menuju plugin `DiffDrive` di Gazebo (berjalan kontinu pada $20\text{ Hz}$).
6. `gate_navigator.py` menerbitkan `/navigator/state` dan `/navigator/planned_path` agar `course_markers.py` dan **RViz2** memvisualisasikan jalur rencana serta LED.
7. Saat memasuki state `OBJ_11_AT` atau `OBJ_12_AT`, `image_capture.py` menyimpan foto otomatis dan melaporkannya ke `mission_manager.py` via `/mission/event`.

### Daftar Node & Kontrak Topik ROS 2

| No. | Node | Fungsi Utama | Topik Masuk (*Subscribe*) | Topik Keluar (*Publish*) |
| :---: | :--- | :--- | :--- | :--- |
| 1 | `ros_gz_bridge` | Penghubung komunikasi dua arah Gazebo $\leftrightarrow$ ROS 2 | `/cmd_vel` | Citra kamera, pose model, odometri, `/imu`, `/joint_states` |
| 2 | `object_detector` | Mendeteksi bola gerbang dan objek 11–13 berbasis ruang warna HSV | Citra kamera overhead | `/objects/gates` |
| 3 | `gt_pose` / `aruco_tracker` | Menentukan posisi $(x, y, \psi)$ robot di lapangan | Pose model / citra kamera | `/robot/pose_gt` / `/robot/pose_aruco` |
| 4 | `gate_navigator` | Memilih gerbang, merencanakan jalur A*, kendali gerak, state & LED | `/objects/gates`, pose robot, `/mission/command` | `/cmd_vel`, `/navigator/state`, `/navigator/planned_path` |
| 5 | `mission_manager` | Mencatat status dan log kronologis jalannya misi | `/mission/event` | — |
| 6 | `course_markers` | Membuat marker 3D lapangan, gerbang, objek, dan indikator LED | `/navigator/state` | `/course/markers` |
| 7 | `rviz2` | Menampilkan model 3D robot, jalur rencana kuning, TF, dan HUD | `/course/markers`, `/navigator/planned_path`, `/robot_description` | — |
| 8 | `image_capture` | Menyimpan foto inspeksi otomatis saat robot di Objek 11 dan 12 | `/navigator/state` | `/mission/event` |
| 9 | `esp32_bridge` *(opsional)* | Mengirim perintah kecepatan & LED via UDP ke ESP32 robot fisik | `/cmd_vel`, `/robot/led_status` | UDP (`8888`) |

> Dokumentasi arsitektur mendalam beserta spesifikasi file SDF dan protokol firmware tersedia pada [**`docs/ARCHITECTURE.md`**](docs/ARCHITECTURE.md).

---

## 5. Algoritma Persepsi, Navigasi & Kendali

Logika kendali otonom pada [`src/coast_guard_sim/scripts/gate_navigator.py`](src/coast_guard_sim/scripts/gate_navigator.py) dan [`src/coast_guard_sim/scripts/course_lib.py`](src/coast_guard_sim/scripts/course_lib.py) dirancang dalam empat tahap terintegrasi:

### a. Pemilihan Gerbang (*Greedy Heading-Weighted Cost*)
Robot mengevaluasi seluruh gerbang yang belum dilewati dengan biaya kombinasi jarak dan selisih arah hadap agar tidak memilih gerbang terdekat yang posisinya berada di belakang haluan:

```python
d = math.hypot(tgt_pt[0] - x, tgt_pt[1] - y)
ang = math.atan2(tgt_pt[1] - y, tgt_pt[0] - x)
d_yaw = abs(wrap(ang - yaw))
cost = d + 0.35 * d_yaw
```

### b. Perencanaan Jalur (*A\* Grid Planner + Chaikin Smoothing*)
1. Lapangan $6 \times 6\text{ m}$ didiskretisasi menjadi peta *grid* 2D.
2. Setiap bola gerbang dan objek diperbesar (*obstacle inflation*) sejauh **$0{,}18\text{ m}$** agar tepi badan robot tetap memiliki jarak aman di dalam celah gerbang $0{,}60\text{ m}$.
3. Algoritma **A\*** ($f(n) = g(n) + h(n)$) mencari jalur terpendek dari posisi robot ke titik *approach* target.
4. Lintasan *grid* yang patah-patah dihaluskan menggunakan **Chaikin smoothing**.
5. Apabila posisi bola/objek di Gazebo bergeser lebih dari **`0,05 m`**, jalur direncanakan ulang secara otomatis.

### c. Pengikut Jalur (*Pure Pursuit + PID + Continuous Curvature Velocity Profiling*)
Robot diarahkan menuju titik bidik pada jalur sejauh **`0,35 m`** (*lookahead*) menggunakan pengendali **PID** untuk kecepatan sudut $\omega$, sementara kecepatan maju $v$ dimodulasi secara kontinu berdasarkan galat sudut hadap $\alpha$ agar robot berbelok mulus tanpa berhenti mendadak (*anti stop-and-spin*):

$$v = v_{\text{cmd}} \cdot \max\left(0{,}12,\; \cos^2\left(\frac{\text{clamp}(\alpha, -\pi, \pi)}{2}\right)\right)$$

```python
cos_half = math.cos(clamp(alpha, -math.pi, math.pi) * 0.5)
heading_factor = cos_half * cos_half
v = v_cmd * max(0.12, heading_factor)
```

<p align="center">
  <img src="docs/assets/velocity_profile.png" alt="Profil Kecepatan Linier Robot terhadap Error Sudut Hadap Alpha" width="80%"/>
</p>

* Saat $\alpha = 0^\circ$ (lurus ke jalur): kecepatan penuh **$100\%$** ($0{,}30\text{ m/s}$).
* Saat $\alpha = \pm 90^\circ$: kecepatan turun halus menjadi **$50\%$** ($0{,}15\text{ m/s}$) sehingga tikungan tetap mulus.
* Saat $|\alpha| \ge 139^\circ$ (belokan tajam): kecepatan ditahan pada batas minimum **$12\%$** ($0{,}036\text{ m/s}$) agar robot tidak berhenti total.

| No. | Parameter Kendali | Nilai | Keterangan |
| :---: | :--- | :---: | :--- |
| 1 | `v_max` | `0,30 m/s` | Kecepatan linier maksimum saat melewati 10 gerbang |
| 2 | `v_leg` | `0,25 m/s` | Kecepatan linier menuju Objek 11, Objek 12, dan Finish |
| 3 | `w_max` | `1,8 rad/s` | Batas kecepatan sudut maksimum |
| 4 | `lookahead_m` | `0,35 m` | Jarak titik bidik *Pure Pursuit* |
| 5 | `pid_kp / pid_ki / pid_kd` | `2,2 / 0,25 / 0,20` | Konstanta PID pengendali arah hadap |
| 6 | `dwell_timeout_s` | `5 s` | Batas waktu tunggu maksimum di samping objek inspeksi |
| 7 | `control_rate_hz` | `20 Hz` | Frekuensi loop kendali navigasi |

### d. Finite State Machine (8 State) & Indikator LED

```python
led_blue  = (st == 'OBJ_11_AT')
led_green = (st == 'OBJ_12_AT')
led_red   = (st == 'DONE')
```

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> GATES : /mission/command = "start"
    GATES --> OBJ_11 : 10/10 gerbang terlewati
    OBJ_11 --> OBJ_11_AT : Sejajar sisi luar Objek 11
    OBJ_11_AT --> OBJ_12 : Foto tersimpan / ≤ 5 s
    OBJ_12 --> OBJ_12_AT : Sejajar sisi dalam Objek 12
    OBJ_12_AT --> FINISH : Foto tersimpan / ≤ 5 s
    FINISH --> DONE : Tiba di depan bola tengah Objek 13
    DONE --> [*]
```

| No. | State | Perilaku Robot | Status LED |
| :---: | :--- | :--- | :---: |
| 1 | `IDLE` | Diam di posisi start, menunggu perintah `start` | Mati |
| 2 | `GATES` | Melewati 10 pasang gerbang bola secara otonom | Mati |
| 3 | `OBJ_11` | Bergerak menuju sisi **luar** Objek 11 (Biru) | Mati |
| 4 | `OBJ_11_AT` | Berhenti di samping Objek 11 dan menyimpan foto inspeksi | **Biru** |
| 5 | `OBJ_12` | Bergerak menuju sisi **dalam** Objek 12 (Hijau) | Mati |
| 6 | `OBJ_12_AT` | Berhenti di samping Objek 12 dan menyimpan foto inspeksi | **Hijau** |
| 7 | `FINISH` | Bergerak menuju depan bola tengah Objek 13 | Mati |
| 8 | `DONE` | Berhenti presisi (*docking*) di titik finish | **Merah** |

<p align="center">
  <img src="docs/assets/mission_timeline.svg" alt="Timeline Telemetri Misi dan Status LED DT-14" width="98%"/>
</p>

> Penjelasan matematis lengkap dan deteksi ArUco tersedia di [**`docs/NAVIGATION_AND_CONTROL.md`**](docs/NAVIGATION_AND_CONTROL.md).

---

## 6. Panduan Instalasi & Menjalankan Simulasi

### Prasyarat & Pemasangan Dependensi (Ubuntu 24.04.4 LTS • ROS 2 Jazzy • Gazebo Harmonic)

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

### Clone & Build Workspace (`colcon`)
> **Penting:** Pastikan nama direktori workspace **tidak mengandung spasi** agar proses `colcon build` tidak gagal.

```bash
cd ~
git clone https://github.com/rizky-strg/RET-502-Project-1.git
cd RET-502-Project-1
source /opt/ros/jazzy/setup.bash
rm -rf build install log
colcon build --packages-select robot_dt14 coast_guard_sim
source install/setup.bash
```

<p align="center">
  <img src="docs/assets/colcon_build.png" alt="Hasil Build Workspace ROS 2 dengan colcon" width="72%"/>
  <br/><sub><i>Build sukses ditandai dengan keluaran <code>Summary: 2 packages finished</code></i></sub>
</p>

### Menjalankan Simulasi Otonom

1. **Terminal 1 — Jalankan simulasi Gazebo Harmonic, RViz2, dan Overhead Camera:**
   ```bash
   cd ~/RET-502-Project-1
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch coast_guard_sim sim.launch.py localization:=ground_truth
   ```
2. **Verifikasi Pre-Flight HUD:** Tunggu hingga ketiga jendela muncul dan jendela **Overhead Camera** menampilkan **`GATES: 10/10`** serta **`[READY] PRESS [ENTER]`**:
   <p align="center">
     <img src="docs/assets/hud_ready.png" alt="Tampilan HUD Overhead Camera sebelum misi dimulai" width="54%"/>
   </p>
3. **Terminal 2 — Mulai misi** (atau cukup tekan **`ENTER`** pada Terminal 1):
   ```bash
   chmod +x start_robot.sh   # cukup dijalankan sekali
   ./start_robot.sh
   ```
4. **Menghentikan seluruh simulasi dengan bersih:**
   ```bash
   pkill -9 -f "gz|rviz|ros2"
   ```

### Opsi Argumen Peluncuran (`sim.launch.py`) & Tampilan RViz2

| Argumen Launch | Default | Fungsi |
| :--- | :--- | :--- |
| `localization` | `ground_truth` | `ground_truth` = pose Gazebo (`/robot/pose_gt`); `aruco` = pelacakan marker ArUco (`/robot/pose_aruco`) |
| `mode` | `auto` | `auto` = navigator otonom aktif; `manual` = matikan `gate_navigator` untuk kendali teleop keyboard |
| `auto_start` | `false` | `false` = menunggu perintah `start`; `true` = langsung jalan otomatis saat pose valid |
| `webcam_window` | `true` | Membuka jendela *floating* OpenCV Overhead Camera |
| `rviz` / `gui` | `true` / `true` | Menampilkan jendela RViz2 dan antarmuka grafis Gazebo Harmonic |
| `capture_dir` | `~/coast_guard_captures` | Direktori penyimpanan foto inspeksi otomatis |
| `use_esp32` | `false` | `true` = meneruskan `/cmd_vel` & `/robot/led_status` ke ESP32 fisik (`esp32_ip`, `esp32_port`) |

<details>
<summary><b>Contoh perintah variasi mode launch (ArUco, Manual Teleop, Headless) & daftar display RViz2</b></summary>
<br/>

```bash
# 1) Lokalisasi berbasis kamera ArUco + langsung mulai otomatis
ros2 launch coast_guard_sim sim.launch.py localization:=aruco auto_start:=true

# 2) Mode kendali manual menggunakan keyboard (Terminal 1 & Terminal 2)
ros2 launch coast_guard_sim sim.launch.py mode:=manual localization:=ground_truth
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 3) Headless Gazebo (tanpa jendela GUI Gazebo, tetap ada RViz2)
ros2 launch coast_guard_sim sim.launch.py gui:=false
```

| No. | Display RViz2 | Topik | Informasi yang Ditampilkan |
| :---: | :--- | :--- | :--- |
| 1 | `RobotModel` | `/robot_description` | Model 3D robot DT-14 bergerak di arena |
| 2 | `TF` | `/tf` | Posisi serta orientasi setiap *link* robot |
| 3 | `MarkerArray` | `/course/markers` | Garis arena, 10 gerbang, objek 11–13, dan status LED |
| 4 | `Path` | `/navigator/planned_path` | Jalur rencana A* + Chaikin (garis kuning) |
| 5 | `Image` | `/overhead_camera/annotated` | Feed kamera overhead dengan HUD deteksi |

</details>

---

## 7. Hasil Pengujian & Analisis Performa

Pengujian dilaksanakan pada **22 Desember 2026** menggunakan mode `ground_truth` dengan konfigurasi awal arena (`course.yaml`). Selama robot berlayar, **Overhead Camera** dan **RViz2** menampilkan jalur rencana kuning secara sinkron, dan `image_capture.py` merekam waktu setiap kejadian ke dalam `hasil_capture_terbaru.png`.

<table align="center">
  <tr>
    <td align="center" width="54%">
      <img src="docs/assets/overhead_rviz.png" alt="Kamera Overhead dan RViz2 saat Robot Melewati Gerbang" width="100%"/>
      <br/><sub><b>Pemantauan Sinkron Kamera Overhead (Kiri) & RViz2 (Kanan)</b><br/>Robot melewati gerbang sisi atas mengikuti jalur rencana kuning</sub>
    </td>
    <td align="center" width="46%">
      <img src="docs/assets/capture_result.png" alt="Hasil Capture Otomatis saat Robot di Samping Objek 11 dan 12" width="100%"/>
      <br/><sub><b>Hasil Capture Otomatis (<code>hasil_capture_terbaru.png</code>)</b><br/>Objek 11 sisi luar (19:23:33) & Objek 12 sisi dalam (19:23:42)</sub>
    </td>
  </tr>
</table>

### Log Kronologis Eksekusi Misi & Artefak Capture (`~/coast_guard_captures/`)

| No. | Waktu (WIB) | Detik ke- | Kejadian Misi | Status LED |
| :---: | :---: | :---: | :--- | :---: |
| 1 | `19:22:32` | `0 s` | Perintah `start` diterima, robot mulai melintasi 10 gerbang | Mati |
| 2 | `19:23:33` | `61 s` | Robot berhenti di **sisi luar Objek 11 (Biru)** & mengambil foto | **Biru** |
| 3 | `19:23:42` | `70 s` | Robot berhenti di **sisi dalam Objek 12 (Hijau)** & mengambil foto | **Hijau** |
| 4 | `19:23:55` | `83 s` | Robot *docking* tepat di depan bola tengah **Objek 13 (Finish)** | **Merah** |

| Berkas Output (`~/coast_guard_captures/`) | Keterangan |
| :--- | :--- |
| `objek11_biru_full.png`, `objek11_biru_crop.png` | Foto area penuh dan *crop* saat inspeksi Objek 11 |
| `objek12_hijau_full.png`, `objek12_hijau_crop.png` | Foto area penuh dan *crop* saat inspeksi Objek 12 |
| `hasil_capture_terbaru.png` | Gabungan visual kedua inspeksi lengkap stempel waktu mulai & selesai |
| `capture_log.csv` & `riwayat/<tanggal_jam>/` | Log CSV dan arsip foto setiap sesi eksekusi |

### Ringkasan Analisis & Keterbatasan
* **Distribusi Waktu (`83 detik`):** Tahap melewati 10 gerbang memakan waktu terlama (**61 detik / ~73%** total misi) karena robot menempuh tiga sisi lapangan dan melambat halus di setiap belokan. Perpindahan dari Objek 11 ke Objek 12 hanya memakan **9 detik** dan ke garis finish **13 detik**, menandakan robot tidak menunggu penuh batas `5 detik` karena segera melanjutkan misi setelah foto berhasil disimpan.
* **Keamanan Manuver:** Margin inflasi rintangan **$0{,}18\text{ m}$** menjaga jarak aman badan robot dari bola tanpa menyumbat celah gerbang $0{,}60\text{ m}$, sementara modulasi kosinus kuadrat menjaga kelengkungan lintasan tetap mulus.
* **Keterbatasan:** Pengujian terdokumentasi baru dilakukan dalam satu siklus dengan mode `ground_truth` (bebas *noise*); pada pengujian fisik berbasis marker ArUco, faktor pencahayaan dan distorsi optik kamera perlu dikalibrasi menggunakan `tools/calibrate_camera.py`.

---

## 8. Integrasi Robot Fisik ESP32 & Troubleshooting

### Dukungan Hardware Digital Twin (`firmware/dt14_coast_guard_esp32/`)
Repositori ini telah dilengkapi *firmware* ESP32 ([`dt14_coast_guard_esp32.ino`](firmware/dt14_coast_guard_esp32/dt14_coast_guard_esp32.ino)) untuk kendali motor L298N, pembacaan IMU GY-25, dan 3 LED via **UDP (Port `8888`/`8889`)**. *(Bagian fisik tidak diuji pada Project-1 karena fokus pada simulasi Gazebo & RViz2).*

Sebelum mengunggah ke ESP32, sesuaikan kredensial WiFi pada baris 50–51 firmware (`WIFI_SSID` dan `WIFI_PASS`), lalu jalankan simulasi dengan `use_esp32:=true esp32_ip:=<IP_ESP32>`.

| Subsistem Hardware | Pinout ESP32 | Keterangan |
| :--- | :--- | :--- |
| **IMU GY-25 (UART2)** | `RX = GPIO16`, `TX = GPIO17` | Komunikasi serial orientasi robot |
| **LED Indikator Misi** | Merah `GPIO18`, Hijau `GPIO19`, Biru `GPIO23` | Menunjukkan state `DONE`, `OBJ_12_AT`, dan `OBJ_11_AT` |
| **Motor Kiri (L298N)** | `ENA = GPIO25`, `IN1 = GPIO26`, `IN2 = GPIO27` | Lepas jumper ENA sebelum koneksi PWM |
| **Motor Kanan (L298N)** | `ENB = GPIO14`, `IN3 = GPIO32`, `IN4 = GPIO33` | Lepas jumper ENB sebelum koneksi PWM |

### Troubleshooting Umum

| Masalah | Penyebab | Solusi |
| :--- | :--- | :--- |
| Build error karena *path* tidak ditemukan | Nama folder workspace mengandung spasi | Pindahkan ke folder tanpa spasi, mis. `~/RET-502-Project-1` |
| Build gagal karena sisa cache mesin lain | Folder `build/`, `install/`, `log/` lama terbawa | Jalankan `rm -rf build install log` lalu `colcon build` ulang |
| `apt` menampilkan error `404` | Indeks server sedang sinkronisasi | Abaikan jika paket sudah terpasang, atau ulangi `sudo apt update` |
| `ros2: command not found` | Environment ROS 2 belum di-*source* | Jalankan `source /opt/ros/jazzy/setup.bash` |
| `Package 'coast_guard_sim' not found` | Overlay workspace belum di-*source* | Jalankan `source install/setup.bash` dari root repositori |
| HUD menampilkan `GATES` kurang dari `10` | Gazebo/kamera masih memuat model arena | Tunggu beberapa detik sampai HUD menunjukkan `GATES: 10/10` |
| Simulasi berikutnya macet / bentrok | Proses Gazebo atau RViz lama belum tertutup | Jalankan `pkill -9 -f "gz\|rviz\|ros2"` |

---

## 9. Struktur Repositori & Pusat Dokumentasi

<details>
<summary><b>Lihat struktur lengkap direktori repositori</b></summary>

```text
RET-502-Project-1/
├── README.md                              # Dokumentasi utama proyek
├── start_robot.sh                         # Skrip cepat memicu /mission/command = "start"
├── .gitignore
├── docs/
│   ├── LAPORAN_PROJEK_1.pdf               # Laporan resmi Project-1 (PDF, 25 halaman)
│   ├── ARCHITECTURE.md                    # Arsitektur ROS 2, URDF, SDF & jembatan ESP32
│   ├── NAVIGATION_AND_CONTROL.md          # Persepsi HSV/ArUco, A*, Chaikin, Pure Pursuit & FSM
│   ├── SIMULATION_GUIDE.md                # Instalasi, colcon build, mode launch & troubleshooting
│   ├── TESTING_AND_RESULTS.md             # Log waktu 83 s, artefak capture & analisis teknis
│   └── assets/                            # Banner SVG, timeline SVG, diagram & tangkapan layar
├── firmware/
│   └── dt14_coast_guard_esp32/            # Firmware ESP32 (Motor L298N, IMU GY-25, 3 LED, UDP)
└── src/
    ├── robot_dt14/                        # Paket URDF, mesh STL & utilitas Digital Twin
    └── coast_guard_sim/                   # Paket world SDF, launch, node Python & tools
```

</details>

| Dokumen Pendukung | Fokus Pembahasan | Tautan |
| :--- | :--- | :--- |
| **Laporan Resmi PDF** | Dokumen lengkap Project-1 (Cover, Kata Pengantar, Daftar Isi, Teori, Langkah Kerja, Pengujian, Penutup) | [**`docs/LAPORAN_PROJEK_1.pdf`**](docs/LAPORAN_PROJEK_1.pdf) |
| **Arsitektur Sistem** | Diagram node ROS 2, kontrak topik, spesifikasi URDF DT-14, parameter Gazebo & firmware ESP32 | [**`docs/ARCHITECTURE.md`**](docs/ARCHITECTURE.md) |
| **Navigasi & Kendali** | Formulasi matematis A*, Chaikin, Pure Pursuit, PID, kurva kecepatan & 8-state FSM | [**`docs/NAVIGATION_AND_CONTROL.md`**](docs/NAVIGATION_AND_CONTROL.md) |
| **Panduan Simulasi** | Instalasi Ubuntu 24.04/Jazzy, `colcon build`, variasi *launch*, RViz2 & *troubleshooting* | [**`docs/SIMULATION_GUIDE.md`**](docs/SIMULATION_GUIDE.md) |
| **Pengujian & Analisis** | Log eksperimen `83 s`, artefak *capture*, matriks kepatuhan & evaluasi keterbatasan | [**`docs/TESTING_AND_RESULTS.md`**](docs/TESTING_AND_RESULTS.md) |

---

<div align="center">
  <sub><b>RET-502 Arsitektur Sistem Robot Cerdas</b> • Politeknik Negeri Batam • Rizky Putra Ramadhan (4222411010) • 2026</sub>
</div>
