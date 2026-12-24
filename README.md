<div align="center">

<img src="docs/assets/banner.svg" alt="DT-14 Coast Guard ASV — Autonomous Differential-Drive Navigation" width="100%"/>

<br/>

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-0F1F3D?style=for-the-badge&logo=ros&logoColor=38BDF8)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-1E293B?style=for-the-badge&logo=gazebo&logoColor=F59E0B)](https://gazebosim.org/)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04_LTS-2D1B2E?style=for-the-badge&logo=ubuntu&logoColor=F97316)](https://ubuntu.com/)
[![OpenCV](https://img.shields.io/badge/OpenCV-HSV_%2B_Hungarian-1E1B4B?style=for-the-badge&logo=opencv&logoColor=A78BFA)](https://opencv.org/)
[![ESP32](https://img.shields.io/badge/ESP32-UDP_Digital_Twin-3B0D12?style=for-the-badge&logo=espressif&logoColor=F87171)](firmware/dt14_coast_guard_esp32/dt14_coast_guard_esp32.ino)

<p>
  <a href="#i-profil-proyek--spesifikasi-misi"><b>Profil Proyek</b></a> •
  <a href="#ii-arsitektur-perangkat-lunak--jembatan-ros-2"><b>Arsitektur</b></a> •
  <a href="#iii-geometri-arena--peta-koordinat-courseyaml"><b>Cetak Biru Arena</b></a> •
  <a href="#iv-pipeline-persepsi-perencanaan--kendali"><b>Persepsi & Kendali</b></a> •
  <a href="#v-panduan-build--eksekusi-simulasi"><b>Build & Simulasi</b></a> •
  <a href="#vi-verifikasi-eksperimen--artefak"><b>Verifikasi</b></a> •
  <a href="#vii-jembatan-hardware-esp32--troubleshooting"><b>Hardware & Troubleshooting</b></a>
</p>

</div>

---

## I. Profil Proyek & Spesifikasi Misi

**`RET502-Project1_Rizky_Putra`** mengimplementasikan arsitektur navigasi otonom pada platform robot beroda diferensial **DT-14 (`robot_dt14`)** di lingkungan maritim simulasi **Coast Guard (`coast_guard_sim`)** berukuran **$6{,}0\text{ m} \times 6{,}0\text{ m}$**. Seluruh subsistem dirancang secara modular menggunakan **ROS 2 Jazzy Jalisco**, **Gazebo Harmonic**, **RViz2**, dan **OpenCV**, serta dilengkapi *firmware* **ESP32** sebagai opsi sinkronisasi *Digital Twin*.

| Penulis / Pemilik Repositori | Kolaborator Tim | Konteks Akademik |
| :--- | :--- | :--- |
| **Rizky Putra Ramadhan** (`4222411010`)<br/>GitHub: [`rizky-strg`](https://github.com/rizky-strg) | • **Hafis Maulana Saputra** (`4222411001`)<br/>• **Ardiono** (`4222411022`) | **Mata Kuliah:** Arsitektur Sistem Robot Cerdas (`RET-502`)<br/>**Kelas:** Robotika Malam A • **Dosen:** Ryan Satria Wijaya<br/>**Institusi:** Politeknik Negeri Batam (2026) |

### Ringkasan Objektif & Pencapaian Sistem

| Total Durasi Misi | Gerbang Terlewati | Resolusi Kamera Atas | Frekuensi Loop Kendali | Status Kepatuhan |
| :---: | :---: | :---: | :---: | :---: |
| **`83 s`** (`19:22:32 → 19:23:55`) | **`10 / 10 Pasang`** | **`1280 × 1280 px`** @ `10 Hz` | **`20,0 Hz`** | **`100% Terverifikasi`** |

1. **Pelayaran Gerbang Dinamis (`GATES`):** Melintasi 10 pasang bola gerbang (bola **merah di sisi kiri**, bola **hijau di sisi kanan**) berlawanan arah jarum jam.
2. **Inspeksi Sisi Luar (`OBJ_11_AT`):** Menuju sisi luar balok biru (**Objek 11**), berhenti berdampingan, menyalakan **LED Biru**, dan mengambil foto otomatis.
3. **Inspeksi Sisi Dalam (`OBJ_12_AT`):** Bermanuver ke sisi dalam balok hijau (**Objek 12**), berhenti berdampingan, menyalakan **LED Hijau**, dan mengambil foto otomatis.
4. **Docking Presisi (`DONE`):** Berhenti tepat di depan bola tengah jajaran 3 bola biru (**Objek 13**) sambil menyalakan **LED Merah**.

---

## II. Arsitektur Perangkat Lunak & Jembatan ROS 2

Sistem dipisahkan menjadi dua paket ROS 2 independen—**`robot_dt14`** (definisi kinematika URDF, mesh STL, & plugin simulasi) dan **`coast_guard_sim`** (generator dunia SDF, deteksi visual HSV/ArUco, navigator A*, perekaman bukti, serta jembatan UDP ESP32)—yang diluncurkan serentak oleh [`sim.launch.py`](src/coast_guard_sim/launch/sim.launch.py).

<p align="center">
  <img src="docs/assets/rizky_ros2_architecture.svg" alt="Arsitektur Node dan Kontrak Topik ROS 2 DT-14 Coast Guard" width="100%"/>
</p>

### Kontrak Jembatan Gazebo ↔ ROS 2 (`config/bridge.yaml`)

| Topik ROS 2 | Topik Gazebo Harmonic | Tipe Pesan ROS 2 | Arah | Fungsi |
| :--- | :--- | :--- | :---: | :--- |
| `/cmd_vel` | `/cmd_vel` | `geometry_msgs/msg/Twist` | `ROS → GZ` | Perintah kecepatan linier $(v)$ & sudut $(\omega)$ ke `DiffDrive` |
| `/overhead_camera/image_raw` | `/overhead_camera/image_raw` | `sensor_msgs/msg/Image` | `GZ → ROS` | Feed kamera atas $1280\times 1280\text{ px}$ ($10\text{ Hz}$) |
| `/sim/gazebo_robot_pose` | `/model/robot/pose` | `tf2_msgs/msg/TFMessage` | `GZ → ROS` | Pose *ground truth* robot dari mesin fisika Gazebo |
| `/sim/odom` | `/odom` | `nav_msgs/msg/Odometry` | `GZ → ROS` | Data odometri roda diferensial |
| `/joint_states` | `/joint_states` | `sensor_msgs/msg/JointState` | `GZ → ROS` | Posisi sudut roda kiri & kanan untuk `robot_state_publisher` |
| `/clock` | `/clock` | `rosgraph_msgs/msg/Clock` | `GZ → ROS` | Sinkronisasi `use_sim_time:=true` seluruh node ROS 2 |

### Spesifikasi Fisik Platform DT-14 (`robot_ros.urdf`)

| Subsistem | Dimensi / Nilai Teknis | Implementasi URDF & Gazebo |
| :--- | :--- | :--- |
| **Rangka & Massa** | $\pm 13 \times 13{,}6 \times 9\text{ cm}$, massa $0{,}422\text{ kg}$, lebar total $0{,}20\text{ m}$ | `base_link` + dua *caster* bola $r=0{,}012\text{ m}$ ($\mu = 0{,}01$, `fixed` joint) |
| **Roda Penggerak** | Jari-jari $r = 0{,}03445\text{ m}$, jarak antar-roda $L = 0{,}166\text{ m}$ | 2 *continuous joint* ($\mu = 2{,}5$ anti-selip) digerakkan plugin `DiffDrive` |
| **Sensor & Penanda** | IMU $50\text{ Hz}$ (`/imu`) + ArUco `DICT_4X4_50` ($9\text{ cm}$, ID `1`) | ArUco terpasang $1\text{ cm}$ di belakang poros roda ($z = 0{,}131\text{ m}$) |
| **Kinematika Diferensial** | $v = \frac{r(\omega_R + \omega_L)}{2}, \quad \omega = \frac{r(\omega_R - \omega_L)}{L}$ | Plugin `JointStatePublisher` & `PosePublisher` aktif pada simulasi |

---

## III. Geometri Arena & Peta Koordinat (`course.yaml`)

Agar posisi arena pada simulator Gazebo, penanda 3D RViz2, detektor kamera, dan perencana jalur A* selalu selaras, seluruh geometri lapangan disimpan dalam satu sumber kebenaran pada [`src/coast_guard_sim/config/course.yaml`](src/coast_guard_sim/config/course.yaml) (konversi skala $1\text{ du} = 0{,}2\text{ m}$ dari acuan soal $30 \times 30$ satuan menjadi arena $6{,}0 \times 6{,}0\text{ m}$).

<table align="center">
  <tr>
    <td align="center" width="54%">
      <img src="docs/assets/rizky_arena_blueprint.png" alt="Cetak Biru Arena Coast Guard 6x6 m dari course.yaml" width="100%"/>
      <br/><sub><b>Cetak Biru Koordinat Arena (Dirender dari <code>course.yaml</code>)</b><br/>Memperlihatkan 10 gerbang bernomor (G01–G10), halo inflasi 0,18 m, dan rute misi</sub>
    </td>
    <td align="center" width="46%">
      <img src="docs/assets/gazebo_field.png" alt="Arena Coast Guard pada Gazebo Harmonic" width="100%"/>
      <br/><sub><b>Lingkungan 3D Gazebo Harmonic (Tema <i>Coastal Beach Sand</i>)</b><br/>46 model aktif, solver ODE <code>dt = 0,004 s</code>, dinding tinggi <code>0,15 m</code></sub>
      <br/><br/>
      <img src="docs/assets/problem_track.png" alt="Gambar Soal Lintasan Project-1 RET-502" width="88%"/>
      <br/><sub><b>Acuan Soal Project-1</b> (lapangan kiri $30\times 30$ satuan)</sub>
    </td>
  </tr>
</table>

<details>
<summary><b>Lihat tabel koordinat presisi 10 gerbang (G01–G10) & objek misi dari <code>course.yaml</code></b></summary>
<br/>

| Elemen | Posisi Merah / Pusat (`m`) | Posisi Hijau (`m`) | Celah / Dimensi | Aturan & Arah |
| :--- | :---: | :---: | :---: | :--- |
| **Start Pose** | `(5,08, 0,68)` | — | Offset `+0,38 m` kanan Objek 13 | Menghadap utara (`HDG 090°`) |
| **Gerbang G01** | `(4,88, 1,94)` | `(5,24, 1,93)` | Celah $0{,}60\text{ m}$, $r=0{,}07\text{ m}$ | Sisi kanan, arah utara |
| **Gerbang G02** | `(4,68, 2,60)` | `(5,04, 2,58)` | Celah $0{,}60\text{ m}$, $r=0{,}07\text{ m}$ | Sisi kanan, arah utara |
| **Gerbang G03** | `(4,94, 3,21)` | `(5,28, 3,14)` | Celah $0{,}60\text{ m}$, $r=0{,}07\text{ m}$ | Sisi kanan, arah utara |
| **Gerbang G04–G07** | `y = 4,42` (`x: 3,63 → 2,53`) | `y = 4,78` (`x: 3,63 → 2,53`) | 4 gerbang sejajar | Sisi atas, arah barat |
| **Gerbang G08–G10** | `x = 1,11 → 0,78` | `x = 0,76 → 0,42` | 3 gerbang menurun | Sisi kiri, arah selatan |
| **Objek 11 (Biru)** | `(1,20, 1,30)` | — | $0{,}50 \times 0{,}25 \times 0{,}12\text{ m}$ | Inspeksi sisi **luar** (*outer*) • **LED Biru** |
| **Objek 12 (Hijau)** | `(2,40, 0,95)` | — | $0{,}50 \times 0{,}25 \times 0{,}12\text{ m}$ | Inspeksi sisi **dalam** (*inner*) • **LED Hijau** |
| **Objek 13 (Finish)** | `(4,70, 0,68)` | — | 3 bola biru, jarak $0{,}30\text{ m}$ | Berhenti depan bola tengah • **LED Merah** |

</details>

---

## IV. Pipeline Persepsi, Perencanaan & Kendali

### 1. Persepsi Kamera Overhead (`object_detector.py` & `aruco_tracker.py`)
Citra top-down $1280\times 1280\text{ px}$ disegmentasi pada ruang warna **HSV** untuk mengekstrak kandidat bola merah, bola hijau, serta balok inspeksi, lalu dipasangkan secara optimal 1-ke-1 menggunakan **Algoritma Hungarian** (`min_cost_bipartite()`):

| Target Deteksi | Rentang HSV (`H`, `S`, `V`) | Topik Output | Keterangan |
| :--- | :--- | :--- | :--- |
| **Bola Merah** (Kiri Gerbang) | `H: [0..10]` & `[170..180]`, `S: [100..255]`, `V: [70..255]` | `/objects/gates` (JSON) | Dual-band hue mengatasi wrap-around spektrum merah |
| **Bola Hijau** (Kanan Gerbang) & **Objek 12** | `H: [35..85]`, `S: [80..255]`, `V: [60..255]` | `/objects/gates`, `/objects/green` | Dibedakan berdasarkan rasio luas & bentuk kontur |
| **Objek 11** & **Objek 13 (Biru)** | `H: [100..130]`, `S: [160..255]`, `V: [70..255]` | `/objects/blue`, `/objects/finish` | Objek 11 = balok persegi panjang; Objek 13 = 3 bola |
| **Pose Robot** | `ground_truth` atau marker ArUco `DICT_4X4_50` | `/robot/pose_gt` / `/robot/pose_aruco` | Dipilih lewat argumen `localization:=...` |

### 2. Perhitungan Geometri Gerbang & Seleksi Target (`course_lib.py`, `gate_navigator.py`)
Fungsi `compute_gate_geometry()` menentukan vektor normal gerbang melalui rotasi $+90^\circ$ dari sumbu $\vec{u}_{\text{red}\rightarrow\text{green}}$ sehingga bola merah selalu di kiri dan hijau di kanan, sementara `gate_navigator.py` memilih gerbang berikutnya dengan biaya jarak + penalti sudut hadap:

```python
d = math.hypot(tgt_pt[0] - x, tgt_pt[1] - y)
ang = math.atan2(tgt_pt[1] - y, tgt_pt[0] - x)
d_yaw = abs(wrap(ang - yaw))
cost = d + 0.35 * d_yaw
```

### 3. Perencana Jalur Dinamis A\* + *Chaikin Smoothing*
* **Grid & Inflasi ($0{,}18\text{ m}$):** `GridPlanner` memberi radius inflasi $0{,}18\text{ m}$ pada setiap bola dan rintangan agar bodi robot selebar $0{,}20\text{ m}$ tetap memiliki ruang aman saat melewati celah gerbang $0{,}60\text{ m}$.
* **Penghalusan & Replanning:** Lintasan A* dihaluskan dengan metode **Chaikin**, dan dihitung ulang seketika apabila objek di Gazebo bergeser melebihi ambang **`replan_move_m = 0,05 m`**.

### 4. Pengendali Kelengkungan Kontinu (*Pure Pursuit + PID*)
Untuk mencegah sentakan berhenti-putar (*stop-and-spin*), kecepatan maju $v$ dimodulasi secara kontinu oleh fungsi kosinus kuadrat terhadap galat sudut hadap $\alpha$, dipadukan dengan kendali sudut PID (`pid_kp = 2,2`, `pid_ki = 0,25`, `pid_kd = 0,20`, `w_max = 1,8 rad/s`) dan pengarah *Pure Pursuit* (`lookahead_m = 0,35 m`) pada loop **`20 Hz`**:

$$v = v_{\text{cmd}} \cdot \max\left(0{,}12,\; \cos^2\left(\frac{\text{clamp}(\alpha, -\pi, \pi)}{2}\right)\right), \qquad \omega = \text{clamp}(k_p \alpha + k_i \textstyle\int \alpha\,dt + k_d \dot{\alpha},\; -w_{\max},\; w_{\max})$$

<p align="center">
  <img src="docs/assets/rizky_control_response.png" alt="Kurva Modulasi Kecepatan Linier Kontinu dan Kinematika Roda Diferensial" width="96%"/>
</p>

| Parameter Kendali (`gate_navigator.py`) | Nilai | Peran |
| :--- | :---: | :--- |
| `v_max` / `v_leg` | `0,30 m/s` / `0,25 m/s` | Kecepatan jelajah fase gerbang / fase inspeksi & docking |
| `w_max` / `lookahead_m` | `1,8 rad/s` / `0,35 m` | Batas laju sudut maksimum & jarak titik bidik *Pure Pursuit* |
| Heading PID (`kp / ki / kd`) | `2,2 / 0,25 / 0,20` | Pengendali utama orientasi hadap terhadap jalur |
| Cross-Track & Align (`cte_kp/ki`, `align_kp/ki/kd`) | `1,4 / 0,20` • `2,2 / 0,35 / 0,18` | Koreksi simpangan lateral & penyelarasan akhir saat *docking* |
| `dwell_timeout_s` / `replan_move_m` | `5,0 s` / `0,05 m` | Batas tunggu inspeksi objek & ambang pergeseran *replan* |

### 5. Finite State Machine (8 State) & Logika LED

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

<p align="center">
  <img src="docs/assets/mission_timeline.svg" alt="Timeline Telemetri Misi dan Status LED DT-14" width="100%"/>
</p>

---

## V. Panduan Build & Eksekusi Simulasi

### 1. Prasyarat & Instalasi Paket (Ubuntu 24.04.4 LTS • ROS 2 Jazzy)
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 \
  ros-jazzy-cv-bridge ros-jazzy-tf2-ros \
  python3-opencv python3-numpy python3-yaml python3-colcon-common-extensions
```

### 2. Clone & Kompilasi Workspace
> **Catatan Penting:** Pastikan nama direktori tempat *clone* **bebas spasi** (`RET502-Project1_Rizky_Putra`), karena *path* yang mengandung spasi akan menggagalkan skrip build CMake/colcon.

```bash
cd ~
git clone https://github.com/rizky-strg/RET502-Project1_Rizky_Putra.git
cd RET502-Project1_Rizky_Putra
source /opt/ros/jazzy/setup.bash
rm -rf build install log
colcon build --packages-select robot_dt14 coast_guard_sim
source install/setup.bash
```

### 3. Menjalankan Simulasi & Memulai Misi
```bash
# Terminal 1 — Luncurkan Gazebo Harmonic, RViz2, & Overhead Camera
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch coast_guard_sim sim.launch.py localization:=ground_truth

# Terminal 2 — Setelah HUD menampilkan GATES: 10/10 & [READY], mulai misi:
chmod +x start_robot.sh && ./start_robot.sh

# Membersihkan seluruh proses simulator setelah selesai:
pkill -9 -f "gz|rviz|ros2"
```

<table align="center">
  <tr>
    <td align="center" width="52%">
      <img src="docs/assets/colcon_build.png" alt="Hasil build workspace colcon" width="100%"/>
      <br/><sub><i>Build sukses: <code>Summary: 2 packages finished</code></i></sub>
    </td>
    <td align="center" width="48%">
      <img src="docs/assets/hud_ready.png" alt="Tampilan HUD kamera overhead siap jalan" width="90%"/>
      <br/><sub><i>HUD Overhead Camera siap (<code>GATES: 10/10</code> &amp; <code>[READY]</code>)</i></sub>
    </td>
  </tr>
</table>

<details>
<summary><b>Lihat argumen launch <code>sim.launch.py</code>, variasi mode (ArUco / Teleop / Headless), &amp; display RViz2</b></summary>
<br/>

| Argumen | Default | Fungsi |
| :--- | :---: | :--- |
| `localization` | `ground_truth` | `ground_truth` (`/robot/pose_gt`) atau `aruco` (`/robot/pose_aruco`) |
| `mode` | `auto` | `auto` = navigator aktif; `manual` = teleop keyboard (`gate_navigator` mati) |
| `auto_start` | `false` | `true` = langsung jalan saat pose valid tanpa menunggu `start` |
| `webcam_window` / `rviz` / `gui` | `true` | Kontrol tampilan jendela OpenCV, RViz2, dan GUI Gazebo Harmonic |
| `capture_dir` | `~/coast_guard_captures` | Direktori penyimpanan foto inspeksi otomatis |
| `use_esp32` / `esp32_ip` / `esp32_port` | `false` / `192.168.0.50` / `8888` | Jembatan UDP menuju mikrokontroler ESP32 fisik |

```bash
# Mode lokalisasi kamera ArUco + auto-start
ros2 launch coast_guard_sim sim.launch.py localization:=aruco auto_start:=true

# Mode manual teleop keyboard
ros2 launch coast_guard_sim sim.launch.py mode:=manual
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**Display RViz2 (`rviz/coast_guard.rviz`):** `RobotModel` (`/robot_description`), `TF` (`/tf`), `MarkerArray` (`/course/markers`), `Path` (`/navigator/planned_path`), dan `Image` (`/overhead_camera/annotated`).

</details>

---

## VI. Verifikasi Eksperimen & Artefak

Pada sesi pengujian simulasi (`22 Desember 2026`, mode `ground_truth`), robot menuntaskan seluruh 4 tahapan misi secara otonom dalam **83 detik** (`19:22:32`–`19:23:55`) dan menyimpan foto inspeksi otomatis ke `~/coast_guard_captures/`.

<table align="center">
  <tr>
    <td align="center" width="54%">
      <img src="docs/assets/overhead_rviz.png" alt="Kamera overhead dan RViz2 saat robot melewati gerbang" width="100%"/>
      <br/><sub><b>Pemantauan Sinkron: Overhead HUD (Kiri) & RViz2 3D (Kanan)</b><br/>Robot melintasi gerbang sisi atas mengikuti lintasan rencana kuning</sub>
    </td>
    <td align="center" width="46%">
      <img src="docs/assets/capture_result.png" alt="Hasil capture otomatis Objek 11 dan Objek 12" width="100%"/>
      <br/><sub><b>Bukti Capture Otomatis (<code>hasil_capture_terbaru.png</code>)</b><br/>Objek 11 sisi luar (19:23:33) &amp; Objek 12 sisi dalam (19:23:42)</sub>
    </td>
  </tr>
</table>

| Waktu | Detik | State | Kejadian Terverifikasi | LED | Artefak Tersimpan (`~/coast_guard_captures/`) |
| :---: | :---: | :--- | :--- | :---: | :--- |
| `19:22:32` | `0 s` | `GATES` | Perintah `start` diterima, melewati 10 gerbang | Mati | `capture_log.csv` (log sesi) |
| `19:23:33` | `61 s` | `OBJ_11_AT` | Berhenti di sisi **luar** Objek 11 (Biru) | **Biru** | `objek11_biru_full.png`, `objek11_biru_crop.png` |
| `19:23:42` | `70 s` | `OBJ_12_AT` | Berhenti di sisi **dalam** Objek 12 (Hijau) | **Hijau** | `objek12_hijau_full.png`, `objek12_hijau_crop.png` |
| `19:23:55` | `83 s` | `DONE` | Docking presisi di depan bola tengah Objek 13 | **Merah** | `hasil_capture_terbaru.png` & arsip `riwayat/` |

### Evaluasi Performa & Catatan Teknis
* **Efisiensi Fase Inspeksi:** Robot menuntaskan perpindahan antar-objek inspeksi dalam **9 detik** (`OBJ_11_AT → OBJ_12_AT`) dan fase *docking* dalam **13 detik**, karena transisi langsung dipicu segera setelah file foto sukses disimpan tanpa menunggu habisnya batas `dwell_timeout_s = 5 s`.
* **Stabilitas Simulator & Clearances:** Kombinasi `velocity_decay = 100` mencegah bola tergelincir saat tersentuh, sedangkan margin inflasi $0{,}18\text{ m}$ menyisakan ruang aman di celah gerbang $0{,}60\text{ m}$.
* **Keterbatasan Teridentifikasi:** Pengujian utama baru dijalankan satu kali menggunakan `/robot/pose_gt`; implementasi di arena fisik atau mode `localization:=aruco` memerlukan kalibrasi distorsi kamera (`tools/calibrate_camera.py`) dan uji berulang terhadap variasi pencahayaan.

---

## VII. Jembatan Hardware ESP32 & Troubleshooting

### Protokol Digital Twin ESP32 (`firmware/dt14_coast_guard_esp32/dt14_coast_guard_esp32.ino`)
Meskipun Project-1 berfokus pada validasi simulasi Gazebo & RViz2, repositori telah menyertakan *firmware* ESP32 + L298N + IMU GY-25 lengkap dengan protokol **UDP Port `8888`/`8889`**:
* **Perintah ROS 2 $\rightarrow$ ESP32:** `"L<v> A<w>\n"` (kecepatan linier & sudut), `"LED R<0|1> G<0|1> B<0|1>\n"`, `"IMU_ZERO\n"`, `"IMU_CAL\n"`, `"STOP\n"`, `"PING\n"`.
* **Telemetri ESP32 $\rightarrow$ ROS 2 (`25 Hz`):** `"TEL Y<yaw> P<pitch> R<roll> OK<0|1> L<pwmL> R<pwmR> LED<r><g><b>\n"`.

| Subsistem Hardware | Mapping Pin ESP32 | Catatan Pemasangan |
| :--- | :--- | :--- |
| **IMU GY-25 (UART2)** | `RX = GPIO16`, `TX = GPIO17` | Pastikan ground terhubung (*common ground*) |
| **LED Status Misi** | Merah `GPIO18`, Hijau `GPIO19`, Biru `GPIO23` | Resistor seri `220 Ω` (merah) & `100 Ω` (hijau/biru) |
| **Motor Kiri / Kanan (L298N)** | Kiri: `ENA 25`, `IN1 26`, `IN2 27` • Kanan: `ENB 14`, `IN3 32`, `IN4 33` | Lepas jumper `ENA`/`ENB` sebelum sinyal PWM; ubah `WIFI_SSID`/`WIFI_PASS` sebelum upload |

<details>
<summary><b>Panduan troubleshooting masalah umum (Build, Environment ROS 2, HUD, & Proses Gazebo)</b></summary>
<br/>

| Masalah | Penyebab | Solusi |
| :--- | :--- | :--- |
| Build gagal karena *path* tidak ditemukan | Nama direktori mengandung spasi | Pindahkan ke folder bebas spasi, mis. `~/RET502-Project1_Rizky_Putra` |
| Build error akibat sisa cache mesin lain | Folder `build/`, `install/`, `log/` lama ikut terbawa | Jalankan `rm -rf build install log` lalu `colcon build` ulang |
| `apt` menampilkan error `404` | Indeks server apt sedang sinkronisasi | Abaikan jika paket sudah terpasang, atau ulangi `sudo apt update` |
| `ros2: command not found` | Environment ROS 2 belum dimuat | Jalankan `source /opt/ros/jazzy/setup.bash` |
| `Package 'coast_guard_sim' not found` | Overlay workspace belum aktif | Jalankan `source install/setup.bash` di root repositori |
| HUD menampilkan `GATES` kurang dari `10` | Model Gazebo & kamera masih inisialisasi | Tunggu beberapa detik hingga HUD menampilkan `GATES: 10/10` |
| Simulasi berikutnya bentrok / macet | Proses `gz` atau `rviz2` sebelumnya masih hidup | Bersihkan dengan `pkill -9 -f "gz\|rviz\|ros2"` |

</details>

---

## VIII. Pusat Dokumentasi & Peta Repositori

| Dokumen | Cakupan Teknis | Tautan |
| :--- | :--- | :--- |
| **Laporan Resmi PDF** | Dokumen lengkap Project-1 (25 halaman, format resmi Polibatam) | [**`docs/LAPORAN_PROJEK_1.pdf`**](docs/LAPORAN_PROJEK_1.pdf) |
| **Arsitektur Sistem** | Detail node ROS 2, kontrak topik, URDF DT-14, SDF Gazebo, & firmware ESP32 | [**`docs/ARCHITECTURE.md`**](docs/ARCHITECTURE.md) |
| **Navigasi & Kendali** | Analisis HSV/ArUco, A*, Chaikin, Pure Pursuit, PID, kurva kecepatan, & FSM | [**`docs/NAVIGATION_AND_CONTROL.md`**](docs/NAVIGATION_AND_CONTROL.md) |
| **Panduan Simulasi** | Instalasi langkah demi langkah, variasi *launch*, display RViz2, & *troubleshooting* | [**`docs/SIMULATION_GUIDE.md`**](docs/SIMULATION_GUIDE.md) |
| **Pengujian & Hasil** | Log waktu, artefak capture, matriks kepatuhan, serta analisis & keterbatasan | [**`docs/TESTING_AND_RESULTS.md`**](docs/TESTING_AND_RESULTS.md) |

<details>
<summary><b>Lihat struktur direktori repositori</b></summary>

```text
RET502-Project1_Rizky_Putra/
├── README.md                              # Halaman utama dokumentasi proyek
├── start_robot.sh                         # Skrip pemicu /mission/command = "start"
├── .gitignore
├── docs/
│   ├── LAPORAN_PROJEK_1.pdf               # Laporan resmi Project-1 (25 halaman)
│   ├── ARCHITECTURE.md                    # Arsitektur ROS 2, URDF, SDF & jembatan ESP32
│   ├── NAVIGATION_AND_CONTROL.md          # Persepsi HSV/ArUco, A*, Chaikin, Pure Pursuit & FSM
│   ├── SIMULATION_GUIDE.md                # Instalasi, build colcon, mode launch & troubleshooting
│   ├── TESTING_AND_RESULTS.md             # Log waktu 83 s, artefak capture & evaluasi teknis
│   └── assets/                            # Banner SVG, diagram SVG, plot blueprint & tangkapan layar
├── firmware/
│   └── dt14_coast_guard_esp32/            # Firmware ESP32 (Motor L298N, IMU GY-25, 3 LED, UDP)
└── src/
    ├── robot_dt14/                        # Paket URDF, mesh STL & utilitas Digital Twin
    └── coast_guard_sim/                   # Paket world SDF, launch, node Python & tools
```

</details>

---

<div align="center">
  <sub><b>RET-502 Arsitektur Sistem Robot Cerdas</b> • Politeknik Negeri Batam • <b>Rizky Putra Ramadhan (4222411010)</b> • 2026</sub>
</div>
