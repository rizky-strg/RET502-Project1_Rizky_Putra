<div align="center">

<img src="docs/assets/banner.svg" alt="DT-14 Coast Guard ASV — Autonomous Differential-Drive Navigation" width="100%"/>

<br/>

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-0F1F3D?style=for-the-badge&logo=ros&logoColor=38BDF8)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-1E293B?style=for-the-badge&logo=gazebo&logoColor=F59E0B)](https://gazebosim.org/)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04_LTS-2D1B2E?style=for-the-badge&logo=ubuntu&logoColor=F97316)](https://ubuntu.com/)
[![OpenCV](https://img.shields.io/badge/OpenCV-HSV_%2B_ArUco-1E1B4B?style=for-the-badge&logo=opencv&logoColor=A78BFA)](https://opencv.org/)
[![ESP32](https://img.shields.io/badge/ESP32-Digital_Twin-3B0D12?style=for-the-badge&logo=espressif&logoColor=F87171)](firmware/dt14_coast_guard_esp32/dt14_coast_guard_esp32.ino)

<p>
  <a href="#-ringkasan-eksekutif"><b>Ringkasan</b></a> •
  <a href="#-arena--visualisasi-langsung"><b>Arena & Visualisasi</b></a> •
  <a href="#-arsitektur-sistem"><b>Arsitektur</b></a> •
  <a href="#-stack-navigasi--kendali"><b>Navigasi & Kendali</b></a> •
  <a href="#-quick-start"><b>Quick Start</b></a> •
  <a href="#-hasil-pengujian"><b>Hasil Pengujian</b></a> •
  <a href="#-pusat-dokumentasi"><b>Dokumentasi & PDF</b></a>
</p>

</div>

---

## Ringkasan Eksekutif

Repositori ini mendokumentasikan implementasi penuh **Project-1** pada mata kuliah **Arsitektur Sistem Robot Cerdas (`RET-502`)** di **Politeknik Negeri Batam**: sistem navigasi otonom robot *differential drive* **DT-14** pada arena **Coast Guard** ($6{,}0\text{ m} \times 6{,}0\text{ m}$) menggunakan **ROS 2 Jazzy**, **Gazebo Harmonic**, **RViz2**, dan **OpenCV**.

Robot bertugas menyelesaikan empat tahapan misi secara otonom penuh: bertolak dari posisi *start*, melintasi **10 pasang gerbang bola merah–hijau**, berhenti di samping **Objek 11 (Biru)** pada sisi **luar** lintasan sambil menyalakan **LED Biru** dan mengambil foto, bermanuver ke sisi **dalam** **Objek 12 (Hijau)** dengan **LED Hijau** menyala dan mengambil foto, lalu melakukan *docking* presisi di depan bola tengah **Objek 13 (Finish)** dengan **LED Merah** menyala.

| Waktu Misi Total | Gerbang Terlewati | Dimensi Arena | Frekuensi Kendali | Kepatuhan Misi |
| :---: | :---: | :---: | :---: | :---: |
| **`83 detik`** | **`10 / 10`** | **`6,0 × 6,0 m`** | **`20 Hz`** | **`100% Lulus`** |

### Identitas Proyek & Tim Pengembang

| Atribut | Keterangan |
| :--- | :--- |
| **Pemilik Repositori** | **Rizky Putra Ramadhan** (`4222411010` • GitHub: [`rizky-strg`](https://github.com/rizky-strg)) |
| **Anggota Tim** | **Hafis Maulana Saputra** (`4222411001`) &nbsp;•&nbsp; **Ardiono** (`4222411022`) |
| **Kelas / Mata Kuliah** | Robotika Malam A &nbsp;•&nbsp; Arsitektur Sistem Robot Cerdas (`RET-502`) |
| **Dosen Pengampu** | Bapak **Ryan Satria Wijaya** |
| **Institusi** | Program Studi Teknik Robotika, **Politeknik Negeri Batam** (2026) |

---

## Arena & Visualisasi Langsung

Seluruh koordinat gerbang dan objek berasal dari satu sumber kebenaran (*single source of truth*) pada [`src/coast_guard_sim/config/course.yaml`](src/coast_guard_sim/config/course.yaml), sehingga arena Gazebo Harmonic, *overhead detector*, perencana jalur A*, dan marker 3D RViz2 selalu konsisten.

<table align="center">
  <tr>
    <td align="center" width="44%">
      <img src="docs/assets/arena_map.png" alt="Peta Arena Simulasi 6x6 m dan Rute Misi 4 Tahap" width="100%"/>
      <br/><sub><b>Peta Arena 6 × 6 m & Rute Misi Berlawanan Jarum Jam</b><br/>Gerbang 1–3 (kanan) → 4–7 (atas) → 8–10 (kiri) → Objek 11 → 12 → Finish 13</sub>
    </td>
    <td align="center" width="56%">
      <img src="docs/assets/overhead_rviz.png" alt="Tampilan Kamera Overhead dan RViz2 saat Melewati Gerbang" width="100%"/>
      <br/><sub><b>Eksekusi Sinkron: Overhead Tactical HUD (Kiri) & RViz2 3D (Kanan)</b><br/>Jalur rencana kuning terpantau simultan saat robot melintasi gerbang sisi atas</sub>
    </td>
  </tr>
</table>

<details>
<summary><b>Lihat gambar soal referensi & lingkungan 3D Gazebo Harmonic</b></summary>
<br/>
<table align="center">
  <tr>
    <td align="center" width="45%">
      <img src="docs/assets/problem_track.png" alt="Lintasan pada Soal Project-1 RET-502" width="100%"/>
      <br/><sub><i>Lintasan acuan soal Project-1 (skala 1 satuan = 0,2 m; lapangan kiri)</i></sub>
    </td>
    <td align="center" width="55%">
      <img src="docs/assets/gazebo_field.png" alt="Lapangan Coast Guard di Gazebo Harmonic" width="100%"/>
      <br/><sub><i>Arena 46 model pada Gazebo Harmonic (ODE Δt = 0,004 s, velocity_decay bola = 100)</i></sub>
    </td>
  </tr>
</table>
</details>

---

## Arsitektur Sistem

Perangkat lunak disusun secara modular menjadi dua paket ROS 2: **`robot_dt14`** (model URDF & mesh robot) dan **`coast_guard_sim`** (dunia simulasi, persepsi HSV/ArUco, navigator A*, manajemen misi, *image capture*, marker RViz2, serta jembatan UDP ESP32 opsional).

<p align="center">
  <img src="docs/assets/system_architecture.png" alt="Diagram Arsitektur Sistem Robot DT-14 Coast Guard" width="94%"/>
</p>

```mermaid
flowchart LR
    GZ["Gazebo Harmonic<br/>DT-14 + Overhead Cam 1280×1280"] <-->|"ros_gz_bridge"| ROS["ROS 2 Jazzy Bus"]
    ROS -->|"/overhead_camera/image"| DET["object_detector.py<br/>Deteksi HSV Gerbang & Objek"]
    ROS -->|"/pose or /image"| POSE["gt_pose / aruco_tracker<br/>Lokalisasi Robot"]
    DET -->|"/objects/gates"| NAV["gate_navigator.py<br/>A* + Chaikin + Pure Pursuit + PID"]
    POSE -->|"/robot/pose_gt"| NAV
    NAV -->|"/cmd_vel"| ROS
    NAV -->|"/navigator/state & /planned_path"| VIZ["course_markers + RViz2 + image_capture"]
    VIZ -->|"/mission/event"| LOG["mission_manager.py"]
```

| Lapisan | Komponen Kunci | Spesifikasi Inti | Dokumentasi Rinci |
| :--- | :--- | :--- | :--- |
| **Simulasi & URDF** | `robot_ros.urdf`, `coast_guard_field.sdf` | Robot $0{,}422\text{ kg}$, $r=0{,}03445\text{ m}$, $L=0{,}166\text{ m}$, IMU $50\text{ Hz}$, ODE $0{,}004\text{ s}$ | [ARCHITECTURE.md](docs/ARCHITECTURE.md#3-spesifikasi-model-robot-dt-14-robot_rosurdf) |
| **Persepsi** | `object_detector.py`, `gt_pose.py`, `aruco_tracker.py` | Kamera $1280\times1280\text{ px}$ @ $10\text{ Hz}$, segmentasi HSV, ArUco `DICT_4X4_50` | [NAVIGATION_AND_CONTROL.md](docs/NAVIGATION_AND_CONTROL.md#1-persepsi-kamera-overhead-object_detectorpy--aruco_trackerpy) |
| **Navigasi & Misi** | `gate_navigator.py`, `course_lib.py`, `image_capture.py` | Loop $20\text{ Hz}$, inflasi $0{,}18\text{ m}$, replanning $>0{,}05\text{ m}$, auto-capture | [NAVIGATION_AND_CONTROL.md](docs/NAVIGATION_AND_CONTROL.md#3-perencanaan-jalur-a-grid-planner--chaikin-smoothing) |
| **Hardware (Opsional)** | `esp32_bridge.py`, `dt14_coast_guard_esp32.ino` | UDP Port `8888`/`8889`, Driver L298N, IMU GY-25, 3 LED status | [ARCHITECTURE.md](docs/ARCHITECTURE.md#5-dukungan-perangkat-keras--digital-twin-esp32-opsional) |

---

## Stack Navigasi & Kendali

Logika otonom utama berada di [`src/coast_guard_sim/scripts/gate_navigator.py`](src/coast_guard_sim/scripts/gate_navigator.py) dan menggabungkan empat pilar algoritma:

1. **Pemilihan Gerbang Berbasis Biaya Arah (*Greedy Cost*):**
   $$\text{cost} = d + 0{,}35 \cdot |\Delta\psi|$$
   Memilih gerbang terdekat yang selaras di depan haluan robot, bukan gerbang di belakangnya.
2. **Perencanaan Jalur A\* + *Chaikin Smoothing*:**
   Mengubah lapangan menjadi peta grid dengan **inflasi rintangan $0{,}18\text{ m}$** (menjaga jarak aman badan robot selebar $0{,}20\text{ m}$ pada celah gerbang $0{,}60\text{ m}$), dihaluskan dengan *Chaikin smoothing*, dan direncanakan ulang otomatis saat objek bergeser $>0{,}05\text{ m}$.
3. **Pure Pursuit (`0,35 m`) + PID + Modulasi Kecepatan Kontinu:**
   Kecepatan linier diturunkan mulus terhadap galat sudut hadap $\alpha$ menggunakan fungsi kosinus kuadrat sehingga belokan tetap halus tanpa berhenti total (*anti stop-and-spin*):
   $$v = v_{\text{cmd}} \cdot \max\left(0{,}12,\; \cos^2\left(\frac{\text{clamp}(\alpha, -\pi, \pi)}{2}\right)\right)$$
4. **Finite State Machine (8 State) & Kontrol LED:**
   Mengatur transisi `IDLE → GATES → OBJ_11 → OBJ_11_AT → OBJ_12 → OBJ_12_AT → FINISH → DONE` serta menyalakan **LED Biru**, **LED Hijau**, dan **LED Merah** sesuai fase misi.

<p align="center">
  <img src="docs/assets/velocity_profile.png" alt="Profil Kecepatan Linier terhadap Error Sudut Alpha" width="80%"/>
</p>

<p align="center">
  <img src="docs/assets/mission_timeline.svg" alt="Timeline Misi dan Status LED DT-14" width="98%"/>
</p>

---

## Quick Start

### 1. Clone & Build Workspace (Ubuntu 24.04 • ROS 2 Jazzy • Gazebo Harmonic)
> Pastikan nama folder proyek **tidak mengandung spasi** agar proses `colcon build` berjalan lancar.

```bash
cd ~
git clone https://github.com/rizky-strg/RET-502-Project-1.git
cd RET-502-Project-1
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot_dt14 coast_guard_sim
source install/setup.bash
```

### 2. Luncurkan Simulasi (Terminal 1)
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch coast_guard_sim sim.launch.py localization:=ground_truth
```
Tunggu hingga jendela **Gazebo**, **RViz2**, dan **Overhead Camera** terbuka serta HUD menampilkan `GATES: 10/10` dan `[READY]`.

### 3. Mulai Misi Robot (Terminal 2 atau tekan `ENTER` di Terminal 1)
```bash
chmod +x start_robot.sh
./start_robot.sh
```

<details>
<summary><b>Opsi peluncuran lanjutan, tampilan RViz2, & pemecahan masalah umum</b></summary>
<br/>

* **Mode Lokalisasi ArUco + Auto-Start:** `ros2 launch coast_guard_sim sim.launch.py localization:=aruco auto_start:=true`
* **Mode Kendali Manual (Teleop):** `ros2 launch coast_guard_sim sim.launch.py mode:=manual` + `ros2 run teleop_twist_keyboard teleop_twist_keyboard`
* **Digital Twin ESP32 Fisik:** `ros2 launch coast_guard_sim sim.launch.py use_esp32:=true esp32_ip:=192.168.0.50`
* **Membersihkan proses Gazebo/RViz setelah selesai:** `pkill -9 -f "gz|rviz|ros2"`

Panduan instalasi dependensi lengkap, tangkapan layar *build*, konfigurasi display RViz2, serta tabel *troubleshooting* tersedia di [**docs/SIMULATION_GUIDE.md**](docs/SIMULATION_GUIDE.md).

</details>

---

## Hasil Pengujian

Pengujian penuh (`22 Desember 2026`, mode `ground_truth`) membuktikan robot mampu menuntaskan seluruh lintasan dan inspeksi dalam **83 detik** tanpa kendali manual. Seluruh foto hasil inspeksi tersimpan otomatis di `~/coast_guard_captures/` (`hasil_capture_terbaru.png`, `capture_log.csv`, dan arsip `riwayat/`).

<p align="center">
  <img src="docs/assets/capture_result.png" alt="Hasil Capture Otomatis pada Objek 11 dan Objek 12" width="72%"/>
</p>

| Waktu | Detik ke- | Kejadian Misi | Indikator LED |
| :---: | :---: | :--- | :---: |
| `19:22:32` | `0 s` | Perintah `start` diterima — robot melintasi 10 gerbang bola | Mati |
| `19:23:33` | `61 s` | Berhenti di **sisi luar Objek 11 (Biru)** & menyimpan foto inspeksi | **Biru** |
| `19:23:42` | `70 s` | Berhenti di **sisi dalam Objek 12 (Hijau)** & menyimpan foto inspeksi | **Hijau** |
| `19:23:55` | `83 s` | **Docking presisi** di depan bola tengah **Objek 13 (Finish)** | **Merah** |

---

## Pusat Dokumentasi & Struktur Repositori

<details>
<summary><b>Lihat struktur lengkap direktori repositori</b></summary>

```text
RET-502-Project-1/
├── README.md                              # Halaman utama dokumentasi proyek
├── start_robot.sh                         # Skrip pemicu /mission/command = "start"
├── .gitignore
├── docs/
│   ├── LAPORAN_PROJEK_1.pdf               # Laporan resmi Project-1 (format PDF, 25 halaman)
│   ├── ARCHITECTURE.md                    # Arsitektur ROS 2, spesifikasi URDF, SDF & ESP32
│   ├── NAVIGATION_AND_CONTROL.md          # Persepsi HSV/ArUco, A*, Chaikin, Pure Pursuit & FSM
│   ├── SIMULATION_GUIDE.md                # Instalasi, build colcon, mode launch & troubleshooting
│   ├── TESTING_AND_RESULTS.md             # Log waktu, artefak capture, analisis & keterbatasan
│   └── assets/                            # Banner SVG, timeline SVG, diagram & screenshot uji
├── firmware/
│   └── dt14_coast_guard_esp32/            # Firmware ESP32 (UDP 8888/8889, L298N, GY-25, 3 LED)
└── src/
    ├── robot_dt14/                        # Paket URDF, mesh STL & utilitas Digital Twin
    └── coast_guard_sim/                   # Paket world SDF, launch, node Python & tools
```

</details>

| Dokumen | Fokus Bahasan | Tautan |
| :--- | :--- | :--- |
| **Laporan Resmi PDF** | Dokumen lengkap Project-1 (Cover, Kata Pengantar, Teori, Langkah Kerja, Pengujian, Penutup) | [docs/LAPORAN_PROJEK_1.pdf](docs/LAPORAN_PROJEK_1.pdf) |
| **Arsitektur Sistem** | Diagram node ROS 2, kontrak topik, URDF DT-14, parameter Gazebo & firmware ESP32 | [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) |
| **Navigasi & Kendali** | Formulasi matematis A*, Chaikin, Pure Pursuit, PID, kurva kecepatan & 8-state FSM | [docs/NAVIGATION_AND_CONTROL.md](docs/NAVIGATION_AND_CONTROL.md) |
| **Panduan Simulasi** | Instalasi Ubuntu 24.04/Jazzy, `colcon build`, variasi *launch*, RViz2 & *troubleshooting* | [docs/SIMULATION_GUIDE.md](docs/SIMULATION_GUIDE.md) |
| **Pengujian & Analisis** | Log eksperimen `83 s`, artefak *capture*, matriks kepatuhan tugas & evaluasi keterbatasan | [docs/TESTING_AND_RESULTS.md](docs/TESTING_AND_RESULTS.md) |

---

<div align="center">
  <sub><b>RET-502 Arsitektur Sistem Robot Cerdas</b> • Politeknik Negeri Batam • Rizky Putra Ramadhan (4222411010) • 2026</sub>
</div>
