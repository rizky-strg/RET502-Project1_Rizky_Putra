<div align="center">

# Navigation, Perception & Control Stack

[![Back to README](https://img.shields.io/badge/←_Back_to-README-0F1F3D?style=for-the-badge)](../README.md)
[![Architecture](https://img.shields.io/badge/Prev-Architecture-1E3A5F?style=for-the-badge)](ARCHITECTURE.md)
[![Simulation Guide](https://img.shields.io/badge/Next-Simulation_Guide-1E3A5F?style=for-the-badge)](SIMULATION_GUIDE.md)

</div>

---

## 1. Persepsi Kamera Overhead (`object_detector.py` & `aruco_tracker.py`)

Citra beresolusi $1280 \times 1280\text{ px}$ ($10\text{ Hz}$) dari kamera overhead dikonversi dari ruang warna **RGB** ke **HSV (*Hue, Saturation, Value*)** karena pemisahan komponen warna, kepekatan, dan kecerahan jauh lebih tahan terhadap variasi pencahayaan.

* **Deteksi Gerbang & Objek:** `object_detector.py` mengekstraksi klaster piksel **merah**, **hijau**, dan **biru** untuk memetakan posisi 10 pasang bola gerbang (celah gerbang $0{,}60\text{ m}$, jari-jari bola $0{,}07\text{ m}$), kotak biru **Objek 11** ($0{,}50 \times 0{,}25 \times 0{,}12\text{ m}$), kotak hijau **Objek 12** ($0{,}50 \times 0{,}25 \times 0{,}12\text{ m}$), dan 3 bola biru **Objek 13** (jarak antar-bola $0{,}30\text{ m}$), lalu menerbitkannya ke `/objects/gates`.
* **Lokalisasi Pose Robot:** Mendukung dua mode sumber pose:
  1. `localization:=ground_truth` (`gt_pose.py` → `/robot/pose_gt`): Pose presisi dari plugin Gazebo untuk validasi algoritma navigasi murni.
  2. `localization:=aruco` (`aruco_tracker.py` → `/robot/pose_aruco`): Estimasi $(x, y, \psi)$ berbasis deteksi marker ArUco `DICT_4X4_50` berukuran $9\text{ cm}$ pada dek robot.

---

## 2. Pemilihan Gerbang Dinamis (*Greedy Cost Function*)

Pada fase `GATES`, `gate_navigator.py` memilih gerbang berikutnya yang belum dilewati dengan meminimalkan biaya gabungan jarak Euclidean dan selisih sudut hadap (*heading alignment cost*):

```python
d = math.hypot(tgt_pt[0] - x, tgt_pt[1] - y)
ang = math.atan2(tgt_pt[1] - y, tgt_pt[0] - x)
d_yaw = abs(wrap(ang - yaw))
cost = d + 0.35 * d_yaw
```

Penalti $0{,}35 \cdot |\Delta\psi|$ memastikan robot memprioritaskan gerbang yang berada di haluan depannya daripada berbalik tajam menuju gerbang di belakangnya.

---

## 3. Perencanaan Jalur (*A\* Grid Planner + Chaikin Smoothing*)

1. **Diskretisasi Peta Grid:** Arena $6{,}0\text{ m} \times 6{,}0\text{ m}$ dipetakan menjadi grid 2D oleh `GridPlanner` pada `course_lib.py`.
2. **Inflasi Keselamatan ($0{,}18\text{ m}$):** Setiap bola gerbang dan objek misi diperbesar sejauh **$0{,}18\text{ m}$** agar tepi terluar badan robot (setengah lebar $0{,}10\text{ m}$) memiliki ruang aman (*clearance*) memadai tanpa menutup celah gerbang ($0{,}60\text{ m}$).
3. **Pencarian Jalur Terpendek A\*:** Mengevaluasi fungsi biaya $f(n) = g(n) + h(n)$ dari pose robot menuju titik *approach* target dengan aturan ketat: bola merah di sisi kiri dan bola hijau di sisi kanan arah laju robot.
4. **Penghalusan Jalur (*Chaikin Smoothing*):** Mengubah poligon grid A* yang bersudut patah menjadi kurva halus sehingga lintasan nyaman diikuti pada `/navigator/planned_path`.
5. **Replanning Otomatis:** Jalur direncanakan ulang seketika apabila posisi bola atau objek bergeser lebih dari **`0.05 m`** (`replan_move_m`).

---

## 4. Pengikut Jalur & Modulasi Kecepatan Kontinu

Untuk menggerakkan robot diferensial ($r = 0{,}03445\text{ m}$, $L = 0{,}166\text{ m}$) mengikuti lintasan pada frekuensi loop **`20 Hz`**:

* **Pure Pursuit (`lookahead_m = 0.35 m`):** Robot membidik titik target pada kurva jalur sejauh $0{,}35\text{ m}$ di depan posisinya.
* **Pengendali PID Arah Hadap:** Menghitung kecepatan sudut $\omega(t)$ dari galat sudut hadap $\alpha$ dengan gain `pid_kp = 2.2`, `pid_ki = 0.25`, dan `pid_kd = 0.20` (dibatasi `w_max = 1.8 rad/s`).
* **Modulasi Kecepatan Linier (*Continuous Curvature Profiling*):** Menghindari gerakan patah *stop-and-spin* dan mencegah overshoot saat tikungan tajam melalui persamaan kosinus kuadrat:

$$v = v_{\text{cmd}} \cdot \max\left(0{,}12,\; \cos^2\left(\frac{\text{clamp}(\alpha, -\pi, \pi)}{2}\right)\right)$$

```python
cos_half = math.cos(clamp(alpha, -math.pi, math.pi) * 0.5)
heading_factor = cos_half * cos_half
v = v_cmd * max(0.12, heading_factor)
```

<p align="center">
  <img src="assets/rizky_control_response.png" alt="Modulasi Kecepatan Linier Kontinu dan Kinematika Roda Diferensial" width="96%"/>
</p>

| Kondisi Galat Sudut ($\alpha$) | Rasio Kecepatan ($v / v_{\text{cmd}}$) | Kecepatan pada $v_{\text{cmd}} = 0{,}30\text{ m/s}$ | Perilaku Robot |
| :---: | :---: | :---: | :--- |
| $\alpha = 0^\circ$ | $100\%$ | $0{,}300\text{ m/s}$ | Melaju lurus dengan kecepatan penuh |
| $\alpha = \pm 90^\circ$ | $50\%$ | $0{,}150\text{ m/s}$ | Menikung halus tanpa berhenti total |
| $\|\alpha\| \ge 139^\circ$ | $12\%$ (batas bawah) | $0{,}036\text{ m/s}$ | Merayap aman saat berputar balik tajam |

### Ringkasan Parameter Kendali (`gate_navigator.py`)

| Parameter | Nilai | Deskripsi |
| :--- | :---: | :--- |
| `v_max` | `0.30 m/s` | Kecepatan linier maksimum saat melewati 10 gerbang |
| `v_leg` | `0.25 m/s` | Kecepatan linier menuju Objek 11, Objek 12, dan Finish |
| `w_max` | `1.8 rad/s` | Batas kecepatan sudut maksimum |
| `lookahead_m` | `0.35 m` | Jarak titik bidik *Pure Pursuit* |
| `pid_kp / pid_ki / pid_kd` | `2.2 / 0.25 / 0.20` | Parameter PID pengarah sudut hadap |
| `dwell_timeout_s` | `5.0 s` | Batas waktu tunggu maksimum di samping objek inspeksi |
| `control_rate_hz` | `20.0 Hz` | Frekuensi eksekusi loop kendali navigasi |

---

## 5. State Machine Misi & Indikator LED

Urutan misi 4 tahap dikendalikan oleh *Finite State Machine* (8 state) yang sekaligus memicu `image_capture.py` dan mengontrol ketiga LED status:

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> GATES : /mission/command = "start"
    GATES --> OBJ_11 : 10/10 gerbang terlewati
    OBJ_11 --> OBJ_11_AT : Sejajar sisi luar Objek 11 (Biru)
    OBJ_11_AT --> OBJ_12 : Foto tersimpan / dwell ≤ 5s
    OBJ_12 --> OBJ_12_AT : Sejajar sisi dalam Objek 12 (Hijau)
    OBJ_12_AT --> FINISH : Foto tersimpan / dwell ≤ 5s
    FINISH --> DONE : Tiba di depan bola tengah Objek 13
    DONE --> [*]
```

| No. | State | Perilaku Robot | Aksi Tambahan | Status LED |
| :---: | :--- | :--- | :--- | :--- |
| 1 | `IDLE` | Diam di sisi kanan Objek 13 ($X=5{,}08\text{ m}, Y=0{,}68\text{ m}$, $\text{HDG } 090^\circ$) | Menunggu perintah `start` | Mati |
| 2 | `GATES` | Melewati 10 pasang gerbang (sisi kanan 1–3, atas 4–7, kiri 8–10) | Replanning dinamis A* | Mati |
| 3 | `OBJ_11` | Bergerak menuju sisi **luar** (*outer loop*) balok biru | — | Mati |
| 4 | `OBJ_11_AT` | Berhenti berdampingan dengan Objek 11 | Simpan foto `objek11_biru` | **Biru (`led_blue`)** |
| 5 | `OBJ_12` | Bergerak menuju sisi **dalam** (*inner loop*) balok hijau | — | Mati |
| 6 | `OBJ_12_AT` | Berhenti berdampingan dengan Objek 12 | Simpan foto `objek12_hijau` | **Hijau (`led_green`)** |
| 7 | `FINISH` | Menuju titik docking di depan bola tengah Objek 13 | — | Mati |
| 8 | `DONE` | Berhenti presisi menghadap Objek 13 | Misi selesai | **Merah (`led_red`)** |
