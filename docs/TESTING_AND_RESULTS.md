<div align="center">

# Testing, Validation & Analysis

[![Back to README](https://img.shields.io/badge/←_Back_to-README-0F1F3D?style=for-the-badge)](../README.md)
[![Simulation Guide](https://img.shields.io/badge/Prev-Simulation_Guide-1E3A5F?style=for-the-badge)](SIMULATION_GUIDE.md)
[![Full PDF Report](https://img.shields.io/badge/PDF-Laporan_Projek_1-B91C1C?style=for-the-badge)](LAPORAN_PROJEK_1.pdf)

</div>

---

## 1. Metodologi Pengujian

Pengujian dilaksanakan pada **22 Desember 2026** menggunakan mode lokalisasi `ground_truth` dengan tata letak 10 pasang gerbang dan objek 11–13 sesuai konfigurasi standar `src/coast_guard_sim/config/course.yaml`. Setiap kejadian penting beserta stempel waktunya direkam otomatis oleh node `image_capture.py` dan `mission_manager.py` ke dalam berkas `hasil_capture_terbaru.png`.

<p align="center">
  <img src="assets/mission_timeline.svg" alt="Timeline Telemetri dan Status LED Misi DT-14" width="96%"/>
</p>

---

## 2. Visualisasi Eksekusi & Hasil Capture Otomatis

### Tampilan Sinkron Kamera Overhead dan RViz2 saat Melewati Gerbang
Selama misi berlangsung, lintasan terencana (garis kuning) ditampilkan secara konsisten pada HUD kamera overhead maupun ruang 3D RViz2:

<p align="center">
  <img src="assets/overhead_rviz.png" alt="Kamera overhead dan RViz2 saat robot melewati gerbang sisi atas" width="92%"/>
</p>

### Hasil Capture Inspeksi Objek 11 (Biru) dan Objek 12 (Hijau)
Robot berhasil berhenti pada **sisi luar** Objek 11 pukul `19:23:33` dengan LED **Biru** menyala, kemudian bermanuver ke **sisi dalam** Objek 12 pukul `19:23:42` dengan LED **Hijau** menyala, dan mengakhiri misi di depan bola tengah Objek 13 pukul `19:23:55` dengan LED **Merah** menyala:

<p align="center">
  <img src="assets/capture_result.png" alt="Hasil capture otomatis di samping Objek 11 dan Objek 12" width="76%"/>
</p>

---

## 3. Log Waktu Pengujian & Artefak Capture

| No. | Waktu (WIB) | Detik ke- | State | Kejadian Misi | Status LED |
| :---: | :---: | :---: | :--- | :--- | :--- |
| 1 | `19:22:32` | `0 s` | `IDLE → GATES` | Perintah `start` diterima, robot mulai melintasi 10 gerbang | Mati |
| 2 | `19:23:33` | `61 s` | `OBJ_11_AT` | Robot berhenti berdampingan di sisi **luar** Objek 11 & mengambil foto | Biru |
| 3 | `19:23:42` | `70 s` | `OBJ_12_AT` | Robot berhenti berdampingan di sisi **dalam** Objek 12 & mengambil foto | Hijau |
| 4 | `19:23:55` | `83 s` | `DONE` | Robot *docking* presisi di depan bola tengah Objek 13 | **Merah** |

Seluruh dokumentasi pengujian tersimpan otomatis di `~/coast_guard_captures/`:

| Berkas / Direktori | Deskripsi |
| :--- | :--- |
| `objek11_biru_full.png`, `objek11_biru_crop.png` | Foto penuh & *crop* saat robot inspeksi di samping Objek 11 |
| `objek12_hijau_full.png`, `objek12_hijau_crop.png` | Foto penuh & *crop* saat robot inspeksi di samping Objek 12 |
| `hasil_capture_terbaru.png` | Ringkasan gabungan foto Objek 11 dan Objek 12 lengkap stempel waktu mulai & selesai |
| `capture_log.csv` | Log kronologis seluruh peristiwa *capture* |
| `riwayat/<tanggal_jam>/` | Arsip otomatis setiap sesi eksekusi |

---

## 4. Matriks Kepatuhan Terhadap Tugas Project-1

| No. | Kriteria Tugas Project-1 (RET-502) | Status | Verifikasi & Bukti |
| :---: | :--- | :---: | :--- |
| 1 | Membuat simulasi arsitektur robot dengan Gazebo dan ROS 2 | Lulus | Model DT-14 berjalan pada Gazebo Harmonic, dikendalikan 8+ node ROS 2 Jazzy |
| 2 | Melintas dari start sampai docking melewati seluruh rintangan | Lulus | 10/10 gerbang dilewati, Objek 11 (luar) & 12 (dalam) diinspeksi, docking di Objek 13 |
| 3 | Memvisualisasikan pergerakan robot menggunakan RViz | Lulus | `RobotModel`, `TF`, `MarkerArray`, `Path` kuning, dan `Image` HUD aktif di RViz2 |
| 4 | Berhenti di samping objek & menyalakan LED sesuai warna | Lulus | LED Biru di Objek 11 (`61 s`), Hijau di Objek 12 (`70 s`), Merah saat Finish (`83 s`) |
| 5 | Dokumentasi lengkap & laporan resmi dalam format PDF | Lulus | Dokumentasi GitHub lengkap + [`LAPORAN_PROJEK_1.pdf`](LAPORAN_PROJEK_1.pdf) |

---

## 5. Analisis Performa & Keterbatasan

### Analisis Distribusi Waktu Tempuh (`83 s`)
* **Fase Gerbang (`0 – 61 s`, ~73% total waktu):** Menempuh tiga sisi lapangan ($6\times6\text{ m}$) melalui 10 pasang gerbang dengan modulasi kecepatan kosinus kuadrat sehingga aman dan mulus di tikungan.
* **Fase Inspeksi & Finish (`61 – 83 s`):** Perpindahan dari Objek 11 ke Objek 12 hanya memerlukan **9 detik**, dan menuju docking Objek 13 memerlukan **13 detik**. Hal ini menunjukkan robot tidak menunggu penuh `dwell_timeout_s = 5 s` karena segera melanjutkan misi begitu berkas foto berhasil disimpan oleh `image_capture.py`.
* **Keamanan Jalur:** Radius inflasi rintangan **$0{,}18\text{ m}$** menjaga tepi badan robot tetap aman terhadap bola gerbang tanpa menutup celah gerbang selebar **$0{,}60\text{ m}$**.

### Keterbatasan Pengujian Saat Ini & Pengembangan Lanjutan
1. **Validasi Statistik Multi-Run:** Pengujian terdokumentasi di laporan baru berupa satu siklus penuh (`83 s`); pengujian berulang (*multi-run*) dengan variasi pergeseran bola acak diperlukan untuk mengukur tingkat keberhasilan statistik secara kuantitatif.
2. **Ketergantungan pada Mode Ground Truth:** Pengujian utama memakai `/robot/pose_gt` yang bebas derau (*noise*). Pada skenario `localization:=aruco` maupun robot fisik, estimasi pose dipengaruhi oleh pencahayaan ruangan dan distorsi optik kamera.
3. **Integrasi Robot Fisik (ESP32):** *Firmware* `dt14_coast_guard_esp32.ino` dan `esp32_bridge.py` telah disiapkan pada repositori, dan siap diuji pada lintasan fisik pada tahap pengembangan berikutnya.
