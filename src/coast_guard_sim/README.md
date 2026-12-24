# coast_guard_sim — Lapangan simulasi Coast Guard untuk robot beroda `robot_dt14`

Gazebo Harmonic + RViz2 (ROS 2 Jazzy). Robot `robot_dt14` dipakai apa adanya (URDF tidak diubah).
Marker ArUco hanya ada di atas **robot**; lapangan tidak punya ArUco.

## Isi lapangan (skala 0,2 m per satuan gambar soal → 6 × 6 m)

| No. | Objek | Keterangan |
|---|---|---|
| 1–10 | Gerbang bola merah–hijau | jarak 0,60 m (robot 0,20 m), hijau di kanan arah jalan, bola punya collision |
| **11** | Objek **BIRU** persegi panjang (0,50 × 0,25 m, tinggi 0,12 m) | kiri-bawah; robot lewat di sisi **luar** loop, berhenti berdampingan → gambar diambil |
| **12** | Objek **HIJAU** persegi panjang (0,50 × 0,25 m, tinggi 0,12 m) | kiri-bawah; robot lewat di sisi **dalam** loop, berhenti berdampingan → gambar diambil |
| **13** | **3 BOLA BIRU** berjajar (utara-selatan) | **start & finish**: robot start di sisi **kanan**-nya, finish **tepat di depan bola tengah** (dari barat) |

Tidak ada garis lintasan yang digambar. Grid A–E × 1–5 mengikuti tampilan monitoring.

## Alur misi
1. Start di sisi kanan objek 13, menghadap utara.
2. Gerbang 1 → 10 (rute statis).
3. Objek 11 (biru): turun di sisi kiri, lewat di **luar**, berhenti berdampingan di **sisi bawah** objek (sisi panjang) → **gambar 1**.
4. Lurus ke timur menuju objek 12 (hijau): lewat di **dalam**, berhenti berdampingan di **sisi atas** objek (sisi panjang) → **gambar 2**.
5. Ke timur, berhenti tepat di depan bola tengah objek 13, menghadap bola → selesai.
(Arah loop berlawanan jarum jam; luar/dalam dihitung dari pusat lapangan, jadi tetap benar bila objek digeser.)

## Objek boleh digeser saat simulasi berjalan
Posisi objek 11–13 **dibaca dari kamera overhead** (segmentasi warna + bentuk), bukan dari file.
Geser/putar objek di Gazebo dengan tool *Translate/Rotate* → robot merencanakan ulang rute (A*
menghindari bola, dinding, dan objek lain) dan mendekati sisi objek di posisi barunya. RViz ikut bergeser.
Setelah berdampingan dan gambar terambil, robot berangkat LURUS mengikuti arah hadapnya menuju objek berikutnya (tanpa putar balik).
Objek yang sudah dikunjungi tidak diambil ulang. Jangan menggeser objek ke dalam bola/dinding atau berdempetan.

## Pemasangan
```bash
cd ~/aas_kel6_ws/aas_kel6
rm -rf src/coast_guard_sim build/coast_guard_sim install/coast_guard_sim
unzip -q ~/Unduhan/coast_guard_sim_v11.zip -d src/
colcon build --packages-select robot_dt14 coast_guard_sim
source install/setup.bash
```

## Menjalankan
```bash
ros2 launch coast_guard_sim sim.launch.py                         # otonom, pose dari ArUco robot
ros2 launch coast_guard_sim sim.launch.py localization:=ground_truth
ros2 launch coast_guard_sim sim.launch.py mode:=manual            # teleop, tanpa navigator
ros2 launch coast_guard_sim sim.launch.py auto_start:=false       # tunggu perintah start
```
Start manual: `ros2 topic pub --once /mission/command std_msgs/msg/String "{data: start}"`

## Gambar capture (lokasi: `~/coast_guard_captures/` = `/home/<user>/coast_guard_captures/`)
Diambil langsung begitu robot berdampingan dengan objek (jarak pusat ≤ 0,60 m dan navigator pada state
`OBJ_11_AT` / `OBJ_12_AT`). **Nama file tetap, dan ditimpa oleh run terbaru** setiap simulasi dijalankan:
```
objek11_biru_full.png    objek11_biru_crop.png       <- selalu hasil run TERAKHIR
objek12_hijau_full.png   objek12_hijau_crop.png
capture_log.csv          (satu baris per capture, bertambah tiap run)
hasil_capture_terbaru.png  (ringkasan 2 gambar, terbuka otomatis saat finish)
info_hasil_terbaru.txt     (JAM capture objek 11 & 12, jam run mulai & finish, posisi robot)
riwayat/<tanggal_jam-run-mulai>/                       <- arsip: SATU FOLDER PER RUN (nama folder = jam run mulai)
    11_biru_<jam>_full.png  11_biru_<jam>_crop.png  12_hijau_<jam>_full.png ...  hasil_capture_<jam>.png  info.txt
    (hanya 10 run terakhir disimpan: history_keep_runs; matikan arsip: keep_history:=false)
Aman dihapus kapan saja: `rm -rf ~/coast_guard_captures/riwayat` (dibuat ulang otomatis).
```
Menjalankan ulang misi tanpa menutup simulasi (perintah `start`) juga mereset dan memperbarui file.

**Saat robot FINISH**, kedua gambar digabung menjadi `hasil_capture_terbaru.png` (kiri objek 11 biru, kanan objek 12
hijau) dan **langsung dibuka** dengan penampil gambar bawaan (`xdg-open`). Matikan: parameter `open_on_finish:=false`
pada node `image_capture`. Bila tidak ada layar (headless) gambar tidak dibuka, hanya disimpan.
**Jam capture** (jam sebenarnya, bukan waktu simulasi) tertulis di: gambar `*_full.png` (baris kuning), dasar gambar `*_crop.png`,
setiap panel ringkasan, dan `info_hasil_terbaru.txt`. Panel/gambar yang bukan dari run ini ditandai merah **LAMA** di ringkasan,
jadi mudah membedakan hasil terbaru dan lama.
Juga dipublish ke `/mission/blue_image`, `/mission/green_image` (panel RViz) dan `/mission/event` (JSON).

## Topic penting
`/overhead_camera/image_raw` · `/aruco/debug_image` · `/robot/pose_aruco` · `/robot/pose_gt` ·
`/objects/{blue,green,finish}` (posisi terdeteksi; finish = bola tengah + arah jajaran) · `/navigator/state` · `/mission/status` (JSON 7 tahap,
gerbang, SOG/COG) · `/mission/log` · `/cmd_vel`

## Konfigurasi
Semua di `config/course.yaml`: ukuran lapangan, jarak gerbang, posisi awal objek 11/12/13, ukuran objek,
ukuran/tinggi objek 11-12, sisi lewat (`side: outer|inner`), jumlah/jarak bola finish, celah finish (`finish.gap_m`), jarak berdampingan (`mission.side_gap_m`), kamera.
World SDF dibuat otomatis tiap launch.

## Catatan kalibrasi ArUco robot
Offset yaw marker dikalibrasi otomatis sekali saat robot diam di start (memakai ground truth), dan tekstur
ter-mirror dikompensasi otomatis. Untuk robot nyata: `auto_calibrate_yaw:=false` dan isi
`robot.marker_yaw_offset_deg`.

## Troubleshooting
* *Objek tidak terdeteksi* (log `Terdeteksi blue/green/finish` tidak muncul): cek warna di `HSV` pada
  `scripts/object_detector.py`; robot tetap jalan memakai posisi awal dari course.yaml.
* *Marker robot tidak terdeteksi*: lihat `/aruco/debug_image`; naikkan resolusi kamera di course.yaml.
* *Error mesh `model://robot_dt14/...`*: pastikan `robot_dt14` ikut di-build & di-source.
* *Berat di laptop*: turunkan `camera.width_px/height_px/update_rate_hz`.

## Status pengujian
Diuji di luar ROS (stub rclpy + gambar overhead sintetis, loop tertutup): 10 gerbang, deteksi objek, replanning
saat objek 11/12/13 digeser, 2 gambar berdampingan, finish di depan objek 13. Di Gazebo/RViz sungguhan sudah
terkonfirmasi: world, robot, bridge, mode `ground_truth`. Deteksi objek & mode ArUco di Gazebo asli belum dicoba.
