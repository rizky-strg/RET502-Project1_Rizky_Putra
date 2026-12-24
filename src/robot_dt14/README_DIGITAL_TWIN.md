# Robot DT14 — AAS Kelompok 6

Package utama untuk lapangan 1,80 × 1,30 m yang diukur dari pusat AprilTag ID 1 ke pusat AprilTag ID 2.

## Konsep

- ID 1: kiri atas map `(0.00, 1.30)`.
- ID 2: kanan bawah map `(1.80, 0.00)`.
- ID 3: pose robot.
- Target putih: HSV + filter bentuk lingkaran.
- Lima balok merah 31 × 5 × 5 cm: HSV + contour + rotated rectangle.
- Grid A*: 180 × 130 sel pada resolusi 0,01 m.
- Gazebo origin: `(-0.90, -0.65)` terhadap map.

## Output vision

```text
/vision/robot_pose
/actual_odom
/vision/target_pose
/vision/obstacle_poses
/vision/occupancy_grid
/vision/debug_image
/vision/markers
```

## Menjalankan

Dari root workspace:

```bash
./build_clean.sh
./launch_clean.sh
```

Untuk real closed-loop:

```bash
./run_real_closed_loop.sh
```

Default ESP32 adalah `192.168.0.50` port `8888`.

## Tuning HSV

Edit `config/digital_twin.yaml`. Rentang merah saat ini masih placeholder sampai frame kamera overhead real tersedia.
