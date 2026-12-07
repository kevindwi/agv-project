# 05. Panduan Operasional, Node Mandiri, & Troubleshooting

Dokumen ini adalah panduan operasional harian untuk membangun (*build*), menguji (*test*), menjalankan seluruh sistem maupun **menjalankan setiap dari 11 node ROS 2 secara mandiri**, mengoperasikan dashboard web (online & offline), memasang *autostart* `systemd`, serta menelusuri gangguan berlapis.

---

## 1. Prasyarat Sistem

| Komponen | Versi / Paket | Keterangan |
| :--- | :--- | :--- |
| OS & ROS 2 | Ubuntu 24.04 + **ROS 2 Jazzy Jalisco** | `/opt/ros/jazzy/setup.bash` + `ros-jazzy-joy`, `python3-colcon-common-extensions` |
| Python | Python 3.12+ | `pyserial`, `opencv-python`, `numpy`, `pyyaml`, `pytest`, `fastapi`, `uvicorn`, `psutil` |
| Firmware | PlatformIO CLI (`pio`) | Untuk kompilasi & unit test Arduino Mega 2560 & ESP32-S3 |
| Web Frontend | Node.js 20+ & npm | Untuk build Svelte 5 + Vite |
| Izin Linux | Grup `dialout`, `video`, `input` | `sudo usermod -aG dialout,video,input $USER` (re-login setelahnya) |

---

## 2. Perintah Build & Unit Test (`Makefile`)

Root repositori menyediakan [`Makefile`](../Makefile) terpadu untuk memvalidasi seluruh lapisan:

```bash
# Jalankan seluruh unit test (8 test C++ firmware native + 16 test pytest ROS 2)
make test-all

# Build seluruh komponen (Mega firmware + ESP32 IMU + ROS 2 workspace + Svelte frontend)
make build-all

# Target individual:
make test-firmware     # pio test -e native (di firmware/)
make build-firmware    # pio run -e megaatmega2560 (di firmware/)
make build-imu         # pio run (di firmware_imu/)
make build-ros         # colcon build --symlink-install (di ros2_ws/)
make test-ros          # pytest pada 4 package Python ROS 2
make build-web         # npm run build (di dashboard/frontend/)
```

**Upload Firmware ke Mikrokontroler:**
```bash
# Upload Arduino Mega 2560 (melalui port USB-B pemrograman)
cd firmware && pio run -e megaatmega2560 -t upload

# Upload ESP32-S3 + BNO055
cd firmware_imu && pio run -t upload
```

---

## 3. Menjalankan Sistem via Launch File

Selalu *source* environment ROS 2 dan workspace terlebih dahulu:
```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
```

| Launch File | Isi Node | Kapan Digunakan |
| :--- | :--- | :--- |
| [`agv_core.launch.py`](../ros2_ws/src/agv_bringup/launch/agv_core.launch.py) | `camera_node`, `base_driver_node`, `imu_bridge_node`, `odometry_node`, `joy_node` | Pengujian hardware, kalibrasi odometri/IMU, pengecekan kamera |
| [`agv_full.launch.py`](../ros2_ws/src/agv_bringup/launch/agv_full.launch.py) | Semua node `agv_core` + `vision_node`, `agv_supervisor_node`, `cmd_vel_mux_node`, `motion_controller_node`, `mission_node` | **Operasi produksi utama** (manual & otonom topologi) |
| [`point_navigation.launch.py`](../ros2_ws/src/agv_bringup/launch/point_navigation.launch.py) | `goal_follower_node` + `rviz2` (opsional) | Mode opsional navigasi titik-ke-titik (P2P) berbasis `/goal_pose` |

```bash
# Menjalankan stack lengkap (default: IMU aktif, Gamepad aktif)
ros2 launch agv_bringup agv_full.launch.py

# Menjalankan tanpa IMU atau tanpa gamepad
ros2 launch agv_bringup agv_full.launch.py use_imu:=false use_joy:=false

# Menjalankan hanya lapisan hardware
ros2 launch agv_bringup agv_core.launch.py

# Menjalankan mode opsional P2P (setelah agv_core + supervisor + mux berjalan)
ros2 launch agv_bringup point_navigation.launch.py use_rviz:=true
```

---

## 4. Menjalankan Setiap Node Secara Mandiri (11 Node)

Untuk debugging terisolasi, kalibrasi sensor, atau pengujian satu modul saja tanpa menyalakan seluruh robot, setiap node dapat dijalankan mandiri menggunakan `ros2 run` dengan `--params-file` yang sesuai.

Set variabel jalur konfigurasi sekali di terminal agar perintah lebih ringkas:
```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
CFG=ros2_ws/src/agv_bringup/config
```

### 4.1 Layer Hardware & Lokalisasi (`hardware.yaml`)

| # | Node | Perintah Mandiri |
| :-: | :--- | :--- |
| 1 | `camera_node` | `ros2 run agv_hardware camera_node --ros-args --params-file $CFG/hardware.yaml` |
| 2 | `base_driver_node` | `ros2 run agv_hardware base_driver_node --ros-args --params-file $CFG/hardware.yaml` |
| 3 | `imu_bridge_node` | `ros2 run agv_hardware imu_bridge_node --ros-args --params-file $CFG/hardware.yaml` |
| 4 | `odometry_node` | `ros2 run agv_hardware odometry_node --ros-args --params-file $CFG/hardware.yaml` |
| 5 | `joy_node` | `ros2 run joy joy_node --ros-args --params-file $CFG/hardware.yaml` |

**Contoh Uji Mandiri Layer Hardware:**
```bash
# Cek frame rate kamera & data encoder + IMU + odometri
ros2 topic hz /camera/image_raw
ros2 topic echo /agv/encoder_delta
ros2 topic echo /imu/data --field orientation
ros2 topic echo /odom --field pose.pose

# Uji kirim kecepatan langsung ke base_driver_node (hati-hati: roda akan berputar!)
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.10}, angular: {z: 0.0}}"
```

### 4.2 Layer Persepsi (`control.yaml`)

| # | Node | Perintah Mandiri |
| :-: | :--- | :--- |
| 6 | `vision_node` | `ros2 run agv_perception vision_node --ros-args --params-file $CFG/control.yaml` |

**Contoh Uji Mandiri Layer Persepsi** *(butuh `camera_node` aktif)*:
```bash
# Pantau hasil deteksi garis dan marker ArUco
ros2 topic echo /perception/line
ros2 topic echo /perception/markers

# Uji aktifkan Wide ROI secara manual
ros2 topic pub --once /perception/wide_roi std_msgs/msg/Bool "{data: true}"
```

### 4.3 Layer Supervisor, Multiplexer, & Kontrol Gerak (`control.yaml`)

| # | Node | Perintah Mandiri |
| :-: | :--- | :--- |
| 7 | `agv_supervisor_node` | `ros2 run agv_control agv_supervisor_node --ros-args --params-file $CFG/control.yaml` |
| 8 | `cmd_vel_mux_node` | `ros2 run agv_control cmd_vel_mux_node --ros-args --params-file $CFG/control.yaml` |
| 9 | `motion_controller_node` | `ros2 run agv_control motion_controller_node --ros-args --params-file $CFG/control.yaml` |
| 10 | `goal_follower_node` *(opsional)* | `ros2 run agv_control goal_follower_node --ros-args --params-file $CFG/control.yaml` |

**Contoh Uji Mandiri Layer Kontrol:**
```bash
# Pantau mode aktif (latched) dan output multiplexer
ros2 topic echo /agv/control_mode
ros2 topic echo /cmd_vel

# Uji ganti mode ke AUTO lalu kirim perintah ikuti garis ke motion_controller_node
ros2 topic pub --once /agv/set_mode agv_interfaces/msg/ModeRequest "{mode: 1, manual_source: 255}"
ros2 topic pub --once /motion/command agv_interfaces/msg/MotionCommand "{command_id: 1, command: 1, target_distance_m: 0.0, use_slow_speed: false}"
ros2 topic echo /motion/status

# Uji P2P goal_follower_node (kirim target 1.0 m di depan)
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'odom'}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

### 4.4 Layer Misi Topologi (`mission.yaml` + `track_graph.yaml`)

| # | Node | Perintah Mandiri |
| :-: | :--- | :--- |
| 11 | `mission_node` | `ros2 run agv_mission mission_node --ros-args --params-file $CFG/mission.yaml -p graph_config_path:=$CFG/track_graph.yaml` |

**Contoh Uji Mandiri Layer Misi:**
```bash
# Pantau status misi dan perintah gerak yang diterbitkan
ros2 topic echo /mission/state
ros2 topic echo /motion/command

# Kirim tujuan ke CP3 lalu batalkan jika diperlukan
ros2 topic pub --once /mission/goal std_msgs/msg/Int32 "{data: 3}"
ros2 topic pub --once /mission/abort std_msgs/msg/Empty "{}"
```

> [!TIP]
> Anda dapat menimpa parameter apa pun langsung di CLI saat menjalankan node mandiri, misalnya mengganti port serial:
> `ros2 run agv_hardware base_driver_node --ros-args --params-file $CFG/hardware.yaml -p serial_port:=/dev/ttyUSB1`

---

## 5. Menjalankan Web Dashboard (Online & Simulasi Offline)

### 5.1 Mode Produksi (Terhubung ke ROS 2)
```bash
# 1. Pastikan frontend sudah di-build ke dashboard/backend/static/
make build-web

# 2. Source ROS 2 lalu jalankan FastAPI gateway
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
cd dashboard/backend
uvicorn main:app --host 0.0.0.0 --port 8000
```
Buka browser pada `http://<ip-rpi>:8000`.

### 5.2 Mode Simulasi Offline (Tanpa ROS 2 / Di Laptop Dev)
Jika `rclpy` tidak terdeteksi di lingkungan Python, [`dashboard/backend/main.py`](../dashboard/backend/main.py) otomatis mengaktifkan [`OfflineSimulator`](../dashboard/backend/simulator.py):
```bash
cd dashboard/backend
uvicorn main:app --host 0.0.0.0 --port 8000 --reload
```
Untuk pengembangan UI dengan *hot-reload* Vite:
```bash
cd dashboard/frontend
npm run dev   # Proxy WebSocket otomatis ke localhost:8000
```

---

## 6. Deployment Autostart (`systemd`)

Unit layanan tersedia di [`deploy/systemd/`](../deploy/systemd/) (`agv-ros.service` dan `agv-dashboard.service`).

```bash
# Instalasi & aktivasi otomatis saat boot
bash deploy/systemd/install_autostart.sh

# Cek status layanan
sudo systemctl status agv-ros.service agv-dashboard.service

# Pantau log real-time
journalctl -u agv-ros.service -f
journalctl -u agv-dashboard.service -f

# Restart / hentikan layanan saat maintenance
sudo systemctl restart agv-ros.service agv-dashboard.service
sudo systemctl stop agv-ros.service agv-dashboard.service
```

---

## 7. Panduan Troubleshooting Berlapis

| Gejala | Lapisan | Kemungkinan Penyebab | Tindakan Perbaikan |
| :--- | :--- | :--- | :--- |
| Motor tidak berputar saat perintah dikirim | Hardware / Mega | E-Stop fisik (`D37`) masih aktif/kabel NC putus, atau belum tekan `START` (`D40`) | Cek tombol E-Stop, tekan `RESET` (`D42`) lalu `START` (`D40`), pantau `Serial` USB Mega |
| `/cmd_vel` selalu `0.0` walau gamepad digerakkan | Kontrol | Mode masih `IDLE`/`ESTOP`, sumber manual `WEB`, atau tombol deadman `LB`/`RB` tidak ditahan | Cek `ros2 topic echo /agv/control_mode`; tekan `Start` di gamepad, tahan `LB`/`RB` |
| `/agv/encoder_delta` tidak muncul | Hardware | Port `/dev/ttyUSB0` salah, izin grup `dialout` belum ada, atau kabel TX/RX tertukar | Cek `ls -l /dev/ttyUSB*`, cek `groups`, pastikan `TX1(D18)` ↔ `RX` adapter |
| `/imu/data` kosong atau yaw tidak berubah | IMU | ESP32-S3 di `/dev/ttyACM1`, kabel I2C SDA/SCL (`GPIO8/9`) longgar | Cek log `imu_bridge_node`, kirim `R` ke serial ESP32 atau cek alamat `0x28`/`0x29` |
| Belok otonom berputar ke arah sebaliknya | Lokalisasi | Polaritas yaw IMU terbalik terhadap konvensi CCW | Set `invert_imu_yaw: true` di [`hardware.yaml`](../ros2_ws/src/agv_bringup/config/hardware.yaml) |
| Garis tidak terdeteksi / sering `LINE_LOST` | Persepsi | Pencahayaan terlalu gelap/silau atau ROI terlalu sempit | Lihat `/line_tracker/debug_image` di RViz2/rqt; sesuaikan `roi_*_ratio` di [`control.yaml`](../ros2_ws/src/agv_bringup/config/control.yaml) |
| Marker ArUco terbaca tapi robot berhenti terlalu jauh/dekat | Misi | `camera_offset_m` (`0.45`) atau `camera_pitch_deg` (`65.0`) tidak sesuai fisik | Ukur ulang jarak kamera ke poros roda & sudut pitch, perbarui [`mission.yaml`](../ros2_ws/src/agv_bringup/config/mission.yaml) |
| Dashboard menampilkan *"Mode simulasi offline"* di RPi | Dashboard | `uvicorn` dijalankan tanpa `source /opt/ros/jazzy/setup.bash` & `install/setup.bash` | Pastikan `source` ROS 2 dijalankan sebelum `uvicorn` (otomatis jika via `agv-dashboard.service`) |
