# Checklist Operasional AGV v2 (Capstone Design ARASHI)

> **Pembaruan:** Desember 2026 (Sinkron dengan Arsitektur Clean Architecture v2)  
> **Target:** Pameran Capstone Design di Rektorat UNESA  
> **Dokumen Rujukan:** [Pusat Dokumentasi](README.md) · [Roadmap](roadmap.md) · [Panduan Operasional](05-operations.md)  
> *Keterangan: `[x]` berarti sudah terimplementasi dan terverifikasi; `[ ]` berarti masih perlu pengujian fisik di lapangan / venue.*

---

## 1. Fondasi Arsitektur Clean Architecture v2 (Kode & Unit Test)

- [x] **Paket `agv_interfaces` (100% Typed Topics — Tanpa ROS 2 Service):**
  - [x] Pesan persepsi: `LineObservation.msg`, `MarkerObservation.msg`.
  - [x] Pesan keselamatan & mode: `ControlMode.msg`, `ModeRequest.msg`, `SpeedLimits.msg`.
  - [x] Pesan gerak & misi: `MotionCommand.msg`, `MotionStatus.msg`, `MissionState.msg`.
- [x] **Paket `agv_bringup` (Single Source of Truth Config & Launch):**
  - [x] Konfigurasi terpusat: [`hardware.yaml`](../ros2_ws/src/agv_bringup/config/hardware.yaml), [`control.yaml`](../ros2_ws/src/agv_bringup/config/control.yaml), [`mission.yaml`](../ros2_ws/src/agv_bringup/config/mission.yaml), dan [`track_graph.yaml`](../ros2_ws/src/agv_bringup/config/track_graph.yaml).
  - [x] Launch files: [`agv_core.launch.py`](../ros2_ws/src/agv_bringup/launch/agv_core.launch.py), [`agv_full.launch.py`](../ros2_ws/src/agv_bringup/launch/agv_full.launch.py), dan opsional [`point_navigation.launch.py`](../ros2_ws/src/agv_bringup/launch/point_navigation.launch.py).
- [x] **Paket `agv_hardware` (Hardware & Sensor Fusion):**
  - [x] `camera_node`: Pembaca kamera USB V4L2 (`320x240 @ 30 FPS`, `YUYV`) $\to$ `/camera/image_raw` (`BEST_EFFORT`).
  - [x] `base_driver_node`: Serial non-blocking Mega (`/dev/ttyUSB0 @ 115200`), auto-reconnect `2.0 s`, idle heartbeat `C,0,0`.
  - [x] `imu_bridge_node`: Pembaca serial ESP32-S3 BNO055 (`/dev/ttyACM0`, auto-fallback) $\to$ `/imu/data` (`50 Hz`).
  - [x] `odometry_node`: Fusi encoder (`900 CPR`) + yaw IMU BNO055 (midpoint integration) $\to$ `/odom`, TF `odom -> base_link`, `/path`, dan `/robot_marker`.
- [x] **Paket `agv_perception` (Persepsi Visual Terpadu):**
  - [x] `vision_node`: 1× decode frame kamera $\to$ deteksi garis (Otsu + Moments + Wide ROI) ke `/perception/line` dan deteksi ArUco `DICT_4X4_50` PnP 3D ke `/perception/markers`.
- [x] **Paket `agv_control` (Safety Supervisor, Multiplexer, & Kontrol Gerak):**
  - [x] `agv_supervisor_node`: State machine mode (`IDLE`, `AUTO`, `MANUAL_JOY`, `MANUAL_WEB`, `ESTOP`), pemetaan tunggal gamepad Rexus Asta GX150 V2 (`GamepadMapper` auto-detect HID/XInput), dan publikasi latched `/agv/control_mode`.
  - [x] `cmd_vel_mux_node`: Multiplexer prioritas tunggal (`/cmd_vel_auto`, `/cmd_vel_joy`, `/cmd_vel_web` $\to$ `/cmd_vel`) dengan *asymmetric slew limiter* dan watchdog timeout (`800 ms`).
  - [x] `motion_controller_node`: PID garis, *coasting* 8 frame, *odometry creep*, dan manuver belok **LCTT** (berbasis yaw IMU + *Wide ROI* reacquire).
  - [x] `goal_follower_node` *(modul opsional)*: Navigasi titik-ke-titik (P2P) berbasis `/goal_pose` RViz2.
- [x] **Paket `agv_mission` (Navigasi Topologi Graf H):**
  - [x] `mission_node`: Perencana rute *Heading-Aware Dijkstra* (`graph_planner.py`), debounce 3 frame & *visited latch* (`route_manager.py`), *Dynamic Creep* ($\theta_{\text{pitch}} = 65^\circ$, $d_{\text{offset}} = 0.45\text{ m}$), serta FSM misi (`mission_fsm.py`).
- [x] **Firmware Arduino Mega 2560 (`firmware/`) & ESP32-S3 IMU (`firmware_imu/`):**
  - [x] Struktur Clean C++ Mega: `board_pins.h`, `robot_constants.h`, Pure C++ `lib/{kinematics,pid,protocol}`, `src/hal/{motor_driver,panel_io}`, dan `src/app/safety_fsm` (*level-triggered E-Stop* `D37`, watchdog serial `500 ms`).
  - [x] Firmware ESP32-S3 + BNO055 I2C (`GPIO8/9`, `100 kHz`, mode `IMUPLUS` 6-DOF, stream `50 Hz`, dual output `Serial` + `USBSerial`).
- [x] **Verifikasi Otomatis & Dokumentasi:**
  - [x] `make test-all` lulus penuh: **8/8 Unity C++ native tests** + **16/16 pytest ROS 2 tests**.
  - [x] `make build-all` lulus penuh: Mega firmware, ESP32-S3 IMU, 6 paket ROS 2, dan Svelte 5 frontend.
  - [x] Dokumentasi 100% Code-First lengkap ([`docs/01-architecture.md`](01-architecture.md) s.d. [`docs/05-operations.md`](05-operations.md)).

---

## 2. FASE 1: Validasi Gerak Motor, IMU, & Kalibrasi Odometri Fisik

- [x] **Validasi Arah Gerak Motor:**
  - [x] Perintah `/cmd_vel` linear positif memutar kedua roda maju (`LEFT_FORWARD_DIR = CW`, `RIGHT_FORWARD_DIR = CCW`).
  - [x] Verifikasi arah putar: `angular.z` positif berputar kiri (CCW), negatif kanan (CW).
- [x] **Kalibrasi Odometri Jalan Lurus:**
  - [x] Resolusi encoder tervalidasi pada **900 pulsa/putaran roda** (`30 PPR × 30 gearbox`).
  - [x] `wheel_diameter_m: 0.15` dan `wheel_separation_m: 0.48` tersinkronisasi antara [`robot_constants.h`](../firmware/include/robot_constants.h) dan [`hardware.yaml`](../ros2_ws/src/agv_bringup/config/hardware.yaml).
- [ ] **Verifikasi Fisik Ulang Pasca-Refaktor v2:**
  - [ ] Uji lurus 2,00 m dan putar $360^\circ$ menggunakan `agv_core.launch.py` dengan fusi IMU BNO055 aktif (`use_imu: true`).
  - [ ] Konfirmasi polaritas yaw `/imu/data` (CCW = positif; jika terbalik set `invert_imu_yaw: true`).
  - [ ] Uji **E-Stop fisik level-triggered (`D37`)**: tekan E-Stop $\to$ motor berhenti instan $\to$ tekan `RESET` (`D42`) saat E-Stop masih tertekan (sistem wajib tetap terkunci di `EMERGENCY`) $\to$ lepas E-Stop $\to$ tekan `RESET` $\to$ `START` (`D40`).

---

## 3. FASE 2: Tuning Line Follower & Kontrol Manual

- [x] **Stabilitas Penglihatan Garis (`vision_node`):**
  - [x] ROI default `70%–90%` tinggi frame dan `20%–80%` lebar frame, dengan dukungan *Wide ROI* otomatis saat manuver belok.
  - [x] Glitch filter aktif (*coasting* `max_lost_frames: 8` frame).
- [x] **Tuning Parameter PID Garis (`motion_controller_node`):**
  - [x] Nilai dasar di [`control.yaml`](../ros2_ws/src/agv_bringup/config/control.yaml): $K_p = 0.4$, $K_i = 0.0$, $K_d = 0.06$, `max_acceleration: 0.10`.
- [ ] **Verifikasi Kontrol Manual Gamepad & Web:**
  - [ ] Uji Rexus Asta GX150 V2: tombol `Start` (`MANUAL`), `Back` (`IDLE`), `Y` (`AUTO`), `B` (`E-Stop ON`), `X` (`E-Stop OFF`), deadman `LB` (65%) & `RB` (100%).
  - [ ] Uji kontrol virtual joystick dari Web Dashboard (`MANUAL_WEB`) termasuk *failsafe timeout* `800 ms` saat tab browser ditutup.

---

## 4. FASE 3: Integrasi Persepsi ArUco & Approach-Creep-Stop

- [x] **Kalibrasi Kamera & Estimasi Pose 3D ArUco (`vision_node`):**
  - [x] Matriks intrinsik (`camera_matrix`) & distorsi untuk resolusi `320x240` tersimpan di [`control.yaml`](../ros2_ws/src/agv_bringup/config/control.yaml).
  - [x] Marker `DICT_4X4_50` ukuran `0.10 m` terdeteksi dan menghasilkan `distance_m` serta `lateral_offset_m`.
- [x] **Dynamic Creep & Debounce (`mission_node`):**
  - [x] Debounce `confirm_frames: 3`, *visited latch*, `center_tolerance_m: 0.05`, serta kompensasi geometri kamera (`camera_offset_m: 0.45`, `camera_pitch_deg: 65.0`).
- [ ] **Verifikasi Uji Fisik Approach & Stop di Lintasan:**
  - [ ] Verifikasi robot berhenti tepat di pusat poros roda di atas marker ArUco tanpa hentakan berlebih.
  - [ ] Konfirmasi transisi `/mission/state`: `NAVIGATING` $\to$ `APPROACHING` $\to$ `CREEPING` $\to$ `ARRIVED`.

---

## 5. FASE 4: Skenario Multi-Checkpoint & Navigasi Graf Topologi (CP1–CP6)

- [x] **Algoritma Graf Topologi & Manuver Belok:**
  - [x] Graf bentuk-H (`CP1`–`CP6` + simpang `101`, `102`) didefinisikan di [`track_graph.yaml`](../ros2_ws/src/agv_bringup/config/track_graph.yaml).
  - [x] *Heading-Aware Dijkstra* (`graph_planner.py`) mendukung pemilihan aksi `straight`, `left`, `right`, `u_turn`, dan `stop` (terverifikasi via unit test).
  - [x] Manuver belok berbasis yaw IMU + *Wide ROI* (`motion_controller_node`).
- [ ] **Uji Skenario Fisik End-to-End di Lintasan:**
  - [ ] Skenario 1: `CP1` $\to$ `CP3` (belok kanan di simpang `101` $\to$ lurus di `102` $\to$ berhenti di `CP3`).
  - [ ] Skenario 2: `CP3` $\to$ `CP6` (U-turn atau cabang kanan di `102` $\to$ berhenti di `CP6`).
  - [ ] Skenario 3: Pembatalan misi (`/mission/abort`) di tengah perjalanan $\to$ robot berhenti aman dan kembali ke `IDLE`.

---

## 6. FASE 5: Web IoT Dashboard v2 (FastAPI + Svelte 5)

- [x] **Backend Thin Gateway (`dashboard/backend/`):**
  - [x] FastAPI + WebSocket `/ws` (`main.py`, `ros_gateway.py`, `ws_hub.py`, `simulator.py`).
  - [x] Terhubung penuh ke **100% Typed Topics ROS 2** (`/agv/set_mode`, `/agv/set_estop`, `/agv/update_limits`, `/cmd_vel_web`, `/mission/goal`) dengan fallback otomatis ke *Offline Simulator*.
- [x] **Frontend Modular Svelte 5 (`dashboard/frontend/`):**
  - [x] State tunggal `stores/agv.svelte.js` + 7 komponen (`HeaderBar`, `TelemetryPanel`, `ControlDeck`, `WaypointPanel`, `TrackMap`, `LogConsole`, `ConfigModal`).
  - [x] Build produksi (`npm run build`) lulus dengan 0 warning ke `dashboard/backend/static/`.
- [ ] **Uji Lapangan Jaringan Wi-Fi Lokal:**
  - [ ] Akses `http://<IP-RPi>:8000` dari laptop/tablet operator pada jaringan Wi-Fi pameran dengan latensi ping $< 50\text{ ms}$.
  - [ ] Uji kirim target waypoint (`CP1`–`CP6`), ubah batas kecepatan (`ConfigModal`), dan aktifkan E-Stop dari browser secara real-time.

---

## 7. FASE 6: Deployment Autostart & Gladi Bersih Venue (Rektorat UNESA)

- [x] **Infrastruktur Deployment:**
  - [x] Master launch file 1 perintah: `ros2 launch agv_bringup agv_full.launch.py`.
  - [x] Skrip autostart `systemd`: [`deploy/systemd/install_autostart.sh`](../deploy/systemd/install_autostart.sh) (`agv-ros.service` & `agv-dashboard.service`).
- [ ] **Adaptasi Lingkungan Venue:**
  - [ ] Uji deteksi garis dan ArUco di bawah pencahayaan aula pameran (antisipasi silau lantai mengilap).
  - [ ] Uji ketahanan baterai untuk 5–10 siklus demo berturut-turut; siapkan baterai cadangan dan charger.
  - [ ] Pemasangan `install_autostart.sh` di Raspberry Pi 5 dan uji *cold reboot* (robot + dashboard aktif otomatis tanpa SSH).
  - [ ] **Code Freeze:** Hentikan perubahan kode besar minimal H-3 sebelum pameran.
