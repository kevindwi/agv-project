# Kontrak Antarmuka (Interface Contract)

Dokumen ini mendefinisikan protokol komunikasi serial MCU–SBC, kontrak topik ROS 2, konvensi satuan unit, serta protokol WebSocket Dashboard berdasarkan kode sumber aktual.

---

## 1. Protokol Komunikasi Serial MCU ↔ SBC

### 1.1 Arduino Mega 2560 ↔ Raspberry Pi 5 (`serial_bridge_node`)
- **Sumber kode:** `firmware/src/main.cpp`, `firmware/src/drivers/serial_parser.cpp`, `firmware/include/serial_parser.h`, `firmware/src/app/fsm.cpp`, `ros2_ws/src/agv_bringup/agv_bringup/serial_bridge_node.py`, `ros2_ws/src/agv_bringup/config/robot_params.yaml`.
- **Parameter tautan:**
  - Port SBC default: `/dev/ttyUSB0` (terhubung ke `Serial1` Arduino Mega).
  - Baud rate: `115200` bps, format standar `8N1`, mode baca non-blocking (`timeout=0` di `pyserial`).
  - Delimiter frame: karakter newline `\n` (`\r` diabaikan).
  - Panjang buffer penerima Mega: `48` byte (`char _buffer[48]` → maksimal `47` karakter per baris; baris lebih panjang ditandai `_discardLine = true` dan dibuang saat `\n`).

| Arah | Header | Format Frame | Field & Tipe | Satuan | Frekuensi |
|---|---|---|---|---|---|
| SBC → Mega | `C` | `C,<linear_x>,<angular_z>\n` | `linear_x` (`%.4f`), `angular_z` (`%.4f`) | `m/s`, `rad/s` | Event-driven saat `/cmd_vel` masuk; keepalive `C,0.0000,0.0000\n` tiap `150 ms` bila idle `> 250 ms` |
| Mega → SBC | `E` | `E,<left_ticks>,<right_ticks>\n` | `left_ticks` (`long`), `right_ticks` (`long`) | delta pulsa encoder per `100 ms` | `10 Hz` (`CONTROL_PERIOD_MS = 100 ms`) saat `AgvState::MOVING` & tidak timeout |

- **Status Checksum / CRC:** **Tidak menggunakan checksum CRC.**
  - Validasi pada `SerialParser::parseLine()` (Mega): memeriksa `line[0] == 'C' && line[1] == ','`, keberadaan tepat pemisah koma kedua, parsing `strtod()` tanpa sisa karakter, dan `isfinite(linear) && isfinite(angular)`.
  - Validasi pada `SerialBridgeNode` (SBC): memeriksa `len(fields) == 3 && fields[0] == "E"` dan konversi integer valid (`int()`).

---

### 1.2 ESP32-S3-WROOM-1 (BNO055) ↔ Raspberry Pi 5 (`imu_bridge_node`)
- **Sumber kode:** `firmware_imu/src/main.cpp`, `firmware_imu/include/config.h`, `firmware_imu/src/bno055.cpp`, `ros2_ws/src/agv_bringup/agv_bringup/imu_bridge_node.py`, `ros2_ws/src/agv_bringup/config/imu_params.yaml`.
- **Parameter tautan:**
  - Port SBC default: `/dev/ttyACM0` (auto-fallback ke `/dev/ttyACM1`, `/dev/ttyUSB1`; `/dev/ttyUSB0` tidak disentuh).
  - Baud rate: `115200` bps (`Serial` UART0 dan `USBSerial` HWCDC memancarkan frame identik secara serentak).
  - Delimiter frame: `\n` (`Serial.println()`).

| Arah | Header | Format Frame | Field & Tipe | Satuan | Frekuensi |
|---|---|---|---|---|---|
| ESP32 → SBC | `I` | `I,<qx>,<qy>,<qz>,<qw>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<calSys>,<calGyro>,<calAccel>\n` | `qx..qw` (`%.5f`), `gx..gz` (`%.5f`), `ax..az` (`%.4f`), `cal*` (`uint8` `0..3`) | quaternion (unitless), `rad/s`, `m/s²`, level kalibrasi | `50 Hz` (`PUBLISH_PERIOD_MS = 20 ms`) |
| ESP32 → SBC | `S` | `S,<STATUS_TEXT>\n` | Teks ASCII: `BNO055_READY,0x..`, `BNO055_RECONNECTED,0x..`, `ERR_BNO055_NOT_FOUND`, `I2C_SCAN:...`, `RESET_OK`, `ERR_NO_SENSOR` | — | Saat boot, reset, atau reconnect tiap `1000 ms` |
| SBC → ESP32 | `R` / `r` | `R` (karakter tunggal) | Memicu `imu.begin()` untuk reset referensi heading mode `IMUPLUS` | — | On-demand |

- **Status Checksum / CRC:** **Tidak menggunakan checksum CRC.**
  - Validasi pada `ImuBridgeNode._process_line()`: memeriksa prefix `I,`, minimal `11` field (field `11..13` opsional untuk log kalibrasi), konversi `float()`, serta normalisasi quaternion dengan syarat `norm >= 1e-4`.
  - Nilai kovarians yang ditetapkan pada `sensor_msgs/Imu`: `orientation_covariance` diagonal `0.001`, `angular_velocity_covariance` diagonal `0.002`, `linear_acceleration_covariance` diagonal `0.04`.

---

## 2. Konvensi Satuan Unit & Faktor Skala

| Besaran | Satuan di ROS 2 / Protokol | Faktor Skala / Rumus di Kode Sumber | Lokasi Sumber |
|---|---|---|---|
| Kecepatan linier (`linear.x`) | `m/s` (+ maju, − mundur) | `leftMps = linear - angular * 0.48 / 2`, `rightMps = linear + angular * 0.48 / 2` | `firmware/include/kinematics.h` |
| Kecepatan sudut (`angular.z`) | `rad/s` (+ kiri/CCW, − kanan/CW) | Sama di seluruh node ROS 2 & firmware | `turn_maneuver.py`, `odometry_node.py` |
| Encoder roda | `ticks` per `100 ms` | `900 ticks/rev` (`30 PPR × gear 30:1`), `metersPerTick = π × 0.15 / 900 ≈ 5.236×10⁻⁴ m/tick` | `firmware/include/config.h`, `odometry_node.py` |
| RPM motor di Dashboard | `RPM` | `rpm = ticks * (60.0 / (900.0 * 0.1)) = ticks * 0.6667` | `dashboard/backend/ros_bridge.py` |
| Quaternion BNO055 | Unitless (ternormalisasi) | `raw_int16 / 16384.0` (`2¹⁴ LSB`) | `firmware_imu/src/bno055.cpp` |
| Gyroscope BNO055 | `rad/s` | `(raw_int16 / 16.0) × (π / 180.0)` | `firmware_imu/src/bno055.cpp` |
| Linear Acceleration BNO055 | `m/s²` (tanpa gravitasi) | `raw_int16 / 100.0` | `firmware_imu/src/bno055.cpp` |
| Error garis (`LineDetector`) | Ternormalisasi `[-1.0, +1.0]` | `(cx_local - roi_width/2) / (roi_width/2)` (− kiri, + kanan) | `agv_navigation/line_detector.py` |
| Jarak & sudut ArUco | `meter` (`distance_m`), `derajat` (`camera_pitch_deg`) | `tvec.z` dari `solvePnP` dengan `marker_length_m = 0.10 m` | `aruco_detector_node.py`, `route_scenario.yaml` |
| Heading di Dashboard UI | `derajat` (`[0, 360)`) | `(270.0 + degrees(odom_yaw_rad)) % 360.0` (`270°` = Selatan/start CP1) | `dashboard/backend/ros_bridge.py` |

---

## 3. Kontrak Topik & Pesan ROS 2

### 3.1 Definisi Pesan Kustom (`agv_interfaces`)
- **`agv_interfaces/msg/ArucoDetection`:**
  ```text
  int32 id
  float32 distance_m
  ```
- **`agv_interfaces/msg/MissionState`:**
  ```text
  string state
  int32 current_waypoint
  ```

### 3.2 Daftar Topik ROS 2 Aktif

| Topik | Tipe Pesan | QoS | Publisher | Subscriber | Keterangan |
|---|---|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Pub: `RELIABLE`, `KEEP_LAST(1)`; Sub: `BEST_EFFORT`, `KEEP_LAST(1)` | `camera_node` (`30 Hz`, `320×240`) | `line_follower_node` (`15 Hz`), `aruco_detector_node` (`20 Hz`) | Frame BGR8 dari kamera USB V4L2 |
| `/aruco/detection` | `agv_interfaces/msg/ArucoDetection` | Default (`depth=10`) | `aruco_detector_node` | `mission_controller_node`, `agv_dashboard_bridge` | ID & jarak `tvec.z` (m) marker `DICT_4X4_50` |
| `/aruco/debug_image` | `sensor_msgs/msg/Image` | `depth=1` | `aruco_detector_node` (`10 Hz`) | Opsional (viewer) | Aktif hanya bila ada subscriber |
| `/agv/encoder_delta` | `std_msgs/msg/Int64MultiArray` | `depth=10` | `serial_bridge_node` (`10 Hz`) | `odometry_node`, `agv_dashboard_bridge` | `[left_ticks, right_ticks]` per `100 ms` |
| `/line_tracker/encoder_delta` | `std_msgs/msg/Int64MultiArray` | `depth=10` | `serial_bridge_node` | — (legacy) | Salinan kompatibilitas mundur `/agv/encoder_delta` |
| `/imu/data` | `sensor_msgs/msg/Imu` | `depth=20` | `imu_bridge_node` (`50 Hz`) | `odometry_node` | Orientasi quaternion, `angular_velocity`, `linear_acceleration` (`frame_id: base_link`) |
| `/odom` | `nav_msgs/msg/Odometry` | `depth=10` | `odometry_node` (`20 Hz` timer + event IMU/encoder) | `line_follower_node`, `mission_controller_node`, `goal_follower_node`, `agv_dashboard_bridge` | Pose & twist (`odom -> base_link`) |
| `/tf` | `tf2_msgs/msg/TFMessage` | Standar TF2 | `odometry_node` | RViz / `goal_follower_node` | Transformasi `odom -> base_link` |
| `/path` | `nav_msgs/msg/Path` | `depth=10` | `odometry_node` (`2 Hz`, maks. `10000` pose) | RViz | Jejak lintasan AGV |
| `/robot_marker` | `visualization_msgs/msg/MarkerArray` | `depth=10` | `odometry_node` | RViz | Visualisasi bodi & roda 3D robot |
| `/joy` | `sensor_msgs/msg/Joy` | Default (`depth=10`) | `joy_node` (`autorepeat 20 Hz`) | `agv_dashboard_bridge`, `joy_teleop_node` | Input mentah gamepad Rexus Asta GX150 V2 |
| `/cmd_vel_auto` | `geometry_msgs/msg/Twist` | `depth=10` | `line_follower_node` (pada `agv_full.launch.py`) | `cmd_vel_mux_node` | Perintah kecepatan mode otonom |
| `/cmd_vel_joy` | `geometry_msgs/msg/Twist` | `depth=10` | `agv_dashboard_bridge` / `joy_teleop_node` | `cmd_vel_mux_node` | Perintah kecepatan mode manual joystick |
| `/cmd_vel_web` | `geometry_msgs/msg/Twist` | `depth=10` | `agv_dashboard_bridge` | `cmd_vel_mux_node` | Perintah kecepatan mode manual tombol Web |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `depth=10` | `cmd_vel_mux_node` (dan fallback/E-Stop `agv_dashboard_bridge`) | `serial_bridge_node` | Perintah akhir menuju Arduino Mega |
| `/agv/control_mode` | `std_msgs/msg/String` | `depth=10` | `agv_dashboard_bridge` (on change + sync `1 Hz`) | `cmd_vel_mux_node` | Nilai valid: `IDLE`, `AUTO`, `MANUAL_JOY`, `MANUAL_WEB`, `ESTOP` |
| `/agv/max_speed` | `std_msgs/msg/Float32` | `depth=10` | `agv_dashboard_bridge` | `cmd_vel_mux_node` | Batas `linear.x` lintas mode (`0.05..3.0 m/s`) |
| `/agv/failsafe_timeout_ms` | `std_msgs/msg/Int32` | `depth=10` | `agv_dashboard_bridge` | `cmd_vel_mux_node` | Batas watchdog manual (`100..5000 ms`) |
| `/mission/goal` | `std_msgs/msg/Int32` | `depth=10` | `agv_dashboard_bridge` / CLI | `mission_controller_node` | ID checkpoint tujuan (`1..6` sesuai `track_graph.yaml`) |
| `/mission/control` | `std_msgs/msg/String` | `depth=10` | `mission_controller_node`, `agv_dashboard_bridge`, `joy_teleop_node` | `line_follower_node`, `mission_controller_node` | `FOLLOW`, `SLOW`, `STOP`, `ABORT`, `LEFT`, `RIGHT`, `TURN_LEFT`, `TURN_RIGHT`, `U_TURN` |
| `/mission/state` | `agv_interfaces/msg/MissionState` | `depth=10` | `mission_controller_node` (on change + `2 Hz`) | `agv_dashboard_bridge` | Status FSM misi & waypoint aktif/terakhir |
| `/line_follower/state` | `std_msgs/msg/String` | `depth=10` | `line_follower_node` | `mission_controller_node`, `agv_dashboard_bridge` | `FOLLOWING`, `SLOWING`, `COASTING`, `LINE_LOST`, `STOPPED`, `TURNING_LEFT`, `TURNING_RIGHT`, `TURNING_U`, `SEEKING_LINE`, `TURN_COMPLETE`, `TURN_FAILED` |
| `/line_follower/error` | `std_msgs/msg/Float32` | `depth=10` | `line_follower_node` | Opsional (monitoring) | `normalized_error` garis `[-1.0, +1.0]` |
| `/line_tracker/debug_image` | `sensor_msgs/msg/Image` | `depth=1` | `line_follower_node` (`10 Hz`) | Opsional (viewer) | Visualisasi ROI & centroid garis |
| `/goal_pose`, `/goal_follower/state`, `/goal_follower/active_goal_marker` | `PoseStamped`, `String`, `Marker` | `depth=10` | RViz / `goal_follower_node` | `goal_follower_node` / RViz | Hanya aktif pada `point_navigation.launch.py` |

---

## 4. Kontrak WebSocket Dashboard (`/ws`)

Endpoint: `ws://<host>:8000/ws` (atau `wss://` bila HTTPS), payload JSON.

### 4.1 Client (Frontend Svelte) → Server (FastAPI)

| `type` | Field Payload | Validasi / Efek di Server (`dashboard/backend/main.py`) |
|---|---|---|
| `ping` | `client_ts` (ms) | Server membalas `{"type": "pong", "client_ts": ...}` untuk hitung RTT latency |
| `estop` | `active` (`bool`) | Mengunci/melepas E-Stop; jika `true` mengirim `ESTOP`, `ABORT`, dan stop langsung ke `/cmd_vel` |
| `set_mode` | `mode` (`"IDLE" \| "MANUAL" \| "AUTO"`) | Mengubah mode; bila `IDLE`/`MANUAL` mengirim `ABORT` & stop lalu sinkron `/agv/control_mode` |
| `set_manual_source` | `source` (`"JOYSTICK" \| "WEB"`) | Memilih sumber kendali manual (default `"JOYSTICK"`), mereset target kecepatan, dan sinkron `/agv/control_mode` |
| `cmd_vel` | `linear` (`float`), `angular` (`float`) | Diterima hanya bila `mode == "MANUAL" && manual_source == "WEB" && !estop`; clamp `linear ∈ [-max_speed, max_speed]`, `angular ∈ [-1.5, 1.5]` |
| `heartbeat` | — | Memperbarui `state.last_cmd_time` (dikirim frontend tiap `120 ms` saat tombol gerak ditahan) |
| `set_waypoint` | `waypoint_id` (`"CP1".."CP6"`) | Diterima hanya bila `mode == "AUTO" && !estop`; mengirim integer ID `1..6` ke `/mission/goal` |
| `update_config` | `max_speed`, `failsafe_timeout_ms`, `telemetry_hz` | Clamp: `max_speed ∈ [0.1, 3.0]`, `failsafe_timeout_ms ∈ [100, 5000]`, `telemetry_hz ∈ [1, 20]`; langsung dipublikasikan ke `/agv/max_speed` dan `/agv/failsafe_timeout_ms` |

### 4.2 Server (FastAPI) → Client (Frontend Svelte)
- **`telemetry`** (dikirim periodik sesuai `telemetry_hz`, default `10 Hz`):
  ```json
  {
    "type": "telemetry",
    "ts": 1796376000.0,
    "mode": "IDLE",
    "manual_source": "JOYSTICK",
    "joy_connected": true,
    "estop": false,
    "ros_active": true,
    "mission_state": "IDLE",
    "failsafe_triggered": false,
    "speed": { "linear": 0.0, "angular": 0.0, "rpm_left": 0.0, "rpm_right": 0.0 },
    "pose": { "x": 2.2, "y": 5.0, "heading": 270.0, "active_waypoint": "CP1" },
    "rpi": { "cpu": 18.5, "temp": 49.2 },
    "config": { "max_speed": 0.3, "failsafe_timeout_ms": 800, "telemetry_hz": 10 }
  }
  ```
- **`log`**: 
  ```json
    {"type": "log", "ts": <unix_sec>, "level": "INFO"|"WARN"|"ERROR", "message": "..."}
  ```
- **`pong`**: 
  ```json
    {"type": "pong", "client_ts": <ms>}
  ```
