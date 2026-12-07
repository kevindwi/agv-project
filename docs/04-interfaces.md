# 04. Kontrak Antarmuka & Protokol Komunikasi

Dokumen ini mendefinisikan seluruh antarmuka komunikasi antar lapisan pada AGV v2: protokol Serial ASCII Arduino Mega 2560, protokol Serial ESP32-S3 BNO055, kontrak **100% Typed Topics ROS 2** (tanpa ROS 2 Service), konvensi satuan SI, serta protokol JSON WebSocket Dashboard.

---

## 1. Protokol Serial Arduino Mega 2560 (`/dev/ttyUSB0`, 115200 bps)

Sumber kebenaran: [`firmware/lib/protocol/serial_parser.h`](../firmware/lib/protocol/serial_parser.h) dan [`ros2_ws/src/agv_hardware/agv_hardware/nodes/base_driver_node.py`](../ros2_ws/src/agv_hardware/agv_hardware/nodes/base_driver_node.py).

Protokol menggunakan **Plain ASCII** berakhiran `\n` tanpa checksum untuk latensi minimal dan kemudahan debugging langsung lewat serial monitor.

| Arah | Format Frame | Deskripsi Field | Frekuensi |
| :--- | :--- | :--- | :--- |
| **RPi → Mega** | `C,<lin_x>,<ang_z>\n` | `lin_x`: kecepatan linear ($\text{m/s}$, positif maju)<br>`ang_z`: kecepatan angular ($\text{rad/s}$, positif CCW/kiri) | Event-driven + *idle heartbeat* setiap `0.15 s` jika `/cmd_vel` diam $> 0.25\text{ s}$ |
| **Mega → RPi** | `E,<dL>,<dR>\n` | `dL`: delta pulsa encoder roda kiri (bertanda)<br>`dR`: delta pulsa encoder roda kanan (bertanda) | Setiap `100 ms` (`10 Hz`, siklus `CONTROL_PERIOD_MS`) |

**Contoh Frame:**
```text
C,0.250,-0.120      # RPi memerintahkan maju 0.25 m/s dan belok kanan 0.12 rad/s
C,0.000,0.000       # RPi memerintahkan berhenti (atau heartbeat aman)
E,14,12             # Mega melaporkan +14 pulsa kiri, +12 pulsa kanan dalam 100 ms terakhir
```

> [!WARNING]
> Jika Arduino Mega tidak menerima frame `C,...` yang valid selama `500 ms` (`SERIAL_COMMAND_TIMEOUT_MS`), firmware otomatis memaksa target kecepatan menjadi `(0.0, 0.0)` dan mengaktifkan pengereman motor.

---

## 2. Protokol Serial ESP32-S3 + BNO055 (`/dev/ttyACM0`, 115200 bps)

Sumber kebenaran: [`firmware_imu/src/main.cpp`](../firmware_imu/src/main.cpp) dan [`ros2_ws/src/agv_hardware/agv_hardware/nodes/imu_bridge_node.py`](../ros2_ws/src/agv_hardware/agv_hardware/nodes/imu_bridge_node.py).

| Arah | Format Frame | Deskripsi Field | Frekuensi |
| :--- | :--- | :--- | :--- |
| **ESP32 → RPi** | `I,qx,qy,qz,qw,gx,gy,gz,ax,ay,az,calSys,calGyro,calAccel\n` | `qx..qw`: quaternion orientasi (unitless)<br>`gx..gz`: kecepatan sudut ($\text{rad/s}$)<br>`ax..az`: akselerasi linear ($\text{m/s}^2$)<br>`cal*`: status kalibrasi `0..3` | `50 Hz` (`20 ms`) |
| **ESP32 → RPi** | `S,<status>\n` | Status koneksi sensor (`OK`, `DISCONNECTED`, `REINIT`, dll.) | Saat perubahan state |
| **RPi → ESP32** | `R\n` (atau `r`) | Memicu reinisialisasi ulang sensor BNO055 di bus I2C | *On-demand* |

---

## 3. Kontrak ROS 2: 100% Typed Topics (Zero Services)

Pada arsitektur AGV v2, seluruh komunikasi kontrol dan telemetri menggunakan **Typed Topics** (tidak ada ROS 2 Service). Hal ini mempermudah inspeksi dengan `ros2 topic echo`, perekaman `ros2 bag`, serta pengujian terisolasi dengan `ros2 topic pub`.

### 3.1 Katalog Lengkap Topik ROS 2

| Topik | Tipe Pesan | QoS Khusus | Publisher | Subscriber |
| :--- | :--- | :--- | :--- | :--- |
| `/camera/image_raw` | `sensor_msgs/Image` | `BEST_EFFORT`, `KEEP_LAST(1)` | `camera_node` | `vision_node` |
| `/perception/wide_roi` | `std_msgs/Bool` | Default (`RELIABLE`) | `motion_controller_node` | `vision_node` |
| `/perception/line` | `agv_interfaces/LineObservation` | Default | `vision_node` | `motion_controller_node` |
| `/perception/markers` | `agv_interfaces/MarkerObservation` | Default | `vision_node` | `mission_node` |
| `/line_tracker/debug_image` | `sensor_msgs/Image` | Default | `vision_node` | RViz2 / rqt |
| `/aruco/debug_image` | `sensor_msgs/Image` | Default | `vision_node` | RViz2 / rqt |
| `/agv/encoder_delta` | `std_msgs/Int64MultiArray` | Default | `base_driver_node` | `odometry_node` |
| `/imu/data` | `sensor_msgs/Imu` | Default | `imu_bridge_node` | `odometry_node` |
| `/odom` | `nav_msgs/Odometry` | Default | `odometry_node` | `motion_controller_node`, `goal_follower_node`, Dashboard |
| `/tf` | `tf2_msgs/TFMessage` | Default (`odom -> base_link`) | `odometry_node` | RViz2 / TF listeners |
| `/path` | `nav_msgs/Path` | Default | `odometry_node` | RViz2 |
| `/robot_marker` | `visualization_msgs/MarkerArray` | Default | `odometry_node` | RViz2 |
| `/joy` | `sensor_msgs/Joy` | Default | `joy_node` | `agv_supervisor_node` |
| `/agv/set_mode` | `agv_interfaces/ModeRequest` | Default | Dashboard / CLI | `agv_supervisor_node` |
| `/agv/set_estop` | `std_msgs/Bool` | Default | Dashboard / CLI | `agv_supervisor_node` |
| `/agv/update_limits` | `agv_interfaces/SpeedLimits` | Default | Dashboard / CLI | `agv_supervisor_node` |
| `/agv/control_mode` | `agv_interfaces/ControlMode` | **`TRANSIENT_LOCAL`**, `KEEP_LAST(1)` | `agv_supervisor_node` | `cmd_vel_mux_node`, Dashboard |
| `/cmd_vel_auto` | `geometry_msgs/Twist` | Default | `motion_controller_node` / `goal_follower_node` | `cmd_vel_mux_node` |
| `/cmd_vel_joy` | `geometry_msgs/Twist` | Default | `agv_supervisor_node` | `cmd_vel_mux_node` |
| `/cmd_vel_web` | `geometry_msgs/Twist` | Default | Dashboard (`ros_gateway.py`) | `cmd_vel_mux_node` |
| `/cmd_vel` | `geometry_msgs/Twist` | Default | `cmd_vel_mux_node` | `base_driver_node`, Dashboard |
| `/motion/command` | `agv_interfaces/MotionCommand` | Default | `mission_node` | `motion_controller_node` |
| `/motion/status` | `agv_interfaces/MotionStatus` | Default | `motion_controller_node` | `mission_node` |
| `/line_follower/error` | `std_msgs/Float32` | Default | `motion_controller_node` | Monitoring / PlotJuggler |
| `/mission/goal` | `std_msgs/Int32` | Default | Dashboard / CLI | `mission_node` |
| `/mission/abort` | `std_msgs/Empty` | Default | Dashboard / CLI | `mission_node` |
| `/mission/state` | `agv_interfaces/MissionState` | Default | `mission_node` | Dashboard |
| `/goal_pose` *(opsional)* | `geometry_msgs/PoseStamped` | Default | RViz2 | `goal_follower_node` |
| `/goal_follower/state` *(opsional)* | `std_msgs/String` | Default | `goal_follower_node` | Monitoring |
| `/goal_follower/active_goal_marker` *(opsional)* | `visualization_msgs/Marker` | Default | `goal_follower_node` | RViz2 |

### 3.2 Skema Pesan Kustom (`agv_interfaces/msg`)

Sumber kebenaran: direktori [`ros2_ws/src/agv_interfaces/msg/`](../ros2_ws/src/agv_interfaces/msg/).

#### `ControlMode.msg` (Status Mode & Keselamatan — Latched)
```text
uint8 MODE_IDLE = 0
uint8 MODE_AUTO = 1
uint8 MODE_MANUAL_JOY = 2
uint8 MODE_MANUAL_WEB = 3
uint8 MODE_ESTOP = 4

uint8 SOURCE_JOYSTICK = 0
uint8 SOURCE_WEB = 1

uint8 mode
uint8 manual_source
float32 max_linear_speed
uint32 failsafe_timeout_ms
bool estop_active
bool joy_connected
```

#### `ModeRequest.msg` (Permintaan Ganti Mode / Sumber Manual)
```text
uint8 MODE_IDLE = 0
uint8 MODE_AUTO = 1
uint8 MODE_MANUAL = 2
uint8 MODE_UNCHANGED = 255

uint8 SOURCE_JOYSTICK = 0
uint8 SOURCE_WEB = 1
uint8 SOURCE_UNCHANGED = 255

uint8 mode
uint8 manual_source
```

#### `SpeedLimits.msg` (Pembaruan Batas Kecepatan & Timeout)
```text
float32 max_linear_speed
uint32 failsafe_timeout_ms
```

#### `LineObservation.msg` & `MarkerObservation.msg` (Output Persepsi)
```text
# LineObservation.msg
std_msgs/Header header
bool detected
float32 normalized_error      # [-1.0, +1.0], positif = garis di kanan pusat

# MarkerObservation.msg
std_msgs/Header header
int32 id
float32 distance_m            # Jarak 3D ||tvec|| dari kamera ke marker (m)
float32 lateral_offset_m      # Offset lateral X marker terhadap kamera (m)
bool pose_valid
```

#### `MotionCommand.msg` & `MotionStatus.msg` (Kontrak Misi ↔ Kontrol Gerak)
```text
# MotionCommand.msg
uint8 CMD_STOP = 0
uint8 CMD_FOLLOW_LINE = 1
uint8 CMD_FOLLOW_SLOW = 2
uint8 CMD_CREEP_LINE = 3
uint8 CMD_TURN_LEFT = 4
uint8 CMD_TURN_RIGHT = 5
uint8 CMD_U_TURN = 6

uint32 command_id
uint8 command
float32 target_distance_m
bool use_slow_speed

# MotionStatus.msg
uint8 STATE_STOPPED = 0
uint8 STATE_FOLLOWING = 1
uint8 STATE_SLOWING = 2
uint8 STATE_COASTING = 3
uint8 STATE_CREEPING = 4
uint8 STATE_TURNING = 5
uint8 STATE_SEEKING_LINE = 6
uint8 STATE_COMPLETED = 7
uint8 STATE_FAILED = 8
uint8 STATE_LINE_LOST = 9

uint32 command_id
uint8 state
float32 progress
string detail
```

#### `MissionState.msg` (Status Misi Topologi)
```text
string state                  # "IDLE" | "NAVIGATING" | "APPROACHING" | "CREEPING" | "TURNING" | "ARRIVED" | "ABORTED"
int32 current_waypoint        # ID checkpoint terakhir (1..6)
```

### 3.3 Contoh Cepat Pengiriman Perintah via CLI

```bash
# Ubah ke mode AUTO (manual_source tidak diubah = 255)
ros2 topic pub --once /agv/set_mode agv_interfaces/msg/ModeRequest "{mode: 1, manual_source: 255}"

# Aktifkan / lepas E-Stop perangkat lunak
ros2 topic pub --once /agv/set_estop std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /agv/set_estop std_msgs/msg/Bool "{data: false}"

# Ubah batas kecepatan ke 0.25 m/s dan failsafe timeout 600 ms
ros2 topic pub --once /agv/update_limits agv_interfaces/msg/SpeedLimits "{max_linear_speed: 0.25, failsafe_timeout_ms: 600}"

# Kirim tujuan misi topologi ke Checkpoint 3 (CP3)
ros2 topic pub --once /mission/goal std_msgs/msg/Int32 "{data: 3}"

# Batalkan misi aktif
ros2 topic pub --once /mission/abort std_msgs/msg/Empty "{}"
```

---

## 4. Konvensi Satuan SI & Sistem Koordinat (REP-103)

Seluruh kode ROS 2 dan firmware mematuhi standar **ROS REP-103** (aturan tangan kanan):

| Besaran | Satuan SI | Konvensi Arah Positif |
| :--- | :--- | :--- |
| Posisi $(x, y, z)$ | $\text{m}$ | $+x$ maju, $+y$ kiri, $+z$ atas |
| Orientasi Yaw ($\theta$) | $\text{rad}$ | Positif berlawanan jarum jam (CCW / belok kiri) |
| Kecepatan linear ($v$) | $\text{m/s}$ | Positif maju ke depan |
| Kecepatan angular ($\omega$) | $\text{rad/s}$ | Positif berputar ke kiri (CCW) |
| Kecepatan roda (Mega PID) | $\text{RPM}$ | $v_{\text{m/s}} \times \frac{60}{\pi D}$ |
| Galat garis (`normalized_error`) | unitless `[-1, +1]` | Positif = garis di sebelah kanan pusat kamera (memicu $\omega < 0$ untuk belok kanan) |

---

## 5. Protokol WebSocket Dashboard (`/ws`)

Sumber kebenaran: [`dashboard/backend/main.py`](../dashboard/backend/main.py) dan [`dashboard/backend/ros_gateway.py`](../dashboard/backend/ros_gateway.py).

Server FastAPI berjalan pada port `8000` dengan endpoint WebSocket `ws://<ip-rpi>:8000/ws`.

### 5.1 Pesan Client → Server (Perintah Operator)

| `type` | Payload JSON | Efek di Backend |
| :--- | :--- | :--- |
| `ping` | `{"type": "ping", "client_ts": 1733600000}` | Membalas `pong` untuk mengukur latensi RTT |
| `estop` | `{"type": "estop", "active": true}` | Publikasi ke `/agv/set_estop` (`std_msgs/Bool`) |
| `set_mode` | `{"type": "set_mode", "mode": "AUTO"}` | Publikasi ke `/agv/set_mode` (`IDLE` / `MANUAL` / `AUTO`) |
| `set_manual_source` | `{"type": "set_manual_source", "source": "WEB"}` | Publikasi ke `/agv/set_mode` (`JOYSTICK` / `WEB`) |
| `cmd_vel` | `{"type": "cmd_vel", "linear": 0.2, "angular": 0.0}` | Publikasi ke `/cmd_vel_web` (`geometry_msgs/Twist`) |
| `heartbeat` | `{"type": "heartbeat"}` | Mengirim ulang `_last_web_cmd` agar failsafe `cmd_vel_mux` tidak timeout |
| `set_waypoint` | `{"type": "set_waypoint", "waypoint_id": "CP3"}` | Parsing angka ID (`3`) lalu publikasi ke `/mission/goal` |
| `update_config` | `{"type": "update_config", "max_speed": 0.30, "failsafe_timeout_ms": 800, "telemetry_hz": 10}` | Publikasi ke `/agv/update_limits` & atur laju broadcast telemetri (`1..20 Hz`) |

### 5.2 Pesan Server → Client (Telemetri & Log)

| `type` | Frekuensi | Struktur Payload |
| :--- | :--- | :--- |
| `telemetry` | `1..20 Hz` (default `10 Hz`) | `mode`, `manual_source`, `joy_connected`, `estop`, `ros_active`, `mission_state`, `failsafe_triggered`, `speed{linear, angular, rpm_left, rpm_right}`, `pose{x, y, heading, active_waypoint}`, `rpi{cpu, ram, temp}`, `config{max_speed, failsafe_timeout_ms, telemetry_hz}` |
| `log` | Event-driven | `{"type": "log", "ts": ..., "level": "INFO\|WARN\|ERROR", "message": "..."}` |
| `pong` | Respons `ping` | `{"type": "pong", "client_ts": ...}` |
