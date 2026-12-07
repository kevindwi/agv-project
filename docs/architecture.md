# Arsitektur Sistem AGV

Dokumen ini merangkum arsitektur perangkat lunak dan perangkat keras AGV berdasarkan implementasi aktual pada `firmware/`, `firmware_imu/`, `ros2_ws/`, dan `dashboard/`.

---

## 1. Gambaran Umum & Alur Data End-to-End

Sistem dibagi menjadi empat lapisan utama yang berjalan di tiga perangkat komputasi:

1. **Lapisan Operator & UI (`dashboard/frontend` + Gamepad):**
   - Antarmuka Web berbasis Svelte + Tailwind CSS (`App.svelte`, `MiniMap.svelte`, `UPlotChart.svelte`) berkomunikasi dua arah lewat WebSocket (`/ws`).
   - Gamepad fisik **Rexus Asta GX150 V2** dibaca melalui `/dev/input/js0` oleh `joy_node` ke topik `/joy`.
2. **Lapisan Backend & Bridge Web (`dashboard/backend`):**
   - FastAPI + Uvicorn (`main.py`) menjalankan node `rclpy` (`agv_dashboard_bridge` pada `ros_bridge.py`) dalam background thread (`MultiThreadedExecutor`, 2 thread).
   - Bertindak sebagai pengendali mode terpusat (`IDLE`, `MANUAL`, `AUTO`, `ESTOP`), pengatur batas kecepatan & watchdog, serta pengirim telemetri ke browser.
3. **Lapisan ROS 2 Jazzy (`ros2_ws/` di Raspberry Pi 5):**
   - **`agv_bringup`:** `camera_node`, `serial_bridge_node`, `imu_bridge_node`, `cmd_vel_mux_node`, dan `joy_teleop_node` (fallback jika Dashboard tidak aktif). Master launch: `agv_full.launch.py`.
   - **`agv_navigation`:** `odometry_node` (fusi encoder + IMU), `line_follower_node` (visi OpenCV + PID + manuver belok LCTT), dan `goal_follower_node` (navigasi titik-ke-titik opsional).
   - **`agv_mission`:** `aruco_detector_node` (deteksi marker ArUco `DICT_4X4_50`), `mission_controller_node` (FSM misi), `graph_planner.py` (heading-aware Dijkstra), dan `route_manager.py` (debouncing & latch checkpoint).
4. **Lapisan MCU & Aktuator (`firmware/` & `firmware_imu/`):**
   - **Arduino Mega 2560 (`firmware/`):** mengendalikan dua motor penggerak diferensial (DDMR) dengan PID kecepatan tertutup per roda, membaca interupsi encoder, dan memantau tombol fisik (Start/Stop, Reset, E-Stop).
   - **ESP32-S3-WROOM-1 (`firmware_imu/`):** membaca sensor IMU BNO055 via I2C (mode `IMUPLUS` 6-DOF) dan mengirim quaternion, kecepatan sudut, serta akselerasi linier ke SBC pada 50 Hz.

```mermaid
flowchart LR
    subgraph UI["Operator & UI"]
        WEB["Web Dashboard (Svelte)"]
        JOYHW["Gamepad Rexus Asta GX150 V2"]
    end

    subgraph SBC["Raspberry Pi 5 (ROS 2 Jazzy + FastAPI)"]
        FASTAPI["dashboard/backend (agv_dashboard_bridge)"]
        JOYNODE["joy_node (/joy)"]
        JOYFALLBACK["joy_teleop_node (fallback)"]
        CAM["camera_node (/camera/image_raw)"]
        ARUCO["aruco_detector_node (/aruco/detection)"]
        MISSION["mission_controller_node (GraphPlanner + RouteManager)"]
        LINE["line_follower_node (/cmd_vel_auto)"]
        ODOM["odometry_node (Encoder + IMU Fusion -> /odom)"]
        MUX["cmd_vel_mux_node (/cmd_vel)"]
        SERBRIDGE["serial_bridge_node"]
        IMUBRIDGE["imu_bridge_node (/imu/data)"]
    end

    subgraph MCU["Microcontrollers & Hardware"]
        MEGA["Arduino Mega 2560 (PID Motor + Encoder + Buttons)"]
        ESP["ESP32-S3-WROOM-1 (BNO055 I2C IMUPLUS)"]
    end

    WEB <-->|"/ws JSON"| FASTAPI
    JOYHW -->|"/dev/input/js0"| JOYNODE
    JOYNODE -->|"/joy"| FASTAPI
    JOYNODE -->|"/joy"| JOYFALLBACK

    FASTAPI -->|"/agv/control_mode, /agv/max_speed, /agv/failsafe_timeout_ms"| MUX
    FASTAPI -->|"/cmd_vel_web / /cmd_vel_joy"| MUX
    FASTAPI -->|"/mission/goal, /mission/control"| MISSION
    JOYFALLBACK -->|"/cmd_vel_joy"| MUX

    CAM -->|"/camera/image_raw"| ARUCO
    CAM -->|"/camera/image_raw"| LINE
    ARUCO -->|"/aruco/detection"| MISSION
    MISSION -->|"/mission/control"| LINE
    LINE -->|"/line_follower/state"| MISSION
    LINE -->|"/cmd_vel_auto"| MUX

    MUX -->|"/cmd_vel"| SERBRIDGE
    SERBRIDGE <-->|"Serial1 115200 (C,... / E,...)"| MEGA
    SERBRIDGE -->|"/agv/encoder_delta"| ODOM
    SERBRIDGE -->|"/agv/encoder_delta"| FASTAPI

    ESP -->|"USB Serial 115200 (I,...)"| IMUBRIDGE
    IMUBRIDGE -->|"/imu/data"| ODOM
    ODOM -->|"/odom, TF odom->base_link, /path"| LINE
    ODOM -->|"/odom"| MISSION
    ODOM -->|"/odom"| FASTAPI
    MISSION -->|"/mission/state"| FASTAPI
```

### 1.1 Arbitrase Kendali (`/cmd_vel` Multiplexer)
- Pada `agv_full.launch.py`, sumber perintah gerak dipisah ke tiga topik independen: `/cmd_vel_auto` (`line_follower_node`), `/cmd_vel_joy` (gamepad), dan `/cmd_vel_web` (D-Pad/keyboard Web).
- `cmd_vel_mux_node` menjadi gerbang tunggal ke `/cmd_vel` sesuai `/agv/control_mode`:
  - `IDLE` / `ESTOP`: memblokir seluruh input dan menerbitkan `Twist(0, 0)`.
  - `AUTO`: hanya meneruskan `/cmd_vel_auto`.
  - `MANUAL_JOY`: hanya meneruskan `/cmd_vel_joy`.
  - `MANUAL_WEB`: hanya meneruskan `/cmd_vel_web`.
- **Auto-detect Fallback (`dashboard/backend/ros_bridge.py`):**
  - Jika `cmd_vel_mux_node` tidak berjalan (misalnya saat menjalankan `agv_core.launch.py` saja), `agv_dashboard_bridge` otomatis mengirim perintah manual langsung ke `/cmd_vel`.
  - Jika `teleop_twist_joy_node` tidak berjalan, `agv_dashboard_bridge` memproses `/joy` secara terpusat dan mengirim ke `/cmd_vel_joy` (atau `/cmd_vel` tanpa mux), sementara `joy_teleop_node` otomatis mengalah bila mendeteksi node `agv_dashboard_bridge` aktif di ROS graph.

### 1.2 Fusi Sensor Odometri (`odometry_node.py`)
- **Jarak linier (`delta_distance`):** dihitung dari delta tick encoder kiri dan kanan (`(left_distance + right_distance) / 2.0`), menggunakan `wheel_diameter_m = 0.15 m` dan `encoder_pulses_per_wheel_rev = 900`.
- **Orientasi (`theta`) & kecepatan sudut (`angular_velocity`):** diambil langsung dari quaternion `/imu/data` (BNO055 mode `IMUPLUS`, 50 Hz) dengan auto-zero offset pada pesan pertama/reconnect tanpa lompatan sudut. Integrasi titik tengah memakai `midpoint_theta = theta - 0.5 * angular_velocity * min(dt, 0.15)`.
- **Fallback:** jika tidak ada data IMU baru selama `> imu_timeout_sec` (`0.5 s`), node otomatis kembali ke kalkulasi diferensial encoder `(right_distance - left_distance) / wheel_separation_m`.

### 1.3 Perencanaan Rute Topologi & Dynamic Creep
- `TrackGraphPlanner` (`graph_planner.py`) membaca graf berarah dari `track_graph.yaml` (lintasan huruf H dengan bagian bawah tersambung, 6 checkpoint: `CP1`–`CP6`).
- Pencarian rute memakai **heading-aware Dijkstra** pada state `(node_id, heading)` (`N`, `E`, `S`, `W`) dengan bobot jarak (`distance_m`) ditambah penalti belok (`straight: 0.0`, `left/right: 0.3`, `u_turn: 2.0`).
- Saat checkpoint terpicu (`confirm_frames = 3` dalam `detection_timeout_sec = 1.5 s` dan `distance_m <= 0.70 m`), `mission_controller_node` menghitung jarak maju menuju pusat persimpangan secara dinamis:
  $$\text{target\_creep} = \max\left(0,\; \text{distance\_m} \cdot \cos(\text{camera\_pitch\_deg}) + \text{camera\_offset\_m}\right)$$

---

## 2. State Machine (FSM) di Setiap Lapisan

### 2.1 FSM Firmware Arduino Mega (`firmware/include/fsm.h`, `fsm.cpp`, `main.cpp`)

> **Catatan implementasi:** `firmware/platformio.ini` menyertakan dependensi `feilipu/FreeRTOS`, namun eksekusi aktif di `firmware/src/main.cpp` berjalan sebagai super-loop bare-metal berbasis `millis()` dengan siklus kontrol `CONTROL_PERIOD_MS = 100 ms`.

```mermaid
stateDiagram-v2
    [*] --> IDLE: "fsm.begin()"
    IDLE --> MOVING: "Tombol START/STOP (D40)"
    MOVING --> IDLE: "Tombol START/STOP (D40)"
    IDLE --> ESTOP: "Tombol E-STOP (D37 HIGH)"
    MOVING --> ESTOP: "Tombol E-STOP (D37 HIGH)"
    ERROR --> ESTOP: "Tombol E-STOP (D37 HIGH)"
    ESTOP --> IDLE: "Tombol RESET (D42)"
    ERROR --> IDLE: "Tombol RESET (D42)"
```

- **State `IDLE`, `ERROR`, `ESTOP`:** motor dihentikan (`stopMotors()`), PID & parser serial di-reset, dan pulsa encoder dibuang agar tidak menumpuk ke siklus berikutnya.
- **State `MOVING`:** membaca perintah serial `C,<lin>,<ang>\n`, menghitung target tick roda per `100 ms` (`Kinematics::computeWheelTicks`), menghitung output PWM `[-255, 255]` lewat PID tiap roda, dan mengirim telemetri `E,<left_ticks>,<right_ticks>\n`.

### 2.2 FSM Mission Controller (`agv_mission/mission_controller_node.py`)

```mermaid
stateDiagram-v2
    [*] --> IDLE: "topological_mode=true (kirim STOP)"
    IDLE --> TURNING: "/mission/goal & departure left/right/u_turn"
    IDLE --> NAVIGATING: "/mission/goal & departure straight"
    TURNING --> NAVIGATING: "TURN_COMPLETE (departure atau checkpoint)"
    NAVIGATING --> APPROACHING: "event SLOW (jika slow_down_on_approach=true)"
    NAVIGATING --> CREEPING: "event TRIGGER & target_creep > 0"
    APPROACHING --> CREEPING: "event TRIGGER & target_creep > 0"
    CREEPING --> TURNING: "creep selesai & aksi left/right/u_turn"
    CREEPING --> TRANSIT: "creep selesai & aksi straight (transit_hold_sec > 0)"
    CREEPING --> IDLE: "creep selesai & aksi stop (topological_mode=true)"
    TRANSIT --> NAVIGATING: "transit_hold_sec habis"
    TURNING --> ERROR: "TURN_FAILED"
    NAVIGATING --> IDLE: "/mission/control = ABORT"
    CREEPING --> IDLE: "/mission/control = ABORT"
    TURNING --> IDLE: "/mission/control = ABORT"
    TRANSIT --> IDLE: "/mission/control = ABORT"
```

- Pada mode non-topologi (`topological_mode = false`), akhir rute menuju state `ARRIVED` (bukan `IDLE`).
- Saat menerima `"ABORT"` di `/mission/control`, seluruh rute aktif, timer transit, creep, dan flag `turning_on_departure` dihapus, lalu state kembali ke `IDLE` dan mengirim `"STOP"` ke `line_follower_node`.

### 2.3 FSM Line Follower & Turn Maneuver (`agv_navigation/line_follower_node.py`, `turn_maneuver.py`)

```mermaid
stateDiagram-v2
    [*] --> STOP: "Default startup aman"
    STOP --> FOLLOW: "/mission/control = FOLLOW"
    STOP --> SLOW: "/mission/control = SLOW"
    FOLLOW --> SLOW: "/mission/control = SLOW"
    SLOW --> FOLLOW: "/mission/control = FOLLOW"
    FOLLOW --> TURN: "/mission/control = LEFT / RIGHT / U_TURN"
    SLOW --> TURN: "/mission/control = LEFT / RIGHT / U_TURN"
    STOP --> TURN: "/mission/control = LEFT / RIGHT / U_TURN"
    TURN --> SEEK_LINE: "accumulated_yaw >= active_turn_angle"
    SEEK_LINE --> FOLLOW: "LCTT COMPLETE (pub TURN_COMPLETE)"
    TURN --> STOP: "TIMEOUT (pub TURN_FAILED)"
    SEEK_LINE --> STOP: "FAILED (pub TURN_FAILED)"
    FOLLOW --> STOP: "/mission/control = STOP / ABORT"
    SLOW --> STOP: "/mission/control = STOP / ABORT"
    TURN --> STOP: "/mission/control = STOP / ABORT"
    SEEK_LINE --> STOP: "/mission/control = STOP / ABORT"
```

- **`TURN`:** memakai akumulasi yaw inkremental bertanda (`accumulated_yaw += turn_direction * angle_distance(cur, prev)`) sehingga aman dari *wrap-around* $\pm\pi$ saat `U_TURN` (`3.10 rad` / ~178°) maupun belok 90° (`1.55 rad` / ~89°), dengan deselerasi proporsional (`yaw_kp = 1.2`, kecepatan minimum `0.12 rad/s`).
- **`SEEK_LINE`:** menggunakan ROI lebar (`0.05`–`0.95` lebar frame).
  - Bila garis terlihat: kontrol PD visual LCTT (`seek_kp = 0.45`, `seek_kd = 0.06`) dengan pengereman aktif (`angular_z = 0.0`) begitu `|normalized_error| <= 0.25` selama `reacquire_frames = 2` frame berturut-turut.
  - Bila garis belum terlihat: *bidirectional sweep* — Fase 0 searah belok hingga `max(0.45, 0.75 * reacquire_search_angle)` rad, lalu Fase 1 berbalik arah hingga `forward_limit + 0.60` rad.

### 2.4 Mode Operasi Dashboard (`dashboard/backend/main.py`)
- `state.mode`: `IDLE` (default) | `MANUAL` | `AUTO`.
- `state.manual_source`: `JOYSTICK` (default) | `WEB`.
- `state.estop`: `false` | `true` (mengoverride seluruh mode menjadi `/agv/control_mode = "ESTOP"`).
- Pemilihan waypoint di Web & MiniMap hanya aktif ketika `connStatus == "ONLINE" && !estop && mode == "AUTO"`.

---

## 3. Mekanisme Failsafe & Watchdog Berlapis

| Lapisan | Komponen / File | Kondisi Pemicu | Aksi Pengamanan | Nilai Konfigurasi Saat Ini |
|---|---|---|---|---|
| **1. Hardware & MCU** | `firmware/src/main.cpp`, `fsm.cpp` | Tombol E-Stop fisik (`D37` = HIGH) | Masuk `AgvState::ESTOP`, matikan kedua motor, reset PID & parser, butuh tombol `RESET` (`D42`) untuk kembali `IDLE` | Debounce tombol `50 ms` |
| **2. Serial Watchdog MCU** | `firmware/src/app/fsm.cpp` | Tidak ada frame `C,...\n` valid selama `>= SERIAL_COMMAND_TIMEOUT_MS` saat `MOVING` | Hentikan kedua motor (`stopMotors()`), reset PID & pulsa encoder (tetap di `MOVING`, lanjut otomatis jika frame valid tiba lagi) | `SERIAL_COMMAND_TIMEOUT_MS = 500 ms` |
| **3. Serial Keepalive** | `agv_bringup/serial_bridge_node.py` | Tidak ada `/cmd_vel` masuk selama `> 250 ms` | Kirim heartbeat `C,0.0000,0.0000\n` tiap `150 ms` agar MCU tidak memicu timeout saat standby; tutup & reset port bila `OSError` | Poll `20 ms` (`50 Hz`) |
| **4. IMU Reconnect & Odom Fallback** | `firmware_imu/src/main.cpp`, `imu_bridge_node.py`, `odometry_node.py` | BNO055 tidak merespons I2C / port USB IMU terputus / `/imu/data` berhenti `> imu_timeout_sec` | ESP32 coba re-init tiap `1000 ms` + kirim `I2C_SCAN`; `imu_bridge_node` reconnect tiap `2.0 s`; `odometry_node` fallback ke odometri encoder roda | `imu_timeout_sec = 0.5 s`, `Wire.setTimeOut(50)` |
| **5. Command Multiplexer Watchdog & Clamping** | `agv_bringup/cmd_vel_mux_node.py` | Perpindahan mode, `ESTOP`, kecepatan melebihi `/agv/max_speed`, atau perintah manual diam `> /agv/failsafe_timeout_ms` | Kirim `Twist(0, 0)` saat ganti mode/timeout/ESTOP; clamp `linear.x` ke `[-max_linear_speed, +max_linear_speed]` untuk `AUTO`, `MANUAL_JOY`, dan `MANUAL_WEB` | `max_linear_speed = 0.30 m/s`, `failsafe_timeout_ms = 800 ms` (timer `50 ms`) |
| **6. Navigasi Garis & Belok** | `agv_navigation/line_follower_node.py`, `turn_maneuver.py` | Garis hilang `> max_lost_frames` atau durasi belok/pencarian melebihi batas waktu | Coasting maks. `8` frame lalu rem aman (`Twist(0,0)`, status `LINE_LOST`); `TIMEOUT`/`FAILED` menghentikan motor dan mengirim `TURN_FAILED` ke `mission_controller_node` (`ERROR`) | `max_lost_frames = 8`, `turn_timeout_sec = 20.0 s` (terskala `2.5x` waktu nominal untuk `u_turn`), `max_acceleration = 0.10 m/s²` |
| **7. Dashboard & Gamepad** | `dashboard/backend/main.py`, `App.svelte`, `joy_teleop_node.py` | E-Stop Web / tombol `B` gamepad, tombol deadman `LB`/`RB` dilepas, tidak ada perintah Web `> failsafe_timeout_ms`, jendela browser kehilangan fokus (`blur`), atau `/joy` putus `> 0.8 s` | E-Stop kirim `ESTOP` ke `/agv/control_mode`, `ABORT` ke `/mission/control`, dan `Twist(0,0)` langsung ke `/cmd_vel` & `/cmd_vel_web`; deadman/watchdog menurunkan kecepatan ke `0` | `failsafe_timeout_ms = 800 ms` (dapat diubah `100–5000 ms` via Web), heartbeat Web `120 ms` |
