# 01 — Arsitektur Sistem AGV v2

Dokumen ini menjelaskan desain perangkat lunak dan perangkat keras AGV pada branch `refactor/clean-v2`. Arsitektur ini mengadopsi **Clean Architecture berlapis** dengan pemisahan tegas antara logika murni (*Pure Python / Pure C++*) dan *wrapper* infrastruktur (ROS 2 / Arduino HAL).

---

## 1. Gambaran Umum 4 Lapisan & 3 Perangkat Komputasi

Sistem AGV dibagi menjadi **4 lapisan fungsional** yang berjalan di atas **3 perangkat komputasi**:

1. **Lapisan Operator & UI (`dashboard/frontend`):**
   - Aplikasi web Svelte 5 + Tailwind CSS dengan store reaktif terpusat ([`agv.svelte.js`](../dashboard/frontend/src/stores/agv.svelte.js)) dan 8 komponen modular (`HeaderBar`, `EstopBanner`, `MiniMap`, `WaypointPanel`, `EventLogPanel`, `TelemetryPanel`, `ManualControlPanel`, `ConfigModal`).
2. **Lapisan Gateway Web (`dashboard/backend`):**
   - **Thin FastAPI Gateway** ([`main.py`](../dashboard/backend/main.py), [`ros_gateway.py`](../dashboard/backend/ros_gateway.py), [`ws_hub.py`](../dashboard/backend/ws_hub.py), [`simulator.py`](../dashboard/backend/simulator.py)).
   - **Tidak memegang otoritas mode dan tidak memproses `/joy`.** Seluruh perintah operator diteruskan melalui Typed Topics (`/agv/set_mode`, `/agv/set_estop`, `/agv/update_limits`, `/cmd_vel_web`, `/mission/goal`). Bila `rclpy` tidak tersedia (laptop pengembangan), backend otomatis beralih ke [`OfflineSimulator`](../dashboard/backend/simulator.py).
3. **Lapisan ROS 2 Jazzy (`ros2_ws/src/` di Raspberry Pi 5 — 6 Paket):**
   - **`agv_interfaces`:** Kontrak pesan Typed Topics (`.msg`, nol ROS 2 Service, nol string mentah).
   - **`agv_bringup`:** Pusat konfigurasi YAML ([`hardware.yaml`](../ros2_ws/src/agv_bringup/config/hardware.yaml), [`control.yaml`](../ros2_ws/src/agv_bringup/config/control.yaml), [`mission.yaml`](../ros2_ws/src/agv_bringup/config/mission.yaml), [`track_graph.yaml`](../ros2_ws/src/agv_bringup/config/track_graph.yaml)) & launch files ([`agv_core.launch.py`](../ros2_ws/src/agv_bringup/launch/agv_core.launch.py), [`agv_full.launch.py`](../ros2_ws/src/agv_bringup/launch/agv_full.launch.py), [`point_navigation.launch.py`](../ros2_ws/src/agv_bringup/launch/point_navigation.launch.py)).
   - **`agv_hardware`:** Driver fisik (`camera_node`, `base_driver_node`, `imu_bridge_node`) dan fusi odometri (`odometry_node`).
   - **`agv_perception`:** Node visi terpadu (`vision_node`) — men-decode frame kamera **1 kali** untuk ekstraksi garis dan estimasi pose ArUco sekaligus.
   - **`agv_control`:** Supervisor terpusat (`agv_supervisor_node`), gerbang tunggal `/cmd_vel` (`cmd_vel_mux_node`), eksekutor perilaku gerak (`motion_controller_node`), serta modul opsional P2P (`optional/goal_follower_node.py`).
   - **`agv_mission`:** Perencana rute graf topologi & FSM misi (`mission_node`).
4. **Lapisan Mikrokontroler (`firmware/` & `firmware_imu/`):**
   - **Arduino Mega 2560 (`firmware/`):** Kontrol PID kecepatan roda tertutup ($10\text{ Hz}$), pembacaan encoder interrupt, dan interlock tombol fisik (Start/Stop, Reset, E-Stop level-triggered).
   - **ESP32-S3-WROOM-1 (`firmware_imu/`):** Pembacaan sensor IMU BNO055 via I2C mode `IMUPLUS` 6-DOF pada $50\text{ Hz}$ dengan auto-reconnect I2C.

---

## 2. Diagram Alur Data End-to-End

```mermaid
flowchart LR
    subgraph UI["Operator & UI"]
        WEB["Svelte 5 Dashboard"]
        JOYHW["Gamepad Rexus Asta GX150 V2"]
    end

    subgraph GW["Thin Web Gateway"]
        API["FastAPI + RosGatewayManager"]
    end

    subgraph ROS["Raspberry Pi 5 — ROS 2 Jazzy (6 Paket)"]
        JOY["joy_node (/joy)"]
        CAM["camera_node (/camera/image_raw)"]
        VIS["vision_node (1x Decode)"]
        SUP["agv_supervisor_node\n(Mode, E-Stop, Gamepad, Limits)"]
        MIS["mission_node\n(Dijkstra + RouteManager + FSM)"]
        MOT["motion_controller_node\n(FollowLine | Creep | Turn)"]
        MUX["cmd_vel_mux_node\n(Single /cmd_vel + Slew + Watchdog)"]
        BASE["base_driver_node\n(UART1 Auto-Reconnect)"]
        IMU["imu_bridge_node (/imu/data)"]
        ODOM["odometry_node\n(Encoder + IMU Fusion)"]
    end

    subgraph MCU["Microcontrollers"]
        MEGA["Arduino Mega 2560\n(SafetyFSM + Wheel PID)"]
        ESP["ESP32-S3 + BNO055\n(IMUPLUS 50 Hz)"]
    end

    WEB <-->|"/ws JSON"| API
    API -->|"/agv/set_mode, /agv/set_estop, /agv/update_limits"| SUP
    API -->|"/cmd_vel_web"| MUX
    API -->|"/mission/goal"| MIS
    SUP -->|"/agv/control_mode (Latched)"| API

    JOYHW -->|"/dev/input/js0"| JOY
    JOY -->|"/joy"| SUP
    SUP -->|"/agv/control_mode (Latched)"| MUX
    SUP -->|"/cmd_vel_joy"| MUX
    SUP -->|"/mission/abort"| MIS

    CAM -->|"/camera/image_raw (BEST_EFFORT)"| VIS
    VIS -->|"/perception/line"| MOT
    VIS -->|"/perception/markers"| MIS
    VIS -->|"/perception/markers"| API
    MOT -->|"/perception/wide_roi"| VIS

    MIS -->|"/motion/command (command_id)"| MOT
    MOT -->|"/motion/status (command_id)"| MIS
    MOT -->|"/motion/status"| API
    MIS -->|"/mission/state"| API
    MOT -->|"/cmd_vel_auto"| MUX

    MUX -->|"/cmd_vel (Satu Pintu)"| BASE
    BASE <-->|"Serial1 115200 (C/E)"| MEGA
    BASE -->|"/agv/encoder_delta"| ODOM
    BASE -->|"/agv/encoder_delta"| API
    ESP -->|"USB 115200 (I/S)"| IMU
    IMU -->|"/imu/data"| ODOM
    ODOM -->|"/odom & TF odom->base_link"| MOT
    ODOM -->|"/odom"| API
```

---

## 3. Pola Desain Kunci (Clean Architecture)

1. **Humble Node Pattern (`core/` vs `nodes/`):**
   - Seluruh algoritma inti berada di `core/` (Python murni tanpa `import rclpy`) dan `firmware/lib/` (C++ murni tanpa `#include <Arduino.h>`).
   - Node ROS 2 di `nodes/` hanya berfungsi sebagai adaptor tipis (baca parameter $\to$ terima topik $\to$ panggil `core/` $\to$ terbitkan topik). Dampaknya: seluruh logika inti dapat diuji dengan `pytest` dan `pio test -e native` dalam $< 5\text{ detik}$ tanpa hardware fisik.
2. **Otoritas Mode & Gamepad Terpusat (`agv_supervisor_node`):**
   - Gamepad Rexus tetap berfungsi penuh untuk menggerakkan robot maupun memicu E-Stop meskipun Web Dashboard sedang mati atau di-restart.
   - Menghilangkan konflik publisher dan duplikasi mapping tombol yang sebelumnya tersebar di beberapa proses.
3. **Satu Pintu Keluar Aktuator (`cmd_vel_mux_node`):**
   - Satu-satunya node yang menerbitkan `/cmd_vel` adalah `cmd_vel_mux_node`. Sumber `/cmd_vel_auto`, `/cmd_vel_joy`, dan `/cmd_vel_web` disaring ketat berdasarkan `/agv/control_mode` (QoS `TRANSIENT_LOCAL` agar node yang baru menyala langsung menerima mode terakhir).
4. **Komunikasi 100% Typed Topics + `command_id` Monotonik:**
   - Setiap perintah `MotionCommand` membawa `command_id` yang selalu naik. `MissionFSM` hanya memproses `MotionStatus` dengan `command_id` yang cocok, mencegah status selesai (*COMPLETED*) dari manuver lama memicu transisi ganda.

---

## 4. State Machine (FSM) di Setiap Lapisan

### 4.1 SafetyFSM Arduino Mega ([`safety_fsm.cpp`](../firmware/src/app/safety_fsm.cpp))

```mermaid
stateDiagram-v2
    [*] --> IDLE: "fsm.begin()"
    IDLE --> MOVING: "Tombol START/STOP (D40)"
    MOVING --> IDLE: "Tombol START/STOP (D40)"
    IDLE --> ESTOP: "Saklar E-STOP (D37 = HIGH)"
    MOVING --> ESTOP: "Saklar E-STOP (D37 = HIGH)"
    ERROR --> ESTOP: "Saklar E-STOP (D37 = HIGH)"
    ESTOP --> IDLE: "Tombol RESET (D42) & D37 == LOW"
    ERROR --> IDLE: "Tombol RESET (D42) & D37 == LOW"
```

- **Level-Triggered Interlock:** Selama pin `E_STOP_BTN_PIN` (`D37`) berlogika `HIGH`, `SafetyFSM::changeState()` menolak segala transisi keluar dari `ESTOP` dan `SafetyFSM::update()` memaksa kedua motor berhenti.

### 4.2 MissionFSM ([`mission_fsm.py`](../ros2_ws/src/agv_mission/agv_mission/core/mission_fsm.py))

```mermaid
stateDiagram-v2
    [*] --> IDLE: "topological_mode=true (CMD_STOP)"
    IDLE --> TURNING: "goal & departure left/right/u_turn"
    IDLE --> NAVIGATING: "goal & departure straight"
    TURNING --> NAVIGATING: "STATUS_COMPLETED (command_id cocok)"
    NAVIGATING --> APPROACHING: "event SLOW (jika slow_down_on_approach=true)"
    NAVIGATING --> CREEPING: "event TRIGGER & target_creep > 0"
    APPROACHING --> CREEPING: "event TRIGGER & target_creep > 0"
    CREEPING --> TURNING: "STATUS_COMPLETED & aksi left/right/u_turn"
    CREEPING --> TRANSIT: "STATUS_COMPLETED & aksi straight (hold > 0)"
    CREEPING --> IDLE: "STATUS_COMPLETED & aksi stop"
    TRANSIT --> NAVIGATING: "transit_hold_sec habis"
    TURNING --> ERROR: "STATUS_FAILED"
    NAVIGATING --> IDLE: "/mission/abort"
    CREEPING --> IDLE: "/mission/abort"
    TURNING --> IDLE: "/mission/abort"
    TRANSIT --> IDLE: "/mission/abort"
```

### 4.3 Urutan Eksekusi Misi Topologi (Contoh: `CP1` $\to$ `CP3`)

```mermaid
sequenceDiagram
    autonumber
    actor Op as Operator (Web / CLI)
    participant MIS as mission_node
    participant VIS as vision_node
    participant MOT as motion_controller_node
    participant MUX as cmd_vel_mux_node

    Note over MIS: IDLE di CP1 (heading 'S')
    Op->>MIS: /mission/goal = 3
    Note over MIS: Dijkstra: rute=[2, 3], aksi=['left', 'stop']
    MIS->>MOT: MotionCommand(id=1, CMD_FOLLOW_LINE)
    loop Mengikuti Garis Menuju CP2
        VIS->>MOT: LineObservation(detected, error)
        MOT->>MUX: /cmd_vel_auto (PID kemudi + slew linier)
    end
    VIS->>MIS: MarkerObservation(id=2, Z=0.65m, X=0.01m) [3x konfirmasi]
    MIS->>MOT: MotionCommand(id=2, CMD_CREEP_LINE, dist=0.72m)
    MOT-->>MIS: MotionStatus(id=2, STATE_COMPLETED)
    MIS->>MOT: MotionCommand(id=3, CMD_TURN_LEFT)
    Note over MOT: Putar yaw 1.55 rad -> wide_roi=True -> LCTT PD lock
    MOT-->>MIS: MotionStatus(id=3, STATE_COMPLETED)
    MIS->>MOT: MotionCommand(id=4, CMD_FOLLOW_LINE)
    VIS->>MIS: MarkerObservation(id=3, Z=0.62m) [3x konfirmasi]
    MIS->>MOT: MotionCommand(id=5, CMD_CREEP_LINE, dist=0.71m)
    MOT-->>MIS: MotionStatus(id=5, STATE_COMPLETED)
    MIS->>MOT: MotionCommand(id=6, CMD_STOP)
    Note over MIS: IDLE di CP3 (heading 'E')
```

---

## 5. Matriks Failsafe & Watchdog 7 Lapis

| Lapis | Komponen | Kondisi Pemicu | Aksi Pengamanan | Nilai Aktif |
|---|---|---|---|---|
| **1. Hardware E-Stop** | `firmware/src/app/safety_fsm.cpp` | Pin `D37` = `HIGH` (level-triggered) | Kunci `ESTOP`, matikan motor, tolak `RESET` hingga saklar dilepas | Debounce `50 ms` |
| **2. Serial Watchdog MCU** | `firmware/src/app/safety_fsm.cpp` | Tidak ada frame `C,...` valid saat `MOVING` | Hentikan motor, reset PID & encoder | `500 ms` |
| **3. UART Keepalive & Reconnect** | `agv_hardware/nodes/base_driver_node.py` | `/cmd_vel` idle `> 250 ms` atau kabel putus (`OSError`) | Kirim `C,0.0000,0.0000\n` tiap `150 ms`; auto-reconnect tiap `2.0 s` | Poll `50 Hz` |
| **4. IMU Reconnect & Odom Fallback** | `firmware_imu/`, `imu_bridge_node.py`, `diff_drive_odom.py` | BNO055 I2C lepas / USB IMU putus / data `> 0.5 s` | ESP32 re-init tiap `1.0 s`, bridge reconnect tiap `2.0 s`, odometri fallback ke encoder | `imu_timeout_sec = 0.5 s` |
| **5. Mux Clamping & Watchdog Manual** | `agv_control/nodes/cmd_vel_mux_node.py` | Ganti mode, `ESTOP`, `linear.x > max`, atau input manual berhenti | Kirim `Twist(0,0)` seketika; clamp `linear.x`; *asymmetric slew limiter* | `max = 0.30 m/s`, `timeout = 800 ms` |
| **6. Supervisor & Gamepad Interlock** | `agv_control/nodes/agv_supervisor_node.py` | Tombol `B` (E-Stop), lepas deadman `LB`/`RB`, atau keluar mode `AUTO` | Terbitkan `ControlMode(MODE_ESTOP)` + `/mission/abort` + `Twist(0,0)` | `joy_timeout = 3.0 s` |
| **7. Navigasi Garis & Belok** | `follow_line.py`, `turn_maneuver.py` | Garis hilang `> 8` frame atau rotasi/pencarian melebihi batas | Coasting 8 frame $\to$ rem aman (`STATE_LINE_LOST`); timeout belok $\to$ `STATE_FAILED` | `max_lost_frames = 8`, `turn_timeout = 20.0 s` |
