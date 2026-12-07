# AGV Project v2 — Clean Architecture (ROS 2 Jazzy + Mega + ESP32-S3 + Svelte)

Proyek Autonomous Guided Vehicle (AGV) differential-drive (DDMR) berbasis **ROS 2 Jazzy**, **Arduino Mega 2560**, **ESP32-S3 BNO055 IMU**, **Gamepad Rexus Asta GX150 V2**, dan **Web Dashboard (FastAPI + Svelte 5)**.

## Arsitektur 4 Lapisan

```text
[dashboard/frontend (Svelte 5)] <── /ws JSON ──> [dashboard/backend (Thin FastAPI Gateway)]
                                                             │ Typed Topics & /cmd_vel_web
                                                             ▼
[agv_hardware] ──► [agv_perception (vision_node)] ──► [agv_control (supervisor + mux + motion)]
     ▲                                                         ▲               │
     │ UART1 (C/E) & USB IMU (I/S)                             │ Typed Topics  │ /cmd_vel
     ▼                                                         ▼               ▼
[firmware/ Mega 2560] & [firmware_imu/ ESP32-S3]        [agv_mission (Dijkstra + FSM)]
```

Detail diagram lengkap, kontrak topik, landasan teori, dan mekanisme failsafe tersedia di [Pusat Dokumentasi (`docs/README.md`)](docs/README.md).

## Struktur Proyek

```text
agv-project/
├── Makefile                   # Shortcut build & unit test seluruh stack
├── firmware/                  # Firmware Arduino Mega 2560 (board_pins.h, lib/ Pure C++, src/hal + app, test/)
├── firmware_imu/              # Firmware ESP32-S3 BNO055 IMU 50 Hz
├── ros2_ws/src/
│   ├── agv_interfaces/        # Pesan Typed Topics (LineObservation, MarkerObservation, ControlMode, ModeRequest, SpeedLimits, MotionCommand/Status)
│   ├── agv_bringup/           # Pusat config YAML (hardware, control, mission, track_graph) & Launch files
│   ├── agv_hardware/          # camera_node, base_driver_node (auto-reconnect), imu_bridge_node, odometry_node
│   ├── agv_perception/        # vision_node terpadu (1x decode -> garis + ArUco pose 3D)
│   ├── agv_control/           # agv_supervisor_node, cmd_vel_mux_node, motion_controller_node + optional/goal_follower_node
│   └── agv_mission/           # mission_node + core/ (graph_planner, route_manager, mission_fsm)
├── dashboard/
│   ├── backend/               # Thin FastAPI Gateway (main.py, ros_gateway.py, ws_hub.py, simulator.py)
│   └── frontend/              # Modular Svelte 5 UI (stores/agv.svelte.js + components/)
├── deploy/systemd/            # Unit service autostart Raspberry Pi 5
└── docs/                      # Dokumentasi arsitektur, hardware, protokol serial, roadmap
```

## Build & Unit Test Cepat

```bash
# Jalankan seluruh unit test tanpa hardware (Firmware Unity Native + ROS 2 Pure Python pytest)
make test-all

# Build seluruh stack (Mega + ESP32-S3 + ROS 2 + Svelte Frontend)
make build-all
```

## Menjalankan Sistem

```bash
# 1. Jalankan seluruh stack ROS 2 (hardware, perception, supervisor, mux, motion, mission)
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch agv_bringup agv_full.launch.py

# 2. (Opsional) Jalankan Dashboard Backend di terminal terpisah
cd dashboard/backend
python3 -m uvicorn main:app --host 0.0.0.0 --port 8000 --workers 1

# 3. (Opsional) Jalankan navigasi titik-ke-titik RViz (/goal_pose)
ros2 launch agv_bringup point_navigation.launch.py
```

## Pemantauan Cepat (Typed Topics)

```bash
ros2 topic echo /agv/control_mode
ros2 topic echo /motion/command
ros2 topic echo /motion/status
ros2 topic echo /mission/state
ros2 topic echo /perception/line
ros2 topic echo /perception/markers
```

## Dokumentasi Terkait

- [Pusat Dokumentasi AGV v2](docs/README.md)
- [01. Arsitektur Sistem](docs/01-architecture.md)
- [02. Landasan Teori & Algoritma](docs/02-theory.md)
- [03. Referensi Hardware, Wiring, & Kalibrasi](docs/03-hardware.md)
- [04. Kontrak Antarmuka & Protokol Komunikasi](docs/04-interfaces.md)
- [05. Panduan Operasional, Node Mandiri, & Troubleshooting](docs/05-operations.md)
- [Roadmap Pengembangan](docs/roadmap.md)
- [Checklist Operasional](docs/checklist.md)
