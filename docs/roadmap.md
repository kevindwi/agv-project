# Roadmap Pengembangan AGV v2 (Capstone Design ARASHI)

> **Pembaruan:** Desember 2026 (Arsitektur Clean Architecture v2)  
> **Target Utama:** Pameran Capstone Design di Rektorat UNESA  
> **Arsitektur Acuan:** 4 Lapisan & 6 Paket ROS 2 Jazzy (`agv_interfaces`, `agv_bringup`, `agv_hardware`, `agv_perception`, `agv_control`, `agv_mission`) + Firmware Mega 2560 + ESP32-S3 BNO055 + Dashboard FastAPI/Svelte 5.  
> **Rujukan Detail:** [01. Arsitektur](01-architecture.md) · [02. Landasan Teori](02-theory.md) · [05. Operasional](05-operations.md)

---

## 1. Skenario Demo Minimum (Target Pameran)

Robot AGV berjalan otonom di lintasan bergaris berbentuk **graf H (`CP1`–`CP6`)** dengan pengawasan operator melalui **Web IoT Dashboard** dan **Gamepad**:

1. **Start & Pilih Tujuan:** Operator mengaktifkan mode `AUTO` (dari Web Dashboard atau tombol `Y` gamepad) lalu memilih target stasiun (misalnya `CP3` atau `CP6`).
2. **Perencanaan Rute Otomatis:** `mission_node` menjalankan *Heading-Aware Dijkstra* di atas graf [`track_graph.yaml`](../ros2_ws/src/agv_bringup/config/track_graph.yaml) untuk menyusun urutan aksi (`straight`, `left`, `right`, `u_turn`, `stop`).
3. **Navigasi & Persimpangan:** Robot mengikuti garis secara halus, mendeteksi marker ArUco di setiap persimpangan (`101`, `102`), melakukan *Dynamic Creep* ke titik tengah poros roda, lalu berputar presisi menggunakan fusi **IMU BNO055 + Wide ROI (LCTT)**.
4. **Tiba di Stasiun Akhir:** Robot berhenti sempurna di checkpoint tujuan dan memperbarui `/mission/state` ke `ARRIVED`.
5. **Telemetri & Keselamatan Real-Time:** Posisi $(x, y, \theta)$, kecepatan linear/angular, RPM roda, status misi, serta metrik CPU/RAM/suhu RPi 5 tampil live di Web Dashboard (`http://<IP-RPi>:8000`), dilindungi 7 lapis failsafe termasuk E-Stop fisik *level-triggered*.

---

## 2. Pencapaian yang Sudah Selesai (Milestone AGV v2)

- [x] **Refaktor Menyeluruh Clean Architecture v2 (`refactor/clean-v2`):**
  - **Firmware Mega 2560 (`firmware/`):** Pemisahan `board_pins.h`, `robot_constants.h`, Pure C++ `lib/{kinematics,pid,protocol}`, `src/hal/{motor_driver,panel_io}`, dan `src/app/safety_fsm` (*level-triggered E-Stop*, tanpa checksum, 8/8 Unity native tests lulus).
  - **Firmware IMU (`firmware_imu/`):** ESP32-S3 + BNO055 I2C (`IMUPLUS` 6-DOF @ `50 Hz`, dual serial output).
  - **ROS 2 Jazzy (`ros2_ws/src/`):** 6 paket berlapis menggunakan **100% Typed Topics** (tanpa ROS 2 Service), `vision_node` terpadu (1× decode), `agv_supervisor_node` + `cmd_vel_mux_node` (multiplexer prioritas tunggal), `motion_controller_node`, `mission_node` (Dijkstra topologi), dan modul opsional `goal_follower_node` (16/16 pytest lulus).
  - **Web Dashboard (`dashboard/`):** Thin FastAPI Gateway (`main.py`, `ros_gateway.py`, `ws_hub.py`, `simulator.py`) + modular Svelte 5 UI (`stores/agv.svelte.js` + 7 komponen, 0 build warnings).
  - **Deployment & Build:** `Makefile` terpadu (`make test-all`, `make build-all`) dan unit `systemd` (`agv-ros.service`, `agv-dashboard.service`).
  - **Dokumentasi Code-First:** 6 dokumen terstruktur di [`docs/`](README.md) termasuk landasan teori matematis dan perintah mandiri untuk seluruh 11 node.

---

## 3. Alur Tahapan Validasi Menuju Pameran

```mermaid
flowchart TD
    F1["FASE 1: Validasi Motor, IMU BNO055, E-Stop & Odometri Fisik"]
    F2["FASE 2: Tuning Line Follower & Uji Kontrol Manual (Gamepad + Web)"]
    F3["FASE 3: Validasi ArUco Approach + Dynamic Creep + Stop"]
    F4["FASE 4: Uji End-to-End Graf Topologi H (CP1 - CP6)"]
    F5["FASE 5: Uji Jaringan Wi-Fi & Dashboard Produksi"]
    F6["FASE 6: Autostart systemd, Gladi Bersih Venue, & Code Freeze"]

    F1 --> F2 --> F3 --> F4 --> F5 --> F6
```

---

## 4. Rincian Setiap Fase

### FASE 1 — Validasi Motor, IMU BNO055, E-Stop, & Odometri Fisik
- **Fokus:** Memastikan seluruh lapisan perangkat keras v2 terkalibrasi dan aman sebelum robot melaju otonom.
- **Target Capaian:**
  - Jalan lurus `2.00 m` menghasilkan $\Delta x \approx 2.00\text{ m}$ ($\pm 5\text{ cm}$) pada `/odom`.
  - Putar di tempat $360^\circ$ CCW menghasilkan $\Delta\psi \approx +360^\circ$ ($\pm 5^\circ$) dengan fusi IMU BNO055 aktif (`use_imu: true`).
  - E-Stop fisik (`D37`) mengunci state `EMERGENCY` secara *level-triggered* dan tidak dapat di-reset selama tombol masih tertekan.
- **Rujukan Prosedur:** [03. Referensi Hardware §6 (Kalibrasi Fisik)](03-hardware.md#6-prosedur-kalibrasi-fisik-lapangan) & [05. Operasional §4.1](05-operations.md#41-layer-hardware--lokalisasi-hardwareyaml).

### FASE 2 — Tuning Line Follower & Validasi Kontrol Manual
- **Fokus:** Memastikan pelacakan garis stabil tanpa osilasi dan perpindahan mode manual/otonom mulus.
- **Target Capaian:**
  - Garis lurus & tikungan dilalui mulus dengan $K_p = 0.4, K_d = 0.06$ di [`control.yaml`](../ros2_ws/src/agv_bringup/config/control.yaml).
  - Gamepad Rexus Asta GX150 V2 (deadman `LB`/`RB`, ganti mode `Start`/`Back`/`Y`, E-Stop `B`/`X`) dan Web Joystick bekerja tanpa konflik pada `cmd_vel_mux_node`.
- **Rujukan Prosedur:** [03. Referensi Hardware §5.2](03-hardware.md#52-pemetaan-tombol--axis-gamepad-rexus-asta-gx150-v2) & [05. Operasional §4.3](05-operations.md#43-layer-supervisor-multiplexer--kontrol-gerak-controlyaml).

### FASE 3 — Validasi ArUco Approach, Dynamic Creep, & Stop
- **Fokus:** Memastikan posisi berhenti robot tepat di atas poros roda saat marker ArUco terdeteksi.
- **Target Capaian:**
  - Debounce 3 frame (`confirm_frames: 3`) menghilangkan *false trigger*.
  - *Dynamic Creep* ($\theta_{\text{pitch}} = 65^\circ$, $d_{\text{offset}} = 0.45\text{ m}$) membawa pusat poros roda tepat di atas titik marker dengan galat $\le 5\text{ cm}$.
- **Rujukan Teori:** [02. Landasan Teori §4 (ArUco PnP & Dynamic Creep)](02-theory.md).

### FASE 4 — Uji End-to-End Graf Topologi H (`CP1`–`CP6`)
- **Fokus:** Eksekusi rute multi-checkpoint bolak-balik menggunakan *Heading-Aware Dijkstra* dan belok LCTT.
- **Target Capaian:**
  - Rute `CP1 → CP3`, `CP3 → CP6`, dan `CP6 → CP1` berhasil dijalankan penuh dari perintah `/mission/goal`.
  - Tidak terjadi *double trigger* di persimpangan `101`/`102` (*visited latch* bekerja).
  - Garis cabang selalu terkunci ulang saat fase `SEEKING_LINE` dengan *Wide ROI*.
- **Rujukan Prosedur:** [05. Operasional §4.4](05-operations.md#44-layer-misi-topologi-missionyaml--track_graphyaml).

### FASE 5 — Validasi Jaringan Wi-Fi & Web Dashboard Produksi
- **Fokus:** Operasi penuh oleh operator dari browser tanpa membuka terminal SSH.
- **Target Capaian:**
  - Dashboard (`http://<IP-RPi>:8000`) terhubung ke ROS 2 (`ros_active: true`), menampilkan peta lintasan H, telemetri `10 Hz`, dan log sistem secara real-time.
  - Pemilihan waypoint, pengaturan batas kecepatan (`ConfigModal`), dan tombol E-Stop software bekerja responsif.
- **Rujukan Prosedur:** [04. Kontrak Antarmuka §5](04-interfaces.md#5-protokol-websocket-dashboard-ws) & [05. Operasional §5](05-operations.md#5-menjalankan-web-dashboard-online--simulasi-offline).

### FASE 6 — Autostart `systemd`, Gladi Bersih Venue, & Code Freeze
- **Fokus:** Kesiapan 100% di gedung pameran Rektorat UNESA.
- **Target Capaian:**
  - `agv-ros.service` dan `agv-dashboard.service` berjalan otomatis saat RPi 5 menyala (*cold boot*).
  - Uji pencahayaan aula pameran (antisipasi refleksi lantai mengilap pada kamera).
  - Validasi daya tahan baterai untuk 5–10 kali demo beruntun + baterai cadangan siaga.
  - **Code Freeze** minimal H-3 sebelum pameran.
- **Rujukan Prosedur:** [05. Operasional §6 & §7](05-operations.md#6-deployment-autostart-systemd).

---

## 5. Matriks Jadwal Menuju Pameran

| Tahap | Fokus Utama | Status |
| :--- | :--- | :---: |
| **Fondasi v2** | Refaktor Clean Architecture (Mega + ESP32 + 6 Paket ROS 2 + Dashboard Svelte 5 + Unit Tests + Docs) | **Selesai** |
| **Fase 1 & 2** | Validasi ulang motor, IMU BNO055, E-Stop level-triggered, odometri 2 m / $360^\circ$, & gamepad/line follower | *Siap Uji Fisik* |
| **Fase 3 & 4** | Uji fisik Dynamic Creep ArUco & skenario rute topologi graf H (`CP1`–`CP6`) | *Menunggu Fase 1–2* |
| **Fase 5 & 6** | Uji Wi-Fi pameran, instalasi `systemd` autostart, gladi bersih venue, & Code Freeze | *Menunggu Fase 3–4* |
| **Hari H** | **Pameran Capstone Design (Rektorat UNESA)** | *Target Akhir* |
