# Pusat Dokumentasi — AGV Project v2

Selamat datang di dokumentasi resmi **Autonomous Guided Vehicle (AGV) v2** (branch `refactor/clean-v2`). Seluruh dokumen di folder ini disusun dengan prinsip **Code-First**: setiap diagram, tabel pinout, nama topik, rumus, dan nilai parameter diekstrak langsung dari kode sumber aktual pada `firmware/`, `firmware_imu/`, `ros2_ws/src/`, `dashboard/`, dan `deploy/`.

---

## Peta Baca Berdasarkan Kebutuhan

| Tujuan Anda | Mulai Dari Dokumen Ini |
|---|---|
| Memahami gambaran besar sistem, alur data, & state machine | [`01-architecture.md`](01-architecture.md) |
| Mempelajari dasar teori, rumus matematis, & contoh hitungan nyata robot | [`02-theory.md`](02-theory.md) |
| Merangkai kabel, memeriksa pinout Mega/ESP32/RPi 5, atau kalibrasi fisik | [`03-hardware.md`](03-hardware.md) |
| Mengintegrasikan topik ROS 2, serial UART, atau WebSocket Dashboard | [`04-interfaces.md`](04-interfaces.md) |
| Build, unit test, menjalankan node mandiri (`ros2 run`), & troubleshooting | [`05-operations.md`](05-operations.md) |
| Memantau target tahapan pengembangan & checklist pameran | [`roadmap.md`](roadmap.md) & [`checklist.md`](checklist.md) |

---

## Ringkasan Spesifikasi Sistem

| Komponen | Spesifikasi Aktual di Kode |
|---|---|
| **Penggerak** | Differential Drive Mobile Robot (DDMR), $D = 0{,}15\text{ m}$, $b = 0{,}48\text{ m}$ |
| **Encoder** | 1-kanal per roda, $30\text{ PPR} \times 30{:}1\text{ gearbox} = 900\text{ CPR}$ ($0{,}5236\text{ mm/tick}$) |
| **MCU Aktuator** | Arduino Mega 2560 (`firmware/`), PID roda $10\text{ Hz}$, UART1 `115200` bps |
| **MCU Sensor IMU** | ESP32-S3-WROOM-1 + Bosch BNO055 (`firmware_imu/`), I2C `100 kHz`, mode `IMUPLUS` 6-DOF @ $50\text{ Hz}$ |
| **Komputer Utama** | Raspberry Pi 5 — **ROS 2 Jazzy** (6 paket modular, komunikasi **100% Typed Topics**) |
| **Kamera & Visi** | V4L2 USB Camera `320×240 @ 30 FPS` (`YUYV`), deteksi garis Otsu + ArUco `DICT_4X4_50` ($10\text{ cm}$) |
| **Teleoperasi & UI** | Gamepad Rexus Asta GX150 V2 (auto-detect HID/XInput) + Web Dashboard FastAPI & Svelte 5 |

---

## Daftar Dokumen

1. **[01 — Arsitektur Sistem](01-architecture.md):** 4 lapisan komputasi, 6 paket ROS 2, diagram alur data, FSM tiap lapisan, dan matriks failsafe 7 lapis.
2. **[02 — Landasan Teori & Pemodelan Matematis](02-theory.md):** Kinematika DDMR, fusi odometri Encoder+IMU, visi garis Otsu/Moments, estimasi pose ArUco PnP & *Dynamic Creep*, kontrol PID dua loop + *Slew-Rate Limiter* + LCTT, graf topologi *Heading-Aware Dijkstra*, dan rekayasa keselamatan.
3. **[03 — Hardware, Pinout, & Kalibrasi](03-hardware.md):** Pinout jujur Mega 2560, register & koneksi I2C ESP32-S3 BNO055, perangkat peripheral Raspberry Pi 5, dan prosedur uji kalibrasi fisik.
4. **[04 — Kontrak Antarmuka & Protokol](04-interfaces.md):** Protokol serial polos (`C`/`E` & `I`/`S`), daftar lengkap Typed Topics ROS 2, definisi `.msg`, konvensi satuan SI, dan protokol WebSocket `/ws`.
5. **[05 — Panduan Operasional, Testing, & Troubleshooting](05-operations.md):** `Makefile`, unit test otomatis (Unity C++ & pytest), launch files, perintah `ros2 run` mandiri untuk ke-11 node, instalasi `systemd`, dan *troubleshooting* berlapis.
6. **Dokumentasi Komponen:** [`firmware/README.md`](../firmware/README.md) · [`dashboard/README.md`](../dashboard/README.md) · [`roadmap.md`](roadmap.md) · [`checklist.md`](checklist.md)
