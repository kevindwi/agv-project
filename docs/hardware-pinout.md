# Pemetaan Hardware & Pinout (Hardware Pinout)

Seluruh pemetaan pin GPIO, PWM, interrupt encoder, tombol fisik, alamat bus I2C, dan port perangkat di dokumen ini diambil langsung dari file konfigurasi dan firmware sumber (`firmware/`, `firmware_imu/`, `ros2_ws/`, `deploy/systemd/`).

---

## 1. Arduino Mega 2560 (`firmware/`)

- **PlatformIO Environment:** `megaatmega2560`, platform `atmelavr`, framework `arduino`, `monitor_speed = 115200` (`firmware/platformio.ini`).
- **Sumber konfigurasi:** `firmware/include/config.h`, `firmware/src/main.cpp`, `firmware/src/drivers/motor.cpp`, `firmware/include/button.h`.

### 1.1 Pin Driver Motor & Encoder

> **Catatan Audit Kode (Penting saat Pengkabelan):**
> 1. Pada `firmware/include/config.h`, komentar di atas blok makro `L_*` bertuliskan `// PIN MOTOR KANAN` dan di atas blok `R_*` bertuliskan `// PIN MOTOR KIRI`.
> 2. Pada `firmware/src/main.cpp` baris 9–13, objek `motorRight` memakai pin `R_*` (`DIR_CW`), `motorLeft` memakai pin `L_*` (`DIR_CCW`), lalu dipassing ke `FSM fsm(motorLeft, motorRight);` sedangkan deklarasi konstruktor di `firmware/src/app/fsm.cpp` adalah `FSM::FSM(Motor &right, Motor &left)`. Pastikan fisik kabel kiri/kanan mengacu pada perilaku aktual hasil uji di lapangan dan jangan menukar makro tanpa menguji arah putar serta tanda encoder.
> 3. Makro `L_ALARM_RESET` (`D32`) dan `R_ALARM_RESET` (`D26`) didefinisikan di `config.h`, tetapi belum diinisialisasi/digunakan di `Motor::begin()`.

| Makro (`config.h`) | Pin Arduino Mega | Mode / Fungsi di Kode | Keterangan |
|---|---|---|---|
| `L_START_STOP` | **D28** | `OUTPUT` (HIGH = jalan, LOW = stop) | Enable/Stop driver motor grup `L_*` (`motorLeft`, `DIR_CCW = false`) |
| `L_RUN_BRAKE` | **D29** | `OUTPUT` (di-set tetap `HIGH` di `begin()`) | Sinyal Run/Brake driver motor |
| `L_DIR` | **D30** | `OUTPUT` | Arah putar (`LOW` = maju untuk `motorLeft`) |
| `L_INT_VR` | **D31** | `INPUT` (komentar kode: kabel I/O dijumper) | Pemilih kontrol kecepatan eksternal |
| `L_PWM` | **D10** | `OUTPUT` (`analogWrite`, `0..255`) | Sinyal PWM kecepatan motor grup `L_*` |
| `L_SPEED_OUT` | **D2** | `INPUT_PULLUP`, Interrupt **`INT0`** (`FALLING`) | Input pulsa encoder (`countEncoderPulse()`) |
| `L_ALARM_RESET` | **D32** | Belum dikonfigurasi di `Motor::begin()` | Cadangan reset alarm driver motor |
| `R_START_STOP` | **D22** | `OUTPUT` (HIGH = jalan, LOW = stop) | Enable/Stop driver motor grup `R_*` (`motorRight`, `DIR_CW = true`) |
| `R_RUN_BRAKE` | **D23** | `OUTPUT` (di-set tetap `HIGH` di `begin()`) | Sinyal Run/Brake driver motor |
| `R_DIR` | **D24** | `OUTPUT` | Arah putar (`HIGH` = maju untuk `motorRight`) |
| `R_INT_VR` | **D25** | `INPUT` (komentar kode: kabel I/O dijumper) | Pemilih kontrol kecepatan eksternal |
| `R_PWM` | **D9** | `OUTPUT` (`analogWrite`, `0..255`) | Sinyal PWM kecepatan motor grup `R_*` |
| `R_SPEED_OUT` | **D3** | `INPUT_PULLUP`, Interrupt **`INT1`** (`FALLING`) | Input pulsa encoder (`countEncoderPulse()`) |
| `R_ALARM_RESET` | **D26** | Belum dikonfigurasi di `Motor::begin()` | Cadangan reset alarm driver motor |

*(Catatan pembacaan encoder pada `motor.cpp`: interrupt `countEncoderPulse()` hanya menghitung pulsa ketika `digitalRead(_pinStartStop) == HIGH`; arah increment/decrement ditentukan dari `digitalRead(_pinDir) == _forwardDirection`.)*

### 1.2 Pin Tombol Fisik (`firmware/include/config.h`, `main.cpp`, `button.h`)

| Makro | Pin Arduino Mega | Mode Pin | Logika Aktif | Debounce | Fungsi |
|---|---|---|---|---|---|
| `START_STOP_BTN_PIN` | **D40** | `INPUT_PULLUP` | **Active LOW** | `50 ms` | Toggle `IDLE ↔ MOVING` |
| `RESET_BTN_PIN` | **D42** | `INPUT_PULLUP` | **Active LOW** | `50 ms` | Reset dari `ESTOP` / `ERROR` ke `IDLE` |
| `E_STOP_BTN_PIN` | **D37** | `INPUT_PULLUP` | **Active HIGH** (NC / *Normally Closed* terputus saat ditekan) | `50 ms` | Memicu `AgvState::ESTOP` |

### 1.3 Bus Serial & Konstanta Mekanik/Kontrol Arduino Mega

| Parameter | Nilai di Kode (`config.h` / `main.cpp`) | Keterangan |
|---|---|---|
| `SERIAL_DEBUG` (`Serial`) | USB (D0/D1), `115200` baud | Log debug FSM & status |
| `SERIAL_COMM` (`Serial1`) | **TX1 = D18**, **RX1 = D19**, `115200` baud | Komunikasi serial ke SBC (`/dev/ttyUSB0`) |
| `WHEEL_DIAMETER_M` | `0.15 m` (`15 cm`) | Diameter roda penggerak |
| `WHEEL_SEPARATION_M` | `0.48 m` (`48 cm`) | Jarak antar roda penggerak |
| `PULSES_PER_REV` | `30` | Pulsa per putaran poros motor |
| `GEAR_RATIO` | `30` | Rasio gearbox `30:1` |
| `PULSES_PER_WHEEL_REV` | `900` | `30 × 30` pulsa per putaran penuh roda |
| `CONTROL_PERIOD_MS` | `100 ms` (`10 Hz`) | Periode loop PID & pengiriman telemetri `E,...` |
| PID Roda (`WHEEL_PID_*`) | `Kp = 0.2`, `Ki = 0.0`, `Kd = 0.0`, `MAX_INTEGRAL = 20.0` | Output PWM diklem pada `[-255, +255]` |

---

## 2. ESP32-S3-WROOM-1 + Sensor IMU BNO055 (`firmware_imu/`)

- **PlatformIO Environment:** `esp32-s3-devkitc-1`, platform `espressif32`, framework `arduino`, `flash_mode = dio`, `partitions = default.csv` (kompatibel varian `N4`/`N8`/`N16`), `monitor_speed = 115200`, `upload_speed = 460800` (`firmware_imu/platformio.ini`).
- **Sumber konfigurasi:** `firmware_imu/include/config.h`, `firmware_imu/src/bno055.cpp`, `firmware_imu/src/main.cpp`.

### 2.1 Pinout I2C & Koneksi BNO055

| Pin Modul BNO055 | Pin ESP32-S3-WROOM-1 | Konfigurasi di Kode | Keterangan |
|---|---|---|---|
| `SDA` | **GPIO 8** (`I2C_SDA_PIN = 8`) | `Wire.begin(8, 9)` | Jalur data I2C |
| `SCL` | **GPIO 9** (`I2C_SCL_PIN = 9`) | `I2C_CLOCK_HZ = 100000` (`100 kHz`), `Wire.setTimeOut(50)` | Clock `100 kHz` & `endTransmission(true)` untuk kestabilan *clock-stretching* BNO055 |
| `VIN` / `VCC` | `5V` atau `3V3` (sesuai regulator modul) | — | Modul dengan regulator 3.3V pada `VIN` disarankan ke `5V` |
| `GND` | `GND` | — | Ground bersama |
| `PS0` / `PS1` | `GND` (LOW) | — | Memastikan BNO055 beroperasi pada mode I2C (bukan UART/HID) |

### 2.2 Alamat Bus & Register BNO055 yang Digunakan (`bno055.cpp`)

| Item | Alamat / Nilai | Keterangan |
|---|---|---|
| Alamat I2C Primer | **`0x28`** (`BNO055_ADDR_PRIMARY`) | Dipindai pertama saat `imu.begin()` (`ADR`/`COM3` = LOW) |
| Alamat I2C Fallback | **`0x29`** (`BNO055_ADDR_ALT`) | Dipindai otomatis jika `0x28` tidak merespons (`ADR`/`COM3` = HIGH) |
| Verifikasi Chip ID | Register `0x00` == **`0xA0`** | Validasi identitas Bosch BNO055 |
| Mode Operasi | Register `0x3D` = **`0x08` (`MODE_IMUPLUS`)** | Fusi hardware 6-DOF (Gyro + Accel) tanpa magnetometer agar bebas interferensi motor DC |
| Pengaturan Unit & Power | `PAGE_ID (0x07) = 0x00`, `PWR_MODE (0x3E) = 0x00`, `UNIT_SEL (0x3B) = 0x00`, `SYS_TRIGGER (0x3F) = 0x00` | Power normal, satuan `m/s²` & `dps`, osilator internal |
| Register Data Dibaca (`50 Hz`) | `GYR_DATA (0x14..0x19)`, `QUA_DATA (0x20..0x27)`, `LIA_DATA (0x28..0x2D)`, `CALIB_STAT (0x35)` | Dibaca tiap `PUBLISH_PERIOD_MS = 20 ms` |
| Output USB-C ESP32-S3 | `Serial` (UART0) & `USBSerial` (`HWCDC`, `setTxTimeoutMs(0)`) @ `115200` baud | Kedua port USB-C board aktif bersamaan secara non-blocking |

---

## 3. Pemetaan Peripheral pada SBC (Raspberry Pi 5)

- **Grup akses Linux di `deploy/systemd/agv-ros.service`:** `SupplementaryGroups=dialout video input` (User `arashi`).

| Perangkat | Device Linux Default | Parameter Konfigurasi | Lokasi File Konfigurasi |
|---|---|---|---|
| Arduino Mega 2560 (`Serial1` via USB-TTL) | `/dev/ttyUSB0` | `baud_rate: 115200`, `timeout_sec: 0.5` | `ros2_ws/src/agv_bringup/config/robot_params.yaml` |
| ESP32-S3-WROOM-1 (BNO055 IMU) | `/dev/ttyACM0` *(fallback `/dev/ttyACM1`, `/dev/ttyUSB1`)* | `baud_rate: 115200`, `frame_id: "base_link"`, `reconnect_interval_sec: 2.0` | `ros2_ws/src/agv_bringup/config/imu_params.yaml` |
| Kamera USB (V4L2) | Index `0` (`/dev/video0`) | `320×240 @ 30.0 FPS`, `pixel_format: "YUYV"`, `camera_offset_m: 0.45 m`, `camera_pitch_deg: 45.0°`, marker ArUco `0.10 m` | `ros2_ws/src/agv_bringup/config/camera_params.yaml`, `ros2_ws/src/agv_mission/config/route_scenario.yaml` |
| Gamepad Rexus Asta GX150 V2 (Dongle USB 2.4 GHz) | `/dev/input/js0` (`device_id: 0`) | `deadzone: 0.12`, `autorepeat_rate: 20.0 Hz`; auto-detect mapping **HID 15-tombol** (`LB=6, RB=7, B=1, X=3, Y=4, Back=10, Start=11`) & **XInput 11-tombol** (`LB=4, RB=5, B=1, X=2, Y=3, Back=6, Start=7`); `axes[1]` maju/mundur, `axes[0]` belok, `axes[7]/axes[6]` D-Pad | `ros2_ws/src/agv_bringup/config/joy_params.yaml`, `dashboard/backend/ros_bridge.py`, `ros2_ws/src/agv_bringup/agv_bringup/joy_teleop_node.py` |
