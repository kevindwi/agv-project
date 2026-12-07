# 03. Referensi Perangkat Keras, Wiring, & Kalibrasi

Dokumen ini merupakan referensi tunggal **100% Code-First** untuk spesifikasi mekanik, pemetaan pin Arduino Mega 2560, koneksi I2C ESP32-S3 + BNO055, periferal Raspberry Pi 5, pemetaan gamepad Rexus Asta GX150 V2, serta prosedur kalibrasi fisik lapangan. Seluruh angka dan pin diverifikasi langsung dari kode sumber proyek.

---

## 1. Spesifikasi Mekanik & Penggerak

Sumber kebenaran: [`firmware/include/robot_constants.h`](../firmware/include/robot_constants.h) dan [`ros2_ws/src/agv_bringup/config/hardware.yaml`](../ros2_ws/src/agv_bringup/config/hardware.yaml).

| Parameter | Simbol | Nilai | Satuan | Keterangan |
| :--- | :---: | :---: | :---: | :--- |
| Diameter roda | $D$ | `0.15` | $\text{m}$ | Jari-jari $R = 0.075\text{ m}$, keliling $C = \pi D \approx 0.47124\text{ m}$ |
| Jarak antar roda (*track width*) | $b$ | `0.48` | $\text{m}$ | Jarak pusat telapak roda kiri ke kanan |
| Pulsa encoder per putaran motor | $\text{PPR}_{\text{motor}}$ | `30` | pulsa/rev | Sinyal `SPEED_OUT` dari driver BLDC (`FALLING`) |
| Rasio gearbox | $G$ | `30` | : 1 | Reduksi mekanik motor ke poros roda |
| Pulsa per putaran roda | $\text{CPR}$ | `900` | pulsa/rev | $30 \times 30 = 900$, resolusi $0.5236\text{ mm/pulsa}$ |
| Offset longitudinal kamera | $d_{\text{offset}}$ | `0.45` | $\text{m}$ | Jarak horizontal kamera di depan poros roda (`mission.yaml`) |
| Sudut pitch kamera | $\theta_{\text{pitch}}$ | `65.0` | $^\circ$ | Kemiringan kamera menunduk dari horizontal |
| Ukuran fisik marker ArUco | $L_{\text{marker}}$ | `0.10` | $\text{m}$ | $10\text{ cm} \times 10\text{ cm}$, kamus `DICT_4X4_50` |

---

## 2. Diagram Blok Koneksi Perangkat Keras

```mermaid
flowchart LR
    subgraph RPI["Raspberry Pi 5 (ROS 2 Jazzy + Dashboard)"]
        USB0["/dev/ttyUSB0 (115200)"]
        ACM0["/dev/ttyACM0 (115200)"]
        VID0["/dev/video0 (320x240 YUYV)"]
        JS0["/dev/input/js0"]
    end

    subgraph MEGA["Arduino Mega 2560"]
        SER1["Serial1 TX1=D18, RX1=D19"]
        ML["Driver BLDC Kiri (PWM D9, INT1 D3)"]
        MR["Driver BLDC Kanan (PWM D10, INT0 D2)"]
        PANEL["Panel Fisik: Start D40, Reset D42, E-Stop D37"]
    end

    subgraph ESP["ESP32-S3-WROOM-1"]
        I2C["I2C Bus (SDA=GPIO8, SCL=GPIO9, 100kHz)"]
        BNO["BNO055 (0x28 / 0x29, IMUPLUS)"]
    end

    USB0 <-->|"USB-TTL UART (C,... / E,...)"| SER1
    ACM0 <-->|"USB-CDC / UART (I,... / S,...)"| ESP
    I2C <--> BNO
    VID0 <-->|"USB Camera"| CAM["Kamera Depan 65 deg"]
    JS0 <-->|"USB Receiver"| PAD["Gamepad Rexus Asta GX150 V2"]
```

---

## 3. Pinout Arduino Mega 2560

Sumber kebenaran: [`firmware/include/board_pins.h`](../firmware/include/board_pins.h).

### 3.1 Komunikasi Serial

| Antarmuka | Port Hardware | Pin Mega 2560 | Baud Rate | Fungsi |
| :--- | :--- | :--- | :---: | :--- |
| `SERIAL_DEBUG` | `Serial` (USB) | USB-B on-board | `115200` | Log diagnostik & debug startup |
| `SERIAL_COMM` | `Serial1` (UART1) | `TX1 = D18`, `RX1 = D19` | `115200` | Link dua arah ke Raspberry Pi 5 (`base_driver_node`) |

> [!IMPORTANT]
> Pastikan level tegangan UART antara Raspberry Pi 5 / USB-TTL adapter dan `Serial1` Arduino Mega sesuai (gunakan USB-to-TTL CH340/CP2102/FTDI 5V-tolerant atau *logic level shifter* 3.3V ↔ 5V, serta hubungkan jalur `GND` bersama).

### 3.2 Driver Motor BLDC Kiri & Kanan

Driver BLDC dikendalikan oleh kelas [`MotorDriver`](../firmware/src/hal/motor_driver.h). Karena posisi pemasangan motor kiri dan kanan saling berlawanan secara fisik pada sasis, arah maju (`FORWARD_DIR`) memiliki logika berlawanan:

- **Motor Kiri:** `LEFT_FORWARD_DIR = DIR_CW` (`true` / `HIGH`)
- **Motor Kanan:** `RIGHT_FORWARD_DIR = DIR_CCW` (`false` / `LOW`)

| Sinyal Driver BLDC | Motor Kiri (`LEFT_*`) | Motor Kanan (`RIGHT_*`) | Tipe / Mode | Fungsi & Polaritas |
| :--- | :---: | :---: | :--- | :--- |
| `START_STOP` | `D22` | `D28` | Digital Output | Mengaktifkan / mematikan output driver (`MOTOR_START` / `MOTOR_STOP`) |
| `RUN_BRAKE` | `D23` | `D29` | Digital Output | Melepas rem (`MOTOR_RUN`) atau pengereman dinamis (`MOTOR_BRAKE`) |
| `DIR` | `D24` | `D30` | Digital Output | Arah putaran (`CW` = `HIGH`, `CCW` = `LOW`) |
| `INT_VR` | `D25` | `D31` | Digital Output | Memilih sumber referensi kecepatan eksternal PWM (`HIGH`) |
| `PWM` | `D9` | `D10` | PWM Output (8-bit) | Referensi kecepatan `0..255` (output PID roda) |
| `SPEED_OUT` | `D3` (`INT1`) | `D2` (`INT0`) | External Interrupt | Feedback pulsa kecepatan BLDC, dipicu pada sisi turun (`FALLING`) |
| `ALARM_RESET` | `D26` | `D32` | Digital Output | Pulsa reset alarm fault pada driver BLDC |

### 3.3 Panel Tombol Fisik & E-Stop

Sumber kebenaran: [`firmware/include/board_pins.h`](../firmware/include/board_pins.h) dan [`firmware/src/hal/panel_io.cpp`](../firmware/src/hal/panel_io.cpp).

| Tombol Panel | Pin Mega 2560 | Mode Input | Logika Aktif | Debounce | Perilaku di [`SafetyFsm`](../firmware/src/app/safety_fsm.cpp) |
| :--- | :---: | :--- | :--- | :---: | :--- |
| `START_STOP_BTN_PIN` | `D40` | `INPUT_PULLUP` | **Active LOW** (tekan ke GND) | `50 ms` | *Rising-edge* toggle `IDLE` ↔ `RUNNING` |
| `RESET_BTN_PIN` | `D42` | `INPUT_PULLUP` | **Active LOW** (tekan ke GND) | `50 ms` | *Rising-edge* reset alarm driver & keluar dari `EMERGENCY` (hanya jika E-Stop sudah dilepas) |
| `E_STOP_BTN_PIN` | `D37` | `INPUT_PULLUP` | **Active HIGH** (NC terbuka = `HIGH`) | *Level-triggered* | Selama pin membaca `HIGH`, sistem terkunci pada state `EMERGENCY` dan motor langsung di-brake. Dirancang fail-safe untuk saklar jamur **Normally-Closed (NC)**: jika kabel putus atau tombol ditekan, rangkaian terbuka → `INPUT_PULLUP` menarik ke `HIGH` → E-Stop aktif seketika. |

---

## 4. ESP32-S3 + Sensor IMU BNO055

Sumber kebenaran: [`firmware_imu/platformio.ini`](../firmware_imu/platformio.ini), [`firmware_imu/include/config.h`](../firmware_imu/include/config.h), dan [`firmware_imu/src/bno055.cpp`](../firmware_imu/src/bno055.cpp).

### 4.1 Spesifikasi Board & Wiring I2C

| Parameter | Nilai | Keterangan |
| :--- | :--- | :--- |
| Board PlatformIO | `esp32-s3-devkitc-1` | Framework Arduino, `flash_mode = dio`, `upload_speed = 460800` |
| Serial Monitor / Stream | `115200 bps` | Dual output: hardware `Serial` + USB-CDC `USBSerial` non-blocking (`setTxTimeoutMs(0)`) |
| `I2C_SDA_PIN` | `GPIO 8` | Jalur data I2C ke pin `SDA` BNO055 |
| `I2C_SCL_PIN` | `GPIO 9` | Jalur clock I2C ke pin `SCL` BNO055 |
| `I2C_CLOCK_HZ` | `100000` (`100 kHz`) | Dipilih `100 kHz` (bukan 400 kHz) untuk mengakomodasi *clock stretching* BNO055 |
| `I2C_TIMEOUT_MS` | `50 ms` | Timeout transaksi `Wire.setTimeOut(50)` |
| Alamat I2C BNO055 | `0x28` (primer), `0x29` (alt) | Auto-probe saat inisialisasi; Chip ID wajib `0xA0` |
| Laju Publikasi | `50 Hz` (`20 ms`) | Auto-reconnect sensor setiap `1000 ms` jika I2C terputus |

### 4.2 Peta Register & Faktor Skala BNO055

Mode operasi yang dikonfigurasi adalah **`IMUPLUS` (`0x08`)**: menggabungkan akselerometer + giroskop (6-DOF) dan menonaktifkan magnetometer agar bebas dari gangguan medan magnet motor BLDC dan rangka besi AGV.

| Register | Alamat | Nilai / Ukuran | Skala Konversi | Output Frame `I,...` |
| :--- | :---: | :--- | :--- | :--- |
| `REG_CHIP_ID` | `0x00` | `0xA0` (1 byte) | — | Verifikasi keberadaan sensor |
| `REG_UNIT_SEL` | `0x3B` | `0x00` | — | $\text{m/s}^2$, $\text{dps}$, derajat, Celsius |
| `REG_OPR_MODE` | `0x3D` | `0x08` (`IMUPLUS`) | — | Sensor fusion 6-DOF relatif |
| `REG_PWR_MODE` | `0x3E` | `0x00` (`NORMAL`) | — | Mode daya penuh |
| `REG_GYR_DATA_X_LSB` | `0x14..0x19` | 3 × `int16_t` LE | $\text{raw} / 16.0 \times \frac{\pi}{180}$ | `gx, gy, gz` ($\text{rad/s}$) |
| `REG_QUA_DATA_W_LSB` | `0x20..0x27` | 4 × `int16_t` LE | $\text{raw} / 16384.0$ | `qx, qy, qz, qw` (unit quaternion) |
| `REG_LIA_DATA_X_LSB` | `0x28..0x2D` | 3 × `int16_t` LE | $\text{raw} / 100.0$ | `ax, ay, az` ($\text{m/s}^2$, linear accel) |
| `REG_CALIB_STAT` | `0x35` | 1 byte bitfield | `sys[7:6]`, `gyr[5:4]`, `acc[3:2]` | `calSys, calGyro, calAccel` (`0..3`) |

---

## 5. Periferal Raspberry Pi 5 & Pemetaan Gamepad

Sumber kebenaran: [`ros2_ws/src/agv_bringup/config/hardware.yaml`](../ros2_ws/src/agv_bringup/config/hardware.yaml), [`deploy/systemd/agv-ros.service`](../deploy/systemd/agv-ros.service), dan [`ros2_ws/src/agv_control/agv_control/core/gamepad_mapper.py`](../ros2_ws/src/agv_control/agv_control/core/gamepad_mapper.py).

### 5.1 Daftar Device Linux & Grup Akses

User yang menjalankan ROS 2 (dan unit `systemd`) wajib tergabung dalam grup `dialout`, `video`, dan `input`.

| Perangkat | Device Default | Fallback | Parameter Kunci | Node Pemilik |
| :--- | :--- | :--- | :--- | :--- |
| Arduino Mega 2560 (USB-TTL) | `/dev/ttyUSB0` | — | `115200 bps`, reconnect `2.0 s` | `base_driver_node` |
| ESP32-S3 BNO055 | `/dev/ttyACM0` | `/dev/ttyACM1`, `/dev/ttyUSB1` | `115200 bps`, auto-fallback | `imu_bridge_node` |
| Kamera USB | `/dev/video0` (`index: 0`) | — | `320x240 @ 30 FPS`, `YUYV` | `camera_node` |
| Gamepad Rexus Asta GX150 V2 | `/dev/input/js0` (`device_id: 0`) | — | `deadzone: 0.12`, `autorepeat: 20 Hz` | `joy_node` |

### 5.2 Pemetaan Tombol & Axis Gamepad (Rexus Asta GX150 V2)

[`GamepadMapper`](../ros2_ws/src/agv_control/agv_control/core/gamepad_mapper.py) mendeteksi tata letak gamepad secara otomatis berdasarkan panjang array `buttons` (`>= 14` = HID/Android 15-tombol; `< 14` = XInput 11-tombol):

| Kontrol Fisik | Indeks HID (≥14) | Indeks XInput (11) | Aksi di `agv_supervisor_node` |
| :--- | :---: | :---: | :--- |
| **B** | `buttons[1]` | `buttons[1]` | **Aktifkan E-Stop** (`estop_on`) |
| **X** | `buttons[3]` | `buttons[2]` | **Lepas E-Stop** (`estop_off`) |
| **Y** | `buttons[4]` | `buttons[3]` | Pindah ke mode **AUTO** (`mode_auto`) |
| **Back / Select** | `buttons[10]` | `buttons[6]` | Pindah ke mode **IDLE** (`mode_idle`) |
| **Start** | `buttons[11]` | `buttons[7]` | Pindah ke mode **MANUAL** (`mode_manual`) |
| **LB** (tahan) | `buttons[6]` | `buttons[4]` | **Deadman switch** kecepatan normal (`65%` dari `max_linear_speed`) |
| **RB** (tahan) | `buttons[7]` | `buttons[5]` | **Deadman switch** mode **Turbo** (`100%` dari `max_linear_speed`) |
| **Left Stick Y** / **D-Pad Y** | `axes[1]` / `axes[7]` | `axes[1]` / `axes[7]` | Kecepatan linear (`+1.0` = maju, `-1.0` = mundur) |
| **Left Stick X** / **D-Pad X** | `axes[0]` / `axes[6]` | `axes[0]` / `axes[6]` | Kecepatan angular (`+1.0` = putar kiri/CCW, `-1.0` = kanan/CW) |

> [!TIP]
> Robot **tidak akan bergerak** dalam mode `MANUAL_JOY` jika tombol deadman (`LB` atau `RB`) tidak ditahan. Begitu `LB`/`RB` dilepas, target kecepatan langsung menjadi `(0.0, 0.0)`.

---

## 6. Prosedur Kalibrasi Fisik Lapangan

Lakukan tiga kalibrasi berikut setiap kali terjadi perubahan ban, *gearbox*, posisi kamera, atau perbaikan wiring panel:

### 6.1 Kalibrasi Jarak Lurus 2.00 Meter (`WHEEL_DIAMETER_M` & `PULSES_PER_WHEEL_REV`)
1. Tandai garis start dan garis finish tepat $d_{\text{aktual}} = 2.00\text{ m}$ di lantai datar.
2. Jalankan `agv_core.launch.py` dan pantau `/odom` (`pose.pose.position.x`).
3. Jalankan robot lurus ke depan menggunakan gamepad hingga pusat roda tepat menyentuh garis $2.00\text{ m}$.
4. Catat nilai $d_{\text{odom}}$ yang terbaca. Jika galat $> 2\%$:
   $$D_{\text{baru}} = D_{\text{lama}} \times \frac{d_{\text{aktual}}}{d_{\text{odom}}}$$
5. Perbarui nilai `WHEEL_DIAMETER_M` di [`firmware/include/robot_constants.h`](../firmware/include/robot_constants.h) **dan** `wheel_diameter_m` di [`ros2_ws/src/agv_bringup/config/hardware.yaml`](../ros2_ws/src/agv_bringup/config/hardware.yaml) agar kedua lapisan selalu sinkron.

### 6.2 Kalibrasi Rotasi 360° (`WHEEL_SEPARATION_M` & Arah Yaw IMU)
1. Tandai orientasi awal sasis di lantai (misalnya sejajar garis lurus).
2. Putar robot di tempat tepat $360^\circ$ berlawanan arah jarum jam (CCW / ke kiri).
3. Verifikasi tanda yaw pada `/imu/data`: putaran CCW **harus** menghasilkan kenaikan yaw positif ($\Delta \psi > 0$). Jika terbalik (negatif), ubah `invert_imu_yaw: true` di [`hardware.yaml`](../ros2_ws/src/agv_bringup/config/hardware.yaml).
4. Untuk kalibrasi cadangan *encoder-only* (`use_imu: false`), hitung:
   $$b_{\text{baru}} = b_{\text{lama}} \times \frac{\theta_{\text{odom}}}{2\pi}$$
   dan perbarui `WHEEL_SEPARATION_M` serta `wheel_separation_m`.

### 6.3 Pengujian E-Stop Level-Triggered (Wajib Sebelum Operasi)
1. Nyalakan sistem dan tekan tombol `START` (`D40`) hingga Mega masuk state `RUNNING`.
2. Tekan tombol jamur **E-Stop** (`D37` terbuka → `HIGH`): pastikan kedua motor langsung berhenti (*brake*) dalam $< 100\text{ ms}$.
3. Sambil E-Stop **masih tertekan**, tekan tombol `RESET` (`D42`): verifikasi sistem **tetap terkunci** pada `EMERGENCY` dan tidak bisa dijalankan.
4. Putar/lepaskan tombol E-Stop hingga kembali tertutup (`LOW`), lalu tekan `RESET` (`D42`), kemudian `START` (`D40`): verifikasi sistem kembali ke `RUNNING` dengan aman.
