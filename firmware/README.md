# Firmware AGV v2 (Arduino Mega 2560)

Firmware *low-level* untuk Arduino Mega 2560 yang menerima perintah kecepatan dari ROS 2 melalui `Serial1` (`TX1=D18`, `RX1=D19`), menjalankan **Safety FSM** dengan *level-triggered E-Stop*, menghitung kinematika balik DDMR, mengendalikan dua motor BLDC dengan loop PID tertutup (`100 ms`), dan mengirim delta pulsa encoder kembali ke Raspberry Pi 5.

## Struktur v2 (Clean Architecture)

```text
firmware/
├── platformio.ini                 # Environment megaatmega2560 & native (unit test)
├── include/
│   ├── board_pins.h               # Pemetaan pin Mega 2560 (BLDC kiri/kanan, tombol, Serial1)
│   └── robot_constants.h          # Konstanta mekanik, PID roda, & timeout serial
├── lib/                           # Pure C++ tanpa dependensi Arduino (bisa diuji di host!)
│   ├── kinematics/                # Inverse kinematics DDMR (v, ω -> RPM kiri/kanan)
│   ├── pid/                       # PID diskrit + feedforward + anti-windup
│   └── protocol/                  # Parser frame ASCII C,<lin>,<ang> & encoder E,<dL>,<dR>
├── src/
│   ├── main.cpp                   # Entry point Arduino (setup & loop non-blocking)
│   ├── hal/
│   │   ├── motor_driver.*         # Abstraksi driver BLDC (PWM, DIR, brake, alarm reset, ISR encoder)
│   │   └── panel_io.*             # Pembacaan tombol START/STOP, RESET (debounce) & E-Stop (level-triggered)
│   └── app/
│       └── safety_fsm.*           # FSM IDLE/RUNNING/EMERGENCY, watchdog 500 ms, & loop PID 100 ms
└── test/                          # Unity unit tests (pio test -e native)
```

## Build, Test, & Flash

```bash
pio test -e native                 # Jalankan unit test Pure C++ di PC tanpa board (8/8 tests)
pio run -e megaatmega2560          # Kompilasi firmware Arduino Mega 2560
pio run -e megaatmega2560 -t upload # Flash ke board via USB-B
pio device monitor                 # Monitor debug 115200 bps (USB onboard)
```

## Protokol Serial & Keselamatan

- **Frame perintah (RPi → Mega):** `C,<linear_x>,<angular_z>\n` (satuan $\text{m/s}$ dan $\text{rad/s}$, plain ASCII tanpa checksum).
- **Frame telemetri (Mega → RPi):** `E,<left_ticks>,<right_ticks>\n` (delta pulsa encoder bertanda per siklus `100 ms`).
- **E-Stop Level-Triggered (`D37`):** Active HIGH (rancang bangun fail-safe untuk saklar jamur NC). Selama `D37` membaca `HIGH`, sistem terkunci pada `EMERGENCY` dan tidak dapat di-reset.
- **Watchdog Serial:** Motor otomatis mengerem jika tidak ada frame `C,...` valid selama $\ge 500\text{ ms}$.

Referensi lengkap: [03. Referensi Hardware](../docs/03-hardware.md) dan [04. Kontrak Antarmuka](../docs/04-interfaces.md).
