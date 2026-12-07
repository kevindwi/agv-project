#pragma once
#include <Arduino.h>

class Motor {
public:
  Motor(uint8_t pinStartStop, uint8_t pinRunBrake, uint8_t pinDir,
        uint8_t pinIntVr, uint8_t pinPwm, uint8_t pinSpeed,
        bool forwardDirection = true);

  void begin();

  /**
   * @brief Menggerakkan motor dengan perintah PWM bertanda.
   *
   * Urutan aktuasi ke driver: atur pin arah (`_pinDir`), tulis duty cycle
   * (`_pinPwm`), lalu aktifkan enable (`_pinStartStop = HIGH`).
   *
   * @param pwm Nilai PWM bertanda dalam rentang `[-PWM_MAX, +PWM_MAX]` (`-255..255`,
   *            nilai di luar rentang akan di-clamp ke `PWM_MAX`).
   *            - `pwm > 0`: putaran maju (`_pinDir = _forwardDirection`).
   *            - `pwm < 0`: putaran mundur (`_pinDir = !_forwardDirection`).
   *            - `pwm == 0`: mendelegasikan ke stop() untuk mematikan motor.
   */
  void set(int pwm);

  /**
   * @brief Menghentikan aktuasi motor segera.
   *
   * Menurunkan `_pinStartStop` ke `LOW` dan menetapkan `_pinPwm` ke `PWM_MIN` (0).
   * Pin `_pinRunBrake` tetap `HIGH` sesuai inisialisasi di begin().
   */
  void stop();

  /**
   * @brief Mengambil dan mereset jumlah delta pulsa encoder secara atomik.
   *
   * Menyimpan register `SREG` lalu menonaktifkan interrupt sementara selama
   * pembacaan dan reset `_pulseCount` agar tidak terjadi race condition dengan ISR.
   *
   * @return Delta pulsa bertanda [ticks] sejak pemanggilan terakhir.
   *         Nilai positif (`> 0`) menunjukkan putaran maju, negatif (`< 0`) mundur.
   */
  long getAndResetPulses();

  /**
   * @brief Handler pencacah pulsa encoder yang dipanggil dari ISR (`INT0`/`INT1`, `FALLING`).
   *
   * Pulsa hanya dihitung saat `_pinStartStop == HIGH` (pulsa saat motor nonaktif/coasting
   * diabaikan). Arah cacahan ditentukan dari `_pinDir`: increment (`+1`) jika sesuai
   * `_forwardDirection` (maju), decrement (`-1`) jika berlawanan (mundur).
   */
  void countEncoderPulse();

  static Motor *_instances[2];

private:
  uint8_t _pinStartStop;
  uint8_t _pinRunBrake;
  uint8_t _pinDir;
  uint8_t _pinIntVr;
  uint8_t _pinPwm;
  uint8_t _pinSpeed;
  bool _forwardDirection;
  volatile long _pulseCount;
};
