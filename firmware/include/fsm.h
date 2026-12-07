#pragma once

#include "motor.h"
#include "pid.h"
#include "serial_parser.h"

/**
 * @brief Status operasi Finite State Machine (FSM) AGV.
 *
 * Hanya pada state `MOVING` aktuator motor diizinkan berjalan (dengan syarat
 * watchdog serial aktif). Pada seluruh state lain (`IDLE`, `ERROR`, `ESTOP`),
 * motor dipaksa berhenti.
 */
enum class AgvState { IDLE, MOVING, ERROR, ESTOP };

class FSM {
public:
  /**
   * @brief Konstruktor FSM pengendali dua roda penggerak.
   *
   * @note Urutan parameter adalah `(right, left)`, sehingga pemetaan objek motor
   *       kiri/kanan di pemanggil menentukan sisi mana yang menerima `_leftPid`/`_rightPid`.
   */
  FSM(Motor &right, Motor &left);

  void begin();

  /**
   * @brief Menjalankan siklus keamanan (guard state & watchdog) serta kontrol PID motor.
   *
   * Urutan eksekusi dan dampaknya ke aktuator:
   * 1. **State Guard (`_state != MOVING`):** Memaksa stopMotors() dan membuang akumulasi
   *    pulsa encoder agar tidak terbawa ke siklus kontrol berikutnya.
   * 2. **Watchdog Serial (`commandTimedOut()`):** Jika tidak ada frame `C,...` valid selama
   *    `>= SERIAL_COMMAND_TIMEOUT_MS` (500 ms), motor segera dihentikan (`stopMotors()`),
   *    kedua PID direset, pulsa encoder dibuang, dan kontrol ditahan hingga perintah baru masuk.
   * 3. **Loop PID (`CONTROL_PERIOD_MS` = 100 ms):** Membaca delta encoder bertanda [ticks],
   *    menghitung PWM bertanda `[-255..255]` per roda, menggerakkan motor, lalu mengirim
   *    telemetri `E,<leftTicks>,<rightTicks>` ke `SERIAL_COMM`.
   */
  void update();

  /**
   * @brief Membaca frame perintah serial `C,<linear>,<angular>\n` dan me-refresh watchdog.
   *
   * Saat satu frame valid diterima, kecepatan `[m/s]` dan `[rad/s]` dikonversi ke target
   * `[ticks / 100 ms]` melalui Kinematics::computeWheelTicks() dan `_lastCommandTime`
   * diperbarui ke `millis()` untuk menjaga watchdog serial tetap aktif.
   */
  void handleSerial();

  /**
   * @brief Melakukan transisi state FSM dan menerapkan aksi keselamatan ke aktuator.
   *
   * - Transisi ke `IDLE`, `ERROR`, atau `ESTOP`: segera menghentikan kedua motor
   *   (`stopMotors()`), menolkan target tick, mereset kedua PID dan buffer serial parser.
   * - Transisi ke `MOVING`: menyetel `_lastCommandTime = 0` agar watchdog menahan motor
   *   tetap berhenti sampai perintah serial baru yang valid diterima setelah START.
   *
   * @param newState State tujuan (diabaikan jika sama dengan state saat ini).
   */
  void changeState(AgvState newState);

  AgvState state() const;
  const char *stateName() const;
  bool isMoving() const;

private:
  /**
   * @brief Menghentikan motor kiri dan kanan secara bersamaan (`Motor::stop()`).
   */
  void stopMotors();

  /**
   * @brief Mengevaluasi kondisi timeout watchdog perintah serial.
   *
   * Menggunakan selisih `unsigned long` (`millis() - _lastCommandTime`) agar aman
   * terhadap overflow `millis()`.
   *
   * @return `true` jika jeda sejak perintah valid terakhir `>= SERIAL_COMMAND_TIMEOUT_MS`
   *         (500 ms), yang memicu penghentian paksa motor di update().
   */
  bool commandTimedOut() const;

  Motor &_right;
  Motor &_left;
  PIDController _leftPid;
  PIDController _rightPid;
  SerialParser _serialParser;

  AgvState _state;
  unsigned long _stateStartTime;
  unsigned long _lastCommandTime;
  unsigned long _lastControlTime;
  float _targetLeftTicks;
  float _targetRightTicks;
  bool _commandTimedOut;
};
