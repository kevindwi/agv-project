#pragma once

class PIDController {
public:
  PIDController(float kp, float ki, float kd, float maxIntegral);
  /**
   * @brief Mereset state internal PID (`integral = 0`, `prev_error = 0`).
   *
   * Wajib dipanggil saat motor berhenti, timeout serial, atau transisi state
   * untuk mencegah integral windup dan lonjakan derivatif saat robot mulai bergerak lagi.
   */
  void reset();

  /**
   * @brief Menghitung keluaran kontrol PID roda dengan anti-windup dan saturasi PWM.
   *
   * Integral dibatasi pada `[-max_integral, +max_integral]` untuk mencegah windup.
   * Jika `dt <= 0.0f`, fungsi mengembalikan `0.0f` demi mencegah pembagian dengan nol.
   *
   * @param setpoint Target kecepatan roda dalam satuan [ticks / siklus kontrol]
   *                 (positif = maju, negatif = mundur).
   * @param input    Kecepatan terukur dari encoder dalam satuan [ticks / siklus kontrol]
   *                 (positif = maju, negatif = mundur).
   * @param dt       Interval waktu antar siklus kontrol [s] (nominal `CONTROL_PERIOD_MS / 1000.0f`).
   * @return Perintah PWM bertanda ter-clamp pada `[-255.0f, +255.0f]`
   *         (positif = maju, negatif = mundur).
   */
  float compute(float setpoint, float input, float dt);

private:
  float Kp;
  float Ki;
  float Kd;
  float prev_error;
  float integral;
  float max_integral;
};
