#include <unity.h>

#include "kinematics.h"
#include "pid_controller.h"
#include "serial_parser.h"

namespace {
const Kinematics::WheelParams kParams{0.15f, 0.48f, 900, 0.1f};
} // namespace

void test_kinematics_straight_forward() {
  const auto targets = Kinematics::computeWheelTicks(0.20f, 0.0f, kParams);
  // metersPerTick = pi * 0.15 / 900 ~= 0.000523599 -> 0.02 / 0.000523599 ~= 38.197 ticks
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 38.197f, targets.leftTicks);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 38.197f, targets.rightTicks);
}

void test_kinematics_rotate_ccw_in_place() {
  const auto targets = Kinematics::computeWheelTicks(0.0f, 1.0f, kParams);
  // vL = -0.24 m/s, vR = +0.24 m/s
  TEST_ASSERT_TRUE(targets.leftTicks < 0.0f);
  TEST_ASSERT_TRUE(targets.rightTicks > 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -targets.leftTicks, targets.rightTicks);
}

void test_pid_proportional_default_kf_zero() {
  PIDController pid(0.2f, 0.0f, 0.0f, 20.0f, 0.0f);
  const float out = pid.compute(50.0f, 10.0f, 0.1f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.0f, out);
}

void test_pid_feedforward_and_clamping() {
  PIDController pid(0.5f, 1.0f, 0.0f, 10.0f, 2.0f);
  const float out = pid.compute(200.0f, 0.0f, 0.1f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 255.0f, out);
}

void test_pid_zero_dt_returns_zero() {
  PIDController pid(1.0f, 1.0f, 1.0f, 20.0f, 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.compute(10.0f, 0.0f, 0.0f));
}

void test_serial_parser_valid_command() {
  SerialParser parser;
  const char *frame = "C,0.2500,-0.4000\n";
  float lin = 0.0f;
  float ang = 0.0f;
  bool parsed = false;
  for (const char *p = frame; *p != '\0'; ++p) {
    parsed = parser.feed(*p, lin, ang);
  }
  TEST_ASSERT_TRUE(parsed);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.25f, lin);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.40f, ang);
}

void test_serial_parser_rejects_corrupt_and_recovers() {
  SerialParser parser;
  float lin = 0.0f;
  float ang = 0.0f;

  const char *bad = "X,0.2,0.1\nC,abc,0.1\nC,0.1\n";
  for (const char *p = bad; *p != '\0'; ++p) {
    TEST_ASSERT_FALSE(parser.feed(*p, lin, ang));
  }

  const char *good = "C,-0.15,0.30\r\n";
  bool parsed = false;
  for (const char *p = good; *p != '\0'; ++p) {
    parsed = parser.feed(*p, lin, ang);
  }
  TEST_ASSERT_TRUE(parsed);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.15f, lin);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.30f, ang);
}

void test_serial_parser_handles_buffer_overflow() {
  SerialParser parser;
  float lin = 0.0f;
  float ang = 0.0f;

  for (int i = 0; i < 64; ++i) {
    TEST_ASSERT_FALSE(parser.feed('1', lin, ang));
  }
  TEST_ASSERT_FALSE(parser.feed('\n', lin, ang));

  const char *good = "C,0.10,0.00\n";
  bool parsed = false;
  for (const char *p = good; *p != '\0'; ++p) {
    parsed = parser.feed(*p, lin, ang);
  }
  TEST_ASSERT_TRUE(parsed);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.10f, lin);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_kinematics_straight_forward);
  RUN_TEST(test_kinematics_rotate_ccw_in_place);
  RUN_TEST(test_pid_proportional_default_kf_zero);
  RUN_TEST(test_pid_feedforward_and_clamping);
  RUN_TEST(test_pid_zero_dt_returns_zero);
  RUN_TEST(test_serial_parser_valid_command);
  RUN_TEST(test_serial_parser_rejects_corrupt_and_recovers);
  RUN_TEST(test_serial_parser_handles_buffer_overflow);
  return UNITY_END();
}
