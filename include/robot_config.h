#pragma once

#include <Arduino.h>

namespace cfg {

// OUT1 đến OUT5, với OUT1 ở ngoài cùng bên trái theo chiều xe tiến.
constexpr uint8_t SENSOR_COUNT = 5;
constexpr uint8_t LINE_PINS[SENSOR_COUNT] = {A0, A1, A2, A3, A4};
constexpr int8_t LINE_POSITIONS[SENSOR_COUNT] = {-2, -1, 0, 1, 2};
constexpr float ERROR_SCALE = 1000.0f;
constexpr bool OUT1_IS_LEFTMOST = true;
constexpr uint8_t LINE_ACTIVE_LEVEL = LOW; // Đổi HIGH nếu raw = 1 trên vạch đen.

// L298N: OUT1/OUT2 cho hai motor phải, OUT3/OUT4 cho hai motor trái.
constexpr uint8_t RIGHT_IN1 = 3;
constexpr uint8_t RIGHT_IN2 = 5;
constexpr uint8_t LEFT_IN3 = 6;
constexpr uint8_t LEFT_IN4 = 9;
constexpr bool LEFT_REVERSED = false;
constexpr bool RIGHT_REVERSED = false;

constexpr int BASE_PWM = 85;
constexpr int MAX_PWM = 130;
constexpr int START_PWM_STEP = 14;

static_assert(0 < BASE_PWM && BASE_PWM <= MAX_PWM && MAX_PWM <= 255,
              "Invalid PWM settings");

constexpr uint32_t CONTROL_PERIOD_US = 10000; // 10 ms.
constexpr uint32_t START_DELAY_MS = 1500;
constexpr uint32_t PID_HOLD_MS = 1500; // Tìm lại vạch trong tối đa 1,5 giây.

// Chạy bám line khi SENSOR_ONLY = false và MOTOR_TEST_PWM = 0.
constexpr bool SENSOR_ONLY = false;
constexpr int MOTOR_TEST_PWM = 0; // Đặt 108 để thử cả hai bên trong 3 giây.

} // namespace cfg