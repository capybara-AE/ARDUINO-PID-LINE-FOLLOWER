#pragma once

namespace pid_cfg {

// Hệ số PID cho sai số từ -2000 đến +2000.
constexpr float KP = 0.040f;
constexpr float KI = 0.001f;
constexpr float KD = 0.0009f;
constexpr float D_FILTER_TIME_CONSTANT_SECONDS = 0.025f; // 25 ms.

constexpr float MAX_I_PWM = 18.0f;

} // namespace pid_cfg

float updatePid(float error, float dtSeconds);
void resetPidDerivative();
void resetPid();