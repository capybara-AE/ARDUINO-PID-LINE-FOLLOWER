#include <Arduino.h>
#include "PID.h"

namespace {
float integralPwm = 0.0f;
float derivativePwm = 0.0f;
float previousError = 0.0f;
bool hasPreviousError = false;
}

float updatePid(float error, float dtSeconds) {
    const float proportional = pid_cfg::KP * error;

    integralPwm += pid_cfg::KI * error * dtSeconds;
    integralPwm = constrain(integralPwm, -pid_cfg::MAX_I_PWM, pid_cfg::MAX_I_PWM);

    if (hasPreviousError) {
        const float errorChange = error - previousError;
        const float filterTimeSeconds = pid_cfg::D_FILTER_TIME_CONSTANT_SECONDS;
        // Bộ lọc thông thấp bậc một cho khâu D, rời rạc hóa bằng Euler lùi.
        derivativePwm = (filterTimeSeconds * derivativePwm + pid_cfg::KD * errorChange) /
                        (filterTimeSeconds + dtSeconds);
    }
    previousError = error;
    hasPreviousError = true;

    return proportional + integralPwm + derivativePwm;
}

void resetPidDerivative() {
    derivativePwm = 0.0f;
    hasPreviousError = false;
}

void resetPid() {
    integralPwm = 0.0f;
    resetPidDerivative();
}