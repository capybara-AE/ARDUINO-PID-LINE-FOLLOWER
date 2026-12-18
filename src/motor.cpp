#include "motor.h"
#include "robot_config.h"

namespace {
constexpr uint8_t LEFT_PWM_PIN = cfg::LEFT_REVERSED ? cfg::LEFT_IN3 : cfg::LEFT_IN4;
constexpr uint8_t RIGHT_PWM_PIN = cfg::RIGHT_REVERSED ? cfg::RIGHT_IN2 : cfg::RIGHT_IN1;
}

void motorBegin() {
    const uint8_t pins[] = {
        cfg::RIGHT_IN1, cfg::RIGHT_IN2, cfg::LEFT_IN3, cfg::LEFT_IN4
    };

    for (uint8_t pin : pins) {
        digitalWrite(pin, LOW);
        pinMode(pin, OUTPUT);
    }
}

void setMotors(int leftPwm, int rightPwm) {
    // Mỗi bên dùng một chân IN phát PWM. Chân IN còn lại giữ LOW.
    analogWrite(LEFT_PWM_PIN, constrain(leftPwm, 0, 255));
    analogWrite(RIGHT_PWM_PIN, constrain(rightPwm, 0, 255));
}