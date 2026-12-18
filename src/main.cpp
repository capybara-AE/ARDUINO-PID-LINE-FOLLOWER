#include <Arduino.h>

#include "line_sensor.h"
#include "motor.h"
#include "PID.h"
#include "robot_config.h"

namespace {

constexpr bool MOTOR_TEST_ENABLED = !cfg::SENSOR_ONLY && cfg::MOTOR_TEST_PWM > 0;

uint32_t previousControlUs = 0;
uint32_t lastLogMs = 0;
uint32_t lossStartedMs = 0;

bool hasLineHistory = false;
bool lineMissing = false;
float lastError = 0.0f;

int startPwmLimit = 0;
int leftPwm = 0;
int rightPwm = 0;

void applyMotorTargets(int leftTarget, int rightTarget) {
    if (leftTarget == 0 && rightTarget == 0) {
        startPwmLimit = 0;
    } else {
        startPwmLimit = min(cfg::MAX_PWM, startPwmLimit + cfg::START_PWM_STEP);
    }

    leftPwm = min(leftTarget, startPwmLimit);
    rightPwm = min(rightTarget, startPwmLimit);
    setMotors(leftPwm, rightPwm);
}

void steer(float correction, int& leftTarget, int& rightTarget) {
    const float limit = static_cast<float>(cfg::MAX_PWM);
    const float turn = constrain(correction, -limit, limit);
    const float turnMagnitude = turn < 0.0f ? -turn : turn;
    const float base = min(static_cast<float>(cfg::BASE_PWM), limit - turnMagnitude);

    // Sai số dương làm bánh trái nhanh hơn để xe rẽ phải.
    leftTarget = static_cast<int>(constrain(base + turn, 0.0f, limit));
    rightTarget = static_cast<int>(constrain(base - turn, 0.0f, limit));
}

void stopTracking() {
    hasLineHistory = false;
    lineMissing = false;
    lastError = 0.0f;
    resetPid();
}

void printStatus(uint32_t nowMs, const char rawText[], const char lineText[],
                 float error, const __FlashStringHelper* status) {
    if (nowMs - lastLogMs < 100 || Serial.availableForWrite() < 56) return;
    lastLogMs = nowMs;

    Serial.print(F("raw="));
    Serial.print(rawText);
    Serial.print(F(" line="));
    Serial.print(lineText);
    Serial.print(F(" e="));
    Serial.print(static_cast<int>(error));
    Serial.print(F(" L="));
    Serial.print(leftPwm);
    Serial.print(F(" R="));
    Serial.print(rightPwm);
    Serial.print(' ');
    Serial.println(status);
}

void runMotorTest() {
    const int pwm = min(cfg::MOTOR_TEST_PWM, cfg::MAX_PWM);
    Serial.print(F("MOTOR_TEST L=R="));
    Serial.println(pwm);

    const uint32_t startedMs = millis();
    while (millis() - startedMs < 3000) {
        applyMotorTargets(pwm, pwm);
        delay(10);
    }

    applyMotorTargets(0, 0);
    Serial.println(F("MOTOR TEST DONE"));
}

} // namespace

void setup() {
    motorBegin();
    lineSensorBegin();
    Serial.begin(115200);
    Serial.println(F("UNO PID BAO CAO"));

    delay(cfg::START_DELAY_MS);
    if (MOTOR_TEST_ENABLED) runMotorTest();
    previousControlUs = micros();
}

void loop() {
    if (MOTOR_TEST_ENABLED) return;

    const uint32_t nowUs = micros();
    const uint32_t elapsedUs = nowUs - previousControlUs;
    if (elapsedUs < cfg::CONTROL_PERIOD_US) return;
    previousControlUs = nowUs;

    const float dtSeconds = elapsedUs * 1.0e-6f;
    const uint32_t nowMs = millis();
    uint8_t activeCount;
    char rawText[cfg::SENSOR_COUNT + 1];
    char lineText[cfg::SENSOR_COUNT + 1];
    float error = readLineError(activeCount, rawText, lineText);

    int leftTarget = 0;
    int rightTarget = 0;
    const __FlashStringHelper* status = F("STOP");

    if (cfg::SENSOR_ONLY) {
        status = F("CHECK");
    } else if (activeCount == cfg::SENSOR_COUNT) {
        stopTracking(); // Vạch ngang phủ cả 5 mắt.
        status = F("ALL");
    } else if (activeCount > 0) {
        if (lineMissing) resetPidDerivative();
        hasLineHistory = true;
        lineMissing = false;
        lastError = error;

        steer(updatePid(error, dtSeconds), leftTarget, rightTarget);
        status = F("TRACK");
    } else if (hasLineHistory) {
        if (!lineMissing) {
            lineMissing = true;
            lossStartedMs = nowMs;
        }

        if (nowMs - lossStartedMs < cfg::PID_HOLD_MS) {
            error = lastError;
            const float holdCorrection = 3.0f * pid_cfg::KP * error;
            steer(holdCorrection, leftTarget, rightTarget);
            status = F("HOLD");
        } else {
            stopTracking();
        }
    }

    applyMotorTargets(leftTarget, rightTarget);
    printStatus(nowMs, rawText, lineText, error, status);
}