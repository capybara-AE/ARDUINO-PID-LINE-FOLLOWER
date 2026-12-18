#include "line_sensor.h"
#include "robot_config.h"

void lineSensorBegin() {
    for (uint8_t pin : cfg::LINE_PINS) {
        pinMode(pin, INPUT_PULLUP);
    }
}

float readLineError(uint8_t& activeCount, char rawText[], char lineText[]) {
    activeCount = 0;
    int positionSum = 0;

    for (uint8_t i = 0; i < cfg::SENSOR_COUNT; ++i) {
        const int level = digitalRead(cfg::LINE_PINS[i]);
        const bool seesLine = level == cfg::LINE_ACTIVE_LEVEL;
        rawText[i] = level == HIGH ? '1' : '0';
        lineText[i] = seesLine ? '1' : '0';

        if (seesLine) {
            positionSum += cfg::LINE_POSITIONS[i];
            ++activeCount;
        }
    }

    rawText[cfg::SENSOR_COUNT] = '\0';
    lineText[cfg::SENSOR_COUNT] = '\0';
    if (activeCount == 0) return 0.0f;

    const float error = cfg::ERROR_SCALE * positionSum / activeCount;
    return cfg::OUT1_IS_LEFTMOST ? error : -error;
}