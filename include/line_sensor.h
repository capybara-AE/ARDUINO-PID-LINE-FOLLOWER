#pragma once

#include <stdint.h>

void lineSensorBegin();
// Hai chuỗi đều cần 6 ký tự, tính cả ký tự kết thúc.
float readLineError(uint8_t& activeCount, char rawText[], char lineText[]);