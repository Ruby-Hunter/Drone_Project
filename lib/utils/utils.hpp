#pragma once
#include "config.h"
#include <cstdint>

struct ErrorHistory {
    uint8_t index = 0;
    uint8_t prev_index = 0;
    float errors[NUM_DATA_VALS] = {};
    float avgError = 0;

    void advanceIndex() {
        prev_index = index;
        index = getNextIndex();
    }

    uint8_t getNextIndex() { return (index + 1) & (NUM_DATA_VALS - 1); }
};

void alphaFilter(float &val, const float &newVal);

void proportional(int16_t &plant, const ErrorHistory &errors, float k, float step); // Proportional Control in PID
void integral(int16_t &plant, const ErrorHistory &errors, float k, float step);     // Integral Control in PID
void derivative(int16_t &plant, const ErrorHistory &errors, float k, float step);   // Derivative Control in PID

double correctAltitude(
    int16_t lidar_distance_mm, float accel_x_g, float accel_y_g
); // Corrects lidar distance based on tilt of drone