#include "utils.hpp"
#include "config.h"
#include <cmath>
#include <cstdlib>

void alphaFilter(float &val, const float &newVal) { val = (ALPHA * newVal) + ((1 - ALPHA) * val); }

void proportional(int16_t &plant, const ErrorHistory &errors, float k, float step) {
    float error = errors.errors[errors.index];
    float change = (error < 0) ? ((error * k) - step) : ((error * k) + step);
    plant += static_cast<int16_t>(change);
}

void integral(int16_t &plant, const ErrorHistory &errors, float k, float step) {
    float change = (errors.avgError < 0) ? ((errors.avgError * k) - step) : ((errors.avgError * k) + step);
    plant += static_cast<int16_t>(change);
}

void derivative(int16_t &plant, const ErrorHistory &errors, float k, float step) {
    float derErr = (errors.errors[errors.index] - errors.errors[errors.prev_index]) / MAIN_DT;
    float change = (derErr < 0) ? (derErr * k - step) : (derErr * k + step);
    plant += static_cast<int16_t>(change);
}

double correctAltitude(int16_t lidar_distance_mm, float accel_x_g, float accel_y_g) {
    return lidar_distance_mm / sqrt(1 + pow(tan(abs(accel_x_g)), 2) + pow(tan(abs(accel_y_g)), 2)); // Correct for tilt
}