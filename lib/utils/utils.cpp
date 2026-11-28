#include "utils.h"
#include "config.h"
#include <cmath>
#include <cstdlib>

void proportional(int16_t &plant, float error, float k, float step) {
    float change = (error < 0) ? (error * k - step) : (error * k + step);
    plant += static_cast<int16_t>(change);
}

void integral(int16_t &plant, float *recentVals, float desired, float k, float step) {
    float avgErr = 0;
    for (int i = 0; i < NUM_DATA_VALS; i++) {
        avgErr += desired - recentVals[i];
    }
    avgErr /= NUM_DATA_VALS;

    float change = (avgErr < 0) ? ((avgErr * k) - step) : ((avgErr * k) + step);
    plant += static_cast<int16_t>(change);
}

void integral(int16_t &plant, const int16_t *recentVals, float desired, float k, float step) {
    float avgErr = 0;
    for (int i = 0; i < NUM_DATA_VALS; i++) {
        avgErr += desired - recentVals[i];
    }
    avgErr /= NUM_DATA_VALS;

    float change = (avgErr < 0) ? ((avgErr * k) - step) : ((avgErr * k) + step);
    plant += static_cast<int16_t>(change);
}

void derivative(int16_t &plant, float derErr, float k, float step) {
    float change = (derErr < 0) ? (derErr * k - step) : (derErr * k + step);
    plant += static_cast<int16_t>(change);
}

double correctAltitude(int16_t lidar_distance_mm, float accel_x_g, float accel_y_g) {
    return lidar_distance_mm / sqrt(1 + pow(tan(abs(accel_x_g)), 2) + pow(tan(abs(accel_y_g)), 2)); // Correct for tilt
}