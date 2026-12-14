#pragma once
#include "config.h"
#include <Adafruit_DPS310.h>
#include <Arduino.h>
#include <stdint.h>

/* ----- Sensor Data Structs ----- */
struct IMUData {
    float accel_x_g = 0;
    float accel_y_g = 0;
    float accel_z_g = 0;
    float gyro_x_dps = 0;
    float gyro_y_dps = 0;
    float gyro_z_dps = 0;
}; // 24 bytes

struct SensorData { // Stores the last few readings from each sensor
    IMUData imudata{};
    int16_t lidar_distance_mm = -1;
    float altitude_mm = -1;
    sensors_event_t pressure = {};
};

struct SensorDataHistory { // Stores the last few readings from each sensor
    uint8_t index = 0;
    uint8_t prev_index = 0;
    SensorData data[NUM_DATA_VALS] = {};
    float avgLidarDist = 0;

    // Advances index, called before reading new sensor data
    void advanceIndex() {
        prev_index = index;
        index = getNextIndex();
    }

    uint8_t getNextIndex() { return (index + 1) & (NUM_DATA_VALS - 1); }

    // Updates history with new sensor data
    void updateHistory(SensorData newData) {
        if (newData.lidar_distance_mm < 0) {
            newData.lidar_distance_mm = data[prev_index].lidar_distance_mm;
        }
        if (newData.pressure.pressure <= 0) {
            newData.pressure = data[prev_index].pressure;
        }
        avgLidarDist += static_cast<float>(newData.lidar_distance_mm - data[index].lidar_distance_mm) / NUM_DATA_VALS;
        data[index] = newData;
    }
};

/* ----- Sensor Setup ----- */
void setupSensors();
void initDrivers(); // Sets sensor function pointers to HW versions
void setBasePressure(float pressure);

/* ----- Sensor Reading Functions ----- */
void readSensors(SensorData &data); // Read all sensors

void readGyro(SensorData &data);     // Read from Gyro
void readLidar(SensorData &data);    // Read from Lidar TOF sensor
void readPressure(SensorData &data); // Read from pressure sensor
void readAltPres(SensorData &data);  // Read altitude from pressure sensor

bool readingsStable(const SensorData data); // Returns true if readings are stable enough for takeoff

/* ----- Sensor function selection for testing ----- */
using SensorFunc = void (*)(SensorData &data);
void setGyroFunc(SensorFunc);
void setLidarFunc(SensorFunc);
void setPressureFunc(SensorFunc);
void setAltPresFunc(SensorFunc);