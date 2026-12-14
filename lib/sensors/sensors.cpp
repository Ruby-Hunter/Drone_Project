#include "sensors.hpp"
#include "I2Cdev.h"
#include "MPU6050.h"
#include "config.h"
#include "utils.hpp"
#include <Adafruit_VL53L1X.h>
#include <Arduino.h>
#include <Wire.h>
#include <cmath>

#define LIDAR_ATTEMPTS 3

// sensor objects
Adafruit_VL53L1X lidar;
Adafruit_DPS310 dps;
MPU6050 mpu;

// values for readings
static int16_t ax, ay, az;
static int16_t gx, gy, gz;
static sensors_event_t temp, pressure;
static float basePressure = -1;

// Active function pointers
static SensorFunc gyroFunc;
static SensorFunc lidarFunc;
static SensorFunc pressureFunc;
static SensorFunc altPresFunc;

// MARK: Filters
template <typename T> static T alphaFilter(T lastVal, T curVal) { return (ALPHA * curVal) + ((1 - ALPHA) * lastVal); }

template <typename T> static bool lowPassFilter(T lastVal, T curVal, T max) { return abs(curVal - lastVal) < max; }

// MARK: HW Funcs
static void readGyroHW(SensorData &data) {
    // x and y are switched because I put on the gyro sensor sideways
    mpu.getAcceleration(&ay, &ax, &az);
    mpu.getRotation(&gy, &gx, &gz);

    // Accelerometer Range: [-2, 2]. If it passes low pass filter, apply alpha filter and update
    // data
    float ax_g = ax / TWO_GS_FORCE;
    float ay_g = ay / TWO_GS_FORCE;
    float az_g = az / TWO_GS_FORCE;
    // if(lowPassFilter(data.imudata.accel_x_g, ax_g, ACCEL_LP_MAX_G)){ data.imudata.accel_x_g =
    // alphaFilter(data.imudata.accel_x_g, ax_g); } if(lowPassFilter(data.imudata.accel_y_g, ay_g, ACCEL_LP_MAX_G)){
    // data.imudata.accel_y_g = alphaFilter(data.imudata.accel_y_g, ay_g); } if(lowPassFilter(data.imudata.accel_z_g,
    // az_g, ACCEL_LP_MAX_G)){ data.imudata.accel_z_g = alphaFilter(data.imudata.accel_z_g, az_g); }

    // Gyro Range: [-180, 180]
    float gx_dps = gx / GYRO_DPS;
    float gy_dps = gy / GYRO_DPS;
    float gz_dps = gz / GYRO_DPS;
    // if(lowPassFilter(data.imudata.gyro_x_dps, gx_dps, GYRO_LP_MAX_DPS)){ data.imudata.gyro_x_dps =
    // alphaFilter(data.imudata.gyro_x_dps, gx_dps); } if(lowPassFilter(data.imudata.gyro_y_dps, gy_dps,
    // GYRO_LP_MAX_DPS)){ data.imudata.gyro_y_dps = alphaFilter(data.imudata.gyro_y_dps, gy_dps); }
    // if(lowPassFilter(data.imudata.gyro_z_dps, gz_dps, GYRO_LP_MAX_DPS)){ data.imudata.gyro_z_dps =
    // alphaFilter(data.imudata.gyro_z_dps, gz_dps); }

    data.imudata.accel_x_g = ax_g;
    data.imudata.accel_y_g = ay_g;
    data.imudata.accel_z_g = az_g;
    data.imudata.gyro_x_dps = gx_dps;
    data.imudata.gyro_y_dps = gy_dps;
    data.imudata.gyro_z_dps = gz_dps;
}

static void readLidarHW(SensorData &data) {
    if (lidar.dataReady()) {
        for (size_t i = 0; i < LIDAR_ATTEMPTS; i++) {
            int16_t distance = lidar.distance();
            if (distance != -1) {
                // Distance in millimeters
                data.lidar_distance_mm = correctAltitude(distance, data.imudata.accel_x_g, data.imudata.accel_y_g);
                break;
            }
        }
        lidar.clearInterrupt(); // Reset data ready flag
    }
}

static void readPressureHW(SensorData &data) { // TODO: filter
    data.pressure.pressure = -1;
    if (dps.pressureAvailable()) {
        dps.getEvents(&temp, &pressure);
        data.pressure = pressure;
    }
}

static void readAltPresHW(SensorData &data) {
    data.altitude_mm = NAN;
    if (dps.pressureAvailable() && basePressure >= 0) {
        data.altitude_mm = dps.readAltitude(basePressure) * 1000.0f;
    }
}

// MARK: Setup Funcs
void setupSensors() {
    Serial.println("Initializing I2C...");
    Wire.setSCL(I2C_SCL);
    Wire.setSDA(I2C_SDA);
    Wire.begin();          // default SCL = PB6, SDA = PB7
    Wire.setClock(400000); // 400kHz I2C speed

    Serial.println("Initializing Gyro...");
    mpu.initialize();
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
    mpu.setDLPFMode(MPU6050_DLPF_BW_98); // 20, 42, 98, 188, 256 Hz
    mpu.setRate(0);                      // 1000 Hz sample rate (1000 / (1 + [0]) = 1000)

    Serial.println("Initializing LIDAR...");
    bool lidarStart = lidar.begin(0x29, &Wire);
    lidar.startRanging();

    Serial.println("Initializing Pressure...");
    bool dpsStart = dps.begin_I2C(0x77, &Wire);
    dps.configurePressure(DPS310_64HZ, DPS310_4SAMPLES);
    dps.configureTemperature(DPS310_4HZ, DPS310_4SAMPLES);

    Serial.println("Setting up sensor function pointers...");
    initDrivers();
    Serial.println("Sensors initialized");
}

void initDrivers() {
    gyroFunc = readGyroHW;
    lidarFunc = readLidarHW;
    pressureFunc = readPressureHW;
    altPresFunc = readAltPresHW;
}

void setGyroFunc(SensorFunc func) { gyroFunc = func; }
void setLidarFunc(SensorFunc func) { lidarFunc = func; }
void setPressureFunc(SensorFunc func) { pressureFunc = func; }
void setAltPresFunc(SensorFunc func) { altPresFunc = func; }

void setBasePressure(float pressure) { basePressure = pressure; }

// MARK: Read Funcs
void readGyro(SensorData &data) {
    if (gyroFunc != nullptr) {
        gyroFunc(data);
    }
}

void readLidar(SensorData &data) {
    if (lidarFunc != nullptr) {
        lidarFunc(data);
    }
}

void readPressure(SensorData &data) {
    if (pressureFunc != nullptr) {
        pressureFunc(data);
    }
}

void readAltPres(SensorData &data) {
    if (altPresFunc != nullptr) {
        altPresFunc(data);
    }
}

// MARK: ReadSensors
void readSensors(SensorData &data) {
    readGyro(data);
    readLidar(data);
    readAltPres(data);
}

bool readingsStable(const SensorData data) {
    return abs(data.imudata.accel_x_g) < MOTION_THRESHOLD * 2.5 && abs(data.imudata.accel_y_g) < MOTION_THRESHOLD * 2.5;
    // return abs(data.imudata.accel_x_g) < MOTION_THRESHOLD && abs(data.imudata.accel_y_g) < MOTION_THRESHOLD &&
    // abs(data.imudata.accel_z_g) < MOTION_THRESHOLD;
}
