#pragma once
#include <stdint.h>

#ifdef UNIT_TEST
#define MOTOR1 1
#define MOTOR2 2
#define MOTOR3 3
#define MOTOR4 4
#define LED_PIN 13
#define DRONE_POWER 5
#define I2C_SCL 6
#define I2C_SDA 7
#else
#define MOTOR1 PA0
#define MOTOR2 PA8
#define MOTOR3 PA9
#define MOTOR4 PA10
#define LED_PIN PC13
#define DRONE_POWER PA4
#define I2C_SCL PB6
#define I2C_SDA PB7
#endif

// Real Time Delays
constexpr uint32_t MAIN_DELAY_MS = 20;                                  // Main loop delay
constexpr float MAIN_DT = 0.001f * static_cast<float>(MAIN_DELAY_MS);   // Cntrl loop time delta
constexpr uint32_t SENSOR_DELAY_MS = 10;                                // Sensor read delay
constexpr float SENS_DT = 0.001f * static_cast<float>(SENSOR_DELAY_MS); // Sens Time delta
constexpr uint32_t SERIAL_DELAY_MS = 250;                               // Serial output delay
constexpr uint32_t STARTUP_TIME_MS = 1500;
constexpr uint32_t MAX_STARTUP_COUNT = STARTUP_TIME_MS / MAIN_DELAY_MS;
constexpr uint32_t LANDED_TIME_MS = 3000;
constexpr uint32_t MAX_LANDED_COUNT = LANDED_TIME_MS / MAIN_DELAY_MS;

constexpr uint8_t MAIN_AVERAGE_SAMPLES = MAIN_DELAY_MS / SENSOR_DELAY_MS;
constexpr uint8_t SERIAL_AVERAGE_SAMPLES = SERIAL_DELAY_MS / SENSOR_DELAY_MS;

// Conversion factors
constexpr float TWO_GS_FORCE = 16384.0f;
constexpr float GYRO_DPS = 131.0f;                        // Divide raw data by this for Degrees Per Second (DPS)
constexpr float PRESSURE_CHANGE_TO_ALTITUDE_MM = 0.0001f; // 1 hPa = 0.01 m altitude

// Thresholds
constexpr float ALTITUDE_THRESHOLD_MM = 10.0f;  // in mm
constexpr float MOTION_THRESHOLD = 0.03f;       // in G's
constexpr float PRESSURE_THRESHOLD_HPA = 0.01f; // In hPa
constexpr uint8_t MOVEMENT_THRESHOLD = 10;

// PID Constants
constexpr long MAX_PWM_CHANGE = 15;
constexpr uint8_t NUM_DATA_VALS = 16; // How many past sensor vals stored for I term; For cur math, multiple of 2

constexpr float DESIRED_ROLL = 0.0f;
constexpr float DESIRED_PITCH = 0.0f;
constexpr float DESIRED_YAW = 0.0f;

constexpr float P_PITCH = 3.2f;
constexpr float I_PITCH = 2.0f;
constexpr float D_PITCH = 0.5f;

constexpr float P_ROLL = 3.2f;
constexpr float I_ROLL = 2.0f;
constexpr float D_ROLL = 0.5f;

constexpr float P_ALTITUDE = 0.8f;
constexpr float I_ALTITUDE = 0.5f;
constexpr float D_ALTITUDE = 0.2f;

constexpr float P_YAW = 2.0f;
constexpr float I_YAW = 1.0f;
constexpr float D_YAW = 0.5f;

// Sensor Constants
constexpr float ALPHA = 0.8f;
constexpr float ACCEL_LP_MAX_G = 0.3f;   // LP = Low Pass
constexpr float GYRO_LP_MAX_DPS = 25.0f; // LP = Low Pass

// Take off Constants
constexpr int16_t TAKEOFF_DELTA_MM = 20;

// Motor speed constants (in microseconds)
constexpr uint16_t STOP_SPEED = 1000;
constexpr uint16_t START_SPEED = 1150;
constexpr uint16_t MIN_HOVER_SPEED = 1150;
constexpr uint16_t MAX_HOVER_SPEED = 1600;
constexpr uint16_t MAX_SPEED = 1650;

// Other constants
constexpr int16_t SENSOR_HEIGHT_MM = 100;
constexpr int16_t TAKEOFF_HEIGHT_MM = 600;  // Target height for takeoff in mm
constexpr int16_t LANDING_DISTANCE_MM = 60; // Distance from sensor that triggers landing sequence
constexpr float LANDING_DIST_FLOAT_MM = static_cast<float>(LANDING_DISTANCE_MM);

// When the drone goes above this height, initiate landing sequence
constexpr float HEIGHT_LIMIT_MM = 4000;