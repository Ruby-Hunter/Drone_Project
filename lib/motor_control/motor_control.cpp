#include "motor_control.h"
#include "config.h"
#include "utils.h"
#include <Arduino.h>
#include <Servo.h>
#include <cmath>

Servo esc1, esc2, esc3, esc4; // Motors

static uint16_t motor_1_Speed; // Forward left
static uint16_t motor_2_Speed; // Forward right
static uint16_t motor_3_Speed; // Back right
static uint16_t motor_4_Speed; // Back left

void motor_init() {
    esc1.attach(MOTOR1);
    esc2.attach(MOTOR2);
    esc3.attach(MOTOR3);
    esc4.attach(MOTOR4);
    setSpeed(STOP_SPEED);
    writeESCs();
}

void setSpeed(uint16_t newSpeed) {
    motor_1_Speed = newSpeed;
    motor_2_Speed = newSpeed;
    motor_3_Speed = newSpeed;
    motor_4_Speed = newSpeed;
}

void changeSpeed(int16_t change) {
    motor_1_Speed += change;
    motor_2_Speed += change;
    motor_3_Speed += change;
    motor_4_Speed += change;
}

void moveX(int8_t x_movement) {
    static int8_t x_distance = 0;
    int8_t delta = x_movement - x_distance;
    if (abs(delta) > MOVEMENT_THRESHOLD) {
        motor_1_Speed += delta;
        motor_2_Speed += delta;
        motor_3_Speed -= delta;
        motor_4_Speed -= delta;
        x_distance = x_movement;
    }
}

void moveY(int8_t y_movement) {
    static int8_t y_distance = 0;
    int8_t delta = y_movement - y_distance;
    if (abs(delta) > MOVEMENT_THRESHOLD) {
        motor_2_Speed += delta;
        motor_3_Speed += delta;
        motor_1_Speed -= delta;
        motor_4_Speed -= delta;
        y_distance = y_movement;
    }
}

void moveZ(int8_t z_movement) { // TODO: Move implementation into here
}

void writeESCs() {
    motor_1_Speed = constrain(motor_1_Speed, STOP_SPEED, MAX_SPEED);
    motor_2_Speed = constrain(motor_2_Speed, STOP_SPEED, MAX_SPEED);
    motor_3_Speed = constrain(motor_3_Speed, STOP_SPEED, MAX_SPEED);
    motor_4_Speed = constrain(motor_4_Speed, STOP_SPEED, MAX_SPEED);
    // Serial.print("Motor Speeds: "); Serial.print(motor_1_Speed); Serial.print(", ");
    // Serial.print(motor_2_Speed); Serial.print(", "); Serial.print(motor_3_Speed); Serial.print(",
    // "); Serial.println(motor_4_Speed);
    esc1.writeMicroseconds(motor_1_Speed);
    esc2.writeMicroseconds(motor_2_Speed);
    esc3.writeMicroseconds(motor_3_Speed);
    esc4.writeMicroseconds(motor_4_Speed);
}

const String &printSpeeds() {
    static String speed_string;
    speed_string.reserve(512);
    speed_string = "";

    speed_string += "Motor Speeds: ";
    speed_string += String(motor_1_Speed);
    speed_string += ", ";
    speed_string += String(motor_2_Speed);
    speed_string += ", ";
    speed_string += String(motor_3_Speed);
    speed_string += ", ";
    speed_string += String(motor_4_Speed);
    speed_string += "\r\n";

    return speed_string;
}

void stopMotors() {
    setSpeed(STOP_SPEED);
    writeESCs();
}

void balancePitch(SensorDataHistory sHistory) {
    float pitch = sHistory.accel_x_g[sHistory.imu_idx];
    pitch = constrain(pitch, -1.5, 1.5); // Limit pitch to prevent extreme motor changes

    int16_t speed_change = 0;
    float error = DESIRED_PITCH - pitch;
    float last_error = DESIRED_PITCH - sHistory.accel_x_g[sHistory.prev_imu_idx];
    float derErr = (error - last_error) / IMU_DT;

    proportional(speed_change, error, P_PITCH, 1);
    integral(speed_change, sHistory.accel_x_g, DESIRED_PITCH, I_PITCH, 1);
    derivative(speed_change, derErr, D_PITCH, 0);
    speed_change = constrain(speed_change, -MAX_PWM_CHANGE, MAX_PWM_CHANGE);

    // Serial.print("Pitch: "); Serial.print(pitch); Serial.print(", Speed Change: ");
    // Serial.println(speed_change);

    motor_1_Speed += speed_change;
    motor_2_Speed += speed_change;
    motor_3_Speed -= speed_change;
    motor_4_Speed -= speed_change;
}

void balanceRoll(SensorDataHistory sHistory) {
    float roll = sHistory.accel_y_g[sHistory.imu_idx];
    roll = constrain(roll, -1.5, 1.5); // Limit roll to prevent extreme motor changes

    int16_t speed_change = 0;
    float error = DESIRED_ROLL - roll;
    float last_error = DESIRED_ROLL - sHistory.accel_x_g[sHistory.prev_imu_idx];
    float derErr = (error - last_error) / IMU_DT;

    proportional(speed_change, error, P_ROLL, 1);
    integral(speed_change, sHistory.accel_x_g, DESIRED_ROLL, I_ROLL, 1);
    derivative(speed_change, derErr, D_ROLL, 0);
    speed_change = constrain(speed_change, -MAX_PWM_CHANGE, MAX_PWM_CHANGE);

    // Serial.print("Roll: "); Serial.print(roll); Serial.print(", Speed Change: ");
    // Serial.println(speed_change);

    motor_2_Speed += speed_change;
    motor_3_Speed += speed_change;
    motor_1_Speed -= speed_change;
    motor_4_Speed -= speed_change;
}

void balanceAltitude(SensorDataHistory sHistory, float hoverPressure) {
    proportional(motor_1_Speed, sHistory.pressure[sHistory.index].pressure, hoverPressure, P_ALTITUDE, 1);
    // int16_t pressureError = hoverPressure - pressure;
    // if(pressure < (hoverPressure - PRESSURE_THRESHOLD_HPA)){ // drone is falling
    //   changeSpeed(map(pressureError,
    //                   0, hoverPressure +
    //                   (ALTITUDE_THRESHOLD_MM*5)*PRESSURE_CHANGE_TO_ALTITUDE_MM, 1,
    //                   MAX_PWM_CHANGE/2)); // Proportional control based on distance from target
    //                   height
    // }
    // else if(pressure > (hoverPressure + PRESSURE_THRESHOLD_HPA)){ // drone is rising
    //   changeSpeed(map(pressureError,
    //                   -hoverPressure + (ALTITUDE_THRESHOLD_MM*5)*PRESSURE_CHANGE_TO_ALTITUDE_MM,
    //                   0, -MAX_PWM_CHANGE/2, -1)); // Proportional control based on distance from
    //                   target height
    // }

    /* Method 2: Check exact altitude relative to ground */
}

void balanceAltitudeLidar(SensorDataHistory sHistory, int16_t desiredHeight_mm) {
    // TODO: Tune PID constants
    uint16_t lidar_distance_mm = sHistory.lidar_distance_mm[sHistory.index];

    int16_t speed_change = 0;
    float error = desiredHeight_mm - lidar_distance_mm;
    float last_error = desiredHeight_mm - sHistory.lidar_distance_mm[sHistory.prev_index];
    float derErr = (error - last_error) / SENS_DT;

    proportional(speed_change, error, P_ALTITUDE, 1);
    integral(speed_change, sHistory.lidar_distance_mm, desiredHeight_mm, I_ALTITUDE, 1);
    derivative(speed_change, derErr, D_ALTITUDE, 0);

    // speed_change = sqrt(abs(speed_change)) * (speed_change < 0 ? -1 : 1); // Make it a square root function
    speed_change = constrain(speed_change, -MAX_PWM_CHANGE, MAX_PWM_CHANGE);
    changeSpeed(speed_change);
}

void forceLand() { // Force the drone to land if pressure sensor isn't working
    static uint16_t pwm = 1350;
    if (!motorSpeedsLessThan(1200)) {
        changeSpeed(-3);
        writeESCs();
    } else {
        if (pwm <= 1200)
            Serial.println("--- Hit bottom ---"); // debug
        setSpeed(pwm);
        writeESCs();
        if (pwm > STOP_SPEED) {
            pwm -= 5;
        } else {
            Serial.println("-- Landed --");
            stopMotors();
        }
    }
}

// void land(){
// }

// void forceLand(){
// }

uint16_t getSpeed(int motorChoice) {
    switch (motorChoice) {
    case 1:
        return motor_1_Speed;
    case 2:
        return motor_2_Speed;
    case 3:
        return motor_3_Speed;
    default:
        return motor_4_Speed;
    }
}

void constrain_hover_pwm() {
    motor_1_Speed = constrain(motor_1_Speed, MIN_HOVER_SPEED, MAX_HOVER_SPEED);
    motor_2_Speed = constrain(motor_2_Speed, MIN_HOVER_SPEED, MAX_HOVER_SPEED);
    motor_3_Speed = constrain(motor_3_Speed, MIN_HOVER_SPEED, MAX_HOVER_SPEED);
    motor_4_Speed = constrain(motor_4_Speed, MIN_HOVER_SPEED, MAX_HOVER_SPEED);
}

bool motorSpeedsEqual(uint16_t speed) {
    return getSpeed(1) == getSpeed(2) && getSpeed(2) == getSpeed(3) && getSpeed(3) == getSpeed(4) &&
           getSpeed(4) == speed;
}

bool motorSpeedsLessThan(uint16_t speed) {
    return getSpeed(1) < speed && getSpeed(2) < speed && getSpeed(3) < speed && getSpeed(4) < speed;
}

uint16_t getMotorSpeedAverage() { return (getSpeed(1) + getSpeed(2) + getSpeed(3) + getSpeed(4)) / 4; }