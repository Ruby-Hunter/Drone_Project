#include "motor_control.hpp"
#include "config.h"
#include "utils.hpp"
#include <Arduino.h>
#include <cmath>

MotorControl::MotorControl()
    : motor_1_Speed(STOP_SPEED), motor_2_Speed(STOP_SPEED), motor_3_Speed(STOP_SPEED), motor_4_Speed(STOP_SPEED),
      altMode(LIDAR) {}

void MotorControl::motorInit() {
    esc1.attach(MOTOR1);
    esc2.attach(MOTOR2);
    esc3.attach(MOTOR3);
    esc4.attach(MOTOR4);
    writeESCs();
}

void MotorControl::setSpeed(uint16_t newSpeed) {
    motor_1_Speed = newSpeed;
    motor_2_Speed = newSpeed;
    motor_3_Speed = newSpeed;
    motor_4_Speed = newSpeed;
}

void MotorControl::changeSpeed(int16_t change) {
    motor_1_Speed += change;
    motor_2_Speed += change;
    motor_3_Speed += change;
    motor_4_Speed += change;
}

void MotorControl::writeESCs() {
    motor_1_Speed = constrain(motor_1_Speed, STOP_SPEED, MAX_SPEED);
    motor_2_Speed = constrain(motor_2_Speed, STOP_SPEED, MAX_SPEED);
    motor_3_Speed = constrain(motor_3_Speed, STOP_SPEED, MAX_SPEED);
    motor_4_Speed = constrain(motor_4_Speed, STOP_SPEED, MAX_SPEED);
    esc1.writeMicroseconds(motor_1_Speed);
    esc2.writeMicroseconds(motor_2_Speed);
    esc3.writeMicroseconds(motor_3_Speed);
    esc4.writeMicroseconds(motor_4_Speed);
}

void MotorControl::stopMotors() {
    setSpeed(STOP_SPEED);
    writeESCs();
}

float MotorControl::getAvgAltErr() { return altErrs.avgError; }

void MotorControl::balancePitch(const SensorDataHistory &sHistory, const float &target_pitch) {
    float pitch = sHistory.data[sHistory.index].imudata.accel_x_g;
    pitch = constrain(pitch, -1.5, 1.5); // Limit pitch to prevent extreme motor changes

    updateErrorHist(pitchErrs, target_pitch - pitch);

    int16_t speed_change = 0;
    proportional(speed_change, pitchErrs, P_PITCH, 0);
    integral(speed_change, pitchErrs, I_PITCH, 0);
    derivative(speed_change, pitchErrs, D_PITCH, 0);
    speed_change = constrain(speed_change, -MAX_PWM_CHANGE, MAX_PWM_CHANGE);

    // Serial.print("Pitch: "); Serial.print(pitch); Serial.print(", Speed Change: ");
    // Serial.println(speed_change);

    motor_1_Speed += speed_change;
    motor_2_Speed += speed_change;
    motor_3_Speed -= speed_change;
    motor_4_Speed -= speed_change;
}

void MotorControl::balanceRoll(const SensorDataHistory &sHistory, const float &target_roll) {
    float roll = sHistory.data[sHistory.index].imudata.accel_y_g;
    roll = constrain(roll, -1.5, 1.5); // Limit roll to prevent extreme motor changes

    updateErrorHist(rollErrs, target_roll - roll);

    int16_t speed_change = 0;
    proportional(speed_change, rollErrs, P_ROLL, 0);
    integral(speed_change, rollErrs, I_ROLL, 0);
    derivative(speed_change, rollErrs, D_ROLL, 0);
    speed_change = constrain(speed_change, -MAX_PWM_CHANGE, MAX_PWM_CHANGE);

    // Serial.print("Roll: "); Serial.print(roll); Serial.print(", Speed Change: ");
    // Serial.println(speed_change);

    motor_2_Speed += speed_change;
    motor_3_Speed += speed_change;
    motor_1_Speed -= speed_change;
    motor_4_Speed -= speed_change;
}

void MotorControl::balanceAltitude(const SensorDataHistory &sHistory, const float &target_height_mm) {
    float altitude_mm;
    if (altMode == LIDAR) {
        altitude_mm = static_cast<float>(sHistory.data[sHistory.index].lidar_distance_mm - SENSOR_HEIGHT_MM);
    } else {
        float presAlt = sHistory.data[sHistory.index].altitude_mm;
        if (!std::isfinite(presAlt)) {
            return;
        }
        altitude_mm = presAlt;
    }

    updateErrorHist(altErrs, target_height_mm - altitude_mm);
    int16_t speed_change = 0;

    proportional(speed_change, altErrs, P_ALTITUDE, 0);
    integral(speed_change, altErrs, I_ALTITUDE, 0);
    derivative(speed_change, altErrs, D_ALTITUDE, 0);

    // speed_change = sqrt(abs(speed_change)) * (speed_change < 0 ? -1 : 1); // Make it a square root function
    speed_change = constrain(speed_change, -MAX_PWM_CHANGE, MAX_PWM_CHANGE);
    changeSpeed(speed_change);
}

void MotorControl::forceLand() { // Force the drone to land if pressure sensor isn't working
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

const String &MotorControl::printSpeeds() {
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

uint16_t MotorControl::getSpeed(int motorChoice) {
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

void MotorControl::constrain_hover_pwm() {
    motor_1_Speed = constrain(motor_1_Speed, MIN_HOVER_SPEED, MAX_HOVER_SPEED);
    motor_2_Speed = constrain(motor_2_Speed, MIN_HOVER_SPEED, MAX_HOVER_SPEED);
    motor_3_Speed = constrain(motor_3_Speed, MIN_HOVER_SPEED, MAX_HOVER_SPEED);
    motor_4_Speed = constrain(motor_4_Speed, MIN_HOVER_SPEED, MAX_HOVER_SPEED);
}

bool MotorControl::motorSpeedsEqual(uint16_t speed) {
    return getSpeed(1) == getSpeed(2) && getSpeed(2) == getSpeed(3) && getSpeed(3) == getSpeed(4) &&
           getSpeed(4) == speed;
}

bool MotorControl::motorSpeedsLessThan(uint16_t speed) {
    return getSpeed(1) < speed && getSpeed(2) < speed && getSpeed(3) < speed && getSpeed(4) < speed;
}

uint16_t MotorControl::getMotorSpeedAverage() { return (getSpeed(1) + getSpeed(2) + getSpeed(3) + getSpeed(4)) / 4; }

void MotorControl::updateErrorHist(ErrorHistory &errs, const float newErr) {
    float outgoingErr = errs.errors[errs.getNextIndex()];
    errs.avgError += (newErr - outgoingErr) / NUM_DATA_VALS;

    errs.advanceIndex();
    errs.errors[errs.index] = newErr;
}
