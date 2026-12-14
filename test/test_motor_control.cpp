#include "test_motor_control.h"
#include "motor_control.hpp"
#include <unity.h>

static void assert_all_motors(MotorControl &motors, uint16_t speed) {
    for (int motor = 1; motor <= 4; ++motor) {
        TEST_ASSERT_EQUAL_UINT16(speed, motors.getSpeed(motor));
    }
}

void test_motor_init() {
    MotorControl motors;
    motors.motorInit();
    assert_all_motors(motors, STOP_SPEED);
}

void test_setSpeed() {
    MotorControl motors;
    motors.setSpeed(1199);
    assert_all_motors(motors, 1199);
}

void test_changeSpeed() {
    MotorControl motors;
    motors.setSpeed(1099);

    motors.changeSpeed(1);
    assert_all_motors(motors, 1100);

    motors.changeSpeed(-3);
    assert_all_motors(motors, 1097);
}

void test_over_max_speed() {
    MotorControl motors;
    motors.motorInit();
    motors.setSpeed(MAX_SPEED + 100);
    assert_all_motors(motors, MAX_SPEED + 100);

    motors.writeESCs();
    assert_all_motors(motors, MAX_SPEED);
}

void test_under_stop_speed() {
    MotorControl motors;
    motors.motorInit();
    motors.setSpeed(STOP_SPEED - 100);
    assert_all_motors(motors, STOP_SPEED - 100);

    motors.writeESCs();
    assert_all_motors(motors, STOP_SPEED);
}

void test_stopMotors() {
    MotorControl motors;
    motors.motorInit();
    motors.setSpeed(1300);
    motors.stopMotors();
    assert_all_motors(motors, STOP_SPEED);
}

void test_balancePitch() {
    MotorControl motors;
    motors.setSpeed(START_SPEED);
    SensorDataHistory history;
    SensorData sample;
    sample.imudata.accel_x_g = 1.0f;
    sample.imudata.accel_y_g = -1.0f;
    history.advanceIndex();
    history.updateHistory(sample);

    motors.balancePitch(history, 0.0f);

    TEST_ASSERT_EQUAL_UINT16(START_SPEED - MAX_PWM_CHANGE, motors.getSpeed(1));
    TEST_ASSERT_EQUAL_UINT16(START_SPEED - MAX_PWM_CHANGE, motors.getSpeed(2));
    TEST_ASSERT_EQUAL_UINT16(START_SPEED + MAX_PWM_CHANGE, motors.getSpeed(3));
    TEST_ASSERT_EQUAL_UINT16(START_SPEED + MAX_PWM_CHANGE, motors.getSpeed(4));
}

void test_balanceRoll() {
    MotorControl motors;
    motors.setSpeed(START_SPEED);
    SensorDataHistory history;
    SensorData sample;
    sample.imudata.accel_x_g = -1.0f;
    sample.imudata.accel_y_g = 1.0f;
    history.advanceIndex();
    history.updateHistory(sample);

    motors.balanceRoll(history, 0.0f);

    TEST_ASSERT_EQUAL_UINT16(START_SPEED + MAX_PWM_CHANGE, motors.getSpeed(1));
    TEST_ASSERT_EQUAL_UINT16(START_SPEED - MAX_PWM_CHANGE, motors.getSpeed(2));
    TEST_ASSERT_EQUAL_UINT16(START_SPEED - MAX_PWM_CHANGE, motors.getSpeed(3));
    TEST_ASSERT_EQUAL_UINT16(START_SPEED + MAX_PWM_CHANGE, motors.getSpeed(4));
}

void test_balanceAltitude() {
    MotorControl motors;
    motors.setSpeed(START_SPEED);
    SensorDataHistory history;
    SensorData sample;
    sample.lidar_distance_mm = SENSOR_HEIGHT_MM + 500;
    history.advanceIndex();
    history.updateHistory(sample);

    motors.balanceAltitude(history, 500.0f);
    assert_all_motors(motors, START_SPEED);

    motors.balanceAltitude(history, 600.0f);
    assert_all_motors(motors, START_SPEED + MAX_PWM_CHANGE);
}

void test_altitude_error_history_wraps() {
    MotorControl motors;
    motors.setSpeed(START_SPEED);
    SensorDataHistory history;
    SensorData sample;
    sample.lidar_distance_mm = SENSOR_HEIGHT_MM + 500;
    history.advanceIndex();
    history.updateHistory(sample);

    for (int i = 0; i < NUM_DATA_VALS + 1; ++i) {
        motors.balanceAltitude(history, 520.0f);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 20.0f, motors.getAvgAltErr());

    motors.balanceAltitude(history, 500.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 20.0f * (NUM_DATA_VALS - 1) / NUM_DATA_VALS, motors.getAvgAltErr());
}
