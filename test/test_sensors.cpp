#include "test_sensors.h"
#include "sensors.hpp"
#include <cmath>
#include <unity.h>

void test_readGyro() {
    setGyroFunc([](SensorData &data) {
        data.imudata.accel_x_g = 0.25f;
        data.imudata.accel_y_g = -0.5f;
        data.imudata.accel_z_g = 1.0f;
        data.imudata.gyro_x_dps = 5.0f;
        data.imudata.gyro_y_dps = -10.0f;
        data.imudata.gyro_z_dps = 15.0f;
    });

    SensorData data;
    readGyro(data);

    TEST_ASSERT_EQUAL_FLOAT(0.25f, data.imudata.accel_x_g);
    TEST_ASSERT_EQUAL_FLOAT(-0.5f, data.imudata.accel_y_g);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, data.imudata.accel_z_g);
    TEST_ASSERT_EQUAL_FLOAT(5.0f, data.imudata.gyro_x_dps);
    TEST_ASSERT_EQUAL_FLOAT(-10.0f, data.imudata.gyro_y_dps);
    TEST_ASSERT_EQUAL_FLOAT(15.0f, data.imudata.gyro_z_dps);
}

void test_readLidar() {
    setLidarFunc([](SensorData &data) { data.lidar_distance_mm = 1000; });

    SensorData data;
    readLidar(data);

    TEST_ASSERT_EQUAL_INT16(1000, data.lidar_distance_mm);
}

void test_readSensors_uses_altitude_driver() {
    setGyroFunc([](SensorData &data) { data.imudata.accel_z_g = 1.0f; });
    setLidarFunc([](SensorData &data) { data.lidar_distance_mm = 500; });
    setPressureFunc([](SensorData &data) { data.pressure.pressure = 900.0f; });
    setAltPresFunc([](SensorData &data) { data.altitude_mm = 400.0f; });

    SensorData data;
    data.pressure.pressure = 1000.0f;
    readSensors(data);

    TEST_ASSERT_EQUAL_FLOAT(1.0f, data.imudata.accel_z_g);
    TEST_ASSERT_EQUAL_INT16(500, data.lidar_distance_mm);
    TEST_ASSERT_EQUAL_FLOAT(400.0f, data.altitude_mm);
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, data.pressure.pressure);
}

void test_readAltPres_converts_to_mm() {
    setBasePressure(1000.0f);
    SensorData data;
    data.pressure.pressure = 1000.0f;

    readAltPres(data);

    TEST_ASSERT_EQUAL_FLOAT(1250.0f, data.altitude_mm);
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, data.pressure.pressure);
}

void test_readAltPres_requires_baseline() {
    SensorData data;
    data.altitude_mm = 1250.0f;

    readAltPres(data);

    TEST_ASSERT_TRUE(std::isnan(data.altitude_mm));
}

void test_sensor_history_wraps_and_carries_readings() {
    SensorDataHistory history;
    SensorData sample;
    sample.lidar_distance_mm = 500;
    sample.pressure.pressure = 1000.0f;
    for (int i = 0; i < NUM_DATA_VALS - 1; ++i) {
        history.advanceIndex();
        history.updateHistory(sample);
    }

    SensorData missing;
    missing.pressure.pressure = -1.0f;
    missing.altitude_mm = NAN;
    missing.imudata.accel_z_g = 1.0f;
    history.advanceIndex();
    history.updateHistory(missing);

    TEST_ASSERT_EQUAL_UINT8(0, history.index);
    TEST_ASSERT_EQUAL_UINT8(NUM_DATA_VALS - 1, history.prev_index);
    const SensorData &latest = history.data[history.index];
    TEST_ASSERT_EQUAL_INT16(500, latest.lidar_distance_mm);
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, latest.pressure.pressure);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, latest.imudata.accel_z_g);
    TEST_ASSERT_TRUE(std::isnan(latest.altitude_mm));
}
