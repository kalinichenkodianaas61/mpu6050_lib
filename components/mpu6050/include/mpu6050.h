#pragma once

#include "esp_err.h"
#include "driver/i2c_master.h"

// create I2C bus, add the sensor and configure it
esp_err_t mpu6050_init (i2c_master_bus_handle_t bus, i2c_master_dev_handle_t *dev);

// read acceleration on 3 axes, in g
esp_err_t mpu6050_read_accel (i2c_master_dev_handle_t dev, float *accelX, float *accelY, float *accelZ);

// read angular velocity on 3 axes, in deg/s
esp_err_t mpu6050_read_gyro (i2c_master_dev_handle_t dev, float *gyroX, float *gyroY, float *gyroZ);

// measure gyro offset, in deg/s; the board must not move
esp_err_t mpu6050_calibrate_gyro(i2c_master_dev_handle_t dev, float *offX, float *offY, float *offZ);

// read chip temperature, in degrees Celsius
esp_err_t mpu6050_read_temp_C(i2c_master_dev_handle_t dev, float *temp_C);


