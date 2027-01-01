#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "mpu6050.h"


// MPU6050: I2C
#define MPU6050_ADDR 				 0x68     // AD0 -> GND (0x69 if AD0 -> VCC)
#define MPU6050_SCL_SPEED_HZ 		 400000   // 400kHz -> fast mode, max for this sensor
#define MPU6050_XFER_TIMEOUT_MS 	 100

// MPU6050: registers
#define MPU6050_REG_WHO_AM_I		 0x75
#define MPU6050_REG_ACCEL_XOUT_H     0x3B     // registers from 0x3B to 0x40 are accel measurements
#define MPU6050_REG_TEMP_OUT_H       0x41     // registers from 0x41 to 0x42 are temp measurements
#define MPU6050_REG_GYRO_XOUT_H      0x43     // registers from 0x43 to 0x48 are gyro measurements
#define MPU6050_REG_PWR_MGMT_1 		 0x6B
#define MPU6050_REG_ACCEL_CONFIG 	 0x1C
#define MPU6050_REG_GYRO_CONFIG      0x1B

// MPU6050: register values
#define MPU6050_PWR_MGMT_1_VAL 		 0x01     // sleep off, temp on, clock: PLL with X gyro
#define MPU6050_ACCEL_CONFIG_VAL	 0x00     // self test off, range +-2g
#define MPU6050_GYRO_CONFIG_VAL      0x00     // self test off, range +-250 deg/s
#define MPU6050_WHO_AM_I_VAL         0x68     // does not depend on AD0

// MPU6050: conversion
#define MPU6050_ACCEL_LSB_PER_G 	 16384.0f // accel sensitivity (for range +-2g)
#define MPU6050_TEMP_LSB_PER_DEG_C   340.0f   // temperature sensitivity
#define MPU6050_TEMP_OFFSET_DEG_C    36.53f   // temperature when raw value is 0
#define MPU6050_GYRO_LSB_PER_DPS     131.0f   // gyro sensitivity (for range +-250 deg/s)

// MPU6050: gyro calibration
#define MPU6050_CAL_READS_CNT 200
#define MPU6050_CAL_DELAY_MS 10 

// MPU6050: delays
#define MPU6050_WAKE_UP_DELAY_MS     100	  // wait after sensor wakes up


static const char *TAG = "mpu6050";


esp_err_t mpu6050_init (i2c_master_bus_handle_t bus, i2c_master_dev_handle_t *dev) {
	esp_err_t err;

	// ======= ADDING MPU6050 ========
	// (1) mpu6050 config
	i2c_device_config_t mpu6050_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = MPU6050_ADDR,
		.scl_speed_hz = MPU6050_SCL_SPEED_HZ,
	};
	err = i2c_master_bus_add_device(bus, &mpu6050_cfg, dev);
	if (err != ESP_OK) {
		return err;
	}
	
	// ======= CONFIGURE SENSOR REGISTERS ========
	// (1) check WHO_AM_I register
	const uint8_t who_am_i_reg = MPU6050_REG_WHO_AM_I;
	uint8_t who_am_i = 0;

	err = i2c_master_transmit_receive(*dev, &who_am_i_reg, 1, &who_am_i, 1, MPU6050_XFER_TIMEOUT_MS);
	if (err != ESP_OK) {
		return err;
	}

	if (who_am_i == MPU6050_WHO_AM_I_VAL) {
		ESP_LOGI(TAG, "DEVICE ID: 0x%02X", who_am_i);
	} else {
		ESP_LOGW(TAG, "UNEXPECTED DEVICE ID: 0x%02X", who_am_i);
	}

	// (2) write in PWR_MGMT1 register: sleep off, PLL with X axis gyro reference, temp enable
	const uint8_t data[2] = {MPU6050_REG_PWR_MGMT_1, MPU6050_PWR_MGMT_1_VAL};
	err = i2c_master_transmit(*dev, data, 2, MPU6050_XFER_TIMEOUT_MS);
	if (err != ESP_OK) {
		return err;
	}
	
	vTaskDelay(pdMS_TO_TICKS(MPU6050_WAKE_UP_DELAY_MS)); // wait for sensor startup
	
	// (3) write in ACCEL_CONFIG register: self test off, range +-2g
	const uint8_t accel_cfg_reg[2] = {MPU6050_REG_ACCEL_CONFIG, MPU6050_ACCEL_CONFIG_VAL};
	err = i2c_master_transmit(*dev, accel_cfg_reg, 2, MPU6050_XFER_TIMEOUT_MS);
	if (err != ESP_OK) {
		return err;
	}
	
	// (4) write in GYRO_CONFIG register: self test off, range +-250 deg/s
	const uint8_t gyro_cfg_reg[2] = {MPU6050_REG_GYRO_CONFIG, MPU6050_GYRO_CONFIG_VAL};
	err = i2c_master_transmit(*dev, gyro_cfg_reg, 2, MPU6050_XFER_TIMEOUT_MS);
	if (err != ESP_OK) {
		return err;
	}
	
	ESP_LOGI(TAG, "INIT COMPLETED");	
	
	return ESP_OK;
}

esp_err_t mpu6050_read_temp_C(i2c_master_dev_handle_t dev, float *temp_C) {
	esp_err_t err;
	const uint8_t start_reg = MPU6050_REG_TEMP_OUT_H; // 0x41-0x42 is TEMP_OUT, MSB
	uint8_t data[2];

	// (1) read temp
	err = i2c_master_transmit_receive(dev, &start_reg, 1, data, 2, MPU6050_XFER_TIMEOUT_MS);
	if (err != ESP_OK) {
		return err;
	}
	
	// (2) combine bytes, high byte first
	int16_t rawTemp = (int16_t) (data[0] << 8 | data[1]);
	
	// (3) convert to real values
	*temp_C = rawTemp / MPU6050_TEMP_LSB_PER_DEG_C + MPU6050_TEMP_OFFSET_DEG_C; 
	
	return ESP_OK;
}


esp_err_t mpu6050_read_gyro (i2c_master_dev_handle_t dev, float *gyroX, float *gyroY, float *gyroZ) {
	
	esp_err_t err;
	const uint8_t start_reg = MPU6050_REG_GYRO_XOUT_H;
	uint8_t gyro_data[6];
	
	// (1) read gyro
	err = i2c_master_transmit_receive(dev, &start_reg, 1, gyro_data, 6, MPU6050_XFER_TIMEOUT_MS);
	if (err != ESP_OK) {
		return err;
	}
	
	// (2) combine bytes, high byte first
	int16_t rawX = (int16_t) (gyro_data[0] << 8 | gyro_data[1]);
	int16_t rawY = (int16_t) (gyro_data[2] << 8 | gyro_data[3]);
	int16_t rawZ = (int16_t) (gyro_data[4] << 8 | gyro_data[5]);
	
	// (3) convert to real values
	*gyroX = rawX / MPU6050_GYRO_LSB_PER_DPS;
	*gyroY = rawY / MPU6050_GYRO_LSB_PER_DPS;	
	*gyroZ = rawZ / MPU6050_GYRO_LSB_PER_DPS;
	
	return ESP_OK;

}


// measure gyro offset, in deg/s; the board must not move
esp_err_t mpu6050_calibrate_gyro(i2c_master_dev_handle_t dev, float *offX, float *offY, float *offZ) {
	
	esp_err_t err;
	float sumX = 0, sumY = 0, sumZ = 0;
	float gyroX = 0, gyroY = 0, gyroZ = 0;
	
	ESP_LOGI(TAG, "DO NOT SHAKE THE GYRO, CALIBRATION IS GOING");
	
	for (int i = 0; i < MPU6050_CAL_READS_CNT; i++) {
		err = mpu6050_read_gyro(dev, &gyroX, &gyroY, &gyroZ);
		if (err != ESP_OK) {
			return err;
		}
		sumX += gyroX;
		sumY += gyroY;
		sumZ += gyroZ;
		
		vTaskDelay(pdMS_TO_TICKS(MPU6050_CAL_DELAY_MS));
	}
	
	*offX = sumX / MPU6050_CAL_READS_CNT;
	*offY = sumY / MPU6050_CAL_READS_CNT;
	*offZ = sumZ / MPU6050_CAL_READS_CNT;
	
	ESP_LOGI(TAG, "CALIBRATION SUCCESSFULLY FINISHED");
	
	return ESP_OK;
}


esp_err_t mpu6050_read_accel (i2c_master_dev_handle_t dev, float *accelX, float *accelY, float *accelZ) {

	esp_err_t err;
	const uint8_t start_reg = MPU6050_REG_ACCEL_XOUT_H;
	uint8_t accel_data[6];
		
	// (1) read accel
	err = i2c_master_transmit_receive(dev, &start_reg, 1, accel_data, 6, MPU6050_XFER_TIMEOUT_MS); 
	if (err != ESP_OK) {
		return err;
	}
	
	// (2) combine bytes, high byte first
	int16_t rawX = (int16_t)(accel_data[0] << 8 | accel_data[1]);
	int16_t rawY = (int16_t)(accel_data[2] << 8 | accel_data[3]);
	int16_t rawZ = (int16_t)(accel_data[4] << 8 | accel_data[5]);
	
	// (3) convert to real values
	*accelX = rawX / MPU6050_ACCEL_LSB_PER_G;
	*accelY = rawY / MPU6050_ACCEL_LSB_PER_G;
	*accelZ = rawZ / MPU6050_ACCEL_LSB_PER_G;
	
		
	return ESP_OK;
}






