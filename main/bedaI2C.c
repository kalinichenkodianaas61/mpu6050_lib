#include <stdio.h>
#include <stdbool.h>
#include "driver/i2c_types.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "hal/i2c_types.h"
#include "soc/clk_tree_defs.h"
#include "esp_log.h"


// board: pins and I2C bus
#define I2C_SDA_PIN 				 5
#define I2C_SCL_PIN 				 4
#define I2C_GLITCH_IGNORE_CNT        7        // filter out short spikes, 7 is the typical value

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
#define MPU6050_GYRO_LSB_PER_DEG     131.0f   // gyro sensitivity (for range +-250 deg/s)

// MPU6050: delays
#define MPU6050_WAKE_UP_DELAY_MS     100	  // wait after sensor wakes up

// app
#define ACCEL_PERIOD_MS 	 		 250
#define TEMP_PERIOD_MS     		     3000
#define GYRO_PERIOD_MS               250
#define ACCEL_DP_NUMBER 	         2


static const char *TAG = "mpu6050_lib";


esp_err_t mpu6050_read_gyro (i2c_master_dev_handle_t dev, float *X, float *Y, float *Z) {
	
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
	*X = rawX / MPU6050_GYRO_LSB_PER_DEG;
	*Y = rawY / MPU6050_GYRO_LSB_PER_DEG;	
	*Z = rawZ / MPU6050_GYRO_LSB_PER_DEG;
	
	return ESP_OK;

}

// read acceleration on 3 axes, in g
esp_err_t mpu6050_read_accel (i2c_master_dev_handle_t dev, float *gX, float *gY, float *gZ) {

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
	*gX = rawX / MPU6050_ACCEL_LSB_PER_G;
	*gY = rawY / MPU6050_ACCEL_LSB_PER_G;
	*gZ = rawZ / MPU6050_ACCEL_LSB_PER_G;
	
		
	return ESP_OK;
}


// read chip temperature, in degrees Celsius
esp_err_t mpu6050_read_temp_C(i2c_master_dev_handle_t dev, float *temp_C) {
	esp_err_t err;
	const uint8_t start_reg = MPU6050_REG_TEMP_OUT_H; // 0x41-0x42 is TEMP_OUT, MSB
	uint8_t data[2];

	// (1) read temp
	err = i2c_master_transmit_receive(dev, &start_reg, 1, data, 2, 100);
	if (err != ESP_OK) {
		return err;
	}
	
	// (2) combine bytes, high byte first
	int16_t rawTemp = (int16_t) (data[0] << 8 | data[1]);
	
	// (3) convert to real values
	*temp_C = rawTemp / MPU6050_TEMP_LSB_PER_DEG_C + MPU6050_TEMP_OFFSET_DEG_C; 
	
	return ESP_OK;
}


// create I2C bus, add the sensor and configure it
esp_err_t mpu6050_init (i2c_master_dev_handle_t *dev) {
	esp_err_t err;

	// ======= CREATING I2C-BUS AND ADDING MPU6050 ========
	// (1) i2c-bus config
	i2c_master_bus_config_t bus_cfg = {
		.i2c_port = I2C_NUM_0,
		.sda_io_num = I2C_SDA_PIN,
		.scl_io_num = I2C_SCL_PIN,
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt = I2C_GLITCH_IGNORE_CNT,
		.flags.enable_internal_pullup = true,
	};
	i2c_master_bus_handle_t bus;
	err = i2c_new_master_bus(&bus_cfg, &bus);
	if (err != ESP_OK) {
		return err;
	}

	// (2) mpu6050 config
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

	if (who_am_i == MPU6050_ADDR) {
		ESP_LOGI(TAG, "DEVICE ADDRESS: 0x%02X", who_am_i);
	} else {
		ESP_LOGW(TAG, "UNEXPECTED DEVICE ADDRESS: 0x%02X", who_am_i);
	}

	// (2) write in PWR_MGMT1 register: sleep off, PLL with X axis gyro reference, temp disable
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


void app_main(void) {
	esp_err_t err;
	i2c_master_dev_handle_t mpu6050;
	mpu6050_init(&mpu6050);
	
	// ===== GYRO READING =====
	while (1) {
		float X = 0, Y = 0, Z = 0;
		err = mpu6050_read_gyro(mpu6050, &X, &Y, &Z);
		if (err != ESP_OK) {
			ESP_LOGW(TAG, "GYRO READ FAILED: %s", esp_err_to_name(err));
		} else {
			ESP_LOGI(TAG, "GYRO | X: %+8.2f Y: %+8.2f Z: %+8.2f (deg/s)", X, Y, Z);
		}
				
		vTaskDelay(pdMS_TO_TICKS(GYRO_PERIOD_MS));
	}
	
	
	// ===== TEMP READING =====
	// read temp in loop
//	while (1) {
//		float temp_C = 0.0;
//		err = mpu6050_read_temp_C(mpu6050, &temp_C);
//		if (err != ESP_OK) {
//			ESP_LOGW(TAG, "TEMP READ FAILED: %s", esp_err_to_name(err));
//		} else {
//			ESP_LOGI(TAG, "TEMP_CELSIUS: %.2f", temp_C);
//		}
//		
//		vTaskDelay(pdMS_TO_TICKS(TEMP_PERIOD_MS));
//	}
	
	
	// ===== ACCEL READING ======
	// reading accel in a loop
//	while(1) {
//		float gX = 0, gY = 0, gZ = 0;
//        err = mpu6050_read_accel(mpu6050, &gX, &gY, &gZ);
//		
//		if (err != ESP_OK) {
//			ESP_LOGW(TAG, "ACCEL READ FAILED: %s", esp_err_to_name(err));
//		} else {
//			ESP_LOGI(TAG, "OX: %+7.*f | OY: %+7.*f | OZ: %+7.*f", 
//				ACCEL_DP_NUMBER, gX,
//				ACCEL_DP_NUMBER, gY,
//				ACCEL_DP_NUMBER, gZ);
//		}
//		
//		vTaskDelay(pdMS_TO_TICKS(ACCEL_PERIOD_MS));
//	}
//	
	

}










