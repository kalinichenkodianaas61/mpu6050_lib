#include <stdio.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

// components
#include "mpu6050.h"

// board: pins and I2C bus
#define I2C_PORT_NUM				 I2C_NUM_0
#define I2C_SDA_PIN 				 GPIO_NUM_5
#define I2C_SCL_PIN 				 GPIO_NUM_4
#define I2C_GLITCH_IGNORE_CNT        7        // filter out short spikes, 7 is the typical value

// app
#define ACCEL_PERIOD_MS 	 		 250
#define TEMP_PERIOD_MS     		     3000
#define GYRO_PERIOD_MS               250
#define ACCEL_DP_NUMBER 	         2         // decimal places for printing 


static const char *TAG = "main";


void app_main(void) {
	
	esp_err_t err;
	
	// ===== CONFIGURE I2C-BUS AND ADDING MPU6050 ======
	
	// (1) i2c-bus config
	i2c_master_bus_config_t bus_cfg = {
		.i2c_port = I2C_PORT_NUM,
		.sda_io_num = I2C_SDA_PIN,
		.scl_io_num = I2C_SCL_PIN,
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt = I2C_GLITCH_IGNORE_CNT,
		.flags.enable_internal_pullup = true,
	};
	i2c_master_bus_handle_t bus;
	ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
	
	// (2) adding mpu6050 sensor
	i2c_master_dev_handle_t mpu6050;
	ESP_ERROR_CHECK(mpu6050_init(bus, &mpu6050));

	
	// ===== GYRO CALIBRATION =====
	float offX = 0, offY = 0, offZ = 0;
	err = mpu6050_calibrate_gyro(mpu6050, &offX, &offY, &offZ);
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "GYRO CALIBRATION FAILED: %s", esp_err_to_name(err));
	}
	
	// ===== GYRO READING =====
	while (1) {
		float gyroX = 0, gyroY = 0, gyroZ = 0;
		err = mpu6050_read_gyro(mpu6050, &gyroX, &gyroY, &gyroZ);
		if (err != ESP_OK) {
			ESP_LOGW(TAG, "GYRO READ FAILED: %s", esp_err_to_name(err));
		} else {
			gyroX -= offX; 
			gyroY -= offY; 
			gyroZ -= offZ;
			ESP_LOGI(TAG, "GYRO | X: %+8.2f Y: %+8.2f Z: %+8.2f (deg/s)", 
								gyroX, gyroY, gyroZ);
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
//		float accelX = 0, accelY = 0, accelZ = 0;
//        err = mpu6050_read_accel(mpu6050, &accelX, &accelY, &accelZ);
//		
//		if (err != ESP_OK) {
//			ESP_LOGW(TAG, "ACCEL READ FAILED: %s", esp_err_to_name(err));
//		} else {
//			ESP_LOGI(TAG, "OX: %+7.*f | OY: %+7.*f | OZ: %+7.*f", 
//				ACCEL_DP_NUMBER, accelX,
//				ACCEL_DP_NUMBER, accelY,
//				ACCEL_DP_NUMBER, accelZ);
//		}
//		
//		vTaskDelay(pdMS_TO_TICKS(ACCEL_PERIOD_MS));
//	}
//	
	

}










