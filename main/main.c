#include <stdio.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

// components
#include "mpu6050.h"

// app
#define ACCEL_PERIOD_MS 	 		 250
#define TEMP_PERIOD_MS     		     3000
#define GYRO_PERIOD_MS               250
#define ACCEL_DP_NUMBER 	         2         // decimal places for printing 


static const char *TAG = "main";


void app_main(void) {
	esp_err_t err;
	i2c_master_dev_handle_t mpu6050;
	mpu6050_init(&mpu6050);
	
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
			ESP_LOGI(TAG, "GYRO | X: %+8.2f Y: %+8.2f Z: %+8.2f (deg/s)", 
			gyroX -= offX, 
			gyroY -= offY, 
			gyroZ -= offZ);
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










