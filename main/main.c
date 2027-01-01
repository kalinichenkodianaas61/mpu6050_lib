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
#define I2C_SDA_PIN 				 5
#define I2C_SCL_PIN 				 4
#define I2C_GLITCH_IGNORE_CNT        7        // filter out short spikes, 7 is the typical value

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










