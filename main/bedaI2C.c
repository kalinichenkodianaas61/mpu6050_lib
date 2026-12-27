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

#define SDA_PIN 5
#define SCL_PIN 4
#define MPU6050_ADDR 0x68 // AD0 -> GND
#define MPU6050_SCL_SPEED_HZ 400000

static const char *TAG = "mpu6050";


#define BTN_GPIO 4

void app_main(void) {
	esp_err_t err;
	
	// i2c-bus config
	i2c_master_bus_config_t bus_cfg = {
		.i2c_port = I2C_NUM_0,
		.sda_io_num = SDA_PIN,
		.scl_io_num = SCL_PIN,
		.clk_source = I2C_CLK_SRC_DEFAULT,
		.glitch_ignore_cnt = 7,
		.flags.enable_internal_pullup = true,
	};
	i2c_master_bus_handle_t bus;
	ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
	
	// mpu6050 config
	i2c_device_config_t mpu6050_cfg = {
		.dev_addr_length = I2C_ADDR_BIT_LEN_7,
		.device_address = MPU6050_ADDR,
		.scl_speed_hz = MPU6050_SCL_SPEED_HZ,
	};
	i2c_master_dev_handle_t mpu6050;
	ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &mpu6050_cfg, &mpu6050));
	
	
	// write 0x09 in PWR_MGMT1 register (0x6B): sleep off, PLL with X axis gyro reference, temp disable
	const uint8_t data[2] = {0x6B, 0x09};
	err = i2c_master_transmit(mpu6050, data, 2, 100);
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "transmit failed: %s", esp_err_to_name(err));
	}
	
	
	// write 0x00 in ACCEL_CONFIG register (0x1C): self test off, range +-2g
	const uint8_t accel_cfg_reg[2] = {0x1C, 0x00};
	err = i2c_master_transmit(mpu6050, accel_cfg_reg, 2, 100);
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "transmit failed: %s", esp_err_to_name(err));
	}
	
	// read WHO_AM_I register
	const uint8_t who_am_i_reg = 0x75;
	uint8_t who_am_i = 0;
	
	err = i2c_master_transmit_receive(mpu6050, &who_am_i_reg, 1, &who_am_i, 1, 100);
	if (err != ESP_OK) {
		ESP_LOGW(TAG, "transmit failed: %s", esp_err_to_name(err));
	}
	
	// display the address
	ESP_LOGI(TAG, "device address: 0x%02X", who_am_i);
	if (who_am_i != MPU6050_ADDR) {
		ESP_LOGW(TAG, "unexpected device address: 0x%02X", who_am_i);
	}
	
	ESP_LOGI(TAG, "READY");
	
	
	
	
	
	
	// reading accel in a loop
	while (1) {
		esp_err_t err;
		uint8_t start_measuring_reg = 0x3B;
		uint8_t accel_data[6];
		
		err = i2c_master_transmit_receive(mpu6050, &start_measuring_reg, 1, accel_data, 6, 100); 
		if (err != ESP_OK) {
			ESP_LOGW(TAG, "accel reading failed: %s", esp_err_to_name(err));
			vTaskDelay(pdMS_TO_TICKS(250));
			continue;
		}
		
		int16_t accel_data_x = (int16_t)accel_data[0] << 8 | accel_data[1];
		int16_t accel_data_y = (int16_t)accel_data[2] << 8 | accel_data[3];
		int16_t accel_data_z = (int16_t)accel_data[4] << 8 | accel_data[5];
		
		ESP_LOGI(TAG, "OX: %4.2f | OY: %4.2f | OZ: %4.2f", 
			accel_data_x / 16384.0 , accel_data_y / 16384.0, accel_data_z / 16384.0);
		
		vTaskDelay(pdMS_TO_TICKS(250));
	}
	
	

}










