#ifndef PERIPHERALS_H
#define PERIPHERALS_H

#include "driver/i2c_master.h"
typedef struct
{
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float acc_x;
    float acc_y;
    float acc_z;
    float total_z_rotation;
    SemaphoreHandle_t imu_mutex;
    i2c_master_dev_handle_t i2c_imu_handle;
} imu_handle_t;

typedef struct
{
    float speed;
    float direction; // angle that the rover will travel
    float rotation;  // angle that the rover will face
    int64_t time;
    SemaphoreHandle_t cmd_mutex;
} rover_mvmt_cmd_t;

esp_err_t i2c_write(i2c_master_dev_handle_t i2c_slave, uint8_t addr, uint8_t *data, size_t size);
esp_err_t i2c_read(i2c_master_dev_handle_t i2c_slave, uint8_t addr, uint8_t *ret_buffer, size_t size);
esp_err_t imu_get_sensor_data(imu_handle_t *handle);
esp_err_t imu_init(imu_handle_t *handle, i2c_master_bus_handle_t bus_handle);
esp_err_t espnow_init();
void ENTER_CRITICAL(SemaphoreHandle_t mutex, int _);
void EXIT_CRITICAL(SemaphoreHandle_t mutex);
extern rover_mvmt_cmd_t latest_command;
extern imu_handle_t imu;


#endif