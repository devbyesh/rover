#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"

#include "esp_wifi.h"
#include "esp_now.h"

#include "nvs_flash.h"

#include "esp_log.h"

#include "macros.h"

#define TAG "PHRLS"

typedef struct
{
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float acc_x;
    float acc_y;
    float acc_z;
    float total_z_rotation;
    i2c_master_dev_handle_t i2c_imu_handle;
    SemaphoreHandle_t imu_mutex;
} imu_handle_t;

typedef struct
{
    float speed;
    float direction; // angle that the rover will travel
    float rotation;  // angle that the rover will face
    int64_t time;
    SemaphoreHandle_t cmd_mutex;
} rover_mvmt_cmd_t;

rover_mvmt_cmd_t latest_command;
imu_handle_t imu;

esp_err_t i2c_write(i2c_master_dev_handle_t i2c_slave, uint8_t addr, uint8_t *data, size_t size)
{
    uint8_t *buf = malloc(size + 1); // one byte added for the address
    if (buf == NULL)
    {
        return ESP_ERR_NO_MEM;
    }

    buf[0] = addr;
    memcpy(&buf[1], data, size);

    ESP_ERROR_CHECK(i2c_master_transmit(i2c_slave, buf, size + 1, 10000));

    free(buf);
    return ESP_OK;
}

esp_err_t i2c_read(i2c_master_dev_handle_t i2c_slave, uint8_t addr, uint8_t *ret_buffer, size_t size)
{
    ESP_ERROR_CHECK(i2c_master_transmit(i2c_slave, &addr, 1, 10000));
    vTaskDelay(10 / portTICK_PERIOD_MS); // wait for slave to answer
    ESP_ERROR_CHECK(i2c_master_receive(i2c_slave, ret_buffer, size, 10000));
    return ESP_OK;
}

esp_err_t imu_get_sensor_data()
{
    uint8_t gyro_xout_h = 0x43;
    const int BUF_SIZE = 6; // 2 bytes needed for each register; 3 registers
    uint8_t buf[BUF_SIZE];
    ESP_ERROR_CHECK(i2c_read(imu.i2c_imu_handle, gyro_xout_h, buf, BUF_SIZE));

    int16_t gyro_x = (int16_t)((buf[0] << 8) | buf[1]); // read 8 bits, left shift 8 bits, then OR the other 8 bits
    int16_t gyro_y = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t gyro_z = (int16_t)((buf[4] << 8) | buf[5]);

    CRITICAL_SECTION(imu.imu_mutex, {
        imu.gyro_x = gyro_x / 131.0;
        imu.gyro_y = gyro_y / 131.0;
        imu.gyro_z = gyro_z / 131.0;
        ESP_LOGE(TAG, "%f", imu.gyro_z);
        if (fabs(imu.gyro_z) > 2)
        {
            imu.total_z_rotation += imu.gyro_z;
        }
    });

    return ESP_OK;
}

esp_err_t imu_init(i2c_master_bus_handle_t bus_handle)
{
    i2c_device_config_t imu_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x68,
        .scl_speed_hz = 100000,
    };

    i2c_master_dev_handle_t i2c_imu_handle;

    ESP_LOGE(TAG, "%p", &bus_handle);
    ESP_LOGE(TAG, "%p", &imu_cfg);
    ESP_LOGE(TAG, "%p", &i2c_imu_handle);

    ESP_ERROR_CHECK(i2c_master_probe(bus_handle, 0X68, -1));
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &imu_cfg, &i2c_imu_handle));

    uint8_t enable_code = 0b00001000; // tells mpu6050 to use 8mHz occilator, disables temerature sensor, and takes it out of sleep mode
    ESP_ERROR_CHECK(i2c_write(i2c_imu_handle, 0x6B, &enable_code, sizeof(enable_code)));
    ESP_LOGI(TAG, "IMU registered");

    imu.i2c_imu_handle = i2c_imu_handle;
    imu.imu_mutex = xSemaphoreCreateMutex();

    return ESP_OK;
}

void on_data_recv(const esp_now_recv_info_t *esp_now_info, const uint8_t *data, int data_len)
{
    CRITICAL_SECTION(latest_command.cmd_mutex, {
        memcpy(&latest_command.speed, data, sizeof(float));                        // Copy speed
        memcpy(&latest_command.direction, data + sizeof(float), sizeof(float));    // Copy direction
        memcpy(&latest_command.rotation, data + 2 * sizeof(float), sizeof(float)); // Copy rotation
    });

    latest_command.time = esp_timer_get_time();
}

esp_err_t espnow_init()
{
    // init nvs
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // init wifi
    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();
    uint8_t macAddr[6] = {0x1A, 0x2A, 0x3A, 0x4A, 0x5A, 0x6A};
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_config));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_mac(WIFI_IF_STA, macAddr));
    ESP_ERROR_CHECK(esp_wifi_start());

    // init esp-now
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_data_recv));

    latest_command.cmd_mutex = xSemaphoreCreateMutex();

    return ESP_OK;
}