#include <math.h>
#include <string.h>
#include <stdio.h>

#include "driver/i2c_master.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "movement.h"
#include "peripherals.h"
#include "macros.h"

#include "esp_task_wdt.h"

#define TAG "RVRM"

motor_handle_t motor_1, motor_2, motor_3;

void handle_rover_mvmt(void *pvParameters)
{
    while (1)
    {
        float v1 = 0;
        float v2 = 0;
        float v3 = 0;

        // correct robot drift
        CRITICAL_SECTION(imu.imu_mutex, {
            if (fabs(imu.total_z_rotation) > 350)
            {
                v1 = ((imu.total_z_rotation >= 0) ? .5 : -.5);
                v2 = ((imu.total_z_rotation >= 0) ? .5 : -.5);
                v3 = ((imu.total_z_rotation >= 0) ? .5 : -.5);
            }
        });

        // gather esp-now data
        int64_t curr_time = esp_timer_get_time();
        if (latest_command.time + 25000 > curr_time)
        {
            if (xSemaphoreTake(latest_command.cmd_mutex, 15 / portTICK_PERIOD_MS))
            {
                v1 += cos(latest_command.direction);
                v2 += -.5 * cos(latest_command.direction) + ((sqrt(3) / 2) * sin(latest_command.direction));
                v3 += -.5 * cos(latest_command.direction) - ((sqrt(3) / 2) * sin(latest_command.direction));
                xSemaphoreGive(latest_command.cmd_mutex);

                // normalize
                float v_max = fmax(fmax(fabs(v1), fabs(v2)), fabs(v3));
                v1 /= v_max;
                v2 /= v_max;
                v3 /= v_max;
            }
        }

        // move motors
        ESP_LOGI(TAG, "Rotating at %f, %f, %f rad/sec", v1, v2, v3);
        motor_move_at(&motor_1, v1 / 1.5);
        motor_move_at(&motor_2, v2 / 1.5);
        motor_move_at(&motor_3, v3 / 1.5);

        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void handle_imu(void *pvParameters)
{

    while (1)
    {
        imu_get_sensor_data(&imu);
    }
}

void app_main(void)
{

    // configure timer, shared across all pwms
    ledc_fade_func_install(0);
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_num = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz = 25,
        .clk_cfg = LEDC_AUTO_CLK};
    ledc_timer_config(&ledc_timer);

    // init all motors
    motor_init(&motor_1, 32, 25, LEDC_CHANNEL_0, LEDC_CHANNEL_1, .9, &ledc_timer);
    motor_init(&motor_2, 16, 17, LEDC_CHANNEL_2, LEDC_CHANNEL_3, 1.2, &ledc_timer);
    motor_init(&motor_3, 26, 27, LEDC_CHANNEL_4, LEDC_CHANNEL_5, 1.2, &ledc_timer);

    // init i2c
    i2c_master_bus_config_t i2c_mst_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = -1,
        .scl_io_num = 22,
        .sda_io_num = 21,
        .glitch_ignore_cnt = 7,
    };
    i2c_master_bus_handle_t bus_handle;


    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_mst_config, &bus_handle));
    ESP_ERROR_CHECK(imu_init(&imu, bus_handle));

    // init espnow
    espnow_init();

    // init event loops
    TaskHandle_t handle_rover_mvmt_handler;
    xTaskCreate(handle_rover_mvmt, "handle_rover_mvmt_handler", 8192, NULL, 4, &handle_rover_mvmt_handler);

    TaskHandle_t handle_imu_handler;
    xTaskCreate(handle_imu, "handle_imu_handler", 8192, NULL, 4, &handle_imu_handler);
}