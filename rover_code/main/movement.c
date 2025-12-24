#include "driver/ledc.h"
#include "math.h"

#include "esp_log.h"

const char *TAG = "MVMT";

typedef struct
{
    ledc_channel_t in_1;
    ledc_channel_t in_2;
    int max_duty;
    bool is_moving;
} motor_handle_t;

esp_err_t configure_ledc_channel(int gpio_num, ledc_channel_t channel, ledc_timer_t timer)
{
    ledc_channel_config_t ledc_channel = {
        .gpio_num = gpio_num,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = timer,
        .duty = 0,
        .hpoint = 0, // start point of the pwm signal
    };

    return ledc_channel_config(&ledc_channel);
}

esp_err_t motor_init(
    motor_handle_t *handle,
    int gpio_in_1, int gpio_in_2,
    ledc_channel_t channel_in_1,
    ledc_channel_t channel_in_2,
    float seconds_per_rotation,
    ledc_timer_config_t *timer_config)
{
    // configure pwm for in1
    esp_err_t in1_return = configure_ledc_channel(gpio_in_1, channel_in_1, timer_config->timer_num);
    ESP_ERROR_CHECK(in1_return);

    // configure pwm for in2
    esp_err_t in2_return = configure_ledc_channel(gpio_in_2, channel_in_2, timer_config->timer_num);
    ESP_ERROR_CHECK(in2_return);

    handle->in_1 = channel_in_1;
    handle->in_2 = channel_in_2;
    handle->max_duty = pow(2, (int)timer_config->duty_resolution) - 1;

    ESP_LOGI(TAG, "Motor created at channels %i and %i", channel_in_1, channel_in_2);

    return ESP_OK;
}

esp_err_t motor_stop(motor_handle_t *handle)
{
    if (handle->is_moving)
    {
        ESP_LOGI(TAG, "Stopping motor at channels %i and %i", handle->in_1, handle->in_2);

        // set in1 and in2 to 0 to stop motor
        esp_err_t result_in_1_err = ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, handle->in_1, 0, 0);
        ESP_ERROR_CHECK(result_in_1_err);
        esp_err_t result_in_2_err = ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, handle->in_2, 0, 0);
        ESP_ERROR_CHECK(result_in_2_err);

        // update state
        handle->is_moving = false;

        return ESP_OK;
    }

    return ESP_OK;
}

esp_err_t motor_move_at(motor_handle_t *handle, float duty_percent)
{
    if (duty_percent == 0)
    {
        motor_stop(handle);
        return ESP_OK;
    }

    int calcuated_duty = fabs((duty_percent)*handle->max_duty);
    ESP_LOGI(TAG, "Moving motor at channels %i and %i with a duty cycle of %i", handle->in_1, handle->in_2, calcuated_duty);

    if (duty_percent <= 0)
    {
        // in1 goes to duty cycle and in2 goes low
        esp_err_t result_in_1_err = ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, handle->in_1, calcuated_duty, 0); // thread-safe version, just in case
        ESP_ERROR_CHECK(result_in_1_err);
        esp_err_t result_in_2_err = ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, handle->in_2, 0, 0);
        ESP_ERROR_CHECK(result_in_2_err);
    }
    else
    {
        // in2 goes to duty cycle and in1 goes low
        esp_err_t result_in_1_err = ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, handle->in_1, 0, 0);
        ESP_ERROR_CHECK(result_in_1_err);
        esp_err_t result_in_2_err = ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE, handle->in_2, calcuated_duty, 0);
        ESP_ERROR_CHECK(result_in_2_err);
    }

    // update state
    handle->is_moving = true;

    return ESP_OK;
}