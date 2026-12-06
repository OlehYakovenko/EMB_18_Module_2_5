#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>
#include <inttypes.h>

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// GPIO configuration
#define RELAY_GPIO GPIO_NUM_5
#define LED_GPIO   GPIO_NUM_6

// Timer configuration
#define TIMER_RESOLUTION_HZ 1000000

// Fan timing configuration
#define FAN_ON_SEC     5ULL
#define FAN_PERIOD_SEC 20ULL
#define FAN_OFF_SEC    (FAN_PERIOD_SEC - FAN_ON_SEC)

#define FAN_ON_US  (FAN_ON_SEC * TIMER_RESOLUTION_HZ)
#define FAN_OFF_US (FAN_OFF_SEC * TIMER_RESOLUTION_HZ)

#define LOG_POLL_INTERVAL_MS 10

static const char *TAG = "FAN_TIMER";

// Fan states
typedef enum {
    FAN_OFF,
    FAN_ON
} fan_state_t;

static atomic_int fan_state = FAN_OFF;

// GPIO initialization
static void init_gpio(void)
{
    gpio_config_t config = {
        .pin_bit_mask = (1ULL << RELAY_GPIO) |
                        (1ULL << LED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&config));

    gpio_set_level(RELAY_GPIO, 0);
    gpio_set_level(LED_GPIO, 0);
}

// Update fan and LED states
static void set_fan_state(fan_state_t state)
{
    gpio_set_level(RELAY_GPIO, state == FAN_ON);
    gpio_set_level(LED_GPIO, state == FAN_ON);

    atomic_store(&fan_state, state);
}

// Hardware timer interrupt callback
static bool on_timer_alarm(
    gptimer_handle_t timer,
    const gptimer_alarm_event_data_t *edata,
    void *user_ctx)
{
    fan_state_t next_state;
    uint64_t next_interval;

    if (atomic_load(&fan_state) == FAN_ON) {
        next_state = FAN_OFF;
        next_interval = FAN_OFF_US;
    } else {
        next_state = FAN_ON;
        next_interval = FAN_ON_US;
    }

    gptimer_alarm_config_t alarm_config = {
        .alarm_count = edata->alarm_value + next_interval,
        .flags.auto_reload_on_alarm = false
    };

    if (gptimer_set_alarm_action(timer, &alarm_config) != ESP_OK) {
        set_fan_state(FAN_OFF);
        return false;
    }

    set_fan_state(next_state);

    return false;
}

// Hardware timer initialization
static void init_timer(void)
{
    gptimer_handle_t timer = NULL;

    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TIMER_RESOLUTION_HZ
    };

    ESP_ERROR_CHECK(
        gptimer_new_timer(&timer_config, &timer)
    );

    gptimer_event_callbacks_t callbacks = {
        .on_alarm = on_timer_alarm
    };

    ESP_ERROR_CHECK(
        gptimer_register_event_callbacks(
            timer, &callbacks, NULL
        )
    );

    gptimer_alarm_config_t alarm_config = {
        .alarm_count = FAN_ON_US,
        .flags.auto_reload_on_alarm = false
    };

    ESP_ERROR_CHECK(
        gptimer_set_alarm_action(timer, &alarm_config)
    );

    ESP_ERROR_CHECK(gptimer_enable(timer));

    set_fan_state(FAN_ON);

    if (gptimer_start(timer) != ESP_OK) {
        set_fan_state(FAN_OFF);
        ESP_LOGE(TAG, "Failed to start hardware timer");
        return;
    }
}

// Application entry point
void app_main(void)
{
    init_gpio();
    init_timer();

    ESP_LOGI(TAG, "Fan configuration:");
    ESP_LOGI(TAG, "ON duration: %llu sec", FAN_ON_SEC);
    ESP_LOGI(TAG, "OFF duration: %llu sec", FAN_OFF_SEC);
    ESP_LOGI(TAG, "Cycle period: %llu sec", FAN_PERIOD_SEC);

    fan_state_t previous_state = atomic_load(&fan_state);
    int64_t previous_time = esp_timer_get_time();

    ESP_LOGI(TAG, "Fan: %s",
             previous_state == FAN_ON ? "ON" : "OFF");

    // Monitoring only.
    // Fan control is performed independently by GPTimer ISR.
    while (1) {
        fan_state_t current_state = atomic_load(&fan_state);

        if (current_state != previous_state) {
            int64_t current_time = esp_timer_get_time();
            int64_t duration = current_time - previous_time;

            ESP_LOGI(TAG,
                     "Fan: %s | Previous state: %s | Duration: %.3f sec",
                     current_state == FAN_ON ? "ON" : "OFF",
                     previous_state == FAN_ON ? "ON" : "OFF",
                     duration / 1000000.0);

            previous_state = current_state;
            previous_time = current_time;
        }

        vTaskDelay(pdMS_TO_TICKS(LOG_POLL_INTERVAL_MS));
    }
}