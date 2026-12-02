#include "laser_ctrl.h"

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LASER_OUTPUT GPIO_NUM_3
#define LASER_BUTTON GPIO_NUM_0

static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t button_task_handle;
static bool output_ready;
static bool enabled;

void laser_ctrl_set_ready(bool ready)
{
    portENTER_CRITICAL(&state_lock);
    output_ready = ready;
    if (!ready) {
        enabled = false;
        gpio_set_level(LASER_OUTPUT, 0);
    }
    portEXIT_CRITICAL(&state_lock);
}

static void button_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(25));
        if (gpio_get_level(LASER_BUTTON) != 0) {
            continue;
        }
        // 和 DAC 故障关断共用一把锁，避免按钮覆盖关断操作。
        portENTER_CRITICAL(&state_lock);
        if (output_ready) {
            enabled = !enabled;
            gpio_set_level(LASER_OUTPUT, enabled);
        }
        portEXIT_CRITICAL(&state_lock);
        do {
            vTaskDelay(pdMS_TO_TICKS(10));
        } while (gpio_get_level(LASER_BUTTON) == 0);
        ulTaskNotifyTake(pdTRUE, 0);
    }
}

static void button_isr(void *arg)
{
    (void)arg;
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(button_task_handle, &wake);
    if (wake) {
        portYIELD_FROM_ISR();
    }
}

esp_err_t laser_ctrl_init(void)
{
    // 上电先清输出锁存，再使能输出引脚，避免初始化时点亮。
    gpio_set_level(LASER_OUTPUT, 0);
    gpio_config_t output = {
        .pin_bit_mask = 1ULL << LASER_OUTPUT,
        .mode = GPIO_MODE_OUTPUT,
    };
    esp_err_t err = gpio_config(&output);
    if (err != ESP_OK) {
        return err;
    }
    gpio_config_t input = {
        .pin_bit_mask = 1ULL << LASER_BUTTON,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    err = gpio_config(&input);
    if (err != ESP_OK) {
        return err;
    }
    err = gpio_install_isr_service(0);
    if (err != ESP_OK) {
        return err;
    }
    if (xTaskCreatePinnedToCore(button_task, "galvo_button", 2048, NULL, 3,
                                &button_task_handle, 0) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return gpio_isr_handler_add(LASER_BUTTON, button_isr, NULL);
}
