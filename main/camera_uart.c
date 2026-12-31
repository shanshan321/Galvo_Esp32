#include "camera_uart.h"
#include <string.h>
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

enum {
    CAMERA_PORT = UART_NUM_1,
    CAMERA_TX = 10,
    CAMERA_RX = 11,
    CAMERA_BAUD = 2000000,
};

static void (*on_frame)(const link41_sample_t *);
static QueueHandle_t latest, raw_frames;

typedef struct {
    int64_t time_us;
    uint8_t bytes[LINK41_SIZE];
} raw_frame_t;

bool camera_raw(uint8_t data[LINK41_SIZE])
{
    raw_frame_t frame;
    if (xQueueReceive(raw_frames, &frame, 0) != pdPASS ||
        esp_timer_get_time() - frame.time_us >= LINK41_TIMEOUT_US) return false;
    memcpy(data, frame.bytes, LINK41_SIZE);
    return true;
}

bool camera_send_window(const uint8_t packet[10])
{
    return uart_write_bytes(CAMERA_PORT, packet, 10) == 10;
}
static QueueHandle_t events;

link41_sample_t camera_latest(void)
{
    link41_sample_t sample = {0};
    xQueuePeek(latest, &sample, 0);
    link41_expire(&sample, esp_timer_get_time());
    return sample;
}

static void camera_task(void *arg)
{
    (void)arg;
    link41_parser_t parser = {0};
    uint8_t bytes[256];
    uart_event_t event;
    int64_t last_rx = 0;
    for (;;) {
        if (xQueueReceive(events, &event, portMAX_DELAY) != pdPASS) continue;
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
            event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR) {
            uart_flush_input(CAMERA_PORT);
            xQueueReset(events);
            parser.used = 0;
            xQueueReset(raw_frames);
            parser.latest.info = (link41_info_t){0};
            parser.latest.online = false;
            parser.latest.spot = false;
            xQueueOverwrite(latest, &parser.latest);
            continue;
        }
        if (event.type != UART_DATA) continue;
        int count;
        while ((count = uart_read_bytes(CAMERA_PORT, bytes, sizeof(bytes), 0)) > 0) {
            const int64_t now = esp_timer_get_time();
            if (now - last_rx >= LINK41_TIMEOUT_US) parser.used = 0;
            last_rx = now;
            for (int i = 0; i < count; ++i) {
                // 校验失败时解析器可能移动数据，先保留完整候选帧。
                if (parser.used == LINK41_SIZE - 1) {
                    raw_frame_t frame = {.time_us = now};
                    memcpy(frame.bytes, parser.data, LINK41_SIZE - 1);
                    frame.bytes[LINK41_SIZE - 1] = bytes[i];
                    xQueueOverwrite(raw_frames, &frame);
                }
                if (link41_feed(&parser, bytes[i], now)) on_frame(&parser.latest);
            }
            xQueueOverwrite(latest, &parser.latest);
        }
    }
}

esp_err_t camera_uart_start(void (*received)(const link41_sample_t *))
{
    on_frame = received;
    const uart_config_t config = {
        .baud_rate = CAMERA_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    latest = xQueueCreate(1, sizeof(link41_sample_t));
    raw_frames = xQueueCreate(1, sizeof(raw_frame_t));
    if (!latest || !raw_frames) return ESP_ERR_NO_MEM;
    esp_err_t err = uart_param_config(CAMERA_PORT, &config);
    if (err != ESP_OK) return err;
    err = uart_set_pin(CAMERA_PORT, CAMERA_TX, CAMERA_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;
    err = uart_driver_install(CAMERA_PORT, 8192, 0, 32, &events, 0);
    if (err != ESP_OK) return err;
    err = uart_set_rx_timeout(CAMERA_PORT, 2);
    if (err != ESP_OK) return err;
    if (xTaskCreatePinnedToCore(camera_task, "link41_rx", 3072, NULL, 6, NULL, 0) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI("link41", "UART1 TX=%d RX=%d baud=%d 8N1", CAMERA_TX, CAMERA_RX, CAMERA_BAUD);
    return ESP_OK;
}
