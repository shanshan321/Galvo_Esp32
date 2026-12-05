#include "esp_log.h"
#include "esp_timer.h"
#include "frame_parser.h"
#include "laser_ctrl.h"
#include "playback.h"
#include "tinyusb.h"
#include "tinyusb_cdc_acm.h"
#include "tinyusb_default_config.h"

enum { RX_CHUNK = 512, PARTIAL_TIMEOUT_US = 250000 };

static frame_parser_t parser;
static int64_t last_rx_us;
static uint8_t rx_data[RX_CHUNK];

static void clear_partial_frame(void)
{
    frame_parser_reset(&parser, playback_write_buffer());
    last_rx_us = 0;
}

static void cdc_rx(int port, cdcacm_event_t *event)
{
    (void)event;
    // 回调在 Core 0 的 TinyUSB 任务中运行。只在新字节到达时解析。
    size_t received;
    while (tinyusb_cdcacm_read(port, rx_data, sizeof(rx_data), &received) == ESP_OK &&
           received > 0) {
        const int64_t now = esp_timer_get_time();
        if (last_rx_us != 0 && now - last_rx_us >= PARTIAL_TIMEOUT_US) {
            clear_partial_frame();
        }
        last_rx_us = now;
        playback_record_rx(received);
        for (size_t i = 0; i < received; ++i) {
            const uint16_t result = frame_parser_byte(&parser, rx_data[i]);
            if (result == FRAME_LASER_ON || result == FRAME_LASER_OFF) {
                laser_ctrl_apply_command(result == FRAME_LASER_ON);
            } else if (result > 0) {
                galvo_point_t *next =
                    playback_publish(result, (uint32_t)esp_timer_get_time());
                frame_parser_reset(&parser, next);
            }
        }
    }
}

static void cdc_line_state(int port, cdcacm_event_t *event)
{
    (void)port;
    if (!event->line_state_changed_data.dtr) {
        clear_partial_frame();
    }
}

static void usb_event(tinyusb_event_t *event, void *arg)
{
    (void)arg;
    if (event->id == TINYUSB_EVENT_DETACHED) {
        clear_partial_frame();
    }
}

void app_main(void)
{
    //初始化激光器
    ESP_ERROR_CHECK(laser_ctrl_init());
    //初始化DAC
    ESP_ERROR_CHECK(playback_start());

    clear_partial_frame();

    tinyusb_config_t usb = TINYUSB_DEFAULT_CONFIG(usb_event);
    
    usb.task.xCoreID = 0;

    ESP_ERROR_CHECK(tinyusb_driver_install(&usb));

    const tinyusb_config_cdcacm_t cdc = {
        .cdc_port = TINYUSB_CDC_ACM_0,
        .callback_rx = cdc_rx,
        .callback_line_state_changed = cdc_line_state,
    };

    ESP_ERROR_CHECK(tinyusb_cdcacm_init(&cdc));

    ESP_LOGI("galvo", "Native USB CDC ready; logs on UART0");
}
