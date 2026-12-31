#include "control.h"
#include "camera_uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "tusb.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "frame_parser.h"
#include "laser_ctrl.h"
#include "playback.h"
#include "tinyusb.h"
#include "tinyusb_cdc_acm.h"
#include "tinyusb_default_config.h"

// `RX_CHUNK = 512`：每次从 CDC 批量读最多 512 字节缓冲区；
// `PARTIAL_TIMEOUT_US = 250000：250 ms 断帧超时。如果上一次收到数据到现在间隔 ≥250 ms，就认为上一个帧残片作废，清空解析器。
enum { RX_CHUNK = 512, PARTIAL_TIMEOUT_US = 250000 };


//`parser`：帧解析器状态机（协议私有，识别包边界、校验、取出命令）；
//`last_rx_us`：上一次收到数据的时间戳（微秒）；
//`rx_data`：CDC 批量读取缓冲区。
static frame_parser_t parser;
static int64_t last_rx_us;
static uint8_t rx_data[RX_CHUNK];

// 仅 CDC 回调修改状态。应答排队，相机逐帧通知发送任务。
static control_state_t control;
static QueueHandle_t replies;
static QueueHandle_t snapshots, samples;
static TaskHandle_t sender;

static void camera_received(const link41_sample_t *sample)
{
    control_state_t state;
    if (xQueuePeek(snapshots, &state, 0) != pdPASS || state.mode != MODE_TRACK) return;
    if (xQueueSend(samples, sample, 0) != pdPASS) {
        link41_sample_t dropped;
        xQueueReceive(samples, &dropped, 0);
        xQueueSend(samples, sample, 0);
    }
    if (sender) xTaskNotifyGive(sender);
}

static void make_reply(const control_state_t *state, const control_request_t *req,
                       uint8_t result, const link41_sample_t *camera, uint8_t *packet)
{
    const laser_ctrl_status_t laser = laser_ctrl_get_status();
    const uint8_t flags = (laser.ready ? 1 : 0) | (laser.enabled ? 2 : 0) |
        (laser.track_light ? 4 : 0);
    control_reply(state, req, result, flags, laser.brightness, playback_last_xy(), camera, packet);
}

static void process_control(void)
{
    const uint8_t previous = control.mode;
    uint8_t result = control_apply(&control, &parser.request);
    const link41_sample_t before = camera_latest();
    if (result == RESULT_OK && parser.request.opcode == CMD_WINDOW &&
        !camera_send_window(control.window_packet)) result = RESULT_UART;
    if (control.mode != previous) {
        laser_ctrl_apply_command(false);
        // 同一条发布通道保证新轨迹与停止帧有序交接，旧轨迹不会自动恢复。
        parser.points = playback_publish(0, (uint32_t)esp_timer_get_time(), (galvo_timing_t){0});
    }
    xQueueOverwrite(snapshots, &control);
    if (control.mode != previous) xQueueReset(samples);
    uint8_t packet[STATUS_SIZE];
    make_reply(&control, &parser.request, result, &before, packet);
    if (parser.request.opcode == CMD_RAW && result == RESULT_OK) {
        if (!camera_raw(packet + 6)) {
            packet[6] = RESULT_NO_DATA;
        } else if (LINK41_SIZE == 19) {
            for (unsigned i = 25; i < 38; ++i) packet[i] = 0;
        }
        uint16_t crc = frame_crc(packet + 2, 36);
        packet[38] = crc >> 8;
        packet[39] = crc;
    }
    xQueueSend(replies, packet, 0);
    if (sender) xTaskNotifyGive(sender);
}

static void status_task(void *arg)
{
    (void)arg;
    uint8_t packet[STATUS_SIZE];
    control_request_t report = {0};
    control_state_t state;
    link41_sample_t sample;
    for (;;) {
        if (!uxQueueMessagesWaiting(replies) && !uxQueueMessagesWaiting(samples)) {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
        if (!tud_mounted() || tud_cdc_n_write_available(0) < STATUS_SIZE) {
            vTaskDelay(1);
            while (uxQueueMessagesWaiting(samples) > 1) xQueueReceive(samples, &sample, 0);
            continue;
        }
        if (xQueueReceive(replies, packet, 0) != pdPASS) {
            if (xQueueReceive(samples, &sample, 0) != pdPASS ||
                xQueuePeek(snapshots, &state, 0) != pdPASS || state.mode != MODE_TRACK) continue;
            link41_expire(&sample, esp_timer_get_time());
            if (!sample.online) continue;
            make_reply(&state, &report, RESULT_OK, &sample, packet);
            ++report.seq;
        }
        tud_cdc_n_write(0, packet, STATUS_SIZE);
        tud_cdc_n_write_flush(0);
    }
}


/**
 * @brief 重置解析器、绑定新的写入缓冲区、清除上次接收时间
 * 
 */
static void clear_partial_frame(void)
{
    frame_parser_reset(&parser, playback_write_buffer());
    last_rx_us = 0;
}

/**
 * @brief  回调在 Core 0 的 TinyUSB 任务中运行。只在新字节到达时解析。
 * 
 * @param port 
 * @param event 
 */
static void cdc_rx(int port, cdcacm_event_t *event)
{
    (void)event;
    
    size_t received;
    //循环读，直到 CDC 接收缓冲区空，避免一次回调只处理少量字节造成堆积
    while (tinyusb_cdcacm_read(port, rx_data, sizeof(rx_data), &received) == ESP_OK &&received > 0) {
        const int64_t now = esp_timer_get_time();
        //超时清除缓存区，只要不是第一次接收，并且距离上次数据超过 250 ms → 清残帧
        if (last_rx_us != 0 && now - last_rx_us >= PARTIAL_TIMEOUT_US) {
            clear_partial_frame();
        }
        last_rx_us = now;

        //统计 / 日志：记录收到多少字节，用于测速、调试
        playback_record_rx(received);

        //逐字节喂给解析器
        for (size_t i = 0; i < received; ++i) {
            //`frame_parser_byte` 是状态机，返回值含义约定
            const uint16_t result = frame_parser_byte(&parser, rx_data[i]);

            //`FRAME_LASER_ON` / `FRAME_LASER_OFF`：激光开关命令
            if (result == FRAME_CONTROL) {
                process_control();
            } else if (result == FRAME_LASER_OFF) {
                laser_ctrl_apply_command(false);
            } else if (control.mode != MODE_DRAW) {
                // 跟踪与待机只接受控制帧和全局关光。
                continue;
            } else if (result == FRAME_LASER_ON) {
                laser_ctrl_apply_command(true);
            } else if (result == FRAME_LASER_BRIGHTNESS) {
                laser_ctrl_set_brightness(parser.brightness);
            } else if (result > 0) {//解析出一个有效的振镜点帧，`result` 是帧长度或标记
                //写到这个新点缓冲区
                galvo_point_t *next =playback_publish(result, (uint32_t)esp_timer_get_time(), parser.timing);

                //重置解析器
                frame_parser_reset(&parser, next);
            }
        }
    }
}

/**
 * @brief 连接回调清除缓存
 * 
 * @param port 
 * @param event 
 */
static void cdc_line_state(int port, cdcacm_event_t *event)
{
    //回调函数签名要求必须带上 `port`，但是这个函数逻辑不需要它，所以加一行 `(void)port;` 消警告，下同
    (void)port;
    //关闭串口 → 清空半包
    if (!event->line_state_changed_data.dtr) {
        clear_partial_frame();
    }
}
/**
 * @brief USB 设备断开（拔线），同样清理半包，避免解析器状态脏
 * 
 * @param event 
 * @param arg 
 */
static void usb_event(tinyusb_event_t *event, void *arg)
{
    (void)arg;
    if (event->id == TINYUSB_EVENT_DETACHED) {
        xQueueReset(replies);
        clear_partial_frame();
    }
}

/**
 * @brief 主函数
 * 
 */
void app_main(void)
{
    control_init(&control);
    replies = xQueueCreate(16, STATUS_SIZE);
    snapshots = xQueueCreate(1, sizeof(control_state_t));
    samples = xQueueCreate(8, sizeof(link41_sample_t));
    ESP_ERROR_CHECK(samples && replies && snapshots ? ESP_OK : ESP_ERR_NO_MEM);
    //初始化激光器
    ESP_ERROR_CHECK(laser_ctrl_init());
    ESP_ERROR_CHECK(camera_uart_start(camera_received));
    //分配轨迹缓冲，创建输出任务
    ESP_ERROR_CHECK(playback_start());
    //初始化解析状态
    clear_partial_frame();

    //TINYUSB_DEFAULT_CONFIG` 是宏，填充一套默认配置；`usb_event` 是 TinyUSB 的事件回调，设备挂载、断开、配置完成等事件会走到这个函数
    tinyusb_config_t usb = TINYUSB_DEFAULT_CONFIG(usb_event);
    
    //指定 TinyUSB 后台任务跑在 CPU0
    usb.task.xCoreID = 0;

    //安装 TinyUSB 底层驱动，初始化 USB 控制器、TinyUSB 栈、创建后台处理任务
    ESP_ERROR_CHECK(tinyusb_driver_install(&usb));

    //注册 CDC-ACM 虚拟串口 0
    const tinyusb_config_cdcacm_t cdc = {
        .cdc_port = TINYUSB_CDC_ACM_0,//USB Communications Device Class, Abstract Control Model（USB虚拟串口）
        .callback_rx = cdc_rx,//收到串口数据时回调
        .callback_line_state_changed = cdc_line_state,//DTR/RTS 状态变化回调（打开串口、关闭串口经常触发这个）
    };
    //初始化CDC
    ESP_ERROR_CHECK(tinyusb_cdcacm_init(&cdc));

    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(status_task, "cdc_status", 3072, NULL, 2,
                                            &sender, 0) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_LOGI("galvo", "Native USB CDC ready; logs on UART0");
}
