#pragma once
#include "esp_err.h"
#include "link41.h"

esp_err_t camera_uart_start(void (*received)(const link41_sample_t *));
bool camera_send_window(const uint8_t packet[10]);
bool camera_raw(uint8_t data[LINK41_SIZE]);
link41_sample_t camera_latest(void);
