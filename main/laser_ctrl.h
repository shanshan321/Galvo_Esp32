#pragma once

#include <stdbool.h>
#include "esp_err.h"

esp_err_t laser_ctrl_init(void);
// DAC 任务发布输出状态。进入故障时立即关断，恢复后由按钮重新使能。
void laser_ctrl_set_ready(bool ready);
