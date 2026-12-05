#pragma once

#include <stdbool.h>
#include "esp_err.h"

esp_err_t laser_ctrl_init(void);
// DAC 输出故障时立即关断；恢复就绪不会自动打开激光。
void laser_ctrl_set_ready(bool ready);
// 仅由应用 USB CDC 的完整激光命令调用。关命令始终有效。
void laser_ctrl_apply_command(bool enable);
