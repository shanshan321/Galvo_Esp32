/**
 * @file dac8562.c
 * @author Shine (2411618674@qq.com)
 * @brief 
 * @version 0.1
 * @date 2026-12-06
 * @note DAC驱动
 * @copyright Copyright (c) 2026
 * 
 */
#include "dac8562.h"

#include "driver/spi_master.h"
#include "esp_rom_sys.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "hal/spi_ll.h"

//SPI引脚定义
enum {
    DAC_MOSI_GPIO = 4,
    DAC_SCLK_GPIO = 5,
    DAC_SYNC_GPIO = 6,
    DAC_RESET = 0x28,
    DAC_ENABLE_REFERENCE = 0x38,
    DAC_BUFFER_X = 0x00,
    DAC_WRITE_Y_UPDATE_BOTH = 0x11,
    DAC_SPI_TIMEOUT_US = 8,
};

static spi_device_handle_t dac;
static uint32_t spi_timeout_cycles;

/**
 * @brief SPI发送数据
 * 
 * @param command 
 * @param value 
 * @return esp_err_t 
 */
static esp_err_t dac_init_write(uint8_t command, uint16_t value)
{
    // SYNC 由硬件片选驱动，每条命令独立占 24 个时钟。
    spi_transaction_t transaction = {
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 24,
        .tx_data = { command, value >> 8, value & 0xff },
    };
    return spi_device_polling_transmit(dac, &transaction);
}

// 初始化事务已配置 24 位 MOSI、时钟模式和硬件片选。SPI2 始终由本任务
// 独占，播放时复用配置，只更新发送寄存器并等待完成。
static esp_err_t IRAM_ATTR dac_write(uint8_t command, uint16_t value)
{
    spi_dev_t *const hw = SPI_LL_GET_HW(SPI2_HOST);
    if (hw->cmd.update || spi_ll_get_running_cmd(hw)) {
        return ESP_ERR_INVALID_STATE;
    }

    const uint8_t tx[4] = { command, value >> 8, value & 0xff, 0 };
    const uint32_t start = esp_cpu_get_cycle_count();
    spi_ll_clear_int_stat(hw);
    spi_ll_write_buffer(hw, tx, 24);
    hw->cmd.update = 1;
    while (hw->cmd.update) {
        if (esp_cpu_get_cycle_count() - start >= spi_timeout_cycles) {
            return ESP_ERR_TIMEOUT;
        }
    }
    spi_ll_user_start(hw);
    while (!spi_ll_usr_is_done(hw) || spi_ll_get_running_cmd(hw)) {
        if (esp_cpu_get_cycle_count() - start >= spi_timeout_cycles) {
            return ESP_ERR_TIMEOUT;
        }
    }
    return ESP_OK;
}

/**
 * @brief DACxy双通道输出
 * 
 * @param x 
 * @param y 
 * @return esp_err_t 
 */
esp_err_t IRAM_ATTR dac8562_write_xy(uint16_t x, uint16_t y)
{
    esp_err_t err = dac_write(DAC_BUFFER_X, x);
    if (err != ESP_OK) {
        return err;
    }
    // 原板 R10 将 LDAC 拉高，输入缓存不会因外部 LDAC 提前提交。
    // DAC 要求帧间 SYNC 为高至少 80 ns。1 µs 留出余量，
    // 第二帧最后一个下降沿同时提交已经缓存的 X 和新写入的 Y。
    esp_rom_delay_us(1);
    return dac_write(DAC_WRITE_Y_UPDATE_BOTH, y);
}

/**
 * @brief DAC初始化
 * 
 * @param actual_clock_khz 
 * @note 只能由 DAC 输出任务调用，初始化结束时完成两路回中。
 * @return esp_err_t 
 */
esp_err_t dac8562_init(int *actual_clock_khz)
{
    const spi_bus_config_t bus = {
        .mosi_io_num = DAC_MOSI_GPIO,
        .miso_io_num = -1,
        .sclk_io_num = DAC_SCLK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .max_transfer_sz = 4,
    };

    const spi_device_interface_config_t device = {
        .clock_speed_hz = DAC8562_SPI_HZ,
        .mode = 1,
        .spics_io_num = DAC_SYNC_GPIO,
        .queue_size = 1,
        .cs_ena_posttrans = 1,
    };

    esp_err_t err = spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED);
    if (err != ESP_OK) {
        return err;
    }

    err = spi_bus_add_device(SPI2_HOST, &device, &dac);
    if (err != ESP_OK) {
        spi_bus_free(SPI2_HOST);
        return err;
    }

    err = spi_device_get_actual_freq(dac, actual_clock_khz);
    if (err != ESP_OK) {
        goto remove_device;
    }
    
    // SPI2 只给 DAC 使用，输出任务一次取得总线，之后每个 XY 点的
    // 两条轮询事务都不再各自获取和释放 FreeRTOS 总线信号量。
    err = spi_device_acquire_bus(dac, portMAX_DELAY);
    if (err != ESP_OK) {
        goto remove_device;
    }
    spi_timeout_cycles = DAC_SPI_TIMEOUT_US * esp_rom_get_cpu_ticks_per_us();
    err = dac_init_write(DAC_RESET, 0x0001);
    if (err == ESP_OK) {
        esp_rom_delay_us(1);
        err = dac_init_write(DAC_ENABLE_REFERENCE, 0x0001);
    }
    if (err == ESP_OK) {
        // DAC 复位输出零码，内部参考稳定后成对写入中点码。
        esp_rom_delay_us(1000);
        err = dac8562_write_xy(DAC8562_CENTER_CODE, DAC8562_CENTER_CODE);
    }
    if (err == ESP_OK) {
        return ESP_OK;
    }
    spi_device_release_bus(dac);

remove_device:
    spi_bus_remove_device(dac);
    spi_bus_free(SPI2_HOST);
    dac = NULL;
    return err;
}
/**
 * @brief 释放总线
 * 
 */
void dac8562_release_bus(void)
{
    spi_device_release_bus(dac);
    spi_bus_remove_device(dac);
    spi_bus_free(SPI2_HOST);
    dac = NULL;
}
