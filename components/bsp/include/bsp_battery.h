// components/bsp/include/bsp_battery.h
// CellWise CW2017 电量计:I2C 0x63,与 ES8311 共用总线。
// BSP 写入自定义电池 profile,芯片直接给 SOC%,无需外部分压电阻与查表。
#pragma once

#include "esp_err.h"

// 初始化。内部会调 bsp_i2c_init()(幂等)。
// 芯片不应答时返回 ESP_ERR_NOT_FOUND —— 上层可据此在 UI 上标记该项不可用。
esp_err_t bsp_battery_init(void);

// 将 CW2017 CONFIG 写为睡眠值并回读确认，失败时重试一次。这是 deep
// sleep 前的终端操作；芯片未初始化时视为无需处理并返回成功。
esp_err_t bsp_battery_sleep(void);

// 剩余电量百分比 0..100;读失败返回 -1。
int bsp_battery_soc(void);

// 剩余电量,单位 0.01%:返回 9686 表示 96.86%;读失败返回 -1。
// CW2017 的 SOC 是两个字节,低字节为 1/256 %,这里换算成 0.01% 供日志与
// 调试观测(满充学习、CV 段爬升这类缓慢变化,整数百分比看不出来)。
int bsp_battery_soc_centi(void);

// 电池电压 mV;读失败返回 -1。
int bsp_battery_mv(void);
