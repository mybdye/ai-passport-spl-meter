// main/app_spl.h —— 分贝计应用入口（界面 + 采集任务 + 按键）。
#pragma once

#include "bsp_button.h"
#include "esp_err.h"

// 建界面、起采集任务。调用前需已完成 display/LVGL/audio 初始化。
esp_err_t app_spl_start(void);

// 按键事件（由 main 的输入任务转发）。
void app_spl_key(bsp_btn_t btn, bsp_btn_ev_t ev);