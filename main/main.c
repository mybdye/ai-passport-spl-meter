// main/main.c —— 分贝计应用入口（基于 FoloToy AI Passport BSP）。
//
// 只做四件事：起外设 → 建按键输入队列 → 启动 app_spl → 把按键事件转发过去。
// 界面、采集与 DSP 在 app_spl.c / spl_meter.c / spl_dsp.c 里。
#include "app_spl.h"

#include "bsp_audio.h"
#include "bsp_button.h"
#include "bsp_display.h"
#include "bsp_i2c.h"
#include "bsp_pins.h"
#include "key_guard.h"

#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "main";

typedef struct {
    bsp_btn_t btn;
    bsp_btn_ev_t event;
} input_event_t;

static QueueHandle_t s_input_queue;
static TaskHandle_t s_input_task;
static volatile bool s_input_ready;
static key_guard_t s_key_guard;
#define KEY_GUARD_MAX_US (30LL * 1000 * 1000)

static void input_task(void *arg) {
    (void)arg;
    input_event_t ev;
    for (;;) {
        if (xQueueReceive(s_input_queue, &ev, portMAX_DELAY) == pdTRUE) {
            app_spl_key(ev.btn, ev.event);
        }
    }
}

// 按键回调跑在共享 esp_timer 任务里：只入队，不做任何重活。
static void on_key(bsp_btn_t btn, bsp_btn_ev_t ev, void *user) {
    (void)user;
    // 守卫要最先消费：release 可能早于输入任务就绪到达，丢掉它就再也没人撤防。
    if (key_guard_consume(&s_key_guard, ev == BSP_BTN_RELEASE, esp_timer_get_time())) {
        return;
    }
    if (!s_input_ready || !s_input_queue) return;
    const input_event_t e = { .btn = btn, .event = ev };
    (void)xQueueSend(s_input_queue, &e, 0);
}

void app_main(void) {
    ESP_LOGI(TAG, "FoloToy AI Passport · 声级计");

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    if (nvs_err != ESP_OK) {
        ESP_LOGW(TAG, "NVS 不可用(%s)，校准偏移不会保存", esp_err_to_name(nvs_err));
    }

    // 若是按键唤醒，那颗键在整个启动期间还按着，先吞掉它的动作。
    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_GPIO) {
        key_guard_arm(&s_key_guard, esp_timer_get_time(), KEY_GUARD_MAX_US);
        ESP_LOGI(TAG, "按键唤醒：先屏蔽按键动作，直到松手");
    }

    bsp_i2c_init();

    if (bsp_display_init() != ESP_OK || !bsp_lvgl_init()) {
        ESP_LOGE(TAG, "显示/LVGL 初始化失败，无法继续。检查 SPI 接线"
                      "(MOSI=%d SCLK=%d CS=%d DC=%d BL=%d)",
                 BSP_LCD_MOSI, BSP_LCD_SCLK, BSP_LCD_CS, BSP_LCD_DC, BSP_LCD_BL);
        return;
    }
    bsp_display_backlight(100);

    if (bsp_audio_init() != ESP_OK) {
        ESP_LOGE(TAG, "ES8311 初始化失败，声级计无法工作");
    }

    s_input_queue = xQueueCreate(8, sizeof(input_event_t));
    if (!s_input_queue || xTaskCreate(input_task, "input", 4096, NULL, 5, &s_input_task) != pdPASS) {
        ESP_LOGE(TAG, "按键事件任务创建失败");
        return;
    }
    if (bsp_button_init(on_key, NULL) != ESP_OK) {
        ESP_LOGE(TAG, "按键初始化失败：界面照常显示，但按键不可用");
    } else {
        // 按住不放时按键组件看不到"按下"，只能按物理电平同步一次守卫。
        key_guard_sync_released(&s_key_guard, bsp_button_read_mv() >= BSP_BTN_MV_RELEASED_MIN);
        s_input_ready = true;
    }

    if (app_spl_start() != ESP_OK) {
        ESP_LOGE(TAG, "声级计启动失败");
        return;
    }
    ESP_LOGI(TAG, "就绪");
}