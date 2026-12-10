// main/app_spl.c —— "dB 计"应用：ES8311 麦克风 → 512 点 FFT → 声压级 + 1/3 倍频程频谱。
//
// 三个线程/上下文，边界很清楚：
//   audio_task   只做采集 + 计算（阻塞在 bsp_audio_read），结果进 s_meter（互斥量保护）
//   ui_timer     在 LVGL 任务里跑，100ms 取一次快照刷新界面，顺带每秒打一行串口日志
//   按键回调     由 main 的输入任务转发，只改模式/参数，不碰采集
#include "app_spl.h"

#include "bsp_audio.h"
#include "bsp_battery.h"
#include "bsp_button.h"
#include "bsp_display.h"
#include "spl_meter.h"
#include "spl_pga_cfg.h"

#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "nvs.h"
#include "nvs_flash.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "app_spl";

#define SPL_FS        32000
#define SPL_FRAME_N   SPL_FFT_N                 // 2048 → 64 ms / 4096 → 128 ms
#define SPL_FRAME_S   ((float)SPL_FRAME_N / (float)SPL_FS)
#define SPL_UI_MS     100

// --- 视觉参数 ---
// 左边留出 26 px 给 Y 轴刻度：刻度画在轴外，轴内再画会跟曲线抢位置。
#define BAR_X0        28
#define BAR_W         4
#define BAR_PITCH     4
#define BAR_TOP       118
#define BAR_BOTTOM    262
#define BAR_AREA_H    (BAR_BOTTOM - BAR_TOP)

// --- 顶部卡片几何（三列：左 PK/LEQ，中主读数，右 WEIGHT/TIME）---
#define LCD_W         240
#define CARD_W        56
#define CARD_H        38
#define CARD_PAD      4
#define CARD_Y1       26
#define CARD_Y2       (CARD_Y1 + CARD_H + 6)
#define DB_FLOOR      0.0f                      // 曲线上沿以下的下沿，覆盖满量程 0~100 dB
#define DB_CEIL       100.0f                    // 曲线上沿 = 数字满量程（cal=100）

#define C_BG      0x070B10
#define C_PANEL   0x101A24
#define C_CARD    0x121D28
#define C_EDGE    0x1E2E3A
#define C_INK     0xE9F4FF
#define C_MUTED   0x5D7488
#define C_GREEN   0x2BE07C
#define C_YELLOW  0xFFC83D
#define C_RED     0xFF4D3D
#define C_ACCENT  0x39C5FF

#define NVS_NS    "spl_meter"
// 键名带位宽：16 bit/30 dB 时代的 "cal10" 存的是 100.0，换成 24 bit/0 dB 后
// 同一个声压对应的 dBFS 低了 30 dB，旧值套上来会整整错 30 dB，所以换键重来。
#define NVS_KEY   "cal25"                       // 校准偏移，单位 0.1 dB

typedef struct {
    bool  frozen;
    bool  cal_mode;
    float cal_pending;
    int8_t   cal_held;                          // 校准态里正按住的键：+1 UP / -1 DOWN / 0
    uint16_t cal_ticks;                         // 已按住的 UI 周期数，用来做加速
    uint8_t bl_level;                           // 0..2
} ui_state_t;

static spl_meter_t     s_meter;
static spl_snapshot_t  s_snap;
static spl_snapshot_t  s_frozen;
static SemaphoreHandle_t s_lock;
static TaskHandle_t    s_task;
static volatile bool   s_stop;

static ui_state_t s_ui = { .bl_level = 0 };
// 0 dB PGA + 24 bit 的起点。旧配置是 30 dB PGA 时的 100.0，这里差的就是那 30 dB PGA。
static float s_cal_db = 134.3f;
static bool  s_bat_ok;

static lv_obj_t *s_screen;
static lv_obj_t *s_lbl_spl;
static lv_obj_t *s_lbl_unit;
static lv_obj_t *s_lbl_volt;
static lv_obj_t *s_val_pk;                      // 左侧卡片：PK
static lv_obj_t *s_val_leq;                     // 左侧卡片：LEQ
static lv_obj_t *s_val_wt;                      // 右侧卡片：计权 A/C/Z
static lv_obj_t *s_val_tc;                      // 右侧卡片：时间常数 FAST/SLOW
static lv_obj_t *s_lbl_hold;
static lv_obj_t *s_lbl_bat;
static lv_obj_t *s_lbl_fpk;
static lv_obj_t *s_peak_dot;
static lv_obj_t *s_lbl_hint;
static lv_obj_t *s_lbl_clip;
static lv_obj_t *s_curve;                       // 频谱曲线（dB vs 频率）
static lv_obj_t *s_curve_pk;                    // 峰值保持曲线
static lv_point_precise_t s_pts[SPL_BANDS];
static lv_point_precise_t s_pts_pk[SPL_BANDS];
static lv_timer_t *s_timer;
static uint32_t s_log_tick;

// ---------------------------------------------------------------- NVS 校准

static void cal_load(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    int32_t v = 0;
    if (nvs_get_i32(h, NVS_KEY, &v) == ESP_OK && v > 400 && v < 1600) {
        s_cal_db = (float)v / 10.0f;
    }
    nvs_close(h);
}

static void cal_save(float cal) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, NVS_KEY, (int32_t)lrintf(cal * 10.0f));
    nvs_commit(h);
    nvs_close(h);
}

// ---------------------------------------------------------------- 采集任务

// 串口打印很慢（115200 下 150 字符 ≈ 13 ms，会把 UI 定时器顶晚），
// 所以 UI 线程只记一个"待打印"标记，真正的 printf 交给采集线程去做。
static volatile bool s_log_pending;
static volatile uint32_t s_ui_period_us;   // 最近 10 个 tick 的平均周期
static spl_snapshot_t s_log_snap;
// 电量读数缓存在 UI 线程刷新，串口日志直接取缓存：
// I2C 两次读虽然只要 <1 ms，但落在采集线程里就有机会挤掉一帧。
static volatile int s_bat_soc = -1;
static volatile int s_bat_soc_centi = -1;
static volatile int s_bat_mv = -1;

static void log_line(const spl_snapshot_t *snap);

static void audio_task(void *arg) {
    (void)arg;
    // codec_dev 按 MONO 交付：24 bit 下每个样本占 4 字节，一次读 RCHUNK 点。
    // 分块读：避免为 4096 点帧预留大块堆（堆要留给 LVGL）。
    #define RCHUNK 1024
    int32_t *raw = malloc(RCHUNK * sizeof(int32_t));
    int32_t *mono = malloc(SPL_FRAME_N * sizeof(int32_t));
    if (!raw || !mono) {
        ESP_LOGE(TAG, "帧缓冲分配失败");
        free(raw); free(mono);
        s_task = NULL;
        vTaskDelete(NULL);
        return;
    }
    // 32 bit 帧：ES8311 的 ADC 是 24 位，在 32 位帧里把有效位放在高 24 位。
    // 直接开 24 bit 槽会把 I2S 的槽宽压到 24，和 codec 的 32 位帧长对不上，
    // 收到的是错位的字节流（实测读数会飘到 146 dB）。
    if (bsp_audio_set_format(SPL_FS, 32, 1) != ESP_OK) {
        ESP_LOGE(TAG, "麦克风格式设置失败");
        free(raw); free(mono);
        s_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "采集开始: %d Hz / 16 bit, 帧长 %d 点 (%.0f ms)",
             SPL_FS, SPL_FRAME_N, SPL_FRAME_S * 1000.0f);

    uint32_t frames = 0;
    while (!s_stop) {
        bool ok = true;
        for (int off = 0; off < SPL_FRAME_N; off += RCHUNK) {
            if (bsp_audio_read(raw, RCHUNK * sizeof(int32_t)) != ESP_OK) { ok = false; break; }
            for (int i = 0; i < RCHUNK; i++) mono[off + i] = raw[i] >> 8;   // 左对齐 24 位 → Q23
        }
        if (!ok) {
            ESP_LOGW(TAG, "读麦克风失败");
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        // 上电暖机：codec 打开、I2S 起流、麦克风偏置建立的头约 1.3 s 里有一个
        // 低频阶跃/爆音（Z 计权能到 83 dB），它会把 PK 和频谱峰值包络顶到高位，
        // 之后只能靠自动重置慢慢掉，看起来就是"曲线从上往下落、PK 一直很高"。
        // 这 10 帧只读不算，等通路稳定后清一次状态再开始统计。
        if (frames < 10) {
            if (++frames == 10) {
                if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
                    spl_meter_reset_peak(&s_meter);
                    spl_meter_reset_leq(&s_meter);
                    xSemaphoreGive(s_lock);
                }
                ESP_LOGI(TAG, "暖机 10 帧，PK/LEQ 已清零");
            }
            continue;
        }

        if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
            spl_meter_frame(&s_meter, mono, SPL_FRAME_N);
            xSemaphoreGive(s_lock);
        }
        frames++;
        if (s_log_pending) {
            s_log_pending = false;
            log_line(&s_log_snap);
        }
    }
    free(raw);
    free(mono);
    s_task = NULL;
    vTaskDelete(NULL);
}

// ---------------------------------------------------------------- 界面

static lv_color_t level_color(float db) {
    if (db >= 85.0f) return lv_color_hex(C_RED);
    if (db >= 70.0f) return lv_color_hex(C_YELLOW);
    return lv_color_hex(C_GREEN);
}

static int db_to_px(float db) {
    if (db < DB_FLOOR) db = DB_FLOOR;
    if (db > DB_CEIL) db = DB_CEIL;
    return (int)((db - DB_FLOOR) / (DB_CEIL - DB_FLOOR) * (float)(BAR_AREA_H - 3)) + 3;
}

// LVGL 这份配置没开 LV_USE_FLOAT，lv_label 的 %f 会退化成字面量 "f"，
// 所以界面上的数字一律先自己定标成 "53.4" 这样的字符串再交给它。
static void fmt_db1(char *out, size_t n, float v) {
    const int t = (int)lrintf(v * 10.0f);
    const int a = (t < 0) ? -t : t;
    snprintf(out, n, "%s%d.%d", (t < 0) ? "-" : "", a / 10, a % 10);
}

static void fmt_hz_short(char *out, size_t n, float hz);

// 峰值标注用的紧凑频率：500 / 1.26k
static void fmt_hz_short(char *out, size_t n, float hz) {
    if (hz < 1000.0f) {
        snprintf(out, n, "%d Hz", (int)lrintf(hz));
    } else {
        const int c = (int)lrintf(hz / 10.0f);
        snprintf(out, n, "%d.%02dk", c / 100, c % 100);
    }
}

// 频率：小于 1 kHz 用 Hz，以上用 kHz（两位小数），都没有则显示 ---
static void fmt_hz(char *out, size_t n, float hz) {
    if (hz < 20.0f) {
        snprintf(out, n, "---");
        return;
    }
    if (hz < 1000.0f) {
        snprintf(out, n, "%d Hz", (int)lrintf(hz));
    } else {
        const int c = (int)lrintf(hz / 10.0f);      // 单位 0.01 kHz
        snprintf(out, n, "%d.%02d kHz", c / 100, c % 100);
    }
}

static lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font, uint32_t color);

static lv_obj_t *make_label_soft(lv_obj_t *parent, const lv_font_t *font, uint32_t color) {
    lv_obj_t *l = make_label(parent, font, color);
    lv_obj_set_style_text_opa(l, LV_OPA_60, 0);
    return l;
}

static lv_obj_t *make_label(lv_obj_t *parent, const lv_font_t *font, uint32_t color) {
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    return l;
}

// 主读数：数值与单位分两行、各自水平居中；校准态把 dB 让出来（100.0 单独一行放得下）。
static void place_reading(void) {
    if (!s_lbl_unit) return;
    if (s_ui.cal_mode) lv_obj_add_flag(s_lbl_unit, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_clear_flag(s_lbl_unit, LV_OBJ_FLAG_HIDDEN);
}

// 固定层自绘：7 根横向 dB 网格 + 9 根竖向倍频程网格 + 3 个 dB 标注。
// 全在面板坐标系里直接画，不建子对象。
static uint32_t   s_plot_npts = SPL_BANDS;
static lv_color_t s_curve_color;
static lv_obj_t  *s_plot_panel;
static lv_obj_t  *s_cal_cover;
static bool       s_plot_blank;        // 校准态：曲线整块不画，只留网格
static bool       s_have_data;         // 是否已有有效频谱（开机头几帧全是无效值）

static void grid_draw_cb(lv_event_t *e) {
    lv_layer_t *layer = lv_event_get_layer(e);

    lv_draw_rect_dsc_t rd;
    lv_draw_rect_dsc_init(&rd);
    rd.bg_opa = LV_OPA_COVER;
    rd.radius = 0;
    rd.border_width = 0;

    // 校准态：先把整块底板刷成底色，再画网格。只靠 invalidate 清不掉旧曲线
    // （实测 flush 侧不会重绘这块区域），这里直接覆盖最稳。
    if (s_plot_blank) {
        lv_draw_rect_dsc_t bg;
        lv_draw_rect_dsc_init(&bg);
        bg.bg_opa = LV_OPA_COVER;
        bg.bg_color = lv_color_hex(C_PANEL);
        const lv_area_t full = { 4, BAR_TOP - 6, 235, BAR_BOTTOM + 6 };
        lv_draw_rect(layer, &bg, &full);
    }

    const int32_t gx0 = BAR_X0;
    const int32_t gx1 = BAR_X0 + BAR_PITCH * (SPL_BANDS - 1) + BAR_W - 1;

    for (int g = 0; g <= 10; g++) {
        const float db = 10.0f * (float)g;
        const bool major = ((int)db % 20) == 0;
        rd.bg_color = lv_color_hex(major ? 0x24384A : 0x182630);
        const int32_t y = BAR_BOTTOM - db_to_px(db);
        const lv_area_t a = { gx0, y, gx1, y };
        lv_draw_rect(layer, &rd, &a);
    }

    for (int b = 2; b < SPL_BANDS; b += 6) {
        const bool major = (b == 2 || b == 14 || b == 26 || b == 38 || b == 50);
        rd.bg_color = lv_color_hex(major ? 0x1F3242 : 0x16232E);
        const int32_t x = BAR_X0 + b * BAR_PITCH + BAR_W / 2;
        const lv_area_t a = { x, BAR_TOP, x, BAR_BOTTOM };
        lv_draw_rect(layer, &rd, &a);
    }

    // 曲线也画在这里：同一个对象、同一次绘制，才能按"变化的列"局部失效
    lv_draw_line_dsc_t lnd;
    // 没有有效数据就别画：全 -140 会被夹到 0 dB，画出来是一条贴着底边的假平线
    const int npts = (s_plot_blank || !s_have_data)
                         ? 1 : (s_plot_npts > 1 ? s_plot_npts : SPL_BANDS);

    lv_draw_line_dsc_init(&lnd);
    lnd.width = 1;
    lnd.round_start = true;
    lnd.round_end = true;
    lnd.color = lv_color_hex(C_MUTED);
    lnd.opa = s_ui.frozen ? LV_OPA_30 : LV_OPA_50;
    for (int b = 0; b + 1 < npts; b++) {
        lnd.p1 = s_pts_pk[b];
        lnd.p2 = s_pts_pk[b + 1];
        lv_draw_line(layer, &lnd);
    }

    lv_draw_line_dsc_init(&lnd);
    lnd.width = 2;
    lnd.round_start = true;
    lnd.round_end = true;
    lnd.color = s_curve_color;
    for (int b = 0; b + 1 < npts; b++) {
        lnd.p1 = s_pts[b];
        lnd.p2 = s_pts[b + 1];
        lv_draw_line(layer, &lnd);
    }

    lv_draw_label_dsc_t ld;
    lv_draw_label_dsc_init(&ld);
    ld.font = &lv_font_montserrat_10;      // 10 号才放得下三位数的 100
    ld.color = lv_color_hex(0x2C4557);
    static const int k_db_labels[] = { 100, 80, 60, 40, 20, 0 };
    for (size_t i = 0; i < sizeof(k_db_labels) / sizeof(k_db_labels[0]); i++) {
        char buf[4];
        snprintf(buf, sizeof(buf), "%d", k_db_labels[i]);
        ld.text = buf;               // lv_draw_label 只认 dsc.text，忘了填就什么都不画
        // 标号画在坐标轴【左侧】并纵向对齐到对应的那根网格线：
        // 以前放在轴内、且顶对齐，肉眼分不清它属于哪一条线。
        int32_t ly = BAR_BOTTOM - db_to_px((float)k_db_labels[i]);
        if (ly < BAR_TOP + 6) ly = BAR_TOP + 6;          // 100 与 0 贴在上下边缘，
        if (ly > BAR_BOTTOM - 6) ly = BAR_BOTTOM - 6;    // 往内夹一点免得被裁
        const lv_area_t a = { BAR_X0 - 22, ly - 6, BAR_X0 - 2, ly + 6 };
        lv_draw_label(layer, &ld, &a);
    }
}

static void ui_build(void) {
    s_screen = lv_obj_create(NULL);
    lv_obj_remove_style_all(s_screen);
    lv_obj_set_style_bg_color(s_screen, lv_color_hex(C_BG), 0);
    lv_obj_set_style_bg_opa(s_screen, LV_OPA_COVER, 0);

    // 顶栏只放"是什么"和电量；状态徽标跟在标题后面
    lv_obj_t *title = make_label_soft(s_screen, &lv_font_montserrat_14, C_INK);
    lv_label_set_text(title, "SPL");
    lv_obj_set_pos(title, 8, 6);

    s_lbl_hold = make_label(s_screen, &lv_font_montserrat_14, C_YELLOW);
    lv_label_set_text(s_lbl_hold, "HOLD");
    lv_obj_set_pos(s_lbl_hold, 40, 6);
    lv_obj_add_flag(s_lbl_hold, LV_OBJ_FLAG_HIDDEN);

    s_lbl_clip = make_label(s_screen, &lv_font_montserrat_14, C_RED);
    lv_label_set_text(s_lbl_clip, "CLIP");
    lv_obj_set_pos(s_lbl_clip, 88, 6);
    lv_obj_add_flag(s_lbl_clip, LV_OBJ_FLAG_HIDDEN);

    // 右上角:电压(暗) + 电量两位小数(亮)。两段各自对齐,电量贴右边、电压挂它左侧,
    // 字号 14。最坏情况 HOLD(40..83) + CLIP(88..120) + "100.00%"(176..232) +
    // "4.14V"(131..168),右侧块最左 131 与 CLIP 右缘 120 之间仍留 11 px。
    s_lbl_bat = make_label(s_screen, &lv_font_montserrat_14, C_INK);
    lv_label_set_text(s_lbl_bat, "--%");
    lv_obj_align(s_lbl_bat, LV_ALIGN_TOP_RIGHT, -8, 6);

    s_lbl_volt = make_label(s_screen, &lv_font_montserrat_14, C_MUTED);
    lv_label_set_text(s_lbl_volt, "--.--V");
    lv_obj_align_to(s_lbl_volt, s_lbl_bat, LV_ALIGN_OUT_LEFT_MID, -8, 0);

    // 五张卡：左列 PK/LEQ，中间一张横跨两行放主读数，右列 WEIGHT/TIME。
    // 三条列宽 52 + 中央 116 + 两条 6px 缝 = 232，左右各留 4px 边距。
    static const struct { int x, y, w, h; uint32_t edge; } k_cards[5] = {
        {   4, CARD_Y1, CARD_W, CARD_H, C_EDGE   },   // PK
        {   4, CARD_Y2, CARD_W, CARD_H, C_EDGE   },   // LEQ
        {  66, CARD_Y1, 108,     82,    C_EDGE   },   // 主读数（跨两行）
        { 180, CARD_Y1, CARD_W, CARD_H, C_EDGE   },   // 计权（与其余卡片同一套中性描边）
        { 180, CARD_Y2, CARD_W, CARD_H, C_EDGE   },   // 时间常数
    };
    lv_obj_t *cards[5];
    for (int k = 0; k < 5; k++) {
        lv_obj_t *c = lv_obj_create(s_screen);
        lv_obj_remove_style_all(c);
        lv_obj_set_pos(c, k_cards[k].x, k_cards[k].y);
        lv_obj_set_size(c, k_cards[k].w, k_cards[k].h);
        lv_obj_set_style_bg_color(c, lv_color_hex(C_CARD), 0);
        lv_obj_set_style_bg_opa(c, LV_OPA_COVER, 0);
        lv_obj_set_style_radius(c, 4, 0);
        lv_obj_set_style_border_width(c, 1, 0);
        lv_obj_set_style_border_color(c, lv_color_hex(k_cards[k].edge), 0);
        lv_obj_clear_flag(c, LV_OBJ_FLAG_SCROLLABLE);
        cards[k] = c;
    }

    // 主读数进中卡：数值 38 一行、单位 14 另起一行，两者都在卡内水平居中，
// 两行墨迹（29 + 4 间隙 + 11）整体在卡里垂直居中。
    s_lbl_spl = make_label(cards[2], &lv_font_montserrat_38, C_INK);
    lv_label_set_text(s_lbl_spl, "--.-");
    lv_obj_align(s_lbl_spl, LV_ALIGN_TOP_MID, 0, 13);

    s_lbl_unit = make_label(cards[2], &lv_font_montserrat_14, C_MUTED);
    lv_label_set_text(s_lbl_unit, "dB");
    lv_obj_align(s_lbl_unit, LV_ALIGN_TOP_MID, 0, 49);
    place_reading();

    static const char *k_tags[5] = { "PK", "LEQ", NULL, "WEIGHT", "TIME" };
    for (int k = 0; k < 5; k++) {
        if (!k_tags[k]) continue;               // 中卡不放标签，只放读数
        // 标签 8px 暗灰、数值 16px 亮白，两者都水平居中，形成明确的上下层级
        lv_obj_t *tag = make_label_soft(cards[k], &lv_font_montserrat_8, C_INK);
        lv_label_set_text(tag, k_tags[k]);
        lv_obj_set_width(tag, CARD_W - CARD_PAD * 2);
        lv_obj_set_style_text_align(tag, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_opa(tag, LV_OPA_50, 0);
        lv_obj_set_pos(tag, CARD_PAD, CARD_PAD);
    }

    s_val_pk = make_label(cards[0], &lv_font_montserrat_16, C_INK);
    lv_label_set_text(s_val_pk, "--.-");
    lv_obj_align(s_val_pk, LV_ALIGN_BOTTOM_MID, 0, -CARD_PAD);

    s_val_leq = make_label(cards[1], &lv_font_montserrat_16, C_INK);
    lv_label_set_text(s_val_leq, "--.-");
    lv_obj_align(s_val_leq, LV_ALIGN_BOTTOM_MID, 0, -CARD_PAD);

    s_val_wt = make_label(cards[3], &lv_font_montserrat_16, C_INK);
    lv_label_set_text(s_val_wt, "A");
    lv_obj_align(s_val_wt, LV_ALIGN_BOTTOM_MID, 0, -CARD_PAD);

    s_val_tc = make_label(cards[4], &lv_font_montserrat_16, C_INK);
    lv_label_set_text(s_val_tc, "FAST");
    lv_obj_align(s_val_tc, LV_ALIGN_BOTTOM_MID, 0, -CARD_PAD);

    // 峰值频率（fpk）直接标在曲线最高点上，跟着曲线走
    s_peak_dot = lv_obj_create(s_screen);
    lv_obj_remove_style_all(s_peak_dot);
    lv_obj_set_size(s_peak_dot, 5, 5);
    lv_obj_set_style_bg_color(s_peak_dot, lv_color_hex(C_INK), 0);
    lv_obj_set_style_bg_opa(s_peak_dot, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_peak_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_clear_flag(s_peak_dot, LV_OBJ_FLAG_SCROLLABLE);

    s_lbl_fpk = make_label(s_screen, &lv_font_montserrat_14, C_INK);
    lv_label_set_text(s_lbl_fpk, "---");
    lv_obj_set_style_bg_color(s_lbl_fpk, lv_color_hex(C_PANEL), 0);
    lv_obj_set_style_bg_opa(s_lbl_fpk, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(s_lbl_fpk, 3, 0);
    lv_obj_set_style_pad_hor(s_lbl_fpk, 3, 0);
    lv_obj_set_style_pad_ver(s_lbl_fpk, 1, 0);

    // 频谱底板
    lv_obj_t *panel = lv_obj_create(s_screen);
    lv_obj_remove_style_all(panel);
    lv_obj_set_pos(panel, 4, BAR_TOP - 6);
    lv_obj_set_size(panel, LCD_W - 8, BAR_AREA_H + 12);
    lv_obj_set_style_bg_color(panel, lv_color_hex(C_PANEL), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(panel, 4, 0);
    lv_obj_clear_flag(panel, LV_OBJ_FLAG_SCROLLABLE);

    // 网格与 dB 标注不再用 16 个独立对象，而是在面板的 DRAW_MAIN 里一次画完：
    // 曲线一失效，这片区域里的每个对象都要重新走一遍样式解析 + 绘制，
    // 把固定层压成一次自绘能把这条开销从 20 个对象降到 1 个。
    // 校准态用它整块盖住频谱区：新显形的对象 LVGL 一定会重绘那块区域，
    // 只靠 invalidate 清不掉历史残留（实测）。
    s_cal_cover = lv_obj_create(s_screen);
    lv_obj_remove_style_all(s_cal_cover);
    lv_obj_set_pos(s_cal_cover, 4, BAR_TOP - 6);
    lv_obj_set_size(s_cal_cover, LCD_W - 8, BAR_AREA_H + 12);
    lv_obj_set_style_bg_color(s_cal_cover, lv_color_hex(C_BG), 0);
    lv_obj_set_style_bg_opa(s_cal_cover, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s_cal_cover, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_cal_cover, LV_OBJ_FLAG_HIDDEN);

    s_plot_panel = panel;
    s_curve_color = lv_color_hex(C_GREEN);
    lv_obj_add_event_cb(panel, grid_draw_cb, LV_EVENT_DRAW_MAIN, NULL);

    // 频谱曲线：横轴按 1/3 倍频程索引（已经是对数刻度），纵轴 dB
    for (int b = 0; b < SPL_BANDS; b++) {
        const int x = BAR_X0 + b * BAR_PITCH + BAR_W / 2;
        s_pts[b].x = (lv_value_precise_t)x;
        s_pts[b].y = (lv_value_precise_t)BAR_BOTTOM;
        s_pts_pk[b].x = (lv_value_precise_t)x;
        s_pts_pk[b].y = (lv_value_precise_t)BAR_BOTTOM;
    }

    // 曲线不再用 lv_line 对象（它只能整条失效），改由面板自绘 + 局部失效
    lv_obj_move_foreground(s_lbl_fpk);
    lv_obj_move_foreground(s_peak_dot);

    // 横轴刻度（在曲线下方，不在曲线的失效区里，保持独立对象）
    static const struct { const char *t; int band; } k_ticks[] = {
        { "63", 2 }, { "250", 14 }, { "1k", 26 }, { "4k", 38 }, { "16k", 50 },
    };
    for (size_t i = 0; i < sizeof(k_ticks) / sizeof(k_ticks[0]); i++) {
        lv_obj_t *l = make_label(s_screen, &lv_font_montserrat_14, C_MUTED);
        lv_label_set_text(l, k_ticks[i].t);
        // 固定 30px 宽的居中盒，宽度不依赖文本长度，最右的 16k 不会顶到屏幕边
        const int cx = BAR_X0 + k_ticks[i].band * BAR_PITCH + BAR_W / 2;
        lv_obj_set_width(l, 30);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
        // 左移 8px 后最右的 16k 会越过 240 边界，最后一道刻度改成贴右边
        int lx = cx - 15;
        if (lx + 30 > 238) lx = 238 - 30;
        if (lx < 0) lx = 0;
        lv_obj_set_pos(l, lx, BAR_BOTTOM + 8);
    }

    s_lbl_hint = make_label(s_screen, &lv_font_montserrat_14, C_MUTED);
    lv_label_set_text(s_lbl_hint, "UP:A/C  DN:F/S  OK:HOLD");
    lv_obj_align(s_lbl_hint, LV_ALIGN_BOTTOM_MID, 0, -8);

    lv_screen_load(s_screen);
}

// 只在"看得见的变化"发生时才碰控件：LVGL 的 set_text / set_points 都不做等值判断，
// 无条件调用等于每帧重绘整屏（实测会把 100 ms 的节拍拖到 166 ms）。
#define REDRAW_DB   0.5f        // 曲线：相邻两段最大变化超过它才重画（144 px 上约 1 px）
#define REDRAW_FPK  0.02f       // 峰频：相对变化超过 2% 才重算标号文字

static int      s_prev_spl10 = INT32_MIN, s_prev_leq10 = INT32_MIN, s_prev_pk10 = INT32_MIN;
static int      s_prev_spl_len = -1;
static int      s_prev_wt = -1, s_prev_tc = -1, s_prev_flags = -1, s_prev_lvl = -1;
static float    s_prev_band[SPL_BANDS], s_prev_band_pk[SPL_BANDS];
static uint32_t s_prev_npts;
static float    s_prev_fpk_hz;
static int      s_prev_fpk_px = -1, s_prev_fpk_py = -1;
static int      s_prev_dash = -1;      // 校准态：四个读数卡是否已置成 "--"

// 校准值的步进。0.5 dB 一步时从 100 走到 62 要按 76 下，所以按住会自己走：
// 前 0.6 s 不动（等长按判定先过），之后 0.5 dB/100 ms，越过 3 s 提到 2 dB/100 ms。
static void cal_step(float delta) {
    s_ui.cal_pending += delta;
    if (s_ui.cal_pending < 40.0f) s_ui.cal_pending = 40.0f;
    if (s_ui.cal_pending > 160.0f) s_ui.cal_pending = 160.0f;
}

static void ui_render_snapshot(const spl_snapshot_t *snap) {
    char a[12];
    const float spl_v = s_ui.cal_mode ? s_ui.cal_pending : snap->spl;
    const int spl10 = (int)lrintf(spl_v * 10.0f);
    const int leq10 = (int)lrintf(snap->leq * 10.0f);
    const int pk10  = (int)lrintf(snap->peak * 10.0f);
    const int wt    = (int)s_meter.weight;
    const int tc    = (int)s_meter.tc;
    const int flags = (s_ui.frozen ? 1 : 0) | (s_ui.cal_mode ? 2 : 0) | (snap->clipped ? 4 : 0);
    const bool mode_chg = (wt != s_prev_wt) || (tc != s_prev_tc) || (flags != s_prev_flags);
    const bool cal = s_ui.cal_mode;

    // 校准态只认"主读数 = 偏移值"这一个信息，PK/LEQ/计权/时间常数/峰频都不可用，
    // 一律压成 "--"（留着旧数字反而会被当成读数）。退出时把比较缓存清掉，
    // 下一帧才会把真实值重新写回去。
    if (cal != (s_prev_dash == 1)) {
        if (cal) {
            lv_label_set_text(s_val_pk, "--");
            lv_label_set_text(s_val_leq, "--");
            lv_label_set_text(s_val_wt, "--");
            lv_label_set_text(s_val_tc, "--");
            lv_obj_add_flag(s_lbl_fpk, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_peak_dot, LV_OBJ_FLAG_HIDDEN);
            // 曲线在校准态没有意义，一并归零（贴在 0 dB 那条线上），
            // 但坐标轴和网格照旧，看得出是"归零"而不是界面坏了。
            const lv_value_precise_t zero = (lv_value_precise_t)(BAR_BOTTOM - db_to_px(0.0f));
            for (int b = 0; b < SPL_BANDS; b++) { s_pts[b].y = zero; s_pts_pk[b].y = zero; }
            s_plot_npts = SPL_BANDS;
            s_prev_npts = SPL_BANDS;
            if (s_plot_panel) lv_obj_invalidate(s_plot_panel);
            s_prev_dash = 1;
        } else {
            s_prev_dash = 0;
        }
        s_prev_pk10 = INT32_MIN; s_prev_leq10 = INT32_MIN;
        s_prev_wt = -1; s_prev_tc = -1;
        s_prev_fpk_hz = 0.0f; s_prev_fpk_px = -1; s_prev_fpk_py = -1;
    }

    // 主读数：0.1 dB 一格，值没变就不动
    if (mode_chg || spl10 != s_prev_spl10) {
        fmt_db1(a, sizeof(a), spl_v);
        lv_label_set_text(s_lbl_spl, a);
        const int len = (int)strlen(a);
        if (mode_chg || len != s_prev_spl_len) { place_reading(); s_prev_spl_len = len; }
        s_prev_spl10 = spl10;
    }
    if (!cal && leq10 != s_prev_leq10) {
        fmt_db1(a, sizeof(a), snap->leq);
        lv_label_set_text(s_val_leq, a);
        s_prev_leq10 = leq10;
    }
    if (!cal && pk10 != s_prev_pk10) {
        if (snap->peak <= SPL_DB_NONE + 1.0f) snprintf(a, sizeof(a), "--");
        else fmt_db1(a, sizeof(a), snap->peak);
        lv_label_set_text(s_val_pk, a);
        s_prev_pk10 = pk10;
    }

    // 颜色、HOLD/CLIP 角标、A/C 与 Fast/Slow 只在模式真的换了才碰
    if (mode_chg) {
        lv_obj_set_style_text_color(s_lbl_spl,
            s_ui.cal_mode ? lv_color_hex(C_YELLOW) :
            s_ui.frozen  ? lv_color_hex(C_MUTED)  : lv_color_hex(C_INK), 0);
        lv_obj_set_style_text_color(s_lbl_unit,
            s_ui.cal_mode ? lv_color_hex(C_YELLOW) : lv_color_hex(C_MUTED), 0);
        if (s_ui.frozen) lv_obj_clear_flag(s_lbl_hold, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_lbl_hold, LV_OBJ_FLAG_HIDDEN);
        if (snap->clipped) lv_obj_clear_flag(s_lbl_clip, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_lbl_clip, LV_OBJ_FLAG_HIDDEN);
        if (!cal && wt != s_prev_wt) {
            lv_label_set_text(s_val_wt,
                              (s_meter.weight == SPL_WEIGHT_A) ? "A" :
                              (s_meter.weight == SPL_WEIGHT_C) ? "C" : "Z");
            s_prev_wt = wt;
        }
        if (!cal && tc != s_prev_tc) {
            lv_label_set_text(s_val_tc, (s_meter.tc == SPL_TC_FAST) ? "FAST" : "SLOW");
            s_prev_tc = tc;
        }
        s_prev_flags = flags;
    }

    if (cal) return;        // 校准态：曲线已归零，不再跟实时数据

    // 校准态只调偏移值，谱线留着就是"冻结的旧读数"，会被误当成当前值：
    // 整块清空（面板重画一次，只留网格与刻度）。
    if (cal) {
        if (!s_plot_blank) {
            s_plot_blank = true;
            if (s_cal_cover) lv_obj_clear_flag(s_cal_cover, LV_OBJ_FLAG_HIDDEN);
            for (int b = 0; b < SPL_BANDS; b++) {
                s_pts[b].y = -40;
                s_pts_pk[b].y = -40;
            }
            lv_obj_invalidate(lv_screen_active());
        }
        return;
    }
    if (s_plot_blank) {
        s_plot_blank = false;
        s_curve_color = lv_color_hex(C_GREEN);
        if (s_cal_cover) lv_obj_add_flag(s_cal_cover, LV_OBJ_FLAG_HIDDEN);
        lv_obj_invalidate(lv_screen_active());
    }

    // 频谱曲线：先算好所有点，再按"最大变化"决定要不要重新下点
    float mx = DB_FLOOR, dmax = 0.0f, dmax_pk = 0.0f;
    for (int b = 0; b < SPL_BANDS; b++) {
        const int y = BAR_BOTTOM - db_to_px(snap->band_db[b]);
        const int yp = BAR_BOTTOM - db_to_px(snap->band_peak_db[b]);
        s_pts[b].y = (lv_value_precise_t)y;
        s_pts_pk[b].y = (lv_value_precise_t)yp;
        if (snap->band_db[b] > mx) mx = snap->band_db[b];
        if (snap->band_db[b] > SPL_DB_NONE + 1.0f) s_have_data = true;
        if (mode_chg) {
            s_prev_band[b] = snap->band_db[b];
            s_prev_band_pk[b] = snap->band_peak_db[b];
        } else {
            const float d = fabsf(snap->band_db[b] - s_prev_band[b]);
            const float dp = fabsf(snap->band_peak_db[b] - s_prev_band_pk[b]);
            if (d > dmax) dmax = d;
            if (dp > dmax_pk) dmax_pk = dp;
        }
    }
    // 超出奈奎斯特的频段没有有效数据，曲线就画到最后一个有效段为止，
    // 免得尾巴上掉出一截"假悬崖"
    uint32_t npts = SPL_BANDS;
    while (npts > 2 && snap->band_db[npts - 1] <= SPL_DB_NONE + 1.0f) npts--;

    // 只有"变了的列"才失效：整块 232x156 重画一次要 72 KB / 7 ms，
    // 稳态下通常只有几列在动，失效面积能小一个数量级。
    int chg_lo = -1, chg_hi = -1;
    for (int b = 0; b < SPL_BANDS; b++) {
        const bool moved = (fabsf(snap->band_db[b] - s_prev_band[b]) >= REDRAW_DB) ||
                           (fabsf(snap->band_peak_db[b] - s_prev_band_pk[b]) >= REDRAW_DB);
        if (moved) {
            if (chg_lo < 0) chg_lo = b;
            chg_hi = b;
        }
    }
    const int lvl = (mx >= 85.0f) ? 2 : (mx >= 70.0f) ? 1 : 0;
    const bool lvl_chg = (lvl != s_prev_lvl);
    if (lvl_chg) {
        s_curve_color = level_color(mx);
        s_prev_lvl = lvl;
    }

    static bool s_prev_have;
    if (s_have_data != s_prev_have) {
        s_prev_have = s_have_data;
        lv_obj_invalidate(s_plot_panel);        // 清掉"全无效"那帧留下的 0 dB 平线
    }
    s_plot_npts = npts;
    if (mode_chg || npts != s_prev_npts || lvl_chg) {
        s_prev_npts = npts;
        for (int b = 0; b < SPL_BANDS; b++) {
            s_prev_band[b] = snap->band_db[b];
            s_prev_band_pk[b] = snap->band_peak_db[b];
        }
        lv_obj_invalidate(s_plot_panel);            // 整块重画（曲线颜色/长度变了）
    } else if (chg_lo >= 0) {
        lv_area_t a;
        a.x1 = BAR_X0 + chg_lo * BAR_PITCH - 3;
        a.x2 = BAR_X0 + chg_hi * BAR_PITCH + BAR_W + 3;
        a.y1 = BAR_TOP - 3;
        a.y2 = BAR_BOTTOM + 3;
        for (int b = 0; b < SPL_BANDS; b++) {
            s_prev_band[b] = snap->band_db[b];
            s_prev_band_pk[b] = snap->band_peak_db[b];
        }
        lv_obj_invalidate_area(s_plot_panel, &a);
    }

    // 峰值标注：频率 -> 对数横坐标 -> 曲线上的点
    if (!cal && snap->peak_hz > 25.0f) {
        float idx = 6.0f * log2f(snap->peak_hz / 50.0f);   // 每倍频程 6 段
        if (idx < 0.0f) idx = 0.0f;
        if (idx > (float)(SPL_BANDS - 1)) idx = (float)(SPL_BANDS - 1);
        const int bi = (int)lrintf(idx);
        const int px = BAR_X0 + (int)lrintf(idx * (float)BAR_PITCH) + BAR_W / 2;
        const int py = (int)s_pts[bi].y;

        char fpk[24];
        fmt_hz_short(fpk, sizeof(fpk), snap->peak_hz);
        const bool hz_chg = (s_prev_fpk_hz <= 0.0f) ||
                            (fabsf(snap->peak_hz - s_prev_fpk_hz) > s_prev_fpk_hz * REDRAW_FPK);
        if (mode_chg || hz_chg || px != s_prev_fpk_px || py != s_prev_fpk_py) {
            lv_label_set_text(s_lbl_fpk, fpk);
            int lw = 7 * (int)strlen(fpk) + 8;
            int lx = px - lw / 2;
            if (lx < 16) lx = 16;
            if (lx > 240 - lw - 18) lx = 240 - lw - 18;
            int ly = py - 19;
            if (ly < BAR_TOP - 2) ly = BAR_TOP - 2;
            lv_obj_set_pos(s_lbl_fpk, lx, ly);
            lv_obj_set_pos(s_peak_dot, px - 2, py - 2);
            lv_obj_clear_flag(s_lbl_fpk, LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(s_peak_dot, LV_OBJ_FLAG_HIDDEN);
            s_prev_fpk_hz = snap->peak_hz;
            s_prev_fpk_px = px;
            s_prev_fpk_py = py;
        }
    } else if (!cal && s_prev_fpk_px >= 0) {
        lv_obj_add_flag(s_lbl_fpk, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_peak_dot, LV_OBJ_FLAG_HIDDEN);
        s_prev_fpk_hz = 0.0f;
        s_prev_fpk_px = -1;
        s_prev_fpk_py = -1;
    }
}

static void log_line(const spl_snapshot_t *snap) {
    // 串口是这台设备的"仪表盘"：每秒一行汇总，每 5 秒补一行逐段数值，
    // 这样不接屏幕也能确认频谱是不是真的跟着声音在动。
    static uint32_t n;
    char bars[SPL_BANDS + 1];
    int top = 0;
    for (int b = 0; b < SPL_BANDS; b++) {
        const float v = snap->band_db[b];
        bars[b] = (v >= 95) ? '#' : (v >= 85) ? '=' : (v >= 75) ? '+' :
                  (v >= 65) ? '-' : (v >= 55) ? '.' : ' ';
        if (v > snap->band_db[top]) top = b;
    }
    bars[SPL_BANDS] = 0;
    ESP_LOGI(TAG, "bat=%d.%02d%%/%dmV tick=%.1fms SPL=%.1f Z=%.1f PK=%.1f LEQ=%.1f fpk=%.0f w=%s tc=%s lf=%.1f%s top=%uHz/%.0f [%s]",
             (s_bat_soc_centi < 0) ? -1 : (int)s_bat_soc_centi / 100,
             (s_bat_soc_centi < 0) ? 0 : (int)s_bat_soc_centi % 100, (int)s_bat_mv,
             s_ui_period_us / 1000.0,
             (double)snap->spl, (double)snap->spl_z, (double)snap->peak,
             (double)snap->leq, (double)snap->peak_hz,
             (s_meter.weight == SPL_WEIGHT_A) ? "A" :
             (s_meter.weight == SPL_WEIGHT_C) ? "C" : "Z",
             (s_meter.tc == SPL_TC_FAST) ? "FAST" : "SLOW",
             (double)snap->lf_db,
             s_ui.frozen ? " HOLD" : "",
             (unsigned)s_meter.dsp.band_center_hz[top], (double)snap->band_db[top], bars);

    if (++n % 5 == 0) {
        char nums[SPL_BANDS * 5];
        int off = 0;
        for (int b = 0; b < SPL_BANDS; b++) {
            off += snprintf(nums + off, sizeof(nums) - off, "%d ", (int)lrintf(snap->band_db[b]));
        }
        ESP_LOGI(TAG, "bands(50..16k): %s", nums);
    }
}

static void ui_update_battery(void) {
    static int s_prev_centi = -2;
    static int s_prev_mv = -2;
    const int centi = s_bat_ok ? bsp_battery_soc_centi() : -1;
    const int soc   = (centi < 0) ? -1 : centi / 100;
    const int mv    = s_bat_ok ? bsp_battery_mv() : -1;
    s_bat_soc = soc;
    s_bat_soc_centi = centi;
    s_bat_mv = mv;
    if (centi == s_prev_centi && mv == s_prev_mv) return;
    s_prev_centi = centi;
    s_prev_mv = mv;

    char buf[16];
    if (centi < 0) {
        lv_label_set_text(s_lbl_bat, "--%");
        lv_obj_set_style_text_color(s_lbl_bat, lv_color_hex(C_MUTED), 0);
    } else {
        snprintf(buf, sizeof(buf), "%d.%02d%%", centi / 100, centi % 100);
        lv_label_set_text(s_lbl_bat, buf);
        lv_obj_set_style_text_color(s_lbl_bat,
            lv_color_hex(soc <= 15 ? C_RED : (soc <= 35 ? C_YELLOW : C_INK)), 0);
    }
    if (mv > 0) snprintf(buf, sizeof(buf), "%d.%02dV", mv / 1000, (mv % 1000) / 10);
    else        snprintf(buf, sizeof(buf), "--.--V");
    lv_label_set_text(s_lbl_volt, buf);

    // 电量贴右边,电压按电量实际宽度挂在它左侧:两位小数的位数变化也不会压到 HOLD
    lv_obj_align(s_lbl_bat, LV_ALIGN_TOP_RIGHT, -8, 6);
    lv_obj_align_to(s_lbl_volt, s_lbl_bat, LV_ALIGN_OUT_LEFT_MID, -8, 0);
}

static void ui_timer_cb(lv_timer_t *t) {
    (void)t;
    {
        // 记录 UI 定时器的真实周期，串口日志里带出来（正常应 ≈ SPL_UI_MS）
        static int64_t last_us, acc_us;
        static uint32_t n;
        const int64_t now_us = esp_timer_get_time();
        if (last_us && n) acc_us += now_us - last_us;
        last_us = now_us;
        if (++n >= 10) {
            if (n > 1) s_ui_period_us = (uint32_t)(acc_us / (n - 1));
            n = 0; acc_us = 0;
        }
    }
    spl_snapshot_t copy;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) != pdTRUE) return;
    if (s_ui.frozen) {
        copy = s_frozen;
    } else {
        spl_meter_snapshot(&s_meter, &s_snap);
        copy = s_snap;
    }
    xSemaphoreGive(s_lock);

    // 校准态按住加速：0.6 s 后才开始走，按住越久步子越大
    if (s_ui.cal_mode && s_ui.cal_held && ++s_ui.cal_ticks > 6) {
        cal_step((s_ui.cal_ticks > 30) ? (s_ui.cal_held > 0 ? 2.0f : -2.0f)
                                       : (s_ui.cal_held > 0 ? 0.5f : -0.5f));
    }

    ui_render_snapshot(&copy);

    // 只有主机在听时才发状态行：拔线后控制台没有消费者，写 USB Serial/JTAG
    // 会把 UI 任务堵在 FIFO 上（拔线采样停摆就是它），这里直接不发。
    if (++s_log_tick % (1000 / SPL_UI_MS) == 0 && usb_serial_jtag_is_connected()) {
        memcpy(&s_log_snap, &copy, sizeof(copy));
        s_log_pending = true;
    }
    if (s_log_tick % (5000 / SPL_UI_MS) == 1) {
        ui_update_battery();
    }
}

// ---------------------------------------------------------------- 对外接口






esp_err_t app_spl_start(void) {
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return ESP_ERR_NO_MEM;

    cal_load();
    s_bat_ok = (bsp_battery_init() == ESP_OK);
    if (!s_bat_ok) ESP_LOGW(TAG, "CW2017 无应答，电量显示为 --%%");
    spl_meter_init(&s_meter, SPL_FS, SPL_FRAME_S, s_cal_db - SPL_MIC_PGA_DB);
    spl_meter_snapshot(&s_meter, &s_snap);
    s_frozen = s_snap;

    if (!bsp_lvgl_lock(1000)) return ESP_ERR_TIMEOUT;
    ui_build();
    bsp_lvgl_unlock();

    s_timer = lv_timer_create(ui_timer_cb, SPL_UI_MS, NULL);
    if (!s_timer) return ESP_ERR_NO_MEM;

    if (xTaskCreate(audio_task, "spl_audio", 4096, NULL, 5, &s_task) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "分贝计就绪: 校准偏移 %.1f dB(A 计权, Fast)", (double)s_cal_db);
    return ESP_OK;
}

// 仅调试（抓屏脚本用）：直接摆好计权/时间常数/HOLD 状态，免去手动按键。
void app_spl_key(bsp_btn_t btn, bsp_btn_ev_t ev) {
    if (!s_lock) return;
    // 按键事件自证：诊断咔哒屏蔽时，用它对齐"按了几次 / 声学上出现几次"。
    ESP_LOGI(TAG, "KEY btn=%d ev=%d", (int)btn, (int)ev);

    // 按键的"哒"一声会从麦克风灌进去，把 PK 顶到接近满幅、点亮削顶。
    // 先在采集锁里把这一下撤掉，再走正常逻辑。
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        spl_meter_mask_key(&s_meter);
        xSemaphoreGive(s_lock);
    }

    // 校准态的"按住加速"要的是按键的物理状态，所以 PRESS/RELEASE 得留着用。
    if (ev == BSP_BTN_PRESS) {
        s_ui.cal_held = (btn == BSP_BTN_UP) ? 1 : ((btn == BSP_BTN_DOWN) ? -1 : 0);
        s_ui.cal_ticks = 0;
    } else if (ev == BSP_BTN_RELEASE) {
        s_ui.cal_held = 0;
        s_ui.cal_ticks = 0;
    }

    // HOLD 时除"OK 短按解除"和"DOWN 长按调背光"外一律不响应。
    // 冻结的画面应当是一张照片：改计权、改时间常数、清零峰值都会让照片和数字对不上。
    if (s_ui.frozen && !(btn == BSP_BTN_OK && ev == BSP_BTN_CLICK) &&
        !(btn == BSP_BTN_DOWN && ev == BSP_BTN_LONG)) {
        ESP_LOGI(TAG, "HOLD 中，忽略按键");
        return;
    }

    // 长按
    if (ev == BSP_BTN_LONG) {
        // 校准态的 UP/DOWN 长按由 ui_timer_cb 的连发接管，这里吞掉，
        // 免得掉到下面的"清零峰值"（UP）和"调背光"（DOWN）。
        if (s_ui.cal_mode && (btn == BSP_BTN_UP || btn == BSP_BTN_DOWN)) return;
        if (s_ui.cal_mode && btn == BSP_BTN_OK) {
            if (!bsp_lvgl_lock(300)) return;
            s_cal_db = s_ui.cal_pending;
            s_ui.cal_mode = false;
            s_ui.cal_held = 0;
            lv_label_set_text(s_lbl_hint, "UP:A/C  DN:F/S  OK:HOLD");
            bsp_lvgl_unlock();
            if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
                s_meter.cal_db = s_cal_db - SPL_MIC_PGA_DB;
                spl_meter_reset_leq(&s_meter);
                xSemaphoreGive(s_lock);
            }
            cal_save(s_cal_db);
            ESP_LOGI(TAG, "校准偏移已保存: %.1f dB", (double)s_cal_db);
            return;
        }
        if (btn == BSP_BTN_OK) {
            if (!bsp_lvgl_lock(300)) return;
            s_ui.cal_mode = true;
            s_ui.cal_pending = s_cal_db;
            s_ui.cal_held = 0;
            s_ui.cal_ticks = 0;
            lv_label_set_text(s_lbl_hint, "UP/DN .5  HOLD 2  OK=SAVE");
            bsp_lvgl_unlock();
            return;
        }
        if (btn == BSP_BTN_UP) {
            if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
                spl_meter_reset_peak(&s_meter);
                spl_meter_reset_leq(&s_meter);
                spl_meter_snapshot(&s_meter, &s_snap);
                xSemaphoreGive(s_lock);
            }
            ESP_LOGI(TAG, "峰值 / Leq 已清零");
            return;
        }
        if (btn == BSP_BTN_DOWN) {
            static const uint8_t k_bl[] = { 100, 60, 30 };
            s_ui.bl_level = (uint8_t)((s_ui.bl_level + 1) % 3);
            bsp_display_backlight(k_bl[s_ui.bl_level]);
            ESP_LOGI(TAG, "背光 %u%%", (unsigned)k_bl[s_ui.bl_level]);
            return;
        }
        return;
    }

    if (ev != BSP_BTN_CLICK) return;

    if (s_ui.cal_mode) {
        if (btn == BSP_BTN_UP) cal_step(0.5f);
        else if (btn == BSP_BTN_DOWN) cal_step(-0.5f);
        return;
    }

    switch (btn) {
    case BSP_BTN_UP:
        if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
            switch (s_meter.weight) {
            case SPL_WEIGHT_A: s_meter.weight = SPL_WEIGHT_C; break;
            case SPL_WEIGHT_C: s_meter.weight = SPL_WEIGHT_Z; break;
            default:           s_meter.weight = SPL_WEIGHT_A; break;
            }
            spl_meter_reset_leq(&s_meter);
            if (!s_ui.frozen) spl_meter_snapshot(&s_meter, &s_snap);
            xSemaphoreGive(s_lock);
        }
        break;
    case BSP_BTN_DOWN:
        if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
            s_meter.tc = (s_meter.tc == SPL_TC_FAST) ? SPL_TC_SLOW : SPL_TC_FAST;
            spl_meter_reset_leq(&s_meter);
            if (!s_ui.frozen) spl_meter_snapshot(&s_meter, &s_snap);
            xSemaphoreGive(s_lock);
        }
        break;
    case BSP_BTN_OK:
        if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
            s_ui.frozen = !s_ui.frozen;
            if (s_ui.frozen) {
                spl_meter_snapshot(&s_meter, &s_snap);
                s_frozen = s_snap;
            }
            xSemaphoreGive(s_lock);
            if (bsp_lvgl_lock(300)) {
                lv_label_set_text(s_lbl_hint,
                                  s_ui.frozen ? "HOLD  OK:RESUME" : "UP:A/C  DN:F/S  OK:HOLD");
                bsp_lvgl_unlock();
            }
        }
        break;
    default:
        break;
    }
}