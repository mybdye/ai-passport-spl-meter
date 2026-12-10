// main/spl_meter.h —— 指示层：把每帧的频谱汇总成"一个数 + 一排柱子"，并做
// 计权、Fast/Slow 时间常数、峰值保持与 Leq。仍然与 IDF / LVGL 无关，可主机测试。
//
// 时间计权按 IEC 61672：对【声压平方】做一阶指数平均，
// 即 L(t) = 10·log10[ (1/τ)∫p²(ξ)e^{-(t-ξ)/τ}dξ ]。
// 所以滤波器状态存能量（线性），显示时才取 log —— 信号一停，
// 读数是按 10/ln10/τ ≈ 34.7 dB/s（Fast）和 4.34 dB/s（Slow）直线下降，
// 而不是"对 dB 值做平滑"那样越接近尾部越慢。
#pragma once

#include "spl_dsp.h"

typedef struct {
    spl_dsp_t    dsp;
    float        cal_db;          // dBFS → dB SPL 的校准偏移
    spl_weight_t weight;
    spl_tc_t     tc;
    float        dt;              // 每帧时长(s)，用于频段平滑
    float        ms_fast;         // 能量域（线性）滤波器状态，1.0 = 0 dB
    float        ms_slow;
    float        ms_z;
    float        band_ms[SPL_BANDS];   // 频段能量（线性，已计权、已平滑）
    float        band_db[SPL_BANDS];   // 同上取 log，供显示与选峰
    float        band_peak_db[SPL_BANDS];
    double       leq_sum;         // 自清零起的能量累加（双精度，长积分不丢位）
    uint64_t     leq_count;
    float        pk_db;           // 真峰值（C 计权）保持
    float        pk_prev;         // 上一次 PK 更新前的值（按键被自己按出来的峰值要能撤回）
    uint8_t      pk_age;          // 距上次 PK 更新过了几帧
    uint16_t     rearm_ms;        // 电平低于"峰值-20dB"已持续多久(ms)，到 3 s 自动清峰值
    uint8_t      mute;            // >0：本帧不更新 PK、不报削顶（按键过程中）
    uint8_t      key_armed;       // >0：接下来几帧里检查"单子块满幅尖峰"（按键咔哒）
    bool         key_click;       // 本帧被判为按键咔哒（子块已被邻域中值顶替）
    float        lf_db;           // 50 Hz 以下那部分能量（dB SPL），只用于诊断打印
    float        wcorr_last;      // 上一有效帧的计权修正（咔哒帧沿用，避免宽带脉冲带偏）
    float        wcorr_c_last;
    int          peak_band;       // 峰值所在段
    float        peak_hz;         // 最强分量的频率（抛物线插值）
    bool         clipped;
    uint8_t      warmup;          // 开机头几帧要丢掉（codec 上电的爆音会把 PK/Leq 顶死）
} spl_meter_t;

typedef struct {
    float spl;                    // 当前时间常数下的计权 SPL
    float spl_z;                  // 未计权 SPL（Fast）
    float peak;                   // C 计权真峰值（保持）
    float leq;                    // 自清零起的等效声级
    float band_db[SPL_BANDS];     // 已计权、已平滑
    float band_peak_db[SPL_BANDS];
    float lf_db;                  // 44 Hz 以下能量（dB SPL）
    float peak_hz;                // 曲线峰值处的频率
    int   peak_band;              // 峰值所在段
    float rms_dbfs;
    bool  clipped;
} spl_snapshot_t;

void spl_meter_init(spl_meter_t *m, uint32_t fs, float dt_s, float cal_db);
void spl_meter_frame(spl_meter_t *m, const int32_t *x, int n);
void spl_meter_snapshot(const spl_meter_t *m, spl_snapshot_t *out);
void spl_meter_reset_peak(spl_meter_t *m);
void spl_meter_reset_leq(spl_meter_t *m);

// 按键（含松手）时调用：机械按键的"哒"一声在麦克风里就是一次冲击，
// 会把 PK 顶到接近满幅、把削顶指示点亮。这里把刚被顶上去的那一下撤掉，
// 并在接下来约 0.4 s 内不接受新的 PK / 削顶判定。
void spl_meter_mask_key(spl_meter_t *m);