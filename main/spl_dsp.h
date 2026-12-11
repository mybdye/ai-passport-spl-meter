// main/spl_dsp.h —— 分贝计的纯计算层：窗 → FFT → 单 bin 幅度 → 1/6 倍频程 → 计权。
//
// 这一层【不依赖】ESP-IDF、LVGL、FreeRTOS，全部是纯 C + math.h，
// 因此可以在主机上直接跑单元测试（tests/test_spl_dsp.c）。
// 采集、任务、界面在 app_spl.c；这里只负责"把一段 PCM 变成一组 dB 值"。
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SPL_FFT_N    4096         // 128 ms @32 kHz，bin 7.8 Hz
#define SPL_BANDS    51           // 50 Hz ~ 16 kHz，1/6 倍频程
#define SPL_SUB      8            // 电平按 16 ms 子块推进（128 ms / 8）

// 整数 FFT 的定标。加窗右移越少，量化底越低：>>15 时频谱硬底在 −52 dBFS，
// 安静环境里画出来的曲线全是量化噪声。>>11 把硬底压到 −76 dBFS，
// 代价是蝶形乘加要用 int64 中间量（Q27 数据 × Q12 旋转因子会到 2^39）。
#define FFT_WIN_SHIFT 11          // 加窗后的右移量，输入放大 16 倍
// 采样位宽。ES8311 的 ADC 是 24 位，I2S 也按 24 bit 收，样本落在 ±2^23。
// 采样点用 Q23 整数传进来，DSP 内部全程保留这 24 位的分辨率；
// 换算基准取 2^23（满幅峰值），别处不要再写 32768。口径是"0 dBFS = 满幅峰值的
// RMS"，所以满幅正弦读作 -3.01 dBFS（tests/test_spl_dsp.c 钉住这一条）。
#define SPL_SAMPLE_FS 8388608.0f  // 2^23
#define SPL_SAT_LEVEL (32000 << 8) // "接近贴顶"的判据，按 24 bit 折算
// "这一段没有任何能量"的哨兵值。24 bit + 0 dB 增益后，同一个声压对应的 dBFS
// 比 16 bit/30 dB 时低 30 dB，原来的 -100 dBFS 地板会正好压在安静房间的真实
// 噪声上（折算 30 dB SPL），把 1~6 kHz 整段判成无信号。放到 -140 留足余量。
#define SPL_DB_NONE (-140.0f)
#define FFT_TW_SHIFT  12          // 旋转因子 Q12

typedef enum {
    SPL_WEIGHT_Z = 0,             // 不计权
    SPL_WEIGHT_A,
    SPL_WEIGHT_C,
} spl_weight_t;

typedef enum {
    SPL_TC_FAST = 0,              // 125 ms
    SPL_TC_SLOW,                  // 1 s
} spl_tc_t;

// 一帧分析的结果（dB SPL，已加校准偏移）。
typedef struct {
    float rms_dbfs;               // 时域 RMS，未计权，未加校准偏移
    float band_db[SPL_BANDS];     // 各频段电平（dBFS RMS，= 该段内的能量，未计权）
    float band_wdb_a[SPL_BANDS];  // 该段逐 bin 计权后的 A 修正（dB，<= 0）
    float band_wdb_c[SPL_BANDS];  // 同上，C 计权
    // 全谱（含 50 Hz 以下未画出来的部分）的计权修正。总电平来自时域 RMS，覆盖 0~16 kHz，
    // 若修正只按 51 段算，50 Hz 以下的能量会被当成 0 dB 加权漏过去。
    float spec_wdb_a;
    float spec_wdb_c;
    float lf_dbfs;                // 44 Hz 以下那部分能量（dBFS，与 band_db 同口径）
    float sub_db[SPL_SUB];        // 各子块的 RMS（dBFS，已去直流）
    int64_t sub_ssq[SPL_SUB];     // 各子块的样本平方和（中间量，供 spl_meter 复用）
    int32_t vmax;                 // 本帧最大绝对样本值
    int32_t sat;                  // 贴顶（>=32000）样本数
} spl_frame_t;

typedef struct {
    uint32_t fs;
    int      n;                   // = SPL_FFT_N
    int16_t  win[SPL_FFT_N];      // Hann，Q15
    int16_t  tw_cos[SPL_FFT_N / 2];   // Q12（FFT_TW_SHIFT）
    int16_t  tw_sin[SPL_FFT_N / 2];
    int32_t  re[SPL_FFT_N];
    int32_t  im[SPL_FFT_N];
    int16_t  band_lo[SPL_BANDS];  // 包含
    int16_t  band_hi[SPL_BANDS];  // 包含
    // 该段是否"没有自己的 bin"。4096 点 @32 kHz 下 50 Hz 段带宽 5.8 Hz 比一个
    // bin（7.8 Hz）还窄，会落到空段：积分时跳过、由 spl_dsp_frame 用相邻段插值，
    // 但 band_lo/hi 仍指向最近的 bin，供峰值频率细化使用。
    uint8_t  band_empty[SPL_BANDS];
    // 50 Hz 段下界对应的 bin（不含），lf_dbfs 只累加 1..lf_hi-1，
    // 不能再用 band_lo[0]——它可能是空段。
    int16_t  lf_hi;
    uint16_t band_center_hz[SPL_BANDS];
    // 计权按【每个 bin 自己的频率】算：Hann 窗的主瓣会把一个纯音的能量漏到相邻
    // 频段，如果整段套中心频率的衰减值，漏出去的那部分会被多衰减一次——
    // 实测 250 Hz 纯音的 A−C 因此偏了 1.5 dB。逐 bin 计权把这项系统误差收到 0.2 dB 内。
    // 代价是 2×2048 个 float（16 KB BSS）与每帧多两组乘加。
    float    bin_w_a[SPL_FFT_N / 2];
    float    bin_w_c[SPL_FFT_N / 2];
} spl_dsp_t;

// 表只能算一次，重复调用是幂等的。
void spl_dsp_init(spl_dsp_t *d, uint32_t fs);

// 分析一帧：x 为 n 个 Q23（24 bit）单声道采样。
// 输出 rms_dbfs（0 dBFS = 满幅峰值的 RMS，满幅正弦 ≈ -3.01 dBFS）与各频段未计权电平（dBFS，未加校准偏移）。
void spl_dsp_frame(spl_dsp_t *d, const int32_t *x, spl_frame_t *out);

// 计权修正（dB）——给主机测试用，真实路径走表。
float spl_weight_db(float freq_hz, spl_weight_t w);

// 计权/时间常数线性换算，供表与测试共用。
float spl_exp_alpha(float dt_s, float tau_s);

// 取某个正频率 bin 的 |X|²（输出已除 N；换算到 dBFS 的分母见 spl_dsp_frame 里的
// full_scale_sq，按 24 bit 满幅折算）。
int64_t spl_dsp_bin_power(const spl_dsp_t *d, int k);