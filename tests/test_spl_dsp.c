// tests/test_spl_dsp.c —— 分贝计计算层的主机测试（不依赖 IDF / LVGL）。
//
// 覆盖最容易写错、又最容易"看起来正常"的几件事：
//   1. A/C 计权曲线在参考频率上的取值（1 kHz 归零、低频衰减量）
//   2. FFT 的定标：满幅正弦 rms = -3.01 dBFS，且它所在频段的电平与之相等
//      （频段电平定义成"该段的能量"，纯音和总 RMS 必须一致，白噪声各段相加≈总能量）
//   3. IEC 时间计权：滤波器在能量域上做，衰减必须呈直线
//      Fast ≈ 34.7 dB/s、Slow ≈ 4.34 dB/s
//   4. 峰值是真峰值（瞬时样本最大值），正弦应比 RMS 高 3.01 dB
//   5. Leq 是能量平均，与当前选 Fast/Slow 无关
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "spl_dsp.h"
#include "spl_meter.h"

#define TEST_FS 16000

static int g_fail;

static void check(const char *what, double got, double want, double tol) {
    const double d = fabs(got - want);
    if (d > tol) {
        printf("FAIL: %s → got %.2f, want %.2f (±%.2f)\n", what, got, want, tol);
        g_fail++;
    } else {
        printf("ok  : %s = %.2f\n", what, got);
    }
}

static void fill_sine(int32_t *buf, int n, double freq, uint32_t fs, double amp) {
    for (int i = 0; i < n; i++) {
        buf[i] = (int32_t)lrint(amp * sin(2.0 * M_PI * freq * (double)i / (double)fs));
    }
}

// 频段下标按中心频率查，不写死（1/6 倍频程表将来再改也测得住）
static int band_of(const spl_dsp_t *dsp, double hz) {
    int best = 0;
    for (int b = 1; b < SPL_BANDS; b++) {
        if (fabs(dsp->band_center_hz[b] - hz) < fabs(dsp->band_center_hz[best] - hz)) best = b;
    }
    return best;
}

static void test_weighting(void) {
    check("A(1000 Hz)", spl_weight_db(1000.0f, SPL_WEIGHT_A), 0.0, 0.3);
    check("A(100 Hz)", spl_weight_db(100.0f, SPL_WEIGHT_A), -19.1, 0.5);
    check("A(10000 Hz)", spl_weight_db(10000.0f, SPL_WEIGHT_A), -2.5, 0.6);
    check("C(100 Hz)", spl_weight_db(100.0f, SPL_WEIGHT_C), -0.3, 0.3);
    check("C(1000 Hz)", spl_weight_db(1000.0f, SPL_WEIGHT_C), 0.0, 0.2);
    check("C(10000 Hz)", spl_weight_db(10000.0f, SPL_WEIGHT_C), -4.4, 0.5);
    check("Z(50 Hz)", spl_weight_db(50.0f, SPL_WEIGHT_Z), 0.0, 1e-6);
}

static void test_fft_scaling(void) {
    static spl_dsp_t dsp;
    static spl_frame_t f;
    static int32_t buf[SPL_FFT_N];
    spl_dsp_init(&dsp, TEST_FS);

    const int b1k = band_of(&dsp, 1000.0);

    // 满幅 1 kHz：时域 RMS 与它所在频段的电平必须一致（= -3.01 dBFS）
    fill_sine(buf, SPL_FFT_N, 1000.0, TEST_FS, 32767.0 * 256.0);
    spl_dsp_frame(&dsp, buf, &f);
    check("满幅 1 kHz 正弦 rms", f.rms_dbfs, -3.01, 0.15);
    check("1 kHz 频段电平 - rms", f.band_db[b1k] - f.rms_dbfs, 0.0, 0.5);

    // 半幅：整体低 6 dB，频段跟着低 6 dB
    fill_sine(buf, SPL_FFT_N, 1000.0, TEST_FS, 16384.0 * 256.0);
    spl_dsp_frame(&dsp, buf, &f);
    check("半幅 1 kHz 正弦 rms", f.rms_dbfs, -9.03, 0.15);
    check("半幅 1 kHz 频段电平 - rms", f.band_db[b1k] - f.rms_dbfs, 0.0, 0.5);

    // 315 Hz 落在 315 Hz 段
    const int b315 = band_of(&dsp, 315.0);
    fill_sine(buf, SPL_FFT_N, 315.0, TEST_FS, 32767.0 * 256.0);
    spl_dsp_frame(&dsp, buf, &f);
    check("315 Hz 频段电平 - rms", f.band_db[b315] - f.rms_dbfs, 0.0, 0.8);

    // 静音
    memset(buf, 0, sizeof(buf));
    spl_dsp_frame(&dsp, buf, &f);
    check("静音 rms", f.rms_dbfs, SPL_DB_NONE, 0.01);
    if (!(f.band_db[0] <= -99.0)) {
        printf("FAIL: 静音频段应为 -100 dB，实际 %.2f\n", f.band_db[0]);
        g_fail++;
    }
}

// 白噪声的各段能量相加应当还原总 RMS（±1 dB），这是"取最大 bin"写错时的照妖镜
static void test_band_energy_sum(void) {
    static spl_dsp_t dsp;
    static spl_frame_t f;
    static int32_t buf[SPL_FFT_N];
    spl_dsp_init(&dsp, TEST_FS);

    srand(7);
    for (int i = 0; i < SPL_FFT_N; i++) {
        buf[i] = (int32_t)((rand() / (double)RAND_MAX * 2.0 - 1.0) * 8000.0 * 256.0);
    }
    spl_dsp_frame(&dsp, buf, &f);

    double sum = 0.0;
    for (int b = 0; b < SPL_BANDS; b++) {
        if (f.band_db[b] > -99.0f) sum += pow(10.0, f.band_db[b] / 10.0);
    }
    check("白噪声 各段相加 vs 总 RMS", 10.0 * log10(sum) - f.rms_dbfs, 0.0, 1.0);
}

// 段表在【设备真实配置】32 kHz 下必须不重不漏。
// 旧实现在 32 kHz 上留下 13 处相邻段共用 bin（低频虚高）和 14 处不属于任何段的
// bin（落在那里的纯音在曲线上完全消失、总声级却正常）。16 kHz 下 bin 只有 3.9 Hz，
// 50 Hz 段装得下一个 bin，这个缺陷不会显形，所以必须单独用 32 kHz 测。
static void test_band_table_32k(void) {
    static spl_dsp_t d;
    spl_dsp_init(&d, 32000);
    const int n2 = d.n / 2;
    const float bin_hz = (float)d.fs / (float)d.n;

    int dup = 0, hole = 0, empty = 0;
    for (int k = 1; k < n2; k++) {
        const float f = (float)k * bin_hz;
        if (f < (float)d.band_center_hz[0] / 1.05946309f) continue;   // 50 Hz 以下不算漏
        int hit = 0;
        for (int b = 0; b < SPL_BANDS; b++) {
            if (d.band_empty[b]) continue;
            if (k >= d.band_lo[b] && k <= d.band_hi[b]) hit++;
        }
        if (hit > 1) dup++;
        if (hit == 0) hole++;
    }
    for (int b = 0; b < SPL_BANDS; b++) empty += d.band_empty[b] ? 1 : 0;

    check("32k 段表 重复归属的 bin", dup, 0, 0);
    check("32k 段表 漏掉的 bin", hole, 0, 0);
    // 46.9 Hz 那个 bin 归给 50 Hz 段做能量兜底，所以不该有空段
    check("32k 段表 空段个数", empty, 0, 0);
    check("32k 段表 50Hz 段有 bin", d.band_lo[0] <= d.band_hi[0] ? 1.0 : 0.0, 1.0, 0);
    check("32k 段表 50Hz 下界 bin", d.lf_hi, 6, 0);
}

// 落在旧实现空隙里的纯音（296.9 Hz = bin 38，正好卡在 280 与 315 之间）
// 必须落到最近的段上，而不是在曲线上整段消失。
static void test_hole_tone_32k(void) {
    static spl_dsp_t d;
    static spl_frame_t f;
    static int32_t buf[SPL_FFT_N];
    spl_dsp_init(&d, 32000);

    fill_sine(buf, SPL_FFT_N, 296.875, 32000, 8388608.0 * 0.5);
    spl_dsp_frame(&d, buf, &f);

    const int b = band_of(&d, 280.0);
    check("296.9 Hz 纯音落在 280 Hz 段", f.band_db[b] - f.rms_dbfs, 0.0, 1.5);
    // 315 Hz 段拿到的是窗泄漏的尾巴，只要求"不是空的"
    check("296.9 Hz 纯音 315 Hz 段有值", f.band_db[band_of(&d, 315.0)] > -60.0, 1.0, 0);
}

// 54.7 Hz（bin 7）的 Hann 主瓣会把能量漏到 bin 6 和 bin 8，分属 50/56/63 三段。
// 低频每段比一个 Hann 主瓣还窄，单段拿不满是物理事实；要保证的是【三段能量之和
// 等于总 RMS】，即能量没有从段表里漏掉或重复计入。
static void test_low_band_energy_32k(void) {
    static spl_dsp_t d;
    static spl_frame_t f;
    static int32_t buf[SPL_FFT_N];
    spl_dsp_init(&d, 32000);

    fill_sine(buf, SPL_FFT_N, 54.6875, 32000, 8388608.0 * 0.5);
    spl_dsp_frame(&d, buf, &f);

    const int b50 = band_of(&d, 50.0), b56 = band_of(&d, 56.0), b63 = band_of(&d, 63.0);
    check("54.7 Hz 纯音 50 Hz 段有值", f.band_db[b50] > -60.0, 1.0, 0);
    check("54.7 Hz 纯音 56 Hz 段有值", f.band_db[b56] > -60.0, 1.0, 0);
    double s3 = pow(10.0, f.band_db[b50] / 10.0) +
                pow(10.0, f.band_db[b56] / 10.0) +
                pow(10.0, f.band_db[b63] / 10.0);
    check("54.7 Hz 纯音 50/56/63 三段能量和 vs 总 RMS",
          10.0 * log10(s3) - f.rms_dbfs, 0.0, 0.6);

    // 白噪声下低频不再重复计入，段总和对得上全谱
    srand(11);
    for (int i = 0; i < SPL_FFT_N; i++) {
        buf[i] = (int32_t)((rand() / (double)RAND_MAX * 2.0 - 1.0) * 8000.0 * 256.0);
    }
    spl_dsp_frame(&d, buf, &f);
    double sum = 0.0;
    for (int b = 0; b < SPL_BANDS; b++) {
        if (f.band_db[b] > -99.0f) sum += pow(10.0, f.band_db[b] / 10.0);
    }
    check("32k 白噪声 各段相加 vs 总 RMS", 10.0 * log10(sum) - f.rms_dbfs, 0.0, 1.0);
}

static void test_meter(void) {
    static spl_meter_t m;
    static spl_snapshot_t s;
    static int32_t buf[SPL_FFT_N];
    const float dt = (float)SPL_FFT_N / (float)TEST_FS;
    const float cal = 100.0f;

    spl_meter_init(&m, TEST_FS, dt, cal);
    check("Fast 时间常数 alpha", spl_exp_alpha(dt, 0.125f), 1.0f - expf(-dt / 0.125f), 0.002);
    check("Slow 时间常数 alpha", spl_exp_alpha(dt, 1.0f), 1.0f - expf(-dt / 1.0f), 0.002);

    // 满幅 1 kHz，A 计权：-3.01 dBFS + 100 dB 校准 = 96.99
    fill_sine(buf, SPL_FFT_N, 1000.0, TEST_FS, 32767.0 * 256.0);
    for (int i = 0; i < 200; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    check("1 kHz A 计权读数", s.spl, 96.99, 0.3);
    check("1 kHz 真峰值 - 读数", s.peak - s.spl, 3.01, 0.4);
    check("1 kHz Leq", s.leq, 96.99, 0.3);

    // 换成 C 计权，1 kHz 两条曲线都归零，读数不变
    m.weight = SPL_WEIGHT_C;
    for (int i = 0; i < 200; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    check("1 kHz C 计权读数", s.spl, 96.99, 0.3);

    // 100 Hz 纯音：A 比 C 低 19.1 dB
    fill_sine(buf, SPL_FFT_N, 100.0, TEST_FS, 32767.0 * 256.0);
    for (int i = 0; i < 200; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    const double c_read = s.spl;
    m.weight = SPL_WEIGHT_A;
    for (int i = 0; i < 200; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    check("100 Hz A 与 C 之差", c_read - s.spl, 19.1, 0.6);

    // 峰值频率应落在 100 Hz
    check("100 Hz 峰值频率", s.peak_hz, 100.0, 3.0);

    spl_meter_init(&m, TEST_FS, dt, cal);
    fill_sine(buf, SPL_FFT_N, 1000.0, TEST_FS, 32767.0 * 256.0);
    for (int i = 0; i < 200; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    const float steady = s.spl;

    // 静音 1 s（8 帧）：Fast 应掉约 34.7 dB，Slow 应掉约 4.34 dB —— 能量域才有的直线衰减
    memset(buf, 0, sizeof(buf));
    const int n_silent = (int)lrintf(1.0f / dt);
    m.tc = SPL_TC_FAST;
    for (int i = 0; i < n_silent; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    check("静音 1.02 s 后 Fast 掉幅", steady - s.spl, 34.7 * n_silent * dt, 3.0);

    m.tc = SPL_TC_SLOW;
    spl_meter_snapshot(&m, &s);
    check("同时 Slow 掉幅", steady - s.spl, 4.34 * n_silent * dt, 1.2);

    // 峰值保持不掉
    if (s.peak < steady) {
        printf("FAIL: 峰值保持被静音拉低到 %.1f\n", s.peak);
        g_fail++;
    } else {
        printf("ok  : 峰值保持 %.1f\n", s.peak);
    }
    spl_meter_reset_peak(&m);
    spl_meter_snapshot(&m, &s);
    check("清零后峰值 ≈ 当前值", s.peak, s.spl, 0.11);
}

// Leq 与时间常数无关：同一段声音，Fast 和 Slow 下 Leq 应一致
static void test_leq(void) {
    static spl_meter_t m;
    static spl_snapshot_t s;
    static int32_t buf[SPL_FFT_N];
    const float dt = (float)SPL_FFT_N / (float)TEST_FS;

    spl_meter_init(&m, TEST_FS, dt, 100.0f);
    fill_sine(buf, SPL_FFT_N, 1000.0, TEST_FS, 32767.0 * 256.0);
    for (int i = 0; i < 200; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    const float leq_f = s.leq;

    m.tc = SPL_TC_SLOW;
    for (int i = 0; i < 50; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    check("Leq 不受 Fast/Slow 影响", s.leq, leq_f, 0.05);
}

// 按键的"咔哒"不该把 PK 顶死、也不该点亮削顶
static void test_key_mask(void) {
    static spl_meter_t m;
    static spl_snapshot_t s;
    static int32_t buf[SPL_FFT_N];
    const float dt = (float)SPL_FFT_N / (float)TEST_FS;

    spl_meter_init(&m, TEST_FS, dt, 100.0f);
    fill_sine(buf, SPL_FFT_N, 1000.0, TEST_FS, 8000.0 * 256.0);
    for (int i = 0; i < 100; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    const float pk_quiet = s.peak;

    // 一帧满幅（模拟按键冲击）
    fill_sine(buf, SPL_FFT_N, 1000.0, TEST_FS, 32700.0 * 256.0);
    spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    check("冲击帧把 PK 顶高", s.peak - pk_quiet, 12.2, 2.0);
    if (!s.clipped) {
        printf("FAIL: 满幅帧应报削顶\n");
        g_fail++;
    } else {
        printf("ok  : 满幅帧报削顶\n");
    }

    // 按键：撤回这一次，并在 0.4 s 内不再接受
    spl_meter_mask_key(&m);
    spl_meter_snapshot(&m, &s);
    check("mask_key 撤回按键峰值", s.peak, pk_quiet, 0.2);

    spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    check("屏蔽期内 PK 不动", s.peak, pk_quiet, 0.2);
    if (s.clipped) {
        printf("FAIL: 屏蔽期内不应报削顶\n");
        g_fail++;
    } else {
        printf("ok  : 屏蔽期内不报削顶\n");
    }

    // 屏蔽结束后，真正的强信号应当照常记录
    for (int i = 0; i < 6; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    check("屏蔽结束后 PK 恢复记录", s.peak - pk_quiet, 12.2, 2.0);
}


// 按键咔哒：实测是"单个 16 ms 子块里 2 个满幅样本"的尖峰（基座无余振）。
// 这种脉冲进 Fast 滤波会瞬间抬 +8~11 dB，进 Leq 更是永久污染；
// 判定后该子块用邻域中值顶替，曲线这一帧不更新。
static void test_key_click(void) {
    static spl_meter_t m;
    static spl_snapshot_t s;
    static int32_t buf[SPL_FFT_N];
    const float dt = (float)SPL_FFT_N / (float)TEST_FS;
    const int sub = SPL_FFT_N / SPL_SUB;

    spl_meter_init(&m, TEST_FS, dt, 100.0f);
    fill_sine(buf, SPL_FFT_N, 1000.0, TEST_FS, 200.0 * 256.0);
    for (int i = 0; i < 60; i++) spl_meter_frame(&m, buf, SPL_FFT_N);
    spl_meter_snapshot(&m, &s);
    const float spl0 = s.spl;
    const float band0 = s.band_db[band_of(&m.dsp, 1000.0)];

    // 咔哒帧：本底 + 第 5 个子块里两个满幅样本
    static int32_t click[SPL_FFT_N];
    memcpy(click, buf, sizeof(click));
    click[5 * sub + 10] = 8388352;
    click[5 * sub + 11] = -8388608;

    // 咔哒的能量到底有多大：直接量那一帧的子块能量，证明不处理就会污染 Leq。
    // （现在判定写在 spl_meter 内部，已经没有"不屏蔽"的运行路径可对照了。）
    {
        spl_dsp_t d = m.dsp;
        spl_frame_t f0, f1;
        spl_dsp_frame(&d, buf, &f0);
        spl_dsp_frame(&d, click, &f1);
        double e0 = 0.0, e1 = 0.0;
        for (int i = 0; i < SPL_SUB; i++) { e0 += pow(10.0, f0.sub_db[i] / 10.0); e1 += pow(10.0, f1.sub_db[i] / 10.0); }
        const double gain = 10.0 * log10(e1 / e0);
        if (gain < 6.0) {
            printf("FAIL: 咔哒帧能量只比本底高 %.2f dB，样本不够狠\n", gain);
            g_fail++;
        } else {
            printf("ok  : 咔哒帧能量比本底高 %.2f dB（不处理会直接进 Leq）\n", gain);
        }
    }

    // 判定不依赖按键事件：形状足够就是咔哒
    spl_meter_t masked = m;
    masked.key_armed = 0;
    spl_meter_frame(&masked, click, SPL_FFT_N);
    spl_snapshot_t sm;
    spl_meter_snapshot(&masked, &sm);
    check("咔哒帧被识别（无按键事件）", masked.key_click ? 1.0 : 0.0, 1.0, 0.0);
    check("屏蔽后读数不受影响", sm.spl, spl0, 0.3);
    check("屏蔽后曲线不受影响", sm.band_db[band_of(&m.dsp, 1000.0)], band0, 0.3);

    // 硬按的咔哒会拖一个余振块：主块 −15.7 dBFS、次块 −21.1（现场实测）。
    // 只顶替主块会留下 +15 dB 的帧能量，所以要求 1~2 个突起块都被抹平。
    static int32_t hard[SPL_FFT_N];
    memcpy(hard, buf, sizeof(hard));
    for (int i = 0; i < 9; i++) {
        hard[2 * sub + 100 + i] = (i & 1) ? -8388608 : 8388352;
        hard[3 * sub + 5 + i] = (i & 1) ? -8388608 : 8388352;
    }
    spl_meter_t h = m;
    h.key_armed = 0;
    spl_meter_frame(&h, hard, SPL_FFT_N);
    spl_snapshot_t sh;
    spl_meter_snapshot(&h, &sh);
    check("带余振的硬咔哒也被识别", h.key_click ? 1.0 : 0.0, 1.0, 0.0);
    check("带余振的硬咔哒不抬读数", sh.spl, spl0, 0.5);

    // 反向保护：真实强瞬态（持续 ~10 ms 的满幅段，贴顶样本远超 40）照常计入
    static int32_t burst[SPL_FFT_N];
    memcpy(burst, buf, sizeof(burst));
    for (int i = 0; i < 320; i++) burst[4 * sub + 40 + i] = (i & 1) ? -8388608 : 8388352;
    spl_meter_t free_run = m;
    free_run.key_armed = 0;
    spl_meter_frame(&free_run, burst, SPL_FFT_N);
    spl_snapshot_t sf;
    spl_meter_snapshot(&free_run, &sf);
    if (free_run.key_click || sf.spl - spl0 < 2.0) {
        printf("FAIL: 真实强瞬态被当成按键咔哒吞掉了（抬高 %.2f dB）\n", sf.spl - spl0);
        g_fail++;
    } else {
        printf("ok  : 真实强瞬态照常计入 = %.2f dB\n", sf.spl - spl0);
    }
}

// 逐 bin 计权：纯音下 A−C 的差必须贴住理论曲线。
// 旧实现整段套中心频率的衰减值，Hann 窗漏到邻段的那部分被多衰减一次，
// 250 Hz 处实测 −7.1 dB 而理论 −8.6 dB。
static void test_per_bin_weight(void) {
    static spl_meter_t m;
    static spl_snapshot_t s;
    static int32_t buf[SPL_FFT_N];
    spl_meter_init(&m, TEST_FS, (float)SPL_FFT_N / (float)TEST_FS, 100.0f);
    static const double fr[6] = { 63.0, 125.0, 250.0, 500.0, 1000.0, 4000.0 };
    double worst = 0.0;
    for (int i = 0; i < 6; i++) {
        for (int n = 0; n < SPL_FFT_N; n++)
            buf[n] = (int16_t)lrint(20000.0 * sin(2.0 * M_PI * fr[i] * (double)n / (double)TEST_FS));
        m.weight = SPL_WEIGHT_A;
        for (int k = 0; k < 300; k++) spl_meter_frame(&m, buf, SPL_FFT_N);
        spl_meter_snapshot(&m, &s);
        const double a = s.spl;
        m.weight = SPL_WEIGHT_C;
        for (int k = 0; k < 300; k++) spl_meter_frame(&m, buf, SPL_FFT_N);
        spl_meter_snapshot(&m, &s);
        const double c = s.spl;
        const double theo = spl_weight_db((float)fr[i], SPL_WEIGHT_A) -
                            spl_weight_db((float)fr[i], SPL_WEIGHT_C);
        const double err = fabs((a - c) - theo);
        if (err > worst) worst = err;
    }
    check("逐 bin 计权 6 个频点 A-C 最大偏差", worst, 0.0, 0.3);
}

// 计权修正必须覆盖整条频谱：时域总 RMS 含 50 Hz 以下，若只按 51 段算，
// 低频隆隆声会按 0 dB 混进 A 读数（消声室实测虚高 9~12 dB）。
static void test_full_spectrum_weight(void) {
    static int32_t x[SPL_FFT_N];
    spl_dsp_t d;
    spl_dsp_init(&d, 32000);
    // 25 Hz 大幅（0.6 满幅）+ 1 kHz 小幅（0.05 满幅）
    for (int i = 0; i < SPL_FFT_N; i++) {
        x[i] = (int32_t)lrint(0.6 * 8388608.0 * sin(2 * M_PI * 25.0 * i / 32000.0)
                            + 0.05 * 8388608.0 * sin(2 * M_PI * 1000.0 * i / 32000.0));
    }
    spl_frame_t f;
    spl_dsp_frame(&d, x, &f);
    // A 计权后应只剩 1 kHz 分量：0.05 幅 → -29.03 dBFS
    check("全谱 A 计权压掉 25 Hz 隆隆声", f.rms_dbfs + f.spec_wdb_a, -29.03, 0.4);
    // C 计权在 25 Hz 只衰减约 4.4 dB
    check("全谱 C 计权 25 Hz 只衰减 4.4 dB", f.spec_wdb_c, -4.44, 0.5);
    check("44 Hz 以下能量被单独测出", f.lf_dbfs, f.rms_dbfs, 0.3);
}

int main(void) {
    test_weighting();
    test_fft_scaling();
    test_band_energy_sum();
    test_band_table_32k();
    test_hole_tone_32k();
    test_low_band_energy_32k();
    test_meter();
    test_leq();
    test_key_mask();
    test_key_click();
    test_per_bin_weight();
    test_full_spectrum_weight();
    if (g_fail) {
        printf("\n%d 项失败\n", g_fail);
        return 1;
    }
    printf("\n全部通过\n");
    return 0;
}