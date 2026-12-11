// main/spl_dsp.c —— 分贝计计算层实现。纯 C，无 IDF 依赖。
#include "spl_dsp.h"

#include <math.h>
#include <string.h>

// 1/6 倍频程标称中心频率（Hz），ISO 266 系列 50 Hz ~ 16 kHz，共 51 段。
static const uint16_t k_band_center[SPL_BANDS] = {
    50,   56,   63,   71,   80,   90,   100,  112,  125,  140,
    160,  180,  200,  224,  250,  280,  315,  355,  400,  450,
    500,  560,  630,  710,  800,  900,  1000, 1120, 1250, 1400,
    1600, 1800, 2000, 2240, 2500, 2800, 3150, 3550, 4000, 4500,
    5000, 5600, 6300, 7100, 8000, 9000, 10000, 11200, 12500, 14000,
    16000,
};

// A 计权：R_A(f) = (12194²f⁴) / ((f²+20.6²)·√((f²+107.7²)(f²+737.9²))·(f²+12194²))
// A(f) = 20·log10(R_A) + 2.00 dB（1 kHz 归零）
float spl_weight_db(float f, spl_weight_t w) {
    if (w == SPL_WEIGHT_Z || f <= 0.0f) return 0.0f;
    const float f2 = f * f;
    if (w == SPL_WEIGHT_A) {
        const float num = 12194.0f * 12194.0f * f2 * f2;
        const float den = (f2 + 20.6f * 20.6f) *
                          sqrtf((f2 + 107.7f * 107.7f) * (f2 + 737.9f * 737.9f)) *
                          (f2 + 12194.0f * 12194.0f);
        return 20.0f * log10f(num / den) + 2.00f;
    }
    // C 计权：R_C(f) = (12194²f²) / ((f²+20.6²)(f²+12194²))
    const float num = 12194.0f * 12194.0f * f2;
    const float den = (f2 + 20.6f * 20.6f) * (f2 + 12194.0f * 12194.0f);
    return 20.0f * log10f(num / den) + 0.06f;
}

float spl_exp_alpha(float dt_s, float tau_s) {
    if (tau_s <= 0.0f) return 1.0f;
    return 1.0f - expf(-dt_s / tau_s);
}

void spl_dsp_init(spl_dsp_t *d, uint32_t fs) {
    memset(d, 0, sizeof(*d));
    d->fs = fs;
    d->n = SPL_FFT_N;

    // Hann 窗（周期型）。幅度相干增益 cg = 0.5，用来把单根谱线还原成正弦幅度；
    // 段能量换算用的 0.1875（3/16）是另一回事——那是功率口径的窗能量折算，
    // 见下面段落累加处的「acc / 0.1875f」，两者不要混为一谈。
    for (int i = 0; i < SPL_FFT_N; i++) {
        const float w = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * (float)i / (float)SPL_FFT_N);
        d->win[i] = (int16_t)lrintf(w * 32767.0f);
    }

    // 旋转因子 Q12：w = exp(-j2πk/N)
    for (int k = 0; k < SPL_FFT_N / 2; k++) {
        const float a = -2.0f * (float)M_PI * (float)k / (float)SPL_FFT_N;
        d->tw_cos[k] = (int16_t)lrintf(cosf(a) * 4096.0f);
        d->tw_sin[k] = (int16_t)lrintf(sinf(a) * 4096.0f);
    }

    // 每段的 bin 归属：按每个 bin 自己的对数频率就近归段，
    // b = round(6·log2(f / 50))，即"离哪个 1/6 倍频程中心更近就归谁"。
    // 旧实现用 ceil/floor 段边界、再强行把中心 bin 塞进去，在 4096 点上留下
    // 13 处相邻段共用 bin（低频段虚高）和 14 处不属于任何段的 bin（落在那里的
    // 纯音在曲线上完全消失，总声级却正常）。就近归属天然不重不漏。
    // 代价：50 Hz 段带宽 5.8 Hz 比一个 bin 还窄，按就近归属会没有任何 bin，
    // 标记为 band_empty，由 spl_dsp_frame 用相邻段插值补一个值（只为曲线连续）。
    const float bin_hz = (float)fs / (float)SPL_FFT_N;
    for (int b = 0; b < SPL_BANDS; b++) {
        d->band_lo[b] = INT16_MAX;
        d->band_hi[b] = -1;
        d->band_empty[b] = 0;
        d->band_center_hz[b] = k_band_center[b];
    }
    for (int k = 1; k < SPL_FFT_N / 2; k++) {
        const float f = (float)k * bin_hz;
        int b = (int)lrintf(6.0f * log2f(f / (float)k_band_center[0]));
        if (b < 0) {
            // 47 Hz 附近那个 bin（46.9 Hz）离 50 Hz 段中心不到半个 1/6 倍频程，
            // 仍归给 50 Hz 段，否则它的能量会从 51 段里漏掉：54.7 Hz 纯音在
            // Hann 主瓣里约有 25% 的能量落在这个 bin 上，丢掉它单段就少 1.8 dB。
            // 代价是 50 Hz 段实际测的是 46.9 Hz 那根线，低于段中心半个刻度——
            // 低频这一段本来就只有趋势意义。
            if (b == -1) b = 0;
            else continue;
        }
        if (b >= SPL_BANDS) b = SPL_BANDS - 1;
        if (k < d->band_lo[b]) d->band_lo[b] = (int16_t)k;
        if (k > d->band_hi[b]) d->band_hi[b] = (int16_t)k;
    }
    // 50 Hz 段下界（47.2 Hz）对应的 bin：lf 只累加 1..lf_hi-1
    d->lf_hi = (int16_t)lrintf((float)k_band_center[0] / 1.05946309f / bin_hz);
    if (d->lf_hi < 2) d->lf_hi = 2;
    for (int b = 0; b < SPL_BANDS; b++) {
        if (d->band_hi[b] >= d->band_lo[b]) continue;
        // 空段：找出最近的一个 bin，只给峰值频率细化用
        d->band_empty[b] = 1;
        int k = (int)lrintf((float)k_band_center[b] / bin_hz);
        if (k < 2) k = 2;
        if (k > SPL_FFT_N / 2 - 2) k = SPL_FFT_N / 2 - 2;
        d->band_lo[b] = d->band_hi[b] = (int16_t)k;
    }

    // 逐 bin 计权表：第 k 个 bin 的频率就是 k·fs/N，直接按它算 A/C 的线性倍数。
    for (int k = 0; k < SPL_FFT_N / 2; k++) {
        const float fk = (float)((double)k * (double)fs / (double)SPL_FFT_N);
        if (fk < 1.0f) {                 // 直流与亚赫兹不参与计权
            d->bin_w_a[k] = 0.0f;
            d->bin_w_c[k] = 0.0f;
        } else {
            d->bin_w_a[k] = powf(10.0f, spl_weight_db(fk, SPL_WEIGHT_A) / 10.0f);
            d->bin_w_c[k] = powf(10.0f, spl_weight_db(fk, SPL_WEIGHT_C) / 10.0f);
        }
    }
}

// 原地基 2 FFT。每个 stage 右移 1 位把不溢出这件事钉死；输出 = DFT / N。
//
// 蝶形乘加必须走 int64：加窗后 |re|,|im| 可到 2^27（24 bit 样本 × Q15 窗 >>11），
// Q12 旋转因子 |w| <= 2^12，单个乘积到 2^39、两项相减到 2^40，int32 装不下；
// 右移 12 位后结果回落到 2^28 以内，存回 int32 没问题。
// ESP32-C3 上 64 位乘只是 mul+mulh，代价可忽略。
static void fft_radix2(spl_dsp_t *d) {
    const int n = d->n;
    int32_t *re = d->re, *im = d->im;

    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            int32_t t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }

    for (int len = 2; len <= n; len <<= 1) {
        const int half = len >> 1;
        const int step = n / len;
        for (int i = 0; i < n; i += len) {
            int32_t *rp = re + i, *ip = im + i;
            for (int k = 0; k < half; k++) {
                const int tw = k * step;
                const int32_t wr = d->tw_cos[tw], wi = d->tw_sin[tw];
                const int32_t br = rp[k + half], bi = ip[k + half];
                // int64 中间量：输入已放大 16 倍（Q27），Q12 旋转因子的乘积到 2^39，
                // 用 int32 会溢出；RISC-V 上 64 位乘只有两三条 mul/mulh，代价可忽略。
                const int32_t tr = (int32_t)(((int64_t)br * wr - (int64_t)bi * wi) >> FFT_TW_SHIFT);
                const int32_t ti = (int32_t)(((int64_t)br * wi + (int64_t)bi * wr) >> FFT_TW_SHIFT);
                const int32_t ar = rp[k], ai = ip[k];
                rp[k]        = (ar + tr) >> 1;
                ip[k]        = (ai + ti) >> 1;
                rp[k + half] = (ar - tr) >> 1;
                ip[k + half] = (ai - ti) >> 1;
            }
        }
    }
}

void spl_dsp_frame(spl_dsp_t *d, const int32_t *x, spl_frame_t *out) {
    const int n = d->n;
    const int sub_len = n / SPL_SUB;

    // 一次扫描拿齐：直流、总能量、各子块能量、峰值、贴顶计数。
    // 原来的实现为了这几样来回扫了四遍整帧，全是软浮点乘法，白烧 CPU。
    int64_t sum = 0, ssq = 0;
    int32_t vmax = 0;
    int32_t sat = 0;
    for (int s = 0; s < SPL_SUB; s++) {
        int64_t a = 0, b = 0;
        int32_t mx = 0;
        int32_t st = 0;
        const int32_t *p = x + s * sub_len;
        for (int i = 0; i < sub_len; i++) {
            const int32_t v = p[i];
            const int32_t av = (v < 0) ? -v : v;
            a += v;
            b += (int64_t)v * v;
            if (av > mx) mx = av;
            if (av >= SPL_SAT_LEVEL) st++;
        }
        sum += a; ssq += b;
        if (mx > vmax) vmax = mx;
        sat += st;
        out->sub_ssq[s] = b;
    }
    out->sat = sat;

    const float dc = (float)((double)sum / (double)n);

    // 峰值必须按"去直流后"的波形取：ADC 存在约 1% 满量程的直流偏置，
    // 直接取 |x| 的最大值会把这个偏置加到每个峰上，把真峰值整体抬高 3~4 dB
    // （实测 1 kHz 纯音的峰均比读成 +6.85 dB，理论应为 +3.01 dB）。
    {
        const int32_t dcp = (int32_t)lrintf(dc);
        int32_t vm = 0;
        for (int i = 0; i < n; i++) {
            const int32_t v = x[i] - dcp;
            const int32_t av = (v < 0) ? -v : v;
            if (av > vm) vm = av;
        }
        vmax = vm;
    }
    // 对外仍按 16 bit 尺度给峰值，spl_meter 里那些实测出来的判据阈值不用重算
    out->vmax = vmax >> 8;
    const double ms = (double)ssq / (double)n - (double)dc * (double)dc;
    out->rms_dbfs = (ms > 1.0)
                        ? (float)(10.0 * log10(ms / ((double)SPL_SAMPLE_FS * (double)SPL_SAMPLE_FS)))
                        : SPL_DB_NONE;
    if (out->rms_dbfs < SPL_DB_NONE) out->rms_dbfs = SPL_DB_NONE;

    for (int s = 0; s < SPL_SUB; s++) {
        const double m = (double)(out->sub_ssq[s] / (int64_t)sub_len) - (double)dc * (double)dc;
        float v = (m > 1.0)
                      ? (float)(10.0 * log10(m / ((double)SPL_SAMPLE_FS * (double)SPL_SAMPLE_FS)))
                      : SPL_DB_NONE;
        out->sub_db[s] = (v < SPL_DB_NONE) ? SPL_DB_NONE : v;
    }

    // 加窗送 FFT：整数乘法（(x-dc)*w >> FFT_WIN_SHIFT），不再走软浮点。
    const int32_t dci = (int32_t)lrintf(dc);
    for (int i = 0; i < n; i++) {
        // 24 bit 输入 × Q15 窗会到 2^38，中间量必须走 int64；
        // 右移后落回 2^27，后面的蝶形仍是 int32。
        d->re[i] = (int32_t)(((int64_t)x[i] - dci) * (int64_t)d->win[i] >> FFT_WIN_SHIFT);
        d->im[i] = 0;
    }
    fft_radix2(d);

    // 加窗右移量越小，进来时数值越大、量化底越低；能量换算要按这个倍数补回去。
    const float fft_pow_gain = (float)(1u << (2 * (15 - FFT_WIN_SHIFT)));
    // 0 dBFS = 24 bit 满幅峰值的 RMS（满幅正弦因此读 -3.01 dBFS）；
    // 分母按 24 bit 满幅折算，dBFS 的口径与 16 bit 时一致
    const float full_scale_sq = (SPL_SAMPLE_FS * SPL_SAMPLE_FS) / 16.0f;
    // 全谱累加：时域总 RMS 含 0~16 kHz 全部能量，计权修正必须按同样的范围算，
    // 否则 50 Hz 以下（频谱图没画出来、但房间里确实存在）的能量会按 0 dB 通过。
    float all = 0.0f, all_a = 0.0f, all_c = 0.0f;
    for (int k = 1; k < d->n / 2; k++) {
        const int32_t r = d->re[k], i2 = d->im[k];
        const float pk = (float)((int64_t)r * r + (int64_t)i2 * i2);
        all   += pk;
        all_a += pk * d->bin_w_a[k];
        all_c += pk * d->bin_w_c[k];
    }
    out->spec_wdb_a = (all_a > 0.0f) ? 10.0f * log10f(all_a / all) : 0.0f;
    out->spec_wdb_c = (all_c > 0.0f) ? 10.0f * log10f(all_c / all) : 0.0f;

    float lf = 0.0f;
    for (int k = 1; k < d->lf_hi; k++) {
        const int32_t r = d->re[k], i2 = d->im[k];
        lf += (float)((int64_t)r * r + (int64_t)i2 * i2);
    }
    out->lf_dbfs = (lf > 0.0f)
        ? 10.0f * log10f((lf / 0.1875f) / (full_scale_sq * 16.0f * fft_pow_gain))
        : SPL_DB_NONE;

    for (int b = 0; b < SPL_BANDS; b++) {
        int klo = d->band_lo[b];
        int khi = d->band_hi[b];
        if (khi > d->n / 2 - 1) khi = d->n / 2 - 1;
        if (d->band_empty[b] || klo > khi) {
            out->band_db[b] = SPL_DB_NONE;
            out->band_wdb_a[b] = SPL_DB_NONE;
            out->band_wdb_c[b] = SPL_DB_NONE;
            continue;
        }
        // 同一段内累三个和：未计权 / A 加权 / C 加权。计权落在每个 bin 自己的
        // 频率上，窗口泄漏到邻段的那部分能量才会被按它真正的频率衰减。
        float acc = 0.0f, acc_a = 0.0f, acc_c = 0.0f;
        for (int k = klo; k <= khi; k++) {
            const int32_t r = d->re[k], i2 = d->im[k];
            const float pk = (float)((int64_t)r * r + (int64_t)i2 * i2);
            acc   += pk;
            acc_a += pk * d->bin_w_a[k];
            acc_c += pk * d->bin_w_c[k];
        }
        if (acc > 0.0f) {
            out->band_db[b] = 10.0f * log10f((acc / 0.1875f) / (full_scale_sq * 16.0f * fft_pow_gain));
            if (out->band_db[b] < SPL_DB_NONE) out->band_db[b] = SPL_DB_NONE;
            // 只报"这一段按 bin 计权后要扣多少 dB"，绝对值仍由 band_db 承载
            float wa = (acc_a > 0.0f) ? 10.0f * log10f(acc_a / acc) : SPL_DB_NONE;
            float wc = (acc_c > 0.0f) ? 10.0f * log10f(acc_c / acc) : SPL_DB_NONE;
            if (wa < SPL_DB_NONE) wa = SPL_DB_NONE;
            if (wc < SPL_DB_NONE) wc = SPL_DB_NONE;
            out->band_wdb_a[b] = wa;
            out->band_wdb_c[b] = wc;
        } else {
            out->band_db[b] = SPL_DB_NONE;
            out->band_wdb_a[b] = SPL_DB_NONE;
            out->band_wdb_c[b] = SPL_DB_NONE;
        }
    }

    // 空段补齐：50 Hz 这一档的 1/6 倍频程带宽只有 5.8 Hz，比一个 bin（7.8 Hz）
    // 还窄，落在 46.9 与 54.7 两个 bin 中间，按就近归属谁都拿不到。这里在【对数域
    // 做相邻段线性插值】把曲线接上——它只为视觉连续，不是带内积分，不要拿它当
    // 50 Hz 的精确电平。计权修正改用该段中心频率直接查表（该段没有自己的 bin）。
    for (int b = 0; b < SPL_BANDS; b++) {
        if (out->band_db[b] > SPL_DB_NONE + 1.0f) continue;
        int l = b - 1;
        while (l >= 0 && out->band_db[l] <= SPL_DB_NONE + 1.0f) l--;
        int r = b + 1;
        while (r < SPL_BANDS && out->band_db[r] <= SPL_DB_NONE + 1.0f) r++;
        if (l >= 0 && r < SPL_BANDS) {
            const float t = (float)(b - l) / (float)(r - l);
            out->band_db[b] = out->band_db[l] + (out->band_db[r] - out->band_db[l]) * t;
        } else if (l >= 0) {
            out->band_db[b] = out->band_db[l];
        } else if (r < SPL_BANDS) {
            out->band_db[b] = out->band_db[r];
        } else {
            continue;                       // 整帧都没有有效段，保持 -140
        }
        out->band_wdb_a[b] = spl_weight_db((float)d->band_center_hz[b], SPL_WEIGHT_A);
        out->band_wdb_c[b] = spl_weight_db((float)d->band_center_hz[b], SPL_WEIGHT_C);
    }
}

// 取单 bin 的 |X|²（供计权总量与主机测试共用）
int64_t spl_dsp_bin_power(const spl_dsp_t *d, int k) {
    if (k < 0 || k >= d->n / 2) return 0;
    return (int64_t)d->re[k] * d->re[k] + (int64_t)d->im[k] * d->im[k];
}