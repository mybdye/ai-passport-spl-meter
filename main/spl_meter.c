// main/spl_meter.c
#include "spl_meter.h"

#include <math.h>
#include <string.h>

#define TAU_FAST 0.125f
#define TAU_SLOW 1.000f

// 电平（不是频谱）按 16 ms 子块推进：一个 128 ms 帧切成 8 段分别算 RMS，
// 时间计权的滤波器就跑在 16 ms 的步长上。这样 Fast(125 ms) 的响应
// 不会被 128 ms 的整帧平均拖慢，也不用为了刷新率去重叠 FFT。
#define LEVEL_SUBDIV 8

// 线性地板跟着 24 bit 的量程走：-140 dB 相当于 24 bit 的底噪，留够余量。
#define LIN_FLOOR 1e-14f

static inline float db_to_lin(float db) { return expf(db * 0.2302585093f); }   // 10^(dB/10)

static inline float lin_to_db(float lin) {
    return (lin > LIN_FLOOR) ? 10.0f * log10f(lin) : SPL_DB_NONE;
}

void spl_meter_init(spl_meter_t *m, uint32_t fs, float dt_s, float cal_db) {
    memset(m, 0, sizeof(*m));
    spl_dsp_init(&m->dsp, fs);
    m->cal_db = cal_db;
    m->weight = SPL_WEIGHT_A;
    m->tc = SPL_TC_FAST;
    m->dt = dt_s;
    m->ms_fast = LIN_FLOOR;
    m->ms_slow = LIN_FLOOR;
    m->ms_z = LIN_FLOOR;
    m->pk_db = SPL_DB_NONE;
    m->pk_prev = SPL_DB_NONE;
    m->rearm_ms = 0;
    m->warmup = 12;               // 约 1.5 s，避开 ES8311 使能时的爆音
    for (int b = 0; b < SPL_BANDS; b++) {
        m->band_ms[b] = LIN_FLOOR;
        m->band_db[b] = SPL_DB_NONE;
        m->band_peak_db[b] = SPL_DB_NONE;
    }
}

void spl_meter_reset_peak(spl_meter_t *m) {
    // 峰值清零后从"当前看到的读数"重新开始，而不是掉到地板
    const float cur = lin_to_db((m->tc == SPL_TC_SLOW) ? m->ms_slow : m->ms_fast);
    m->pk_db = cur;
    m->pk_prev = cur;
    m->pk_age = 255;
    for (int b = 0; b < SPL_BANDS; b++) m->band_peak_db[b] = m->band_db[b];
}

void spl_meter_reset_leq(spl_meter_t *m) {
    m->leq_sum = 0.0;
    m->leq_count = 0;
}

void spl_meter_mask_key(spl_meter_t *m) {
    if (m->pk_age <= 4) m->pk_db = m->pk_prev;   // 撤回"刚被按键顶上去"的那一下
    m->clipped = false;                          // 当帧的削顶也是这一下造成的，一并撤掉
    m->mute = 3;                                 // 之后约 0.4 s 不受按键声影响
    m->key_armed = 3;                            // 咔哒可能落在待处理的那一帧里
}

void spl_meter_frame(spl_meter_t *m, const int32_t *x, int n) {
    if (n != m->dsp.n) n = m->dsp.n;

    spl_frame_t f;
    spl_dsp_frame(&m->dsp, x, &f);

    // 削顶、真峰值、直流偏置在同一次扫描里拿到：
    // PK 要的是瞬时最大值（不是平滑后的读数）；直流偏置必须从 RMS 里去掉，
    // 否则 ES8311 几十 LSB 的偏置会被当成声压，安静的房间里读数也压不下去。
    const int sat = f.sat, vmax = f.vmax;
    // 一个 1 ms 的咔哒就是 32 个满幅样本，所以门槛不能再低；
    // 真正过载是靠"持续几十个样本贴顶"来判断的，单点毛刺不算。
    m->clipped = (!m->mute) && (sat > 8);

    // ---- 按键咔哒：只污染 1~2 个 16 ms 子块，特征极稳定 ----
    // 现场实测（键帽与麦克风相距 10~20 mm）：峰值 9255…32768、贴顶样本 0~12 个、
    // 突起 21~25 dB，而环境里最响的瞬态（桌面敲击/人声）峰值只有 2500…4645。
    // 所以判据以【波形形状】为主：单子块突起 + 峰值过 −12 dBFS + 贴顶样本很少。
    // 不再依赖"按键事件布窗"——事件要晚 40 ms 才上报，咔哒若落在一帧末尾，
    // 那一帧在事件到达前就算完了（实测 6 次只盖住 2 次）。事件只用来放宽门槛。
    bool key_click = false;
    {
        int imax = 0;
        for (int i = 1; i < SPL_SUB; i++) if (f.sub_db[i] > f.sub_db[imax]) imax = i;
        float o[SPL_SUB - 1];
        for (int i = 0, k = 0; i < SPL_SUB; i++) if (i != imax) o[k++] = f.sub_db[i];
        for (int a = 1; a < SPL_SUB - 1; a++) {           // 7 个元素插入排序取中值
            const float v = o[a];
            int b = a - 1;
            while (b >= 0 && o[b] > v) { o[b + 1] = o[b]; b--; }
            o[b + 1] = v;
        }
        const float med = o[(SPL_SUB - 1) / 2];
        const bool armed = m->key_armed > 0;
        if (armed) m->key_armed--;
        // 硬按的咔哒会在主块后面拖一个余振块（实测 #2=−15.7、#3=−21.1），
        // 只顶替主块仍留下 +15 dB 的帧能量，所以把突起 ≥8 dB 的块一起抹平。
        const bool shape = (vmax >= 8000) && (sat <= 40) && (f.sub_db[imax] - med >= 12.0f);
        const bool near = armed && (sat <= 40) && (f.sub_db[imax] - med >= 10.0f);
        if (shape || near) {
            key_click = true;
            for (int b = 0; b < SPL_SUB; b++)
                if (f.sub_db[b] - med >= 8.0f) f.sub_db[b] = med;
        }
    }
    m->key_click = key_click;
    if (key_click) m->clipped = false;   // 这一帧的"贴顶"就是咔哒本身，不报削顶

    // 计权总量：用频谱形状算修正，绝对电平仍锚在时域 RMS，
    // 这样"1 kHz 纯音不掉""白噪声按 A 计权掉几 dB"都能自然得到，
    // 不依赖 FFT 幅度与实际电压之间的常数。
    // 计权系数来自 dsp：每段是"按该段内每个 bin 自己的频率"算出来的修正，
    // 不再是"整段套中心频率"那一刀切。
    // 计权修正按【全谱】算，不按画出来的 51 段。总电平来自时域 RMS，覆盖 0~16 kHz；
    // 只按 50 Hz~16 kHz 那 51 段算的话，50 Hz 以下的能量会按 0 dB（Z 计权）混进去——
    // 消声室、交通噪声、空调这类低频占优的场合，A 会虚高好几 dB。
    m->lf_db = (f.lf_dbfs > SPL_DB_NONE + 1.0f) ? f.lf_dbfs + m->cal_db : SPL_DB_NONE;

    float wcorr = 0.0f, wcorr_c = 0.0f;
    if (key_click) {
        wcorr = m->wcorr_last;
        wcorr_c = m->wcorr_c_last;
    } else {
        if (m->weight == SPL_WEIGHT_A)      wcorr = f.spec_wdb_a;
        else if (m->weight == SPL_WEIGHT_C) wcorr = f.spec_wdb_c;
        wcorr_c = f.spec_wdb_c;
        m->wcorr_last = wcorr;
        m->wcorr_c_last = wcorr_c;
    }

    // ---- 电平：16 ms 子块 → 能量域一阶滤波（IEC 时间计权）----
    // 子块 RMS 已由 spl_dsp_frame 在同一次扫描里算好（去直流后的 dBFS），
    // 这里只做 8 次指数滤波，不再重复扫 4096 个样本。
    const int nsub = SPL_SUB;
    const int len = n / nsub;
    const float adt = (float)len / (float)m->dsp.fs;
    const float a_f = spl_exp_alpha(adt, TAU_FAST);
    const float a_s = spl_exp_alpha(adt, TAU_SLOW);
    for (int s = 0; s < nsub; s++) {
        const float dbfs = f.sub_db[s];
        const float pf = db_to_lin(dbfs + m->cal_db + wcorr);
        const float pz = db_to_lin(dbfs + m->cal_db);

        m->ms_fast += (pf - m->ms_fast) * a_f;
        m->ms_slow += (pf - m->ms_slow) * a_s;
        m->ms_z += (pz - m->ms_z) * a_f;

        // Leq：能量平均，与当前选的是 Fast 还是 Slow 无关（预热期不计入）
        if (!m->warmup) {
            m->leq_sum += (double)pf;
            m->leq_count++;
        }
    }

    // ---- 真峰值：本帧样本最大值（瞬时），按 C 计权修正 ----
    const float pk_dbfs = (vmax > 0) ? 20.0f * log10f((float)vmax / 32768.0f) : SPL_DB_NONE;
    // 真峰值 Lpk 按 IEC 61672 固定用 C 计权，不随显示的计权档位变化
    const float pk = pk_dbfs + m->cal_db + wcorr_c;
    if (!m->warmup && !m->mute && !key_click && pk > m->pk_db) {
        m->pk_prev = m->pk_db;
        m->pk_db = pk;
        m->pk_age = 0;
    } else if (m->pk_age < 255) {
        m->pk_age++;
    }

    // ---- 频段：加校准与中心频率计权，按帧走 Fast 平滑（能量域）----
    // 咔哒帧的整帧频谱都被宽带脉冲污染，这一帧干脆不更新曲线与峰值，
    // 让图像停在上一有效帧（128 ms），比让它抽一下再回落要干净。
    if (!key_click) {
    const float a_bf = spl_exp_alpha(m->dt, TAU_FAST);
    for (int b = 0; b < SPL_BANDS; b++) {
        float lin;
        if (f.band_db[b] <= SPL_DB_NONE + 1.0f) {
            lin = LIN_FLOOR;
        } else {
            // Z 档曲线不加减权；A/C 各自用逐 bin 计权值
            const float wdb = (m->weight == SPL_WEIGHT_A) ? f.band_wdb_a[b]
                            : (m->weight == SPL_WEIGHT_C) ? f.band_wdb_c[b] : 0.0f;
            lin = db_to_lin(f.band_db[b] + m->cal_db + wdb);
            if (lin < LIN_FLOOR) lin = LIN_FLOOR;
            if (lin > 1e14f) lin = 1e14f;
        }
        m->band_ms[b] += (lin - m->band_ms[b]) * a_bf;
        m->band_db[b] = lin_to_db(m->band_ms[b]);
        if (m->band_db[b] > m->band_peak_db[b]) m->band_peak_db[b] = m->band_db[b];
    }

    // ---- 峰值频率：在"已经计权、已经平滑"的曲线上选最高的段，再在段内做 bin 级细化 ----
    // 界面上标出来的频率必须落在曲线峰值上，不能用未计权的原始谱去选。
    int tb = 0;
    for (int b = 1; b < SPL_BANDS; b++) {
        if (m->band_db[b] > m->band_db[tb]) tb = b;
    }
    m->peak_band = tb;
    float peak_hz = 0.0f;
    if (m->band_db[tb] > -85.0f) {
        int klo = m->dsp.band_lo[tb];
        int khi = m->dsp.band_hi[tb];
        if (klo < 2) klo = 2;
        if (khi > m->dsp.n / 2 - 2) khi = m->dsp.n / 2 - 2;
        int kmax = klo;
        int64_t pmax = -1;
        for (int k = klo; k <= khi; k++) {
            const int64_t p = spl_dsp_bin_power(&m->dsp, k);
            if (p > pmax) { pmax = p; kmax = k; }
        }
        const float bin_hz = (float)m->dsp.fs / (float)m->dsp.n;
        // 对数幅度三点抛物线：Hann 主瓣近似高斯，插值误差 < 0.05 bin
        const float la = 10.0f * log10f((float)spl_dsp_bin_power(&m->dsp, kmax - 1) + 1e-3f);
        const float lb = 10.0f * log10f((float)spl_dsp_bin_power(&m->dsp, kmax) + 1e-3f);
        const float lc = 10.0f * log10f((float)spl_dsp_bin_power(&m->dsp, kmax + 1) + 1e-3f);
        const float den = la - 2.0f * lb + lc;
        float d = (fabsf(den) > 1e-6f) ? 0.5f * (la - lc) / den : 0.0f;
        if (d > 0.5f) d = 0.5f;
        if (d < -0.5f) d = -0.5f;
        peak_hz = ((float)kmax + d) * bin_hz;
    }

    // 频率平滑：噪声的峰是平的，相邻段轮流领先会让数字乱跳；
    // 只要新值和旧值在同一个 1/3 倍频程附近就慢跟随，跳太远直接换。
    if (peak_hz > 0.0f) {
        if (m->peak_hz > 0.0f && fabsf(log2f(peak_hz / m->peak_hz)) < 0.34f) {
            peak_hz = m->peak_hz + (peak_hz - m->peak_hz) * 0.25f;
        }
        m->peak_hz = peak_hz;
    } else {
        m->peak_hz = 0.0f;
    }

    }   // !key_click

    // ---- 峰值自动重新武装 ----
    // 声级计上的"最大值保持"最好在事件结束后自己回到零点，否则每次都要伸手
    // 按键清零，而按键本身那一下会被峰值记住、把下一次测量污染掉。
    // 判据：当前电平比保持的峰值低 20 dB 以上，且持续 3 秒 —— 说明上一声事件
    // 已经过去了。清 PK 值和频谱峰值包络，Leq 不动（它是有意的时间积分）。
    if (m->pk_db > SPL_DB_NONE + 1.0f) {
        const float lvl = lin_to_db(m->ms_fast);
        if (lvl < m->pk_db - 20.0f) {
            m->rearm_ms = (uint16_t)(m->rearm_ms + (uint16_t)(m->dt * 1000.0f));
            if (m->rearm_ms >= 3000) {
                m->pk_db = SPL_DB_NONE;
                m->pk_prev = SPL_DB_NONE;
                m->pk_age = 0;
                for (int b = 0; b < SPL_BANDS; b++) m->band_peak_db[b] = m->band_db[b];
                m->rearm_ms = 0;
            }
        } else {
            m->rearm_ms = 0;
        }
    } else {
        m->rearm_ms = 0;
    }

    if (m->warmup) m->warmup--;
    if (m->mute) m->mute--;
}

void spl_meter_snapshot(const spl_meter_t *m, spl_snapshot_t *out) {
    out->spl = lin_to_db((m->tc == SPL_TC_SLOW) ? m->ms_slow : m->ms_fast);
    out->spl_z = lin_to_db(m->ms_z);
    out->peak = m->pk_db;
    out->leq = (m->leq_count > 0)
                   ? lin_to_db((float)(m->leq_sum / (double)m->leq_count))
                   : out->spl;
    out->lf_db = m->lf_db;
    out->peak_hz = m->peak_hz;
    out->peak_band = m->peak_band;
    out->rms_dbfs = out->spl_z - m->cal_db;
    out->clipped = m->clipped;
    memcpy(out->band_db, m->band_db, sizeof(out->band_db));
    memcpy(out->band_peak_db, m->band_peak_db, sizeof(out->band_peak_db));
}