#pragma once
// 麦克风 PGA 增益（dB）。0 dB = 最大量程（满幅约 134 dB SPL），
// 但 94 dB 声压只有 1% 满幅，离 ADC 底噪很近，安静环境的本底会被 ADC 噪声顶住。
// 每提高 20 dB，本底约下降 20 dB，量程上限相应下降 20 dB。
#define SPL_MIC_PGA_DB 0.0f
