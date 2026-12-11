# 分贝计 · AI Passport 声级计玩法

把 AI Passport 变成一台随手可用的噪声观察仪：实时声压级、峰值 PK、等效声级 LEQ、50 Hz–16 kHz 实时频谱与峰值频率标注，支持 A/C/Z 计权与 FAST/SLOW 时间响应。

> 本玩法为玩具级参考工具，读数未经计量校准，不能作为标准声级计，也不可用于法定、安全或职业健康相关的测量。

## 界面预览

真机 240×320 圆屏直出，等比放大 2 倍，顶栏显示电池电压与两位小数电量（如 `4.13V 97.18%`）。校准态图中底部 0 dB 处那条绿色横线不是渲染残留：该版本进校准态时把曲线各点压到 0 dB 行再重绘，属于当时的已知显示行为，不影响判读。

| A 计权 · FAST | C 计权 · FAST | Z 计权 · FAST |
| --- | --- | --- |
| ![](screenshots/01-A-fast.png) | ![](screenshots/02-C-fast.png) | ![](screenshots/03-Z-fast.png) |

| A 计权 · SLOW | HOLD 冻结 | 校准态 |
| --- | --- | --- |
| ![](screenshots/04-A-slow.png) | ![](screenshots/05-A-hold.png) | ![](screenshots/06-calibrate.png) |

## 玩法

- 中间大数字：实时声压级（默认 A 计权、FAST）
- 左侧卡片：PK 测量段峰值、LEQ 等效声级；安静下来后 PK 自动重置
- 下方频谱：51 段 50 Hz–16 kHz，最高点标出峰值频率
- 上键短按切 A/C/Z 计权，下键短按切 FAST/SLOW
- OK 短按 HOLD 冻结画面；长按上键清零 PK/LEQ；长按下键切背光（100/60/30%）；长按 OK 进入校准态，上/下键 ±0.5 dB 微调
- 顶栏显示电池电压与两位小数电量（如 `4.13V 97.18%`），与 HOLD/CLIP 徽标不重叠
- 无需配网，离线运行

## 构建

本工程是 ESP-IDF 工程，硬件与 BSP 沿用 FoloToy 官方 AI Passport 模板。

```bash
cd ~/esp-idf
export IDF_PYTHON_ENV_PATH=<你的 idf5.5 python env>
source ./export.sh
cd <本仓库>
idf.py set-target esp32c3
idf.py build
```

只刷应用分区：

```bash
python -m esptool --chip esp32c3 -p <端口> -b 460800 write_flash 0x10000 build/FoloToy-AI-Passport.bin
```

整片（给社区发布/网页刷机用）：

```bash
cd build
python -m esptool --chip esp32c3 merge_bin -o <out>.bin \
  --flash_mode dio --flash_size 8MB --flash_freq 80m \
  0x0 bootloader/bootloader.bin 0x8000 partition_table/partition-table.bin \
  0x10000 FoloToy-AI-Passport.bin
```

## 实现要点

- `main/spl_dsp.c`：24 bit 采集 → 加窗 FFT（4096 点，128 ms）→ 频谱域逐 bin A/C 计权修正 → 51 段 1/6 倍频程电平（50 Hz–16 kHz）+ 峰值频率插值；时域 RMS 与各段电平的 dBFS 口径一致。段表按 `round(6·log2(f/50))` 让每个 bin 就近归属，不重不漏（早期版本用 1/12 倍频程的 ceil/floor 边界并在 32 kHz 下留下 13 处重复、14 处漏 bin，落在那里的纯音会在曲线上消失）
- `main/spl_meter.c`：时域 RMS → FAST/SLOW 指数时间计权 → 峰值保持与 Leq 能量平均
- `main/app_spl.c`：LVGL 界面、三键交互、HOLD、校准态、电量/电压显示；运行期日志仅在主机连接时输出（脱离 USB 供电时写控制台会堵住 UI 任务）；峰值频率标签用 50% 透明底色贴在峰点上方，避免遮住峰两侧的曲线
- `components/bsp`：板级驱动，含 `bsp_battery_soc_centi()`（CW2017 SOC 低字节按 1/256% 换算到 0.01%）
- 采集循环前 10 帧只读不统计，第 10 帧清一次 PK/LEQ，避开 codec 起流的爆音

## 已知限制

以下几条都是明确的取舍，不是待修的缺陷；列出来是为了不让人把读数当成仪表级结果。

**频率分辨率的边界（4096 点 @ 32 kHz，每个 bin 7.8 Hz）**

- 50 Hz 那一段的 1/6 倍频程带宽只有约 5.8 Hz，比一个 bin 还窄。段表把 46.9 Hz 那根线归给它，所以该段实际反映的是 46.9 Hz（低于段中心半个刻度），只有趋势意义。
- 50–71 Hz 每段基本只有 1 个 bin。Hann 窗的主瓣约 4 个 bin 宽，一个纯音的能量必然分散到相邻 2–3 段，单段读数低于真实带内电平。三段能量之和是准的（实测 54.7 Hz 纯音三和与总 RMS 差 0.00 dB），但别盯着单段看。
- 要真正改善需要 8192 点，代价是帧长 256 ms 且 CPU 与内存翻倍，本板不做。

**计权修正的时间粒度**

- A/C 计权的修正量按**整帧（128 ms）的频谱形状**算出，再套到这帧里的 8 个 16 ms 子块上。稳态噪声没有影响；128 ms 内如果频谱形状剧变（前段低频轰鸣、后段高频嘶声），A 计权读数会有几 dB 偏差。要根治得每个子块各做一次 FFT，8 倍算力，不做。

**频谱曲线固定用 FAST 平滑**

- 切到 SLOW 时，主读数按 1 s 时间常数走，但频谱曲线仍然按 125 ms 平滑。这是 1/3 倍频程分析仪的常见做法（曲线要跟手），但看到 "SLOW" 时要知道只有数字变慢，曲线没变。

**按键咔哒抑制的适用条件**

- 判据是 `峰值 ≥ −12 dBFS && 贴顶样本 ≤ 40 && 主子块比中值高 ≥ 12 dB`，用“波形形状”识别吱哒并把它抹平。这三个门槛是在键帽与麦克风相距 10–20 mm、环境瞬态峰值不超过 −22 dBFS 的条件下标定的。换到 90 dB 以上的嘈杂环境，真实的短促响声可能同时满足条件而被当成咔哒抹掉，读数会偏低。

**其他**

- 上电/关机时扬声器有轻微“啵”声：实测为功放/电源的上电与断电瞬态（codec 初始化推迟 10 s 时该声仍出现在亮屏之前），功放常使能、电源键独立控制硬件电源，固件层无着力点；硬件侧可给功放 SD/EN 加下拉并用 RC 延后使能
- 电量显示来自 CW2017 的估算，满充学习走不完时读数停在 96–98%，不做 100% 修正
- 峰值在“当前电平比保持值低 20 dB 且持续 3 s”后自动回零，所以安静环境下的 PK 语义是“最近一次事件的最大值”，不是上电以来的历史最大
- 读数未经计量校准，仅玩具级参考

## 许可

随仓库内 `LICENSE`。硬件与板级模板版权归 FoloToy 官方工程。