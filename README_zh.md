# MicroOPN

[English](README.md)

一个轻量级、全整数运算的 C99 实现，包含 **Yamaha YM2612 (OPN2)** FM 合成器、**TI SN76489 (PSG)** 音源芯片以及流式 **VGM** 播放引擎。合成核心完全不使用浮点运算与动态内存分配。

## 特性

- **YM2612 (OPN2)**：6 个 FM 通道（每通道 4 算子、8 种算法、自反馈、LFO、立体声声像）、通道 3 特殊模式，以及支持可选线性插值的通道 6 DAC 模式。
- **SN76489 (PSG)**：3 个方波音调通道与 1 个噪声通道（16 位 LFSR，支持周期/白噪声及 Tone 2 关联速率）。
- **VGM 播放器**：直接从 ROM/RAM 缓冲区零拷贝播放，支持单/双芯片（最多 2× YM2612 + 2× SN76489）、`0x67` PCM 数据块、`0x80`–`0x8F` / `0x90`–`0x95` DAC 流控制与自动循环。

## 编译期配置

可通过编译器 `-D` 参数或在包含头文件前定义以下宏进行配置（详见 `include/micro_opn_config.h`）：

| 宏 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `MICRO_OPN_HAS_HW_MUL` | `1` | `1` 使用硬件乘法器；`0` 使用移位相加回退实现。 |
| `MICRO_OPN_HAS_HW_DIV` | `1` | `1` 使用硬件除法器；`0` 使用倒数查找表、移位及内联二进制除法。 |
| `MICRO_OPN_LUT_IN_RAM` | `0` | `0` 将热路径查找表放在 Flash（`.rodata`）；`1` 放在 SRAM（`.data`）。 |
| `MICRO_OPN_HOT_LUT_ATTR` | 自动 | `MICRO_OPN_LUT_IN_RAM == 1` 时的自定义段属性（ESP-IDF 默认 `DRAM_ATTR`，GCC 默认 `.data`）。 |
| `MICRO_OPN_OP_ALGO` | `MICRO_OPN_OP_ALGO_LUT` (`0`) | `0` 使用对数正弦/指数查找表；`1`（`MICRO_OPN_OP_ALGO_POLY`）使用无查找表多项式近似（要求 `MICRO_OPN_HAS_HW_MUL == 1`）。 |

## 快速开始

```bash
make   # 构建 bin/vgmplayer（依赖 SDL2）与 bin/vgm2wav
./bin/vgm2wav input.vgm output.wav 30 [-i]
./bin/vgmplayer input.vgm [-r sample_rate] [-i] [--scale 1..4] [--scope]
```

## 示例

```c
#include "micro_vgm.h"

static MicroVGM player;

void audio_init(const uint8_t *vgm_buf, uint32_t vgm_size) {
    if (micro_vgm_init(&player, vgm_buf, vgm_size, 44100) == 0) {
        micro_vgm_set_loop(&player, 1);
    }
}

void audio_fill(int16_t *pcm_lr, size_t frames) {
    size_t n = micro_vgm_render_interleaved(&player, pcm_lr, frames);
    for (size_t i = n; i < frames; i++) {
        pcm_lr[i * 2]     = 0;
        pcm_lr[i * 2 + 1] = 0;
    }
}
```

## API 概览

### VGM 播放器（`include/micro_vgm.h`）

| 函数 | 说明 |
| :--- | :--- |
| `micro_vgm_init(player, data, size, rate)` | 从 VGM 缓冲区和输出采样率初始化播放器，成功返回 `0`。 |
| `micro_vgm_restart(player)` | 将播放进度与芯片状态重置到曲目开头。 |
| `micro_vgm_set_loop(player, enabled)` | 启用（`1`）或禁用（`0`）自动循环播放。 |
| `micro_vgm_set_pcm_interpolation(player, enabled)` / `micro_vgm_get_pcm_interpolation(player)` | 设置或查询 PCM 线性插值状态。 |
| `micro_vgm_render_sample(player, &l, &r)` | 渲染一对立体声采样；播放中返回 `1`，结束返回 `0`。 |
| `micro_vgm_render(player, l_buf, r_buf, n)` | 渲染 `n` 个立体声采样到独立的左右声道缓冲区。 |
| `micro_vgm_render_interleaved(player, buf, n)` | 渲染 `n` 对立体声采样到交错 `[L, R, ...]` 缓冲区。 |
| `micro_vgm_get_info(player, &info)` / `micro_vgm_get_playback_status(player, &status)` | 查询 VGM 文件头元数据与运行时播放状态。 |
| `micro_vgm_get_opn2(player)` / `micro_vgm_get_opn2_ex(player, idx)` | 获取主芯片或指定索引（`0`/`1`）的 `MicroOPN2` 实例。 |
| `micro_vgm_get_sn76489(player)` / `micro_vgm_get_sn76489_ex(player, idx)` | 获取主芯片或指定索引（`0`/`1`）的 `MicroSN76489` 实例。 |
| `micro_vgm_set_event_hook(player, hook, data)` | 注册循环 / 结束事件回调函数。 |
| `micro_vgm_set_reg_write_hook(player, hook, data)` | 注册所有芯片寄存器写入的监控回调。 |

### YM2612 / OPN2（`include/micro_opn2.h`）

| 函数 | 说明 |
| :--- | :--- |
| `micro_opn2_init(ctx, clock, rate)` / `micro_opn2_reset(ctx)` / `micro_opn2_set_rate(ctx, clock, rate)` | 初始化、复位或更新主时钟与输出采样率。 |
| `micro_opn2_write_p0(ctx, reg, val)` / `micro_opn2_write_p1(ctx, reg, val)` / `micro_opn2_write(ctx, port, reg, val)` | 向 Port 0、Port 1 或指定端口写入寄存器。 |
| `micro_opn2_render_sample(ctx, &l, &r)` | 合成一对 16 位有符号立体声采样。 |
| `micro_opn2_render_stereo(ctx, l_buf, r_buf, n)` | 渲染 `n` 个立体声采样到独立的左右声道缓冲区。 |
| `micro_opn2_render_interleaved(ctx, buf, n)` | 渲染 `n` 对立体声采样到交错 `[L, R, ...]` 缓冲区。 |
| `micro_opn2_read_reg(ctx, port, reg)` | 读取指定端口的影子寄存器值。 |
| `micro_opn2_get_channel_info(ctx, ch, &info)` / `micro_opn2_get_operator_info(ctx, ch, op, &info)` | 查询通道（`0..5`）或算子（`0..3`）的运行时状态。 |
| `micro_opn2_get_dac_info(ctx, &en, &sample)` | 查询通道 6 DAC 启用状态与当前采样值。 |
| `micro_opn2_set_dac_interpolation(ctx, enabled)` / `micro_opn2_get_dac_interpolation(ctx)` | 设置或查询 DAC 线性插值状态。 |
| `micro_opn2_set_reg_hook(ctx, hook, data)` | 注册寄存器写入回调。 |

### SN76489 / PSG（`include/micro_sn76489.h`）

| 函数 | 说明 |
| :--- | :--- |
| `micro_sn76489_init(ctx, clock, rate)` / `micro_sn76489_reset(ctx)` / `micro_sn76489_set_rate(ctx, clock, rate)` | 初始化、复位或更新主时钟与输出采样率。 |
| `micro_sn76489_write(ctx, data)` | 写入命令或数据字节。 |
| `micro_sn76489_render_sample(ctx)` | 合成一个 16 位有符号单声道采样。 |
| `micro_sn76489_render_mono(ctx, buf, n)` | 渲染 `n` 个单声道采样到 `buf`。 |
| `micro_sn76489_render_stereo(ctx, l_buf, r_buf, n, additive)` | 将 `n` 个采样等幅渲染到左右声道缓冲区（覆盖或累加）。 |
| `micro_sn76489_get_channel_info(ctx, ch, &period, &vol, &pol)` | 查询音调通道（`0..2`）的周期、音量与极性。 |
| `micro_sn76489_get_noise_info(ctx, &rate, &mode, &lfsr, &vol)` | 查询噪声通道速率、模式、LFSR 状态与音量。 |
| `micro_sn76489_set_write_hook(ctx, hook, data)` | 注册字节写入回调。 |

## 许可证

基于 [MIT License](https://opensource.org/licenses/MIT) 发布（`SPDX-License-Identifier: MIT`）。
