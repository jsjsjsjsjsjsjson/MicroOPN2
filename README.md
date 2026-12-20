# MicroOPN

[中文](README_zh.md)

A lightweight, all-integer C99 implementation of the **Yamaha YM2612 (OPN2)** FM synthesizer, **TI SN76489 (PSG)** sound chip, and a streaming **VGM** player engine. It uses zero floating-point arithmetic and zero dynamic memory allocation in the synthesis cores.

## Features

- **YM2612 (OPN2)**: 6 FM channels (4 operators, 8 algorithms, feedback, LFO, stereo panning), Channel 3 special mode, and Channel 6 DAC mode with optional linear interpolation.
- **SN76489 (PSG)**: 3 square-wave tone channels and 1 noise channel (16-bit LFSR, periodic/white noise, Tone 2-linked rate).
- **VGM Player**: Zero-copy playback from a ROM/RAM buffer, single/dual-chip support (up to 2× YM2612 + 2× SN76489), `0x67` PCM data blocks, `0x80`–`0x8F` / `0x90`–`0x95` DAC streaming, and looping.

## Compile-Time Configuration

Override via compiler `-D` flags or by defining them before including the headers (see `include/micro_opn_config.h`):

| Macro | Default | Description |
| :--- | :---: | :--- |
| `MICRO_OPN_HAS_HW_MUL` | `1` | `1` uses hardware multiply; `0` uses shift-add fallbacks. |
| `MICRO_OPN_HAS_HW_DIV` | `1` | `1` uses hardware division; `0` uses reciprocal LUTs, shifts, and inline binary division. |
| `MICRO_OPN_LUT_IN_RAM` | `0` | `0` places hot-path LUTs in Flash (`.rodata`); `1` places them in SRAM (`.data`). |
| `MICRO_OPN_HOT_LUT_ATTR` | auto | Custom section attribute when `MICRO_OPN_LUT_IN_RAM == 1` (defaults to `DRAM_ATTR` on ESP-IDF, `.data` on GCC). |
| `MICRO_OPN_OP_ALGO` | `MICRO_OPN_OP_ALGO_LUT` (`0`) | `0` uses log-sine/exp LUTs; `1` (`MICRO_OPN_OP_ALGO_POLY`) uses a LUT-free polynomial approximation (requires `MICRO_OPN_HAS_HW_MUL == 1`). |

## Quick Start

```bash
make   # Builds bin/vgmplayer (requires SDL2) and bin/vgm2wav
./bin/vgm2wav input.vgm output.wav 30 [-i]
./bin/vgmplayer input.vgm [-r sample_rate] [-i] [--scale 1..4] [--scope]
```

## Example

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

## API Overview

### VGM Player (`include/micro_vgm.h`)

| Function | Description |
| :--- | :--- |
| `micro_vgm_init(player, data, size, rate)` | Initialize player from a VGM buffer and output sample rate. Returns `0` on success. |
| `micro_vgm_restart(player)` | Reset playback and chip states to the start of the track. |
| `micro_vgm_set_loop(player, enabled)` | Enable (`1`) or disable (`0`) automatic looping. |
| `micro_vgm_set_pcm_interpolation(player, enabled)` / `micro_vgm_get_pcm_interpolation(player)` | Set or query PCM linear interpolation state. |
| `micro_vgm_render_sample(player, &l, &r)` | Render one stereo sample pair. Returns `1` while playing, `0` if ended. |
| `micro_vgm_render(player, l_buf, r_buf, n)` | Render `n` stereo samples into separate left/right buffers. |
| `micro_vgm_render_interleaved(player, buf, n)` | Render `n` stereo sample pairs into an interleaved `[L, R, ...]` buffer. |
| `micro_vgm_get_info(player, &info)` / `micro_vgm_get_playback_status(player, &status)` | Query parsed VGM header metadata and runtime playback status. |
| `micro_vgm_get_opn2(player)` / `micro_vgm_get_opn2_ex(player, idx)` | Access primary or indexed (`0`/`1`) `MicroOPN2` instance. |
| `micro_vgm_get_sn76489(player)` / `micro_vgm_get_sn76489_ex(player, idx)` | Access primary or indexed (`0`/`1`) `MicroSN76489` instance. |
| `micro_vgm_set_event_hook(player, hook, data)` | Register callback for loop / end events. |
| `micro_vgm_set_reg_write_hook(player, hook, data)` | Register callback for all chip register writes. |

### YM2612 / OPN2 (`include/micro_opn2.h`)

| Function | Description |
| :--- | :--- |
| `micro_opn2_init(ctx, clock, rate)` / `micro_opn2_reset(ctx)` / `micro_opn2_set_rate(ctx, clock, rate)` | Initialize, reset, or update clock and output sample rate. |
| `micro_opn2_write_p0(ctx, reg, val)` / `micro_opn2_write_p1(ctx, reg, val)` / `micro_opn2_write(ctx, port, reg, val)` | Write a register on Port 0, Port 1, or the selected port. |
| `micro_opn2_render_sample(ctx, &l, &r)` | Synthesize one 16-bit signed stereo sample pair. |
| `micro_opn2_render_stereo(ctx, l_buf, r_buf, n)` | Render `n` stereo samples into separate left/right buffers. |
| `micro_opn2_render_interleaved(ctx, buf, n)` | Render `n` stereo sample pairs into an interleaved `[L, R, ...]` buffer. |
| `micro_opn2_read_reg(ctx, port, reg)` | Read back a shadow register value. |
| `micro_opn2_get_channel_info(ctx, ch, &info)` / `micro_opn2_get_operator_info(ctx, ch, op, &info)` | Query runtime channel (`0..5`) or operator (`0..3`) state. |
| `micro_opn2_get_dac_info(ctx, &en, &sample)` | Query Channel 6 DAC enable flag and current sample. |
| `micro_opn2_set_dac_interpolation(ctx, enabled)` / `micro_opn2_get_dac_interpolation(ctx)` | Set or query DAC linear interpolation. |
| `micro_opn2_set_reg_hook(ctx, hook, data)` | Register callback for register writes. |

### SN76489 / PSG (`include/micro_sn76489.h`)

| Function | Description |
| :--- | :--- |
| `micro_sn76489_init(ctx, clock, rate)` / `micro_sn76489_reset(ctx)` / `micro_sn76489_set_rate(ctx, clock, rate)` | Initialize, reset, or update clock and output sample rate. |
| `micro_sn76489_write(ctx, data)` | Write a command or data byte. |
| `micro_sn76489_render_sample(ctx)` | Synthesize one 16-bit signed mono sample. |
| `micro_sn76489_render_mono(ctx, buf, n)` | Render `n` mono samples into `buf`. |
| `micro_sn76489_render_stereo(ctx, l_buf, r_buf, n, additive)` | Render `n` samples equally into left/right buffers (overwrite or add). |
| `micro_sn76489_get_channel_info(ctx, ch, &period, &vol, &pol)` | Query tone channel (`0..2`) period, volume, and polarity. |
| `micro_sn76489_get_noise_info(ctx, &rate, &mode, &lfsr, &vol)` | Query noise rate, mode, LFSR state, and volume. |
| `micro_sn76489_set_write_hook(ctx, hook, data)` | Register callback for byte writes. |

## License

Released under the [MIT License](https://opensource.org/licenses/MIT) (`SPDX-License-Identifier: MIT`).
