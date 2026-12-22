// Real-time MicroOPN VGM player with grayscale SDL2 tracker visualizer.
// SPDX-License-Identifier: MIT

#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <signal.h>
#include <errno.h>

#if defined(HAVE_SDL2) && (HAVE_SDL2 == 1)
#define SDL_MAIN_HANDLED
#include <SDL.h>
#endif

#include "Adafruit_GFX.h"
#include "rismol_3_5.h"
#include "rismol_5_7.h"
#include "micro_vgm.h"
#include "micro_pgm.h"

// Unified VGM / PGM (6502) player wrapper
typedef struct {
    int is_pgm;
    MicroVGM vgm;
    MicroPGM *pgm;
    uint8_t loop_enabled;
    uint8_t pcm_interp_enabled;
    uint8_t ended;
    uint32_t samples_rendered;
    uint32_t total_samples;
} PlayerWrap;

static inline MicroOPN2 *pw_get_opn2_ex(PlayerWrap *pw, uint8_t idx) {
    return pw->is_pgm ? micro_pgm_get_opn2_ex(pw->pgm, idx) : micro_vgm_get_opn2_ex(&pw->vgm, idx);
}

static inline MicroSN76489 *pw_get_sn_ex(PlayerWrap *pw, uint8_t idx) {
    return pw->is_pgm ? micro_pgm_get_sn76489_ex(pw->pgm, idx) : micro_vgm_get_sn76489_ex(&pw->vgm, idx);
}

static inline void pw_get_info(const PlayerWrap *pw, MicroVGMInfo *out) {
    memset(out, 0, sizeof(*out));
    if (pw->is_pgm) {
        MicroPGMInfo pi;
        micro_pgm_get_info(pw->pgm, &pi);
        out->version = pi.version;
        out->sn76489_clock = pi.sn76489_clock;
        out->ym2612_clock = pi.ym2612_clock;
        out->total_samples = pi.total_samples;
        out->loop_samples = pi.loop_samples;
        out->rate_hz = pi.frame_samples ? (44100U / pi.frame_samples) : 60U;
        out->data_size = pi.file_size;
        out->opn2_count = pi.opn2_count;
        out->sn76489_count = pi.sn76489_count;
    } else {
        micro_vgm_get_info(&pw->vgm, out);
    }
}

static inline void pw_get_status(const PlayerWrap *pw, MicroVGMPlaybackStatus *out) {
    memset(out, 0, sizeof(*out));
    if (pw->is_pgm) {
        MicroPGMPlaybackStatus ps;
        micro_pgm_get_playback_status(pw->pgm, &ps);
        out->current_sample = ps.current_sample;
        out->total_samples = ps.total_samples;
        out->loop_count = ps.loop_count;
        out->is_ended = ps.is_ended;
        out->dac_stream_active = ps.dac_stream_active;
        out->dac_stream_freq = ps.dac_stream_freq;
    } else {
        micro_vgm_get_playback_status(&pw->vgm, out);
    }
}

static inline void pw_sync(PlayerWrap *pw) {
    if (pw->is_pgm) {
        MicroPGMPlaybackStatus ps;
        micro_pgm_get_playback_status(pw->pgm, &ps);
        pw->ended = ps.is_ended;
        pw->samples_rendered = ps.current_sample;
    } else {
        pw->ended = pw->vgm.ended;
        pw->samples_rendered = pw->vgm.samples_rendered;
    }
}

static inline void pw_restart(PlayerWrap *pw) {
    if (pw->is_pgm) micro_pgm_restart(pw->pgm);
    else micro_vgm_restart(&pw->vgm);
    pw_sync(pw);
}

static inline void pw_set_loop(PlayerWrap *pw, uint8_t en) {
    pw->loop_enabled = en ? 1 : 0;
    if (pw->is_pgm) micro_pgm_set_loop(pw->pgm, pw->loop_enabled);
    else micro_vgm_set_loop(&pw->vgm, pw->loop_enabled);
}

static inline void pw_set_interp(PlayerWrap *pw, uint8_t en) {
    pw->pcm_interp_enabled = en ? 1 : 0;
    if (pw->is_pgm) micro_pgm_set_pcm_interpolation(pw->pgm, pw->pcm_interp_enabled);
    else micro_vgm_set_pcm_interpolation(&pw->vgm, pw->pcm_interp_enabled);
}

static inline int pw_render_sample(PlayerWrap *pw, int16_t *l, int16_t *r) {
    int ok = pw->is_pgm ? micro_pgm_render_sample(pw->pgm, l, r)
                        : micro_vgm_render_sample(&pw->vgm, l, r);
    pw_sync(pw);
    return ok;
}

static inline size_t pw_render(PlayerWrap *pw, int16_t *l, int16_t *r, size_t n) {
    size_t done = pw->is_pgm ? micro_pgm_render(pw->pgm, l, r, n)
                             : micro_vgm_render(&pw->vgm, l, r, n);
    pw_sync(pw);
    return done;
}

#define SINGLE_CANVAS_W    480
#define SINGLE_CANVAS_H    272
#define MULTI_CANVAS_W     768
#define MULTI_CANVAS_H     320
#define MAX_CANVAS_W       MULTI_CANVAS_W
#define MAX_CANVAS_H       MULTI_CANVAS_H
#define CHUNK_FRAMES       1024
#define AUDIO_QUEUE_TARGET 4096
#define FFT_POINTS         512
#define SPECTRUM_BANDS     16
#define SPEC_MIN_HZ        80.0f
#define SPEC_MAX_HZ        20000.0f
#define MAX_LOG_ENTRIES    16

static int  g_canvas_w = SINGLE_CANVAS_W;
static int  g_canvas_h = SINGLE_CANVAS_H;
static bool g_is_multi_chip = false;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 256-level grayscale ARGB pixel macro
#define GRAY(g) ((uint32_t)(0xFF000000 | ((uint8_t)(g) << 16) | ((uint8_t)(g) << 8) | (uint8_t)(g)))

// Global state and signal handling

static volatile sig_atomic_t g_running = 1;

static void sig_handler(int sig) {
    (void)sig;
    g_running = 0;
}

// Register log ring buffers and decoders

typedef struct {
    uint32_t sample_pos;
    uint8_t  chip;
    uint8_t  port;
    uint8_t  reg;
    uint8_t  val;
    char     desc[64];
} RegLogEntry;

static RegLogEntry g_log_opn[MAX_LOG_ENTRIES];
static int g_log_opn_head = 0;
static int g_log_opn_total = 0;

static RegLogEntry g_log_sn[MAX_LOG_ENTRIES];
static int g_log_sn_head = 0;
static int g_log_sn_total = 0;

static void decode_sn_write(uint8_t val, char *buf, size_t buflen) {
    if (val & 0x80) {
        uint8_t ch = (val >> 5) & 3;
        uint8_t is_vol = (val >> 4) & 1;
        uint8_t data = val & 0x0F;
        if (ch < 3) {
            if (is_vol) {
                snprintf(buf, buflen, "T%u Vol: %u/15", ch, 15 - data);
            } else {
                snprintf(buf, buflen, "T%u Period Lo: 0x%X", ch, data);
            }
        } else {
            if (is_vol) {
                snprintf(buf, buflen, "Noi Vol: %u/15", 15 - data);
            } else {
                static const char *rates[4] = {"/512", "/1024", "/2048", "Tone2"};
                snprintf(buf, buflen, "Noi %s %s",
                         (data & 4) ? "White" : "Period", rates[data & 3]);
            }
        }
    } else {
        snprintf(buf, buflen, "Period Hi: 0x%02X", val & 0x3F);
    }
}

static void decode_opn_write(uint8_t port, uint8_t reg, uint8_t val, char *buf, size_t buflen) {
    if (port == 0) {
        if (reg == 0x22) {
            snprintf(buf, buflen, "LFO: %s (Rate=%u)", (val & 8) ? "ON" : "OFF", val & 7);
            return;
        } else if (reg == 0x27) {
            snprintf(buf, buflen, "Ch3 Mode: %s", (val & 0x40) ? "Special" : "Normal");
            return;
        } else if (reg == 0x28) {
            uint8_t ch = val & 0x07;
            if (ch >= 4) ch -= 1;
            uint8_t ops = (val >> 4) & 0x0F;
            if (ops == 0) {
                snprintf(buf, buflen, "Ch%u: Key-OFF", ch + 1);
            } else {
                snprintf(buf, buflen, "Ch%u: Key-ON [%s%s%s%s]",
                         ch + 1,
                         (ops & 1) ? "1" : "",
                         (ops & 2) ? "2" : "",
                         (ops & 4) ? "3" : "",
                         (ops & 8) ? "4" : "");
            }
            return;
        } else if (reg == 0x2A) {
            snprintf(buf, buflen, "DAC Data: 0x%02X (%+d)", val, (int)val - 128);
            return;
        } else if (reg == 0x2B) {
            snprintf(buf, buflen, "DAC Enable: %s", (val & 0x80) ? "ON" : "OFF");
            return;
        }
    }

    uint8_t ch_reg = reg & 0x03;
    if (ch_reg <= 2) {
        uint8_t ch = ch_reg + 1 + (port ? 3 : 0);
        static const uint8_t op_map[4] = {1, 3, 2, 4};
        uint8_t op = op_map[(reg >> 2) & 3];

        switch (reg & 0xF0) {
            case 0x30:
                snprintf(buf, buflen, "Ch%u Op%u DT=%u MUL=%u", ch, op, (val >> 4) & 7, val & 0x0F);
                return;
            case 0x40:
                snprintf(buf, buflen, "Ch%u Op%u TL=%u (-%udB)", ch, op, val & 0x7F, (val & 0x7F) * 3 / 4);
                return;
            case 0x50:
                snprintf(buf, buflen, "Ch%u Op%u AR=%u RS=%u", ch, op, val & 0x1F, (val >> 6) & 3);
                return;
            case 0x60:
                snprintf(buf, buflen, "Ch%u Op%u D1R=%u AM=%u", ch, op, val & 0x1F, (val >> 7) & 1);
                return;
            case 0x70:
                snprintf(buf, buflen, "Ch%u Op%u D2R=%u", ch, op, val & 0x1F);
                return;
            case 0x80:
                snprintf(buf, buflen, "Ch%u Op%u SL=%u RR=%u", ch, op, (val >> 4) & 0x0F, val & 0x0F);
                return;
            case 0x90:
                snprintf(buf, buflen, "Ch%u Op%u SSG=0x%02X", ch, op, val & 0x0F);
                return;
            case 0xA0:
                if ((reg & 0x0C) == 0x00) {
                    snprintf(buf, buflen, "Ch%u F-Num Lo=0x%02X", ch, val);
                    return;
                } else if ((reg & 0x0C) == 0x04) {
                    snprintf(buf, buflen, "Ch%u Blk=%u F-Hi=0x%X", ch, (val >> 3) & 7, val & 7);
                    return;
                }
                break;
            case 0xB0:
                if ((reg & 0x0C) == 0x00) {
                    snprintf(buf, buflen, "Ch%u FB=%u Algo=%u", ch, (val >> 3) & 7, val & 7);
                    return;
                } else if ((reg & 0x0C) == 0x04) {
                    snprintf(buf, buflen, "Ch%u Pan=%s%s AMS=%u", ch,
                             (val & 0x80) ? "L" : "-", (val & 0x40) ? "R" : "-", (val >> 4) & 3);
                    return;
                }
                break;
            default:
                break;
        }
    }

    snprintf(buf, buflen, "P%u Reg 0x%02X = 0x%02X", port, reg, val);
}

static uint8_t  g_noise_hit_latch[2] = {0, 0};
static uint8_t  g_noise_hit_vol[2]   = {15, 15};

static void on_reg_write(void *user_data, uint8_t chip_id, uint8_t port, uint8_t reg, uint8_t val) {
    PlayerWrap *player = (PlayerWrap *)user_data;

    if ((chip_id == MICRO_VGM_CHIP_YM2612 || chip_id == MICRO_VGM_CHIP_YM2612_2) &&
        port == 0 && reg == 0x2A) {
        return;
    }

    if (chip_id == MICRO_VGM_CHIP_SN76489 || chip_id == MICRO_VGM_CHIP_SN76489_2) {
        int sn_idx = (chip_id == MICRO_VGM_CHIP_SN76489_2) ? 1 : 0;
        if ((val & 0xF0) == 0xF0 && (val & 0x0F) < 15) {
            g_noise_hit_latch[sn_idx] = 1;
            if ((val & 0x0F) < g_noise_hit_vol[sn_idx]) {
                g_noise_hit_vol[sn_idx] = val & 0x0F;
            }
        }
        RegLogEntry *entry = &g_log_sn[g_log_sn_head];
        entry->sample_pos = player->samples_rendered;
        entry->chip = (uint8_t)sn_idx;
        entry->port = port;
        entry->reg = reg;
        entry->val = val;
        char raw_desc[56];
        decode_sn_write(val, raw_desc, sizeof(raw_desc));
        if (g_is_multi_chip) {
            snprintf(entry->desc, sizeof(entry->desc), "%d:%s", sn_idx + 1, raw_desc);
        } else {
            snprintf(entry->desc, sizeof(entry->desc), "%s", raw_desc);
        }

        g_log_sn_head = (g_log_sn_head + 1) % MAX_LOG_ENTRIES;
        if (g_log_sn_total < MAX_LOG_ENTRIES) {
            g_log_sn_total++;
        }
    } else {
        int opn_idx = (chip_id == MICRO_VGM_CHIP_YM2612_2) ? 1 : 0;
        RegLogEntry *entry = &g_log_opn[g_log_opn_head];
        entry->sample_pos = player->samples_rendered;
        entry->chip = (uint8_t)opn_idx;
        entry->port = port;
        entry->reg = reg;
        entry->val = val;
        char raw_desc[56];
        decode_opn_write(port, reg, val, raw_desc, sizeof(raw_desc));
        if (g_is_multi_chip) {
            snprintf(entry->desc, sizeof(entry->desc), "%d:%s", opn_idx + 1, raw_desc);
        } else {
            snprintf(entry->desc, sizeof(entry->desc), "%s", raw_desc);
        }

        g_log_opn_head = (g_log_opn_head + 1) % MAX_LOG_ENTRIES;
        if (g_log_opn_total < MAX_LOG_ENTRIES) {
            g_log_opn_total++;
        }
    }
}

// Framebuffer and 2D rasterizer

static uint32_t g_fb[MAX_CANVAS_W * MAX_CANVAS_H];

static inline void put_pixel(int x, int y, uint32_t color) {
    if (x >= 0 && x < g_canvas_w && y >= 0 && y < g_canvas_h) {
        g_fb[y * g_canvas_w + x] = color;
    }
}

static void draw_hline(int x, int y, int len, uint32_t color) {
    if (y < 0 || y >= g_canvas_h) return;
    int x1 = x, x2 = x + len;
    if (x1 < 0) x1 = 0;
    if (x2 > g_canvas_w) x2 = g_canvas_w;
    for (int px = x1; px < x2; px++) {
        g_fb[y * g_canvas_w + px] = color;
    }
}

static void draw_vline(int x, int y, int len, uint32_t color) {
    if (x < 0 || x >= g_canvas_w) return;
    int y1 = y, y2 = y + len;
    if (y1 < 0) y1 = 0;
    if (y2 > g_canvas_h) y2 = g_canvas_h;
    for (int py = y1; py < y2; py++) {
        g_fb[py * g_canvas_w + x] = color;
    }
}

static void draw_rect(int x, int y, int w, int h, uint32_t color) {
    draw_hline(x, y, w, color);
    draw_hline(x, y + h - 1, w, color);
    draw_vline(x, y, h, color);
    draw_vline(x + w - 1, y, h, color);
}

static void fill_rect(int x, int y, int w, int h, uint32_t color) {
    int x1 = x < 0 ? 0 : x;
    int y1 = y < 0 ? 0 : y;
    int x2 = (x + w) > g_canvas_w ? g_canvas_w : (x + w);
    int y2 = (y + h) > g_canvas_h ? g_canvas_h : (y + h);
    for (int py = y1; py < y2; py++) {
        for (int px = x1; px < x2; px++) {
            g_fb[py * g_canvas_w + px] = color;
        }
    }
}

// Bitmap font rendering helpers

static void draw_char_35(int x, int y, char c, uint32_t color) {
    if (c < rismol35.first || c > rismol35.last) return;
    const GFXglyph *g = &rismol35.glyph[c - rismol35.first];
    const uint8_t *bitmap = &rismol35.bitmap[g->bitmapOffset];
    for (int r = 0; r < g->height; r++) {
        for (int col = 0; col < g->width; col++) {
            int bit_idx = r * g->width + col;
            uint8_t byte = bitmap[bit_idx >> 3];
            if ((byte >> (7 - (bit_idx & 7))) & 1) {
                put_pixel(x + col, y + r, color);
            }
        }
    }
}

static void draw_text_35(int x, int y, const char *str, uint32_t color) {
    if (!str) return;
    int cur_x = x, cur_y = y;
    while (*str) {
        if (*str == '\n') {
            cur_x = x;
            cur_y += rismol35.yAdvance;
        } else {
            draw_char_35(cur_x, cur_y, *str, color);
            if (*str >= rismol35.first && *str <= rismol35.last) {
                cur_x += rismol35.glyph[*str - rismol35.first].xAdvance;
            } else {
                cur_x += 4;
            }
        }
        str++;
    }
}

static void draw_char_57(int x, int y, char c, uint32_t color) {
    if (c < rismol57.first || c > rismol57.last) return;
    const GFXglyph *g = &rismol57.glyph[c - rismol57.first];
    const uint8_t *bitmap = &rismol57.bitmap[g->bitmapOffset];
    for (int r = 0; r < g->height; r++) {
        for (int col = 0; col < g->width; col++) {
            int bit_idx = r * g->width + col;
            uint8_t byte = bitmap[bit_idx >> 3];
            if ((byte >> (7 - (bit_idx & 7))) & 1) {
                put_pixel(x + col, y + r, color);
            }
        }
    }
}

static void draw_text_57(int x, int y, const char *str, uint32_t color) {
    if (!str) return;
    int cur_x = x, cur_y = y;
    while (*str) {
        if (*str == '\n') {
            cur_x = x;
            cur_y += rismol57.yAdvance;
        } else {
            draw_char_57(cur_x, cur_y, *str, color);
            if (*str >= rismol57.first && *str <= rismol57.last) {
                cur_x += rismol57.glyph[*str - rismol57.first].xAdvance;
            } else {
                cur_x += 6;
            }
        }
        str++;
    }
}

// 5-octave (C2..B6) mini piano keyboard renderer

static void draw_mini_keyboard(int x, int y, double active_midi_f) {
    int num_white_keys = 35;
    int kw = 6;
    int kh = 10;

    float semi_w[60];
    memset(semi_w, 0, sizeof(semi_w));

    if (active_midi_f >= 12.0 && active_midi_f <= 95.9) {
        // Fold lowest octaves (C0..B1) into C2 for display visibility
        double eff_f = active_midi_f;
        while (eff_f < 36.0) eff_f += 12.0;

        int base = (int)floor(eff_f);
        double frac = eff_f - (double)base;
        // Snap within +/-2.5 cents to render exact notes at full brightness
        if (frac < 0.025) frac = 0.0;
        else if (frac > 0.975) frac = 1.0;

        int s0 = base - 36;
        int s1 = s0 + 1;
        if (s0 >= 0 && s0 < 60) semi_w[s0] = (float)(1.0 - frac);
        if (s1 >= 0 && s1 < 60) semi_w[s1] = (float)frac;
    }

    // White keys
    static const int wk_to_semi[7] = {0, 2, 4, 5, 7, 9, 11};
    for (int wk = 0; wk < num_white_keys; wk++) {
        int semi = (wk / 7) * 12 + wk_to_semi[wk % 7];
        float w = semi_w[semi];
        uint8_t g = (uint8_t)(45.0f + w * (255.0f - 45.0f) + 0.5f);
        fill_rect(x + wk * 7, y, kw, kh, GRAY(g));
    }

    // Black keys
    static const int bk_offsets[5] = {1, 2, 4, 5, 6};
    static const int bk_to_semi[5] = {1, 3, 6, 8, 10};
    for (int oct = 0; oct < 5; oct++) {
        int base_wk = oct * 7;
        for (int b = 0; b < 5; b++) {
            int semi = oct * 12 + bk_to_semi[b];
            float w = semi_w[semi];
            uint8_t g = (uint8_t)(18.0f + w * (255.0f - 18.0f) + 0.5f);
            int bx = x + (base_wk + bk_offsets[b]) * 7 - 2;
            fill_rect(bx, y, 4, 6, GRAY(g));
        }
    }
}

// SN76489 LFSR noise pixel matrix (244x10)

#define NOISE_PIX_W 244
#define NOISE_PIX_H 10

static uint8_t  g_noise_pix_buf[2][NOISE_PIX_W * NOISE_PIX_H];
static uint16_t g_noise_ui_lfsr[2] = {0x8000U, 0x8000U};

static void draw_noise_lfsr_matrix(int x, int y, int chip_idx, bool active, uint8_t n_mode, uint8_t n_vol, bool is_paused) {
    int idx = (chip_idx & 1);
    if (active && !is_paused) {
        for (int i = 0; i < NOISE_PIX_W * NOISE_PIX_H; i++) {
            uint16_t lfsr = g_noise_ui_lfsr[idx];
            uint16_t feedback = n_mode ? ((lfsr & 1U) ^ ((lfsr >> 3) & 1U))
                                       : (lfsr & 1U);
            lfsr = (uint16_t)((lfsr >> 1) | (feedback << 15));
            if (lfsr == 0U) lfsr = 0x8000U;
            g_noise_ui_lfsr[idx] = lfsr;
            g_noise_pix_buf[idx][i] = (uint8_t)(lfsr & 1U);
        }
    }

    uint8_t fg_val = active ? (uint8_t)(120 + (15 - (n_vol & 0x0F)) * 9) : 64;
    uint32_t fg = GRAY(fg_val);
    uint32_t bg = GRAY(12);

    for (int py = 0; py < NOISE_PIX_H; py++) {
        for (int px = 0; px < NOISE_PIX_W; px++) {
            put_pixel(x + px, y + py, g_noise_pix_buf[idx][py * NOISE_PIX_W + px] ? fg : bg);
        }
    }
}

// Channel 6 DAC mini oscilloscope

static int16_t g_dac_ring[2][FFT_POINTS];
static size_t  g_dac_ring_pos[2] = {0, 0};

static void draw_dac_mini_scope(int x, int y, int w, int h, int chip_idx) {
    int cidx = (chip_idx & 1);
    const int16_t *ring = g_dac_ring[cidx];
    size_t ring_pos = g_dac_ring_pos[cidx];
    int cy = y + h / 2;

    fill_rect(x, y, w, h, GRAY(10));
    for (int px = 0; px < w; px += 2) {
        put_pixel(x + px, cy, GRAY(26));
    }

    // Rising-edge zero-crossing trigger
    int stride = 2;
    int window_samples = (w + 1) * stride;
    int max_search = FFT_POINTS - window_samples - 1;
    int trig = (max_search > 0) ? max_search : 0;
    for (int i = 1; i < max_search; i++) {
        int prev_idx = (ring_pos + i - 1) % FFT_POINTS;
        int curr_idx = (ring_pos + i) % FFT_POINTS;
        if (ring[prev_idx] < -128 && ring[curr_idx] >= 0) {
            trig = i;
            break;
        }
    }

    int half_h = (h / 2) - 1;
    for (int px = 0; px < w; px++) {
        int idx1 = (ring_pos + trig + px * stride) % FFT_POINTS;
        int idx2 = (ring_pos + trig + (px + 1) * stride) % FFT_POINTS;

        int p1 = (int)((ring[idx1] * half_h) / 6144);
        int p2 = (int)((ring[idx2] * half_h) / 6144);
        if (p1 > half_h) p1 = half_h; else if (p1 < -half_h) p1 = -half_h;
        if (p2 > half_h) p2 = half_h; else if (p2 < -half_h) p2 = -half_h;

        int y1 = cy - p1;
        int y2 = cy - p2;
        int y_top = (y1 < y2) ? y1 : y2;
        int y_bot = (y1 > y2) ? y1 : y2;
        draw_vline(x + px, y_top, y_bot - y_top + 1, GRAY(165));
    }
}

// Radix-2 FFT spectrum analyzer and stereo oscilloscope

static void fft_forward(float *real, float *imag, int n) {
    int j = 0;
    for (int i = 0; i < n - 1; i++) {
        if (i < j) {
            float tr = real[i]; real[i] = real[j]; real[j] = tr;
            float ti = imag[i]; imag[i] = imag[j]; imag[j] = ti;
        }
        int k = n >> 1;
        while (k <= j) {
            j -= k;
            k >>= 1;
        }
        j += k;
    }

    for (int len = 2; len <= n; len <<= 1) {
        float angle = -2.0f * (float)M_PI / (float)len;
        float wlen_r = cosf(angle);
        float wlen_i = sinf(angle);
        for (int i = 0; i < n; i += len) {
            float wr = 1.0f;
            float wi = 0.0f;
            for (int k = 0; k < len / 2; k++) {
                float u_r = real[i + k];
                float u_i = imag[i + k];
                float v_r = real[i + k + len / 2] * wr - imag[i + k + len / 2] * wi;
                float v_i = real[i + k + len / 2] * wi + imag[i + k + len / 2] * wr;
                real[i + k] = u_r + v_r;
                imag[i + k] = u_i + v_i;
                real[i + k + len / 2] = u_r - v_r;
                imag[i + k + len / 2] = u_i - v_i;
                float next_wr = wr * wlen_r - wi * wlen_i;
                float next_wi = wr * wlen_i + wi * wlen_r;
                wr = next_wr;
                wi = next_wi;
            }
        }
    }
}

typedef struct {
    int16_t ring_l[FFT_POINTS];
    int16_t ring_r[FFT_POINTS];
    size_t  ring_pos;
    float   bands_l[SPECTRUM_BANDS];
    float   bands_r[SPECTRUM_BANDS];
    float   peaks_l[SPECTRUM_BANDS];
    float   peaks_r[SPECTRUM_BANDS];
    uint8_t hold_l[SPECTRUM_BANDS];
    uint8_t hold_r[SPECTRUM_BANDS];
} SpectrumState;

static SpectrumState g_spectrum;
static int g_vis_mode = 0; // 0 = Spectrum Analyzer, 1 = Stereo Oscilloscope

static void draw_oscilloscope_box(int bx, int by, int bw, int bh, const int16_t *ring) {
    int ix = bx + 1;
    int iy = by + 1;
    int iw = bw - 2;
    int ih = bh - 2;
    int cy = iy + ih / 2;

    for (int x = ix; x < ix + iw; x += 2) {
        put_pixel(x, cy, GRAY(32));
    }
    for (int x = ix + 12; x < ix + iw; x += 25) {
        draw_vline(x, cy - 2, 5, GRAY(36));
    }

    // Rising-edge zero-crossing trigger
    int stride = 4;
    int window_samples = (iw + 1) * stride;
    int max_search = FFT_POINTS - window_samples - 1;
    int trig = (max_search > 0) ? max_search : 0;
    for (int i = 1; i < max_search; i++) {
        int prev_idx = (g_spectrum.ring_pos + i - 1) % FFT_POINTS;
        int curr_idx = (g_spectrum.ring_pos + i) % FFT_POINTS;
        if (ring[prev_idx] < -64 && ring[curr_idx] >= 0) {
            trig = i;
            break;
        }
    }

    int half_h = (ih / 2) - 2;
    for (int px = 0; px < iw; px++) {
        int idx1 = (g_spectrum.ring_pos + trig + px * stride) % FFT_POINTS;
        int idx2 = (g_spectrum.ring_pos + trig + (px + 1) * stride) % FFT_POINTS;

        int p1 = (int)((ring[idx1] * half_h) / 14336);
        int p2 = (int)((ring[idx2] * half_h) / 14336);
        if (p1 > half_h) p1 = half_h; else if (p1 < -half_h) p1 = -half_h;
        if (p2 > half_h) p2 = half_h; else if (p2 < -half_h) p2 = -half_h;

        int y1 = cy - p1;
        int y2 = cy - p2;
        int y_top = (y1 < y2) ? y1 : y2;
        int y_bot = (y1 > y2) ? y1 : y2;
        draw_vline(ix + px, y_top, y_bot - y_top + 1, GRAY(255));
    }
}

static void spectrum_push_samples(const int16_t *interleaved_buf, size_t frames) {
    for (size_t i = 0; i < frames; i++) {
        g_spectrum.ring_l[g_spectrum.ring_pos] = interleaved_buf[i * 2 + 0];
        g_spectrum.ring_r[g_spectrum.ring_pos] = interleaved_buf[i * 2 + 1];
        g_spectrum.ring_pos = (g_spectrum.ring_pos + 1) % FFT_POINTS;
    }
}

static void get_spectrum_freq_range(uint32_t sample_rate, float *f_min_out, float *f_max_out) {
    float nyquist = (sample_rate > 0 ? (float)sample_rate : 44100.0f) * 0.5f;
    float f_max = (nyquist < SPEC_MAX_HZ) ? nyquist : SPEC_MAX_HZ;
    float f_min = SPEC_MIN_HZ;
    if (f_min >= f_max * 0.5f) {
        f_min = f_max * 0.1f;
    }
    *f_min_out = f_min;
    *f_max_out = f_max;
}

static float sample_fft_mag_interp(const float *mags, int max_bin, float bin_f) {
    if (bin_f <= 1.0f) return mags[1];
    if (bin_f >= (float)max_bin) return mags[max_bin];
    int k0 = (int)floorf(bin_f);
    int k1 = k0 + 1;
    if (k1 > max_bin) k1 = max_bin;
    float t = bin_f - (float)k0;
    return mags[k0] * (1.0f - t) + mags[k1] * t;
}

static void spectrum_update(uint32_t sample_rate) {
    float real_l[FFT_POINTS], imag_l[FFT_POINTS];
    float real_r[FFT_POINTS], imag_r[FFT_POINTS];
    float mag_bins_l[FFT_POINTS / 2 + 1];
    float mag_bins_r[FFT_POINTS / 2 + 1];

    for (int i = 0; i < FFT_POINTS; i++) {
        int idx = (g_spectrum.ring_pos + i) % FFT_POINTS;
        float w = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * (float)i / (float)(FFT_POINTS - 1)));
        real_l[i] = ((float)g_spectrum.ring_l[idx] / 32768.0f) * w;
        imag_l[i] = 0.0f;
        real_r[i] = ((float)g_spectrum.ring_r[idx] / 32768.0f) * w;
        imag_r[i] = 0.0f;
    }

    fft_forward(real_l, imag_l, FFT_POINTS);
    fft_forward(real_r, imag_r, FFT_POINTS);

    // Hann-windowed full-scale sine yields FFT peak N/4
    int max_bin = FFT_POINTS / 2;
    float norm = 4.0f / (float)FFT_POINTS;
    for (int k = 0; k <= max_bin; k++) {
        mag_bins_l[k] = sqrtf(real_l[k] * real_l[k] + imag_l[k] * imag_l[k]) * norm;
        mag_bins_r[k] = sqrtf(real_r[k] * real_r[k] + imag_r[k] * imag_r[k]) * norm;
    }

    float fs = (sample_rate > 0) ? (float)sample_rate : 44100.0f;
    float df = fs / (float)FFT_POINTS;
    float f_min = 0.0f, f_max = 0.0f;
    get_spectrum_freq_range(sample_rate, &f_min, &f_max);
    float ratio = f_max / f_min;

    // Group into 16 logarithmically spaced bands from f_min to f_max
    for (int b = 0; b < SPECTRUM_BANDS; b++) {
        float f0 = f_min * powf(ratio, (float)b / (float)SPECTRUM_BANDS);
        float f1 = f_min * powf(ratio, (float)(b + 1) / (float)SPECTRUM_BANDS);
        int ks = (int)ceilf(f0 / df);
        int ke = (int)floorf(f1 / df);
        if (ks < 1) ks = 1;
        if (ke > max_bin) ke = max_bin;

        float mag_l = 0.0f, mag_r = 0.0f;
        if (ke >= ks) {
            for (int k = ks; k <= ke; k++) {
                if (mag_bins_l[k] > mag_l) mag_l = mag_bins_l[k];
                if (mag_bins_r[k] > mag_r) mag_r = mag_bins_r[k];
            }
        } else {
            float fc_bin = sqrtf(f0 * f1) / df;
            mag_l = sample_fft_mag_interp(mag_bins_l, max_bin, fc_bin);
            mag_r = sample_fft_mag_interp(mag_bins_r, max_bin, fc_bin);
        }

        float db_l = 20.0f * log10f(mag_l + 1e-4f);
        float db_r = 20.0f * log10f(mag_r + 1e-4f);

        // Map -60..0 dBFS to 0..48 px bar height
        float target_l = (db_l + 60.0f) * (48.0f / 60.0f);
        float target_r = (db_r + 60.0f) * (48.0f / 60.0f);

        if (target_l < 0.0f) target_l = 0.0f;
        if (target_l > 48.0f) target_l = 48.0f;
        if (target_r < 0.0f) target_r = 0.0f;
        if (target_r > 48.0f) target_r = 48.0f;

        if (target_l > g_spectrum.bands_l[b]) {
            g_spectrum.bands_l[b] = g_spectrum.bands_l[b] * 0.25f + target_l * 0.75f;
        } else {
            g_spectrum.bands_l[b] = g_spectrum.bands_l[b] * 0.82f;
        }

        if (target_r > g_spectrum.bands_r[b]) {
            g_spectrum.bands_r[b] = g_spectrum.bands_r[b] * 0.25f + target_r * 0.75f;
        } else {
            g_spectrum.bands_r[b] = g_spectrum.bands_r[b] * 0.82f;
        }

        // Peak hold with decay
        if (g_spectrum.bands_l[b] >= g_spectrum.peaks_l[b]) {
            g_spectrum.peaks_l[b] = g_spectrum.bands_l[b];
            g_spectrum.hold_l[b] = 8;
        } else {
            if (g_spectrum.hold_l[b] > 0) g_spectrum.hold_l[b]--;
            else g_spectrum.peaks_l[b] -= 1.2f;
            if (g_spectrum.peaks_l[b] < 0.0f) g_spectrum.peaks_l[b] = 0.0f;
        }

        if (g_spectrum.bands_r[b] >= g_spectrum.peaks_r[b]) {
            g_spectrum.peaks_r[b] = g_spectrum.bands_r[b];
            g_spectrum.hold_r[b] = 8;
        } else {
            if (g_spectrum.hold_r[b] > 0) g_spectrum.hold_r[b]--;
            else g_spectrum.peaks_r[b] -= 1.2f;
            if (g_spectrum.peaks_r[b] < 0.0f) g_spectrum.peaks_r[b] = 0.0f;
        }
    }
}

// Musical and GD3 metadata helpers

static void freq_to_note_display(double freq, char *out, size_t len, double *midi_out) {
    if (freq < 16.0 || freq > 20000.0) {
        snprintf(out, len, "---");
        if (midi_out) *midi_out = -1.0;
        return;
    }
    double midi_f = 69.0 + 12.0 * log2(freq / 440.0);
    int midi = (int)round(midi_f);
    if (midi < 0 || midi > 127) {
        snprintf(out, len, "---");
        if (midi_out) *midi_out = -1.0;
        return;
    }
    if (midi_out) *midi_out = midi_f;

    static const char *note_names[12] = {"C", "C+", "D", "D+", "E", "F", "F+", "G", "G+", "A", "A+", "B"};
    int note_idx = midi % 12;
    int oct = (midi / 12) - 1;
    if (oct < 0) oct = 0;
    if (oct > 9) oct = 9;

    snprintf(out, len, "o%d%s", oct, note_names[note_idx]);
}

static const uint8_t algo_carrier_masks[8] = {
    0x08, 0x08, 0x08, 0x08, 0x0A, 0x0E, 0x0E, 0x0F
};

static void get_track_title(const uint8_t *vgm_data, size_t vgm_size, const char *filename, char *out, size_t out_len) {
    if (vgm_data && vgm_size >= 0x40) {
        uint32_t gd3_off = (uint32_t)vgm_data[0x14] |
                           ((uint32_t)vgm_data[0x15] << 8) |
                           ((uint32_t)vgm_data[0x16] << 16) |
                           ((uint32_t)vgm_data[0x17] << 24);
        if (gd3_off != 0 && (0x14 + gd3_off + 12 < vgm_size)) {
            size_t pos = 0x14 + gd3_off;
            if (vgm_data[pos] == 'G' && vgm_data[pos+1] == 'd' &&
                vgm_data[pos+2] == '3' && vgm_data[pos+3] == ' ') {
                size_t p = pos + 12;
                size_t idx = 0;
                while (p + 1 < vgm_size && idx + 4 < out_len) {
                    uint16_t c = (uint16_t)vgm_data[p] | ((uint16_t)vgm_data[p+1] << 8);
                    if (c == 0) break;
                    if (c < 0x80) {
                        out[idx++] = (char)c;
                    } else if (c < 0x800) {
                        out[idx++] = (char)(0xC0 | (c >> 6));
                        out[idx++] = (char)(0x80 | (c & 0x3F));
                    } else {
                        out[idx++] = (char)(0xE0 | (c >> 12));
                        out[idx++] = (char)(0x80 | ((c >> 6) & 0x3F));
                        out[idx++] = (char)(0x80 | (c & 0x3F));
                    }
                    p += 2;
                }
                out[idx] = '\0';
                if (idx > 0) return;
            }
        }
    }

    // Fallback to basename without audio extension
    const char *base = strrchr(filename, '/');
    base = base ? base + 1 : filename;
    snprintf(out, out_len, "%s", base);
    char *dot = strrchr(out, '.');
    if (dot && (strcasecmp(dot, ".vgm") == 0 || strcasecmp(dot, ".vgz") == 0 || strcasecmp(dot, ".bin") == 0)) {
        *dot = '\0';
    }
}

// Grayscale UI renderer (480x272 single-chip / 768x320 dual-chip)

static void draw_opn_tone_rows(PlayerWrap *player, uint8_t chip_idx, bool active,
                               int x, int start_y, int row_step) {
    MicroOPN2 *opn = pw_get_opn2_ex(player, chip_idx);
    uint8_t dac_en = 0;
    int16_t dac_sample = 0;
    if (active && opn) {
        micro_opn2_get_dac_info(opn, &dac_en, &dac_sample);
    }

    for (int c = 0; c < 6; c++) {
        int ry = start_y + c * row_step;
        if (!active || !opn) {
            char line[32];
            if (g_is_multi_chip) {
                snprintf(line, sizeof(line), "%u-%u  -- inactive --", chip_idx + 1, c + 1);
            } else {
                snprintf(line, sizeof(line), "%u   -- inactive --", c + 1);
            }
            draw_text_35(x, ry, line, GRAY(60));
            continue;
        }

        if (c == 5 && dac_en) {
            char dac_line[48];
            if (g_is_multi_chip) {
                snprintf(dac_line, sizeof(dac_line), "%u-6 [DAC PCM OUT: SAMPLE %+5d]", chip_idx + 1, (int)dac_sample);
            } else {
                snprintf(dac_line, sizeof(dac_line), "6  [DAC PCM OUT: SAMPLE %+5d]", (int)dac_sample);
            }
            draw_text_35(x, ry, dac_line, GRAY(255));
            continue;
        }

        MicroOPN2ChannelInfo ci;
        micro_opn2_get_channel_info(opn, c, &ci);

        MicroOPN2OperatorInfo oi[4];
        for (int o = 0; o < 4; o++) {
            micro_opn2_get_operator_info(opn, c, o, &oi[o]);
        }

        char ch_line[64];
        if (g_is_multi_chip) {
            snprintf(ch_line, sizeof(ch_line), "%u-%u %u  %u  %s%s  %02u  %02u  %02u  %02u  %04X  %u",
                     chip_idx + 1, c + 1, ci.algo, ci.feedback,
                     ci.pan_left ? "L" : "-", ci.pan_right ? "R" : "-",
                     oi[0].tl / 32, oi[1].tl / 32, oi[2].tl / 32, oi[3].tl / 32,
                     ci.fnum, ci.block);
        } else {
            snprintf(ch_line, sizeof(ch_line), "%u   %u  %u  %s%s  %02u  %02u  %02u  %02u  %04X  %u",
                     c + 1, ci.algo, ci.feedback,
                     ci.pan_left ? "L" : "-", ci.pan_right ? "R" : "-",
                     oi[0].tl / 32, oi[1].tl / 32, oi[2].tl / 32, oi[3].tl / 32,
                     ci.fnum, ci.block);
        }
        draw_text_35(x, ry, ch_line, GRAY(200));
    }
}

static void draw_psg_summary_line(PlayerWrap *player, uint8_t chip_idx, bool active,
                                  int x, int y, const char *prefix) {
    MicroSN76489 *sn = pw_get_sn_ex(player, chip_idx);
    if (!active || !sn) {
        char buf[40];
        snprintf(buf, sizeof(buf), "%s: -- inactive --", prefix);
        draw_text_35(x, y, buf, GRAY(60));
        return;
    }

    uint16_t p0 = 0, p1 = 0, p2 = 0;
    uint8_t v0 = 15, v1 = 15, v2 = 15, nv = 15, nrate = 0, nmode = 0;
    int8_t dummy_pol;
    uint16_t dummy_lfsr;
    micro_sn76489_get_channel_info(sn, 0, &p0, &v0, &dummy_pol);
    micro_sn76489_get_channel_info(sn, 1, &p1, &v1, &dummy_pol);
    micro_sn76489_get_channel_info(sn, 2, &p2, &v2, &dummy_pol);
    micro_sn76489_get_noise_info(sn, &nrate, &nmode, &dummy_lfsr, &nv);

    char nrate_str[8];
    if (nrate == 3) snprintf(nrate_str, sizeof(nrate_str), "CH3");
    else snprintf(nrate_str, sizeof(nrate_str), "R%u", nrate);

    char psg_summary[64];
    snprintf(psg_summary, sizeof(psg_summary), "%s V:%u %u %u  NOI:%s %s V:%u",
             prefix, 15 - v0, 15 - v1, 15 - v2, nmode ? "WHT" : "PER", nrate_str, 15 - nv);
    draw_text_35(x, y, psg_summary, GRAY(150));
}

static void render_chip_set_column(PlayerWrap *player, const MicroVGMInfo *info,
                                   const MicroVGMPlaybackStatus *status,
                                   int col_x, int start_y, int row_h,
                                   uint8_t chip_idx, bool has_opn, bool has_sn,
                                   bool is_paused) {
    MicroOPN2 *opn = has_opn ? pw_get_opn2_ex(player, chip_idx) : NULL;
    MicroSN76489 *sn = has_sn ? pw_get_sn_ex(player, chip_idx) : NULL;
    double ym_clk = (info->ym2612_clock > 0) ? (double)info->ym2612_clock : 7670454.0;
    double sn_clk = (info->sn76489_clock > 0) ? (double)info->sn76489_clock : 3579545.0;

    uint8_t dac_en = 0;
    int16_t dac_sample = 0;
    if (opn) {
        micro_opn2_get_dac_info(opn, &dac_en, &dac_sample);
    }

    int ch_base = (chip_idx == 0) ? 1 : 11;
    for (int ch = 0; ch < 10; ch++) {
        int ty = start_y + ch * row_h;
        char row_tag[12];
        if (ch < 6) {
            snprintf(row_tag, sizeof(row_tag), "%02d FM%d", ch_base + ch, ch + 1);
        } else if (ch < 9) {
            snprintf(row_tag, sizeof(row_tag), "%02d PSG", ch_base + ch);
        } else {
            snprintf(row_tag, sizeof(row_tag), "%02d NOI", ch_base + ch);
        }

        bool slot_enabled = (ch < 6) ? (opn != NULL) : (sn != NULL);
        if (!slot_enabled) {
            draw_text_57(col_x, ty + 1, row_tag, GRAY(48));
            draw_text_57(col_x + 42, ty + 1, "---", GRAY(40));
            draw_text_35(col_x + 74, ty + 2, "OFF", GRAY(48));
            fill_rect(col_x, ty + 10, 244, 10, GRAY(10));
            draw_hline(col_x, ty + row_h - 1, 254, GRAY(20));
            continue;
        }

        char note_str[8] = "---";
        double active_midi_f = -1.0;
        int vl = 0, vr = 0, dt = 0;
        char tn_str[8] = "---";
        bool is_act = false;
        bool is_noise = (ch == 9);
        bool is_dac_ch = false;
        bool is_ch3_linked = false;
        uint8_t n_mode_ui = 1;
        uint8_t n_vol_ui = 15;

        if (ch < 6) {
            bool stream_on_this_chip = (chip_idx == 0 && status->dac_stream_active);
            if (ch == 5 && (dac_en || stream_on_this_chip)) {
                snprintf(note_str, sizeof(note_str), "DAC");
                snprintf(tn_str, sizeof(tn_str), "PCM");
                vl = 60; vr = 60;
                dt = (int)dac_sample;
                is_act = true;
                is_dac_ch = true;
            } else {
                MicroOPN2ChannelInfo ci;
                micro_opn2_get_channel_info(opn, ch, &ci);

                double freq = 0.0;
                if (ci.fnum > 0) {
                    double step = (double)ci.fnum;
                    if (ci.block > 1) step *= (double)(1 << (ci.block - 1));
                    else if (ci.block == 0) step *= 0.5;
                    freq = (step * ym_clk) / (144.0 * 1048576.0);
                }

                snprintf(tn_str, sizeof(tn_str), "A%u", ci.algo);
                dt = ci.fnum;

                uint8_t carrier_mask = algo_carrier_masks[ci.algo & 7];
                uint16_t min_atten = 1000;
                bool has_sounding_carrier = false;
                for (int o = 0; o < 4; o++) {
                    if (carrier_mask & (1 << o)) {
                        MicroOPN2OperatorInfo oi;
                        micro_opn2_get_operator_info(opn, ch, o, &oi);
                        if (oi.eg_state != MICRO_OPN2_EG_OFF && oi.attenuation < 1000) {
                            if (oi.attenuation < min_atten) {
                                min_atten = oi.attenuation;
                            }
                            has_sounding_carrier = true;
                        }
                    }
                }

                int level = (has_sounding_carrier && min_atten < 1000) ?
                            (int)((1000 - min_atten) * 63 / 1000) : 0;
                vl = ci.pan_left ? level : 0;
                vr = ci.pan_right ? level : 0;

                is_act = has_sounding_carrier && (level > 0) && (ci.key_on_mask != 0 || level > 2);
                if (is_act && ci.fnum > 0) {
                    freq_to_note_display(freq, note_str, sizeof(note_str), &active_midi_f);
                } else {
                    snprintf(note_str, sizeof(note_str), "---");
                    active_midi_f = -1.0;
                    is_act = false;
                    vl = 0; vr = 0;
                }
            }
        } else if (ch < 9) {
            uint8_t tone_idx = (uint8_t)(ch - 6);
            uint16_t period = 0;
            uint8_t vol = 15;
            int8_t pol = 0;
            micro_sn76489_get_channel_info(sn, tone_idx, &period, &vol, &pol);
            is_act = (vol < 15 && period > 1);

            double freq = 0.0;
            if (period > 1) {
                freq = sn_clk / (32.0 * (double)period);
            }
            if (is_act && freq >= 16.0) {
                freq_to_note_display(freq, note_str, sizeof(note_str), &active_midi_f);
            } else {
                snprintf(note_str, sizeof(note_str), "---");
                active_midi_f = -1.0;
                is_act = false;
            }
            snprintf(tn_str, sizeof(tn_str), "SQ");
            int p_vol = (15 - vol) * 4;
            vl = is_act ? p_vol : 0;
            vr = is_act ? p_vol : 0;
            dt = period;
        } else {
            uint8_t n_rate = 0, n_mode = 0, n_vol = 15;
            uint16_t lfsr = 0;
            micro_sn76489_get_noise_info(sn, &n_rate, &n_mode, &lfsr, &n_vol);
            n_mode_ui = n_mode;
            n_vol_ui = n_vol;
            is_act = (n_vol < 15);
            int n_level = (15 - n_vol) * 4;
            vl = is_act ? n_level : 0;
            vr = is_act ? n_level : 0;

            if (n_rate == 3) {
                is_ch3_linked = true;
                uint16_t p2 = 0;
                uint8_t v2 = 15;
                int8_t pol2 = 0;
                micro_sn76489_get_channel_info(sn, 2, &p2, &v2, &pol2);
                snprintf(tn_str, sizeof(tn_str), n_mode ? "W>3" : "P>3");
                dt = p2;
                if (n_mode == 0) {
                    is_noise = false;
                    if (is_act && p2 > 1) {
                        double freq = sn_clk / (512.0 * (double)p2);
                        freq_to_note_display(freq, note_str, sizeof(note_str), &active_midi_f);
                        if (active_midi_f < 0.0) snprintf(note_str, sizeof(note_str), "CH3");
                    } else {
                        snprintf(note_str, sizeof(note_str), is_act ? "CH3" : "---");
                        active_midi_f = -1.0;
                    }
                } else {
                    is_noise = true;
                    snprintf(note_str, sizeof(note_str), (is_act || g_noise_hit_latch[chip_idx]) ? "CH3" : "---");
                    active_midi_f = (is_act || g_noise_hit_latch[chip_idx]) ? 1.0 : -1.0;
                }
            } else {
                snprintf(note_str, sizeof(note_str), (is_act || g_noise_hit_latch[chip_idx]) ? "NOI" : "---");
                snprintf(tn_str, sizeof(tn_str), n_mode ? "WHT" : "PER");
                dt = n_rate;
                active_midi_f = (is_act || g_noise_hit_latch[chip_idx]) ? 1.0 : -1.0;
            }
        }

        if (is_dac_ch) {
            draw_dac_mini_scope(col_x, ty, 254, row_h - 1, chip_idx);
        }

        if (ch == 9 && is_ch3_linked) {
            snprintf(row_tag, sizeof(row_tag), "%02d N>3", ch_base + ch);
        }
        draw_text_57(col_x, ty + 1, row_tag, is_act ? GRAY(255) : GRAY(100));
        draw_text_57(col_x + 42, ty + 1, note_str, is_act ? GRAY(255) : GRAY(70));
        draw_text_35(col_x + 74, ty + 2, tn_str, is_act ? GRAY(200) : GRAY(90));

        char v_buf[8];
        snprintf(v_buf, sizeof(v_buf), "V:%02d", vl > vr ? vl : vr);
        draw_text_35(col_x + 96, ty + 2, v_buf, is_act ? GRAY(200) : GRAY(90));

        const char *pan_lbl = "LR";
        if (vl > 0 && vr == 0) pan_lbl = "L-";
        else if (vr > 0 && vl == 0) pan_lbl = "-R";
        draw_text_35(col_x + 122, ty + 2, pan_lbl, is_act ? GRAY(200) : GRAY(90));

        int dots = (vl > vr ? vl : vr) * 20 / 64;
        for (int p = 0; p < 20; p++) {
            uint32_t col = (p < dots) ? (p > 15 ? GRAY(255) : GRAY(180)) : GRAY(30);
            put_pixel(col_x + 140 + p * 2, ty + 3, col);
            put_pixel(col_x + 140 + p * 2, ty + 4, col);
            put_pixel(col_x + 140 + p * 2, ty + 5, col);
        }

        char dt_buf[12];
        snprintf(dt_buf, sizeof(dt_buf), "D:%4d", dt);
        draw_text_35(col_x + 186, ty + 2, dt_buf, is_act ? GRAY(180) : GRAY(80));

        if (!is_dac_ch) {
            int kbd_y = ty + (row_h > 24 ? 11 : 10);
            if (is_noise) {
                bool noise_refresh = is_act || (g_noise_hit_latch[chip_idx] != 0);
                uint8_t eff_n_vol = is_act ? n_vol_ui : g_noise_hit_vol[chip_idx];
                draw_noise_lfsr_matrix(col_x, kbd_y, chip_idx, noise_refresh, n_mode_ui, eff_n_vol, is_paused);
                g_noise_hit_latch[chip_idx] = 0;
                g_noise_hit_vol[chip_idx] = 15;
            } else {
                draw_mini_keyboard(col_x, kbd_y, active_midi_f);
            }
        }

        draw_hline(col_x, ty + row_h - 1, 254, GRAY(25));
    }
}

static void draw_spectrum_freq_labels(int box_x, int box_y, int box_w, int box_h,
                                      int bar_off, int bar_step, int bar_w,
                                      uint32_t sample_rate) {
    static const struct { float hz; const char *label; } ticks[] = {
        {   100.0f, "100" },
        {   500.0f, "500" },
        {  2000.0f, "2K"  },
        {  8000.0f, "8K"  }
    };
    float f_min = 0.0f, f_max = 0.0f;
    get_spectrum_freq_range(sample_rate, &f_min, &f_max);
    float log_span = logf(f_max / f_min);
    if (log_span <= 0.0f) return;

    int label_y = box_y + box_h + 2;
    for (size_t i = 0; i < sizeof(ticks) / sizeof(ticks[0]); i++) {
        if (ticks[i].hz < f_min || ticks[i].hz > f_max) continue;
        float pos = logf(ticks[i].hz / f_min) / log_span * (float)SPECTRUM_BANDS - 0.5f;
        int tick_x = box_x + bar_off + (int)lroundf(pos * (float)bar_step) + (bar_w / 2);
        put_pixel(tick_x, box_y + box_h, GRAY(90));

        int text_w = (int)strlen(ticks[i].label) * 4 - 1;
        int tx = tick_x - (text_w / 2);
        if (tx < box_x) tx = box_x;
        if (tx + text_w > box_x + box_w) tx = box_x + box_w - text_w;
        draw_text_35(tx, label_y, ticks[i].label, GRAY(90));
    }
}

static void draw_spectrum_or_scope_panel(int x, int y_title, int box_w, int box_h, int box_gap,
                                         uint32_t sample_rate) {
    int box2_x = x + box_w + box_gap;
    int box_y = y_title + 11;
    int sub_x = x + (g_is_multi_chip ? 166 : 118);

    if (g_vis_mode == 0) {
        draw_text_57(x, y_title, "SPECTRUM ANALYZER", GRAY(255));
        draw_text_35(sub_x, y_title + 1, "(dBFS -60..0)", GRAY(120));

        draw_rect(x, box_y, box_w, box_h, GRAY(45));
        draw_rect(box2_x, box_y, box_w, box_h, GRAY(45));

        int max_bar_h = box_h - 6;
        int base_y = box_y + box_h - 3;
        int bar_step = (box_w >= 112) ? 7 : 6;
        int bar_w = (box_w >= 112) ? 5 : 4;
        int bar_off = (box_w >= 112) ? 2 : 3;

        for (int b = 0; b < SPECTRUM_BANDS; b++) {
            int h_l = (int)(g_spectrum.bands_l[b] * (float)max_bar_h / 48.0f);
            if (h_l > max_bar_h) h_l = max_bar_h;
            int bx_l = x + bar_off + b * bar_step;
            for (int yy = base_y; yy > base_y - h_l; yy -= 2) {
                draw_hline(bx_l, yy, bar_w, GRAY(190));
            }
            int peak_l = (int)(g_spectrum.peaks_l[b] * (float)max_bar_h / 48.0f);
            if (peak_l > max_bar_h) peak_l = max_bar_h;
            if (peak_l > 1) {
                draw_hline(bx_l, base_y - peak_l, bar_w, GRAY(255));
            }

            int h_r = (int)(g_spectrum.bands_r[b] * (float)max_bar_h / 48.0f);
            if (h_r > max_bar_h) h_r = max_bar_h;
            int bx_r = box2_x + bar_off + b * bar_step;
            for (int yy = base_y; yy > base_y - h_r; yy -= 2) {
                draw_hline(bx_r, yy, bar_w, GRAY(190));
            }
            int peak_r = (int)(g_spectrum.peaks_r[b] * (float)max_bar_h / 48.0f);
            if (peak_r > max_bar_h) peak_r = max_bar_h;
            if (peak_r > 1) {
                draw_hline(bx_r, base_y - peak_r, bar_w, GRAY(255));
            }
        }

        draw_spectrum_freq_labels(x, box_y, box_w, box_h, bar_off, bar_step, bar_w, sample_rate);
        draw_spectrum_freq_labels(box2_x, box_y, box_w, box_h, bar_off, bar_step, bar_w, sample_rate);
    } else {
        draw_text_57(x, y_title, "OSCILLOSCOPE", GRAY(255));
        draw_text_35(sub_x, y_title + 1, "(STEREO WAVE)", GRAY(120));

        draw_rect(x, box_y, box_w, box_h, GRAY(45));
        draw_rect(box2_x, box_y, box_w, box_h, GRAY(45));

        draw_oscilloscope_box(x, box_y, box_w, box_h, g_spectrum.ring_l);
        draw_oscilloscope_box(box2_x, box_y, box_w, box_h, g_spectrum.ring_r);

        draw_text_35(x + 2, box_y + box_h + 2, "CH-L", GRAY(90));
        draw_text_35(box2_x + 2, box_y + box_h + 2, "CH-R", GRAY(90));
    }
}

static void fmt_bytes_short(uint32_t n, char *buf, size_t buflen) {
    if (n >= 1024U * 1024U) {
        snprintf(buf, buflen, "%.2fM", (double)n / (1024.0 * 1024.0));
    } else if (n >= 10U * 1024U) {
        snprintf(buf, buflen, "%uK", (unsigned)((n + 512U) / 1024U));
    } else if (n >= 1024U) {
        snprintf(buf, buflen, "%.1fK", (double)n / 1024.0);
    } else {
        snprintf(buf, buflen, "%uB", (unsigned)n);
    }
}

static void draw_pgm_cpu_and_status_panels(const PlayerWrap *player, uint32_t sample_rate,
                                           bool is_paused, int lx, int rx, int y_title, int y_rows) {
    MicroPGMInfo pi;
    MicroPGMPlaybackStatus ps;
    micro_pgm_get_info(player->pgm, &pi);
    micro_pgm_get_playback_status(player->pgm, &ps);

    // Left Panel: 6502 CPU state
    draw_text_57(lx, y_title, "6502 CPU", GRAY(255));
    char line[64];

    snprintf(line, sizeof(line), "PC:$%04X SP:$%02X", (unsigned)ps.cpu_pc, (unsigned)ps.cpu_sp);
    draw_text_35(lx, y_rows + 0 * 8, line, GRAY(255));

    snprintf(line, sizeof(line), "A:%02X X:%02X Y:%02X", (unsigned)ps.cpu_a, (unsigned)ps.cpu_x, (unsigned)ps.cpu_y);
    draw_text_35(lx, y_rows + 1 * 8, line, GRAY(225));

    char flags[9];
    flags[0] = (ps.cpu_p & 0x80) ? 'N' : '.';
    flags[1] = (ps.cpu_p & 0x40) ? 'V' : '.';
    flags[2] = '-';
    flags[3] = (ps.cpu_p & 0x10) ? 'B' : '.';
    flags[4] = (ps.cpu_p & 0x08) ? 'D' : '.';
    flags[5] = (ps.cpu_p & 0x04) ? 'I' : '.';
    flags[6] = (ps.cpu_p & 0x02) ? 'Z' : '.';
    flags[7] = (ps.cpu_p & 0x01) ? 'C' : '.';
    flags[8] = '\0';
    snprintf(line, sizeof(line), "P:%02X [%s]", (unsigned)ps.cpu_p, flags);
    draw_text_35(lx, y_rows + 2 * 8, line, GRAY(185));

    double elapsed_sec = (sample_rate > 0U && ps.current_sample > 0U)
                             ? ((double)ps.current_sample / (double)sample_rate)
                             : 0.0;
    double eff_mhz = (elapsed_sec > 0.01) ? ((double)ps.total_cpu_cycles / elapsed_sec / 1e6) : 0.0;
    snprintf(line, sizeof(line), "CYC/T:%u %.2fM", (unsigned)ps.last_play_cycles, eff_mhz);
    draw_text_35(lx, y_rows + 3 * 8, line, GRAY(210));

    if (ps.total_cpu_cycles >= 1000000ULL) {
        snprintf(line, sizeof(line), "TOT:%.2fM CYC", (double)ps.total_cpu_cycles / 1e6);
    } else if (ps.total_cpu_cycles >= 1000ULL) {
        snprintf(line, sizeof(line), "TOT:%.1fK CYC", (double)ps.total_cpu_cycles / 1e3);
    } else {
        snprintf(line, sizeof(line), "TOT:%llu CYC", (unsigned long long)ps.total_cpu_cycles);
    }
    draw_text_35(lx, y_rows + 4 * 8, line, GRAY(160));

    snprintf(line, sizeof(line), "TK:%u W:%u", (unsigned)ps.tick_count, (unsigned)ps.samples_to_wait);
    draw_text_35(lx, y_rows + 5 * 8, line, GRAY(160));

    if (pi.data_size > 0U) {
        snprintf(line, sizeof(line), "BANK:%04X ($E000)", (unsigned)ps.data_bank);
    } else {
        snprintf(line, sizeof(line), "BANK:NONE (FLAT)");
    }
    draw_text_35(lx, y_rows + 6 * 8, line, GRAY(140));

    uint32_t st_col = GRAY(220);
    if (ps.cpu_fault) {
        snprintf(line, sizeof(line), "FAULT @$%04X", (unsigned)ps.fault_pc);
        st_col = GRAY(255);
    } else if (ps.is_ended) {
        snprintf(line, sizeof(line), "STAT:ENDED");
        st_col = GRAY(130);
    } else if (is_paused) {
        snprintf(line, sizeof(line), "STAT:PAUSED");
        st_col = GRAY(180);
    } else if (ps.cpu_stopped) {
        snprintf(line, sizeof(line), "STAT:HALTED");
        st_col = GRAY(180);
    } else {
        snprintf(line, sizeof(line), "STAT:RUN FLT:OK");
    }
    draw_text_35(lx, y_rows + 7 * 8, line, st_col);

    // Right Panel: PGM Program & Codec state
    draw_text_57(rx, y_title, "PGM STATUS", GRAY(255));

    snprintf(line, sizeof(line), "IN:%04X PL:%04X", (unsigned)pi.init_addr, (unsigned)pi.play_addr);
    draw_text_35(rx, y_rows + 0 * 8, line, GRAY(255));

    char prg_b[16], dat_b[16];
    fmt_bytes_short(pi.prg_size, prg_b, sizeof(prg_b));
    fmt_bytes_short(pi.data_size, dat_b, sizeof(dat_b));
    snprintf(line, sizeof(line), "PRG:%s DAT:%s", prg_b, dat_b);
    draw_text_35(rx, y_rows + 1 * 8, line, GRAY(210));

    if (pi.pcm_size > 0U) {
        char pc_b[16], pr_b[16];
        fmt_bytes_short(pi.pcm_size, pc_b, sizeof(pc_b));
        fmt_bytes_short(ps.pcm_raw_size, pr_b, sizeof(pr_b));
        const char *tfm = (ps.pcm_transform == 3) ? "PBC" : ((ps.pcm_transform == 1) ? "D1" : ((ps.pcm_transform == 2) ? "ST" : "RAW"));
        snprintf(line, sizeof(line), "PCM:%s/%s %s", pc_b, pr_b, tfm);
    } else {
        snprintf(line, sizeof(line), "PCM:NONE (MODE A)");
    }
    draw_text_35(rx, y_rows + 2 * 8, line, GRAY(195));

    if (ps.huff_ready) {
        snprintf(line, sizeof(line), "DTG:%uR %uS", (unsigned)ps.dt_rule_count, (unsigned)ps.dt_huff_syms);
    } else if (pi.data_size > 0U) {
        snprintf(line, sizeof(line), "MAP:BANKED E000");
    } else {
        snprintf(line, sizeof(line), "MAP:FLAT 1000-CF");
    }
    draw_text_35(rx, y_rows + 3 * 8, line, GRAY(185));

    if (ps.huff_ready) {
        if (ps.dac_stream_active) {
            if (ps.dac_length >= 10000U) {
                char ci_b[16], cl_b[16];
                fmt_bytes_short(ps.dac_cur_idx, ci_b, sizeof(ci_b));
                fmt_bytes_short(ps.dac_length, cl_b, sizeof(cl_b));
                snprintf(line, sizeof(line), "STR:ON %s/%s", ci_b, cl_b);
            } else {
                snprintf(line, sizeof(line), "STR:ON %u/%u", (unsigned)ps.dac_cur_idx, (unsigned)ps.dac_length);
            }
            draw_text_35(rx, y_rows + 4 * 8, line, GRAY(235));
        } else {
            snprintf(line, sizeof(line), "STR:IDLE");
            draw_text_35(rx, y_rows + 4 * 8, line, GRAY(125));
        }
        snprintf(line, sizeof(line), "DT:%u STK:%02u/32", (unsigned)ps.dac_dt_wait, (unsigned)ps.dac_dt_sp);
        draw_text_35(rx, y_rows + 5 * 8, line, GRAY(165));
    } else {
        snprintf(line, sizeof(line), "VER:%u.%02X CH:PGM", (unsigned)((pi.version >> 8) & 0xFF), (unsigned)(pi.version & 0xFF));
        draw_text_35(rx, y_rows + 4 * 8, line, GRAY(160));
        char fsz_b[16];
        fmt_bytes_short(pi.file_size, fsz_b, sizeof(fsz_b));
        snprintf(line, sizeof(line), "FILE:%s", fsz_b);
        draw_text_35(rx, y_rows + 5 * 8, line, GRAY(160));
    }

    snprintf(line, sizeof(line), "LOOP:%u (%s)", (unsigned)ps.loop_count, ps.loop_enabled ? "ON" : "OFF");
    draw_text_35(rx, y_rows + 6 * 8, line, GRAY(150));

    uint16_t fs = pi.frame_samples ? pi.frame_samples : 735U;
    snprintf(line, sizeof(line), "FRM:%u %.2fHZ", (unsigned)fs, 44100.0 / (double)fs);
    draw_text_35(rx, y_rows + 7 * 8, line, GRAY(140));
}

static void render_gui_frame(PlayerWrap *player, const char *track_title,
                             uint32_t sample_rate, int volume_pct,
                             bool is_paused) {
    for (int i = 0; i < g_canvas_w * g_canvas_h; i++) {
        g_fb[i] = GRAY(0);
    }

    MicroVGMInfo info;
    pw_get_info(player, &info);
    MicroVGMPlaybackStatus status;
    pw_get_status(player, &status);

    // Header bar
    draw_text_57(4, 4, player->is_pgm ? "MicroPGM" : "MicroOPN", GRAY(255));

    int title_max = g_is_multi_chip ? 36 : 16;
    char short_fn[48];
    snprintf(short_fn, sizeof(short_fn), "%.*s", title_max, track_title);
    draw_text_35(64, 5, short_fn, GRAY(180));

    int play_x = g_is_multi_chip ? 220 : 148;
    int loop_x = g_is_multi_chip ? 264 : 190;
    int intp_x = g_is_multi_chip ? 302 : 232;

    const char *st_tag = is_paused ? "[PAUS]" : (player->ended ? "[STOP]" : "[PLAY]");
    draw_text_57(play_x, 4, st_tag, is_paused ? GRAY(220) : (player->ended ? GRAY(120) : GRAY(255)));
    draw_text_35(loop_x, 5, player->loop_enabled ? "[LOOP]" : "[1-PL]", player->loop_enabled ? GRAY(255) : GRAY(100));
    draw_text_35(intp_x, 5, player->pcm_interp_enabled ? "[INTP]" : "[RAW-]", player->pcm_interp_enabled ? GRAY(255) : GRAY(100));

    if (g_is_multi_chip) {
        char cfg_badge[24];
        snprintf(cfg_badge, sizeof(cfg_badge), "[%uOPN+%uPSG]", info.opn2_count, info.sn76489_count);
        draw_text_35(344, 5, cfg_badge, GRAY(220));
    }

    uint32_t total_sec = (sample_rate > 0) ? (status.current_sample / sample_rate) : 0;
    uint32_t file_sec  = (44100 > 0) ? (info.total_samples / 44100) : 0;
    uint32_t csecs     = (sample_rate > 0) ? ((status.current_sample % sample_rate) * 100 / sample_rate) : 0;
    char time_str[32];
    snprintf(time_str, sizeof(time_str), "%02u:%02u.%02u / %02u:%02u",
             total_sec / 60, total_sec % 60, csecs, file_sec / 60, file_sec % 60);
    draw_text_35(g_is_multi_chip ? 440 : 272, 5, time_str, GRAY(240));

    char vol_str[16];
    snprintf(vol_str, sizeof(vol_str), "VOL:%3d%%", volume_pct);
    draw_text_35(g_is_multi_chip ? 630 : 386, 5, vol_str, GRAY(200));

    char rate_str[16];
    snprintf(rate_str, sizeof(rate_str), "%2.1fk", (float)sample_rate / 1000.0f);
    draw_text_35(g_is_multi_chip ? 726 : 444, 5, rate_str, GRAY(130));

    // Progress bar
    draw_hline(0, 16, g_canvas_w, GRAY(45));
    double progress = (status.total_samples > 0) ?
                      ((double)status.current_sample / (double)status.total_samples) : 0.0;
    if (progress > 1.0) progress = 1.0;
    if (progress < 0.0) progress = 0.0;
    int filled_w = (int)(progress * (double)g_canvas_w);
    draw_hline(0, 17, filled_w, GRAY(255));
    draw_hline(0, 18, g_canvas_w, GRAY(45));

    bool has_opn1 = (info.opn2_count >= 1);
    bool has_opn2 = (info.opn2_count >= 2);
    bool has_sn1  = (info.sn76489_count >= 1);
    bool has_sn2  = (info.sn76489_count >= 2);

    if (!g_is_multi_chip) {
        // Single-chip layout (480x272)
        draw_vline(262, 19, 239, GRAY(50));
        render_chip_set_column(player, &info, &status, 4, 21, 23, 0, true, true, is_paused);

        draw_spectrum_or_scope_panel(268, 22, 102, 54, 4, sample_rate);
        draw_hline(264, 98, 214, GRAY(50));

        draw_text_57(268, 102, "TONE PARAMETERS", GRAY(255));
        draw_text_35(268, 113, "CH ALG FB PAN TL1 TL2 TL3 TL4 FNUM BLK", GRAY(130));
        draw_opn_tone_rows(player, 0, true, 268, 122, 8);
        draw_psg_summary_line(player, 0, true, 268, 171, "PSG");
        draw_hline(264, 180, 214, GRAY(50));

        draw_vline(371, 180, 78, GRAY(50));
        if (player->is_pgm) {
            draw_pgm_cpu_and_status_panels(player, sample_rate, is_paused, 268, 376, 183, 194);
        } else {
            draw_text_57(268, 183, "OPN2 LOG", GRAY(255));
            int opn_count = g_log_opn_total < 8 ? g_log_opn_total : 8;
            int o_idx = (g_log_opn_head - 1 + MAX_LOG_ENTRIES) % MAX_LOG_ENTRIES;
            for (int i = 0; i < opn_count; i++) {
                int ry = 194 + i * 8;
                uint32_t col = (i == 0) ? GRAY(255) : (i < 3 ? GRAY(190) : GRAY(110));
                draw_text_35(268, ry, g_log_opn[o_idx].desc, col);
                o_idx = (o_idx - 1 + MAX_LOG_ENTRIES) % MAX_LOG_ENTRIES;
            }

            draw_text_57(376, 183, "SN76489 LOG", GRAY(255));
            int sn_count = g_log_sn_total < 8 ? g_log_sn_total : 8;
            int s_idx = (g_log_sn_head - 1 + MAX_LOG_ENTRIES) % MAX_LOG_ENTRIES;
            for (int i = 0; i < sn_count; i++) {
                int ry = 194 + i * 8;
                uint32_t col = (i == 0) ? GRAY(255) : (i < 3 ? GRAY(190) : GRAY(110));
                draw_text_35(376, ry, g_log_sn[s_idx].desc, col);
                s_idx = (s_idx - 1 + MAX_LOG_ENTRIES) % MAX_LOG_ENTRIES;
            }
        }

        draw_hline(0, 258, g_canvas_w, GRAY(50));
        draw_text_35(4, 262, "[SPC] PAUSE  [<-/->] SEEK  [L] LOOP  [I] INTP  [+/-] VOL  [1-4/F] SCALE  [Q] QUIT", GRAY(150));
    } else {
        // Dual-chip 3-column layout (768x320)
        draw_vline(261, 19, 285, GRAY(50));
        draw_vline(522, 19, 285, GRAY(50));

        // Column 1: Chip Set #1
        draw_text_35(4, 22, "CHIP SET #1", GRAY(240));
        char s1_lbl[32];
        snprintf(s1_lbl, sizeof(s1_lbl), "[OPN2#1:%s  PSG#1:%s]", has_opn1 ? "ON " : "OFF", has_sn1 ? "ON " : "OFF");
        draw_text_35(140, 22, s1_lbl, GRAY(150));
        draw_hline(4, 30, 254, GRAY(45));
        render_chip_set_column(player, &info, &status, 4, 32, 27, 0, has_opn1, has_sn1, is_paused);

        // Column 2: Chip Set #2
        draw_text_35(265, 22, "CHIP SET #2", GRAY(240));
        char s2_lbl[32];
        snprintf(s2_lbl, sizeof(s2_lbl), "[OPN2#2:%s  PSG#2:%s]", has_opn2 ? "ON " : "OFF", has_sn2 ? "ON " : "OFF");
        draw_text_35(401, 22, s2_lbl, GRAY(150));
        draw_hline(265, 30, 254, GRAY(45));
        render_chip_set_column(player, &info, &status, 265, 32, 27, 1, has_opn2, has_sn2, is_paused);

        // Column 3: Stereo spectrum/oscilloscope, tone table, and register logs
        draw_spectrum_or_scope_panel(530, 21, 114, 56, 6, sample_rate);
        draw_hline(524, 99, 242, GRAY(50));

        draw_text_57(530, 102, "TONE PARAMETERS", GRAY(255));
        draw_text_35(530, 112, "CH  ALG FB PAN TL1 TL2 TL3 TL4 FNUM BLK", GRAY(130));
        draw_opn_tone_rows(player, 0, has_opn1, 530, 120, 7);
        draw_hline(530, 162, 234, GRAY(25));
        draw_opn_tone_rows(player, 1, has_opn2, 530, 164, 7);
        draw_psg_summary_line(player, 0, has_sn1, 530, 208, "P1");
        draw_psg_summary_line(player, 1, has_sn2, 530, 216, "P2");
        draw_hline(524, 224, 242, GRAY(50));

        draw_vline(646, 224, 80, GRAY(50));
        if (player->is_pgm) {
            draw_pgm_cpu_and_status_panels(player, sample_rate, is_paused, 530, 651, 227, 238);
        } else {
            draw_text_57(530, 227, "OPN2 LOG", GRAY(255));
            int opn_count = g_log_opn_total < 8 ? g_log_opn_total : 8;
            int o_idx = (g_log_opn_head - 1 + MAX_LOG_ENTRIES) % MAX_LOG_ENTRIES;
            for (int i = 0; i < opn_count; i++) {
                int ry = 238 + i * 8;
                uint32_t col = (i == 0) ? GRAY(255) : (i < 3 ? GRAY(190) : GRAY(110));
                draw_text_35(530, ry, g_log_opn[o_idx].desc, col);
                o_idx = (o_idx - 1 + MAX_LOG_ENTRIES) % MAX_LOG_ENTRIES;
            }

            draw_text_57(651, 227, "SN76489 LOG", GRAY(255));
            int sn_count = g_log_sn_total < 8 ? g_log_sn_total : 8;
            int s_idx = (g_log_sn_head - 1 + MAX_LOG_ENTRIES) % MAX_LOG_ENTRIES;
            for (int i = 0; i < sn_count; i++) {
                int ry = 238 + i * 8;
                uint32_t col = (i == 0) ? GRAY(255) : (i < 3 ? GRAY(190) : GRAY(110));
                draw_text_35(651, ry, g_log_sn[s_idx].desc, col);
                s_idx = (s_idx - 1 + MAX_LOG_ENTRIES) % MAX_LOG_ENTRIES;
            }
        }

        // Footer bar
        draw_hline(0, 304, g_canvas_w, GRAY(50));
        draw_text_35(4, 309, "[SPC] PAUSE  [<-/->] SEEK  [L] LOOP  [I] INTP  [V] VIEW  [+/-] VOL  [1-4/F] SCALE  [Q] QUIT", GRAY(150));
    }
}

// Save current framebuffer as a 24-bit BMP file
static void save_bmp_snapshot(const char *filename) {
    FILE *f = fopen(filename, "wb");
    if (!f) return;
    int row_stride = (g_canvas_w * 3 + 3) & ~3;
    uint32_t img_size = (uint32_t)row_stride * (uint32_t)g_canvas_h;
    uint32_t file_size = 54 + img_size;
    uint8_t hdr[54] = {
        'B', 'M',
        file_size & 0xFF, (file_size >> 8) & 0xFF, (file_size >> 16) & 0xFF, (file_size >> 24) & 0xFF,
        0, 0, 0, 0,
        54, 0, 0, 0,
        40, 0, 0, 0,
        g_canvas_w & 0xFF, (g_canvas_w >> 8) & 0xFF, (g_canvas_w >> 16) & 0xFF, (g_canvas_w >> 24) & 0xFF,
        g_canvas_h & 0xFF, (g_canvas_h >> 8) & 0xFF, (g_canvas_h >> 16) & 0xFF, (g_canvas_h >> 24) & 0xFF,
        1, 0,
        24, 0,
        0, 0, 0, 0,
        img_size & 0xFF, (img_size >> 8) & 0xFF, (img_size >> 16) & 0xFF, (img_size >> 24) & 0xFF,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    };
    fwrite(hdr, 1, 54, f);
    uint8_t *row_buf = (uint8_t *)calloc(1, row_stride);
    for (int y = g_canvas_h - 1; y >= 0; y--) {
        for (int x = 0; x < g_canvas_w; x++) {
            uint32_t c = g_fb[y * g_canvas_w + x];
            uint8_t g = (c >> 16) & 0xFF;
            row_buf[x * 3 + 0] = g;
            row_buf[x * 3 + 1] = g;
            row_buf[x * 3 + 2] = g;
        }
        fwrite(row_buf, 1, row_stride, f);
    }
    free(row_buf);
    fclose(f);
}

#if defined(HAVE_SDL2) && (HAVE_SDL2 == 1)
static void player_seek_sample(PlayerWrap *player, uint32_t target_sample) {
    if (target_sample >= player->total_samples && !player->loop_enabled) {
        player->ended = 1;
        return;
    }
    if (target_sample < player->samples_rendered) {
        pw_restart(player);
    }
    int16_t dummy_l[1024];
    int16_t dummy_r[1024];
    while (player->samples_rendered < target_sample && !player->ended) {
        uint32_t diff = target_sample - player->samples_rendered;
        size_t n = diff > 1024 ? 1024 : diff;
        size_t done = pw_render(player, dummy_l, dummy_r, n);
        if (done == 0) break;
    }
}
#endif

// Application entry point and playback loop

static size_t render_audio_chunk_with_dac_capture(PlayerWrap *player, int16_t *audio_buf, size_t frames) {
    size_t rendered = 0;
    MicroOPN2 *opn1 = pw_get_opn2_ex(player, 0);
    MicroOPN2 *opn2 = pw_get_opn2_ex(player, 1);
    for (size_t i = 0; i < frames; i++) {
        int16_t l = 0, r = 0;
        if (!pw_render_sample(player, &l, &r)) break;
        audio_buf[i * 2 + 0] = l;
        audio_buf[i * 2 + 1] = r;
        g_dac_ring[0][g_dac_ring_pos[0]] = (opn1 && opn1->dac_enabled) ? opn1->dac_sample : 0;
        g_dac_ring_pos[0] = (g_dac_ring_pos[0] + 1) % FFT_POINTS;
        g_dac_ring[1][g_dac_ring_pos[1]] = (opn2 && opn2->dac_enabled) ? opn2->dac_sample : 0;
        g_dac_ring_pos[1] = (g_dac_ring_pos[1] + 1) % FFT_POINTS;
        rendered++;
    }
    return rendered;
}

int main(int argc, char **argv) {
    const char *filename = NULL;
    uint32_t sample_rate = 44100;
    int volume_pct = 100;
    bool benchmark_mode = false;
    int window_scale = 2; // Default 2x window scaling
    bool pcm_interp = false;
    const char *snapshot_out = NULL;
    uint32_t snapshot_sec = 0;
    bool snapshot_done = false;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-r") == 0 && i + 1 < argc) {
            sample_rate = (uint32_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--scale") == 0 && i + 1 < argc) {
            window_scale = atoi(argv[++i]);
            if (window_scale < 1 || window_scale > 4) window_scale = 2;
        } else if (strcmp(argv[i], "-i") == 0 || strcmp(argv[i], "--interp") == 0) {
            pcm_interp = true;
        } else if (strcmp(argv[i], "--scope") == 0) {
            g_vis_mode = 1;
        } else if (strcmp(argv[i], "--benchmark") == 0) {
            benchmark_mode = true;
        } else if (strcmp(argv[i], "--snapshot") == 0 && i + 1 < argc) {
            snapshot_out = argv[++i];
        } else if (strcmp(argv[i], "--snapshot-sec") == 0 && i + 1 < argc) {
            snapshot_sec = (uint32_t)atoi(argv[++i]);
        } else if (argv[i][0] != '-') {
            filename = argv[i];
        }
    }

    if (!filename) {
        fprintf(stderr, "Usage: %s <file.vgm|file.pgm> [-r sample_rate] [-i/--interp] [--scale 1..4] [--scope] [--benchmark] [--snapshot out.bmp] [--snapshot-sec N]\n", argv[0]);
        return 1;
    }

    FILE *f = fopen(filename, "rb");
    if (!f) {
        fprintf(stderr, "Error: Unable to open '%s': %s\n", filename, strerror(errno));
        return 1;
    }
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);

    if (fsize < 64) {
        fprintf(stderr, "Error: File too small to be a valid VGM\n");
        fclose(f);
        return 1;
    }

    uint8_t *vgm_data = (uint8_t *)malloc((size_t)fsize);
    if (!vgm_data) {
        fprintf(stderr, "Error: Out of memory loading VGM data\n");
        fclose(f);
        return 1;
    }
    if (fread(vgm_data, 1, (size_t)fsize, f) != (size_t)fsize) {
        fprintf(stderr, "Error: Failed to read VGM data\n");
        free(vgm_data);
        fclose(f);
        return 1;
    }
    fclose(f);

    PlayerWrap player;
    memset(&player, 0, sizeof(player));
    player.is_pgm = micro_pgm_is_pgm(vgm_data, (uint32_t)fsize);
    player.loop_enabled = 1;
    player.pcm_interp_enabled = pcm_interp ? 1 : 0;

    if (player.is_pgm) {
        player.pgm = micro_pgm_create();
        int err = player.pgm ? micro_pgm_init(player.pgm, vgm_data, (uint32_t)fsize, sample_rate) : -1;
        if (err != 0) {
            fprintf(stderr, "Error: Failed to parse PGM header (code: %d)\n", err);
            if (player.pgm) micro_pgm_destroy(player.pgm);
            free(vgm_data);
            return 1;
        }
        micro_pgm_set_reg_write_hook(player.pgm, on_reg_write, &player);
        if (pcm_interp) micro_pgm_set_pcm_interpolation(player.pgm, 1);
    } else {
        int err = micro_vgm_init(&player.vgm, vgm_data, (uint32_t)fsize, sample_rate);
        if (err != 0) {
            fprintf(stderr, "Error: Failed to parse VGM header (code: %d)\n", err);
            free(vgm_data);
            return 1;
        }
        micro_vgm_set_reg_write_hook(&player.vgm, on_reg_write, &player);
        if (pcm_interp) micro_vgm_set_pcm_interpolation(&player.vgm, 1);
    }

    // Select canvas dimensions based on single- or dual-chip layout
    MicroVGMInfo init_info;
    pw_get_info(&player, &init_info);
    player.total_samples = init_info.total_samples;
    pw_sync(&player);
    g_is_multi_chip = (init_info.opn2_count > 1 || init_info.sn76489_count > 1);
    g_canvas_w = g_is_multi_chip ? MULTI_CANVAS_W : SINGLE_CANVAS_W;
    g_canvas_h = g_is_multi_chip ? MULTI_CANVAS_H : SINGLE_CANVAS_H;

    char track_title[256];
    if (player.is_pgm) {
        const char *slash = strrchr(filename, '/');
        snprintf(track_title, sizeof(track_title), "%s", slash ? slash + 1 : filename);
    } else {
        get_track_title(vgm_data, (size_t)fsize, filename, track_title, sizeof(track_title));
    }

    struct sigaction sa;
    sa.sa_handler = sig_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    bool use_gui = !benchmark_mode;
#if defined(HAVE_SDL2) && (HAVE_SDL2 == 1)
    SDL_Window *window = NULL;
    SDL_Renderer *renderer = NULL;
    SDL_Texture *texture = NULL;
    SDL_AudioDeviceID audio_dev = 0;

    if (use_gui) {
        if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO) != 0) {
            fprintf(stderr, "Error: SDL_Init failed (%s)\n", SDL_GetError());
            free(vgm_data);
            return 1;
        }
        SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "nearest");

        char win_title[300];
        snprintf(win_title, sizeof(win_title), "MicroOPN Monitor - %s", track_title);

        window = SDL_CreateWindow(win_title,
                                  SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                  g_canvas_w * window_scale, g_canvas_h * window_scale,
                                  SDL_WINDOW_RESIZABLE | SDL_WINDOW_SHOWN);
        if (!window) {
            fprintf(stderr, "Error: SDL_CreateWindow failed (%s)\n", SDL_GetError());
            SDL_Quit();
            free(vgm_data);
            return 1;
        }

        renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
        if (!renderer) {
            renderer = SDL_CreateRenderer(window, -1, 0);
        }
        if (!renderer) {
            fprintf(stderr, "Error: SDL_CreateRenderer failed (%s)\n", SDL_GetError());
            SDL_DestroyWindow(window);
            SDL_Quit();
            free(vgm_data);
            return 1;
        }
        SDL_RenderSetLogicalSize(renderer, g_canvas_w, g_canvas_h);

        texture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ARGB8888,
                                    SDL_TEXTUREACCESS_STREAMING, g_canvas_w, g_canvas_h);
        if (!texture) {
            fprintf(stderr, "Error: SDL_CreateTexture failed (%s)\n", SDL_GetError());
            SDL_DestroyRenderer(renderer);
            SDL_DestroyWindow(window);
            SDL_Quit();
            free(vgm_data);
            return 1;
        }

        SDL_AudioSpec desired, obtained;
        SDL_zero(desired);
        desired.freq = sample_rate;
        desired.format = AUDIO_S16SYS;
        desired.channels = 2;
        desired.samples = CHUNK_FRAMES;
        desired.callback = NULL;

        audio_dev = SDL_OpenAudioDevice(NULL, 0, &desired, &obtained, 0);
        if (audio_dev > 0) {
            sample_rate = obtained.freq;
            if (player.is_pgm) {
                micro_pgm_init(player.pgm, vgm_data, (uint32_t)fsize, sample_rate);
                micro_pgm_set_reg_write_hook(player.pgm, on_reg_write, &player);
                if (pcm_interp) micro_pgm_set_pcm_interpolation(player.pgm, 1);
            } else {
                micro_vgm_init(&player.vgm, vgm_data, (uint32_t)fsize, sample_rate);
                micro_vgm_set_reg_write_hook(&player.vgm, on_reg_write, &player);
                if (pcm_interp) micro_vgm_set_pcm_interpolation(&player.vgm, 1);
            }
            pw_sync(&player);
            SDL_PauseAudioDevice(audio_dev, 0);
        }
    }
#else
    if (use_gui) {
        fprintf(stderr, "Error: vgmplayer requires SDL2 support.\n");
        free(vgm_data);
        return 1;
    }
#endif

    bool is_paused = false;
    int16_t audio_buf[CHUNK_FRAMES * 2];

#if defined(HAVE_SDL2) && (HAVE_SDL2 == 1)
    bool is_muted = false;
    uint32_t last_frame_time = SDL_GetTicks();
#endif

    while (g_running && (!player.ended || player.loop_enabled)) {
        // Handle SDL2 GUI events
        if (use_gui) {
#if defined(HAVE_SDL2) && (HAVE_SDL2 == 1)
            SDL_Event event;
            while (SDL_PollEvent(&event)) {
                if (event.type == SDL_QUIT) {
                    g_running = 0;
                } else if (event.type == SDL_KEYDOWN) {
                    SDL_Keycode key = event.key.keysym.sym;
                    if (key == SDLK_ESCAPE || key == SDLK_q) {
                        g_running = 0;
                    } else if (key == SDLK_SPACE) {
                        is_paused = !is_paused;
                        if (audio_dev > 0) SDL_PauseAudioDevice(audio_dev, is_paused ? 1 : 0);
                    } else if (key == SDLK_r) {
                        pw_restart(&player);
                        if (audio_dev > 0) SDL_ClearQueuedAudio(audio_dev);
                    } else if (key == SDLK_l) {
                        pw_set_loop(&player, !player.loop_enabled);
                    } else if (key == SDLK_i) {
                        pcm_interp = !pcm_interp;
                        pw_set_interp(&player, pcm_interp ? 1 : 0);
                    } else if (key == SDLK_v) {
                        g_vis_mode = !g_vis_mode;
                    } else if (key == SDLK_m) {
                        is_muted = !is_muted;
                    } else if (key == SDLK_1) {
                        window_scale = 1;
                        SDL_SetWindowSize(window, g_canvas_w * 1, g_canvas_h * 1);
                        SDL_SetWindowPosition(window, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
                    } else if (key == SDLK_2) {
                        window_scale = 2;
                        SDL_SetWindowSize(window, g_canvas_w * 2, g_canvas_h * 2);
                        SDL_SetWindowPosition(window, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
                    } else if (key == SDLK_3) {
                        window_scale = 3;
                        SDL_SetWindowSize(window, g_canvas_w * 3, g_canvas_h * 3);
                        SDL_SetWindowPosition(window, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
                    } else if (key == SDLK_4) {
                        window_scale = 4;
                        SDL_SetWindowSize(window, g_canvas_w * 4, g_canvas_h * 4);
                        SDL_SetWindowPosition(window, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
                    } else if (key == SDLK_f) {
                        uint32_t flags = SDL_GetWindowFlags(window);
                        SDL_SetWindowFullscreen(window, (flags & SDL_WINDOW_FULLSCREEN_DESKTOP) ? 0 : SDL_WINDOW_FULLSCREEN_DESKTOP);
                    } else if (key == SDLK_RIGHT) {
                        uint32_t jump = sample_rate * 5;
                        player_seek_sample(&player, player.samples_rendered + jump);
                        if (audio_dev > 0) SDL_ClearQueuedAudio(audio_dev);
                    } else if (key == SDLK_LEFT) {
                        uint32_t jump = sample_rate * 5;
                        uint32_t target = (player.samples_rendered > jump) ? (player.samples_rendered - jump) : 0;
                        player_seek_sample(&player, target);
                        if (audio_dev > 0) SDL_ClearQueuedAudio(audio_dev);
                    } else if (key == SDLK_UP || key == SDLK_EQUALS || key == SDLK_PLUS) {
                        volume_pct = (volume_pct + 5 > 100) ? 100 : volume_pct + 5;
                    } else if (key == SDLK_DOWN || key == SDLK_MINUS) {
                        volume_pct = (volume_pct - 5 < 0) ? 0 : volume_pct - 5;
                    }
                } else if (event.type == SDL_MOUSEBUTTONDOWN && event.button.button == SDL_BUTTON_LEFT) {
                    int lx = event.button.x;
                    int ly = event.button.y;

                    int play_x = g_is_multi_chip ? 220 : 148;
                    int loop_x = g_is_multi_chip ? 264 : 190;
                    int intp_x = g_is_multi_chip ? 302 : 232;
                    int vis_x  = g_is_multi_chip ? 524 : 264;

                    // Header bar and progress bar click actions
                    if (ly >= 0 && ly <= 18) {
                        if (lx >= play_x && lx <= play_x + 38) {
                            is_paused = !is_paused;
                            if (audio_dev > 0) SDL_PauseAudioDevice(audio_dev, is_paused ? 1 : 0);
                        } else if (lx >= loop_x && lx <= loop_x + 34) {
                            pw_set_loop(&player, !player.loop_enabled);
                        } else if (lx >= intp_x && lx <= intp_x + 34) {
                            pcm_interp = !pcm_interp;
                            pw_set_interp(&player, pcm_interp ? 1 : 0);
                        } else if (ly >= 15 && ly <= 18) {
                            float p = (float)lx / (float)g_canvas_w;
                            if (p < 0.0f) p = 0.0f;
                            if (p > 1.0f) p = 1.0f;
                            uint32_t target = (uint32_t)(p * (float)player.total_samples);
                            player_seek_sample(&player, target);
                            if (audio_dev > 0) SDL_ClearQueuedAudio(audio_dev);
                        }
                    } else if (lx >= vis_x && lx < g_canvas_w && ly >= 19 && ly <= 99) {
                        // Toggle between spectrum analyzer and oscilloscope
                        g_vis_mode = !g_vis_mode;
                    }
                }
            }
#endif
        }

        // Synthesize audio and feed queue
        if (!is_paused) {
#if defined(HAVE_SDL2) && (HAVE_SDL2 == 1)
            if (use_gui && audio_dev > 0) {
                uint32_t queued = SDL_GetQueuedAudioSize(audio_dev);
                uint32_t target_bytes = AUDIO_QUEUE_TARGET * 2 * sizeof(int16_t);
                while (queued < target_bytes && !player.ended) {
                    size_t rendered = render_audio_chunk_with_dac_capture(&player, audio_buf, CHUNK_FRAMES);
                    if (rendered == 0) break;

                    int eff_vol = is_muted ? 0 : volume_pct;
                    if (eff_vol != 100) {
                        for (size_t s = 0; s < rendered * 2; s++) {
                            audio_buf[s] = (int16_t)(((int32_t)audio_buf[s] * eff_vol) / 100);
                        }
                    }

                    spectrum_push_samples(audio_buf, rendered);
                    SDL_QueueAudio(audio_dev, audio_buf, rendered * 2 * sizeof(int16_t));
                    queued += rendered * 2 * sizeof(int16_t);
                }
            } else
#endif
            {
                size_t rendered = render_audio_chunk_with_dac_capture(&player, audio_buf, CHUNK_FRAMES);
                if (rendered > 0) {
                    spectrum_push_samples(audio_buf, rendered);
                }
            }
        }

        // Render GUI frame or snapshot
        if (use_gui) {
#if defined(HAVE_SDL2) && (HAVE_SDL2 == 1)
            spectrum_update(sample_rate);
            render_gui_frame(&player, track_title, sample_rate, volume_pct, is_paused);

            if (snapshot_out && !snapshot_done && player.samples_rendered >= (snapshot_sec * sample_rate)) {
                save_bmp_snapshot(snapshot_out);
                snapshot_done = true;
                if (snapshot_sec > 0) g_running = 0;
            }

            SDL_UpdateTexture(texture, NULL, g_fb, g_canvas_w * (int)sizeof(uint32_t));
            SDL_RenderClear(renderer);
            SDL_RenderCopy(renderer, texture, NULL, NULL);
            SDL_RenderPresent(renderer);

            uint32_t now = SDL_GetTicks();
            uint32_t elapsed = now - last_frame_time;
            if (elapsed < 16) {
                SDL_Delay(16 - elapsed);
            }
            last_frame_time = SDL_GetTicks();
#endif
        } else if (snapshot_out && !snapshot_done && player.samples_rendered >= (snapshot_sec * sample_rate)) {
            spectrum_update(sample_rate);
            render_gui_frame(&player, track_title, sample_rate, volume_pct, is_paused);
            save_bmp_snapshot(snapshot_out);
            snapshot_done = true;
            g_running = 0;
        }
    }

    if (snapshot_out && !snapshot_done) {
        spectrum_update(sample_rate);
        render_gui_frame(&player, track_title, sample_rate, volume_pct, is_paused);
        save_bmp_snapshot(snapshot_out);
    }

#if defined(HAVE_SDL2) && (HAVE_SDL2 == 1)
    if (use_gui) {
        if (audio_dev > 0) SDL_CloseAudioDevice(audio_dev);
        if (texture) SDL_DestroyTexture(texture);
        if (renderer) SDL_DestroyRenderer(renderer);
        if (window) SDL_DestroyWindow(window);
        SDL_Quit();
    }
#endif

    if (player.pgm) micro_pgm_destroy(player.pgm);
    free(vgm_data);
    return 0;
}
