// Renders a VGM or 6502-driven PGM file to a 16-bit stereo PCM WAV file.
// SPDX-License-Identifier: MIT

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include "micro_vgm.h"
#include "micro_pgm.h"

// Write a 44-byte RIFF/WAVE PCM header
static void write_wav_header(FILE *f, uint32_t num_samples, uint32_t sample_rate) {
    uint32_t byte_rate = sample_rate * 2 * 2;
    uint32_t data_size = num_samples * 2 * 2;
    uint32_t riff_size = 36 + data_size;

    fwrite("RIFF", 1, 4, f);
    fwrite(&riff_size, 4, 1, f);
    fwrite("WAVE", 1, 4, f);
    fwrite("fmt ", 1, 4, f);

    uint32_t subchunk1_size = 16;
    uint16_t audio_format = 1; // PCM
    uint16_t num_channels = 2; // Stereo
    uint16_t block_align = 4;  // 2 channels * 2 bytes
    uint16_t bits_per_sample = 16;

    fwrite(&subchunk1_size, 4, 1, f);
    fwrite(&audio_format, 2, 1, f);
    fwrite(&num_channels, 2, 1, f);
    fwrite(&sample_rate, 4, 1, f);
    fwrite(&byte_rate, 4, 1, f);
    fwrite(&block_align, 2, 1, f);
    fwrite(&bits_per_sample, 2, 1, f);

    fwrite("data", 1, 4, f);
    fwrite(&data_size, 4, 1, f);
}

int main(int argc, char *argv[]) {
    const char *in_filename = NULL;
    const char *wav_filename = "output.wav";
    uint32_t render_seconds = 30;
    int pcm_interp = 0;

    int pos_idx = 0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-i") == 0 || strcmp(argv[i], "--interp") == 0) {
            pcm_interp = 1;
        } else {
            pos_idx++;
            if (pos_idx == 1) in_filename = argv[i];
            else if (pos_idx == 2) wav_filename = argv[i];
            else if (pos_idx == 3) render_seconds = (uint32_t)atoi(argv[i]);
        }
    }

    if (!in_filename) {
        fprintf(stderr, "Usage: %s <input.vgm|input.pgm> [output.wav] [seconds] [-i|--interp]\n", argv[0]);
        return 1;
    }

    printf("=====================================================\n");
    printf(" MicroOPN - Lightweight All-Integer OPN2+PSG Engine  \n");
    printf("=====================================================\n");
    printf("Input File: %s\n", in_filename);
    printf("Output WAV: %s\n", wav_filename);
    printf("PCM Interp: %s\n", pcm_interp ? "Enabled (Linear)" : "Disabled (Raw ZOH)");

    FILE *f = fopen(in_filename, "rb");
    if (!f) {
        fprintf(stderr, "Error: Cannot open input file '%s'\n", in_filename);
        return 1;
    }

    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);

    uint8_t *file_buf = (uint8_t *)malloc((size_t)fsize);
    if (!file_buf) {
        fclose(f);
        fprintf(stderr, "Error: Out of memory reading %ld bytes\n", fsize);
        return 1;
    }

    if (fread(file_buf, 1, (size_t)fsize, f) != (size_t)fsize) {
        free(file_buf);
        fclose(f);
        fprintf(stderr, "Error: Failed to read input data\n");
        return 1;
    }
    fclose(f);

    uint32_t sample_rate = 44100;
    int is_pgm = micro_pgm_is_pgm(file_buf, (uint32_t)fsize);

    MicroVGM vgm_player;
    MicroPGM *pgm_player = NULL;
    uint32_t song_total_44k = 0;

    if (is_pgm) {
        pgm_player = micro_pgm_create();
        if (!pgm_player) {
            fprintf(stderr, "Error: micro_pgm_create failed\n");
            free(file_buf);
            return 1;
        }
        int err = micro_pgm_init(pgm_player, file_buf, (uint32_t)fsize, sample_rate);
        if (err != 0) {
            fprintf(stderr, "Error: micro_pgm_init failed with code %d\n", err);
            micro_pgm_destroy(pgm_player);
            free(file_buf);
            return 1;
        }
        micro_pgm_set_loop(pgm_player, 0);
        if (pcm_interp) micro_pgm_set_pcm_interpolation(pgm_player, 1);

        MicroPGMInfo info;
        micro_pgm_get_info(pgm_player, &info);
        song_total_44k = info.total_samples;

        printf("\n[PGM Header Info (6502 CPU)]\n");
        printf("  PGM Version   : %u.%02x\n", (info.version >> 8) & 0xFF, info.version & 0xFF);
        printf("  YM2612 Clock  : %u Hz (x%u)\n", info.ym2612_clock, info.opn2_count);
        printf("  SN76489 Clock : %u Hz (x%u)\n", info.sn76489_clock, info.sn76489_count);
        printf("  6502 Entry    : load=0x%04X init=0x%04X play=0x%04X\n",
               info.load_addr, info.init_addr, info.play_addr);
        printf("  Sections      : PRG=%u B, Data=%u B, PCM=%u B\n",
               info.prg_size, info.data_size, info.pcm_size);
        printf("  Frame Samples : %u (%.2f Hz)\n",
               info.frame_samples, info.frame_samples ? 44100.0 / info.frame_samples : 0.0);
        printf("  Total Samples : %u (%.2f seconds)\n",
               info.total_samples, (double)info.total_samples / 44100.0);
    } else {
        int err = micro_vgm_init(&vgm_player, file_buf, (uint32_t)fsize, sample_rate);
        if (err != 0) {
            fprintf(stderr, "Error: micro_vgm_init failed with code %d\n", err);
            free(file_buf);
            return 1;
        }
        micro_vgm_set_loop(&vgm_player, 0);
        if (pcm_interp) micro_vgm_set_pcm_interpolation(&vgm_player, 1);

        MicroVGMInfo info;
        micro_vgm_get_info(&vgm_player, &info);
        song_total_44k = info.total_samples;

        printf("\n[VGM Header Info]\n");
        printf("  VGM Version   : %u.%02x\n", (info.version >> 8) & 0xFF, info.version & 0xFF);
        printf("  YM2612 Clock  : %u Hz\n", info.ym2612_clock);
        printf("  SN76489 Clock : %u Hz\n", info.sn76489_clock);
        printf("  Data Offset   : 0x%X\n", info.data_offset);
        printf("  Total Samples : %u (%.2f seconds)\n", info.total_samples, (double)info.total_samples / 44100.0);
        printf("  Indexed Blocks: %u (PCM Bank: %u bytes)\n", vgm_player.num_data_blocks, vgm_player.total_bank_size);
    }

    uint32_t song_output_samples = (sample_rate == 44100) ? song_total_44k :
        (uint32_t)(((uint64_t)song_total_44k * sample_rate) / 44100);
    uint32_t total_render_samples;
    if (render_seconds == 0 || render_seconds * sample_rate > song_output_samples) {
        total_render_samples = song_output_samples;
    } else {
        total_render_samples = render_seconds * sample_rate;
    }

    printf("\nRendering %u samples (%.2f seconds) at %u Hz...\n",
           total_render_samples, (double)total_render_samples / sample_rate, sample_rate);

    FILE *wav = fopen(wav_filename, "wb");
    if (!wav) {
        fprintf(stderr, "Error: Cannot open '%s' for writing\n", wav_filename);
        if (pgm_player) micro_pgm_destroy(pgm_player);
        free(file_buf);
        return 1;
    }

    write_wav_header(wav, total_render_samples, sample_rate);

    #define CHUNK_SIZE 1024
    int16_t buffer[CHUNK_SIZE * 2];
    uint32_t samples_done = 0;

    clock_t start_time = clock();

    while (samples_done < total_render_samples) {
        uint32_t to_render = total_render_samples - samples_done;
        if (to_render > CHUNK_SIZE) to_render = CHUNK_SIZE;

        size_t rendered = is_pgm
            ? micro_pgm_render_interleaved(pgm_player, buffer, to_render)
            : micro_vgm_render_interleaved(&vgm_player, buffer, to_render);
        if (rendered == 0) break;

        fwrite(buffer, sizeof(int16_t), rendered * 2, wav);
        samples_done += (uint32_t)rendered;
    }

    clock_t end_time = clock();
    double cpu_time = (double)(end_time - start_time) / CLOCKS_PER_SEC;
    double song_time = (double)samples_done / sample_rate;
    double speedup = song_time / (cpu_time > 0.0001 ? cpu_time : 0.0001);

    fclose(wav);

    printf("\n[Benchmark Results]\n");
    printf("  Rendered Samples : %u\n", samples_done);
    printf("  CPU Time Taken   : %.3f seconds\n", cpu_time);
    printf("  Playback Speed   : %.1fx Realtime\n", speedup);
    printf("  Throughput       : %.0f samples/sec\n", (double)samples_done / (cpu_time > 0.0001 ? cpu_time : 0.0001));

    if (is_pgm) {
        MicroPGMPlaybackStatus st;
        micro_pgm_get_playback_status(pgm_player, &st);
        printf("  6502 CPU Ticks   : %u (total %llu cycles, avg %.0f cyc/tick, eff. %.3f MHz)\n",
               st.tick_count,
               (unsigned long long)st.total_cpu_cycles,
               st.tick_count ? (double)st.total_cpu_cycles / st.tick_count : 0.0,
               song_time > 0.0 ? (double)st.total_cpu_cycles / song_time / 1e6 : 0.0);
        if (st.cpu_fault) {
            printf("  WARNING: 6502 CPU FAULT at PC=0x%04X!\n", st.fault_pc);
        }
    }

    // Print runtime chip state snapshot
    printf("\n[Runtime Introspection Snapshot at sample %u]\n", samples_done);
    MicroOPN2 *opn = is_pgm ? micro_pgm_get_opn2(pgm_player) : micro_vgm_get_opn2(&vgm_player);
    MicroSN76489 *sn = is_pgm ? micro_pgm_get_sn76489(pgm_player) : micro_vgm_get_sn76489(&vgm_player);

    for (int ch = 0; ch < 6; ch++) {
        MicroOPN2ChannelInfo ci;
        micro_opn2_get_channel_info(opn, ch, &ci);
        printf("  OPN2 Ch%d: Fnum=%4u, Blk=%u, Algo=%u, FB=%u, Pan=%s%s, Keys=0x%X\n",
               ch + 1, ci.fnum, ci.block, ci.algo, ci.feedback,
               ci.pan_left ? "L" : "-", ci.pan_right ? "R" : "-", ci.key_on_mask);
    }

    uint8_t dac_en;
    int16_t dac_s;
    micro_opn2_get_dac_info(opn, &dac_en, &dac_s);
    printf("  OPN2 DAC: Enabled=%u, LastSample=%d\n", dac_en, dac_s);

    for (int ch = 0; ch < 3; ch++) {
        uint16_t period;
        uint8_t vol;
        int8_t pol;
        micro_sn76489_get_channel_info(sn, ch, &period, &vol, &pol);
        printf("  SN76489 Tone%d: Period=%4u, Vol=%2u\n", ch, period, vol);
    }
    uint8_t n_rate, n_mode, n_vol;
    uint16_t lfsr;
    micro_sn76489_get_noise_info(sn, &n_rate, &n_mode, &lfsr, &n_vol);
    printf("  SN76489 Noise: Mode=%s, Rate=%u, Vol=%2u, LFSR=0x%04X\n",
           n_mode ? "White" : "Periodic", n_rate, n_vol, lfsr);

    printf("\nOutput saved to '%s' successfully!\n", wav_filename);

    if (pgm_player) micro_pgm_destroy(pgm_player);
    free(file_buf);
    return 0;
}
