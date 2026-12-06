/* SPDX-License-Identifier: MIT
 * Copyright (C) 2026 Phreak-o-Mat */
/* STAB (firmware/src/eng_stab.c) on the Felucca-Engines' minimal host: renders every preset as a short
 * techno loop to a WAV (offbeat dub chords, a kick, a ping-pong delay on the FX send), checks the voice's
 * health (peak, DC, silence after the release) and times the engine against PHASE with FOLD on.
 *   tests/stab_render.sh            -> the WAVs in build/stab
 * The kick, the envelope and the delay here are the test host's (float, plain): only the voice is the engine. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define NVOICE 16
#define NPART 1
#include "fe_tables.h"
#include "../firmware/engines/src/felucca_engine.h"

enum { P_ATK, P_REL, P_FTYPE, P_E0, P_E1, P_E2, P_E3, P_E4, P_E5, P_E6, P_E7, P_COUNT };
typedef struct track {
    int16_t p[P_COUNT];
    voice_t v[NVOICE];
} track_t;
static track_t trk[NPART];

#include "../firmware/engines/src/dsp.c"
#include "../firmware/engines/src/eng_phase.c"
#include "../firmware/src/eng_stab.c"

/* ------------------------------------------------------------ the host --- */
static uint32_t vage;
static int32_t vlast[NVOICE];

static voice_t *voice_start(track_t *t, const engine_t *e, uint32_t note, uint32_t vel)
{
    voice_t *v = 0;
    uint32_t k;
    for (k = 0; k < NVOICE; k++)
        if (!t->v[k].active) {
            v = &t->v[k];
            break;
        }
    if (!v) {                                    /* steal the oldest */
        v = &t->v[0];
        for (k = 1; k < NVOICE; k++)
            if (t->v[k].age < v->age)
                v = &t->v[k];
    }
    memset(v->s, 0, sizeof v->s);
    v->ph[0] = v->ph[1] = v->ph[2] = 0;
    v->note = (uint8_t)note;
    v->vel = (uint8_t)vel;
    v->gate = 1;
    v->active = 1;
    v->stage = 1;
    v->age = ++vage;
    v->pitch16 = v->pitch_cur = (int32_t)note * 16;
    v->fine = 0;
    v->env = 0;
    vlast[v - t->v] = 0;
    e->note_on(t, v);
    return v;
}

/* A instant, then an exponential decay to S (D: its time), R on release (in blocks, time constants) */
static int32_t env_tick(const preset_t *pr, voice_t *v)
{
    int32_t sus = (pr->env[2] << 24) / 127;
    int32_t dtau = 2 + pr->env[1] * pr->env[1] / 40, rtau = 2 + pr->env[3] * pr->env[3] / 40;
    switch (v->stage) {
    case 1:
        v->env += 1 << 22;
        if (v->env >= 1 << 24) {
            v->env = 1 << 24;
            v->stage = 2;
        }
        break;
    case 2:
        v->env -= (v->env - sus) / dtau;
        break;
    case 3:
        v->env -= v->env / rtau + 1;
        if (v->env < (1 << 24) / 2000) {
            v->env = 0;
            v->stage = 0;
            v->active = 0;
        }
        break;
    }
    return v->env >> 9;
}

static void block(track_t *t, const engine_t *e, const preset_t *pr, int32_t *out)
{
    uint32_t k;
    memset(out, 0, CTL * sizeof *out);
    for (k = 0; k < NVOICE; k++) {
        voice_t *v = &t->v[k];
        vmod_t m;
        int32_t a;
        uint32_t base;
        if (!v->active)
            continue;
        a = env_tick(pr, v);
        if (!v->active)
            continue;
        base = pitch_inc((uint32_t)clamp(v->pitch16, 0, 2047));
        memset(&m, 0, sizeof m);
        m.pitch16 = v->pitch16;
        m.inc = base;
        m.amp0 = vlast[k];
        m.amp1 = a * v->vel / 127;
        m.envq15 = a;
        m.shape = 64 << 8;
        vlast[k] = m.amp1;
        e->render(t, v, out, CTL, &m);
    }
}

static void wav_header(FILE *f, uint32_t frames)
{
    uint32_t data = frames * 4u, x;
    uint16_t y;
    fwrite("RIFF", 1, 4, f);
    x = 36u + data; fwrite(&x, 4, 1, f);
    fwrite("WAVEfmt ", 1, 8, f);
    x = 16; fwrite(&x, 4, 1, f);
    y = 1; fwrite(&y, 2, 1, f);
    y = 2; fwrite(&y, 2, 1, f);
    x = FS; fwrite(&x, 4, 1, f);
    x = FS * 4u; fwrite(&x, 4, 1, f);
    y = 4; fwrite(&y, 2, 1, f);
    y = 16; fwrite(&y, 2, 1, f);
    fwrite("data", 1, 4, f);
    fwrite(&data, 4, 1, f);
}

/* the loop: 128 BPM, 8 bars; a four-note dub chord (root, minor third, seventh, ninth: the fifth left out, the
 * third and the ninth an octave up, OPEN) on the offbeat 8ths, an extra hit on the 3/16 of every second bar,
 * the root walking C C Eb F; gate one 16th */
#define BPM 128
#define BARS 8
static const int8_t CHORD[4] = {0, 3 + 12, 10, 14 + 12};
static const int8_t ROOTS[4] = {48, 48, 51, 53};

static void render_loop(const engine_t *e, const preset_t *pr, const char *path, int32_t *peak_out, double *dc_out)
{
    track_t *t = &trk[0];
    FILE *f = fopen(path, "wb");
    uint32_t spb16 = (uint32_t)(FS * 60.0 / BPM / 4.0 + 0.5);
    uint32_t total = spb16 * 16u * BARS + FS * 2u, frames = 0, s = 0, b, i, k;
    int32_t out[CTL], peak = 0;
    double dc = 0, send = pr->fx[2] ? (pr->fx[2] - 1) / 127.0 : 0.0;
    /* ping-pong delay, 3/16, filtered and saturated feedback */
    static float dl[FS * 2], dr[FS * 2];
    uint32_t dlen = spb16 * 3u, dw = 0;
    float lp_l = 0, lp_r = 0, hp_l = 0, hp_r = 0, kph = 0;
    float tc = expf(-2.f * 3.14159265f * 2400.f / FS), hc = expf(-2.f * 3.14159265f * 150.f / FS);
    voice_t *held[4] = {0};
    uint32_t kick_t = 1u << 30;
    memset(t, 0, sizeof *t);
    memset(dl, 0, sizeof dl);
    memset(dr, 0, sizeof dr);
    vage = 0;
    for (k = 0; k < 8u; k++)
        t->p[P_E0 + k] = pr->e[k];
    wav_header(f, total);
    for (b = 0; frames < total; b++) {
        /* events at this block's start */
        for (i = 0; i < CTL; i++, s++) {
            uint32_t step = s / spb16, bar = step / 16u, in16 = step % 16u;
            if (s % spb16 || bar >= BARS)
                continue;
            if (in16 % 4u == 0)
                kick_t = s;
            if (held[0] && in16 % 1u == 0)
                for (k = 0; k < 4u; k++)
                    if (held[k] && held[k]->active && held[k]->gate) {
                        held[k]->gate = 0;
                        held[k]->stage = 3;
                    }
            if (in16 % 4u == 2u || (bar % 2u == 1u && in16 == 3u)) {
                uint32_t vel = in16 == 3u ? 90u : 120u;
                for (k = 0; k < 4u; k++)
                    held[k] = voice_start(t, e, (uint32_t)(ROOTS[bar % 4u] + CHORD[k]), vel);
            } else {
                memset(held, 0, sizeof held);
            }
        }
        s -= CTL;
        block(t, e, pr, out);
        for (i = 0; i < CTL && frames < total; i++, s++, frames++) {
            float dry = out[i] / 65536.f, yl, yr, wl, wr, kick = 0, l, r;
            uint32_t ri = (dw + FS * 2u - dlen) % (FS * 2u);
            int16_t o[2];
            int32_t a = out[i] < 0 ? -out[i] : out[i];
            if (a > peak)
                peak = a;
            dc += out[i];
            yl = dl[ri];
            yr = dr[ri];
            lp_l = yl + (lp_l - yl) * tc;
            lp_r = yr + (lp_r - yr) * tc;
            hp_l = lp_l + (hp_l - lp_l) * hc;
            hp_r = lp_r + (hp_r - lp_r) * hc;
            wl = lp_l - hp_l;
            wr = lp_r - hp_r;
            dl[dw] = tanhf(dry * (float)send + 0.62f * wr);
            dr[dw] = tanhf(0.62f * wl);
            dw = (dw + 1u) % (FS * 2u);
            if (s >= kick_t && s - kick_t < FS / 2u) {
                float tt = (float)(s - kick_t) / FS;
                kph += (45.f + 110.f * expf(-tt * 30.f)) / FS;
                kick = sinf(2.f * 3.14159265f * kph) * expf(-tt * 9.f) * 0.7f;
            } else {
                kph = 0;
            }
            l = tanhf(dry * 0.9f + wl * 0.7f + kick);
            r = tanhf(dry * 0.9f + wr * 0.7f + kick);
            o[0] = (int16_t)(l * 32000.f);
            o[1] = (int16_t)(r * 32000.f);
            fwrite(o, 2, 2, f);
        }
    }
    fclose(f);
    *peak_out = peak;
    *dc_out = dc / frames;
}

/* nanoseconds per voice-sample: 8 voices held on a chord, 20000 blocks */
static double bench(const engine_t *e, const preset_t *pr)
{
    track_t *t = &trk[0];
    int32_t out[CTL];
    uint32_t k, b;
    clock_t c0;
    volatile int32_t sink = 0;
    preset_t hold = *pr;
    hold.env[2] = 127;
    memset(t, 0, sizeof *t);
    for (k = 0; k < 8u; k++)
        t->p[P_E0 + k] = pr->e[k];
    for (k = 0; k < 8u; k++)
        voice_start(t, e, 48u + k * 5u, 110u);
    c0 = clock();
    for (b = 0; b < 20000u; b++) {
        block(t, e, &hold, out);
        sink += out[0];
    }
    (void)sink;
    return (double)(clock() - c0) / CLOCKS_PER_SEC * 1e9 / (20000.0 * CTL * 8.0);
}

int main(int argc, char **argv)
{
    const char *dir = argc > 1 ? argv[1] : "build/stab";
    uint32_t j;
    preset_t ph = PHASE_PRESETS[4];
    ph.e[7] = 80;                                /* PHASE with FOLD: the nearest engine Felucca already runs */
    for (j = 0; j < ENG_STAB.npresets; j++) {
        char path[256];
        int32_t peak;
        double dc;
        snprintf(path, sizeof path, "%s/stab_%u_%s.wav", dir, j, ENG_STAB.presets[j].name);
        for (char *c = path + strlen(dir); *c; c++)
            if (*c == ' ')
                *c = '_';
        render_loop(&ENG_STAB, &ENG_STAB.presets[j], path, &peak, &dc);
        printf("%-10s peak %6d (%.2f of VOICE_FS x 4)  dc %8.1f  -> %s\n", ENG_STAB.presets[j].name, peak,
               peak / (4.0 * VOICE_FS), dc, path);
    }
    printf("cpu: STAB %.1f ns / voice-sample, PHASE+FOLD %.1f ns (host, -O2)\n", bench(&ENG_STAB, &ENG_STAB.presets[0]),
           bench(&ENG_PHASE, &ph));
    return 0;
}
