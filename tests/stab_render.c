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
#include "../firmware/src/eng_cmplx.c"

/* ------------------------------------------------------------ the host --- */
static uint32_t vage;
static int32_t outr[CTL];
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

/* Felucca's envelope (voice.c env_tick, tools/gen_tables.py): A linear over its time, D towards S and R towards 0
 * exponentially, a value v taking 10000^(v / 127) ms (1 ms .. 10 s) to go 99 % of the way */
static int32_t env_coef(int32_t v, int lin)
{
    double ms = pow(10000.0, v / 127.0);
    if (lin)
        return (int32_t)fmax(1.0, (1 << 24) * (double)CTL / (ms * FS / 1000.0));
    return (int32_t)fmin(65535.0, fmax(1.0, 65536.0 * (1.0 - exp(-CTL / (ms / 1000.0 / 4.6 * FS)))));
}
static int32_t env_tick(const preset_t *pr, voice_t *v)
{
    int32_t sus = (int32_t)pr->env[2] << 17;
    switch (v->stage) {
    case 1:
        v->env += env_coef(pr->env[0], 1);
        if (v->env >= 1 << 24) {
            v->env = 1 << 24;
            v->stage = 2;
        }
        break;
    case 2:
        v->env += (int32_t)(((int64_t)(sus - v->env) * env_coef(pr->env[1], 0)) >> 16);
        break;
    case 3:
        v->env -= (int32_t)(((int64_t)v->env * env_coef(pr->env[3], 0)) >> 16);
        if (v->env < 1 << 12) {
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
    static int32_t one[CTL];
    uint32_t k, i;
    memset(out, 0, CTL * sizeof *out);
    memset(outr, 0, sizeof outr);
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
        m.cutoff = pr->fenv * 256 * a / 32767;          /* ENV -> FILTER: AMT 63 = +63 steps at the envelope's top */
        m.inc = base + (uint32_t)((int32_t)(base >> 12) * v->fine);
        vlast[k] = m.amp1;
        memset(one, 0, sizeof one);
        e->render(t, v, one, CTL, &m);
        for (i = 0; i < CTL; i++) {                     /* pan: even voices a little left, odd a little right */
            out[i] += one[i] * (v->note & 1 ? 80 : 120) / 100;
            outr[i] += one[i] * (v->note & 1 ? 120 : 80) / 100;
        }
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

/* a scene: the chord (semitones above the root, -1 ends), the lowest root, the root walking over the bars, the
 * delay (16ths, feedback, its low-pass in Hz, send), the pump, the chord tones' detune (1/4096: ~0.4 ct) */
typedef struct {
    int8_t chord[7];
    uint8_t root, d16;
    float fb, tone, send, pump;
    int32_t fine;
    uint8_t pat;                 /* 0: the chord on the offbeats; 1: a rolling 16th bass line, off the kick */
} scene_t;
static int no_kick;
static const int8_t WALK[4] = {0, 0, 3, 5};
#define BPM 128
#define BARS 8

/* 8 bars at 128 BPM: the chord on the offbeat 8ths and on the 3/16 of every second bar, gate one 16th; a kick on
 * the quarters, the pump ducking the chords after it */
static void render_loop(const engine_t *e, const preset_t *pr, const scene_t *sc, const char *path, int32_t *peak_out,
                        double *dc_out)
{
    track_t *t = &trk[0];
    FILE *f = fopen(path, "wb");
    uint32_t spb16 = (uint32_t)(FS * 60.0 / BPM / 4.0 + 0.5);
    uint32_t total = spb16 * 16u * BARS + FS * 2u, frames = 0, s = 0, i, k, nc;
    int32_t out[CTL], peak = 0;
    double dc = 0;
    static float dl[FS * 2], dr[FS * 2];
    uint32_t dlen = spb16 * sc->d16, dw = 0;
    float lp_l = 0, lp_r = 0, hp_l = 0, hp_r = 0, kph = 0;
    float tc = expf(-2.f * 3.14159265f * sc->tone / FS), hc = expf(-2.f * 3.14159265f * 140.f / FS);
    voice_t *held[7] = {0};
    uint32_t kick_t = 1u << 30;
    for (nc = 0; nc < 7u && sc->chord[nc] >= 0; nc++)
        ;
    memset(t, 0, sizeof *t);
    memset(dl, 0, sizeof dl);
    memset(dr, 0, sizeof dr);
    vage = 0;
    for (k = 0; k < 8u; k++)
        t->p[P_E0 + k] = pr->e[k];
    wav_header(f, total);
    while (frames < total) {
        for (i = 0; i < CTL; i++, s++) {             /* the events in this block, at its start */
            uint32_t step = s / spb16, bar = step / 16u, in16 = step % 16u;
            if (s % spb16 || bar >= BARS)
                continue;
            if (in16 % 4u == 0)
                kick_t = no_kick ? 1u << 30 : s;
            for (k = 0; k < nc; k++)
                if (held[k] && held[k]->active && held[k]->gate) {
                    held[k]->gate = 0;
                    held[k]->stage = 3;
                }
            memset(held, 0, sizeof held);
            if (sc->pat ? in16 % 4u != 0u : (in16 % 4u == 2u || (bar % 2u == 1u && in16 == 3u)))
                for (k = 0; k < nc; k++) {
                    held[k] = voice_start(t, e, (uint32_t)(sc->root + WALK[bar % 4u] + sc->chord[k]),
                                          sc->pat ? (in16 % 4u == 2u ? 120u : 85u) : in16 == 3u ? 90u : 120u);
                    held[k]->fine = k & 1 ? sc->fine : -sc->fine;
                }
        }
        s -= CTL;
        block(t, e, pr, out);
        for (i = 0; i < CTL && frames < total; i++, s++, frames++) {
            float st = (float)(s - kick_t) / FS, duck = 1.f, kick = 0, yl, yr, wl, wr, l, r, dryl, dryr;
            uint32_t ri = (dw + FS * 2u - dlen) % (FS * 2u);
            int16_t o[2];
            int32_t a = out[i] < 0 ? -out[i] : out[i];
            if (a > peak)
                peak = a;
            dc += out[i];
            if (s >= kick_t)
                duck = 1.f - sc->pump * 0.9f * expf(-st / 0.11f);
            dryl = out[i] / 98304.f * duck;
            dryr = outr[i] / 98304.f * duck;
            yl = dl[ri];
            yr = dr[ri];
            lp_l = yl + (lp_l - yl) * tc;
            lp_r = yr + (lp_r - yr) * tc;
            hp_l = lp_l + (hp_l - lp_l) * hc;
            hp_r = lp_r + (hp_r - lp_r) * hc;
            wl = lp_l - hp_l;
            wr = lp_r - hp_r;
            dl[dw] = tanhf((dryl + dryr) * 0.5f * sc->send + sc->fb * wr);
            dr[dw] = tanhf(sc->fb * wl);
            dw = (dw + 1u) % (FS * 2u);
            if (s >= kick_t && st < 0.4f) {
                kph += (45.f + 110.f * expf(-st * 30.f)) / FS;
                kick = sinf(2.f * 3.14159265f * kph) * expf(-st * 9.f) * 0.7f;
            } else {
                kph = 0;
            }
            l = tanhf(dryl + wl * 0.8f + kick);
            r = tanhf(dryr + wr * 0.8f + kick);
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

/* per preset: PHREAK as Christian played it in the prototype (m11 close from C2, 3/8 delay); the others m9 from C3 */
static const scene_t SCENES[] = {
    {{0, 3, 7, 10, 14, 17, -1}, 36, 6, 0.62f, 2300.f, 0.35f, 0.4f, 7},
    {{0, 3, 7, 10, 14, -1, -1}, 48, 3, 0.68f, 2300.f, 0.40f, 0.4f, 10},
    {{0, 3, 7, 10, 14, 17, -1}, 48, 6, 0.78f, 1800.f, 0.60f, 0.4f, 14},
    {{0, 5, 10, 15, -1, -1, -1}, 48, 2, 0.55f, 3000.f, 0.30f, 0.3f, 6},
    {{0, 7, 12, -1, -1, -1, -1}, 36, 3, 0.80f, 3300.f, 0.50f, 0.5f, 24},
};

static const scene_t CMPLX_SCENES[] = {
    {{0, -1, -1, -1, -1, -1, -1}, 36, 3, 0.45f, 2500.f, 0.25f, 0.4f, 0, 1},
    {{0, -1, -1, -1, -1, -1, -1}, 36, 3, 0.30f, 2000.f, 0.00f, 0.5f, 0, 1},
    {{0, -1, -1, -1, -1, -1, -1}, 36, 3, 0.45f, 2500.f, 0.20f, 0.4f, 0, 1},
    {{0, 3, 10, 14, -1, -1, -1}, 48, 6, 0.60f, 2300.f, 0.30f, 0.4f, 8, 0},
    {{0, 7, -1, -1, -1, -1, -1}, 60, 3, 0.65f, 3000.f, 0.40f, 0.3f, 0, 0},
    {{0, 3, 7, 10, -1, -1, -1}, 48, 6, 0.60f, 2300.f, 0.30f, 0.4f, 6, 0},
};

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
        render_loop(&ENG_STAB, &ENG_STAB.presets[j], &SCENES[j], path, &peak, &dc);
        printf("%-10s peak %6d (%.2f of VOICE_FS x 4)  dc %8.1f  -> %s\n", ENG_STAB.presets[j].name, peak,
               peak / (4.0 * VOICE_FS), dc, path);
    }
    for (j = 0; j < ENG_CMPLX.npresets; j++) {
        char path[256];
        int32_t peak;
        double dc;
        snprintf(path, sizeof path, "%s/cmplx_%u_%s.wav", dir, j, ENG_CMPLX.presets[j].name);
        for (char *c = path + strlen(dir); *c; c++)
            if (*c == ' ')
                *c = '_';
        render_loop(&ENG_CMPLX, &ENG_CMPLX.presets[j], &CMPLX_SCENES[j], path, &peak, &dc);
        printf("%-10s peak %6d (%.2f of VOICE_FS x 4)  dc %8.1f  -> %s\n", ENG_CMPLX.presets[j].name, peak,
               peak / (4.0 * VOICE_FS), dc, path);
    }
    {   /* A/B against the browser prototype (tests/stab_proto_ab.js renders the same): PHREAK, no kick, no pump */
        char path[256];
        int32_t peak;
        double dc;
        scene_t ab = SCENES[0];
        ab.pump = 0;
        no_kick = 1;
        snprintf(path, sizeof path, "%s/ab_firmware_PHREAK.wav", dir);
        render_loop(&ENG_STAB, &ENG_STAB.presets[0], &ab, path, &peak, &dc);
        no_kick = 0;
    }
    printf("cpu: STAB %.1f ns / voice-sample, CMPLX %.1f ns, PHASE+FOLD %.1f ns (host, -O2)\n", bench(&ENG_STAB, &ENG_STAB.presets[0]),
           bench(&ENG_CMPLX, &ENG_CMPLX.presets[3]), bench(&ENG_PHASE, &ph));
    return 0;
}
