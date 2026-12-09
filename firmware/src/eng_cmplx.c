/* SPDX-License-Identifier: MIT
 * Copyright (C) 2026 Phreak-o-Mat */
/* CMPLX: a digital complex oscillator, three oscillators per voice, raw on purpose (no filter, no band-limiting):
 *
 *   MAIN    the carrier, a sine at the note; phase-modulated by one of the two modulators
 *   RATIO   a modulator at the note x RATIO (1/4 .. 8, fractions for the inharmonic ones)
 *   OCT     a modulator at the note x OCT (1/2, 1, 2, 4: octaves only)
 *   WAVE    the modulators' shape: square (0) .. sine (64) .. saw (127); heard once INDEX or RING is up
 *   INDEX   bipolar crossfader: left = RATIO modulates MAIN, right = OCT does, the middle none; up to 8 rad.
 *           The host's ENV -> FILTER (the preset's fenv), LFO and SHAPE modulation add to it
 *   FOLD    bipolar: left a triangle fold (hard, odd harmonics, the 259 kind), right a Chebyshev morph
 *           T1 -> T5 (every harmonic); the middle none
 *   RING    bipolar: left MAIN x RATIO, right MAIN x OCT; the middle none
 *   DETUNE  bipolar: right detunes both modulators up to +3 % (the beating follows the pitch), left adds up to
 *           6 Hz to them (the same beating at every pitch)
 *   PULSE   crossfades MAIN to a pulse taken before the PM, its width set by the index (50 % .. ~94 %)
 *
 * Written against the Felucca-Engines interface (felucca_engine.h, dsp.c): fixed point only, no allocation, no
 * library calls. Voice state: ph[0] MAIN, ph[1] RATIO, ph[2] OCT; s[4], s[5] the DC blocker (Chebyshev's even
 * terms and the pulse carry DC). */

static const char *const N_CMPLX_RATIO[] = {"1/4", "1/2", "1", "5/4", "3/2", "7/4", "2", "9/4",
                                            "5/2", "3", "7/2", "4", "5", "6", "7", "8"};
static const uint16_t CMPLX_RATIO_Q8[] = {64, 128, 256, 320, 384, 448, 512, 576, 640, 768, 896, 1024, 1280, 1536, 1792, 2048};
static const char *const N_CMPLX_OCT[] = {"1/2", "1", "2", "4"};
static const uint16_t CMPLX_OCT_Q8[] = {128, 256, 512, 1024};

#define CMPLX_PM_K 20861         /* 2^32 / (2 pi) / 32768: one radian of PM per full-scale modulator sample */
#define CMPLX_HZ 97391           /* the phase increment of 1 Hz at 44.1 kHz: 2^32 / 44100 */

/* inc x q8 / 256, held below 2^32 */
static inline uint32_t cmplx_mul_inc(uint32_t inc, uint32_t q8)
{
    if (((inc >> 16) * q8) >> 24)                     /* (inc >> 8) x q8 would pass 2^32 (q8 <= 2048): no divide */
        return 0xFFFFFFFFu;
    return (inc >> 8) * q8;
}

/* a modulator: square (w 0) .. sine (64) .. saw (127), Q15 */
static inline int32_t cmplx_wave(uint32_t ph, int32_t w)
{
    int32_t sn = sine_i(ph), o;
    if (w < 64) {
        o = (int32_t)ph < 0 ? -32767 : 32767;
        return o + (((sn - o) * w) >> 6);
    }
    o = (int32_t)(ph >> 16) - 32768;
    return sn + (((o - sn) * ((w - 64) * 520)) >> 15);   /* (w - 64) / 63 as Q15: no divide per sample */
}

/* a triangle fold of x (Q15) x gain (Q8): the input as a phase, a quarter turn at full scale and gain 1, read
 * through a triangle; gain 1 leaves a full-scale wave as it is */
static inline int32_t cmplx_trifold(int32_t x, int32_t g)
{
    int32_t a = (int32_t)((uint32_t)mul_wrap(x, g) << 7) >> 15;    /* -65536 .. 65535: 32768 = a quarter turn */
    if (a > 32767)
        a = 65536 - a;
    else if (a < -32768)
        a = -65536 - a;
    return clamp(a, -32767, 32767);
}

/* Chebyshev morph of x (Q15): n = 1 + 4 x amt / 64 between T1 (x itself) and T5 */
static inline int32_t cmplx_cheby(int32_t x, int32_t amt)
{
    int32_t n = amt >> 4, fr = (amt & 15) << 11, a, b, t2, t3, t4, t5;   /* amt 0..63: T(1 + n) .. T(2 + n) */
    /* T(k + 1) = 2 x T(k) - T(k - 1), written out: no loop in the per-sample code (pi32v2 counts it as nested) */
    t2 = clamp(2 * mulq15(x, x) - 32767, -32767, 32767);
    t3 = clamp(2 * mulq15(x, t2) - x, -32767, 32767);
    t4 = clamp(2 * mulq15(x, t3) - t2, -32767, 32767);
    t5 = clamp(2 * mulq15(x, t4) - t3, -32767, 32767);
    if (n >= 4)
        return t5;
    a = n == 0 ? x : n == 1 ? t2 : n == 2 ? t3 : t4;
    b = n == 0 ? t2 : n == 1 ? t3 : n == 2 ? t4 : t5;
    return a + mulq15(b - a, fr);
}

static void cmplx_note_on(track_t *t, voice_t *v)
{
    (void)t;
    v->ph[1] = 0;
    v->ph[2] = 0;
    v->s[4] = 0;
    v->s[5] = 0;
}

static void cmplx_render(track_t *t, voice_t *v, int32_t *out, uint32_t n, const vmod_t *m)
{
    const int16_t *p = t->p;
    uint32_t r = (uint32_t)clamp(p[P_E0], 0, (int32_t)NELEM(CMPLX_RATIO_Q8) - 1);
    uint32_t o = (uint32_t)clamp(p[P_E1], 0, (int32_t)NELEM(CMPLX_OCT_Q8) - 1);
    int32_t xf = clamp(p[P_E2], -64, 63), wave = clamp(p[P_E3], 0, 127), fold = clamp(p[P_E4], -64, 63);
    int32_t ring = clamp(p[P_E5], -64, 63), det = clamp(p[P_E6], -64, 63), pulse = clamp(p[P_E7], 0, 127) * 258;
    uint32_t inc = m->inc, incr = cmplx_mul_inc(inc, CMPLX_RATIO_Q8[r]), inco = cmplx_mul_inc(inc, CMPLX_OCT_Q8[o]);
    uint32_t ph0 = v->ph[0], ph1 = v->ph[1], ph2 = v->ph[2], pw, i;
    int32_t idx, k, fg, ringq, fx1 = v->s[4], fhp = v->s[5];

    /* DETUNE: both modulators, up by up to 3 % (right) or by up to 6 Hz (left) */
    if (det > 0) {
        incr += (incr >> 16) * (uint32_t)(det * 31);  /* (1966 / 63: +3 % at 63; no divide) */
        inco += (inco >> 16) * (uint32_t)(det * 31);
    } else if (det < 0) {
        incr += (uint32_t)(-det) * (6u * CMPLX_HZ / 64u);
        inco += (uint32_t)(-det) * (6u * CMPLX_HZ / 64u);
    }

    /* INDEX: its magnitude (Q8 radians, 0 .. 8 rad) plus the host's modulation (64 steps = 8 rad) */
    idx = (((xf < 0 ? -xf : xf) * 65) >> 1) + ((m->cutoff + m->shape - (64 << 8)) >> 3);   /* x 2048 / 63 */
    idx = clamp(idx, 0, 3072);
    k = (idx * CMPLX_PM_K) >> 8;
    pw = 0x80000000u + (uint32_t)(idx > 2048 ? 2048 : idx) * (0x70000000u / 2048u);

    fg = 256 + (fold < 0 ? -fold : 0) * 28;                          /* (2048 - 256) / 64 */            /* the triangle fold's gain, Q8: 1x .. 8x */
    ringq = (ring < 0 ? -ring : ring) * 512;                          /* 32768 / 64 */

    for (i = 0; i < n; i++) {
        int32_t mr = cmplx_wave(ph1, wave), mo = cmplx_wave(ph2, wave);
        int32_t mod = xf < 0 ? mr : mo, s;
        s = sine_i(ph0 + (uint32_t)mul_wrap(mod, k));
        /* FOLD */
        if (fold < 0)
            s = cmplx_trifold(s, fg);
        else if (fold > 0)
            s = cmplx_cheby(s, fold);
        /* RING */
        if (ringq)
            s += mulq15(mulq15(s, ring < 0 ? mr : mo) - s, ringq);
        /* PULSE, from before the PM */
        if (pulse)
            s += mulq15((ph0 < pw ? 26000 : -26000) - s, pulse);
        /* DC blocker (~14 Hz) */
        fhp += s - fx1 - (fhp >> 9);
        fx1 = s;
        out[i] += voice_amp(clamp(fhp, -65535, 65535), m, i);
        ph0 += inc;
        ph1 += incr;
        ph2 += inco;
    }
    v->ph[0] = ph0;
    v->ph[1] = ph1;
    v->ph[2] = ph2;
    v->s[4] = fx1;
    v->s[5] = fhp;
}

static const preset_t CMPLX_PRESETS[] = {
    /* name, {RATIO, OCT, INDEX, WAVE, FOLD, RING, DETUNE, PULSE}, {A D S R}, fenv (-> INDEX), mono */
    {"RAW FM", {4, 0, -30, 64, 0, 0, 6, 0}, {0, 60, 60, 30}, 20, 0, FX(0, 0, 30, 15), PAT(6)},
    {"SQR BASS", {2, 0, 40, 10, 0, 0, 0, 40}, {0, 50, 40, 20}, 30, 1, FX(10, 0, 0, 0), PAT(6)},
    {"259 FOLD", {6, 1, -16, 64, -24, 0, 0, 0}, {0, 65, 50, 30}, 14, 0, FX(0, 0, 25, 20), PAT(6)},
    {"CHEBY", {4, 2, 15, 90, 50, 0, -10, 0}, {0, 70, 60, 35}, 15, 0, FX(0, 20, 30, 25), PAT(6)},
    {"RING BELL", {10, 2, -25, 64, 0, -45, 8, 0}, {0, 80, 0, 70}, 25, 0, FX(0, 0, 40, 40), PAT(6)},
    {"DETUNE", {2, 1, -18, 100, -15, 20, 30, 20}, {0, 90, 80, 40}, 10, 0, FX(0, 30, 30, 30), PAT(6)},
};

/* chords for the two played as chords (CHEBY, DETUNE: MIN7 OPEN, spread); the others single notes (core.h preset_x_t) */
static const preset_x_t CMPLX_PRESET_X[] = {
    {0 + 1, 0, 0}, {0 + 1, 0, 0}, {0 + 1, 0, 0}, {7 + 1, 1 + 1, 50 + 1}, {0 + 1, 0, 30 + 1}, {7 + 1, 1 + 1, 60 + 1},
};

static const engine_t ENG_CMPLX = {
    .name = "CMPLX",
    .page_title = {"OSC", "SHAPE"},
    .edit = {
        {"RATIO", F_ENUM, 0, 15, 4, N_CMPLX_RATIO, 0},
        {"OCT", F_ENUM, 0, 3, 0, N_CMPLX_OCT, 0},
        {"INDEX", F_BIPCT, -64, 63, -30, 0, 0},
        {"WAVE", F_PCT, 0, 127, 64, 0, 0},
        {"FOLD", F_BIPCT, -64, 63, 0, 0, 0},
        {"RING", F_BIPCT, -64, 63, 0, 0, 0},
        {"DETUNE", F_BIPCT, -64, 63, 6, 0, 0},
        {"PULSE", F_PCT, 0, 127, 0, 0, 0},
    },
    .presets = CMPLX_PRESETS,
    .npresets = NELEM(CMPLX_PRESETS),
    .note_on = cmplx_note_on,
    .render = cmplx_render,
    .keep = 0,
    .knob = {P_E2, P_E3, P_E4, P_E5},
};
