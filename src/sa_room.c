/* Steps 6 and 7: 8-line Householder FDN, biquads, early reflections, diffraction, limiter. */
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "sa_engine.h"

/* IEEE-754 finiteness check that survives -ffast-math (-ffinite-math-only). */
static inline int is_finite_f32(float x) {
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7F800000u) != 0x7F800000u;
}

/* Prime delay lengths (~14.6 ms to ~44.9 ms at 48 kHz) for smooth, non-metallic late reverb. */
static const int FDN_PRIMES[SA_FDN_LINES] = {701, 887, 1069, 1277, 1481, 1699, 1931, 2153};
const int SA_ER_DELAY_SAMP[SA_ER_SLOTS] = {HRTF_FS * 6 / 1000, HRTF_FS * 13 / 1000, HRTF_FS * 23 / 1000};

void sa_biquad_identity(Biquad *q) {
    memset(q, 0, sizeof(*q));
    q->b0 = 1.0f;
}

/* RBJ cookbook peaking EQ, for headphone (HpTF) correction. */
void sa_biquad_peaking(Biquad *q, float fs, float f0, float quality, float gain_db) {
    if (quality <= 0.0f || f0 <= 0.0f || fs <= 0.0f || f0 >= 0.5f * fs) {
        sa_biquad_identity(q);
        return;
    }
    float A = powf(10.0f, gain_db / 40.0f);
    float w = 6.28318530718f * f0 / fs;
    float al = sinf(w) / (2.0f * quality);
    float a0 = 1.0f + al / A;
    q->b0 = (1.0f + al * A) / a0;
    q->b1 = (-2.0f * cosf(w)) / a0;
    q->b2 = (1.0f - al * A) / a0;
    q->a1 = (-2.0f * cosf(w)) / a0;
    q->a2 = (1.0f - al / A) / a0;
    q->z1 = q->z2 = 0.0f;
}

/* Each line gets its own loop gain so that all of them decay by 60 dB in rt60_sec. */
void sa_fdn_set_rt60(Fdn8 *f, float rt60_sec) {
    if (rt60_sec < 0.05f) rt60_sec = 0.05f;
    if (rt60_sec > 5.0f) rt60_sec = 5.0f;
    for (int m = 0; m < SA_FDN_LINES; m++) {
        float g = powf(10.0f, -3.0f * (float)FDN_PRIMES[m] / (rt60_sec * (float)HRTF_FS));
        atomic_store_explicit(&f->g[m], g, memory_order_relaxed);
    }
}

void sa_fdn_init(Fdn8 *f, float rt60_sec) {
    memset(f->buf, 0, sizeof(f->buf));
    memset(f->idx, 0, sizeof(f->idx));
    for (int m = 0; m < SA_FDN_LINES; m++) {
        sa_biquad_identity(&f->air[m]);       /* one-pole air absorption, unity at DC */
        f->air[m].b0 = 0.85f;
        f->air[m].a1 = -0.15f;
        atomic_init(&f->g[m], 0.0f);
    }
    sa_fdn_set_rt60(f, rt60_sec);
}

void sa_fdn_tick(Fdn8 *f, const float wall_in[SA_FDN_LINES], float *rev_L, float *rev_R) {
    float y[SA_FDN_LINES], sum = 0.0f;
    for (int m = 0; m < SA_FDN_LINES; m++) {
        float raw = f->buf[m][f->idx[m]];
        y[m] = biquad_tick(&f->air[m], raw) * atomic_load_explicit(&f->g[m], memory_order_relaxed);
        sum += y[m];
    }
    float h = 0.25f * sum;                    /* 2/N Householder reflection, N = 8 */
    for (int m = 0; m < SA_FDN_LINES; m++) {
        f->buf[m][f->idx[m]] = wall_in[m] + (y[m] - h);
        if (++f->idx[m] == FDN_PRIMES[m]) f->idx[m] = 0;
    }
    *rev_L = 0.5f * (y[0] + y[2] + y[4] + y[6]);
    *rev_R = 0.5f * (y[1] + y[3] + y[5] + y[7]);
}

void sa_er_tick(EarlyReflectionBus *er, const float in_L[SA_ER_SLOTS], const float in_R[SA_ER_SLOTS],
                float *out_L, float *out_R) {
    int w = (er->w_idx + 1) & SA_ER_MASK;
    er->w_idx = w;
    float sumL = 0.0f, sumR = 0.0f;
    for (int s = 0; s < SA_ER_SLOTS; s++) {
        er->ring_L[s][w] = in_L[s];
        er->ring_R[s][w] = in_R[s];
        int r = (w - SA_ER_DELAY_SAMP[s]) & SA_ER_MASK;
        sumL += er->ring_L[s][r];
        sumR += er->ring_R[s][r];
    }
    *out_L = sumL;
    *out_R = sumR;
}

/* Linked-stereo peak limiter: instant attack (output never exceeds threshold), slow release, NaN-safe. */
void sa_limiter_process(Limiter *l, float *L, float *R, int n) {
    float g = l->gain;
    if (!(g > 0.0f && g <= 1.0f)) g = 1.0f;
    for (int i = 0; i < n; i++) {
        if (!is_finite_f32(L[i]) || !is_finite_f32(R[i])) {
            L[i] = 0.0f;
            R[i] = 0.0f;
            continue;
        }
        float aL = L[i] < 0 ? -L[i] : L[i];
        float aR = R[i] < 0 ? -R[i] : R[i];
        float peak = aL > aR ? aL : aR;
        g += (1.0f - g) * l->release;
        if (peak * g > l->threshold) g = l->threshold / peak;
        L[i] *= g;
        R[i] *= g;
    }
    l->gain = g;
}

static float shadow_gain(float x) {
    return (0.5f + x * 0.3268151f) / (1.0f + x * (1.5416846f + x * 1.5618492f));
}

float sa_knife_edge_gain(float x) {
    if (x >= 0.0f) return shadow_gain(x);
    if (x <= -1.0f) return 1.0f;
    return 0.5f - 0.5f * x;
}
