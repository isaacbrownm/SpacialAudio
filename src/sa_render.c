/* Steps 3 and 5: ITD delay line + real-time render callback (no FFTs, no allocation, no locks). */
#include <math.h>
#include <string.h>
#include "sa_engine.h"
#if defined(__SSE__)
#include <xmmintrin.h>
#include <pmmintrin.h>
#endif

#define LD(p)     atomic_load_explicit(&(p), memory_order_relaxed)
#define ST(p, v)  atomic_store_explicit(&(p), (v), memory_order_relaxed)

void sa_enable_flush_to_zero(void) {
#if defined(__SSE__)
    _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);
    _MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON);
#endif
}

void sa_source_init(SpatialSource *s) {
    memset(s, 0, sizeof(*s));
    atomic_init(&s->seq, 0u);
    for (int i = 0; i < SA_PARAM_WORDS; i++) atomic_init(&s->box[i], 0.0f);
}

/* Single-writer seqlock. The release FENCE keeps the data stores after the "odd" store
 * (a release store alone does not); data words are atomic so there is no data race. */
void sa_source_publish(SpatialSource *s, const SourceParams *p) {
    const float *w = (const float *)p;
    unsigned q = atomic_load_explicit(&s->seq, memory_order_relaxed);
    atomic_store_explicit(&s->seq, q + 1u, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    for (int i = 0; i < SA_PARAM_WORDS; i++) ST(s->box[i], w[i]);
    atomic_store_explicit(&s->seq, q + 2u, memory_order_release);
}

/* Audio side: never waits. A half-written update is simply picked up next block. */
static void source_fetch(SpatialSource *s) {
    unsigned a = atomic_load_explicit(&s->seq, memory_order_acquire);
    if (a == s->seen || (a & 1u)) return;
    SourceParams tmp;
    float *w = (float *)&tmp;
    for (int i = 0; i < SA_PARAM_WORDS; i++) w[i] = LD(s->box[i]);
    atomic_thread_fence(memory_order_acquire);
    if (atomic_load_explicit(&s->seq, memory_order_relaxed) != a) return;
    s->tgt = tmp;
    s->seen = a;
}

void sa_engine_init(SaEngine *e) {
    memset(e, 0, sizeof(*e));
    sa_fdn_init(&e->fdn, 0.45f);
    sa_biquad_identity(&e->hptf[0]);
    sa_biquad_identity(&e->hptf[1]);
    e->limiter.gain = 1.0f;
    e->limiter.threshold = 0.95f;
    e->limiter.release = 1.0f / (0.080f * HRTF_FS);
    atomic_init(&e->wet_mix, 0.12f);
    atomic_init(&e->master_gain, 1.0f);
    for (int ear = 0; ear < 2; ear++)
        for (int r = 0; r < SA_BG_RANK; r++) atomic_init(&e->er_coef[ear][r], 0.0f);
    e->smooth_samples = 0.012f * HRTF_FS;
    e->cur_wet = 0.12f;
    e->cur_gain = 1.0f;
}

void sa_engine_set_er_coef(SaEngine *e, const float front_u[2][SA_RANK]) {
    for (int ear = 0; ear < 2; ear++)
        for (int r = 0; r < SA_BG_RANK; r++) ST(e->er_coef[ear][r], front_u[ear][r]);
}

/* bus[i] += (gain ramping from g0, reaching g0 + n*dg on the last sample) * x[i] */
static inline void mix_ramp(float *restrict bus, const float *restrict x, float g0, float dg, int n) {
    for (int i = 0; i < n; i++) bus[i] += (g0 + dg * (float)(i + 1)) * x[i];
}

/* line[SA_HIST + n] is the newest sample at time n; delay stays within [2, 126].
 * 4-point cubic Lagrange interpolation preserves high-frequency pinna cues. */
static inline void read_delayed(const float *restrict line, float *restrict out,
                                float d0, float dd, int n) {
    for (int i = 0; i < n; i++) {
        float d = d0 + dd * (float)(i + 1);
        int   k = (int)d;                       /* d >= 2, so truncation == floor */
        float f = d - (float)k;
        int   idx = SA_HIST + i - k;
        float xm1 = line[idx + 1];
        float x0  = line[idx];
        float x1  = line[idx - 1];
        float x2  = line[idx - 2];
        float c0 = x0;
        float c1 = -0.33333334f * xm1 - 0.5f * x0 + x1 - 0.16666667f * x2;
        float c2 = 0.5f * (xm1 + x1) - x0;
        float c3 = 0.16666667f * (x2 - xm1) + 0.5f * (x0 - x1);
        out[i] = ((c3 * f + c2) * f + c1) * f + c0;
    }
}

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* Shared tail: 24 modal FIRs, late reverb, headphone EQ, limiter. NULL reverb input means
 * "derive it from the direct output"; NULL dry means nothing extra is mixed in. */
void sa_output_stage(SaEngine *e, float *out_L, float *out_R,
                     const float *rev_in_L, const float *rev_in_R,
                     const float *dry_L, const float *dry_R, int N, float alpha) {
    const float inv = 1.0f / (float)N;
    /* 12 persistent-state FIRs per ear, block form on a linear history buffer */
    for (int ear = 0; ear < 2; ear++) {
        float *restrict y = ear ? out_R : out_L;
        memset(y, 0, (size_t)N * sizeof(float));
        for (int r = 0; r < SA_RANK; r++) {
            float *buf = e->fir[ear][r];
            memcpy(buf + SA_TAPS - 1, e->bus[ear][r], (size_t)N * sizeof(float));
            const float *base = buf + SA_TAPS - 1;
            for (int k = 0; k < SA_TAPS; k += 4) {
                const float h0 = V_eigen[r][k],     h1 = V_eigen[r][k + 1];
                const float h2 = V_eigen[r][k + 2], h3 = V_eigen[r][k + 3];
                const float *restrict p = base - k;
                for (int n = 0; n < N; n++)
                    y[n] += h0 * p[n] + h1 * p[n - 1] + h2 * p[n - 2] + h3 * p[n - 3];
            }
            memmove(buf, buf + N, (SA_TAPS - 1) * sizeof(float));
        }
    }

    /* Step 6: late reverb, headphone EQ, headroom (with per-sample gain/wet smoothing) */
    const float wet_tgt = LD(e->wet_mix), gain_tgt = LD(e->master_gain);
    const float wet_start  = (alpha >= 1.0f) ? wet_tgt  : e->cur_wet;
    const float gain_start = (alpha >= 1.0f) ? gain_tgt : e->cur_gain;
    const float wet_end    = wet_start  + alpha * (wet_tgt  - wet_start);
    const float gain_end   = gain_start + alpha * (gain_tgt - gain_start);
    const float dwet  = (wet_end  - wet_start)  * inv;
    const float dgain = (gain_end - gain_start) * inv;
    for (int n = 0; n < N; n++) {
        const float wet  = wet_start  + dwet  * (float)(n + 1);
        const float gain = gain_start + dgain * (float)(n + 1);
        const float send_L = rev_in_L ? rev_in_L[n] : 0.35f * out_L[n];
        const float send_R = rev_in_R ? rev_in_R[n] : 0.35f * out_R[n];
        const float wall[SA_FDN_LINES] = {
            send_L, send_R, -send_L, -send_R, send_L, -send_R, -send_L, send_R
        };
        float rev_L, rev_R;
        sa_fdn_tick(&e->fdn, wall, &rev_L, &rev_R);
        out_L[n] = gain * biquad_tick(&e->hptf[0], out_L[n] + (dry_L ? dry_L[n] : 0.0f) + wet * rev_L);
        out_R[n] = gain * biquad_tick(&e->hptf[1], out_R[n] + (dry_R ? dry_R[n] : 0.0f) + wet * rev_R);
    }
    e->cur_wet  = wet_end;
    e->cur_gain = gain_end;
    sa_limiter_process(&e->limiter, out_L, out_R, N);
}

int sa_render(SaEngine *e, SpatialSource *srcs, int n_srcs, const float *const *mono,
              float *out_L, float *out_R, int block_len) {
    if (!e || !out_L || !out_R || n_srcs < 0 || block_len <= 0 || block_len > SA_MAX_BLOCK) return -1;
    if (n_srcs > 0 && (!srcs || !mono)) return -1;
    const int   N = block_len;
    const float inv = 1.0f / (float)N;
    const float alpha = e->smooth_samples > 0.0f
                      ? 1.0f - expf(-(float)N / e->smooth_samples)
                      : 1.0f;

    for (int ear = 0; ear < 2; ear++)
        for (int r = 0; r < SA_RANK; r++) memset(e->bus[ear][r], 0, (size_t)N * sizeof(float));
    for (int s = 0; s < SA_ER_SLOTS; s++)
        for (int ear = 0; ear < 2; ear++) memset(e->er_in[s][ear], 0, (size_t)N * sizeof(float));

    for (int i = 0; i < n_srcs; i++) {
        SpatialSource *s = &srcs[i];
        float line[SA_HIST + SA_MAX_BLOCK];
        float x[2][SA_MAX_BLOCK];

        source_fetch(s);
        memcpy(line, s->hist, SA_HIST * sizeof(float));
        memcpy(line + SA_HIST, mono[i], (size_t)N * sizeof(float));
        memcpy(s->hist, line + N, SA_HIST * sizeof(float));
        if (!s->seen) continue;                 /* never published: silent */

        const SourceParams *t = &s->tgt;
        float half_t = clampf(0.5f * t->itd_sec * (float)HRTF_FS, -SA_MAX_HALF_ITD, SA_MAX_HALF_ITD);
        if (!s->primed) { s->half_itd = half_t; s->primed = 1; }   /* gains still fade in */
        float half_end = s->half_itd + alpha * (half_t - s->half_itd);
        float dh = (half_end - s->half_itd) * inv;
        read_delayed(line, x[0], (float)SA_BASE_DELAY - s->half_itd, -dh, N);  /* left  */
        read_delayed(line, x[1], (float)SA_BASE_DELAY + s->half_itd,  dh, N);  /* right */
        s->half_itd = half_end;

        int want = t->is_foreground != 0.0f ? SA_RANK : SA_BG_RANK;
        int run  = want > s->rank ? want : s->rank;
        for (int ear = 0; ear < 2; ear++) {
            for (int r = 0; r < run; r++) {
                /* modes being dropped (FG -> BG) fade to zero over this block */
                float end = r < want ? s->u[ear][r] + alpha * (t->u[ear][r] - s->u[ear][r]) : 0.0f;
                mix_ramp(e->bus[ear][r], x[ear], s->u[ear][r], (end - s->u[ear][r]) * inv, N);
                s->u[ear][r] = end;
            }
        }
        s->rank = want;

        for (int sl = 0; sl < SA_ER_SLOTS; sl++) {
            for (int ear = 0; ear < 2; ear++) {
                float cur = s->send[sl][ear];
                float end = cur + alpha * (t->er_send[sl][ear] - cur);
                if (cur > 1e-7f || end > 1e-7f || cur < -1e-7f || end < -1e-7f)
                    mix_ramp(e->er_in[sl][ear], x[ear], cur, (end - cur) * inv, N);
                s->send[sl][ear] = end;
            }
        }
    }

    /* Step 7.1: shared early-reflection delays, re-injected on the first 4 modes */
    {
        float er_L[SA_MAX_BLOCK], er_R[SA_MAX_BLOCK];
        for (int n = 0; n < N; n++) {
            float inL[SA_ER_SLOTS], inR[SA_ER_SLOTS];
            for (int sl = 0; sl < SA_ER_SLOTS; sl++) {
                inL[sl] = e->er_in[sl][0][n];
                inR[sl] = e->er_in[sl][1][n];
            }
            sa_er_tick(&e->er, inL, inR, &er_L[n], &er_R[n]);
        }
        for (int r = 0; r < SA_BG_RANK; r++) {
            mix_ramp(e->bus[0][r], er_L, LD(e->er_coef[0][r]), 0.0f, N);
            mix_ramp(e->bus[1][r], er_R, LD(e->er_coef[1][r]), 0.0f, N);
        }
    }

    sa_output_stage(e, out_L, out_R, NULL, NULL, NULL, NULL, N, alpha);
    return 0;
}
