/* Core engine + WASM wrapper tests. Exit code 0 = all passed. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sa_engine.h"

#define PI 3.14159265358979f
static int fails = 0, checks = 0;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("  FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

typedef struct SaWasmCtx SaWasmCtx;
SaWasmCtx *sa_wasm_create(int max_sources);
void sa_wasm_destroy(SaWasmCtx *ctx);
float *sa_wasm_get_input_ptr(SaWasmCtx *ctx, int src_idx);
const float *sa_wasm_get_out_l_ptr(const SaWasmCtx *ctx);
const float *sa_wasm_get_out_r_ptr(const SaWasmCtx *ctx);
int sa_wasm_get_sample_rate(void);
int sa_wasm_get_max_block(void);
void sa_wasm_set_head_pose(SaWasmCtx *ctx, float yaw_left, float pitch_up, float roll_right_down, float a_radius);
void sa_wasm_set_source_world(SaWasmCtx *ctx, int src_idx, float wx, float wy, float wz, float gain, int foreground);
void sa_wasm_set_room(SaWasmCtx *ctx, float wet_mix, float rt60_sec, float master_gain);
void sa_wasm_set_hptf_eq(SaWasmCtx *ctx, int ear, float f0, float quality, float gain_db);
float sa_wasm_knife_edge_gain(float fresnel_x);
void sa_wasm_apply_click(SaWasmCtx *ctx, int click_idx, float choice_sign);
void sa_wasm_reset_clicks(SaWasmCtx *ctx);
int sa_wasm_render(SaWasmCtx *ctx, int n_active_sources, int block_len);

static SaEngine E;
static SpatialSource S[4];
static float U[N_DIR][2][SA_RANK];

static float rnd(void) { return 2.0f * (float)rand() / (float)RAND_MAX - 1.0f; }

static void dry_engine(void) {
    sa_engine_init(&E);
    atomic_store(&E.wet_mix, 0.0f);
    E.smooth_samples = 0.0f;
    E.limiter.threshold = 1e9f;
}

static void test_itd(void) {
    float R[3][3];
    sa_head_rotation(R, 0, 0, 0);
    const float a = 0.0875f, front[3] = {1, 0, 0}, back[3] = {-1, 0, 0}, up[3] = {0, 0, 1};
    const float left[3] = {0, 1, 0}, right[3] = {0, -1, 0};
    CHECK(fabsf(sa_world_to_head_itd(R, front, a)) < 1e-9f, "front ITD");
    CHECK(fabsf(sa_world_to_head_itd(R, back, a)) < 1e-9f, "back ITD");
    CHECK(fabsf(sa_world_to_head_itd(R, up, a)) < 1e-9f, "overhead ITD");
    float want = a / 343.0f * (PI / 2 + 1);
    CHECK(fabsf(sa_world_to_head_itd(R, left, a) - want) < 1e-7f, "left ITD");
    CHECK(fabsf(sa_world_to_head_itd(R, right, a) + want) < 1e-7f, "right ITD");
    float prev = 0, worst = 0;
    for (int d = 0; d <= 360; d++) {
        float w[3] = {cosf(d * PI / 180), sinf(d * PI / 180), 0};
        float t = sa_world_to_head_itd(R, w, a);
        if (d && fabsf(t - prev) > worst) worst = fabsf(t - prev);
        prev = t;
    }
    CHECK(worst < 12e-6f, "ITD must be continuous, worst step %.1f us", worst * 1e6f);
    sa_head_rotation(R, PI / 2, 0, 0);
    CHECK(fabsf(sa_world_to_head_itd(R, left, a)) < 1e-6f, "yaw toward source");
    sa_head_rotation(R, 0, 0, 0.3f);
    CHECK(sa_world_to_head_itd(R, up, a) > 1e-5f, "roll right-ear-down puts overhead on the left");
    sa_head_rotation(R, 0, 0.3f, 0);
    float h[3];
    sa_world_to_head(R, front, h);
    CHECK(h[2] < -0.25f, "looking up moves a front source below the nose");
    sa_head_rotation(R, 0.7f, -0.4f, 0.9f);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            float d = R[0][i] * R[0][j] + R[1][i] * R[1][j] + R[2][i] * R[2][j];
            CHECK(fabsf(d - (i == j)) < 1e-5f, "rotation not orthonormal");
        }
}

static void test_reference_render(int block) {
    enum { LEN = 4096 };
    static float x[LEN], outL[LEN], outR[LEN], refL[LEN], refR[LEN], bus[2][SA_RANK][LEN];
    srand(1);
    for (int n = 0; n < LEN; n++) x[n] = 0.1f * rnd();
    SourceParams p = {0};
    for (int e = 0; e < 2; e++) for (int r = 0; r < SA_RANK; r++) p.u[e][r] = rnd() * 0.5f;
    p.itd_sec = 313.7e-6f;
    p.is_foreground = 1;
    dry_engine();
    sa_source_init(&S[0]);
    sa_source_publish(&S[0], &p);
    for (int off = 0; off < LEN; off += block) {
        const float *in = x + off;
        sa_render(&E, S, 1, &in, outL + off, outR + off, block);
    }
    float half = 0.5f * p.itd_sec * HRTF_FS;
    memset(bus, 0, sizeof(bus));
    for (int e = 0; e < 2; e++) {
        float d = SA_BASE_DELAY + (e ? half : -half);
        int k = (int)d; float fr = d - k;
        for (int n = 0; n < LEN; n++) {
            float xm1 = n - k + 1 >= 0 ? x[n - k + 1] : 0;
            float x0  = n - k     >= 0 ? x[n - k]     : 0;
            float x1  = n - k - 1 >= 0 ? x[n - k - 1] : 0;
            float x2  = n - k - 2 >= 0 ? x[n - k - 2] : 0;
            float c1 = -0.33333334f * xm1 - 0.5f * x0 + x1 - 0.16666667f * x2;
            float c2 = 0.5f * (xm1 + x1) - x0;
            float c3 = 0.16666667f * (x2 - xm1) + 0.5f * (x0 - x1);
            float v = ((c3 * fr + c2) * fr + c1) * fr + x0;
            float g = n < block ? (float)(n + 1) / block : 1.0f;
            for (int r = 0; r < SA_RANK; r++) bus[e][r][n] = g * p.u[e][r] * v;
        }
    }
    float err = 0, peak = 0;
    for (int n = 0; n < LEN; n++) {
        refL[n] = refR[n] = 0;
        for (int r = 0; r < SA_RANK; r++)
            for (int k = 0; k < SA_TAPS && k <= n; k++) {
                refL[n] += bus[0][r][n - k] * V_eigen[r][k];
                refR[n] += bus[1][r][n - k] * V_eigen[r][k];
            }
        err = fmaxf(err, fmaxf(fabsf(refL[n] - outL[n]), fabsf(refR[n] - outR[n])));
        peak = fmaxf(peak, fabsf(refL[n]));
    }
    CHECK(peak > 1e-3f, "reference is silent");
    CHECK(err < 2e-5f * (1 + peak), "block %d: max error %g (peak %g)", block, err, peak);
}

static void test_api_edges(void) {
    float L[SA_MAX_BLOCK + 1], R[SA_MAX_BLOCK + 1], x[SA_MAX_BLOCK];
    for (int i = 0; i < SA_MAX_BLOCK; i++) x[i] = 1;
    const float *in = x;
    dry_engine();
    sa_source_init(&S[0]);
    CHECK(sa_render(&E, S, 1, &in, L, R, 0) == -1, "block 0");
    CHECK(sa_render(&E, S, 1, &in, L, R, SA_MAX_BLOCK + 1) == -1, "block too big");
    CHECK(sa_render(&E, S, 1, &in, L, R, 1) == 0, "block 1");
    sa_render(&E, S, 1, &in, L, R, 256);
    for (int i = 0; i < 256; i++) CHECK(L[i] == 0 && R[i] == 0, "unpublished source must be silent");
}

static void test_no_clicks(void) {
    dry_engine();
    E.smooth_samples = 0.012f * HRTF_FS;
    sa_source_init(&S[0]);
    float h[3] = {0.5f, 0.8f, 0.33f};
    float inv = 1 / sqrtf(h[0] * h[0] + h[1] * h[1] + h[2] * h[2]);
    for (int i = 0; i < 3; i++) h[i] *= inv;
    SourceParams p;
    float L[128], R[128], x[128], prevL = 0, steady = 0, trans = 0;
    const float *in = x;
    long n = 0;
    for (int b = 0; b < 600; b++) {
        if (b == 0 || b == 300) {
            sa_params_for_direction(&p, h, 1.0f, 0.0875f, U, b == 0);
            sa_source_publish(&S[0], &p);
        }
        for (int i = 0; i < 128; i++, n++) x[i] = 0.2f * sinf(2 * PI * 200.0f * n / HRTF_FS);
        sa_render(&E, S, 1, &in, L, R, 128);
        for (int i = 0; i < 128; i++) {
            float d = fabsf(L[i] - prevL);
            if (b > 200 && b < 300) steady = fmaxf(steady, d);
            if (b >= 300) trans = fmaxf(trans, d);
            prevL = L[i];
        }
    }
    CHECK(trans < 3.0f * steady + 2e-3f, "click on FG->BG: step %g vs steady %g", trans, steady);
}

static void test_early_reflections(void) {
    static EarlyReflectionBus er;
    float in[3] = {0}, L, R;
    int hits[3] = {0}, n_hits = 0;
    for (int n = 0; n < 3000; n++) {
        in[0] = in[1] = in[2] = (n == 0);
        sa_er_tick(&er, in, in, &L, &R);
        if (L != 0 && n_hits < 3) hits[n_hits++] = n;
    }
    CHECK(n_hits == 3 && hits[0] == SA_ER_DELAY_SAMP[0] && hits[1] == SA_ER_DELAY_SAMP[1] && hits[2] == SA_ER_DELAY_SAMP[2],
          "ER taps %d %d %d", hits[0], hits[1], hits[2]);
}

static void test_fdn_rt60(void) {
    static Fdn8 f;
    static float ir[HRTF_FS * 2];
    const float rt = 0.5f;
    sa_fdn_init(&f, rt);
    for (int n = 0; n < HRTF_FS * 2; n++) {
        float w[8] = {0}, L, R;
        if (n == 0) for (int m = 0; m < 8; m++) w[m] = 1;
        sa_fdn_tick(&f, w, &L, &R);
        ir[n] = L;
        CHECK(isfinite(L) && isfinite(R), "FDN blew up");
        if (!isfinite(L)) return;
    }
    double total = 0, acc = 0, t5 = -1, t25 = -1;
    for (int n = 0; n < HRTF_FS * 2; n++) total += (double)ir[n] * ir[n];
    for (int n = 0; n < HRTF_FS * 2; n++) {
        double db = 10 * log10((total - acc) / total + 1e-30);
        if (t5 < 0 && db <= -5) t5 = (double)n / HRTF_FS;
        if (t25 < 0 && db <= -25) { t25 = (double)n / HRTF_FS; break; }
        acc += (double)ir[n] * ir[n];
    }
    double measured = 3.0 * (t25 - t5);
    printf("  FDN: requested RT60 %.2f s, measured (T20, air damping on) %.3f s\n", rt, measured);
    CHECK(measured > 0.7 * rt && measured < 1.15 * rt, "RT60 off: %f", measured);
}

static void test_knife_and_limiter(void) {
    const float v[] = {0, 0.5f, 1, 2, 3, 5};
    const float ref[] = {0.5f, 0.30783f, 0.20267f, 0.11103f, 0.07480f, 0.04500f};
    for (int i = 0; i < 6; i++) {
        float db = 20 * log10f(sa_knife_edge_gain(v[i]) / ref[i]);
        CHECK(fabsf(db) < 0.12f, "knife edge at v=%.1f off by %.2f dB", v[i], db);
    }
    CHECK(fabsf(sa_knife_edge_gain(-1e-4f) - 0.5f) < 1e-3f, "continuous at grazing");
    CHECK(sa_knife_edge_gain(-3) == 1.0f, "clear path");
    Limiter lim = {1.0f, 0.95f, 1e-4f};
    float L[256], R[256];
    for (int b = 0; b < 200; b++) {
        for (int i = 0; i < 256; i++) { L[i] = 20 * rnd(); R[i] = rnd(); }
        sa_limiter_process(&lim, L, R, 256);
        for (int i = 0; i < 256; i++) CHECK(fabsf(L[i]) <= 0.95001f && fabsf(R[i]) <= 0.95001f, "limiter overshoot");
    }
}

static void test_ttt(void) {
    float z[8] = {0};
    static float T[N_DIR][2][SA_RANK];
    sa_ttt_rebuild_user_table(z, T);
    CHECK(memcmp(T, U_base, sizeof(T)) == 0, "z = 0 must give the base table");
    for (int t = 0; t < 5; t++) sa_ttt_apply_click(z, t, t & 1 ? -1.0f : 1.0f);
    CHECK(fabsf(z[0] - 0.65f) < 1e-6f && fabsf(z[1] + 0.65f / 1.2f) < 1e-6f && z[5] == 0, "fast weights");
    sa_ttt_rebuild_user_table(z, T);
    double diff = 0, base = 0;
    for (int d = 0; d < N_DIR; d++) for (int e = 0; e < 2; e++) for (int r = 0; r < SA_RANK; r++) {
        diff += pow(T[d][e][r] - U_base[d][e][r], 2); base += pow(U_base[d][e][r], 2);
    }
    printf("  5 clicks change the coefficient table by %.1f%% RMS\n", 100 * sqrt(diff / base));
    CHECK(sqrt(diff / base) > 0.02, "calibration has no audible effect");
}

static int cmpf(const void *a, const void *b) { float d = *(const float *)a - *(const float *)b; return d < 0 ? -1 : d > 0; }

static void test_head_radius(void) {
    enum { T = 10, TRIALS = 200 };
    float M[T][3], Rm[T][3][3], pinv[3][SA_CAL_MAX_T], tau[T], a, dir[3];
    for (int t = 0; t < T; t++) {
        float ph = 2 * PI * t / T;
        sa_head_rotation(Rm[t], 8 * PI / 180 * sinf(ph), 0, 6 * PI / 180 * cosf(ph));
        for (int i = 0; i < 3; i++) M[t][i] = Rm[t][i][1];
    }
    CHECK(sa_pinv_3xT(M, T, pinv) == 0, "yaw+roll must be solvable");
    float ang[TRIALS], el[TRIALS], rad[TRIALS];
    int ok = 0;
    srand(5);
    for (int k = 0; k < TRIALS; k++) {
        float az = PI * rnd(), z = 0.85f * rnd(), c = sqrtf(1 - z * z);
        float w[3] = {c * cosf(az), c * sinf(az), z}, truea = 0.0875f + 0.008f * rnd();
        for (int t = 0; t < T; t++) tau[t] = sa_world_to_head_itd(Rm[t], w, truea);
        if (sa_calibrate_head_radius(pinv, tau, T, &a, dir)) continue;
        float dot = w[0] * dir[0] + w[1] * dir[1] + w[2] * dir[2];
        ang[ok] = acosf(fminf(1, dot)) * 180 / PI;
        el[ok] = fabsf(asinf(dir[2]) - asinf(w[2])) * 180 / PI;
        rad[ok] = fabsf(a - truea) * 1000;
        ok++;
    }
    qsort(ang, ok, 4, cmpf); qsort(el, ok, 4, cmpf); qsort(rad, ok, 4, cmpf);
    CHECK(ok > TRIALS * 0.9 && el[ok / 2] < 0.2f && rad[ok / 2] < 0.2f, "noise-free solver inaccurate");
}

static void test_dir_lut(void) {
    double worst = 0;
    srand(9);
    for (int k = 0; k < 20000; k++) {
        float v[3] = {rnd(), rnd(), rnd()}, n = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (n < 0.1f) continue;
        for (int i = 0; i < 3; i++) v[i] /= n;
        float best = -2;
        for (int d = 0; d < N_DIR; d++) best = fmaxf(best, v[0] * sofa_dirs[d][0] + v[1] * sofa_dirs[d][1] + v[2] * sofa_dirs[d][2]);
        int d = sa_nearest_dir(v);
        float got = v[0] * sofa_dirs[d][0] + v[1] * sofa_dirs[d][1] + v[2] * sofa_dirs[d][2];
        double extra = (acos(fmin(1, got)) - acos(fminf(1, best))) * 180 / PI;
        if (extra > worst) worst = extra;
    }
    printf("  direction lookup: worst extra angle vs exact nearest = %.2f deg\n", worst);
    CHECK(worst < 4.0, "LUT too coarse");
}


static void test_er_wiring(void) {
    float h[3] = {0.0f, 1.0f, 0.0f};
    SourceParams p;
    sa_params_for_direction(&p, h, 1.0f, 0.0875f, U, 1);
    CHECK(p.er_send[0][0] > p.er_send[0][1] && p.er_send[0][1] > 0.0f, "slot 0 lateral ER send");
    CHECK(p.er_send[1][1] > p.er_send[1][0] && p.er_send[1][0] > 0.0f, "slot 1 opposite ER send");
    CHECK(fabsf(p.er_send[2][0] - p.er_send[2][1]) < 1e-6f && p.er_send[2][0] > 0.0f, "slot 2 diffuse ER send");

    /* Verify ER energy actually arrives in sa_render when direct U is zeroed */
    static float U_zero[N_DIR][2][SA_RANK];
    memset(U_zero, 0, sizeof(U_zero));
    dry_engine();
    sa_engine_set_er_coef(&E, U[sa_nearest_dir((const float[3]){1, 0, 0})]);
    sa_source_init(&S[0]);
    sa_params_for_direction(&p, h, 1.0f, 0.0875f, U_zero, 1);
    sa_source_publish(&S[0], &p);

    float x[128] = {0}, L[128], R[128];
    const float *in = x;
    double er_energy = 0.0;
    for (int b = 0; b < 16; b++) {
        memset(x, 0, sizeof(x));
        if (b == 0) x[0] = 1.0f;
        sa_render(&E, S, 1, &in, L, R, 128);
        for (int i = 0; i < 128; i++) er_energy += (double)L[i] * L[i] + (double)R[i] * R[i];
    }
    CHECK(er_energy > 1e-4, "early reflections must produce audible energy in sa_render");
}

static void test_wasm_api(void) {
    SaWasmCtx *ctx = sa_wasm_create(4);
    CHECK(ctx != NULL, "sa_wasm_create");
    CHECK(sa_wasm_get_sample_rate() == HRTF_FS, "sample rate");
    CHECK(sa_wasm_get_max_block() == SA_MAX_BLOCK, "max block");
    sa_wasm_set_head_pose(ctx, 0.0f, 0.0f, 0.0f, 0.0875f);
    sa_wasm_set_room(ctx, 0.10f, 0.45f, 1.0f);
    sa_wasm_set_source_world(ctx, 0, 0.0f, 2.0f, 0.0f, 0.8f, 1); /* left */
    sa_wasm_apply_click(ctx, 0, 1.0f);
    float *in0 = sa_wasm_get_input_ptr(ctx, 0);
    const float *outL = sa_wasm_get_out_l_ptr(ctx);
    const float *outR = sa_wasm_get_out_r_ptr(ctx);
    CHECK(in0 && outL && outR, "wasm buffer pointers");
    double energyL = 0, energyR = 0;
    for (int b = 0; b < 8; b++) {
        for (int i = 0; i < 128; i++)
            in0[i] = 0.25f * sinf(2.0f * PI * 440.0f * (b * 128 + i) / (float)HRTF_FS);
        CHECK(sa_wasm_render(ctx, 1, 128) == 0, "sa_wasm_render");
        for (int i = 0; i < 128; i++) {
            CHECK(isfinite(outL[i]) && isfinite(outR[i]), "non-finite wasm output");
            energyL += (double)outL[i] * outL[i];
            energyR += (double)outR[i] * outR[i];
        }
    }
    CHECK(energyL > energyR && energyR > 0.0, "left source should be louder in left ear");
    sa_wasm_set_hptf_eq(ctx, -1, 3000.0f, 1.0f, 3.0f);
    CHECK(fabsf(sa_wasm_knife_edge_gain(0.0f) - 0.5f) < 1e-6f, "wasm knife edge");
    /* Turning head right (-PI/2 yaw_left) must move a front source to the left ear automatically */
    sa_wasm_set_head_pose(ctx, 0.0f, 0.0f, 0.0f, 0.0875f);
    sa_wasm_set_source_world(ctx, 0, 2.0f, 0.0f, 0.0f, 0.8f, 1);
    sa_wasm_set_head_pose(ctx, -PI / 2.0f, 0.0f, 0.0f, 0.0875f);
    double turnL = 0.0, turnR = 0.0;
    for (int b = 0; b < 12; b++) {
        for (int i = 0; i < 128; i++)
            in0[i] = 0.25f * sinf(2.0f * PI * 440.0f * (b * 128 + i) / (float)HRTF_FS);
        CHECK(sa_wasm_render(ctx, 1, 128) == 0, "sa_wasm_render after head turn");
        if (b >= 6) {
            for (int i = 0; i < 128; i++) {
                turnL += (double)outL[i] * outL[i];
                turnR += (double)outR[i] * outR[i];
            }
        }
    }
    CHECK(turnL > turnR && turnR > 0.0, "turning head right should put front source louder in left ear");

    sa_wasm_reset_clicks(ctx);
    sa_wasm_destroy(ctx);
}

static void test_denormal_and_nan(void) {
    Biquad q;
    sa_biquad_identity(&q);
    q.a1 = -0.15f;
    q.b0 = 0.85f;
    biquad_tick(&q, 1e-20f);
    CHECK(q.z1 == 0.0f && q.z2 == 0.0f, "biquad must flush subnormals");

    Limiter lim = {1.0f, 0.95f, 1e-4f};
    float L[4] = {0.5f, NAN, 0.5f, 0.5f};
    float R[4] = {0.5f, 0.5f, 0.5f, 0.5f};
    sa_limiter_process(&lim, L, R, 4);
    for (int i = 0; i < 4; i++)
        CHECK(isfinite(L[i]) && isfinite(R[i]), "limiter must sanitize NaN");
}


static void test_edge_guards(void) {
    Biquad q;
    sa_biquad_peaking(&q, 48000.0f, 25000.0f, 1.0f, 6.0f);
    CHECK(q.b0 == 1.0f && q.a1 == 0.0f && q.a2 == 0.0f, "peaking EQ above Nyquist must fall back to identity");

    float z[HRTF_LORA] = {0};
    sa_ttt_apply_click(z, -5, 1.0f);
    for (int i = 0; i < HRTF_LORA; i++) CHECK(z[i] == 0.0f, "negative click_idx must be ignored");

    float nan_v[3] = {NAN, 0.0f, 1.0f};
    int d = sa_nearest_dir(nan_v);
    CHECK(d >= 0 && d < N_DIR, "NaN direction must clamp safely");

    float L[4], R[4];
    CHECK(sa_render(&E, NULL, 1, NULL, L, R, 4) == -1, "NULL srcs/mono with n_srcs > 0 must fail");
    CHECK(sa_render(&E, S, -1, NULL, L, R, 4) == -1, "negative n_srcs must fail");
}

int main(void) {
    for (int d = 0; d < N_DIR; d++) memcpy(U[d], U_base[d], sizeof(U[d]));
    sa_dir_lut_init();
    test_itd();
    test_api_edges();
    for (int b = 16; b <= 256; b *= 4) test_reference_render(b);
    test_reference_render(1);
    test_no_clicks();
    test_early_reflections();
    test_er_wiring();
    test_fdn_rt60();
    test_knife_and_limiter();
    test_ttt();
    test_head_radius();
    test_dir_lut();
    test_wasm_api();
    test_denormal_and_nan();
    test_edge_guards();
    printf("%d checks, %d failures\n", checks, fails);
    return fails != 0;
}
