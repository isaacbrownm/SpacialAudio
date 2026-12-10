/* Measurable behaviour of the walkable world. Exit code 0 = all passed. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sa_world.h"

static int fails = 0, checks = 0;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("  FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define N 128
#define LEN (N * 375)                    /* one second */
static SaWorld W;
static float X[LEN], L[LEN], R[LEN];

static void setup(float lx, float ly, float sx, float sy, int echoes, float reverb) {
    sw_init(&W);
    W.echoes = echoes;
    W.reverb = reverb;
    W.engine.limiter.threshold = 1e9f;
    sw_set_listener(&W, lx, ly, 1.6f, 0.0f, 0.0f);
    sw_set_source(&W, 0, sx, sy, 1.6f, 1.0f, 1);
}
static void block(int at) {
    const float *in[SW_SOURCES] = {X + at};
    sw_render(&W, in, L + at, R + at, N);
}
static void run(void) { for (int at = 0; at < LEN; at += N) block(at); }
static void impulse(void) { memset(X, 0, sizeof(X)); X[4800] = 1.0f; run(); }
static void noise(void) { srand(7); for (int i = 0; i < LEN; i++) X[i] = 0.2f * ((float)rand() / RAND_MAX - 0.5f); run(); }
static double energy(int a, int b) { double e = 0; for (int i = a; i < b; i++) e += (double)L[i] * L[i] + (double)R[i] * R[i]; return e; }
static double hf_ratio(void) {           /* share of energy in the first difference */
    double e = 0, d = 0;
    for (int i = 4801; i < LEN; i++) { e += (double)L[i] * L[i]; d += (double)(L[i] - L[i - 1]) * (L[i] - L[i - 1]); }
    return d / (e + 1e-30);
}
static int onset(void) {
    float pk = 0;
    for (int i = 4800; i < LEN; i++) pk = fmaxf(pk, fabsf(L[i]));
    for (int i = 4800; i < LEN; i++) if (fabsf(L[i]) > 0.3f * pk) return i - 4800;
    return -1;
}

static void test_distance_delay(void) {
    setup(1.0f, 3.0f, 2.0f, 3.0f, 0, 0.0f); impulse(); int a = onset();
    setup(1.0f, 3.0f, 5.0f, 3.0f, 0, 0.0f); impulse(); int b = onset();
    int want = (int)(3.0f / 343.0f * 48000.0f);
    printf("  3 m further arrives %d samples later (physics: %d)\n", b - a, want);
    CHECK(abs(b - a - want) <= 4, "delay %d want %d", b - a, want);
}

static void test_echoes(void) {
    setup(2.0f, 2.0f, 4.0f, 2.0f, 0, 0.0f); impulse(); double dry = energy(5500, 9000);
    setup(2.0f, 2.0f, 4.0f, 2.0f, 1, 0.0f); impulse(); double wet = energy(5500, 9000);
    CHECK(wet > 100.0 * (dry + 1e-12), "no echoes: %g vs %g", wet, dry);
    int n2 = 0;
    for (int i = 0; i < W.n_paths; i++) n2 += W.paths[i * SW_PATH_STRIDE + 1] == 2.0f;
    CHECK(n2 == 4, "expected 4 wall echo paths, got %d", n2);
}

static void test_doorways(void) {
    /* hall -> living room, in line with the door */
    setup(5.0f, 3.0f, 9.0f, 3.0f, 0, 0.0f); noise(); double open = energy(9600, LEN), open_hf = hf_ratio();
    /* same distance, but the door is off the line: the sound has to bend */
    setup(5.0f, 1.0f, 9.0f, 1.0f, 0, 0.0f); noise(); double bent = energy(9600, LEN), bent_hf = hf_ratio();
    printf("  round a corner: %.1f dB quieter, treble share %.2f -> %.2f\n",
           10 * log10(open / bent), open_hf, bent_hf);
    CHECK(bent < 0.7 * open, "bent path not quieter");
    CHECK(bent_hf < 0.7 * open_hf, "bent path not duller");
}

static void test_doppler(void) {
    setup(0.5f, 3.0f, 6.9f, 3.0f, 0, 0.0f);
    for (int i = 0; i < LEN; i++) X[i] = 0.2f * sinf(6.2831853f * 1000.0f * i / 48000.0f);
    for (int at = 0; at < LEN; at += N) {
        sw_set_source(&W, 0, 6.9f - 5.0f * at / 48000.0f, 3.0f, 1.6f, 1.0f, 1);
        block(at);
    }
    int first = -1, last = -1, count = 0;
    for (int i = 14400; i < 43200; i++)
        if (L[i - 1] < 0 && L[i] >= 0) { if (first < 0) first = i; else count++; last = i; }
    double hz = 48000.0 * count / (last - first);
    printf("  1000 Hz source closing at 5 m/s is heard at %.1f Hz (physics: 1014.6)\n", hz);
    CHECK(fabs(hz - 1014.6) < 2.0, "doppler %f", hz);
}

/* Walking through a doorway must not click. */
static void test_walk_is_smooth(void) {
    const float ys[2] = {3.0f, 3.4f};
    for (int c = 0; c < 2; c++) {
        setup(4.0f, ys[c], 10.0f, 1.0f, 1, 1.0f);
        for (int i = 0; i < LEN; i++) X[i] = 0.2f * sinf(6.2831853f * 220.0f * i / 48000.0f);
        float still = 0, moving = 0;
        for (int at = 0; at < LEN; at += N) {
            float t = at < LEN / 4 ? 0.0f : (at - LEN / 4) / (0.75f * LEN);
            sw_set_listener(&W, 4.0f + 6.0f * t, ys[c], 1.6f, 0.0f, 0.0f);
            block(at);
        }
        for (int i = 4800; i < LEN; i++) {
            float d = fabsf(L[i] - 2 * L[i - 1] + L[i - 2]);
            if (i < LEN / 4) still = fmaxf(still, d); else moving = fmaxf(moving, d);
        }
        printf("  walk %d: sharpest kink %.5f moving vs %.5f standing\n", c, moving, still);
        CHECK(moving < 6.0f * still + 0.002f, "click while walking: %g vs %g", moving, still);
    }
}

static void test_stereo_is_a_fair_comparison(void) {
    setup(2.0f, 3.0f, 3.5f, 3.0f, 0, 0.0f); noise(); double hrtf = energy(9600, LEN);
    setup(2.0f, 3.0f, 3.5f, 3.0f, 0, 0.0f); W.stereo = 1; noise(); double pan = energy(9600, LEN);
    printf("  3D vs stereo level for a source ahead: %+.1f dB\n", 10 * log10(hrtf / pan));
    CHECK(fabs(10 * log10(hrtf / pan)) < 1.5, "modes are not level matched");
    for (int i = 9600; i < LEN; i++) if (fabsf(L[i] - R[i]) > 1e-5f) { CHECK(0, "stereo centre differs"); break; }
    /* front and back sound identical in stereo, different in 3D */
    static float keep[LEN];
    memcpy(keep, L, sizeof(L));
    setup(2.0f, 3.0f, 0.5f, 3.0f, 0, 0.0f); W.stereo = 1; noise();
    double diff = 0; for (int i = 9600; i < LEN; i++) diff += fabsf(L[i] - keep[i]);
    CHECK(diff / LEN < 1e-3, "stereo should not tell front from back: %g", diff / LEN);
}

static void test_fuzz(void) {
    sw_init(&W);
    srand(3);
    static float x[SW_SOURCES][N];
    const float *in[SW_SOURCES];
    float l[N], r[N];
    int bad = 0;
    for (int b = 0; b < 4000; b++) {
        for (int s = 0; s < SW_SOURCES; s++) {
            for (int i = 0; i < N; i++) x[s][i] = (float)rand() / RAND_MAX - 0.5f;
            in[s] = x[s];
            if (b % 37 == 0)
                sw_set_source(&W, s, 12.0f * rand() / RAND_MAX, 10.0f * rand() / RAND_MAX,
                              2.5f * rand() / RAND_MAX, 1.0f, rand() % 5 != 0);
        }
        if (b % 53 == 0) {
            sw_set_listener(&W, 12.0f * rand() / RAND_MAX, 10.0f * rand() / RAND_MAX, 1.6f,
                            6.0f * rand() / RAND_MAX, 0.0f);
            W.stereo = rand() & 1;
        }
        sw_render(&W, in, l, r, N);
        for (int i = 0; i < N; i++) bad += !(fabsf(l[i]) <= 0.951f && fabsf(r[i]) <= 0.951f);
        CHECK(W.n_paths <= SW_MAX_PATHS, "path overflow");
    }
    CHECK(bad == 0, "%d samples out of range", bad);
}

int main(void) {
    test_distance_delay();
    test_echoes();
    test_doorways();
    test_doppler();
    test_walk_is_smooth();
    test_stereo_is_a_fair_comparison();
    test_fuzz();
    printf("%d checks, %d failures\n", checks, fails);
    return fails != 0;
}
