/* Cube-map direction lookup and per-direction SourceParams builder. */
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "sa_engine.h"

#define LUT_N 32
static unsigned short dir_lut[6][LUT_N][LUT_N];
static int lut_ready = 0;

static inline int is_finite_f32(float x) {
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7F800000u) != 0x7F800000u;
}

static int brute_nearest(const float v[3]) {
    int best = 0;
    float bd = -2.0f;
    for (int d = 0; d < N_DIR; d++) {
        float dot = v[0] * sofa_dirs[d][0] + v[1] * sofa_dirs[d][1] + v[2] * sofa_dirs[d][2];
        if (dot > bd) { bd = dot; best = d; }
    }
    return best;
}

void sa_dir_lut_init(void) {
    if (lut_ready) return;
    for (int f = 0; f < 6; f++)
        for (int i = 0; i < LUT_N; i++)
            for (int j = 0; j < LUT_N; j++) {
                int ax = f / 2;
                float v[3];
                v[ax] = (f & 1) ? -1.0f : 1.0f;
                v[(ax + 1) % 3] = 2.0f * ((float)i + 0.5f) / LUT_N - 1.0f;
                v[(ax + 2) % 3] = 2.0f * ((float)j + 0.5f) / LUT_N - 1.0f;
                float inv = 1.0f / sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
                for (int k = 0; k < 3; k++) v[k] *= inv;
                dir_lut[f][i][j] = (unsigned short)brute_nearest(v);
            }
    lut_ready = 1;
}

static int lut_cell(float t) {
    if (!is_finite_f32(t)) return 0;
    int i = (int)((t + 1.0f) * 0.5f * LUT_N);
    return i < 0 ? 0 : (i >= LUT_N ? LUT_N - 1 : i);
}

int sa_nearest_dir(const float v[3]) {
    if (!lut_ready) sa_dir_lut_init();
    if (!is_finite_f32(v[0]) || !is_finite_f32(v[1]) || !is_finite_f32(v[2])) return 0;
    float a[3] = {v[0] < 0 ? -v[0] : v[0], v[1] < 0 ? -v[1] : v[1], v[2] < 0 ? -v[2] : v[2]};
    int ax = a[0] >= a[1] ? (a[0] >= a[2] ? 0 : 2) : (a[1] >= a[2] ? 1 : 2);
    if (!(a[ax] > 0.0f)) return 0;
    float inv = 1.0f / a[ax];
    int f = 2 * ax + (v[ax] < 0 ? 1 : 0);
    return dir_lut[f][lut_cell(v[(ax + 1) % 3] * inv)][lut_cell(v[(ax + 2) % 3] * inv)];
}

void sa_params_for_direction(SourceParams *p, const float h[3], float gain, float a_radius,
                             const float U_user[N_DIR][2][SA_RANK], int foreground) {
    int d = sa_nearest_dir(h);
    memset(p, 0, sizeof(*p));
    for (int ear = 0; ear < 2; ear++)
        for (int r = 0; r < SA_RANK; r++) p->u[ear][r] = gain * U_user[d][ear][r];
    p->itd_sec = sa_woodworth_itd(h[1], a_radius);
    /* 3-slot early reflections (6 ms, 13 ms, 23 ms): lateralized first/opposite wall + diffuse */
    float lat = h[1] < -1.0f ? -1.0f : (h[1] > 1.0f ? 1.0f : h[1]);
    p->er_send[0][0] = gain * 0.18f * (1.0f + 0.25f * lat);
    p->er_send[0][1] = gain * 0.18f * (1.0f - 0.25f * lat);
    p->er_send[1][0] = gain * 0.12f * (1.0f - 0.25f * lat);
    p->er_send[1][1] = gain * 0.12f * (1.0f + 0.25f * lat);
    p->er_send[2][0] = gain * 0.08f;
    p->er_send[2][1] = gain * 0.08f;
    p->is_foreground = foreground ? 1.0f : 0.0f;
}
