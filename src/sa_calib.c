/* Step 2: 5-click fast weights.  Step 4: head rotation, Woodworth ITD, head-radius solver.
 * Control-thread code only. */
#include <math.h>
#include "sa_engine.h"

void sa_ttt_apply_click(float z_fast[HRTF_LORA], int click_idx, float choice_sign) {
    if (click_idx < 0) return;
    int k = click_idx % HRTF_LORA;
    float step = 0.65f / (1.0f + 0.2f * (float)click_idx);
    z_fast[k] = 0.98f * z_fast[k] + step * choice_sign;
}

void sa_ttt_rebuild_user_table(const float z_fast[HRTF_LORA], float U_user[N_DIR][2][SA_RANK]) {
    for (int d = 0; d < N_DIR; d++)
        for (int ear = 0; ear < 2; ear++)
            for (int r = 0; r < SA_RANK; r++) {
                float v = U_base[d][ear][r];
                for (int k = 0; k < HRTF_LORA; k++) v += z_fast[k] * delta_U[k][d][ear][r];
                U_user[d][ear][r] = v;
            }
}

/* R = Rz(yaw) * Ry(-pitch) * Rx(roll) in the x-front, y-left, z-up frame. */
void sa_head_rotation(float R[3][3], float yaw, float pitch_up, float roll) {
    float cy = cosf(yaw), sy = sinf(yaw);
    float cp = cosf(-pitch_up), sp = sinf(-pitch_up);
    float cr = cosf(roll), sr = sinf(roll);
    R[0][0] = cy * cp; R[0][1] = cy * sp * sr - sy * cr; R[0][2] = cy * sp * cr + sy * sr;
    R[1][0] = sy * cp; R[1][1] = sy * sp * sr + cy * cr; R[1][2] = sy * sp * cr - cy * sr;
    R[2][0] = -sp;     R[2][1] = cp * sr;                R[2][2] = cp * cr;
}

void sa_world_to_head(const float R[3][3], const float w[3], float h[3]) {
    for (int i = 0; i < 3; i++) h[i] = R[0][i] * w[0] + R[1][i] * w[1] + R[2][i] * w[2];
}

/* Woodworth uses the LATERAL angle asin(y), not azimuth: front, back and overhead are 0. */
float sa_woodworth_itd(float lat, float a_radius) {
    if (lat > 1.0f) lat = 1.0f;
    if (lat < -1.0f) lat = -1.0f;
    return (a_radius / SA_SPEED_OF_SOUND) * (asinf(lat) + lat);
}

float sa_world_to_head_itd(const float R[3][3], const float w_dir[3], float a_radius) {
    float h[3];
    sa_world_to_head(R, w_dir, h);
    return sa_woodworth_itd(h[1], a_radius);
}

int sa_pinv_3xT(const float M[][3], int T, float pinv[3][SA_CAL_MAX_T]) {
    if (T < 3 || T > SA_CAL_MAX_T) return -1;
    double A[3][3] = {{0}}, L[3][3] = {{0}};
    for (int t = 0; t < T; t++)
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) A[i][j] += (double)M[t][i] * M[t][j];
    double trace = A[0][0] + A[1][1] + A[2][2];
    for (int i = 0; i < 3; i++) {                 /* Cholesky with rank check */
        for (int j = 0; j <= i; j++) {
            double s = A[i][j];
            for (int k = 0; k < j; k++) s -= L[i][k] * L[j][k];
            if (i == j) {
                if (s <= 1e-5 * trace) return -1;
                L[i][i] = sqrt(s);
            } else {
                L[i][j] = s / L[j][j];
            }
        }
    }
    for (int t = 0; t < T; t++) {                 /* solve A p = M[t] */
        double y[3], p[3];
        for (int i = 0; i < 3; i++) {
            y[i] = M[t][i];
            for (int k = 0; k < i; k++) y[i] -= L[i][k] * y[k];
            y[i] /= L[i][i];
        }
        for (int i = 2; i >= 0; i--) {
            p[i] = y[i];
            for (int k = i + 1; k < 3; k++) p[i] -= L[k][i] * p[k];
            p[i] /= L[i][i];
        }
        for (int i = 0; i < 3; i++) pinv[i][t] = (float)p[i];
    }
    return 0;
}

/* Solve asin(s) + s = target. */
static float invert_woodworth(float target) {
    const float lim = 0.9999f;
    float s = 0.5f * target;
    if (s > lim) s = lim;
    if (s < -lim) s = -lim;                       /* never hand asinf a value outside [-1,1] */
    for (int k = 0; k < 8; k++) {
        s -= (asinf(s) + s - target) / (1.0f / sqrtf(1.0f - s * s) + 1.0f);
        if (s > lim) s = lim;
        if (s < -lim) s = -lim;
    }
    return s;
}

static float solve_direction(const float pinv[3][SA_CAL_MAX_T], const float *tau, int T,
                             float a, float u[3]) {
    u[0] = u[1] = u[2] = 0.0f;
    for (int t = 0; t < T; t++) {
        float s = invert_woodworth(SA_SPEED_OF_SOUND * tau[t] / a);
        for (int i = 0; i < 3; i++) u[i] += pinv[i][t] * s;
    }
    return u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
}

int sa_calibrate_head_radius(const float pinv[3][SA_CAL_MAX_T], const float *tau_obs, int T,
                             float *radius_out, float dir_out[3]) {
    if (T < 3 || T > SA_CAL_MAX_T) return -1;
    float lo = 0.070f, hi = 0.105f, u[3];
    if (solve_direction(pinv, tau_obs, T, lo, u) < 1.0f) return -1;   /* not bracketed */
    if (solve_direction(pinv, tau_obs, T, hi, u) > 1.0f) return -1;
    for (int iter = 0; iter < 24; iter++) {
        float a = 0.5f * (lo + hi);
        if (solve_direction(pinv, tau_obs, T, a, u) > 1.0f) lo = a; else hi = a;
    }
    float a = 0.5f * (lo + hi);
    float n2 = solve_direction(pinv, tau_obs, T, a, u);
    *radius_out = a;
    if (dir_out) {
        float inv = 1.0f / sqrtf(n2);
        for (int i = 0; i < 3; i++) dir_out[i] = u[i] * inv;
    }
    return 0;
}
