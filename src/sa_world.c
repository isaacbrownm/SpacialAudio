/* See sa_world.h. Geometry is recomputed every block from glided positions, so delays,
 * directions and levels move continuously; a path that jumps is cross-faded instead. */
#include <math.h>
#include <string.h>
#include "sa_world.h"

const SwRoom SW_ROOM[SW_ROOMS] = {
    {0.0f, 0.0f,  7.0f,  6.0f, 4.5f, 0.05f},   /* stone hall  */
    {7.0f, 0.0f, 12.0f,  6.0f, 2.8f, 0.30f},   /* living room */
    {7.0f, 6.0f, 12.0f, 10.0f, 2.8f, 0.70f},   /* studio      */
    {0.0f, 6.0f,  7.0f, 10.0f, 3.0f, 0.08f},   /* tiled room  */
};
const SwDoor SW_DOOR[SW_DOORS] = {
    {0, 1, 1, 7.0f, 3.0f}, {1, 2, 0, 9.5f, 6.0f}, {2, 3, 1, 7.0f, 8.0f}, {3, 0, 0, 3.5f, 6.0f},
};

#define ECHO_LEVEL   1.0f
#define REVERB_SEND  0.16f
#define STEREO_TRIM  1.33f
#define JUMP         64.0f                /* samples: beyond this, cross-fade instead of glide */

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float len2(float x, float y) { return sqrtf(x * x + y * y); }
static float len3(float x, float y, float z) { return sqrtf(x * x + y * y + z * z); }
static float lowpass_coef(float hz) {
    return 1.0f - expf(-6.2831853f * clampf(hz, 60.0f, 21000.0f) / (float)HRTF_FS);
}

int sw_room_of(float x, float y) {
    for (int i = 0; i < SW_ROOMS; i++)
        if (x >= SW_ROOM[i].x0 && x < SW_ROOM[i].x1 && y >= SW_ROOM[i].y0 && y < SW_ROOM[i].y1) return i;
    return x < 7.0f ? (y < 6.0f ? 0 : 3) : (y < 6.0f ? 1 : 2);
}

void sw_init(SaWorld *w) {
    memset(w, 0, sizeof(*w));
    sa_dir_lut_init();
    sa_engine_init(&w->engine);
    atomic_store_explicit(&w->engine.wet_mix, 1.0f, memory_order_relaxed);
    w->engine.cur_wet = 1.0f;
    memcpy(w->U, U_base, sizeof(w->U));
    w->radius = 0.0875f;
    w->reverb = 1.0f;
    w->echoes = 1;
    w->pos[0] = w->tgt[0] = 3.5f;
    w->pos[1] = w->tgt[1] = 3.0f;
    w->pos[2] = w->tgt[2] = SW_EAR_HEIGHT;
}

void sw_set_listener(SaWorld *w, float x, float y, float z, float yaw, float pitch) {
    w->tgt[0] = x; w->tgt[1] = y; w->tgt[2] = z; w->yaw = yaw; w->pitch = pitch;
}

void sw_set_source(SaWorld *w, int i, float x, float y, float z, float gain, int on) {
    if (i < 0 || i >= SW_SOURCES) return;
    SwSource *s = &w->src[i];
    s->tgt[0] = x; s->tgt[1] = y; s->tgt[2] = z; s->gain = gain;
    if (on && !s->on) { s->primed = 0; memset(s->line, 0, sizeof(s->line)); memset(s->v, 0, sizeof(s->v)); }
    s->on = on;
}

void sw_snap(SaWorld *w) {
    w->primed = 0;
    for (int i = 0; i < SW_SOURCES; i++) {
        w->src[i].primed = 0;
        memset(w->src[i].v, 0, sizeof(w->src[i].v));
    }
}

/* ------------------------------------------------------------ one voice */
typedef struct {
    float dist;          /* metres travelled */
    float dir[3];        /* arrival direction, map frame, any length */
    float gain, cutoff;
} Arrival;

typedef struct {
    float bus_dry[2][SA_MAX_BLOCK];
    int   n;
} Mix;

/* Read a gliding delay, low-pass it, and ramp it into the modal buses (or the stereo bus). */
static void voice_run(SaWorld *w, SwSource *s, SwVoice *v, Mix *m, int rank, float d0, float d1,
                      float g0, float g1, float h0, float h1,
                      const float u1[2][SA_RANK], float pan1, float lp_a) {
    const int N = m->n;
    const float inv = 1.0f / (float)N;
    for (int ear = 0; ear < 2; ear++) {
        float x[SA_MAX_BLOCK];
        const float sign = ear ? 1.0f : -1.0f;   /* positive ITD: left leads */
        float a = (float)SA_BASE_DELAY + d0 + (w->stereo ? 0.0f : sign * h0);
        float b = (float)SA_BASE_DELAY + d1 + (w->stereo ? 0.0f : sign * h1);
        float step = (b - a) * inv, y = v->lp[ear];
        for (int i = 0; i < N; i++) {
            float d = a + step * (float)(i + 1);
            int   k = (int)d;
            float f = d - (float)k;
            int   at = w->w + i - k;
            float xm1 = s->line[(at + 1) & (SW_LINE - 1)];
            float x0  = s->line[at & (SW_LINE - 1)];
            float x1  = s->line[(at - 1) & (SW_LINE - 1)];
            float x2  = s->line[(at - 2) & (SW_LINE - 1)];
            float c1 = -0.33333334f * xm1 - 0.5f * x0 + x1 - 0.16666667f * x2;
            float c2 = 0.5f * (xm1 + x1) - x0;
            float c3 = 0.16666667f * (x2 - xm1) + 0.5f * (x0 - x1);
            y += lp_a * ((((c3 * f + c2) * f + c1) * f + x0) - y);
            x[i] = y;
        }
        v->lp[ear] = (y > -1e-18f && y < 1e-18f) ? 0.0f : y;

        if (w->stereo) {                          /* plain level panning, no HRTF, no ITD */
            float p0 = g0 * sqrtf(clampf(0.5f * (1.0f - sign * v->pan), 0.0f, 1.0f)) * STEREO_TRIM;
            float p1 = g1 * sqrtf(clampf(0.5f * (1.0f - sign * pan1), 0.0f, 1.0f)) * STEREO_TRIM;
            for (int i = 0; i < N; i++) m->bus_dry[ear][i] += (p0 + (p1 - p0) * inv * (float)(i + 1)) * x[i];
        } else {
            for (int r = 0; r < rank; r++) {
                float c0 = g0 * v->u[ear][r], cd = (g1 * u1[ear][r] - c0) * inv;
                float *restrict bus = w->engine.bus[ear][r];
                for (int i = 0; i < N; i++) bus[i] += (c0 + cd * (float)(i + 1)) * x[i];
            }
        }
    }
}

static void voice_update(SaWorld *w, SwSource *s, int slot, const Arrival *a, Mix *m,
                         float alpha, const float R[3][3]) {
    SwVoice *v = &s->v[slot];
    float gain = a ? a->gain * s->gain : 0.0f;
    if (!v->on && gain < 1e-5f) return;

    float d1 = v->delay, h1 = v->itd_half, lp_a = v->lp_a, pan1 = v->pan;
    float u1[2][SA_RANK];
    memcpy(u1, v->u, sizeof(u1));
    if (a) {
        float dl = len3(a->dir[0], a->dir[1], a->dir[2]);
        float wd[3] = {1.0f, 0.0f, 0.0f}, h[3];
        if (dl > 1e-5f) { wd[0] = a->dir[0] / dl; wd[1] = a->dir[1] / dl; wd[2] = a->dir[2] / dl; }
        sa_world_to_head(R, wd, h);
        int dir = sa_nearest_dir(h);
        memcpy(u1, w->U[dir], sizeof(u1));
        d1 = clampf(a->dist / SA_SPEED_OF_SOUND * (float)HRTF_FS, 0.0f, (float)(SW_LINE - 512));
        h1 = clampf(0.5f * sa_woodworth_itd(h[1], w->radius) * (float)HRTF_FS, -62.0f, 62.0f);
        lp_a = lowpass_coef(a->cutoff);
        pan1 = h[1];                              /* head frame: + is left */
    }
    float g1 = v->on ? v->gain + alpha * (gain - v->gain) : alpha * gain;
    int rank = slot >= SW_V_ECHO ? SA_BG_RANK : SA_RANK;

    if (!v->on) {                                 /* fade in at the destination */
        memcpy(v->u, u1, sizeof(u1));
        v->pan = pan1; v->lp[0] = v->lp[1] = 0.0f;
        voice_run(w, s, v, m, rank, d1, d1, 0.0f, g1, h1, h1, (const float (*)[SA_RANK])u1, pan1, lp_a);
    } else if (fabsf(d1 - v->delay) > JUMP) {     /* path jumped: cross-fade */
        float keep[2] = {v->lp[0], v->lp[1]};
        voice_run(w, s, v, m, rank, v->delay, v->delay, v->gain, 0.0f, v->itd_half, v->itd_half,
                  (const float (*)[SA_RANK])v->u, v->pan, v->lp_a);
        v->lp[0] = keep[0]; v->lp[1] = keep[1];
        voice_run(w, s, v, m, rank, d1, d1, 0.0f, g1, h1, h1, (const float (*)[SA_RANK])u1, pan1, lp_a);
    } else {
        voice_run(w, s, v, m, rank, v->delay, d1, v->gain, g1, v->itd_half, h1,
                  (const float (*)[SA_RANK])u1, pan1, lp_a);
    }
    memcpy(v->u, u1, sizeof(u1));
    v->delay = d1; v->itd_half = h1; v->lp_a = lp_a; v->pan = pan1; v->gain = g1;
    v->on = (a != NULL) || g1 > 1e-5f;
}

/* ------------------------------------------------------------ geometry */
static void add_path(SaWorld *w, int src, int kind, float level, int n, const float pts[][2]) {
    if (w->n_paths >= SW_MAX_PATHS) return;
    float *p = w->paths + SW_PATH_STRIDE * w->n_paths++;
    p[0] = (float)src; p[1] = (float)kind; p[2] = level; p[3] = (float)n;
    for (int i = 0; i < 5; i++) {
        p[4 + 2 * i] = i < n ? pts[i][0] : 0.0f;
        p[5 + 2 * i] = i < n ? pts[i][1] : 0.0f;
    }
}

static Arrival arrival(float dist, float dx, float dy, float dz, float gain, float cutoff) {
    Arrival a = {dist, {dx, dy, dz}, 0.0f, 0.0f};
    a.gain = gain / (dist > 0.8f ? dist : 0.8f);
    a.cutoff = cutoff / (1.0f + dist / 30.0f);    /* air absorption */
    return a;
}

/* Shortest door chain from room `from` to room `to` that starts through door `first`. */
static int door_chain(int from, int to, int first, int chain[3]) {
    const SwDoor *d = &SW_DOOR[first];
    if (d->a != from && d->b != from) return 0;
    int room = d->a == from ? d->b : d->a, n = 1, prev = first;
    chain[0] = first;
    while (room != to && n < 3) {
        int next = -1;
        for (int k = 0; k < SW_DOORS; k++)
            if (k != prev && (SW_DOOR[k].a == room || SW_DOOR[k].b == room)) next = k;
        if (next < 0) return 0;
        const SwDoor *e = &SW_DOOR[next];
        room = e->a == room ? e->b : e->a;
        if (room == from) return 0;
        chain[n++] = prev = next;
    }
    return room == to ? n : 0;
}

/* Pull a string from L through the doorways to S. Returns total bend angle in radians. */
static float pull_string(float pts[5][2], int n, const int chain[3]) {
    for (int i = 0; i < n; i++) { pts[i + 1][0] = SW_DOOR[chain[i]].x; pts[i + 1][1] = SW_DOOR[chain[i]].y; }
    for (int it = 0; it < 8; it++)
        for (int i = 1; i <= n; i++) {
            const SwDoor *d = &SW_DOOR[chain[i - 1]];
            int along = d->vertical ? 1 : 0, across = d->vertical ? 0 : 1;
            float wall = d->vertical ? d->x : d->y, mid = d->vertical ? d->y : d->x;
            float den = pts[i + 1][across] - pts[i - 1][across];
            if (fabsf(den) < 1e-4f) continue;
            float t = clampf((wall - pts[i - 1][across]) / den, 0.0f, 1.0f);
            float at = pts[i - 1][along] + t * (pts[i + 1][along] - pts[i - 1][along]);
            pts[i][along] = clampf(at, mid - SW_DOOR_HALF + 0.1f, mid + SW_DOOR_HALF - 0.1f);
        }
    float bend = 0.0f;
    for (int i = 1; i <= n; i++) {
        float ax = pts[i][0] - pts[i - 1][0], ay = pts[i][1] - pts[i - 1][1];
        float bx = pts[i + 1][0] - pts[i][0], by = pts[i + 1][1] - pts[i][1];
        float m = len2(ax, ay) * len2(bx, by);
        if (m > 1e-6f) {
            float c = clampf((ax * bx + ay * by) / m, -1.0f, 1.0f);
            bend += 1.5707963f - asinf(c);   /* acos */
        }
    }
    return bend;
}

/* How much of a wall is left at a reflection point: 0 in a doorway, 1 away from it. */
static float solid(int room, int vertical, float wall, float along, float z) {
    float keep = 1.0f;
    for (int k = 0; k < SW_DOORS; k++) {
        const SwDoor *d = &SW_DOOR[k];
        if ((d->a != room && d->b != room) || d->vertical != vertical) continue;
        if (fabsf((vertical ? d->x : d->y) - wall) > 0.01f || z > SW_DOOR_HEIGHT) continue;
        float off = fabsf(along - (vertical ? d->y : d->x)) - SW_DOOR_HALF;
        keep *= clampf(off / 0.25f + 0.5f, 0.0f, 1.0f);
    }
    return keep;
}

static void source_geometry(SaWorld *w, int si, Mix *m, float alpha, const float R[3][3],
                            float *rev) {
    SwSource *s = &w->src[si];
    const float *L = w->pos, *S = s->pos;
    int lr = sw_room_of(L[0], L[1]), sr = sw_room_of(S[0], S[1]);
    Arrival a[SW_V_COUNT];
    int have[SW_V_COUNT] = {0};
    float pts[5][2] = {{L[0], L[1]}};
    float dx = S[0] - L[0], dy = S[1] - L[1], dz = S[2] - L[2];
    float send = 0.0f;

    if (lr == sr) {
        const SwRoom *rm = &SW_ROOM[lr];
        float dist = len3(dx, dy, dz);
        a[SW_V_DIRECT] = arrival(dist, dx, dy, dz, 1.0f, 20000.0f);
        have[SW_V_DIRECT] = 1;
        pts[1][0] = S[0]; pts[1][1] = S[1];
        add_path(w, si, 0, a[SW_V_DIRECT].gain, 2, (const float (*)[2])pts);
        send = 1.0f;

        if (w->echoes) {
            float refl = sqrtf(1.0f - rm->absorb), cut = 1500.0f + 15000.0f * (1.0f - rm->absorb);
            const float wx[2] = {rm->x0, rm->x1}, wy[2] = {rm->y0, rm->y1};
            /* axis choice per reflection: -1 none, 0 low wall, 1 high wall */
            static const int IMG[10][3] = {
                {0,-1,-1}, {1,-1,-1}, {-1,0,-1}, {-1,1,-1}, {-1,-1,1},
                {0,0,-1}, {0,1,-1}, {1,0,-1}, {1,1,-1}, {-1,-1,0},
            };
            for (int k = 0; k < 10; k++) {
                float img[3] = {S[0], S[1], S[2]}, g = 1.0f;
                if (IMG[k][0] >= 0) img[0] = 2.0f * wx[IMG[k][0]] - S[0];
                if (IMG[k][1] >= 0) img[1] = 2.0f * wy[IMG[k][1]] - S[1];
                if (IMG[k][2] >= 0) img[2] = 2.0f * (IMG[k][2] ? rm->height : 0.0f) - S[2];
                float ex = img[0] - L[0], ey = img[1] - L[1], ez = img[2] - L[2];
                float hit[2] = {S[0], S[1]};
                for (int ax = 0; ax < 2; ax++) {
                    int side = IMG[k][ax];
                    if (side < 0) continue;
                    float wall = ax ? wy[side] : wx[side], den = ax ? ey : ex;
                    float t = fabsf(den) > 1e-5f ? clampf((wall - L[ax]) / den, 0.0f, 1.0f) : 0.0f;
                    float along = ax ? L[0] + t * ex : L[1] + t * ey;
                    g *= refl * solid(lr, ax == 0, wall, along, L[2] + t * ez);
                    hit[ax] = wall; hit[1 - ax] = along;
                }
                if (IMG[k][2] >= 0) g *= refl;
                int slot = SW_V_ECHO + k;
                a[slot] = arrival(len3(ex, ey, ez), ex, ey, ez, g * ECHO_LEVEL, cut);
                have[slot] = 1;
                if (k < 4 && g > 0.01f) {
                    float p3[5][2] = {{L[0], L[1]}, {hit[0], hit[1]}, {S[0], S[1]}};
                    add_path(w, si, 2, a[slot].gain, 3, (const float (*)[2])p3);
                }
            }
        }
    } else {
        for (int k = 0, used = 0; k < SW_DOORS && used < 2; k++) {
            int chain[3];
            if (SW_DOOR[k].a != lr && SW_DOOR[k].b != lr) continue;
            int slot = SW_V_ROUTE + used++;
            int n = door_chain(lr, sr, k, chain);
            if (!n) continue;
            float p[5][2] = {{L[0], L[1]}};
            p[n + 1][0] = S[0]; p[n + 1][1] = S[1];
            float bend = pull_string(p, n, chain);
            p[n + 1][0] = S[0]; p[n + 1][1] = S[1];
            float run = 0.0f;
            for (int i = 0; i <= n; i++) run += len2(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]);
            float dist = len2(run, dz);
            float ux = p[1][0] - L[0], uy = p[1][1] - L[1];
            float ul = len2(ux, uy);
            if (ul < 0.05f) { ux = p[2][0] - L[0]; uy = p[2][1] - L[1]; ul = len2(ux, uy) + 1e-6f; }
            /* knife edge: -6 dB at grazing, doubled so that a straight path is unchanged */
            float g = 2.0f * sa_knife_edge_gain(0.6f * bend);
            a[slot] = arrival(dist, ux / ul * run, uy / ul * run, dz, g, 20000.0f * expf(-2.2f * bend));
            have[slot] = 1;
            add_path(w, si, 1, a[slot].gain, n + 2, (const float (*)[2])p);
            send += 0.45f * g / (float)n;
        }
        int walls = (lr + sr) % 2 ? 1 : 2;
        float dist = len3(dx, dy, dz);
        a[SW_V_WALL] = arrival(dist, dx, dy, dz, walls == 1 ? 0.18f : 0.04f, walls == 1 ? 450.0f : 250.0f);
        have[SW_V_WALL] = 1;
    }

    for (int k = 0; k < SW_V_COUNT; k++)
        voice_update(w, s, k, have[k] ? &a[k] : NULL, m, alpha, R);

    float s0 = s->send, s1 = s0 + alpha * (send * s->gain * REVERB_SEND * w->reverb - s0);
    for (int i = 0; i < m->n; i++)
        rev[i] += (s0 + (s1 - s0) * (float)(i + 1) / (float)m->n) * s->line[(w->w + i) & (SW_LINE - 1)];
    s->send = s1;
}

int sw_render(SaWorld *w, const float *const in[SW_SOURCES], float *out_L, float *out_R, int n) {
    if (!w || !out_L || !out_R || n <= 0 || n > SA_MAX_BLOCK) return -1;
    const float alpha = 1.0f - expf(-(float)n / (0.012f * HRTF_FS));
    const float glide = w->primed ? 1.0f - expf(-(float)n / (0.030f * HRTF_FS)) : 1.0f;
    float R[3][3], rev[SA_MAX_BLOCK];
    Mix m;
    m.n = n;
    memset(m.bus_dry, 0, sizeof(m.bus_dry));
    memset(rev, 0, sizeof(rev));
    for (int ear = 0; ear < 2; ear++)
        for (int r = 0; r < SA_RANK; r++) memset(w->engine.bus[ear][r], 0, (size_t)n * sizeof(float));

    for (int k = 0; k < 3; k++) w->pos[k] += glide * (w->tgt[k] - w->pos[k]);
    w->primed = 1;
    sa_head_rotation(R, w->yaw, w->pitch, 0.0f);

    /* Sabine reverberation time of the room the listener is standing in. */
    {
        const SwRoom *rm = &SW_ROOM[sw_room_of(w->pos[0], w->pos[1])];
        float lx = rm->x1 - rm->x0, ly = rm->y1 - rm->y0;
        float area = 2.0f * (lx * ly + (lx + ly) * rm->height);
        float rt = clampf(0.161f * lx * ly * rm->height / (area * rm->absorb + 2.0f * 2.64f), 0.12f, 2.5f);
        if (fabsf(rt - w->rt60) > 0.005f) {
            w->rt60 = w->rt60 > 0.0f ? w->rt60 + glide * (rt - w->rt60) : rt;
            sa_fdn_set_rt60(&w->engine.fdn, w->rt60);
        }
    }

    w->n_paths = 0;
    for (int i = 0; i < SW_SOURCES; i++) {
        SwSource *s = &w->src[i];
        if (!s->on) continue;
        for (int k = 0; k < n; k++) s->line[(w->w + k) & (SW_LINE - 1)] = in && in[i] ? in[i][k] : 0.0f;
        float g = s->primed ? glide : 1.0f;
        for (int k = 0; k < 3; k++) s->pos[k] += g * (s->tgt[k] - s->pos[k]);
        s->primed = 1;
        source_geometry(w, i, &m, alpha, (const float (*)[3])R, rev);
    }
    w->w = (w->w + n) & (SW_LINE - 1);

    sa_output_stage(&w->engine, out_L, out_R, rev, rev, m.bus_dry[0], m.bus_dry[1], n, alpha);
    return 0;
}

void sw_tune_preview(SaWorld *w, int step, float choice) {
    memcpy(w->z_try, w->z_fast, sizeof(w->z_try));
    if (choice != 0.0f) sa_ttt_apply_click(w->z_try, step, choice);
    sa_ttt_rebuild_user_table(w->z_try, w->U);
}
void sw_tune_commit(SaWorld *w) { memcpy(w->z_fast, w->z_try, sizeof(w->z_fast)); }
void sw_tune_reset(SaWorld *w) {
    memset(w->z_fast, 0, sizeof(w->z_fast));
    memset(w->z_try, 0, sizeof(w->z_try));
    memcpy(w->U, U_base, sizeof(w->U));
}
