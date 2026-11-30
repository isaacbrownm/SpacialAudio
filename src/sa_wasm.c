/* Minimal C/WASM wrapper API for embedding spatial3d in HTML / AudioWorklet via emcc. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "sa_engine.h"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define SA_EXPORT EMSCRIPTEN_KEEPALIVE
#else
#define SA_EXPORT
#endif

typedef struct {
    SaEngine       engine;
    SpatialSource *srcs;
    float         *in_buf;      /* max_sources * SA_MAX_BLOCK */
    const float  **in_ptrs;     /* max_sources */
    float          out_L[SA_MAX_BLOCK];
    float          out_R[SA_MAX_BLOCK];
    float          R_head[3][3];
    float          a_radius;
    float          z_fast[HRTF_LORA];
    float          U_user[N_DIR][2][SA_RANK];
    int            max_sources;
    struct { float wx, wy, wz, gain; int fg, set; } *src_cfg;
} SaWasmCtx;

SA_EXPORT SaWasmCtx *sa_wasm_create(int max_sources) {
    if (max_sources <= 0) return NULL;
    SaWasmCtx *ctx = (SaWasmCtx *)calloc(1, sizeof(SaWasmCtx));
    if (!ctx) return NULL;
    ctx->srcs = (SpatialSource *)calloc((size_t)max_sources, sizeof(SpatialSource));
    ctx->in_buf = (float *)calloc((size_t)max_sources * SA_MAX_BLOCK, sizeof(float));
    ctx->in_ptrs = (const float **)calloc((size_t)max_sources, sizeof(const float *));
    ctx->src_cfg = calloc((size_t)max_sources, sizeof(*ctx->src_cfg));
    if (!ctx->srcs || !ctx->in_buf || !ctx->in_ptrs || !ctx->src_cfg) {
        free(ctx->srcs);
        free(ctx->in_buf);
        free(ctx->in_ptrs);
        free(ctx->src_cfg);
        free(ctx);
        return NULL;
    }
    ctx->max_sources = max_sources;
    ctx->a_radius = 0.0875f;
    sa_dir_lut_init();
    sa_engine_init(&ctx->engine);
    sa_enable_flush_to_zero();
    sa_head_rotation(ctx->R_head, 0.0f, 0.0f, 0.0f);
    memcpy(ctx->U_user, U_base, sizeof(ctx->U_user));
    for (int i = 0; i < max_sources; i++) {
        sa_source_init(&ctx->srcs[i]);
        ctx->in_ptrs[i] = ctx->in_buf + (size_t)i * SA_MAX_BLOCK;
    }
    const float front[3] = {1.0f, 0.0f, 0.0f};
    sa_engine_set_er_coef(&ctx->engine, (const float (*)[SA_RANK])ctx->U_user[sa_nearest_dir(front)]);
    return ctx;
}

SA_EXPORT void sa_wasm_destroy(SaWasmCtx *ctx) {
    if (!ctx) return;
    free(ctx->srcs);
    free(ctx->in_buf);
    free(ctx->in_ptrs);
    free(ctx->src_cfg);
    free(ctx);
}

SA_EXPORT float *sa_wasm_get_input_ptr(SaWasmCtx *ctx, int src_idx) {
    if (!ctx || src_idx < 0 || src_idx >= ctx->max_sources) return NULL;
    return ctx->in_buf + (size_t)src_idx * SA_MAX_BLOCK;
}

SA_EXPORT const float *sa_wasm_get_out_l_ptr(const SaWasmCtx *ctx) {
    return ctx ? ctx->out_L : NULL;
}

SA_EXPORT const float *sa_wasm_get_out_r_ptr(const SaWasmCtx *ctx) {
    return ctx ? ctx->out_R : NULL;
}

SA_EXPORT int sa_wasm_get_sample_rate(void) { return HRTF_FS; }
SA_EXPORT int sa_wasm_get_max_block(void)   { return SA_MAX_BLOCK; }

SA_EXPORT void sa_wasm_set_source_world(SaWasmCtx *ctx, int src_idx, float wx, float wy, float wz, float gain, int foreground);

static void refresh_active_sources(SaWasmCtx *ctx) {
    for (int i = 0; i < ctx->max_sources; i++) {
        if (ctx->src_cfg[i].set)
            sa_wasm_set_source_world(ctx, i, ctx->src_cfg[i].wx, ctx->src_cfg[i].wy,
                                     ctx->src_cfg[i].wz, ctx->src_cfg[i].gain, ctx->src_cfg[i].fg);
    }
}

SA_EXPORT void sa_wasm_set_head_pose(SaWasmCtx *ctx, float yaw_left, float pitch_up,
                                     float roll_right_down, float a_radius) {
    if (!ctx) return;
    sa_head_rotation(ctx->R_head, yaw_left, pitch_up, roll_right_down);
    if (a_radius > 0.0f) ctx->a_radius = a_radius;
    refresh_active_sources(ctx);
}

/* World direction (x front, y left, z up). Does not need to be pre-normalized. */
SA_EXPORT void sa_wasm_set_source_world(SaWasmCtx *ctx, int src_idx,
                                        float wx, float wy, float wz,
                                        float gain, int foreground) {
    if (!ctx || src_idx < 0 || src_idx >= ctx->max_sources) return;
    float len = sqrtf(wx * wx + wy * wy + wz * wz);
    float w[3] = {1.0f, 0.0f, 0.0f}, h[3];
    if (len > 1e-6f) {
        float inv = 1.0f / len;
        w[0] = wx * inv; w[1] = wy * inv; w[2] = wz * inv;
    }
    ctx->src_cfg[src_idx].wx = wx;
    ctx->src_cfg[src_idx].wy = wy;
    ctx->src_cfg[src_idx].wz = wz;
    ctx->src_cfg[src_idx].gain = gain;
    ctx->src_cfg[src_idx].fg = foreground;
    ctx->src_cfg[src_idx].set = 1;
    sa_world_to_head((const float (*)[3])ctx->R_head, w, h);
    SourceParams p;
    sa_params_for_direction(&p, h, gain, ctx->a_radius, (const float (*)[2][SA_RANK])ctx->U_user, foreground);
    sa_source_publish(&ctx->srcs[src_idx], &p);
}

SA_EXPORT void sa_wasm_set_room(SaWasmCtx *ctx, float wet_mix, float rt60_sec, float master_gain) {
    if (!ctx) return;
    atomic_store_explicit(&ctx->engine.wet_mix, wet_mix, memory_order_relaxed);
    atomic_store_explicit(&ctx->engine.master_gain, master_gain, memory_order_relaxed);
    sa_fdn_set_rt60(&ctx->engine.fdn, rt60_sec);
}

/* Configure headphone (HpTF) peaking EQ. ear: 0 = left, 1 = right, < 0 = both.
 * Call before starting audio or during silence to avoid coefficient-step clicks. */
SA_EXPORT void sa_wasm_set_hptf_eq(SaWasmCtx *ctx, int ear, float f0, float quality, float gain_db) {
    if (!ctx) return;
    if (ear == 0 || ear < 0) sa_biquad_peaking(&ctx->engine.hptf[0], (float)HRTF_FS, f0, quality, gain_db);
    if (ear == 1 || ear < 0) sa_biquad_peaking(&ctx->engine.hptf[1], (float)HRTF_FS, f0, quality, gain_db);
}

SA_EXPORT float sa_wasm_knife_edge_gain(float fresnel_x) {
    return sa_knife_edge_gain(fresnel_x);
}

SA_EXPORT void sa_wasm_apply_click(SaWasmCtx *ctx, int click_idx, float choice_sign) {
    if (!ctx) return;
    sa_ttt_apply_click(ctx->z_fast, click_idx, choice_sign);
    sa_ttt_rebuild_user_table(ctx->z_fast, ctx->U_user);
    const float front[3] = {1.0f, 0.0f, 0.0f};
    sa_engine_set_er_coef(&ctx->engine, (const float (*)[SA_RANK])ctx->U_user[sa_nearest_dir(front)]);
    refresh_active_sources(ctx);
}

SA_EXPORT void sa_wasm_reset_clicks(SaWasmCtx *ctx) {
    if (!ctx) return;
    memset(ctx->z_fast, 0, sizeof(ctx->z_fast));
    memcpy(ctx->U_user, U_base, sizeof(ctx->U_user));
    const float front[3] = {1.0f, 0.0f, 0.0f};
    sa_engine_set_er_coef(&ctx->engine, (const float (*)[SA_RANK])ctx->U_user[sa_nearest_dir(front)]);
    refresh_active_sources(ctx);
}

SA_EXPORT int sa_wasm_render(SaWasmCtx *ctx, int n_active_sources, int block_len) {
    if (!ctx) return -1;
    if (n_active_sources < 0) n_active_sources = 0;
    if (n_active_sources > ctx->max_sources) n_active_sources = ctx->max_sources;
    return sa_render(&ctx->engine, ctx->srcs, n_active_sources, ctx->in_ptrs,
                     ctx->out_L, ctx->out_R, block_len);
}
