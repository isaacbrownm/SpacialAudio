/* Zero-camera binaural spatial audio engine. C11 (needs <stdatomic.h>).
 * Frame: x = front, y = left, z = up. Positive ITD = source on the left (left ear leads).
 * Threads: ONE control (UI) thread publishes parameters, ONE audio thread renders. */
#ifndef SA_ENGINE_H
#define SA_ENGINE_H

#include <stdatomic.h>
#include "hrtf_tables.h"

#define SA_RANK          HRTF_RANK
#define SA_BG_RANK       4
#define SA_TAPS          HRTF_TAPS
#define SA_MAX_BLOCK     256
#define SA_HIST          128          /* ITD delay-line history (samples) */
#define SA_BASE_DELAY    64
#define SA_MAX_HALF_ITD  62.0f
#define SA_ER_SLOTS      3
#define SA_ER_SIZE       4096
#define SA_ER_MASK       (SA_ER_SIZE - 1)
#define SA_FDN_LINES     8
#define SA_FDN_MAX       2400
#define SA_SPEED_OF_SOUND 343.0f
#define SA_CAL_MAX_T     10

/* ------------------------------------------------------------ sources */
typedef struct {                       /* all floats: copied word by word */
    float u[2][SA_RANK];               /* [ear][mode] gains                */
    float itd_sec;
    float er_send[SA_ER_SLOTS][2];     /* early-reflection sends [slot][ear] */
    float is_foreground;               /* nonzero: rank 12, else rank 4    */
} SourceParams;

#define SA_PARAM_WORDS ((int)(sizeof(SourceParams) / sizeof(float)))

typedef struct {
    /* control thread -> audio thread (seqlock) */
    atomic_uint   seq;
    _Atomic float box[sizeof(SourceParams) / sizeof(float)];
    /* audio-thread private state */
    unsigned      seen;
    SourceParams  tgt;
    float         u[2][SA_RANK];
    float         send[SA_ER_SLOTS][2];
    float         half_itd;            /* samples */
    int           rank;                /* modes currently sounding */
    int           primed;
    float         hist[SA_HIST];
} SpatialSource;

void sa_source_init(SpatialSource *s);
void sa_source_publish(SpatialSource *s, const SourceParams *p);   /* control thread */

/* ------------------------------------------------------------ room */
typedef struct { float b0, b1, b2, a1, a2, z1, z2; } Biquad;

static inline float biquad_tick(Biquad *q, float x) {
    float y = q->b0 * x + q->z1;
    float z1 = q->b1 * x - q->a1 * y + q->z2;
    float z2 = q->b2 * x - q->a2 * y;
    /* Flush subnormals on platforms without hardware FTZ (e.g. WASM, ARM) */
    q->z1 = (z1 > -1e-18f && z1 < 1e-18f) ? 0.0f : z1;
    q->z2 = (z2 > -1e-18f && z2 < 1e-18f) ? 0.0f : z2;
    return y;
}
void sa_biquad_identity(Biquad *q);
void sa_biquad_peaking(Biquad *q, float fs, float f0, float quality, float gain_db);

typedef struct {
    float  buf[SA_FDN_LINES][SA_FDN_MAX];
    int    idx[SA_FDN_LINES];
    Biquad air[SA_FDN_LINES];
    _Atomic float g[SA_FDN_LINES];
} Fdn8;

void sa_fdn_init(Fdn8 *f, float rt60_sec);
void sa_fdn_set_rt60(Fdn8 *f, float rt60_sec);
void sa_fdn_tick(Fdn8 *f, const float wall_in[SA_FDN_LINES], float *rev_L, float *rev_R);

typedef struct {
    float ring_L[SA_ER_SLOTS][SA_ER_SIZE];
    float ring_R[SA_ER_SLOTS][SA_ER_SIZE];
    int   w_idx;
} EarlyReflectionBus;

extern const int SA_ER_DELAY_SAMP[SA_ER_SLOTS];
void sa_er_tick(EarlyReflectionBus *er, const float in_L[SA_ER_SLOTS], const float in_R[SA_ER_SLOTS],
                float *out_L, float *out_R);

typedef struct { float gain, threshold, release; } Limiter;
void sa_limiter_process(Limiter *l, float *L, float *R, int n);

/* Knife-edge shadow gain for x = Fresnel parameter >= 0 (0.5 at grazing, -> 0 deep in shadow).
 * Rational fit, max error 0.06 dB on 0 <= x <= 5. Negative x (clear side) ramps to 1. */
float sa_knife_edge_gain(float x);

/* ------------------------------------------------------------ engine */
typedef struct {
    /* scratch + persistent audio state (kept here so the audio stack stays small) */
    float bus[2][SA_RANK][SA_MAX_BLOCK];
    float fir[2][SA_RANK][SA_TAPS - 1 + SA_MAX_BLOCK];
    float er_in[SA_ER_SLOTS][2][SA_MAX_BLOCK];
    EarlyReflectionBus er;
    Fdn8    fdn;
    Biquad  hptf[2];                       /* set before audio starts */
    Limiter limiter;
    /* controls (safe to change while running) */
    _Atomic float wet_mix, master_gain;
    _Atomic float er_coef[2][SA_BG_RANK];  /* direction used to colour reflections */
    float smooth_samples;                  /* parameter glide time constant, 0 = one block */
    float cur_wet, cur_gain;               /* audio-thread smoothed wet_mix / master_gain */
} SaEngine;

void sa_engine_init(SaEngine *e);
void sa_engine_set_er_coef(SaEngine *e, const float front_u[2][SA_RANK]);
/* mono[i] points at block_len samples for source i. Returns 0, or -1 if block_len is invalid. */
int  sa_render(SaEngine *e, SpatialSource *srcs, int n_srcs, const float *const *mono,
               float *out_L, float *out_R, int block_len);
void sa_enable_flush_to_zero(void);        /* call once on the audio thread */
void sa_output_stage(SaEngine *e, float *out_L, float *out_R,
                     const float *rev_in_L, const float *rev_in_R,
                     const float *dry_L, const float *dry_R, int block_len, float alpha);

/* ------------------------------------------------------------ 5-click calibration */
void sa_ttt_apply_click(float z_fast[HRTF_LORA], int click_idx, float choice_sign);
void sa_ttt_rebuild_user_table(const float z_fast[HRTF_LORA], float U_user[N_DIR][2][SA_RANK]);

/* ------------------------------------------------------------ head tracking */
/* R maps head frame -> world frame (columns are the head's front, left, up axes). */
void  sa_head_rotation(float R[3][3], float yaw_left, float pitch_up, float roll_right_down);
void  sa_world_to_head(const float R[3][3], const float w[3], float h[3]);
float sa_woodworth_itd(float lateral_component, float a_radius);
float sa_world_to_head_itd(const float R[3][3], const float w_dir[3], float a_radius);
/* M[t] = R(t) @ (0,1,0).  Returns -1 if T is out of range or the poses do not span 3-D
 * (you need BOTH yaw and roll). */
int   sa_pinv_3xT(const float M[][3], int T, float pinv[3][SA_CAL_MAX_T]);
/* Needs externally MEASURED ITDs (e.g. in-ear mics). Returns -1 if no radius in
 * [0.070, 0.105] m explains the data; dir_out (optional) gets the unit source direction. */
int   sa_calibrate_head_radius(const float pinv[3][SA_CAL_MAX_T], const float *tau_obs, int T,
                               float *radius_out, float dir_out[3]);

/* ------------------------------------------------------------ direction lookup */
void sa_dir_lut_init(void);                   /* call once before sa_nearest_dir */
int  sa_nearest_dir(const float head_dir[3]); /* head-relative unit vector -> table row */
/* Spatialise one direction (head frame). */
void sa_params_for_direction(SourceParams *p, const float head_dir[3], float gain, float a_radius,
                             const float U_user[N_DIR][2][SA_RANK], int foreground);

#endif
