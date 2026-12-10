/* Walkable four-room house: image-source reflections, doorway diffraction, wall transmission,
 * distance delay (hence Doppler) and air absorption, rendered through the SaEngine modal buses.
 * Map frame: x = east, y = north, z = up. Yaw is counter-clockwise from +x (left positive).
 * Single threaded: call everything from the audio thread. */
#ifndef SA_WORLD_H
#define SA_WORLD_H

#include "sa_engine.h"

#define SW_SOURCES      6
#define SW_ROOMS        4
#define SW_DOORS        4
#define SW_LINE         16384            /* per-source delay line: 341 ms, about 117 m */
#define SW_VOICES       13               /* direct, 2 doorway routes, through-wall, 9.. echoes */
#define SW_V_DIRECT     0
#define SW_V_ROUTE      1                /* 1..2 */
#define SW_V_WALL       3
#define SW_V_ECHO       4                /* 4..12: 4 walls, ceiling, 4 corners */
#define SW_V_COUNT      (SW_V_ECHO + 10) /* ... plus the floor */
#define SW_PATH_STRIDE  14               /* src, kind, level, n, 5 x (x, y) */
#define SW_MAX_PATHS    (SW_SOURCES * SW_V_COUNT)
#define SW_EAR_HEIGHT   1.6f
#define SW_DOOR_HALF    0.6f
#define SW_DOOR_HEIGHT  2.2f

typedef struct { float x0, y0, x1, y1, height, absorb; } SwRoom;
typedef struct { int a, b, vertical; float x, y; } SwDoor;   /* vertical: wall of constant x */
extern const SwRoom SW_ROOM[SW_ROOMS];
extern const SwDoor SW_DOOR[SW_DOORS];

typedef struct {
    float delay, gain, lp_a, itd_half, pan;
    float u[2][SA_RANK];
    float lp[2];
    int   on;
} SwVoice;

typedef struct {
    float    line[SW_LINE];
    SwVoice  v[SW_V_COUNT];
    float    pos[3], tgt[3], gain, send;
    int      on, primed;
} SwSource;

typedef struct {
    SaEngine engine;
    SwSource src[SW_SOURCES];
    float    U[N_DIR][2][SA_RANK];
    float    z_fast[HRTF_LORA], z_try[HRTF_LORA];
    float    pos[3], tgt[3], yaw, pitch, radius;
    float    rt60, reverb;
    int      stereo, echoes, w, primed;
    float    paths[SW_MAX_PATHS * SW_PATH_STRIDE];
    int      n_paths;
} SaWorld;

void sw_init(SaWorld *w);
void sw_set_listener(SaWorld *w, float x, float y, float z, float yaw, float pitch);
void sw_set_source(SaWorld *w, int i, float x, float y, float z, float gain, int on);
/* Jump to the targets instead of gliding (teleport, new scene). */
void sw_snap(SaWorld *w);
/* in[i] holds n samples for source i (may be NULL for silence). Returns -1 on a bad n. */
int  sw_render(SaWorld *w, const float *const in[SW_SOURCES], float *out_L, float *out_R, int n);
int  sw_room_of(float x, float y);
/* Ear tuning: preview a candidate table, then keep or discard it. choice 0 = back to current. */
void sw_tune_preview(SaWorld *w, int step, float choice);
void sw_tune_commit(SaWorld *w);
void sw_tune_reset(SaWorld *w);
#endif
