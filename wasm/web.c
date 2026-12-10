/* Exports for the web app: one world, static memory, no libc. */
#include "sa_world.h"
#define EXPORT(name) __attribute__((export_name(#name)))

static SaWorld W;
static float IN[SW_SOURCES][SA_MAX_BLOCK], OUT_L[SA_MAX_BLOCK], OUT_R[SA_MAX_BLOCK];

EXPORT(init)  void init(void) { sw_init(&W); }
EXPORT(input) float *input(int i) { return i >= 0 && i < SW_SOURCES ? IN[i] : 0; }
EXPORT(outl)  float *outl(void) { return OUT_L; }
EXPORT(outr)  float *outr(void) { return OUT_R; }
EXPORT(listener) void listener(float x, float y, float z, float yaw, float pitch) { sw_set_listener(&W, x, y, z, yaw, pitch); }
EXPORT(source) void source(int i, float x, float y, float z, float gain, int on) { sw_set_source(&W, i, x, y, z, gain, on); }
EXPORT(snap)  void snap(void) { sw_snap(&W); }
EXPORT(options) void options(int stereo, int echoes, float reverb, float master) {
    W.stereo = stereo; W.echoes = echoes; W.reverb = reverb;
    atomic_store_explicit(&W.engine.master_gain, master, memory_order_relaxed);
}
EXPORT(render) int render(int n) {
    const float *in[SW_SOURCES];
    for (int i = 0; i < SW_SOURCES; i++) in[i] = IN[i];
    return sw_render(&W, in, OUT_L, OUT_R, n);
}
EXPORT(paths)  float *paths(void) { return W.paths; }
EXPORT(npaths) int npaths(void) { return W.n_paths; }
EXPORT(rt60)   float rt60(void) { return W.rt60; }
EXPORT(rooms)  const float *rooms(void) { return &SW_ROOM[0].x0; }
EXPORT(doors)  const int *doors(void) { return &SW_DOOR[0].a; }
EXPORT(tune_preview) void tune_preview(int step, float choice) { sw_tune_preview(&W, step, choice); }
EXPORT(tune_commit)  void tune_commit(void) { sw_tune_commit(&W); }
EXPORT(tune_reset)   void tune_reset(void) { sw_tune_reset(&W); }
