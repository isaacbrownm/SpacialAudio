# spatial3d_core

Stripped-down C11 binaural spatial audio engine (48 kHz) with the rainstorm demo removed and a minimal C/WASM API (`src/sa_wasm.c`) ready to compile with Emscripten (`emcc`) into a single self-contained JS+WASM file for HTML / `AudioWorklet`.

## Spatial House (web app)
`web/Spatial.html` is a single offline file that runs this C engine as WebAssembly: four rooms with
different acoustics, wall and floor echoes from their true directions, sound bending through
doorways, distance delay and Doppler, a localisation game (3D vs stereo) and a 5-step ear tuner.
Edit `web/app.html`, then `make web` (needs `clang` and `lld`; no Emscripten).

Limits: first-order and corner reflections only, one fixed floor plan, and head tracking has
not been tried on a physical phone.

## Files
- `src/sa_world.c` / `sa_world.h` — rooms, doorways, reflections, distance, paths
- `wasm/` — freestanding WebAssembly exports; `tools/build_web.py` — builds the app
- `tests/test_world.c` — delay, Doppler, doorway, click and stereo-level checks
- `src/sa_engine.h` — core types and public C API
- `src/sa_render.c` — ITD fractional delay, modal projection, 24-bus 128-tap FIR render, seqlock
- `src/sa_room.c` — 3-slot early reflections, 8-line Householder FDN reverb, biquad HpTF EQ, peak limiter, knife-edge diffraction
- `src/sa_calib.c` — head rotation, Woodworth ITD, head-radius solver, 5-click table personalization
- `src/sa_dir.c` — cube-map direction lookup (`sa_dir_lut_init`, `sa_nearest_dir`, `sa_params_for_direction`)
- `src/sa_wasm.c` — minimal handle-based C/WASM wrapper (`EMSCRIPTEN_KEEPALIVE`)
- `src/hrtf_tables.h` — synthetic 48 kHz HRTF tables (`N_DIR=512`, `HRTF_RANK=12`, `HRTF_TAPS=128`)

## Build & Test
```sh
make            # builds libspatial3d.a
make test       # runs core + WASM-wrapper unit tests natively
make wasm       # builds single-file spatial3d.js via emcc (SIMD128)
```

## Minimal HTML / AudioWorklet Usage
Drop the generated `spatial3d.js` into a `<script src="spatial3d.js"></script>` (or inline it / load it in an `AudioWorklet`):

```js
const Module = await Spatial3D();
const ctx = Module._sa_wasm_create(16); // up to 16 simultaneous sources

// Update listener head pose (yaw_left, pitch_up, roll_right_down, head_radius_m)
Module._sa_wasm_set_head_pose(ctx, 0.0, 0.0, 0.0, 0.0875);

// Position source 0 in world coordinates (x front, y left, z up)
Module._sa_wasm_set_source_world(ctx, 0, 0.0, 2.0, 0.0, 0.8, 1);

// Per 128-sample Web Audio block:
const inPtr  = Module._sa_wasm_get_input_ptr(ctx, 0) >> 2;
const outLPtr = Module._sa_wasm_get_out_l_ptr(ctx) >> 2;
const outRPtr = Module._sa_wasm_get_out_r_ptr(ctx) >> 2;

Module.HEAPF32.set(monoInput128, inPtr);
Module._sa_wasm_render(ctx, 1, 128);

leftOut.set(Module.HEAPF32.subarray(outLPtr, outLPtr + 128));
rightOut.set(Module.HEAPF32.subarray(outRPtr, outRPtr + 128));
```
