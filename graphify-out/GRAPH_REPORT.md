# Graph Report - SpacialAudio  (2026-12-10)

## Corpus Check
- 12 files · ~121,690 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 4 file(s) not represented in the graph (top: (none) 4)

## Summary
- 142 nodes · 313 edges · 7 communities
- Extraction: 73% EXTRACTED · 27% INFERRED · 0% AMBIGUOUS · INFERRED: 86 edges (avg confidence: 0.85)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `a174df93`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- test_core.c
- sa_room.c
- update-graphify.yml
- sa_wasm.c
- sa_calib.c
- steps
- sa_nearest_dir

## God Nodes (most connected - your core abstractions)
1. `sa_render()` - 17 edges
2. `test_wasm_api()` - 17 edges
3. `main()` - 16 edges
4. `sa_nearest_dir()` - 12 edges
5. `sa_wasm_create()` - 10 edges
6. `sa_wasm_apply_click()` - 9 edges
7. `test_er_wiring()` - 9 edges
8. `sa_params_for_direction()` - 8 edges
9. `sa_wasm_set_source_world()` - 8 edges
10. `sa_source_init()` - 7 edges

## Surprising Connections (you probably didn't know these)
- `Files` --references--> `sa_params_for_direction()`  [INFERRED]
  README.md → src/sa_dir.c
- `Files` --references--> `sa_dir_lut_init()`  [INFERRED]
  README.md → src/sa_dir.c
- `Files` --references--> `sa_nearest_dir()`  [INFERRED]
  README.md → src/sa_dir.c
- `test_head_radius()` --calls--> `sa_pinv_3xT()`  [INFERRED]
  tests/test_core.c → src/sa_calib.c
- `main()` --calls--> `sa_dir_lut_init()`  [INFERRED]
  tests/test_core.c → src/sa_dir.c

## Import Cycles
- None detected.

## Communities (7 total, 0 thin omitted)

### Community 0 - "test_core.c"
Cohesion: 0.14
Nodes (19): clampf(), mix_ramp(), read_delayed(), sa_engine_init(), sa_engine_set_er_coef(), sa_render(), sa_source_init(), sa_source_publish() (+11 more)

### Community 1 - "sa_room.c"
Cohesion: 0.13
Nodes (13): biquad_tick(), is_finite_f32(), sa_biquad_identity(), sa_biquad_peaking(), sa_fdn_init(), sa_fdn_set_rt60(), sa_fdn_tick(), sa_knife_edge_gain() (+5 more)

### Community 2 - "update-graphify.yml"
Cohesion: 0.09
Nodes (21): concurrency, cancel-in-progress, group, jobs, update, name, on, push (+13 more)

### Community 3 - "sa_wasm.c"
Cohesion: 0.32
Nodes (16): refresh_active_sources(), sa_wasm_apply_click(), sa_wasm_destroy(), sa_wasm_get_input_ptr(), sa_wasm_get_max_block(), sa_wasm_get_out_l_ptr(), sa_wasm_get_out_r_ptr(), sa_wasm_get_sample_rate() (+8 more)

### Community 4 - "sa_calib.c"
Cohesion: 0.19
Nodes (15): invert_woodworth(), sa_calibrate_head_radius(), sa_head_rotation(), sa_pinv_3xT(), sa_ttt_apply_click(), sa_ttt_rebuild_user_table(), sa_woodworth_itd(), sa_world_to_head() (+7 more)

### Community 5 - "steps"
Cohesion: 0.13
Nodes (14): runs-on, steps, jobs, build, name, on, push, workflow_dispatch (+6 more)

### Community 6 - "sa_nearest_dir"
Cohesion: 0.21
Nodes (11): Build & Test, Files, Minimal HTML / AudioWorklet Usage, spatial3d_core, brute_nearest(), is_finite_f32(), lut_cell(), sa_dir_lut_init() (+3 more)

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `sa_render()` connect `test_core.c` to `sa_room.c`, `sa_wasm.c`, `sa_calib.c`?**
  _High betweenness centrality (0.063) - this node is a cross-community bridge._
- **Are the 10 inferred relationships involving `sa_render()` (e.g. with `biquad_tick()` and `sa_er_tick()`) actually correct?**
  _`sa_render()` has 10 INFERRED edges - model-reasoned connections that need verification._
- **Should `test_core.c` be split into smaller, more focused modules?**
  _Cohesion score 0.14482758620689656 - nodes in this community are weakly interconnected._
- **Why does `test_wasm_api()` connect `sa_wasm.c` to `test_core.c`, `sa_nearest_dir`?**
  _High betweenness centrality (0.047) - this node is a cross-community bridge._
- **Are the 15 inferred relationships involving `test_wasm_api()` (e.g. with `sa_wasm_apply_click()` and `sa_wasm_create()`) actually correct?**
  _`test_wasm_api()` has 15 INFERRED edges - model-reasoned connections that need verification._
- **Should `sa_room.c` be split into smaller, more focused modules?**
  _Cohesion score 0.12615384615384614 - nodes in this community are weakly interconnected._
- **Why does `main()` connect `test_core.c` to `sa_room.c`, `sa_wasm.c`, `sa_calib.c`, `sa_nearest_dir`?**
  _High betweenness centrality (0.044) - this node is a cross-community bridge._