#!/usr/bin/env python3
"""Compile the C engine to wasm32 with clang and embed it in a single offline HTML file."""
import base64, pathlib, subprocess, sys, tempfile

root = pathlib.Path(__file__).resolve().parent.parent
sources = ["wasm/web.c"] + [f"src/{n}.c" for n in
           ("hrtf_tables", "sa_calib", "sa_dir", "sa_render", "sa_room", "sa_world")]
with tempfile.TemporaryDirectory() as tmp:
    out = pathlib.Path(tmp) / "engine.wasm"
    subprocess.run(["clang", "--target=wasm32", "-O3", "-msimd128", "-mbulk-memory", "-ffast-math",
                    "-fno-math-errno", "-nostdlibinc", "-nostdlib", "-Iwasm/include", "-Isrc",
                    "-Wl,--no-entry", "-Wl,--allow-undefined", "-Wl,--strip-all",
                    "-Wl,-z,stack-size=262144", *sources, "-o", str(out)], cwd=root, check=True)
    blob = out.read_bytes()
html = (root / "web/app.html").read_text()
assert html.count("__WASM__") == 1
(root / "web/Spatial.html").write_text(html.replace("__WASM__", base64.b64encode(blob).decode()))
print(f"web/Spatial.html written ({len(blob)} bytes of wasm)", file=sys.stderr)
