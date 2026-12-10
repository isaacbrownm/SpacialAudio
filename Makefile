CC ?= gcc
EMCC ?= emcc
CFLAGS ?= -std=c11 -O3 -march=native -ffast-math -Wall -Wextra -Wno-missing-braces
SRC = src/hrtf_tables.c src/sa_calib.c src/sa_dir.c src/sa_render.c src/sa_room.c src/sa_wasm.c src/sa_world.c

all: libspatial3d.a

libspatial3d.a: $(SRC) src/sa_engine.h src/hrtf_tables.h
	$(CC) $(CFLAGS) -c $(SRC) && ar rcs $@ hrtf_tables.o sa_*.o && rm -f hrtf_tables.o sa_*.o

test:
	$(CC) -std=c11 -O2 -Isrc tests/test_core.c $(SRC) -lm -o test_core && ./test_core
	$(CC) -std=c11 -O2 -Isrc tests/test_world.c $(SRC) -lm -o test_world && ./test_world

# Single-file JS+WASM bundle ready to drop into an HTML <script> or AudioWorklet
wasm:
	$(EMCC) -std=c11 -O3 -msimd128 -ffast-math -Isrc $(SRC) \
		-sSINGLE_FILE=1 \
		-sMODULARIZE=1 \
		-sEXPORT_NAME=Spatial3D \
		-sALLOW_MEMORY_GROWTH=1 \
		-sENVIRONMENT=web,worker \
		-sEXPORTED_FUNCTIONS='["_malloc","_free"]' \
		-sEXPORTED_RUNTIME_METHODS='["HEAPF32"]' \
		-o spatial3d.js

# Self-contained web app (needs clang and lld only, no Emscripten)
web:
	python3 tools/build_web.py

clean:
	rm -f *.a *.o test_core test_world spatial3d.js

.PHONY: all test wasm web clean
