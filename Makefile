# mavlink-wasm-demo build.
#
# `make` produces everything GitHub Pages serves:
#   mavlink_wasm.js / mavlink_wasm.wasm   — emscripten build of src/mavlink_wasm.cpp
#   stream_*.bin                          — synthetic MAVLink v2 streams
#
# Static assets (index.html / main.js / style.css) live at repo root already.

CXX      ?= c++
EMCC     ?= emcc
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic -Isrc
EMFLAGS  ?= -std=c++17 -O3 -Isrc \
            -sEXPORTED_FUNCTIONS=['_mv_feed','_mv_reset','_mv_msgid','_mv_sysid','_mv_compid','_mv_seq','_mv_payload_len','_mv_payload_ptr','_mv_crc_bytes'] \
            -sEXPORTED_RUNTIME_METHODS=['ccall','getValue','HEAPU8'] \
            -sMODULARIZE=1 \
            -sEXPORT_NAME=createMavlinkModule \
            -sALLOW_MEMORY_GROWTH=1 \
            -sENVIRONMENT=web,node \
            --no-entry

WASM_OUT := mavlink_wasm.js
STREAMS  := stream_figure8.bin stream_waypoints.bin stream_hover.bin
GEN_BIN  := build/gen_stream
TUM_BIN  := build/tum_to_mavlink

.PHONY: all clean wasm streams tools test
all: wasm streams tools

wasm: $(WASM_OUT)
streams: $(STREAMS)
tools: $(TUM_BIN)

$(WASM_OUT): src/mavlink_wasm.cpp src/mavlink_v2.hpp
	$(EMCC) $(EMFLAGS) src/mavlink_wasm.cpp -o $(WASM_OUT)

stream_%.bin: $(GEN_BIN)
	./$(GEN_BIN) --profile $* --out $@

$(GEN_BIN): src/gen_stream.cpp src/mavlink_v2.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ src/gen_stream.cpp

$(TUM_BIN): src/tum_to_mavlink.cpp src/mavlink_v2.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ src/tum_to_mavlink.cpp

test: all lab-test
	node --test tests/replay.mjs tests/evaluation.mjs
	node tests/smoke.mjs
	node tests/trajectory.mjs

clean:
	rm -rf build $(WASM_OUT) mavlink_wasm.wasm $(STREAMS)

.PHONY: docker-test docker-preview
docker-test:
	docker build --target checks -t mavlink-wasm:checks .
	docker run --rm --shm-size=1g mavlink-wasm:checks

docker-preview:
	docker build --target preview -t mavlink-wasm:preview .
	docker run --rm -p 127.0.0.1:8080:80 mavlink-wasm:preview

.PHONY: lab-test lab-offline
lab-offline:
	node tools/offline.mjs

lab-test: lab-offline $(TUM_BIN)
	$(CXX) $(CXXFLAGS) tests/csv_adapter.cpp -o build/csv_adapter
	node tests/adapter.mjs
	node --test tests/lab.mjs tests/odometry.mjs tests/metrics.mjs
