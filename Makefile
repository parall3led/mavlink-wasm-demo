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
ESKF_WASM := eskf_wasm.js
ESKF_EMFLAGS ?= -std=c++17 -O3 -Isrc \
            -sEXPORTED_FUNCTIONS=['_eskf_run','_eskf_free','_malloc','_free'] \
            -sEXPORTED_RUNTIME_METHODS=['HEAPF64','HEAP32'] \
            -sMODULARIZE=1 \
            -sEXPORT_NAME=createEskfModule \
            -sALLOW_MEMORY_GROWTH=1 \
            -sENVIRONMENT=web,node \
            --no-entry
STREAMS  := stream_figure8.bin stream_waypoints.bin stream_hover.bin
GEN_BIN  := build/gen_stream
TUM_BIN  := build/tum_to_mavlink
ESKF_BIN := build/eskf_sim
SYNTH_BIN := build/synth_d455

.PHONY: all clean wasm streams tools test
all: wasm streams tools

wasm: $(WASM_OUT) $(ESKF_WASM)
streams: $(STREAMS)
tools: $(TUM_BIN) $(ESKF_BIN) $(SYNTH_BIN)

$(WASM_OUT): src/mavlink_wasm.cpp src/mavlink_v2.hpp
	$(EMCC) $(EMFLAGS) src/mavlink_wasm.cpp -o $(WASM_OUT)

$(ESKF_WASM): src/eskf_wasm.cpp src/eskf_sim.hpp src/eskf.hpp
	$(EMCC) $(ESKF_EMFLAGS) src/eskf_wasm.cpp -o $(ESKF_WASM)

stream_%.bin: $(GEN_BIN)
	./$(GEN_BIN) --profile $* --out $@

$(GEN_BIN): src/gen_stream.cpp src/mavlink_v2.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ src/gen_stream.cpp

$(TUM_BIN): src/tum_to_mavlink.cpp src/mavlink_v2.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ src/tum_to_mavlink.cpp

$(ESKF_BIN): src/eskf_sim.cpp src/eskf_sim.hpp src/eskf.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ src/eskf_sim.cpp

# Synthetic D455 recordings (OVSS v1) with ground truth, for rehearsing bench runs.
$(SYNTH_BIN): src/synth_d455.cpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -O3 -o $@ src/synth_d455.cpp

build/eskf_test: tests/eskf_test.cpp src/eskf_sim.hpp src/eskf.hpp src/eskf_observability.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ tests/eskf_test.cpp

# Symbolic proofs of the formulas in the code (needs sympy).
.PHONY: proofs
proofs:
	python3 proofs/run.py

# Regenerate the committed filter example. `make examples-check` compares a
# fresh run byte for byte; libm differences across platforms can break that.
.PHONY: examples examples-check
examples: $(ESKF_BIN)
	./$(ESKF_BIN) examples/eskf_truth.tum examples/eskf_steady.txt
	./$(ESKF_BIN) --outage 17.5:22.5 examples/eskf_truth.tum examples/eskf_outage.txt
examples-check: $(ESKF_BIN)
	./$(ESKF_BIN) build/eskf_truth.tum build/eskf_steady.txt
	./$(ESKF_BIN) --outage 17.5:22.5 build/eskf_truth.tum build/eskf_outage.txt
	cmp build/eskf_truth.tum examples/eskf_truth.tum
	cmp build/eskf_steady.txt examples/eskf_steady.txt
	cmp build/eskf_outage.txt examples/eskf_outage.txt

test: all lab-test
	node --test tests/replay.mjs tests/evaluation.mjs
	node tests/smoke.mjs
	node tests/trajectory.mjs

clean:
	rm -rf build $(WASM_OUT) mavlink_wasm.wasm $(ESKF_WASM) eskf_wasm.wasm $(STREAMS)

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

lab-test: lab-offline $(TUM_BIN) $(SYNTH_BIN) build/eskf_test
	./build/eskf_test
	$(CXX) $(CXXFLAGS) tests/csv_adapter.cpp -o build/csv_adapter
	node tests/adapter.mjs
	node --test tests/lab.mjs tests/odometry.mjs tests/metrics.mjs tests/eskf_wasm.mjs tests/alignment.mjs \
	  tests/openvins.mjs tests/synth.mjs tests/bench.mjs tests/preflight.mjs
