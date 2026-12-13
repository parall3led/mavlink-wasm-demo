# mavlink-wasm-demo build.
#
# `make` produces everything GitHub Pages serves:
#   mavlink_wasm.js / mavlink_wasm.wasm   — emscripten build of src/mavlink_wasm.cpp
#   stream.bin                            — synthetic MAVLink v2 byte stream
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

WASM_OUT   := mavlink_wasm.js
STREAM     := stream.bin
GEN_BIN    := build/gen_stream

.PHONY: all clean wasm stream
all: wasm stream

wasm: $(WASM_OUT)

$(WASM_OUT): src/mavlink_wasm.cpp src/mavlink_v2.hpp
	$(EMCC) $(EMFLAGS) src/mavlink_wasm.cpp -o $(WASM_OUT)

stream: $(STREAM)

$(STREAM): $(GEN_BIN)
	./$(GEN_BIN) $(STREAM)

$(GEN_BIN): src/gen_stream.cpp src/mavlink_v2.hpp
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ src/gen_stream.cpp

clean:
	rm -rf build $(WASM_OUT) mavlink_wasm.wasm $(STREAM)
