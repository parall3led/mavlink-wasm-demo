// mavlink_wasm.cpp — Emscripten binding for the header-only parser.
//
// Deliberately C-flat API (no embind, no classes) so the JS side can call it
// via `Module.ccall()` without any wrapper codegen. One static Parser lives
// here; the JS main loop feeds one byte per call and drains payload on match.

#include "mavlink_v2.hpp"

#include <emscripten/emscripten.h>
#include <cstdint>

namespace mv = mavlink_v2;
static mv::Parser g_parser;

extern "C" {

EMSCRIPTEN_KEEPALIVE int      mv_feed(uint8_t b)     { return g_parser.feed(b) ? 1 : 0; }
EMSCRIPTEN_KEEPALIVE void     mv_reset()             { g_parser.reset(); }
EMSCRIPTEN_KEEPALIVE uint32_t mv_msgid()             { return g_parser.msgid(); }
EMSCRIPTEN_KEEPALIVE uint8_t  mv_sysid()             { return g_parser.sysid(); }
EMSCRIPTEN_KEEPALIVE uint8_t  mv_compid()            { return g_parser.compid(); }
EMSCRIPTEN_KEEPALIVE uint8_t  mv_seq()               { return g_parser.seq(); }
EMSCRIPTEN_KEEPALIVE uint8_t  mv_payload_len()       { return g_parser.payload_len; }
EMSCRIPTEN_KEEPALIVE uint8_t* mv_payload_ptr()       { return g_parser.payload; }

// Expose the CRC constants so a JS-side test harness can verify vectors
// against the same code that runs on the firmware.
EMSCRIPTEN_KEEPALIVE uint16_t mv_crc_bytes(const uint8_t* buf, uint32_t len) {
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < len; i++) crc = mv::crc_accumulate(buf[i], crc);
    return crc;
}

}  // extern "C"
