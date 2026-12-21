"""Cut the OpenVINS result-stream golden fixture from a real replay output.

    python3 tools/openvins_fixture.py RUN.ovvr ZSTUDIO_SRC

RUN.ovvr is what ov_msckf_replay (zauberflote1/open_vins) wrote on stdout;
ZSTUDIO_SRC is that fork's zstudio/src, whose read_results() is the
independent reference parser (needs numpy). The fixture keeps the real state
and message records up to 40 states after initialization, the first track and
point records (the rest only make it large), and ends with an end record. The
expected values come from read_results() on the cut bytes.
"""
import json
import struct
import sys
from pathlib import Path

run, zstudio = Path(sys.argv[1]), Path(sys.argv[2])
sys.path.insert(0, str(zstudio))
from zstudio.stream import read_results  # noqa: E402

data = run.read_bytes()
assert data[:4] == b"OVVR" and struct.unpack_from("<I", data, 4)[0] == 1
out, at, states, after, kept = bytearray(data[:8]), 8, 0, None, {"T": 0, "P": 0}
while at < len(data):
    tag = chr(data[at])
    start = at
    at += 1
    if tag == "S":
        at += 8 * 23
        ncam = data[at]
        at += 1 + ncam * 8 * 8 + 8
        flags = data[at]
        at += 1 + 8
        states += 1
        if flags & 1 and after is None:
            after = states
    elif tag == "P":
        n = struct.unpack_from("<I", data, at + 8)[0]
        at += 12 + 13 * n
    elif tag == "T":
        n = struct.unpack_from("<I", data, at + 12)[0]
        at += 16 + 12 * n
    elif tag == "M":
        n = struct.unpack_from("<I", data, at + 1)[0]
        at += 5 + n
    elif tag == "E":
        break
    else:
        raise SystemExit(f"unknown tag {tag!r} at {start}")
    if tag in "SM" or kept[tag] == 0:
        out += data[start:at]
        if tag in kept:
            kept[tag] += 1
    if after is not None and states >= after + 40:
        break
out += b"E\x01"

fixtures = Path(__file__).resolve().parent.parent / "tests" / "fixtures"
(fixtures / "openvins_results.ovvr").write_bytes(bytes(out))
import io  # noqa: E402

records = list(read_results(io.BytesIO(bytes(out))))
expected = {"source": f"ov_msckf_replay stdout, cut by tools/openvins_fixture.py from {run.name}", "states": [], "messages": []}
for r in records:
    kind = type(r).__name__
    if kind == "VioState":
        expected["states"].append({
            "t": r.t, "q": list(map(float, r.q_GtoI)), "p": list(map(float, r.p_IinG)), "v": list(map(float, r.v_IinG)),
            "bg": list(map(float, r.bg)), "ba": list(map(float, r.ba)),
            "sigmaAttitude": list(map(float, r.sigma_ori)), "sigmaPosition": list(map(float, r.sigma_pos)),
            "calibration": [dict(zip(("q", "p", "td"), (list(map(float, v[0])), list(map(float, v[1])), float(v[2]))))
                            for v in (list(vars(c).values()) for c in r.calib)],
            "processing": r.proc_ms, "initialized": bool(r.initialized), "zupt": bool(r.zupt), "slam": r.n_slam, "msckf": r.n_msckf})
    elif kind == "VioMessage":
        expected["messages"].append({"level": r.level, "text": r.text})
    elif kind == "VioEnd":
        expected["ok"] = bool(r.ok)
(fixtures / "openvins_results.json").write_text(json.dumps(expected, separators=(",", ":")) + "\n")
print(len(out), "bytes,", len(expected["states"]), "states,", len(expected["messages"]), "messages")
