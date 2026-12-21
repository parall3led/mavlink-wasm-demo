"""Regenerate the pymavlink golden fixtures for the ODOMETRY decoder tests.

Requires pymavlink (pip install pymavlink). The committed fixtures let the
tests run without it. pymavlink is an independent MAVLink implementation, so
these bytes check our CRC extra, field offsets and MAVLink 2 trailing-zero
truncation against a reference encoder.

    python3 tools/odometry_fixture.py
"""
import json
from importlib.metadata import version
import math
import struct
from pathlib import Path

from pymavlink.dialects.v20 import common as mavlink

out = Path(__file__).resolve().parent.parent / "tests" / "fixtures"
f32 = lambda v: struct.unpack("<f", struct.pack("<f", v))[0]
nan = float("nan")


def link(sysid, compid):
    mav = mavlink.MAVLink(None, srcSystem=sysid, srcComponent=compid)
    mav.robust_parsing = False
    return mav


def covariance(xx, xy, xz, yy, yz, zz):
    c = [0.0] * 21
    c[0], c[1], c[2], c[6], c[7], c[11] = xx, xy, xz, yy, yz, zz
    c[15] = c[18] = c[20] = 1e-4
    return c


def unknown():
    c = [0.0] * 21
    c[0] = nan
    return c


epoch = 1734770000123456  # microseconds, beyond float32 and uint32 range
rows = [
    # dt_us, xyz, q (w, x, y, z), covariance, reset, estimator, quality
    (0,      (0.0, 0.0, 0.0),     (1, 0, 0, 0),                 covariance(.01, 0, 0, .01, 0, .04), 0, 3, 100),
    (50000,  (0.5, 0.25, -0.125), (0.99875, 0, 0, 0.0499792),   covariance(.02, .001, 0, .03, 0, .05), 0, 3, 80),
    (100000, (1.0, 0.5, -0.25),   (0.995, 0, 0.0998, 0),        unknown(), 0, 0, 0),  # trailing zeros truncate
    (150000, (9.0, 9.0, 9.0),     (1, 0, 0, 0),                 unknown(), 0, 3, -1),  # failed, excluded
    (200000, (2.0, 1.0, -0.5),    (0.7071068, 0, 0, 0.7071068), covariance(.05, 0, .002, .05, 0, .09), 1, 3, 60),
    (250000, (2.5, 1.25, -0.625), (0.7071068, 0.7071068, 0, 0), covariance(.06, 0, 0, .06, 0, .1), 1, 3, 55),
]
mav = link(1, 197)
stream = bytearray(mav.heartbeat_encode(18, 8, 0, 0, 4).pack(mav))
expected = []
for dt, (x, y, z), q, cov, reset, estimator, quality in rows:
    msg = mav.odometry_encode(epoch + dt, 20, 12, x, y, z, list(q), 0, 0, 0, 0, 0, 0,
                              cov, unknown(), reset, estimator, quality)
    stream += msg.pack(mav)
    if quality == -1:
        continue
    qw, qx, qy, qz = (f32(v) for v in q)
    n = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    point = [(epoch + dt) / 1e6, f32(x), f32(y), f32(z), [qx / n, qy / n, qz / n, qw / n]]
    if not math.isnan(cov[0]):
        point.append([f32(cov[k]) for k in (0, 1, 2, 6, 7, 11)])
    expected.append(point)
# A frame with a corrupted payload byte must be dropped by the CRC check.
bad = bytearray(mav.odometry_encode(epoch + 300000, 20, 12, 7, 7, 7, [1, 0, 0, 0], 0, 0, 0, 0, 0, 0,
                                    unknown(), unknown(), 1, 3, 50).pack(mav))
bad[14] ^= 0x40
stream += bad
# LOCAL_POSITION_NED is ignored when ODOMETRY is present.
stream += mav.local_position_ned_encode(1000, 1, 2, 3, 0, 0, 0).pack(mav)
(out / "odometry_pymavlink.bin").write_bytes(stream)

# LOCAL_POSITION_NED with zero velocity: MAVLink 2 truncates the payload.
mav = link(1, 1)
local = bytearray()
local_expected = []
for i in range(4):
    msg = mav.local_position_ned_encode(1000 + 100 * i, 0.5 * i, -0.25 * i, 0.0, 0.0, 0.0, 0.0)
    packed = msg.pack(mav)
    assert packed[1] < 28, "expected a truncated payload"
    local += packed
    local_expected.append([(1000 + 100 * i) / 1000, f32(0.5 * i), f32(-0.25 * i), 0.0])
(out / "local_truncated_pymavlink.bin").write_bytes(local)

(out / "pymavlink_expected.json").write_text(json.dumps({
    "generator": "pymavlink " + version("pymavlink") + " (tools/odometry_fixture.py)",
    "odometry": {"points": expected, "resets": [(epoch + 200000) / 1e6], "failed": 1, "ignored": 1},
    "local": {"points": local_expected},
}, indent=1) + "\n")
print("wrote", len(stream), "and", len(local), "bytes")
