"""Observability of the error-state filter with position fixes, at rest.

Continuous error dynamics (Solà 2017, local angle error), at rest with
R = I, specific force a = (0, 0, g) and no rotation:
  dp' = dv,  dv' = -[a]x dtheta - dba,  dtheta' = -dbg,  dbg' = 0,  dba' = 0
and a position fix measures dp. The observability matrix stacks H A^k.
It has rank 11, and its null space is exactly heading, the gyro's z bias and
the two tilt/accelerometer-bias pairs that leave the specific force unchanged.
tests/eskf_test.cpp checks the same directions on the coded discrete F, and
that motion with horizontal acceleration removes them.
"""
import sympy as sp
from common import proved

g = sp.Symbol("g", positive=True)
Z, I = sp.zeros(3, 3), sp.eye(3)
a = sp.Matrix([0, 0, g])
skew = sp.Matrix([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
A = sp.BlockMatrix([
    [Z, I, Z, Z, Z],
    [Z, Z, -skew, Z, -I],
    [Z, Z, Z, -I, Z],
    [Z, Z, Z, Z, Z],
    [Z, Z, Z, Z, Z],
]).as_explicit()
H = sp.BlockMatrix([[I, Z, Z, Z, Z]]).as_explicit()
O = sp.Matrix.vstack(*[H * A**k for k in range(15)])
assert O.rank() == 11
proved("at rest the observability matrix of position fixes has rank 11 of 15")

def unit(*pairs):
    v = sp.zeros(15, 1)
    for index, value in pairs:
        v[index] = value
    return v

expected = [unit((8, 1)), unit((11, 1)), unit((6, 1), (13, -g)), unit((7, 1), (12, g))]
for v in expected:
    assert O * v == sp.zeros(O.rows, 1)
assert sp.Matrix.hstack(*expected).rank() == 4
proved("its null space is heading, gyro bias z, and dtheta_x with dba_y = -g, dtheta_y with dba_x = +g")
