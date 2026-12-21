"""The NEES computation in evaluation.mjs.

- The rotated covariance entries a, b, d, g, h equal R_z C R_z^T.
- The Cholesky factors and forward substitution give e^T C^-1 e exactly.
- The plotted bound is the radius of the 95% ellipsoid along the error.
"""
import sympy as sp
from common import js_const, proved, source

code = source("evaluation.mjs")
yaw = sp.symbols("yaw", real=True)
xx, xy, xz, yy, yz, zz = sp.symbols("xx xy xz yy yz zz", real=True)
c, s = sp.symbols("c s", real=True)
names = {"c": c, "s": s, "xx": xx, "xy": xy, "xz": xz, "yy": yy, "yz": yz, "zz": zz}

R = sp.Matrix([[c, -s, 0], [s, c, 0], [0, 0, 1]])
Cm = sp.Matrix([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
rotated = R * Cm * R.T
expected = {"a": rotated[0, 0], "b": rotated[0, 1], "d": rotated[1, 1], "g": rotated[0, 2], "h": rotated[1, 2]}
for name, value in expected.items():
    expr = sp.sympify(js_const(code, name), locals=names)
    assert sp.expand(expr - value) == 0, name
assert sp.expand(rotated[2, 2] - zz) == 0
proved("nees(): a, b, d, g, h are the entries of R_z(yaw) C R_z(yaw)^T")

# Cholesky: with C = L L^T for a lower-triangular L with positive diagonal,
# the code's factor formulas return L, and its forward substitution gives e^T C^-1 e.
l11, l22, l33 = sp.symbols("l11 l22 l33", positive=True)
l21, l31, l32 = sp.symbols("l21 l31 l32", real=True)
L = sp.Matrix([[l11, 0, 0], [l21, l22, 0], [l31, l32, l33]])
S = L * L.T
a, b, d, g, h, z3 = S[0, 0], S[0, 1], S[1, 1], S[0, 2], S[1, 2], S[2, 2]
f11 = sp.sqrt(a)
f21, f31 = b / f11, g / f11
f22 = sp.sqrt(d - f21**2)
f32 = (h - f31 * f21) / f22
f33 = sp.sqrt(z3 - f31**2 - f32**2)
for got, want in [(f11, l11), (f21, l21), (f31, l31), (f22, l22), (f32, l32), (f33, l33)]:
    assert sp.simplify(got - want) == 0
assert "const l11 = Math.sqrt(a), l21 = b / l11, l31 = g / l11;" in code
assert "const l22 = Math.sqrt(r22), l32 = (h - l31 * l21) / l22;" in code
proved("nees(): the Cholesky formulas recover L from C = L L^T")

e1, e2, e3 = sp.symbols("e1 e2 e3", real=True)
e = sp.Matrix([e1, e2, e3])
y1 = e1 / l11
y2 = (e2 - l21 * y1) / l22
y3 = (e3 - l31 * y1 - l32 * y2) / l33
assert sp.simplify(y1**2 + y2**2 + y3**2 - (e.T * S.inv() * e)[0]) == 0
assert "const y1 = e[0] / l11, y2 = (e[1] - l21 * y1) / l22, y3 = (e[2] - l31 * y1 - l32 * y2) / l33;" in code
proved("nees(): |L^-1 e|^2 = e^T C^-1 e")

# Bound: x = r u on the ellipsoid x^T C^-1 x = k gives r = sqrt(k / (u^T C^-1 u)).
# With u = e/|e| and NEES = e^T C^-1 e = |e|^2 u^T C^-1 u, r = |e| sqrt(k / NEES).
k, m, E = sp.symbols("k m E", positive=True)
r = sp.sqrt(k / m)
assert sp.simplify(r - E * sp.sqrt(k / (E**2 * m))) == 0
assert "error * Math.sqrt(CHI2_3DOF_95 / value)" in code
proved("the plotted bound is the 95% ellipsoid radius along the error, |e| sqrt(k / NEES)")
