"""The SE(3) and Sim(3) fits in evaluation.mjs (Horn 1987).

For centred estimate points p_i and reference points q_i, S = sum p_i q_i^T.
- For a unit quaternion, sum q_i . R(quat) p_i = quat^T N(S) quat, so the best
  rotation is the top eigenvector of N and the maximum is its eigenvalue.
- R(quat) is orthonormal with determinant +1: never a reflection.
- The cost separates as s^2 A - 2 s B(R) + C, so the best rotation does not
  depend on the scale, and the best scale is B / A.
"""
import sympy as sp
from common import proved, source

code = source("evaluation.mjs")
w, x, y, z = sp.symbols("w x y z", real=True)
quat = sp.Matrix([w, x, y, z])
n2 = w**2 + x**2 + y**2 + z**2

# Homogeneous rotation matrix of a quaternion; equals the code's form on |quat| = 1.
H = sp.Matrix([
    [w**2 + x**2 - y**2 - z**2, 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), w**2 - x**2 + y**2 - z**2, 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), w**2 - x**2 - y**2 + z**2],
])
code_R = sp.Matrix([
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
])
assert "[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)]," in code
assert "[2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)]," in code
assert "[2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]," in code
on_sphere = {w: sp.sqrt(1 - x**2 - y**2 - z**2)}
assert sp.simplify((code_R - H).subs(on_sphere)) == sp.zeros(3, 3)
proved("fitRigid's rotation matrix is the quaternion rotation on the unit sphere")

assert sp.expand(H * H.T - n2**2 * sp.eye(3)) == sp.zeros(3, 3)
assert sp.expand(H.det() - n2**3) == 0
proved("R R^T = |quat|^4 I and det R = |quat|^6, so a unit quaternion gives a proper rotation, never a reflection")

S = sp.Matrix(3, 3, lambda a, b: sp.Symbol(f"S{'xyz'[a]}{'xyz'[b]}", real=True))
Sxx, Sxy, Sxz, Syx, Syy, Syz, Szx, Szy, Szz = list(S)
N = sp.Matrix([
    [Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx],
    [Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz],
    [Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy],
    [Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz],
])
for row in ["[Sxx + Syy + Szz, Syz - Szy, Szx - Sxz, Sxy - Syx],", "[Syz - Szy, Sxx - Syy - Szz, Sxy + Syx, Szx + Sxz],",
            "[Szx - Sxz, Sxy + Syx, -Sxx + Syy - Szz, Syz + Szy],", "[Sxy - Syx, Szx + Sxz, Syz + Szy, -Sxx - Syy + Szz],"]:
    assert row in code, row
assert "S[a][b] += p[a] * q[b];" in code
# sum_i q_i . R p_i = sum_ab R_ab sum_i p_ib q_ia = sum_ab R_ab S_ba
gain = sum(H[a, b] * S[b, a] for a in range(3) for b in range(3))
assert sp.expand(gain - (quat.T * N * quat)[0]) == 0
proved("sum q_i . R p_i = quat^T N quat, with N exactly as in fitRigid")

lam = sp.Symbol("lambda", real=True)
lagrangian = (quat.T * N * quat)[0] - lam * (n2 - 1)
stationary = [sp.expand(sp.diff(lagrangian, v)) for v in (w, x, y, z)]
assert all(sp.expand(eq - 2 * ((N * quat)[k] - lam * quat[k])) == 0 for k, eq in enumerate(stationary))
proved("stationary points of quat^T N quat on |quat| = 1 satisfy N quat = lambda quat; the maximum is the top eigenvalue")

# Cost with scale s: |s R p - q|^2 = s^2 |p|^2 - 2 s q.Rp + |q|^2 for any rotation.
p = sp.Matrix(sp.symbols("p1 p2 p3", real=True))
qv = sp.Matrix(sp.symbols("q1 q2 q3", real=True))
s = sp.Symbol("s", positive=True)
lhs = ((s * H * p - qv).T * (s * H * p - qv))[0]
rhs = s**2 * n2**2 * (p.T * p)[0] - 2 * s * (qv.T * H * p)[0] + (qv.T * qv)[0]
assert sp.expand(lhs - rhs) == 0
proved("|s R p - q|^2 = s^2 |p|^2 - 2 s q.R p + |q|^2 on unit quaternions, so the best R is independent of s")

A, B, C = sp.symbols("A B C", positive=True)
J = s**2 * A - 2 * s * B + C
assert sp.expand(J - J.subs(s, B / A) - A * (s - B / A) ** 2) == 0
assert "const scale = withScale ? values[0] / spread : 1;" in code
proved("the best scale is B / A = top eigenvalue / sum |p|^2, as fitRigid computes")
