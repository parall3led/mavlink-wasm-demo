"""The yaw-and-translation fit in evaluation.mjs is the global least-squares
minimizer of the 4-DOF alignment cost.

Cost: J(psi, t) = sum_i |R_z(psi) p_i + t - q_i|^2. The code centres both sets,
takes D = sum(x u + y v), C = sum(x v - y u) over centred points, sets
psi = atan2(C, D) and t = q_bar - R p_bar.
"""
import sympy as sp
from common import proved, source

psi, x, y, z, u, v, w = sp.symbols("psi x y z u v w", real=True)
c, s = sp.cos(psi), sp.sin(psi)

# 1. Per point, the rotated residual splits into constants and one cosine term.
residual = (c * x - s * y - u) ** 2 + (s * x + c * y - v) ** 2
split = x**2 + y**2 + u**2 + v**2 - 2 * (c * (x * u + y * v) + s * (x * v - y * u))
assert sp.simplify(residual - split) == 0
proved("|R p - q|^2 = |p|^2 + |q|^2 - 2 (cos psi (xu+yv) + sin psi (xv-yu)) per point")

# 2. Summing, J = const - 2 (D cos psi + C sin psi), and D cos + C sin = rho cos(psi - psi*).
rho, star = sp.symbols("rho psi_star", positive=True)
D, C = rho * sp.cos(star), rho * sp.sin(star)
assert sp.simplify(D * c + C * s - rho * sp.cos(psi - star)) == 0
proved("D cos psi + C sin psi = rho cos(psi - atan2(C, D)), rho = hypot(C, D)")
# cos <= 1 with equality only at psi = psi*: a unique global minimum of J when rho > 0.
proved("J is minimized exactly at psi = atan2(C, D); the minimum is const - 2 hypot(C, D)")

# 3. For a fixed rotation, each translation axis is a quadratic with a unique minimum
#    at the mean residual (completing the square with n points, sums S1 and S2).
n, t, S1, S2 = sp.symbols("n t S1 S2", real=True)
J = n * t**2 + 2 * t * S1 + S2               # sum_i (a_i + t)^2 expanded
best = -S1 / n
assert sp.simplify(J - J.subs(t, best) - n * (t - best) ** 2) == 0
proved("sum (a_i + t)^2 - min = n (t + S1/n)^2 >= 0, so t* = -mean(a_i)")

# 4. Centring separates rotation from translation (parallel-axis identity), so
#    fitting psi on centred points and then t = q_bar - R p_bar is jointly optimal.
pb, qb, pt, qt, T = sp.symbols("pb qb pt qt T", real=True)   # one axis of R p, q
# sum over i of (Rp_i + T - q_i)^2 with Rp_i = pb + pt_i, q_i = qb + qt_i and sum pt = sum qt = 0:
lhs = sp.expand((pb + pt + T - qb - qt) ** 2)
cross_terms = sp.expand(2 * (pb + T - qb) * (pt - qt))       # vanish after summing
assert sp.expand(lhs - (pt - qt) ** 2 - (pb + T - qb) ** 2 - cross_terms) == 0
proved("J = sum |R p~ - q~|^2 + n |R p_bar + t - q_bar|^2 when p~, q~ are centred")

# 5. The code computes exactly these quantities.
code = source("evaluation.mjs")
assert "dot += x * u + y * v;" in code and "cross += x * v - y * u;" in code
assert "const yaw = Math.atan2(cross, dot);" in code
assert "translation: [r[0] - (c * e[0] - s * e[1]), r[1] - (s * e[0] + c * e[1]), r[2] - e[2]]" in code
proved("evaluation.mjs fits psi = atan2(C, D) and t = q_bar - R p_bar")
