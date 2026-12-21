"""Closed-form error growth of inertial-only navigation from rest, for the
four Kalibr densities. Used by the vision outage law in trajectory-lab.

Model (small angles, specific force f = g z, perfect state at t = 0):
  theta' = n_g + b_g,  b_g' = w_g,  v' = theta x f + n_a + b_a,  b_a' = w_a,  p' = v
with white noises of densities sigma_g, sigma_bg, sigma_a, sigma_ba.
"""
import sympy as sp
from common import proved

t, r, g = sp.symbols("t r g", positive=True)
sg, sbg, sa, sba = sp.symbols("sigma_g sigma_bg sigma_a sigma_ba", positive=True)

# Lemma (Cauchy repeated integration): K_n(t, r) = (t - r)^n / n! satisfies
# d/dt K_n = K_{n-1} and K_n(r, r) = 0, so integrating white noise n times
# gives the Ito integral of K_n, and its variance is sigma^2 * int_0^t K_n^2 dr.
K = [(t - r) ** n / sp.factorial(n) for n in range(5)]
for n in range(1, 5):
    assert sp.simplify(sp.diff(K[n], t) - K[n - 1]) == 0
    assert K[n].subs(t, r) == 0
proved("K_n = (t-r)^n/n! is the kernel of n repeated integrals")

def variance(kernel, density):
    return sp.integrate(density**2 * kernel**2, (r, 0, t))

# Tilt couples gravity into horizontal acceleration: theta x (0, 0, g).
th = sp.Matrix(sp.symbols("tx ty tz", real=True))
coupling = th.cross(sp.Matrix([0, 0, g]))
assert list(coupling) == [g * th[1], -g * th[0], 0]
proved("theta x (0,0,g) = g (theta_y, -theta_x, 0): each horizontal axis sees g times one tilt")

terms = {
    # gyro white noise: theta ~ K0, then two integrals with gain g -> K2
    "gyro noise": variance(g * K[2], sg),
    # gyro bias walk: b_g ~ K0, theta ~ K1, position ~ K3, gain g
    "gyro bias walk": variance(g * K[3], sbg),
    # accelerometer white noise: v ~ K0, position ~ K1
    "accel noise": variance(K[1], sa),
    # accelerometer bias walk: b_a ~ K0, v ~ K1, position ~ K2
    "accel bias walk": variance(K[2], sba),
}
want = {
    "gyro noise": g**2 * sg**2 * t**5 / 20,
    "gyro bias walk": g**2 * sbg**2 * t**7 / 252,
    "accel noise": sa**2 * t**3 / 3,
    "accel bias walk": sba**2 * t**5 / 20,
}
for name in terms:
    assert sp.simplify(terms[name] - want[name]) == 0, name
    proved(f"{name}: position variance per axis = {sp.simplify(want[name])}")

horizontal = sum(want.values())
vertical = want["accel noise"] + want["accel bias walk"]
proved(f"horizontal variance per axis = {horizontal}")
proved(f"vertical variance = {vertical}")

# Horizontal error radius is Rayleigh: P(R <= x) = 1 - exp(-x^2 / (2 s^2)),
# so the 95% radius is s sqrt(-2 ln 0.05).
x, sh = sp.symbols("x s_h", positive=True)
pdf = x / sh**2 * sp.exp(-x**2 / (2 * sh**2))
cdf = sp.integrate(pdf.subs(x, r), (r, 0, x))
assert sp.simplify(cdf - (1 - sp.exp(-x**2 / (2 * sh**2)))) == 0
factor = sp.sqrt(-2 * sp.log(sp.Rational(1, 20)))
proved(f"95% horizontal radius = {sp.N(factor, 16)} * sigma_h")
