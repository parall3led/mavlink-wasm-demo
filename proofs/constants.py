"""Numeric constants in the code, recomputed to high precision."""
import re
import sympy as sp
from common import proved, source

x = sp.symbols("x", positive=True)
# Chi-square with 3 degrees of freedom: P(X <= x) = lowergamma(3/2, x/2) / Gamma(3/2).
cdf = sp.lowergamma(sp.Rational(3, 2), x / 2) / sp.gamma(sp.Rational(3, 2))
q95 = sp.nsolve(cdf - sp.Rational(95, 100), x, 7.8, prec=40)
code = source("evaluation.mjs")
value = float(re.search(r"const CHI2_3DOF_95 = ([0-9.]+);", code).group(1))
assert abs(value - float(q95)) < 1e-14, (value, q95)
proved(f"CHI2_3DOF_95 = {value} is the 95% quantile of chi-square(3) (to 1e-14)")
