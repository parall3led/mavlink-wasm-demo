"""Shared helpers for the symbolic proofs. Each proof script asserts its
claims and prints one line per claim; any failure exits non-zero."""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def source(name):
    return (ROOT / name).read_text()


def js_const(text, name):
    """The right-hand side of `const name = <expr>` from JavaScript source.
    Only plain arithmetic is accepted, so it parses as a sympy expression."""
    # A declarator inside `const a = ..., b = ...;`. The expressions used here
    # contain no commas, so a comma or semicolon ends one.
    match = re.search(r"\bconst\b[^;]*?\b" + re.escape(name) + r"\s*=\s*([^,;]+)[,;]", text)
    if not match:
        sys.exit(f"cannot find const {name}")
    expr = match.group(1).replace("Math.sqrt", "sqrt")
    if not re.fullmatch(r"[\w\s.*+\-/()]+", expr):
        sys.exit(f"const {name} is not plain arithmetic: {expr}")
    return expr


def proved(claim):
    print("proved:", claim)
