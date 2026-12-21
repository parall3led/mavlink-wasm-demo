"""Run every symbolic proof. Exits non-zero if any claim fails.

    pip install sympy==1.14.0
    python3 proofs/run.py
"""
import runpy
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
sys.path.insert(0, str(here))
failed = []
for script in ["yaw_alignment.py", "rigid_alignment.py", "covariance.py", "inertial_drift.py", "observability.py", "constants.py"]:
    print(f"== {script}")
    try:
        runpy.run_path(str(here / script), run_name="__main__")
    except (AssertionError, SystemExit, Exception) as error:  # report and keep going
        print(f"FAILED: {script}: {error!r}")
        failed.append(script)
sys.exit(1 if failed else 0)
