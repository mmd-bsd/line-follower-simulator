"""Run the headless checks:  python tests/test_sim.py"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from linefollower.selftest import run_selftest  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(0 if run_selftest() else 1)
