"""Entry point for the 2-sensor line-follower simulator.

    python main.py              launch the simulator window
    python main.py --selftest   run the headless checks and exit
"""
import sys


def main() -> int:
    if "--selftest" in sys.argv:
        from linefollower.selftest import run_selftest
        return 0 if run_selftest() else 1

    try:
        from linefollower.app import run
    except ModuleNotFoundError as exc:
        if exc.name == "pygame":
            print("pygame is not installed. Run:  pip install -r requirements.txt")
            return 1
        raise
    run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
