"""Entry point for the 2-sensor line-follower simulator.

    python main.py              launch the simulator window
    python main.py --draw       launch the paint-style path editor
    python main.py --selftest   run the headless checks and exit
"""
import sys


def _run_mode(mode: str) -> str | None:
    if mode == "paint":
        from linefollower.paint_app import PaintApp
        return PaintApp().run()
    from linefollower.app import App
    return App().run()


def main() -> int:
    if "--selftest" in sys.argv:
        from linefollower.selftest import run_selftest
        return 0 if run_selftest() else 1

    mode: str | None = "paint" if ("--draw" in sys.argv or "--paint" in sys.argv) else "sim"
    try:
        while mode:
            mode = _run_mode(mode)
    except ModuleNotFoundError as exc:
        if exc.name == "pygame":
            print("pygame is not installed. Run:  pip install -r requirements.txt")
            return 1
        raise
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
