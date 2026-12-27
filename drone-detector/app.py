"""Drone detector. Run:  python app.py   A desktop window opens. Everything stays on this computer."""
import argparse
import multiprocessing
import os
import sys
# every worker process would otherwise reserve memory for one maths thread per CPU core, which can fill the Windows paging file
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")


def stop(text):
    """say what is wrong, also when there is no console to print to"""
    if os.name == "nt" and sys.__stderr__ is None:
        import ctypes
        ctypes.windll.user32.MessageBoxW(None, text, "Drone detector", 0x10)
    sys.exit(text)


if __name__ == "__main__":                            # the worker processes import this file too and must not load the window
    multiprocessing.freeze_support()
    if sys.stderr is None:                            # started without a console (run_app.bat): keep messages in a file
        d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
        os.makedirs(d, exist_ok=True)
        sys.stdout = sys.stderr = open(os.path.join(d, "app_log.txt"), "w", encoding="utf8", buffering=1)
    a = argparse.ArgumentParser()
    a.add_argument("--folder", help="folder with recordings")
    args = a.parse_args()
    try:
        from dronedet import gui
    except ImportError as x:
        stop(f"A package is missing ({x}). Start run_app.bat, or run: pip install -r requirements.txt")
    sys.exit(gui.main(args.folder))
