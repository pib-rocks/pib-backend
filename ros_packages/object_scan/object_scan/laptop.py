"""Laptop demo: the OAK-D Lite on this computer's USB, the guide in the browser.

    python -m object_scan.laptop --name "red cube"            (camera plugged in)
    python -m object_scan.laptop --synthetic                   (no camera: a rendered cube turned by script)

Results go to ./object_scans/<name>-<date>/ (a new folder every time)."""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

from . import config
from .sources import DepthAiSource, FrameClock, SyntheticSource


def synthetic_script(views: int = 8, spots: int = 3) -> list:
    """Place, turn `views` times by 40 deg (a hand in the picture while turning), then 3 spots for the scatter."""
    s = [(0.0, 0.0, 0.0, 0.0, False), (2.5, 0.0, 0.0, 0.0, False)]
    t, yaw, x, y = 2.6, 10.0, 0.0, 0.0
    s.append((t, x, y, yaw, True))
    t += 3.0
    for i in range(views - 1):
        s.append((t, x, y, yaw, True))                     # standing still until t
        yaw += 40.0
        x, y = x + (0.004 if i % 2 else -0.004), y + 0.003 * (1 if i % 3 else -1)
        s.append((t + 1.0, x, y, yaw, True))               # turned within a second
        t += 3.2
    for dx, dy in [(-0.03, 0.08), (0.0, 0.0), (0.03, -0.08)][:spots]:
        s.append((t, x, y, yaw, True))
        x, y = dx, dy
        s.append((t + 1.0, x, y, yaw, True))
        t += 6.0
    s.append((t, x, y, yaw, True))
    return s


NO_CAMERA = ("No OAK camera found. Plug the OAK-D Lite into a USB 3 port (the blue one), wait 5 seconds and "
             "run this again. To try it without a camera add --synthetic")


def camera_problem() -> str | None:
    """A sentence for the person if no OAK can be used, else None (checked before the page opens)."""
    try:
        import depthai as dai
    except Exception as e:  # noqa: BLE001
        return f"DepthAI is not installed ({e}). OBJECT_SCAN_DEMO.bat installs it."
    try:
        found = dai.Device.getAllAvailableDevices()
    except Exception:  # noqa: BLE001  (an old or odd DepthAI: let the pipeline say what is wrong)
        return None
    return None if found else NO_CAMERA


def open_folder(path: Path) -> None:
    if os.name == "nt":
        os.startfile(str(path))  # noqa: S606
    else:
        subprocess.Popen(["open" if sys.platform == "darwin" else "xdg-open", str(path)])


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default=None, help="object name, e.g. 'red cube'")
    ap.add_argument("--config", default=None, help="YAML/JSON settings (see config/object_scan.yaml)")
    ap.add_argument("--out", default=None, help="folder for the scans (default ./object_scans)")
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--views", type=int, default=None)
    ap.add_argument("--synthetic", choices=["box", "cylinder"], nargs="?", const="box",
                    help="no camera: render a 4.5 cm cube (or a mug-sized cylinder) turned by script")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--max-seconds", type=float, default=None)
    a = ap.parse_args(argv)
    over: dict = {}
    if a.port:
        over.setdefault("web", {})["port"] = a.port
    if a.views:
        over.setdefault("scan", {})["views"] = a.views
    cfg = config.load(a.config, over)
    out = Path(a.out or cfg["output"]["dir"])
    clock = None
    if a.synthetic:
        size = (0.045, 0.045, 0.045) if a.synthetic == "box" else (0.08, 0.08, 0.095)
        clock = FrameClock(1.0 / float(cfg.get("camera", {}).get("fps", 8)))
        src = SyntheticSource(shape=a.synthetic, size=size, script=synthetic_script(cfg["scan"]["views"]),
                              clock=clock)
    else:
        problem = camera_problem()
        if problem:
            print(f"\n  {problem}\n", flush=True)
            sys.exit(2)
        src = DepthAiSource(fps=float(cfg.get("camera", {}).get("fps", 8)))
    from .run import run
    # the page stays up after the scan (to look at the 3-D models) until this window is closed or Ctrl+C;
    # the result folder opens as soon as the scan is saved
    try:
        run(src, cfg, out, name=a.name, open_browser=not a.no_browser, max_seconds=a.max_seconds,
            linger_s=float("inf"), on_done=None if a.no_browser else (lambda g: open_folder(g.out_dir)),
            clock=clock)
    except RuntimeError as e:                               # DepthAI: device busy, lost, USB trouble
        if a.synthetic:
            raise
        print(f"\n  The camera did not start: {e}\n  Unplug it, plug it into a USB 3 port again, close other "
              "programs that use it, and run this again.\n", flush=True)
        sys.exit(3)


if __name__ == "__main__":
    main()
