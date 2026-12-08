"""The loop shared by the laptop script and the ROS node: frames in, guide updated, page served."""

from __future__ import annotations

import time
import webbrowser
from pathlib import Path

from . import web
from .guide import ScanGuide


def run(source, cfg: dict, out_root: Path, name: str | None = None, open_browser: bool = False,
        max_seconds: float | None = None, linger_s: float = 30.0, on_done=None, clock=None) -> ScanGuide:
    """clock: a sources.FrameClock shared with a rendered source (moves one frame per loop), or None."""
    info = source.start()
    guide = ScanGuide(cfg, out_root, source_info=info, **({"clock": clock} if clock is not None else {}))
    if name:
        guide.action("name", name)
    w = cfg.get("web", {})
    srv = web.serve(guide, w.get("host", "127.0.0.1"), int(w.get("port", 8095)))
    url = f"http://{'localhost' if w.get('host') in ('0.0.0.0', '127.0.0.1') else w.get('host')}:{srv.server_port}/"
    print(f"object scan: open {url}  (source: {info.get('source')})", flush=True)
    if open_browser:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    period = 1.0 / float(cfg.get("camera", {}).get("fps", 8))
    t0, done_at = time.monotonic(), None
    try:
        while True:
            t = time.monotonic()
            if clock is not None:
                clock.tick()
            frame = source.read()
            if frame is not None:
                guide.update(frame)
            if guide.step == "done" and done_at is None:
                done_at = t
                print(f"object scan: saved in {guide.out_dir}", flush=True)
                print("object scan: the page shows the models in 3-D; close this window (or Ctrl+C) to finish.",
                      flush=True)
                if on_done is not None:
                    try:
                        on_done(guide)
                    except Exception as e:                  # opening a folder must never stop the scan
                        print(f"object scan: {e}", flush=True)
            if done_at is not None and t - done_at > linger_s:
                break
            if max_seconds and t - t0 > max_seconds:
                break
            time.sleep(max(0.0, period - (time.monotonic() - t)))
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        source.stop()
    return guide
