"""Live 3D view of the glove (Glove_v9e) driven by the glove's encoders.

Reads the XIAO sensor hub through ../glove_to_orca.py (same serial protocol and
calibration file as glove_to_orca.py), and streams the joint angles to a browser page
that draws the glove CAD and, optionally, the ORCA v2 hand on top of it.

  python hand_live.py                  # glove on USB, calibration from ../glove_calibration.json
  python hand_live.py --port COM5      # pick the serial port yourself
  python hand_live.py --demo           # no glove: a made-up motion, to check the viewer

Then the browser opens http://localhost:8765 (otherwise open it yourself). Ctrl+C stops it.
Needs only pyserial (pip install pyserial), and no internet: three.js is in web/lib.
"""

import argparse
import json
import math
import os
import sys
import threading
import time
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(HERE, "web")
ORCA_GLOVE = os.path.join(HERE, "..")


class State:
    """Newest sample, shared between the reader thread and the browser connections."""

    def __init__(self):
        self.cond = threading.Condition()
        self.sample = {"seq": 0, "joints": {}, "forces": {}, "status": "starting", "source": ""}

    def update(self, **kw):
        with self.cond:
            self.sample = dict(self.sample, **kw, seq=self.sample["seq"] + 1)
            self.cond.notify_all()

    def wait_newer(self, seq, timeout):
        with self.cond:
            self.cond.wait_for(lambda: self.sample["seq"] != seq, timeout)
            return self.sample


STATE = State()


# ---- sources ----

def run_glove(port, calibration, hz):
    sys.path.insert(0, os.path.abspath(ORCA_GLOVE))
    from glove_to_orca import Glove, GloveError  # the existing glove code, unchanged

    period = 1.0 / hz
    while True:
        try:
            STATE.update(status="connecting to the glove", source="glove")
            with Glove(calibration, port) as glove:
                note = ""
                if glove.converter.missing_nose:
                    note = ("no nose_reading in the calibration yet, so the thumb uses the centered mapping "
                            "(python calibrate_glove.py --measure-nose)")
                    print("Note: " + note, file=sys.stderr)
                names = ", ".join(sorted(glove.converter.joints)) or "none"
                print(f"Glove on {glove.hub.port} (firmware {glove.hub.firmware}), joints: {names}")
                while True:
                    start = time.time()
                    joints, forces = glove.read()
                    STATE.update(joints=joints, forces=forces, status="live", note=note,
                                 port=glove.hub.port, t=round(start, 3))
                    time.sleep(max(0.0, period - (time.time() - start)))
        except GloveError as e:
            print(f"Glove: {e}", file=sys.stderr)
            STATE.update(status=f"glove error: {e}")
            if "calibration" in str(e).lower():
                return  # retrying won't help until the file exists
            time.sleep(2.0)
        except Exception as e:  # serial unplugged etc.: keep the page up and retry
            print(f"Glove disconnected: {e}", file=sys.stderr)
            STATE.update(status=f"glove disconnected ({e}), retrying")
            time.sleep(2.0)


def run_demo(hz):
    """A slow make-a-fist / spread / thumb-opposition loop, in orca_core degrees."""
    t0 = time.time()
    while True:
        t = time.time() - t0
        joints = {}
        for i, f in enumerate(["index", "middle", "ring", "pinky"]):
            curl = 0.5 - 0.5 * math.cos(2 * math.pi * (t / 6.0 - 0.07 * i))
            joints[f + "_mcp"] = round(-5 + 80 * curl, 2)
            joints[f + "_pip"] = round(95 * curl, 2)
            spread = math.sin(2 * math.pi * t / 9.0) * (1 - curl)
            joints[f + "_abd"] = round({"index": -12, "middle": -3, "ring": 6, "pinky": 14}[f] * spread, 2)
        opp = 0.5 - 0.5 * math.cos(2 * math.pi * t / 7.0)
        joints.update(thumb_cmc=round(-20 + 40 * opp, 2), thumb_abd=round(5 + 35 * opp, 2),
                      thumb_mcp=round(10 + 45 * opp, 2), thumb_dip=round(50 * opp, 2))
        forces = {"index": round(400 * max(0.0, math.sin(2 * math.pi * t / 6.0)), 1)}
        STATE.update(joints=joints, forces=forces, status="demo", source="demo", t=round(time.time(), 3))
        time.sleep(1.0 / hz)


# ---- web server ----

class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *a, **kw):
        super().__init__(*a, directory=WEB, **kw)

    def log_message(self, *a):
        pass

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_GET(self):
        if self.path.startswith("/stream"):
            return self.stream()
        return super().do_GET()

    def stream(self):
        """Server-sent events: one JSON message per new sample."""
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        seq = -1
        try:
            while True:
                s = STATE.wait_newer(seq, 1.0)
                seq = s["seq"]
                self.wfile.write(b"data: " + json.dumps(s).encode() + b"\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass


Handler.extensions_map.update({".js": "text/javascript", ".glb": "model/gltf-binary", ".json": "application/json"})


def main():
    p = argparse.ArgumentParser(description="Live 3D view of the glove.")
    p.add_argument("--port", help="serial port of the XIAO (default: found automatically)")
    p.add_argument("--calibration", default=os.path.join(ORCA_GLOVE, "glove_calibration.json"),
                   help="calibration file from calibrate_glove.py")
    p.add_argument("--demo", action="store_true", help="no glove: animate a made-up motion")
    p.add_argument("--hz", type=float, default=60.0, help="samples per second sent to the page (default 60)")
    p.add_argument("--http", type=int, default=8765, help="web page port (default 8765)")
    p.add_argument("--no-browser", action="store_true", help="don't open the browser")
    args = p.parse_args()

    target = run_demo if args.demo else run_glove
    targs = (args.hz,) if args.demo else (args.port, args.calibration, args.hz)
    threading.Thread(target=target, args=targs, daemon=True).start()

    server = ThreadingHTTPServer(("127.0.0.1", args.http), Handler)
    server.daemon_threads = True
    url = f"http://localhost:{args.http}/"
    print(f"Viewer at {url}  (Ctrl+C to stop)")
    if not args.no_browser:
        threading.Timer(0.5, webbrowser.open, (url,)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
