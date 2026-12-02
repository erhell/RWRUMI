"""Start/stop logic of the supervisor (no ROS graph)."""
import sys
import time

import yaml

from rwrumi_viz import supervisor
from rwrumi_viz.supervisor import Part, command


def wait_until(predicate, timeout_s=5.0, poll=None):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if poll:
            poll()
        if predicate():
            return True
        time.sleep(0.05)
    return False


def python(code):
    return [sys.executable, "-c", code]


def test_stop_is_like_ctrl_c():
    part = Part("p", "P", python("import time\ntry:\n    time.sleep(30)\nexcept KeyboardInterrupt:\n    pass"))
    assert part.state() == ("stopped", "stopped")
    part.start()
    assert part.running() and part.state()[0] == "running"
    part.stop()
    assert wait_until(lambda: not part.running(), 3.0)
    assert part.state()[0] == "stopped"
    assert part.escalated is None   # SIGINT was enough
    part.start()                    # and it can be started again
    assert part.running()
    part.stop()
    assert wait_until(lambda: not part.running(), 3.0)


def test_hanging_part_is_escalated(monkeypatch):
    monkeypatch.setattr(supervisor, "SIGTERM_AFTER_S", 0.3)
    monkeypatch.setattr(supervisor, "SIGKILL_AFTER_S", 0.6)
    part = Part("p", "P", python("import signal, time\nsignal.signal(signal.SIGINT, signal.SIG_IGN)\n"
                                 "signal.signal(signal.SIGTERM, signal.SIG_IGN)\ntime.sleep(30)"))
    part.start()
    time.sleep(0.3)   # let it install its handlers
    part.stop()
    assert wait_until(lambda: not part.running(), 3.0, poll=part.poll)
    assert part.state()[0] == "stopped"


def test_crash_is_reported(tmp_path):
    part = Part("p", "P", python("raise SystemExit(3)"), log_path=str(tmp_path / "p.log"))
    part.start()
    assert wait_until(lambda: not part.running(), 3.0)
    state, text = part.state()
    assert state == "failed" and "code 3" in text and "p.log" in text


def test_command_from_spec(tmp_path):
    spec = {"key": "fox", "package": "rwrumi_viz", "executable": "foxglove_bridge", "name": "bridge",
            "args": ["-x", 1], "params": {"port": 8765, "flag": True, "empty": ""}}
    cmd = command(spec, str(tmp_path))
    assert cmd[0].endswith("lib/rwrumi_viz/foxglove_bridge")
    assert cmd[1:3] == ["-x", "1"]
    assert cmd[3:6] == ["--ros-args", "-r", "__node:=bridge"]
    assert cmd[6] == "--params-file"
    with open(cmd[7]) as f:
        assert yaml.safe_load(f) == {"/**": {"ros__parameters": {"port": 8765, "flag": True}}}
