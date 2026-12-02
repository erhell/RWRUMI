"""Glove angles -> ORCA joint targets (orca_core degrees). No ROS in here, so it is easy to test."""
import math
import os

import yaml

ORCA_JOINTS = ["wrist", "thumb_cmc", "thumb_abd", "thumb_mcp", "thumb_dip",
               "index_abd", "index_mcp", "index_pip", "middle_abd", "middle_mcp", "middle_pip",
               "ring_abd", "ring_mcp", "ring_pip", "pinky_abd", "pinky_mcp", "pinky_pip"]

# joint_roms of orca_core's models/v2/orcahand-right/config.yaml (the provided repo, commit e7a8540);
# only used when orca_core is not importable.
FALLBACK_ROMS = {
    "wrist": [-65.0, 35.0],
    "thumb_cmc": [-45.0, 33.0], "thumb_abd": [-18.0, 55.0],
    "thumb_mcp": [-25.0, 100.0], "thumb_dip": [-15.0, 107.0],
    "index_abd": [-25.0, 30.0], "index_mcp": [-25.0, 100.0], "index_pip": [-15.0, 107.0],
    "middle_abd": [-27.0, 27.0], "middle_mcp": [-25.0, 100.0], "middle_pip": [-15.0, 107.0],
    "ring_abd": [-27.0, 27.0], "ring_mcp": [-25.0, 100.0], "ring_pip": [-15.0, 107.0],
    "pinky_abd": [-30.0, 30.0], "pinky_mcp": [-25.0, 100.0], "pinky_pip": [-15.0, 107.0],
}


def orca_roms(model_name: str = "orcahand-right") -> tuple:
    """(joint -> [lo, hi] degrees, source): the joint_roms of the model's config.yaml in the
    installed orca_core, the same ranges the ORCA driver clamps to."""
    try:
        import orca_core

        path = os.path.join(os.path.dirname(orca_core.__file__), "models", "v2", model_name, "config.yaml")
        with open(path) as f:
            roms = yaml.safe_load(f).get("joint_roms", {})
        if all(j in roms for j in ORCA_JOINTS):
            return {j: [float(v) for v in roms[j]] for j in ORCA_JOINTS}, path
    except Exception:
        pass
    return dict(FALLBACK_ROMS), "built-in table (orca_core e7a8540)"


class Retargeter:
    """target = clamp(scale * glove + offset), wrist held at a fixed angle; then low-pass and
    speed limit, so a glitch on one sensor cannot make the hand jump."""

    def __init__(self, config: dict, roms: dict, wrist_deg: float = 0.0,
                 smoothing_s: float = 0.05, max_speed_deg_s: float = 360.0):
        self.roms = roms
        self.wrist = wrist_deg
        self.smoothing_s = smoothing_s
        self.max_speed = max_speed_deg_s
        self.map = {}
        for joint in ORCA_JOINTS[1:]:
            spec = (config.get("joints") or {}).get(joint) or {}
            self.map[joint] = (float(spec.get("scale", 1.0)), float(spec.get("offset_deg", 0.0)))
        self.state = None

    @classmethod
    def from_file(cls, path: str, roms: dict, **kwargs) -> "Retargeter":
        with open(path) as f:
            return cls(yaml.safe_load(f) or {}, roms, **kwargs)

    def clamp(self, joint: str, value: float) -> float:
        lo, hi = self.roms[joint]
        return min(max(value, lo), hi)

    def target(self, glove: dict) -> dict:
        """Raw target for each ORCA joint from glove angles (degrees). Joints the glove does not
        report keep their last target (or 0)."""
        out = {"wrist": self.clamp("wrist", self.wrist)}
        last = self.state or {}
        for joint, (scale, offset) in self.map.items():
            if joint in glove:
                out[joint] = self.clamp(joint, scale * glove[joint] + offset)
            else:
                out[joint] = last.get(joint, self.clamp(joint, 0.0))
        return out

    def step(self, glove: dict, dt: float) -> dict:
        target = self.target(glove)
        if self.state is None:
            self.state = dict(target)
            return dict(self.state)
        alpha = 1.0 if self.smoothing_s <= 0 else 1.0 - math.exp(-dt / self.smoothing_s)
        max_step = self.max_speed * dt
        for joint, goal in target.items():
            current = self.state[joint]
            move = alpha * (goal - current)
            self.state[joint] = current + max(-max_step, min(max_step, move))
        return dict(self.state)
