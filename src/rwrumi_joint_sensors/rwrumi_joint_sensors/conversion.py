"""Raw glove readings -> joint angles in orca_core degrees.

The glove is zeroed by holding it in ORCA's zero pose (fingers straight and together, thumb at
rest) and averaging the readings ("zero"). From there each joint uses the sensor's own scale, so
the angles are the glove's real joint angles (no mapping onto the ORCA's ranges):

    angle = zero_angle + direction * (raw - raw_zero) * sensor_degrees / adc_max / gear_ratio
"""
from dataclasses import dataclass
from statistics import fmean

import yaml

from rwrumi_joint_sensors.protocol import ADC_MAX

EDGE_COUNTS = 5   # a reading this close to 0 or ADC_MAX is at the end of the sensor's range


@dataclass
class JointSpec:
    name: str
    channel: int
    direction: int = 1
    gear_ratio: float = 1.0
    zero_angle: float = 0.0
    fixed: float | None = None   # degrees to report instead of reading the sensor


class GloveModel:
    def __init__(self, config: dict):
        self.sensor_degrees = float(config.get("sensor_degrees", 330.0))
        self.adc_max = int(config.get("adc_max", ADC_MAX))
        self.deg_per_count = self.sensor_degrees / self.adc_max
        self.joints = []
        for name, spec in config["joints"].items():
            direction = int(spec.get("direction", 1))
            if direction not in (-1, 1):
                raise ValueError(f"{name}: direction must be +1 or -1")
            self.joints.append(JointSpec(
                name=name,
                channel=int(spec["channel"]),
                direction=direction,
                gear_ratio=float(spec.get("gear_ratio", 1.0)),
                zero_angle=float(spec.get("zero_angle", 0.0)),
                fixed=None if spec.get("fixed") is None else float(spec["fixed"]),
            ))
        channels = [j.channel for j in self.joints]
        if len(set(channels)) != len(channels):
            raise ValueError("two joints on the same mux channel")
        self.forces = list(config.get("forces", []))

    @classmethod
    def from_file(cls, path: str) -> "GloveModel":
        with open(path) as f:
            return cls(yaml.safe_load(f))

    @property
    def names(self) -> list:
        return [j.name for j in self.joints]

    def zero_from(self, samples: list) -> dict:
        """Zero reading per joint (mean raw value) from a list of {channel: raw} dicts."""
        zero = {}
        for j in self.joints:
            values = [s[j.channel] for s in samples if j.channel in s]
            if values:
                zero[j.name] = fmean(values)
        return zero

    def angles(self, rotary: dict, zero: dict) -> dict:
        """Angles in degrees of the zeroed joints present in `rotary` (fixed joints: their angle)."""
        out = {}
        for j in self.joints:
            if j.fixed is not None:
                out[j.name] = j.fixed
            elif j.channel in rotary and j.name in zero:
                delta = rotary[j.channel] - zero[j.name]
                out[j.name] = j.zero_angle + j.direction * delta * self.deg_per_count / j.gear_ratio
        return out

    def saturated(self, rotary: dict) -> list:
        """Joints whose sensor reads at the end of its range (angle no longer trustworthy)."""
        return [j.name for j in self.joints
                if j.fixed is None and j.channel in rotary
                and (rotary[j.channel] <= EDGE_COUNTS or rotary[j.channel] >= self.adc_max - EDGE_COUNTS)]
