from dataclasses import dataclass
from math import degrees, isfinite

from .kinematics import JointAngles


def _require_finite(value: float, label: str) -> None:
    if isinstance(value, bool):
        raise ValueError(f"{label} must be a finite real number")
    try:
        finite = isfinite(value)
    except (TypeError, ValueError):
        finite = False
    if not finite:
        raise ValueError(f"{label} must be a finite real number")


@dataclass(frozen=True)
class JointCalibration:
    offset_deg: float = 90.0
    scale: float = 1.0
    min_deg: float = 0.0
    max_deg: float = 180.0

    def __post_init__(self):
        for label, value in (
            ("servo calibration offset", self.offset_deg),
            ("servo calibration scale", self.scale),
            ("servo calibration minimum", self.min_deg),
            ("servo calibration maximum", self.max_deg),
        ):
            _require_finite(value, label)
        if self.min_deg > self.max_deg:
            raise ValueError("servo calibration minimum must not exceed maximum")

    def map_radians(self, radians_value: float) -> float:
        _require_finite(radians_value, "joint angle")
        command = self.offset_deg + self.scale * degrees(radians_value)
        if command < self.min_deg or command > self.max_deg:
            raise ValueError(f"servo command {command:.2f} outside [{self.min_deg}, {self.max_deg}]")
        return command


@dataclass(frozen=True)
class ServoCalibration:
    base: JointCalibration = JointCalibration()
    shoulder: JointCalibration = JointCalibration()
    elbow: JointCalibration = JointCalibration()

    def map(self, joints: JointAngles) -> tuple[float, float, float]:
        return (
            self.base.map_radians(joints.base),
            self.shoulder.map_radians(joints.shoulder),
            self.elbow.map_radians(joints.elbow),
        )


def encode_joint_command(degrees_triplet: tuple[float, float, float]) -> bytes:
    for index, value in enumerate(degrees_triplet):
        _require_finite(value, f"joint command value {index}")
    a, b, c = degrees_triplet
    return f"J,{a:.1f},{b:.1f},{c:.1f}\n".encode("ascii")
