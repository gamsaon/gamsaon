"""Camera geometry and timestamped vehicle state used by the odometry estimator."""
from dataclasses import dataclass


@dataclass(frozen=True)
class CameraModel:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    height_m: float
    pitch_rad: float
    camera_x_m: float = 0.0
    camera_y_m: float = 0.0
    yaw_rad: float = 0.0


@dataclass(frozen=True)
class EgoState:
    stamp: float
    x: float
    y: float
    yaw: float
    speed: float
