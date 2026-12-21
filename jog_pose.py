"""Local Cartesian pose math and FR3 kinematics, in metres and radians."""

from dataclasses import dataclass
from pathlib import Path
import tomllib

import numpy as np
from scipy.spatial.transform import Rotation
from yourdfpy import URDF


AXES = ("X", "Y", "Z", "Roll", "Pitch", "Yaw")
MAX_TRANSLATION_MM = 10.0
MAX_ROTATION_DEG = 3.0
MAX_TRANSLATION_MM_S = 20.0
MAX_ROTATION_DEG_S = 5.0
MAX_DYNAMICS = 0.05
MIN_DYNAMICS = 0.01
ARM_JOINTS = tuple(f"fr3_joint{i}" for i in range(1, 8))
FINGER_JOINTS = ("fr3_finger_joint1", "fr3_finger_joint2")
BASE, FLANGE, HAND_TCP = "fr3_link0", "fr3_link8", "fr3_hand_tcp"
ASSETS = Path(__file__).resolve().parent / "assets" / "fr3"


def finite_array(values, shape):
    array = np.asarray(values, dtype=np.float64)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"Expected finite data with shape {shape}")
    return array


def rigid_transform(values):
    matrix = finite_array(values, (4, 4))
    rotation = matrix[:3, :3]
    if (not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-7, rtol=0)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5, rtol=0)
            or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-5, rtol=0)):
        raise ValueError("Invalid rigid pose from robot")
    return matrix


def native_pose(matrix):
    """Franky Affine and SciPy use xyzw; return only RPyC by-value types."""
    xyz = tuple(map(float, matrix[:3, 3]))
    xyzw = tuple(map(float, Rotation.from_matrix(matrix[:3, :3]).as_quat()))
    return xyz, xyzw


def viser_pose(matrix):
    xyz, (x, y, z, w) = native_pose(matrix)
    return xyz, (w, x, y, z)


def compose_jog(measured, increment, tool_frame):
    target = rigid_transform(measured).copy()
    delta = rigid_transform(increment)
    rotation = target[:3, :3]
    if tool_frame:
        target[:3, 3] += rotation @ delta[:3, 3]
        target[:3, :3] = rotation @ delta[:3, :3]
    else:
        target[:3, 3] += delta[:3, 3]
        target[:3, :3] = delta[:3, :3] @ rotation
    return rigid_transform(target)


@dataclass(frozen=True)
class Jog:
    axis: int
    sign: int
    step: float
    frame: str
    dynamics: float

    def validate(self):
        if self.axis not in range(6) or self.sign not in (-1, 1):
            raise ValueError("Invalid jog axis or direction")
        maximum = MAX_TRANSLATION_MM if self.axis < 3 else MAX_ROTATION_DEG
        if not 0 < self.step <= maximum or self.frame not in ("Base", "Tool"):
            raise ValueError("Invalid jog step or reference frame")
        if not MIN_DYNAMICS <= self.dynamics <= MAX_DYNAMICS:
            raise ValueError("Relative dynamics is out of range")

    def increment(self):
        self.validate()
        delta = np.eye(4)
        axis = np.eye(3)[self.axis % 3]
        if self.axis < 3:
            delta[:3, 3] = axis * (self.sign * self.step / 1000)
        else:
            delta[:3, :3] = Rotation.from_rotvec(axis * np.deg2rad(self.sign * self.step)).as_matrix()
        return delta

    def target(self, measured):
        return compose_jog(measured, self.increment(), self.frame == "Tool")

    def describe(self):
        unit = "mm" if self.axis < 3 else "°"
        return f"{AXES[self.axis]} {self.sign * self.step:+g} {unit} · {self.frame} · {self.dynamics:g}"


@dataclass(frozen=True)
class VelocityJog:
    axis: int
    sign: int
    speed: float
    frame: str
    dynamics: float

    def validate(self):
        if self.axis not in range(6) or self.sign not in (-1, 1):
            raise ValueError("Invalid jog axis or direction")
        maximum = MAX_TRANSLATION_MM_S if self.axis < 3 else MAX_ROTATION_DEG_S
        if not 0 < self.speed <= maximum or self.frame not in ("Base", "Tool"):
            raise ValueError("Invalid jog speed or reference frame")
        if not MIN_DYNAMICS <= self.dynamics <= MAX_DYNAMICS:
            raise ValueError("Relative dynamics is out of range")

    def velocity(self):
        self.validate()
        velocity = np.zeros(6)
        speed = self.speed / 1000 if self.axis < 3 else np.deg2rad(self.speed)
        velocity[self.axis] = self.sign * speed
        return tuple(velocity.tolist())

    def target(self, measured, duration):
        return Jog(self.axis, self.sign, self.speed * duration, self.frame, self.dynamics).target(measured)

    def describe(self):
        unit = "mm/s" if self.axis < 3 else "°/s"
        return f"{AXES[self.axis]} {self.sign * self.speed:+g} {unit} · {self.frame}"


@dataclass(frozen=True)
class Home:
    # Starting configuration in libfranka's generate_joint_position_motion.cpp.
    joints = (0.0, -np.pi / 4, 0.0, -3 * np.pi / 4, 0.0, np.pi / 2, np.pi / 4)
    translation_mm_s: float = 0.1
    rotation_deg_s: float = 0.1

    @property
    def dynamics(self):
        self.validate()
        fraction = min(
            (self.translation_mm_s - 0.1) / (MAX_TRANSLATION_MM_S - 0.1),
            (self.rotation_deg_s - 0.1) / (MAX_ROTATION_DEG_S - 0.1),
        )
        return MIN_DYNAMICS + fraction * (MAX_DYNAMICS - MIN_DYNAMICS)

    def validate(self):
        finite_array(self.joints, (7,))
        if not (0.1 <= self.translation_mm_s <= MAX_TRANSLATION_MM_S
                and 0.1 <= self.rotation_deg_s <= MAX_ROTATION_DEG_S):
            raise ValueError("Home speed is outside the slider range")

    def describe(self):
        return "Home"


@dataclass(frozen=True)
class Workspace:
    lower: np.ndarray
    upper: np.ndarray

    @classmethod
    def load(cls, path):
        with path.open("rb") as file:
            data = tomllib.load(file)
        if set(data) != {"min_m", "max_m"}:
            raise ValueError("Workspace TOML must contain min_m and max_m")
        return cls.from_bounds(data["min_m"], data["max_m"])

    @classmethod
    def from_bounds(cls, lower, upper):
        for values in (lower, upper):
            if not isinstance(values, list) or any(type(v) not in (int, float) for v in values):
                raise ValueError("Workspace limits must each be three numbers in metres")
        lower = finite_array(lower, (3,))
        upper = finite_array(upper, (3,))
        if not np.all(lower < upper):
            raise ValueError("Workspace minima must be below maxima on all three axes")
        return cls(lower, upper)

    def contains(self, pose):
        xyz = pose[:3, 3]
        return bool(np.all((self.lower <= xyz) & (xyz <= self.upper)))


class Fr3Model:
    """Map the seven physical arm angles by name and the Hand's mimic joint by width."""

    def __init__(self, hand, meshes=False):
        self.hand = hand
        path = ASSETS / ("fr3.urdf" if hand else "fr3-arm.urdf")
        self.urdf = URDF.load(path, mesh_dir=str(ASSETS), load_meshes=meshes)
        self.names = tuple(self.urdf.actuated_joint_names)
        expected = set(ARM_JOINTS) | ({FINGER_JOINTS[0]} if hand else set())
        if set(self.names) != expected:
            raise ValueError(f"Unexpected FR3 actuated joints {self.names}")
        if hand:
            first, second = (self.urdf.joint_map[name] for name in FINGER_JOINTS)
            mimic = second.mimic
            if (mimic.joint, mimic.multiplier, mimic.offset) != (FINGER_JOINTS[0], 1.0, 0.0):
                raise ValueError("Unexpected FR3 finger mimic joint")
            self.max_width = 2 * first.limit.upper
        self.ee = HAND_TCP if hand else FLANGE
        self.nominal_offset = self.urdf.get_transform(self.ee, FLANGE)

    def configuration(self, q, width=None):
        joints = dict(zip(ARM_JOINTS, q, strict=True))
        if self.hand:
            # yourdfpy sets finger 2 through URDF mimic; each finger travels half the gap.
            joints[FINGER_JOINTS[0]] = (self.max_width if width is None else width) / 2
        return np.array([joints[name] for name in self.names])

    def flange_pose(self):
        return self.urdf.get_transform(FLANGE, BASE)

    def fk(self, q):
        self.urdf.update_cfg(self.configuration(q))
        return self.flange_pose() @ self.nominal_offset


def pose_error(actual, expected):
    translation = np.linalg.norm(actual[:3, 3] - expected[:3, 3])
    difference = expected[:3, :3].T @ actual[:3, :3]
    angle = Rotation.from_matrix(difference).magnitude()
    return float(translation), float(angle)
