"""Camera calibration and orbit controls for the Gaussian viewer."""

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

_MIN_DISTANCE = .25
_MAX_DISTANCE = 100.
_PITCH_LIMIT = math.radians(89.)


@dataclass(frozen=True)
class ViewerCalibration:
    width: int
    height: int
    K: np.ndarray
    body_from_camera: np.ndarray


def _projected_extrinsic(data):
    rotation = np.asarray(data["rotation"], dtype=np.float64).reshape(3, 3)
    translation = np.asarray(data["translation"], dtype=np.float64).reshape(3)
    # The keyframe exporter permits rounded input rotations to 1e-4.
    tolerance = 1e-4
    if (not np.isfinite(rotation).all() or not np.isfinite(translation).all()
            or np.max(np.abs(rotation)) > 1. + tolerance
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=tolerance, rtol=0.)
            or abs(np.linalg.det(rotation) - 1.) > tolerance):
        raise ValueError("Invalid dataset calibration extrinsic")

    left, _, right = np.linalg.svd(rotation)
    pose = np.eye(4)
    pose[:3, :3] = left @ right
    pose[:3, 3] = translation
    return pose


def load_calibration(path) -> ViewerCalibration:
    """Load the centered rectified pinhole calibration of a keyframe dataset."""
    text = Path(path).read_text(encoding="utf-8")
    if text.startswith("%YAML:1.0\n"):
        text = text.split("\n", 1)[1]
    try:
        data = yaml.safe_load(text)
        if (type(data["schema_version"]) is not int or data["schema_version"] != 1
                or data["calibration_id"] != "0"):
            raise ValueError("Unsupported keyframe dataset schema or calibration ID")
        camera = data["camera"]
        if camera["model"] != "Pinhole":
            raise ValueError("The Gaussian viewer requires a Pinhole calibration")
        width, height = camera["width"], camera["height"]
        scale = float(camera["scale"])
        if (type(width) is not int or type(height) is not int
                or width <= 0 or height <= 0 or not math.isfinite(scale) or scale <= 0):
            raise ValueError("Invalid dataset camera dimensions or scale")
        width, height = int(width * scale), int(height * scale)
        if width <= 0 or height <= 0 or width * height > 1_000_000:
            raise ValueError("Scaled image dimensions exceed the Gaussian view budget")

        fx, fy = (float(camera[key]) * scale for key in ("fx", "fy"))
        min_focal = float(np.nextafter(np.float32(0.), np.float32(1.))) / 2.
        max_focal = np.finfo(np.float32).max
        if not all(min_focal < focal <= max_focal for focal in (fx, fy)):
            raise ValueError("Invalid dataset camera focal lengths")
        K = np.array([[fx, 0., (width - 1) * .5],
                      [0., fy, (height - 1) * .5],
                      [0., 0., 1.]])
        body_from_lidar = _projected_extrinsic(data["imu_from_lidar"])
        camera_from_lidar = _projected_extrinsic(data["camera_from_lidar"])
    except (KeyError, TypeError, OverflowError, yaml.YAMLError) as error:
        raise ValueError(f"Malformed keyframe calibration: {path}") from error

    body_from_camera = body_from_lidar @ np.linalg.inv(camera_from_lidar)
    if not np.isfinite(body_from_camera).all():
        raise ValueError("Invalid body-from-camera calibration")
    return ViewerCalibration(width, height, K, body_from_camera)


class OrbitCamera:
    """Keep a virtual camera in anchor optical coordinates, with +Z forward."""

    def __init__(self, focus_distance=4.0):
        if not _MIN_DISTANCE <= focus_distance <= _MAX_DISTANCE:
            raise ValueError("Focus distance is outside the orbit limits")
        self._focus_distance = float(focus_distance)
        self.reset()

    def reset(self):
        self._pivot = np.array([0., 0., self._focus_distance])
        self._distance = self._focus_distance
        self._yaw = 0.
        self._pitch = 0.

    def orbit(self, dx, dy):
        """Rotate about the focus, with deltas expressed as image fractions."""
        if not math.isfinite(dx) or not math.isfinite(dy):
            raise ValueError("Orbit deltas must be finite")
        turn = math.pi * math.remainder(dx, 2.)
        self._yaw = math.remainder(self._yaw + turn, 2. * math.pi)
        pitch = self._pitch - dy * math.pi
        self._pitch = max(-_PITCH_LIMIT, min(pitch, _PITCH_LIMIT))

    def pan(self, dx, dy, fx_over_width, fy_over_height):
        """Move the camera and focus together in the current image axes."""
        if (not all(math.isfinite(value) for value in (dx, dy, fx_over_width, fy_over_height))
                or fx_over_width <= 0. or fy_over_height <= 0.):
            raise ValueError("Pan requires finite deltas and positive focal ratios")
        camera_offset = np.array([dx / fx_over_width, dy / fy_over_height, 0.])
        with np.errstate(invalid="ignore", over="ignore"):
            pivot = self._pivot - self._distance * (self._rotation() @ camera_offset)
        if not np.isfinite(pivot).all():
            raise ValueError("Pan exceeded the numeric camera range")
        self._pivot = pivot

    def zoom(self, steps):
        """Dolly toward the focus for positive wheel steps."""
        if not math.isfinite(steps):
            raise ValueError("Zoom steps must be finite")
        if steps == 0.:
            return
        distance_log = math.log(self._distance) - steps * math.log(1.2)
        if distance_log <= math.log(_MIN_DISTANCE):
            self._distance = _MIN_DISTANCE
        elif distance_log >= math.log(_MAX_DISTANCE):
            self._distance = _MAX_DISTANCE
        else:
            self._distance = math.exp(distance_log)

    def parent_from_camera(self, parent_from_anchor_camera) -> np.ndarray:
        anchor = np.asarray(parent_from_anchor_camera, dtype=np.float64)
        if anchor.shape != (4, 4) or not np.isfinite(anchor).all():
            raise ValueError("Invalid camera anchor")
        offset = np.eye(4)
        offset[:3, :3] = rotation = self._rotation()
        offset[:3, 3] = self._pivot - self._distance * rotation[:, 2]
        return anchor @ offset

    def _rotation(self):
        yaw_sin, yaw_cos = math.sin(self._yaw), math.cos(self._yaw)
        pitch_sin, pitch_cos = math.sin(self._pitch), math.cos(self._pitch)
        return np.array([[yaw_cos, yaw_sin * pitch_sin, yaw_sin * pitch_cos],
                         [0., pitch_cos, -pitch_sin],
                         [-yaw_sin, yaw_cos * pitch_sin, yaw_cos * pitch_cos]])
