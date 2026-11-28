"""Pose and camera request conversion shared by both ROS versions."""

import numpy as np


TRAJECTORY_TOPIC = '/keyframe_trajectory'
REQUEST_TOPIC = 'gaussian_view/request'
VIEW_TOPIC = 'gaussian_view'
EXPIRY_TOPIC = 'gaussian_view/expired'


def pose_matrix(pose):
    orientation = pose.orientation
    quaternion = np.array([orientation.x, orientation.y, orientation.z, orientation.w],
                          dtype=np.float64)
    position = np.array([pose.position.x, pose.position.y, pose.position.z], dtype=np.float64)
    norm_squared = quaternion.dot(quaternion)
    if (not np.isfinite(quaternion).all() or not np.isfinite(position).all()
            or abs(norm_squared - 1.) > 1e-6):
        raise ValueError('Invalid keyframe trajectory pose')

    x, y, z, w = quaternion / np.sqrt(norm_squared)
    transform = np.eye(4)
    transform[:3, :3] = [
        [1. - 2. * (y*y + z*z), 2. * (x*y - z*w), 2. * (x*z + y*w)],
        [2. * (x*y + z*w), 1. - 2. * (x*x + z*z), 2. * (y*z - x*w)],
        [2. * (x*z - y*w), 2. * (y*z + x*w), 1. - 2. * (x*x + y*y)],
    ]
    transform[:3, 3] = position
    return transform


def _rotation_quaternion(rotation):
    trace = np.trace(rotation)
    if trace > 0.:
        quaternion = np.array([
            rotation[2, 1] - rotation[1, 2],
            rotation[0, 2] - rotation[2, 0],
            rotation[1, 0] - rotation[0, 1],
            1. + trace,
        ])
    else:
        # Near a half turn, use the largest spatial component to avoid cancellation.
        i = int(rotation.diagonal().argmax())
        j = (i + 1) % 3
        k = (i + 2) % 3
        quaternion = np.empty(4)
        quaternion[i] = 1. + rotation[i, i] - rotation[j, j] - rotation[k, k]
        quaternion[j] = rotation[i, j] + rotation[j, i]
        quaternion[k] = rotation[i, k] + rotation[k, i]
        quaternion[3] = rotation[k, j] - rotation[j, k]
    return quaternion / np.linalg.norm(quaternion)


def fill_request(message, request, calibration):
    message.request_id, message.parent_frame = request.request_id, request.parent_frame
    message.width, message.height = calibration.width, calibration.height
    message.k = np.asarray(calibration.K, dtype=np.float64).ravel().tolist()

    transform = request.parent_from_camera
    point = message.parent_from_camera.position
    point.x, point.y, point.z = transform[:3, 3].tolist()
    orientation = message.parent_from_camera.orientation
    orientation.x, orientation.y, orientation.z, orientation.w = (
        _rotation_quaternion(transform[:3, :3]).tolist())
    return message
