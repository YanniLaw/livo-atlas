"""ROS-independent request pacing and anchor-relative camera state."""

from collections import OrderedDict
from dataclasses import dataclass, replace
import time

import numpy as np

from .camera import OrbitCamera


_MAX_TRACKED_REQUESTS = 32
_IDLE_REFRESH_SECONDS = 1.0
_INTERACTION_RETRY_SECONDS = .5


@dataclass(frozen=True)
class ViewRequest:
    request_id: int
    pose_version: int
    parent_frame: str
    parent_from_camera: np.ndarray
    sent_at: float
    retry_of: int = 0


@dataclass(frozen=True)
class ViewFrame:
    request_id: int
    map_sequence: int
    pose_version: int
    parent_frame: str
    width: int
    height: int
    rgb: bytes
    latency_seconds: float


class ViewerController:
    def __init__(self, calibration, interval_ms=250, focus_distance=4., *, first_request_id=None):
        if not 250 <= interval_ms <= 60_000:
            raise ValueError('Request interval must be between 250 and 60,000 ms')
        self.calibration = calibration
        self.interval_seconds = interval_ms / 1000.
        self.camera = OrbitCamera(focus_distance)
        self.anchor_id = None
        self.pose_version = None
        self.latest_frame = None
        self.last_request = None
        self._last_regular_sent_at = None
        self._producer = None
        self._revision = 0
        self._trajectory_error = None
        self._poses = {}
        self._dirty = False
        self._final_view_pending = False
        self._retry_request = None
        self._retry_expired = False
        self._next_id = time.monotonic_ns() if first_request_id is None else first_request_id
        self._sent = OrderedDict()

    def _is_new_trajectory(self, producer, revision, version):
        return bool(producer) and (producer != self._producer or
                                   (revision > self._revision and version >= self.pose_version))

    def update_trajectory(self, producer, revision, version, parent_from_body):
        if not parent_from_body or not self._is_new_trajectory(producer, revision, version):
            return False
        restarted = producer != self._producer
        old_anchor = self._poses.get(self.anchor_id)
        changed = version != self.pose_version
        self._producer = producer
        self._revision = revision
        self.pose_version = version
        self._trajectory_error = None
        self._poses = parent_from_body
        if restarted:
            self.latest_frame = None
        if restarted or self.anchor_id is None:
            self.reset()
        elif changed or not np.array_equal(old_anchor, self._poses.get(self.anchor_id)):
            self.cancel_interaction_retry()
            self._sent.clear()
            self._dirty = True
        return True

    def set_trajectory_unavailable(self, producer, revision, version, reason):
        if not self._is_new_trajectory(producer, revision, version):
            return False
        if producer != self._producer:
            self.anchor_id = None
            self.latest_frame = None
        self._producer = producer
        self._revision = revision
        self.pose_version = version
        self._trajectory_error = reason
        self._poses = {}
        self.cancel_interaction_retry()
        self._sent.clear()
        return True

    def orbit(self, dx, dy):
        self.cancel_interaction_retry()
        self.camera.orbit(dx, dy)
        self._dirty = True

    def pan(self, dx, dy):
        self.cancel_interaction_retry()
        K = self.calibration.K
        self.camera.pan(dx, dy, K[0, 0] / self.calibration.width, K[1, 1] / self.calibration.height)
        self._dirty = True

    def zoom(self, steps):
        self.cancel_interaction_retry()
        self.camera.zoom(steps)
        self._dirty = True

    def finish_interaction(self):
        self.cancel_interaction_retry()
        self._final_view_pending = True
        self._dirty = True

    def cancel_interaction_retry(self):
        self._final_view_pending = False
        self._retry_request = None
        self._retry_expired = False

    def notify_expired(self, request_id, pose_version):
        request = self._retry_request
        if (request is None or self._retry_expired or
                (request_id, pose_version) != (request.request_id, request.pose_version)):
            return False
        self._retry_expired = True
        return True

    def reset(self):
        self.cancel_interaction_retry()
        if not self._poses:
            return
        self.anchor_id = max(self._poses)
        self.camera.reset()
        self._sent.clear()
        self._dirty = True

    def take_request(self, now):
        anchor = self._poses.get(self.anchor_id)
        if anchor is None:
            return None
        if self.last_request is not None and now - self.last_request.sent_at < self.interval_seconds:
            return None
        idle_due = (self._last_regular_sent_at is None or
                    now - self._last_regular_sent_at >= _IDLE_REFRESH_SECONDS)
        retry = self._retry_request
        retry_due = (not idle_due and retry is not None and
                     (self._retry_expired or now - retry.sent_at >= _INTERACTION_RETRY_SECONDS))
        if not (self._dirty or idle_due or retry_due):
            return None
        if retry_due:
            request = replace(retry, request_id=self._next_id, sent_at=now, retry_of=retry.request_id)
            self._retry_request = None
        else:
            parent_from_anchor = anchor @ self.calibration.body_from_camera
            request = ViewRequest(
                self._next_id, self.pose_version, 'map' if self.pose_version else 'odom',
                self.camera.parent_from_camera(parent_from_anchor), now)
            self._last_regular_sent_at = now
            self._retry_request = request if self._final_view_pending else None
            self._final_view_pending = False
        self._retry_expired = False
        self._next_id += 1
        self.last_request = request
        self._dirty = False
        self._sent[request.request_id] = request
        if len(self._sent) > _MAX_TRACKED_REQUESTS:
            self._sent.popitem(last=False)
        return request

    def accept_reply(self, message, now):
        request = self._sent.get(message.request_id)
        if (request is None or message.pose_version != self.pose_version or
                message.pose_version != request.pose_version or message.parent_frame != request.parent_frame or
                message.map_sequence <= 0):
            return False
        latest = self.latest_frame
        if latest is not None and (message.request_id <= latest.request_id or
                                   message.map_sequence < latest.map_sequence):
            return False
        width, height = self.calibration.width, self.calibration.height
        image = message.image
        if (message.width, message.height) != (width, height):
            return False
        if len(message.submap_ids):
            if ((image.width, image.height, image.step, image.encoding) != (width, height, 3 * width, 'rgb8') or
                    len(image.data) != 3 * width * height):
                return False
        elif len(image.data) or image.width or image.height:
            return False
        self.latest_frame = ViewFrame(message.request_id, message.map_sequence, message.pose_version,
                                      message.parent_frame, width, height, bytes(image.data), now - request.sent_at)
        if self._retry_request is not None and message.request_id == self._retry_request.request_id:
            self.cancel_interaction_retry()
        while self._sent and next(iter(self._sent)) <= message.request_id:
            self._sent.popitem(last=False)
        return True

    def status_text(self):
        latest = self.latest_frame
        if self._trajectory_error is not None:
            status = self._trajectory_error
            if latest is not None and latest.rgb:
                status += f'  ·  Last image map {latest.map_sequence}  ·  pose {latest.pose_version}'
            return status
        if self.anchor_id is None:
            return 'Waiting for keyframe trajectory'
        if self.anchor_id not in self._poses:
            return f'Anchor {self.anchor_id} unavailable  ·  R to recenter'
        waiting = self._dirty or latest is None or latest.pose_version != self.pose_version
        if latest is None:
            return f'Waiting for image  ·  pose {self.pose_version}'
        if (self.last_request is not None and latest.request_id < self.last_request.request_id and
                latest.request_id != self.last_request.retry_of):
            waiting = True
        status = (f'Map {latest.map_sequence}  ·  pose {latest.pose_version}  ·  '
                  f'request {latest.request_id}  ·  {latest.latency_seconds * 1000:.0f} ms')
        if not latest.rgb:
            status += '  ·  Empty view'
        if waiting:
            status += f'  ·  Waiting for pose {self.pose_version}'
        return status
