"""Run the Gaussian free-camera viewer in the sourced ROS environment."""

import argparse
import os
from pathlib import Path
import signal
import sys
import threading
import time

from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication

from .camera import load_calibration
from .controller import ViewerController
from .messages import pose_matrix
from .window import ViewerWindow


class Viewer:
    def __init__(self, transport, calibration, interval_ms=250, focus_distance=4.0):
        self._transport = transport
        self.controller = ViewerController(calibration, interval_ms, focus_distance)
        self.window = ViewerWindow()
        self.window.orbit.connect(self.controller.orbit)
        self.window.pan.connect(self.controller.pan)
        self.window.zoom.connect(self.controller.zoom)
        self.window.interaction_started.connect(self.controller.cancel_interaction_retry)
        self.window.interaction_finished.connect(self.controller.finish_interaction)
        self.window.reset_requested.connect(self.controller.reset)
        self._lock = threading.Lock()
        self._pending_trajectory = None
        self._pending_reply = None
        self._pending_expiry = None
        self._shown = None
        self._stopped = False
        self._transport.bind(self._receive_trajectory, self._receive_reply, self._receive_expiry)
        self._timer = QTimer(self.window)
        self._timer.timeout.connect(self._tick)
        self._timer.start(25)

    def _receive_trajectory(self, message):
        with self._lock:
            pending = self._pending_trajectory
            if (pending is None or pending.producer_id != message.producer_id or
                    pending.revision < message.revision):
                self._pending_trajectory = message

    def _receive_reply(self, message):
        with self._lock:
            if self._pending_reply is None or message.request_id > self._pending_reply.request_id:
                self._pending_reply = message

    def _receive_expiry(self, message):
        with self._lock:
            if self._pending_expiry is None or message.request_id > self._pending_expiry.request_id:
                self._pending_expiry = message

    def _update_trajectory(self, message):
        trajectory_id = (message.producer_id, message.revision, message.pose_version)
        if message.status != message.READY:
            reason = message.error[:160] or f'Trajectory status {message.status}'
            self.controller.set_trajectory_unavailable(*trajectory_id, f'Trajectory unavailable  ·  {reason}')
            return
        if not message.keyframes:
            self.controller.set_trajectory_unavailable(*trajectory_id, 'Waiting for first keyframe')
            return
        try:
            latest = message.keyframes[-1]
            anchor_id = self.controller.anchor_id
            poses = {latest.id: pose_matrix(latest.pose)}
            if anchor_id is not None and anchor_id != latest.id:
                anchor = next((item for item in message.keyframes if item.id == anchor_id), None)
                if anchor is not None:
                    poses[anchor.id] = pose_matrix(anchor.pose)
        except ValueError as error:
            self.controller.set_trajectory_unavailable(*trajectory_id, str(error))
            return
        self.controller.update_trajectory(*trajectory_id, poses)

    def _publish(self, request):
        self._transport.publish(request, self.controller.calibration)

    def _tick(self):
        if not self._transport.ok():
            self.window.close()
            return
        self._transport.poll()
        with self._lock:
            trajectory, reply = self._pending_trajectory, self._pending_reply
            expiry = self._pending_expiry
            self._pending_trajectory = self._pending_reply = self._pending_expiry = None
        if trajectory is not None:
            self._update_trajectory(trajectory)
        now = time.monotonic()
        if reply is not None:
            self.controller.accept_reply(reply, now)
        if expiry is not None:
            self.controller.notify_expired(expiry.request_id, expiry.pose_version)
        frame = self.controller.latest_frame
        if frame is not self._shown:
            self._shown = frame
            if frame is not None and frame.rgb:
                self.window.set_image(frame.rgb, frame.width, frame.height)
            else:
                self.window.clear_image()
        if self._transport.has_subscriber():
            request = self.controller.take_request(now)
            if request is not None:
                try:
                    self._publish(request)
                except RuntimeError as error:
                    if not self._transport.ok():
                        self.window.close()
                    else:
                        self.window.set_status(str(error))
                    return
            self.window.set_status(self.controller.status_text())
        else:
            self.window.set_status('Waiting for the Gaussian view request subscriber  ·  ' +
                                   self.controller.status_text())

    def stop(self):
        if self._stopped:
            return
        self._stopped = True
        self._timer.stop()
        self._transport.close()


def _transport_module():
    version = os.environ.get('ROS_VERSION', '1')
    if version == '1':
        from . import ros1 as transport
    elif version == '2':
        from . import ros2 as transport
    else:
        raise ValueError('ROS_VERSION must be 1 (Noetic) or 2 (Humble)')
    return transport


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', type=Path, required=True, help='Exported keyframes/dataset.yml')
    parser.add_argument('--interval-ms', type=int, default=250, help='Minimum interval between requests')
    parser.add_argument('--focus-distance', type=float, default=4.0, help='Initial orbit distance in meters')
    viewer = connection = None
    try:
        transport = _transport_module()
        args = parser.parse_args(transport.remove_ros_args(sys.argv)[1:])
        calibration = load_calibration(args.calibration)
        application = QApplication([sys.argv[0]])
        connection = transport.Transport()
        viewer = Viewer(connection, calibration, args.interval_ms, args.focus_distance)
        application.aboutToQuit.connect(viewer.stop)
        for name in (signal.SIGINT, signal.SIGTERM):
            signal.signal(name, lambda *_: application.quit())
        viewer.window.show()
        return application.exec_()
    except (ImportError, OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f'{type(error).__name__}: {error}\n')
    finally:
        if viewer is not None:
            viewer.stop()
        elif connection is not None:
            connection.close()


if __name__ == '__main__':
    sys.exit(main())
