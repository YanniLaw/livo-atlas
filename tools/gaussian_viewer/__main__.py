"""Run the Noetic Gaussian free-camera viewer."""

import argparse
from pathlib import Path
import signal
import sys
import threading
import time

import numpy as np
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication
import rospy
from tf.transformations import quaternion_from_matrix, quaternion_matrix

from livo_atlas.msg import GaussianView, GaussianViewRequest, KeyframeTrajectory

from .camera import load_calibration
from .controller import ViewerController
from .window import ViewerWindow


def _pose_matrix(pose):
    q = np.array([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
    position = np.array([pose.position.x, pose.position.y, pose.position.z])
    if (not np.isfinite(q).all() or not np.isfinite(position).all() or
            abs(q.dot(q) - 1.) > 1e-6):
        raise ValueError('Invalid keyframe trajectory pose')
    transform = quaternion_matrix(q)
    transform[:3, 3] = position
    return transform


class RosViewer:
    def __init__(self, calibration, interval_ms=250, focus_distance=4.0):
        self.controller = ViewerController(calibration, interval_ms, focus_distance)
        self.window = ViewerWindow()
        self.window.orbit.connect(self.controller.orbit)
        self.window.pan.connect(self.controller.pan)
        self.window.zoom.connect(self.controller.zoom)
        self.window.interaction_finished.connect(self.controller.finish_interaction)
        self.window.reset_requested.connect(self.controller.reset)
        self._lock = threading.Lock()
        self._pending_trajectory = None
        self._pending_reply = None
        self._shown = None
        self._stopped = False
        self._publisher = rospy.Publisher('gaussian_view/request', GaussianViewRequest, queue_size=1)
        self._trajectory_subscriber = rospy.Subscriber(
            '/keyframe_trajectory', KeyframeTrajectory, self._receive_trajectory, queue_size=1)
        self._reply_subscriber = rospy.Subscriber(
            'gaussian_view', GaussianView, self._receive_reply, queue_size=1, buff_size=4 * 1024 * 1024)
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

    def _update_trajectory(self, message):
        trajectory_id = (message.producer_id, message.revision, message.pose_version)
        if message.status != KeyframeTrajectory.READY:
            reason = message.error[:160] or f'Trajectory status {message.status}'
            self.controller.set_trajectory_unavailable(*trajectory_id, f'Trajectory unavailable  ·  {reason}')
            return
        if not message.keyframes:
            self.controller.set_trajectory_unavailable(*trajectory_id, 'Waiting for first keyframe')
            return
        try:
            latest = message.keyframes[-1]
            anchor_id = self.controller.anchor_id
            poses = {latest.id: _pose_matrix(latest.pose)}
            if anchor_id is not None and anchor_id != latest.id:
                anchor = next((item for item in message.keyframes if item.id == anchor_id), None)
                if anchor is not None:
                    poses[anchor.id] = _pose_matrix(anchor.pose)
        except ValueError as error:
            self.controller.set_trajectory_unavailable(*trajectory_id, str(error))
            return
        self.controller.update_trajectory(*trajectory_id, poses)

    def _publish(self, request):
        calibration = self.controller.calibration
        transform = request.parent_from_camera
        message = GaussianViewRequest()
        message.request_id, message.parent_frame = request.request_id, request.parent_frame
        message.width, message.height = calibration.width, calibration.height
        message.k = calibration.K.ravel().tolist()
        point = message.parent_from_camera.position
        point.x, point.y, point.z = transform[:3, 3].tolist()
        orientation = message.parent_from_camera.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = quaternion_from_matrix(transform).tolist()
        self._publisher.publish(message)

    def _tick(self):
        if rospy.is_shutdown():
            self.window.close()
            return
        with self._lock:
            trajectory, reply = self._pending_trajectory, self._pending_reply
            self._pending_trajectory = self._pending_reply = None
        if trajectory is not None:
            self._update_trajectory(trajectory)
        now = time.monotonic()
        if reply is not None:
            self.controller.accept_reply(reply, now)
        frame = self.controller.latest_frame
        if frame is not self._shown:
            self._shown = frame
            if frame is not None and frame.rgb:
                self.window.set_image(frame.rgb, frame.width, frame.height)
            else:
                self.window.clear_image()
        if self._publisher.get_num_connections():
            request = self.controller.take_request(now)
            if request is not None:
                try:
                    self._publish(request)
                except rospy.ROSException as error:
                    if rospy.is_shutdown():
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
        self._trajectory_subscriber.unregister()
        self._reply_subscriber.unregister()
        self._publisher.unregister()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', type=Path, required=True, help='Exported keyframes/dataset.yml')
    parser.add_argument('--interval-ms', type=int, default=250, help='Minimum interval between requests')
    parser.add_argument('--focus-distance', type=float, default=4.0, help='Initial orbit distance in meters')
    args = parser.parse_args(rospy.myargv()[1:])
    try:
        calibration = load_calibration(args.calibration)
        rospy.init_node('gaussian_viewer', disable_signals=True)
        application = QApplication([sys.argv[0]])
        viewer = RosViewer(calibration, args.interval_ms, args.focus_distance)
    except (OSError, ValueError, rospy.ROSException) as error:
        parser.exit(1, f'{type(error).__name__}: {error}\n')
    application.aboutToQuit.connect(viewer.stop)
    for name in (signal.SIGINT, signal.SIGTERM):
        signal.signal(name, lambda *_: application.quit())
    viewer.window.show()
    result = application.exec_()
    rospy.signal_shutdown('Gaussian viewer closed')
    return result


if __name__ == '__main__':
    sys.exit(main())
