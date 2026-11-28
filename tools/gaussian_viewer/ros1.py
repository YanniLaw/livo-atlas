"""Noetic transport for the Gaussian viewer."""

import rospy

from livo_atlas.msg import GaussianView, GaussianViewRequest, KeyframeTrajectory

from .messages import REQUEST_TOPIC, TRAJECTORY_TOPIC, VIEW_TOPIC, fill_request


def remove_ros_args(argv):
    return rospy.myargv(argv=argv)


class Transport:
    def __init__(self):
        self._publisher = None
        self._subscribers = []
        try:
            rospy.init_node('gaussian_viewer', disable_signals=True)
        except rospy.ROSException as error:
            raise RuntimeError(str(error)) from error

    def bind(self, receive_trajectory, receive_reply):
        self._publisher = rospy.Publisher(REQUEST_TOPIC, GaussianViewRequest, queue_size=1)
        self._subscribers.append(rospy.Subscriber(
            TRAJECTORY_TOPIC, KeyframeTrajectory, receive_trajectory, queue_size=1))
        self._subscribers.append(rospy.Subscriber(
            VIEW_TOPIC, GaussianView, receive_reply, queue_size=1, buff_size=4 * 1024 * 1024))

    def poll(self):
        pass  # rospy delivers its receive callbacks on background threads.

    def ok(self):
        return not rospy.is_shutdown()

    def has_subscriber(self):
        return self._publisher.get_num_connections() > 0

    def publish(self, request, calibration):
        try:
            self._publisher.publish(fill_request(GaussianViewRequest(), request, calibration))
        except rospy.ROSException as error:
            raise RuntimeError(str(error)) from error

    def close(self):
        for subscriber in self._subscribers:
            subscriber.unregister()
        if self._publisher is not None:
            self._publisher.unregister()
        rospy.signal_shutdown('Gaussian viewer closed')
