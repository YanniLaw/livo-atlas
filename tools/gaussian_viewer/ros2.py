"""Humble transport for the Gaussian viewer."""

import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args

from livo_atlas.msg import GaussianView, GaussianViewRequest, KeyframeTrajectory

try:
    from livo_atlas.msg import GaussianViewExpiry
except ImportError:
    GaussianViewExpiry = None  # Older builds use the viewer's retry timer.

from .messages import EXPIRY_TOPIC, REQUEST_TOPIC, TRAJECTORY_TOPIC, VIEW_TOPIC, fill_request


class Transport:
    def __init__(self):
        self._context = Context()
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        try:
            self._node = rclpy.create_node('gaussian_viewer', context=self._context)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
        except Exception:
            rclpy.try_shutdown(context=self._context)
            raise

    def bind(self, receive_trajectory, receive_reply, receive_expiry):
        camera_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.VOLATILE)
        trajectory_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._publisher = self._node.create_publisher(GaussianViewRequest, REQUEST_TOPIC, camera_qos)
        self._node.create_subscription(
            KeyframeTrajectory, TRAJECTORY_TOPIC, receive_trajectory, trajectory_qos)
        self._node.create_subscription(GaussianView, VIEW_TOPIC, receive_reply, camera_qos)
        if GaussianViewExpiry is not None:
            self._node.create_subscription(GaussianViewExpiry, EXPIRY_TOPIC, receive_expiry, camera_qos)

    def poll(self):
        try:
            self._executor.spin_once(timeout_sec=0)
        except ExternalShutdownException:
            pass

    def ok(self):
        return self._context.ok()

    def has_subscriber(self):
        return self._publisher.get_subscription_count() > 0

    def publish(self, request, calibration):
        self._publisher.publish(fill_request(GaussianViewRequest(), request, calibration))

    def close(self):
        self._executor.shutdown()
        self._node.destroy_node()
        rclpy.try_shutdown(context=self._context)
