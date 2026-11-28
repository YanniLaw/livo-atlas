from types import SimpleNamespace
import unittest

import numpy as np

from tools.gaussian_viewer.controller import ViewerController


def pose(x=0, y=0):
    result = np.eye(4)
    result[:3, 3] = [x, y, 0]
    return result


class ViewerControllerTest(unittest.TestCase):
    def setUp(self):
        self.calibration = SimpleNamespace(width=8, height=6, body_from_camera=pose(.1),
                                           K=np.array([[4., 0, 3.5], [0, 4., 2.5], [0, 0, 1]]))
        self.viewer = ViewerController(self.calibration, interval_ms=250, first_request_id=10)
        self.assertTrue(self.viewer.update_trajectory('first', 1, 0, {4: pose(1), 5: pose(2)}))

    def reply(self, request, sequence=4, version=None, *, empty=False):
        version = request.pose_version if version is None else version
        image = SimpleNamespace(width=0 if empty else 8, height=0 if empty else 6,
                                step=0 if empty else 24, encoding='' if empty else 'rgb8',
                                data=b'' if empty else bytes(8 * 6 * 3))
        return SimpleNamespace(request_id=request.request_id, pose_version=version,
                               map_sequence=sequence, parent_frame=request.parent_frame,
                               width=8, height=6, image=image, submap_ids=[] if empty else [0])

    def test_rate_limit_sends_the_final_released_pose(self):
        first = self.viewer.take_request(1.0)
        self.assertEqual(first.request_id, 10)
        self.viewer.orbit(.05, -.08)
        self.assertIsNone(self.viewer.take_request(1.10))
        self.viewer.pan(.10, -.08)
        self.viewer.finish_interaction()
        self.assertIsNone(self.viewer.take_request(1.24))
        final = self.viewer.take_request(1.25)
        self.assertEqual(final.request_id, 11)
        self.assertFalse(np.array_equal(first.parent_from_camera, final.parent_from_camera))
        self.assertIsNone(self.viewer.take_request(1.74))
        retry = self.viewer.take_request(1.75)
        self.assertEqual((retry.request_id, retry.retry_of), (12, final.request_id))
        self.assertEqual(retry.pose_version, final.pose_version)
        np.testing.assert_array_equal(retry.parent_from_camera, final.parent_from_camera)
        self.assertIsNone(self.viewer.take_request(2.24))
        refreshed = self.viewer.take_request(2.25)
        self.assertEqual(refreshed.retry_of, 0)
        np.testing.assert_array_equal(refreshed.parent_from_camera, final.parent_from_camera)

    def test_waits_for_the_configured_interval_before_retrying(self):
        self.viewer = ViewerController(self.calibration, interval_ms=750, first_request_id=10)
        self.viewer.update_trajectory('first', 1, 0, {5: pose(2)})
        self.viewer.finish_interaction()
        final = self.viewer.take_request(2.)
        self.assertIsNone(self.viewer.take_request(2.5))
        retry = self.viewer.take_request(2.75)
        self.assertEqual(retry.retry_of, final.request_id)
        self.assertIsNone(self.viewer.take_request(3.49))
        self.assertEqual(self.viewer.take_request(3.5).retry_of, 0)

    def test_expiry_advances_one_retry_within_the_existing_send_interval(self):
        self.viewer.finish_interaction()
        final = self.viewer.take_request(2.)
        self.assertFalse(self.viewer.notify_expired(final.request_id + 1, final.pose_version))
        self.assertFalse(self.viewer.notify_expired(final.request_id, final.pose_version + 1))
        self.assertIsNone(self.viewer.take_request(2.24))

        self.assertTrue(self.viewer.notify_expired(final.request_id, final.pose_version))
        self.assertFalse(self.viewer.notify_expired(final.request_id, final.pose_version))
        self.assertIsNone(self.viewer.take_request(2.24))
        retry = self.viewer.take_request(2.25)
        self.assertEqual(retry.retry_of, final.request_id)
        np.testing.assert_array_equal(retry.parent_from_camera, final.parent_from_camera)
        self.assertFalse(self.viewer.notify_expired(final.request_id, final.pose_version))
        self.assertFalse(self.viewer.notify_expired(retry.request_id, retry.pose_version))
        self.assertIsNone(self.viewer.take_request(2.75))
        self.assertEqual(self.viewer.take_request(3.).retry_of, 0)

    def test_expiry_does_not_resume_a_cancelled_final_request(self):
        self.viewer.finish_interaction()
        final = self.viewer.take_request(2.)
        self.assertTrue(self.viewer.notify_expired(final.request_id, final.pose_version))
        self.viewer.cancel_interaction_retry()
        self.assertFalse(self.viewer.notify_expired(final.request_id, final.pose_version))
        self.assertIsNone(self.viewer.take_request(2.25))

    def test_expired_retry_uses_the_ordinary_refresh_when_the_timer_is_late(self):
        self.viewer.finish_interaction()
        self.viewer.take_request(2.)
        self.assertEqual(self.viewer.take_request(3.1).retry_of, 0)
        self.assertIsNone(self.viewer.take_request(3.6))

    def test_matching_empty_view_completes_the_request(self):
        self.viewer.finish_interaction()
        final = self.viewer.take_request(2.)
        self.assertTrue(self.viewer.accept_reply(self.reply(final, empty=True), 2.5))
        self.assertIsNone(self.viewer.take_request(2.5))
        self.assertEqual(self.viewer.take_request(3.).retry_of, 0)

    def test_old_or_invalid_reply_leaves_retry_pending_and_late_final_can_display(self):
        drag = self.viewer.take_request(2.)
        self.viewer.zoom(1)
        self.viewer.finish_interaction()
        final = self.viewer.take_request(2.25)
        self.assertTrue(self.viewer.accept_reply(self.reply(drag), 2.5))
        self.assertFalse(self.viewer.accept_reply(self.reply(final, version=1), 2.6))
        retry = self.viewer.take_request(2.75)
        self.assertEqual(retry.retry_of, final.request_id)
        self.assertTrue(self.viewer.accept_reply(self.reply(final), 2.8))
        self.assertNotIn('Waiting', self.viewer.status_text())
        self.assertTrue(self.viewer.accept_reply(self.reply(retry), 2.9))
        self.assertFalse(self.viewer.accept_reply(self.reply(final), 3.))

    def test_new_press_cancels_wait_before_the_pointer_moves(self):
        self.viewer.finish_interaction()
        self.viewer.take_request(2.)
        self.viewer.cancel_interaction_retry()
        self.assertIsNone(self.viewer.take_request(2.5))
        self.viewer.pan(.1, .2)
        self.assertEqual(self.viewer.take_request(2.6).retry_of, 0)

    def test_rebind_keeps_the_anchor_and_local_camera_across_a_loop(self):
        self.viewer.orbit(.06, .1)
        self.viewer.zoom(2.)
        self.viewer.finish_interaction()
        first = self.viewer.take_request(3.0)
        self.assertTrue(self.viewer.update_trajectory('first', 2, 1, {5: pose(6, 3), 9: pose(12)}))
        self.assertEqual(self.viewer.anchor_id, 5)
        second = self.viewer.take_request(3.25)
        self.assertEqual((second.parent_frame, second.pose_version), ('map', 1))
        np.testing.assert_allclose(np.linalg.inv(pose(2.1)) @ first.parent_from_camera,
                                   np.linalg.inv(pose(6.1, 3)) @ second.parent_from_camera)
        self.assertFalse(self.viewer.accept_reply(self.reply(first), 3.3))
        self.assertIsNone(self.viewer.take_request(3.75))
        self.assertTrue(self.viewer.accept_reply(self.reply(second), 3.8))
        self.assertEqual(self.viewer.latest_frame.pose_version, 1)

    def test_unobserved_version_and_nonmonotonic_replies_are_dropped(self):
        first = self.viewer.take_request(5)
        self.assertFalse(self.viewer.accept_reply(self.reply(first, version=1), 5.1))
        self.assertTrue(self.viewer.accept_reply(self.reply(first), 5.2))
        self.viewer.zoom(-1)
        second = self.viewer.take_request(5.25)
        self.assertFalse(self.viewer.accept_reply(self.reply(second, sequence=3), 5.3))
        self.assertFalse(self.viewer.accept_reply(self.reply(first), 5.4))
        self.assertTrue(self.viewer.accept_reply(self.reply(second, sequence=5, empty=True), 5.5))
        self.assertEqual(self.viewer.latest_frame.rgb, b'')

    def test_reset_and_restart_reanchor_without_accepting_old_images(self):
        first = self.viewer.take_request(7.)
        self.assertTrue(self.viewer.update_trajectory('first', 2, 0, {5: pose(2), 8: pose(8)}))
        self.assertEqual(self.viewer.anchor_id, 5)
        self.viewer.reset()
        self.assertEqual(self.viewer.anchor_id, 8)
        self.assertFalse(self.viewer.accept_reply(self.reply(first), 7.1))
        second = self.viewer.take_request(7.25)
        np.testing.assert_allclose(second.parent_from_camera, pose(8.1))
        self.assertTrue(self.viewer.update_trajectory('second', 1, 0, {0: pose(3)}))
        self.assertEqual(self.viewer.anchor_id, 0)
        self.assertFalse(self.viewer.accept_reply(self.reply(second), 7.4))

    def test_unavailable_trajectory_pauses_requests_and_rebinds_when_ready(self):
        first = self.viewer.take_request(8.)
        self.assertTrue(self.viewer.accept_reply(self.reply(first), 8.1))
        self.viewer.finish_interaction()
        pending = self.viewer.take_request(8.25)
        self.assertTrue(self.viewer.set_trajectory_unavailable('first', 2, 0, 'Keyframe limit'))
        self.assertIsNone(self.viewer.take_request(8.5))
        self.assertFalse(self.viewer.accept_reply(self.reply(pending), 8.6))
        self.assertIn('Keyframe limit', self.viewer.status_text())
        self.assertIn('pose 0', self.viewer.status_text())
        self.assertFalse(self.viewer.update_trajectory('first', 1, 0, {5: pose(2)}))
        self.assertTrue(self.viewer.update_trajectory('first', 3, 1, {5: pose(4), 9: pose(9)}))
        self.assertEqual(self.viewer.anchor_id, 5)
        next_request = self.viewer.take_request(8.8)
        self.assertEqual(next_request.pose_version, 1)
        np.testing.assert_allclose(next_request.parent_from_camera, pose(4.1))

    def test_unavailable_new_producer_drops_old_frame_and_reanchors_on_ready(self):
        first = self.viewer.take_request(9.)
        self.assertTrue(self.viewer.accept_reply(self.reply(first), 9.1))
        self.assertTrue(self.viewer.set_trajectory_unavailable('second', 1, 0, 'Restarting'))
        self.assertIsNone(self.viewer.latest_frame)
        self.assertIsNone(self.viewer.take_request(9.3))
        self.assertTrue(self.viewer.update_trajectory('second', 2, 0, {2: pose(7)}))
        self.assertEqual(self.viewer.anchor_id, 2)
        np.testing.assert_allclose(self.viewer.take_request(9.4).parent_from_camera, pose(7.1))


if __name__ == '__main__':
    unittest.main()
