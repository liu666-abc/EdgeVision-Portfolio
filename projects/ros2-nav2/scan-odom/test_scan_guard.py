"""Map-frame path preview checks with synthetic data only. No ROS required."""
import math
import unittest

from tracking import scan_error, with_position


class Feed:
    def __init__(self, *states):
        self.states = iter(states)

    def read(self, since=None):
        return next(self.states)


def state(frame, **fields):
    return dict(dict(status='tracking', mode='live', window='one', frames=frame,
                     steady=True, pose=[0, 0, 0], points=[[2, 2]]), **fields)


class TestScanGuard(unittest.TestCase):
    def test_front_panel_and_rear_corner_can_each_veto(self):
        # Synthetic points in a local frame. The start cap extends behind the sensor.
        path = [[0, 0], [.2, 0], [.4, 0]]
        front, rear, distant = [.39, .03], [-.07, -.22], [-.12, -.22]
        for returns, blocked in [([front, rear], True), ([front], True),
                                 ([rear], True), ([distant], False)]:
            with self.subTest(returns=returns):
                feed = Feed(state(1, points=returns), state(2))
                result = with_position(feed, 'one', lambda p: dict(points=path), path[-1])
                if blocked:
                    self.assertEqual(result['rejectedFrame'], 1)
                    self.assertNotIn('points', result)
                else:
                    self.assertEqual(result['points'], path)

    def test_interior_hit_and_tangent(self):
        for y, hit in [(.244, True), (-.245, True), (.246, False)]:
            error = scan_error(state(1, points=[[.5, y]]), [0, 0], [[0, 0], [1, 0]], [1, 0])
            self.assertEqual(bool(error), hit)

    def test_bend_is_not_a_chord(self):
        path = [[0, 0], [0, 1], [1, 1]]
        self.assertIsNone(scan_error(state(1, points=[[.5, .5]]), [0, 0], path, [1, 1]))
        self.assertTrue(scan_error(state(1, points=[[.1, .8]]), [0, 0], path, [1, 1]))

    def test_duplicate_vertices_and_both_connectors(self):
        path = [[.06, 0], [.06, 0], [.95, 0]]
        for x, hit in [(-.245, True), (-.246, False), (1.245, True), (1.246, False)]:
            error = scan_error(state(1, points=[[x, 0]]), [0, 0], path, [1, 0])
            self.assertEqual(bool(error), hit)

    def test_diagonal_in_negative_coordinates(self):
        path = [[0, 0], [-1, -1]]
        for d, hit in [(.245, True), (.246, False)]:
            p = [-.5+d/math.sqrt(2), -.5-d/math.sqrt(2)]
            self.assertEqual(bool(scan_error(state(1, points=[p]), [0, 0], path, path[-1])), hit)

    def test_invalid_or_missing_data(self):
        for points in (None, [], [[True, 0]], [[math.inf, 1]], [[.2]], [[0, 'nan']]):
            self.assertIsNotNone(scan_error(state(1, points=points), [0, 0], [[0, 0], [1, 0]], [1, 0]))
        self.assertIsNotNone(scan_error(state(1), [0, 0], [[0, 0], [1, math.nan]], [1, 0]))

    def test_pose_only_exception_requires_recording_and_empty_returns(self):
        for mode, pts, error in [('live', [], True), ('recording', [], False),
                                 ('recording', [[.4, 0]], True)]:
            s = state(1, mode=mode, points=pts, poseOnly=True)
            self.assertEqual(bool(scan_error(s, [0, 0], [[0, 0], [1, 0]], [1, 0])), error)

    def test_conflict_in_either_frame_withholds_path(self):
        for bad in (1, 2):
            feed = Feed(*(state(i, points=[[.5, 0]] if i == bad else [[1, 1]]) for i in (1, 2)))
            result = with_position(feed, 'one', lambda p: dict(points=[[0, 0], [1, 0]]), [1, 0])
            self.assertNotIn('points', result)
            self.assertEqual(result['rejectedFrame'], bad)

    def test_pose_only_switch(self):
        feed = Feed(state(1, mode='recording', poseOnly=True, points=[]), state(2, mode='recording'))
        self.assertIn('error', with_position(feed, 'one', lambda p: dict(points=[[0, 0], [1, 0]]), [1, 0]))

    def test_original_plan_error_survives(self):
        feed = Feed(state(1), state(2))
        self.assertEqual(with_position(feed, 'one', lambda p: dict(error='blocked'), [1, 0]),
                         dict(error='blocked'))

    def test_scan_between_two_valid_endpoints(self):
        after = state(3, missed=[state(2, points=[[.5, 0]])])
        result = with_position(Feed(state(1), after), 'one',
                               lambda p: dict(points=[[0, 0], [1, 0]]), [1, 0])
        self.assertEqual(result['rejectedFrame'], 2)
        self.assertNotIn('points', result)

    def test_gap_or_wrong_order_withholds_plan(self):
        for batch in ([], [state(3), state(2)], [state(2), state(2)], [state(2)]):
            result = with_position(Feed(state(1), state(4, missed=batch)), 'one',
                                   lambda p: dict(points=[[0, 0], [1, 0]]), [1, 0])
            self.assertIn('error', result)

    def test_complete_batch_can_pass(self):
        after = state(6, missed=[state(i) for i in range(2, 6)])
        result = with_position(Feed(state(1), after), 'one',
                               lambda p: dict(points=[[0, 0], [1, 0]]), [1, 0])
        self.assertEqual(result['checkedFrame'], 6)
