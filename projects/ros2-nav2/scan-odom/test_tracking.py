import math
import unittest

from tracking import PositionWindow, current, grid_id, verify, with_position


class Sequence:
    def __init__(self, *items):
        self.items = iter(items)

    def read(self, since=None):
        return next(self.items)


class TestTracking(unittest.TestCase):
    def setUp(self):
        self.grid = dict(w=1,h=1,r=.05,origin=[0.,0.],cells=[254])
        self.window = PositionWindow(self.grid)
        self.data = dict(status='tracking', mode='recording', sampled=1., transformed=.9,
                         pose=[1., 2., -1.], window='a', steady=True, frames=10,
                         points=[[3.,3.]], mapId=self.window.map_id)

    def test_identity(self):
        self.assertEqual(grid_id(dict(reversed(list(self.grid.items())))), self.window.map_id)
        for k,v in [('origin',[.05,0.]), ('cells',[205]), ('r',.1)]:
            wrong = grid_id(dict(self.grid, **{k:v}))
            result = verify(self.data, wrong, 'recording', 1.1)
            self.assertEqual(result, {'status':'wrong_map'})

    def test_different_mode(self):
        self.assertEqual(verify(self.data, self.window.map_id, 'live', 1.1),
                         {'status':'wrong_mode'})

    def test_timing(self):
        for t,tf,expected in [(1.01,.9,'tracking'),(.99,.9,'stale'),(1.451,.9,'stale'),
                              (1.1,1.11,'lost'),(1.1,-.71,'lost')]:
            result = verify(dict(self.data,transformed=tf), self.window.map_id, 'recording', t)
            self.assertEqual(result['status'],expected)
            self.assertEqual('pose' in result,expected=='tracking')

    def test_invalid(self):
        self.assertEqual(verify(dict(self.data,pose=[0.,1.,math.nan]),
                                self.window.map_id,'recording',1.1),dict(status='invalid'))

    def test_small_noise_and_heading_wrap(self):
        for i in range(18):
            meta = self.window.update(i/10, i/10, [.0005*i,0,179.6 if i%2 else -179.8])
            self.assertEqual(meta['steady'], i>=15)
        self.assertEqual(self.window.number, 1)

    def test_return_to_origin_does_not_revive_route(self):
        first = self.window.update(.1,.1,[0,0,0])
        for i in range(2,20):
            self.window.update(i/10,i/10,[.016 if i==2 else 0,0,0])
        last = self.window.update(2.,2.,[0,0,0])
        self.assertNotEqual(first['window'],last['window'])
        self.assertTrue(last['steady'])

    def test_brief_pause_does_not_authorize_a_new_route(self):
        for i in range(30):
            position = .006*min(i,8) + .006*max(0, i-18)
            data = self.window.update(i/10, i/10, [position,0,0])
            self.assertFalse(data['steady'])
        for i in range(30,48):
            data = self.window.update(i/10,i/10,[position,0,0])
        self.assertTrue(data['steady'])

    def test_rotation_reconnect_and_restart(self):
        for i in range(17):
            first = self.window.update(i/10,i/10,[0,0,0])
        self.assertTrue(first['steady'])
        second = self.window.update(1.7,1.7,[0,0,1.51])
        third = self.window.update(2.3,2.3,[0,0,1.51])
        fourth = PositionWindow(self.grid).update(2.3,2.3,[0,0,1.51])
        self.assertEqual(len({s['window'] for s in (first,second,third,fourth)}),4)

    def test_same_frame_after_restart_needs_new_window(self):
        # Replay can reach frame 20 twice with the same map, pose and target.
        def settled(t):
            session = PositionWindow(self.grid)
            for frame in range(1, 21):
                stamp = t+frame/10
                info = session.update(stamp, stamp, [0., 0., 0.])
            return dict(self.data, **info, frames=frame, pose=[0., 0., 0.])

        old, new = settled(0.), settled(40.)
        self.assertTrue(old['steady'] and new['steady'])
        self.assertEqual(old['frames'], new['frames'])
        self.assertNotEqual(old['window'], new['window'])
        goal = [.25, 0.]
        for state in (dict(status='offline'), new):
            denied = with_position(Sequence(state), old['window'], self.fail, goal)
            self.assertIn('error', denied)
            self.assertNotIn('points', denied)

        def plan(start):
            return dict(points=[start[:2], goal])

        late = with_position(Sequence(old, new), old['window'], plan, goal)
        self.assertIn('error', late)
        self.assertNotIn('points', late)
        accepted = with_position(Sequence(new, new), new['window'], plan, goal)
        self.assertEqual(accepted['window'], new['window'])
        self.assertEqual(accepted['points'][-1], goal)

    def test_reject_unstable_or_stale_before_call(self):
        for data in (dict(status='lost'),dict(self.data,window='b'),dict(self.data,steady=False)):
            self.assertFalse(current(data,'a'))
            self.assertIn('error',with_position(Sequence(data),'a',self.fail,[1,0]))

    def test_recheck_after_result(self):
        for data in (dict(status='offline'),dict(self.data,window='b'),dict(self.data,frames=9)):
            result = with_position(Sequence(self.data,data),'a',lambda p:dict(points=[[0,0]]),[1,0])
            self.assertIn('error',result)
            self.assertNotIn('points',result)

    def test_dynamic_start(self):
        for x in [1.,1.25]:
            data = dict(self.data,pose=[x,0,0])
            result = with_position(Sequence(data,dict(data,frames=11)),'a',
                                   lambda p:dict(points=[p[:2],[2.,0.]]),[2.,0.])
            self.assertEqual(result['points'][0], [x,0])
            self.assertEqual(result['checkedFrame'],11)
            self.assertEqual(result['frame'],10)
