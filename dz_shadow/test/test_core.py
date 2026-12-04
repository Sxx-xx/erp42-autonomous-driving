#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for the dz_shadow core (no ROS needed).

  python3 -m pytest dz_shadow/test/test_core.py -v        (or: python3 -m unittest dz_shadow/test/test_core.py)

The two tests requested for the field package:
  * test_yellow_trigger_computes_p0      : yellow onset with a leader at d/v = 3.33 s -> Stage 1 P0 from t50_params.yaml
  * test_fallback_commit_at_2s           : ambiguous P at every stage -> no early commit, commit at 2.0 s with P >= 0.5
plus leader selection / kinematics on a synthetic /object_info stream (no rosbag of the ERP42 stack exists) and the
phase sequencer / band trigger. Tests that need the real joblib models are skipped when the installed scikit-learn is
not the exported version (the same condition under which dz_decider.py refuses to start).
"""
import math
import os
import random
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))
CONFIG = os.path.join(HERE, '..', 'config')

from dz_shadow.geometry import StopLine, along_track, heading_from_points, stopline_from_waypoint  # noqa: E402
from dz_shadow.leader import LeaderTracker, Obj  # noqa: E402
from dz_shadow.models import T50Model, MLPSet, LEADS, sigmoid  # noqa: E402
from dz_shadow.decider import Trial, TRIAL_COLUMNS, V_STOP  # noqa: E402
from dz_shadow.spat_phase import PhaseSequencer, BandTrigger  # noqa: E402


def _sklearn_matches():
    try:
        import sklearn, yaml
        with open(os.path.join(CONFIG, 'mlp_dva.yaml')) as f:
            req = str(yaml.safe_load(f).get('sklearn'))
        return sklearn.__version__ == req
    except Exception:
        return False


class StubMLPs(object):
    """Deterministic stand-in for MLPSet: P(go) = f(lead) regardless of the inputs."""

    def __init__(self, table):
        self.table = table
        self.calls = []

    def p_go(self, lead, d, v, a):
        self.calls.append((lead, d, v, a))
        return self.table['%.1f' % lead]


def sample(t, d, v, a=0.0, g=15.0, valid=True, v_ego=6.0):
    return {'stamp': t, 'valid': valid, 'observed': valid, 'leader_id': 1 if valid else 0, 'd': d, 'v': v,
            'v_raw': v, 'a': a, 'a_raw': a, 'g': g, 'lat': 0.0, 'd_ego': d + g, 'v_ego': v_ego, 'age': 0.0,
            'n_objects': 1}


def run_trial(trial, leader_fn, t_end=3.0, dt=0.1, red_at=4.0):
    """Feed leader samples at 10 Hz and step the trial clock (sample stamps slightly before the clock)."""
    t = 0.0
    while t <= t_end + 1e-9:
        s = leader_fn(t)
        if s is not None:
            trial.on_leader(s)
        if t >= red_at:
            trial.on_signal('stop-And-Remain', 10.0, 100.0 + t)
        trial.step(100.0 + t + 0.05)
        t += dt
    return trial


class TestModels(unittest.TestCase):
    def test_t50_from_yaml(self):
        m = T50Model.load(os.path.join(CONFIG, 't50_params.yaml'))
        self.assertAlmostEqual(m.t50, 2.6739, places=3)
        self.assertAlmostEqual(m.p_go(2.6739 * 6.0, 6.0), 0.5, places=2)
        self.assertGreater(m.p_go(10.0, 6.0), 0.8)       # d/v = 1.67 s -> go (0.863)
        self.assertLess(m.p_go(40.0, 6.0), 0.1)          # d/v = 6.67 s -> stop
        self.assertEqual(m.p_go(20.0, 0.0), 0.0)         # stopped -> tt = inf
        self.assertEqual(m.tt(-1.0, 5.0), 0.0)           # crossed

    @unittest.skipUnless(_sklearn_matches(), 'installed scikit-learn is not the exported version')
    def test_joblib_models_load_and_predict(self):
        ms = MLPSet.load(CONFIG, backend='sklearn', version_policy='strict')
        for L in LEADS:
            p_close = ms.p_go(L, 5.0, 8.0, 1.0)
            p_far = ms.p_go(L, 30.0, 5.0, 0.0)
            self.assertTrue(0.0 <= p_close <= 1.0 and 0.0 <= p_far <= 1.0)
            self.assertGreater(p_close, p_far, 'lead %.1f: near/fast leader must be more likely to go' % L)

    def test_numpy_backend_matches_sklearn_if_both_available(self):
        if not os.path.isfile(os.path.join(CONFIG, 'mlp_dva_weights.json')):
            self.skipTest('mlp_dva_weights.json not exported')
        np_ms = MLPSet.load(CONFIG, backend='numpy')
        self.assertTrue(0.0 <= np_ms.p_go(0.0, 20.0, 8.0, 0.0) <= 1.0)
        if _sklearn_matches():
            sk = MLPSet.load(CONFIG, backend='sklearn')
            for L in LEADS:
                for d, v, a in [(10, 5, 0), (30, 5, 0), (5, 8, 1), (22, 7, -2.5)]:
                    self.assertAlmostEqual(sk.p_go(L, d, v, a), np_ms.p_go(L, d, v, a), places=7)

    def test_version_policy_strict_raises(self):
        with self.assertRaises(Exception):
            MLPSet.load(CONFIG, backend='sklearn', version_policy='strict', required_sklearn='0.0.0')


class TestDecider(unittest.TestCase):
    def setUp(self):
        self.t50 = T50Model.load(os.path.join(CONFIG, 't50_params.yaml'))

    def test_yellow_trigger_computes_p0(self):
        """Yellow at t0 = 100 s with the leader at d = 20 m, v = 6 m/s -> d/v = 3.33 s, P0 = sigmoid(b0 + b1 * 3.33)."""
        mlps = StubMLPs({'0.0': 0.5, '0.5': 0.5, '1.0': 0.5, '1.5': 0.5, '2.0': 0.5})
        tr = Trial(1, 100.0, 'iso', self.t50, mlps, theta=0.05)
        events = tr.on_leader(sample(99.98, d=20.0, v=6.0, a=-0.2))
        kinds = [e['event'] for e in events]
        self.assertIn('onset', kinds)
        onset = [e for e in events if e['event'] == 'onset'][0]
        self.assertAlmostEqual(onset['tt'], 20.0 / 6.0, places=6)
        expected = sigmoid(self.t50.b0 + self.t50.b1 * 20.0 / 6.0)
        self.assertAlmostEqual(tr.P0, expected, places=9)
        self.assertEqual(onset['rule_t50'], 'STOP')        # 3.33 s > t50 2.67 s
        self.assertEqual(onset['in_band'], 1)               # 2.5 <= 3.33 <= 5.5
        # stage 0 (MLP at onset) runs once the clock passes t0 + latency and uses the same sample
        tr.step(100.3)
        self.assertEqual(len(mlps.calls), 1)
        self.assertEqual(mlps.calls[0], (0.0, 20.0, 6.0, -0.2))
        self.assertAlmostEqual(tr.P['0.0'], 0.5)
        self.assertFalse(tr.committed)

    def test_fallback_commit_at_2s(self):
        """P stays inside (theta, 1 - theta) at 0 / 0.5 / 1.0 / 1.5 s -> still open; commits at 2.0 s with P >= 0.5."""
        mlps = StubMLPs({'0.0': 0.40, '0.5': 0.45, '1.0': 0.55, '1.5': 0.60, '2.0': 0.62})
        tr = Trial(2, 100.0, 'iso', self.t50, mlps, theta=0.05)
        # leader keeps rolling: d from 20 m at 6 m/s (no crossing, no halt within 2.5 s)
        run_trial(tr, lambda t: sample(100.0 + t - 0.02, d=20.0 - 6.0 * t, v=6.0, a=0.0), t_end=2.5)
        self.assertTrue(tr.committed)
        self.assertEqual(tr.commit_time, 2.0)
        self.assertEqual(tr.commit_result, 'GO')
        self.assertEqual(tr.commit_reason, 'fallback')
        self.assertAlmostEqual(tr.commit_P, 0.62)
        self.assertEqual([round(tr.P[k], 2) for k in ('0.0', '0.5', '1.0', '1.5', '2.0')], [0.40, 0.45, 0.55, 0.60, 0.62])
        self.assertEqual(sorted(set(L for L, _, _, _ in mlps.calls)), LEADS)
        # samples used at each stage are the ones nearest to t0 + L
        for L, key in zip(LEADS, ('0.0', '0.5', '1.0', '1.5', '2.0')):
            self.assertAlmostEqual(tr.at[key]['d'], 20.0 - 6.0 * L, delta=0.7)

    def test_fallback_stop_when_last_p_below_half(self):
        mlps = StubMLPs({'0.0': 0.40, '0.5': 0.35, '1.0': 0.30, '1.5': 0.25, '2.0': 0.20})
        tr = Trial(3, 100.0, 'iso', self.t50, mlps, theta=0.05)
        run_trial(tr, lambda t: sample(100.0 + t - 0.02, d=30.0 - 5.0 * t, v=5.0), t_end=2.5)
        self.assertEqual((tr.commit_time, tr.commit_result, tr.commit_reason), (2.0, 'STOP', 'fallback'))

    def test_early_commit_stop_and_actual_stop_label(self):
        mlps = StubMLPs({'0.0': 0.30, '0.5': 0.04, '1.0': 0.01, '1.5': 0.01, '2.0': 0.01})
        tr = Trial(4, 100.0, 'iso', self.t50, mlps, theta=0.05)

        def leader(t):  # decelerates 3 m/s^2 from 6 m/s, halts at t = 2 s with d = 24 - 6 = 18 m > 0
            v = max(0.0, 6.0 - 3.0 * t)
            d = 24.0 - (6.0 * t - 1.5 * t * t if t < 2.0 else 6.0)
            return sample(100.0 + t - 0.02, d=d, v=v, a=-3.0 if v > 0 else 0.0)
        run_trial(tr, leader, t_end=3.0)
        self.assertEqual((tr.commit_time, tr.commit_result, tr.commit_reason), (0.5, 'STOP', 'early'))
        self.assertEqual(tr.label, 'stop')
        self.assertTrue(tr.ended and tr.end_reason == 'resolved')
        self.assertEqual(tr.correct(), 1)
        row = tr.row(4.0)
        self.assertEqual(set(row.keys()), set(TRIAL_COLUMNS))
        self.assertGreater(row['time_to_outcome_after_commit'], 0.0)
        self.assertGreater(row['dist_to_outcome_after_commit'], 0.0)
        self.assertTrue(any(r['stage'] == '0.5' for r in tr.ts_rows))

    def test_crossing_commits_go_and_labels_go(self):
        mlps = StubMLPs({'0.0': 0.5, '0.5': 0.5, '1.0': 0.5, '1.5': 0.5, '2.0': 0.5})
        tr = Trial(5, 100.0, 'iso', self.t50, mlps, theta=0.05)
        run_trial(tr, lambda t: sample(100.0 + t - 0.02, d=8.0 - 10.0 * t, v=10.0), t_end=2.5)
        self.assertEqual(tr.label, 'go')
        self.assertEqual(tr.commit_result, 'GO')
        self.assertEqual(tr.commit_reason, 'crossed')
        self.assertEqual(tr.commit_time, 1.0)              # d <= 0 first seen at the 1.0 s stage

    def test_ends_six_seconds_after_red_without_outcome(self):
        mlps = StubMLPs({'0.0': 0.5, '0.5': 0.5, '1.0': 0.5, '1.5': 0.5, '2.0': 0.5})
        tr = Trial(6, 100.0, 'iso', self.t50, mlps, theta=0.05, end_after_red_s=6.0)
        # leader creeps far upstream, never halts (v = 1.5 > V_STOP) nor crosses
        run_trial(tr, lambda t: sample(100.0 + t - 0.02, d=60.0 - 1.5 * t, v=1.5), t_end=11.0, red_at=4.0)
        self.assertTrue(tr.ended)
        self.assertEqual(tr.end_reason, 'red+6s')
        self.assertEqual(tr.label, 'unresolved')
        self.assertAlmostEqual(tr.row()['t_red'], 4.0, delta=0.11)


class TestLeaderTracker(unittest.TestCase):
    def _run(self, decel=0.0, noise=0.0, dropout_frames=(), distractor=True, seed=0):
        """Synthetic 10 Hz /object_info: leader 15 m ahead at 6 m/s, ego 6 m/s, stop line 80 m ahead of ego."""
        rng = random.Random(seed)
        trk = LeaderTracker(half_width=1.75, min_range=2.0, max_range=60.0, max_gap_s=0.5)
        out = []
        g, v_l, v_e, d_ego = 15.0, 6.0, 6.0, 80.0
        dt = 0.1
        for k in range(60):
            t = 1000.0 + k * dt
            if k >= 20 and decel > 0:
                v_l = max(0.0, v_l - decel * dt)
            g += (v_l - v_e) * dt
            d_ego -= v_e * dt
            objs = []
            if k not in dropout_frames:
                objs.append(Obj(g + rng.gauss(0, noise), rng.gauss(0, noise), 1.8, 1.3))
            if distractor:
                objs.append(Obj(g * 0.5 + 1.0, 3.5, 0.5, 0.6))    # off-lane cone-like object, nearer than the leader
                objs.append(Obj(1.0, 0.0, 0.3, 0.3))              # too close (ego hood / noise)
            out.append((trk.update(t, objs, v_e, d_ego), g, v_l, d_ego))
        return out

    def test_selects_in_lane_leader_not_nearer_offlane_object(self):
        out = self._run()
        s, g, v_l, d_ego = out[-1]
        self.assertTrue(s.valid and s.observed)
        self.assertEqual(s.leader_id, 1)
        self.assertAlmostEqual(s.g, g - 0.2 * 0.0, delta=0.21)          # sample is 2 frames old; g is constant here
        self.assertAlmostEqual(s.v, 6.0, places=6)
        self.assertAlmostEqual(s.a, 0.0, places=6)
        self.assertAlmostEqual(s.d, s.d_ego - s.g, places=6)
        ids = {o[0].leader_id for o in out if o[0].valid}
        self.assertEqual(ids, {1}, 'leader id must stay constant')

    def test_decelerating_leader_speed_and_accel(self):
        out = self._run(decel=2.0)                        # braking from k = 20 (t = 2.0 s), halts at k = 50
        s = out[40][0]                                    # sample refers to k = 38 -> t_rel = 1.8 s into braking
        self.assertTrue(s.valid)
        self.assertAlmostEqual(s.a, -2.0, delta=0.05)
        self.assertAlmostEqual(s.a_raw, -2.0, delta=0.05)
        t_rel = s.stamp - 1000.0 - 2.0
        self.assertAlmostEqual(s.v, 6.0 - 2.0 * t_rel, delta=0.15)
        s_end = out[-1][0]                                # halted: v = 0, a = 0, d still > 0
        self.assertAlmostEqual(s_end.v, 0.0, delta=0.05)
        self.assertAlmostEqual(s_end.a, 0.0, delta=0.05)
        self.assertGreater(s_end.d, 0.0)

    def test_gap_up_to_0_5s_keeps_id_longer_gap_new_id(self):
        out = self._run(dropout_frames=range(30, 34))      # 0.4 s gap -> coast, same id
        self.assertEqual({o[0].leader_id for o in out[25:]}, {1})
        self.assertTrue(all(o[0].valid for o in out[30:34]))
        self.assertTrue(all(not o[0].observed for o in out[30:34]))
        out2 = self._run(dropout_frames=range(30, 38))     # 0.8 s gap -> track dropped, new id
        self.assertFalse(out2[36][0].valid)
        self.assertEqual(out2[-1][0].leader_id, 2)

    def test_noisy_centroid_speed_within_tolerance(self):
        out = self._run(noise=0.03)
        v = [o[0].v for o in out[10:] if o[0].valid]
        self.assertLess(max(abs(x - 6.0) for x in v), 0.6)


class TestGeometry(unittest.TestCase):
    def test_along_track_and_stopline(self):
        # ego at (0, 0) heading north (0 deg); stop line 50 m north -> d = 50
        self.assertAlmostEqual(along_track(0, 0, 0, 50, 0.0), 50.0)
        self.assertAlmostEqual(along_track(0, 0, 50, 0, 90.0), 50.0)         # east
        self.assertAlmostEqual(along_track(0, 0, 0, 50, 180.0), -50.0)       # behind
        self.assertAlmostEqual(heading_from_points(0, 0, 1, 1), 45.0)
        sl = StopLine(10.0, 10.0, approach_heading_deg=45.0)
        d, lat = sl.distance_from(0.0, 0.0, None)
        self.assertAlmostEqual(d, math.hypot(10, 10)); self.assertAlmostEqual(lat, 0.0)
        sl2 = StopLine(0.0, 100.0)
        self.assertAlmostEqual(sl2.distance_from(0.0, 40.0, 0.0)[0], 60.0)
        self.assertTrue(math.isnan(sl2.distance_from(0.0, 40.0, None)[0]))

    def test_stopline_from_waypoint(self):
        pts = [(float(i), 2.0 * i, 10.0) for i in range(20)]
        x, y, h = stopline_from_waypoint(pts, 10, tangent_span=5)
        self.assertEqual((x, y), (10.0, 20.0))
        self.assertAlmostEqual(h, math.degrees(math.atan2(1, 2)))


class TestPhases(unittest.TestCase):
    def test_sequencer_auto_waits_for_trigger(self):
        seq = PhaseSequencer(mode='auto', green_min_s=5, green_max_s=5, yellow_s=4.0, red_s=10.0, seed=1)
        seq.start(0.0)
        self.assertFalse(seq.request_yellow(3.0))        # not armed yet
        seq.tick(6.0); self.assertEqual(seq.state, 'GREEN'); self.assertTrue(seq.armed(6.0))
        self.assertTrue(seq.request_yellow(6.0))
        self.assertTrue(seq.tick(6.0)); self.assertEqual(seq.state, 'YELLOW')
        self.assertAlmostEqual(seq.remaining(7.0), 3.0)
        seq.tick(10.0); self.assertEqual(seq.state, 'RED')
        seq.tick(20.0); self.assertEqual(seq.state, 'GREEN'); self.assertEqual(seq.cycle, 1)

    def test_sequencer_free_cycles(self):
        seq = PhaseSequencer(mode='free', green_min_s=15, green_max_s=40, seed=3); seq.start(0.0)
        self.assertTrue(15 <= seq.green_len <= 40)
        seq.tick(seq.green_len + 0.01); self.assertEqual(seq.state, 'YELLOW')

    def test_band_trigger_fires_inside_band_once(self):
        bt = BandTrigger(2.5, 5.5, seed=7)
        fired_at = []
        tt = 8.0
        for k in range(100):
            now = k * 0.1
            tt -= 0.1                                   # leader approaching: d/v shrinks 0.1 s per 0.1 s
            if bt.update(now, armed=True, valid=True, tt=tt):
                fired_at.append(tt)
        self.assertEqual(len(fired_at), 1)
        self.assertTrue(2.5 - 0.11 <= fired_at[0] <= 5.5)
        # next approach after re-arming (tt > band_hi again) fires again
        for k in range(100, 200):
            tt = 10.0 - (k - 100) * 0.1
            if bt.update(k * 0.1, armed=True, valid=True, tt=tt):
                fired_at.append(tt)
        self.assertEqual(len(fired_at), 2)

    def test_band_trigger_fires_late_when_tt_jumps_past_target(self):
        # field case 2026-12-04: target drawn near band_lo, noisy tt jumped from above the target to below band_lo
        for seed in range(30):
            bt = BandTrigger(2.5, 5.5, seed=seed)
            self.assertFalse(bt.update(0.0, True, True, 9.0))
            self.assertFalse(bt.update(0.1, True, True, 5.5))       # target drawn in [2.5, 5.5]
            tgt = bt.target_tt
            self.assertFalse(bt.update(0.2, True, True, tgt + 0.01))
            self.assertTrue(bt.update(0.3, True, True, 2.2))         # jumped below the band: still fires, once
            self.assertFalse(bt.update(0.4, True, True, 2.0))

    def test_band_trigger_skips_when_first_seen_below_band(self):
        bt = BandTrigger(2.5, 5.5, seed=3)
        self.assertFalse(bt.update(0.0, True, True, 9.0))
        self.assertFalse(any(bt.update(0.1 + k * 0.1, True, True, 2.0 - k * 0.1) for k in range(10)))

    def test_band_trigger_not_armed(self):
        bt = BandTrigger(2.5, 5.5, seed=7)
        self.assertFalse(any(bt.update(k * 0.1, armed=False, valid=True, tt=5.0 - k * 0.05) for k in range(60)))


if __name__ == '__main__':
    unittest.main()
