# -*- coding: utf-8 -*-
"""Staged stop/go decision for one yellow-onset trial (no ROS imports).

Mirrors scripts/staged_dz.py decide() of the paper repository:
  * stages at t0 + L, L in {0, 0.5, 1.0, 1.5, 2.0} s, P_L = MLP_L(d, v, a) at that time
  * commit GO when P_L >= 1 - theta, STOP when P_L <= theta; a leader already across the line (d <= 0)
    at a stage is committed GO ("observable"); still open at 2.0 s -> GO iff last finite P >= 0.5
    (no finite P at all -> 0.5 -> GO, flagged 'fallback_nan')
  * Stage 1 at t0 additionally logs P0 = sigmoid(b0 + b1 * d/v) (calibrated rule, t50) next to P_mlp0

Actual outcome (dzp.events.label_event): STOP when the leader speed drops below V_STOP = 1.0 m/s while
d > 0; GO when d < 0 (front across) without a prior halt. A crossing later than GO_GRACE_S = 3 s after the
red onset is 'late_go' (the paper drops those as unresolved).
"""
import json
import math
from collections import deque
from typing import Callable, List, Optional

from .models import LEADS, MLPSet, T50Model

V_STOP = 1.0
GO_GRACE_S = 3.0
STAGE_KEYS = ['%.1f' % L for L in LEADS]

TRIAL_COLUMNS = [
    'trial_id', 't0_iso', 't0_ros', 'intersection_id', 'signal_group', 'leader_id',
    'd0', 'v0', 'a0', 'g0', 'v_ego0', 'd_ego0', 'tt0', 'P0', 'P_mlp0', 'P_0.5', 'P_1.0', 'P_1.5', 'P_2.0',
    'd_0.5', 'd_1.0', 'd_1.5', 'd_2.0', 'v_0.5', 'v_1.0', 'v_1.5', 'v_2.0', 'a_0.5', 'a_1.0', 'a_1.5', 'a_2.0',
    'commit_time', 'commit_result', 'commit_reason', 'commit_P', 'd_commit', 'v_commit', 'g_commit', 'v_ego_commit',
    'actual_label', 't_outcome', 'd_outcome', 'v_outcome', 'time_to_outcome_after_commit',
    'dist_to_outcome_after_commit', 'correct', 'g_min', 'yellow_s', 't_red', 'end_time', 'end_reason',
    'n_samples', 'n_invalid', 'theta', 'in_band',
]
TS_COLUMNS = ['trial_id', 't_rel', 'stamp', 'valid', 'observed', 'leader_id', 'd', 'v', 'v_raw', 'a', 'a_raw',
              'g', 'lat', 'd_ego', 'v_ego', 'age', 'signal_state', 'remaining_s', 'stage', 'P_stage',
              'committed', 'decision', 'label']


def _f(x, nd=4):
    if x is None:
        return ''
    try:
        if isinstance(x, float) and (math.isnan(x) or math.isinf(x)):
            return '' if math.isnan(x) else ('inf' if x > 0 else '-inf')
        if isinstance(x, float):
            return ('%%.%df' % nd) % x
    except Exception:
        pass
    return str(x)


class Trial(object):
    """State of one trial from yellow onset t0 (ROS time, seconds)."""

    def __init__(self, trial_id: int, t0: float, t0_iso: str, t50: T50Model, mlps: MLPSet,
                 theta: float = 0.05, intersection_id: int = 0, signal_group: int = 0,
                 stage_tolerance_s: float = 0.15, stage_latency_s: float = 0.3,
                 end_after_red_s: float = 6.0, leader_lost_s: float = 2.0, timeout_s: float = 30.0,
                 band=(2.5, 5.5), commit_on_cross: bool = True, preroll: Optional[List[dict]] = None):
        self.trial_id = trial_id
        self.t0 = t0
        self.t0_iso = t0_iso
        self.t50 = t50
        self.mlps = mlps
        self.theta = theta
        self.intersection_id = intersection_id
        self.signal_group = signal_group
        self.stage_tolerance_s = stage_tolerance_s
        self.stage_latency_s = stage_latency_s
        self.end_after_red_s = end_after_red_s
        self.leader_lost_s = leader_lost_s
        self.timeout_s = timeout_s
        self.band = band
        self.commit_on_cross = commit_on_cross

        self.samples = deque()            # dicts (LeaderSample.as_dict()) with t_rel
        self.n_samples = 0
        self.n_invalid = 0
        self.ts_rows = []                 # 0.1 s time-series rows (dicts)
        self.events = []                  # JSON-able event dicts (for /dz/decision)
        self.stage_done = {k: False for k in STAGE_KEYS}
        self.P = {k: float('nan') for k in STAGE_KEYS}
        self.at = {k: None for k in STAGE_KEYS}       # sample used at each stage
        self.P0 = float('nan')
        self.tt0 = float('nan')
        self.s0 = None                    # sample at onset
        self.last_P = float('nan')
        self.committed = False
        self.commit_time = float('nan')
        self.commit_result = ''
        self.commit_reason = ''
        self.commit_P = float('nan')
        self.commit_sample = None
        self.label = ''                   # 'go' | 'stop' | 'late_go' | 'lost' | 'unresolved'
        self.t_outcome = float('nan')
        self.outcome_sample = None
        self.halted = False
        self.t_red = float('nan')
        self.g_min = float('inf')
        self.last_valid_t = t0
        self.ended = False
        self.end_time = float('nan')
        self.end_reason = ''
        self.signal_state = 'permissive-clearance'
        self.remaining_s = float('nan')
        self.leader_id = 0
        self.in_band = ''
        if preroll:
            for s in preroll:
                self._ts_row(s, label='preroll')

    # ------------------------------------------------------------------ helpers
    def t_rel(self, t):
        return t - self.t0

    def _ts_row(self, s: dict, stage: str = '', p_stage=float('nan'), label: str = ''):
        row = dict((k, '') for k in TS_COLUMNS)
        row.update({
            'trial_id': self.trial_id, 't_rel': self.t_rel(s['stamp']), 'stamp': s['stamp'],
            'valid': int(bool(s['valid'])), 'observed': int(bool(s.get('observed', False))),
            'leader_id': s.get('leader_id', 0), 'd': s['d'], 'v': s['v'], 'v_raw': s.get('v_raw'), 'a': s['a'],
            'a_raw': s.get('a_raw'), 'g': s['g'], 'lat': s.get('lat'), 'd_ego': s.get('d_ego'),
            'v_ego': s.get('v_ego'), 'age': s.get('age'), 'signal_state': self.signal_state,
            'remaining_s': self.remaining_s, 'stage': stage, 'P_stage': p_stage,
            'committed': int(self.committed), 'decision': self.commit_result, 'label': label or self.label,
        })
        self.ts_rows.append(row)
        return row

    def _event(self, kind: str, **kw):
        ev = {'event': kind, 'trial_id': self.trial_id, 't0': self.t0}
        ev.update(kw)
        self.events.append(ev)
        return ev

    def nearest_sample(self, t_target: float) -> Optional[dict]:
        best, best_dt = None, float('inf')
        for s in self.samples:
            if not s['valid']:
                continue
            dt = abs(s['stamp'] - t_target)
            if dt < best_dt:
                best, best_dt = s, dt
        if best is not None and best_dt <= self.stage_tolerance_s:
            return best
        return None

    # ------------------------------------------------------------------ inputs
    def on_signal(self, state: str, remaining_s: float, t: float):
        self.signal_state = state
        self.remaining_s = remaining_s
        if state == 'stop-And-Remain' and math.isnan(self.t_red):
            self.t_red = t
            self._event('red', t_rel=self.t_rel(t))

    def on_leader(self, s: dict):
        """s: LeaderSample.as_dict(). Returns the list of new events."""
        if self.ended:
            return []
        n_before = len(self.events)
        self.samples.append(s)
        while self.samples and s['stamp'] - self.samples[0]['stamp'] > 10.0:
            self.samples.popleft()
        self.n_samples += 1
        if s['valid']:
            self.last_valid_t = s['stamp']
            self.leader_id = s.get('leader_id', 0)
            if not math.isnan(s['g']):
                self.g_min = min(self.g_min, s['g'])
        else:
            self.n_invalid += 1
        if self.s0 is None and s['valid'] and s['stamp'] >= self.t0 - self.stage_tolerance_s:
            self._onset(s)
        self._update_label(s)
        self._ts_row(s)
        return self.events[n_before:]

    def _onset(self, s: dict):
        self.s0 = s
        self.tt0 = self.t50.tt(s['d'], s['v'])
        self.P0 = self.t50.p_go(s['d'], s['v'])
        self.in_band = int(self.band[0] <= self.tt0 <= self.band[1]) if not math.isinf(self.tt0) else 0
        self._event('onset', t_rel=self.t_rel(s['stamp']), d=s['d'], v=s['v'], a=s['a'], g=s['g'],
                    tt=self.tt0, P0=self.P0, t50=self.t50.t50, in_band=self.in_band,
                    rule_t50=('GO' if self.tt0 < self.t50.t50 else 'STOP'))

    def _update_label(self, s: dict):
        if self.label or not s['valid']:
            return
        if s['d'] > 0 and not math.isnan(s['v']) and s['v'] < V_STOP:
            self.label = 'stop'
            self.t_outcome = s['stamp']
            self.outcome_sample = s
            self._event('label', label='stop', t_rel=self.t_rel(s['stamp']), d=s['d'], v=s['v'])
        elif s['d'] < 0:
            late = (not math.isnan(self.t_red)) and s['stamp'] > self.t_red + GO_GRACE_S
            self.label = 'late_go' if late else 'go'
            self.t_outcome = s['stamp']
            self.outcome_sample = s
            self._event('label', label=self.label, t_rel=self.t_rel(s['stamp']), d=s['d'], v=s['v'])

    # ------------------------------------------------------------------ stages
    def step(self, now: float):
        """Advance stage evaluation / end conditions at wall time `now` (ROS time). Returns new events."""
        if self.ended:
            return []
        n_before = len(self.events)
        for L, key in zip(LEADS, STAGE_KEYS):
            if self.stage_done[key]:
                continue
            t_stage = self.t0 + L
            if now < t_stage + self.stage_latency_s:
                break
            self._evaluate_stage(L, key, t_stage)
        self._check_end(now)
        return self.events[n_before:]

    def _evaluate_stage(self, L: float, key: str, t_stage: float):
        self.stage_done[key] = True
        s = self.nearest_sample(t_stage)
        self.at[key] = s
        P = float('nan')
        crossed = False
        if s is not None:
            crossed = s['d'] <= 0.0
            if not any(math.isnan(x) for x in (s['d'], s['v'], s['a'])):
                P = self.mlps.p_go(L, s['d'], s['v'], s['a'])
            elif not math.isnan(s['d']) and not math.isnan(s['v']):
                # acceleration not yet available (first frames of a track): use a = 0, flagged
                P = self.mlps.p_go(L, s['d'], s['v'], 0.0)
        self.P[key] = P
        if not math.isnan(P):
            self.last_P = P
        ev = dict(t_rel=L, stage=key, P=P, sample_t_rel=(self.t_rel(s['stamp']) if s else None),
                  d=(s['d'] if s else None), v=(s['v'] if s else None), a=(s['a'] if s else None),
                  missing=(s is None))
        self._event('stage', **ev)
        if s is not None:
            self._ts_row(s, stage=key, p_stage=P)

        if self.committed:
            return
        if self.commit_on_cross and crossed:
            self._commit(L, 'GO', 'crossed', P, s)
        elif not math.isnan(P) and P <= self.theta:
            self._commit(L, 'STOP', 'early', P, s)
        elif not math.isnan(P) and P >= 1.0 - self.theta:
            self._commit(L, 'GO', 'early', P, s)
        elif key == STAGE_KEYS[-1]:
            if math.isnan(self.last_P):
                self._commit(L, 'GO', 'fallback_nan', float('nan'), s)
            else:
                self._commit(L, 'GO' if self.last_P >= 0.5 else 'STOP', 'fallback', self.last_P, s)

    def _commit(self, L, result, reason, P, s):
        self.committed = True
        self.commit_time = L
        self.commit_result = result
        self.commit_reason = reason
        self.commit_P = P
        self.commit_sample = s
        self._event('commit', t_rel=L, decision=result, reason=reason, P=P,
                    d=(s['d'] if s else None), v=(s['v'] if s else None), g=(s['g'] if s else None))

    def _check_end(self, now: float):
        reason = ''
        if self.committed and self.label:
            reason = 'resolved'
        elif not math.isnan(self.t_red) and now - self.t_red >= self.end_after_red_s:
            reason = 'red+%.0fs' % self.end_after_red_s
        elif now - self.last_valid_t > self.leader_lost_s and self.committed:
            reason = 'leader_lost'
        elif now - self.t0 > self.timeout_s:
            reason = 'timeout'
        if reason:
            self.end(now, reason)

    def end(self, now: float, reason: str):
        if self.ended:
            return
        self.ended = True
        self.end_time = now
        self.end_reason = reason
        if not self.label:
            self.label = 'lost' if now - self.last_valid_t > self.leader_lost_s else 'unresolved'
        self._event('end', t_rel=self.t_rel(now), reason=reason, label=self.label,
                    decision=self.commit_result, commit_time=self.commit_time, correct=self.correct())

    # ------------------------------------------------------------------ outputs
    def correct(self):
        if self.label in ('go', 'late_go') and self.commit_result:
            return int(self.commit_result == 'GO')
        if self.label == 'stop' and self.commit_result:
            return int(self.commit_result == 'STOP')
        return ''

    def row(self, yellow_s=float('nan')) -> dict:
        s0 = self.s0 or {}
        cs = self.commit_sample or {}
        os_ = self.outcome_sample or {}
        r = dict((k, '') for k in TRIAL_COLUMNS)
        r.update({
            'trial_id': self.trial_id, 't0_iso': self.t0_iso, 't0_ros': self.t0,
            'intersection_id': self.intersection_id, 'signal_group': self.signal_group, 'leader_id': self.leader_id,
            'd0': s0.get('d'), 'v0': s0.get('v'), 'a0': s0.get('a'), 'g0': s0.get('g'), 'v_ego0': s0.get('v_ego'),
            'd_ego0': s0.get('d_ego'), 'tt0': self.tt0, 'P0': self.P0, 'P_mlp0': self.P['0.0'],
            'P_0.5': self.P['0.5'], 'P_1.0': self.P['1.0'], 'P_1.5': self.P['1.5'], 'P_2.0': self.P['2.0'],
            'commit_time': self.commit_time, 'commit_result': self.commit_result, 'commit_reason': self.commit_reason,
            'commit_P': self.commit_P, 'd_commit': cs.get('d'), 'v_commit': cs.get('v'), 'g_commit': cs.get('g'),
            'v_ego_commit': cs.get('v_ego'), 'actual_label': self.label,
            't_outcome': (self.t_rel(self.t_outcome) if not math.isnan(self.t_outcome) else ''),
            'd_outcome': os_.get('d'), 'v_outcome': os_.get('v'),
            'correct': self.correct(), 'g_min': (self.g_min if not math.isinf(self.g_min) else ''),
            'yellow_s': yellow_s, 't_red': (self.t_rel(self.t_red) if not math.isnan(self.t_red) else ''),
            'end_time': (self.t_rel(self.end_time) if not math.isnan(self.end_time) else ''),
            'end_reason': self.end_reason, 'n_samples': self.n_samples, 'n_invalid': self.n_invalid,
            'theta': self.theta, 'in_band': self.in_band,
        })
        for key in STAGE_KEYS[1:]:
            s = self.at[key] or {}
            r['d_' + key] = s.get('d'); r['v_' + key] = s.get('v'); r['a_' + key] = s.get('a')
        if self.commit_sample and self.outcome_sample and not math.isnan(self.t_outcome):
            r['time_to_outcome_after_commit'] = self.t_outcome - (self.t0 + self.commit_time)
            r['dist_to_outcome_after_commit'] = self.commit_sample['d'] - self.outcome_sample['d']
        return r


class CsvLogger(object):
    """trials.csv (one row per trial) + timeseries.csv (0.1 s rows), flushed on every write."""

    def __init__(self, trials_path: str, ts_path: str):
        import csv
        self._csv = csv
        new = not _exists_nonempty(trials_path)
        self.tf = open(trials_path, 'a', newline='')
        self.tw = csv.writer(self.tf)
        if new:
            self.tw.writerow(TRIAL_COLUMNS)
        new = not _exists_nonempty(ts_path)
        self.sf = open(ts_path, 'a', newline='')
        self.sw = csv.writer(self.sf)
        if new:
            self.sw.writerow(TS_COLUMNS)
        self.tf.flush(); self.sf.flush()

    def write_trial(self, trial: Trial, yellow_s=float('nan')):
        r = trial.row(yellow_s)
        self.tw.writerow([_f(r[k]) for k in TRIAL_COLUMNS])
        for row in trial.ts_rows:
            self.sw.writerow([_f(row[k]) for k in TS_COLUMNS])
        self.tf.flush(); self.sf.flush()

    def close(self):
        self.tf.close(); self.sf.close()


def _exists_nonempty(path):
    import os
    return os.path.isfile(path) and os.path.getsize(path) > 0


def to_json(obj) -> str:
    def default(o):
        if isinstance(o, float) and (math.isnan(o) or math.isinf(o)):
            return None
        return str(o)
    return json.dumps(_clean(obj), default=default, ensure_ascii=False)


def _clean(o):
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    if isinstance(o, float) and (math.isnan(o) or math.isinf(o)):
        return None
    return o
