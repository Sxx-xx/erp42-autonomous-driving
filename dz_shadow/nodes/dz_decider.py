#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""dz_decider.py -- staged stop/go decision for the leader at yellow onset, log only (shadow mode).

Subscribes /v2x_data (v2x_msgs/Spat_new, the type the v2x_signal_simulator publishes) and /dz/leader.
Publishes /dz/decision (std_msgs/String, JSON) for a terminal view. Writes
  <log_dir>/trials.csv       one row per trial
  <log_dir>/timeseries.csv   0.1 s rows (2 s pre-roll + trial)
  <log_dir>/session.yaml     parameters, model files (sha256), sklearn version

Refuses to start when a model file is missing or the scikit-learn version differs from the one the models were
exported with (config/mlp_dva.yaml), unless ~sklearn_version_policy:=warn or ~model_backend:=numpy.
"""
import datetime
import math
import os
import sys
import threading
import time

import rospy
from std_msgs.msg import String

from dz_shadow.msg import LeaderState
from dz_shadow.decider import Trial, CsvLogger, to_json
from dz_shadow.models import T50Model, MLPSet, LEADS

try:
    from v2x_msgs.msg import Spat_new
except ImportError as e:  # pragma: no cover
    rospy.logfatal('v2x_msgs/Spat_new not found: %s', e)
    raise

YELLOW = 'permissive-clearance'
RED = 'stop-And-Remain'


class DeciderNode(object):
    def __init__(self):
        rospy.init_node('dz_decider')
        gp = rospy.get_param
        import rospkg
        pkg = rospkg.RosPack().get_path('dz_shadow')
        self.config_dir = gp('~config_dir', os.path.join(pkg, 'config'))
        self.intersection_id = int(gp('~intersection_id', 200))
        self.signal_group = int(gp('~signal_group', 1))
        self.theta = float(gp('~theta', 0.05))
        self.backend = gp('~model_backend', 'sklearn')
        self.version_policy = gp('~sklearn_version_policy', 'strict')
        self.required_sklearn = gp('~required_sklearn_version', '')
        self.stage_tolerance_s = float(gp('~stage_tolerance_s', 0.15))
        self.stage_latency_s = float(gp('~stage_latency_s', 0.3))
        self.end_after_red_s = float(gp('~end_after_red_s', 6.0))
        self.leader_lost_s = float(gp('~leader_lost_s', 2.0))
        self.timeout_s = float(gp('~trial_timeout_s', 30.0))
        self.preroll_s = float(gp('~preroll_s', 2.0))
        self.trigger_on_first_yellow = bool(gp('~trigger_on_first_yellow', False))
        self.use_header_stamp = bool(gp('~use_header_stamp', True))
        self.commit_on_cross = bool(gp('~commit_on_cross', True))
        self.min_gap_between_trials_s = float(gp('~min_gap_between_trials_s', 3.0))
        log_root = os.path.expanduser(gp('~log_dir', '~/dz_shadow_logs'))
        session = gp('~session_name', '') or datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        self.log_dir = os.path.join(log_root, session)
        os.makedirs(self.log_dir, exist_ok=True)

        # ---- models (fail fast)
        try:
            self.t50 = T50Model.load(os.path.join(self.config_dir, 't50_params.yaml'))
            self.mlps = MLPSet.load(self.config_dir, backend=self.backend, version_policy=self.version_policy,
                                    required_sklearn=self.required_sklearn or None, log=rospy.logwarn)
        except Exception as e:
            rospy.logfatal('[dz_decider] model load failed: %s', e)
            sys.exit(3)
        rospy.loginfo('[dz_decider] t50 = -b0/b1 = %.4f s (b0=%.4f, b1=%.4f); MLP backend %s; sklearn %s (required %s)',
                      self.t50.t50, self.t50.b0, self.t50.b1, self.backend,
                      self.mlps.info.get('sklearn', '-'), self.mlps.info.get('required_sklearn'))
        # smoke test of the forward pass
        p = self.mlps.p_go(0.0, 20.0, 8.0, 0.0)
        rospy.loginfo('[dz_decider] MLP smoke test P(go | d=20, v=8, a=0, t=0) = %.3f', p)

        self.csv = CsvLogger(os.path.join(self.log_dir, 'trials.csv'), os.path.join(self.log_dir, 'timeseries.csv'))
        self._write_session_yaml()

        self.lock = threading.Lock()
        self.leader_buf = []          # recent LeaderSample dicts (for pre-roll)
        self.last_leader = None
        self.signal_state = None
        self.signal_remaining = float('nan')
        self.last_signal_t = None
        self.yellow_start = None
        self.yellow_len = float('nan')
        self.trial = None
        self.trial_count = 0
        self.last_trial_end = -1e9

        self.pub = rospy.Publisher('/dz/decision', String, queue_size=20)
        rospy.Subscriber('/dz/leader', LeaderState, self.cb_leader, queue_size=20)
        rospy.Subscriber('/v2x_data', Spat_new, self.cb_spat, queue_size=5)
        rospy.Timer(rospy.Duration(0.05), self.on_timer)
        rospy.Timer(rospy.Duration(1.0), self.on_status)
        rospy.on_shutdown(self.on_shutdown)
        rospy.loginfo('[dz_decider] logging to %s ; waiting for YELLOW of intersection %d / signal group %d',
                      self.log_dir, self.intersection_id, self.signal_group)

    def _write_session_yaml(self):
        import yaml
        info = {
            'started': datetime.datetime.now().isoformat(),
            'node_params': {k: rospy.get_param(k) for k in rospy.get_param_names() if k.startswith(rospy.get_name())},
            't50': {'b0': self.t50.b0, 'b1': self.t50.b1, 't50_s': self.t50.t50},
            'models': self.mlps.info,
            'python': sys.version.split()[0],
            'leads': LEADS, 'theta': self.theta,
        }
        with open(os.path.join(self.log_dir, 'session.yaml'), 'w') as f:
            yaml.safe_dump(info, f, default_flow_style=False, allow_unicode=True)

    # ------------------------------------------------------------------ callbacks
    def _publish(self, ev):
        self.pub.publish(String(data=to_json(ev)))

    def cb_leader(self, m):
        s = {'stamp': m.header.stamp.to_sec(), 'valid': bool(m.valid), 'observed': bool(m.observed),
             'leader_id': int(m.leader_id), 'd': m.d, 'v': m.v, 'v_raw': m.v_raw, 'a': m.a, 'a_raw': m.a_raw,
             'g': m.g, 'lat': m.lat, 'd_ego': m.d_ego, 'v_ego': m.v_ego, 'age': m.age, 'n_objects': int(m.n_objects)}
        with self.lock:
            self.last_leader = s
            self.leader_buf.append(s)
            while self.leader_buf and s['stamp'] - self.leader_buf[0]['stamp'] > self.preroll_s + 1.0:
                self.leader_buf.pop(0)
            events = self.trial.on_leader(s) if self.trial is not None else []
        for ev in events:
            self._publish(ev)
            self._log_event(ev)

    def cb_spat(self, msg):
        state, remaining = self._extract(msg)
        if state is None:
            return
        now = rospy.Time.now().to_sec()
        t_msg = msg.header.stamp.to_sec() if (self.use_header_stamp and msg.header.stamp.to_sec() > 0) else now
        if abs(t_msg - now) > 1.0:
            t_msg = now
        events = []
        with self.lock:
            prev = self.signal_state
            self.signal_state, self.signal_remaining, self.last_signal_t = state, remaining, now
            if state == YELLOW and prev != YELLOW and (prev is not None or self.trigger_on_first_yellow):
                self.yellow_start = t_msg
                events += self._start_trial(t_msg)
            if state == RED and prev == YELLOW and self.yellow_start is not None:
                self.yellow_len = t_msg - self.yellow_start
            if self.trial is not None:
                self.trial.on_signal(state, remaining, t_msg)
        for ev in events:
            self._publish(ev)
            self._log_event(ev)

    def _extract(self, msg):
        for inter in msg.interchanges:
            if inter.id.id != self.intersection_id:
                continue
            for st in inter.states:
                if int(st.signalGroup) != self.signal_group:
                    continue
                if not st.state_time_speed:
                    return None, float('nan')
                ev = st.state_time_speed[0]
                return ev.event_state, ev.timing.minEndTime / 10.0
        return None, float('nan')

    def _start_trial(self, t0):
        if self.trial is not None and not self.trial.ended:
            self.trial.end(t0, 'new_yellow')
            self._finish_trial()
        if t0 - self.last_trial_end < self.min_gap_between_trials_s:
            rospy.logwarn('[dz_decider] yellow %.1fs after the previous trial ended -- ignored', t0 - self.last_trial_end)
            return []
        self.trial_count += 1
        feed_last = (self.last_leader is not None and self.last_leader['valid'] and
                     t0 - self.last_leader['stamp'] <= self.stage_tolerance_s)
        preroll = [s for s in self.leader_buf if t0 - s['stamp'] <= self.preroll_s and s['stamp'] < t0
                   and not (feed_last and s is self.last_leader)]
        self.trial = Trial(self.trial_count, t0, datetime.datetime.now().isoformat(timespec='milliseconds'),
                           self.t50, self.mlps, theta=self.theta, intersection_id=self.intersection_id,
                           signal_group=self.signal_group, stage_tolerance_s=self.stage_tolerance_s,
                           stage_latency_s=self.stage_latency_s, end_after_red_s=self.end_after_red_s,
                           leader_lost_s=self.leader_lost_s, timeout_s=self.timeout_s,
                           commit_on_cross=self.commit_on_cross, preroll=preroll)
        self.trial.signal_state = YELLOW
        ev = self.trial._event('yellow', t_rel=0.0, leader_valid=bool(self.last_leader and self.last_leader['valid']),
                               d=(self.last_leader or {}).get('d'), v=(self.last_leader or {}).get('v'))
        # the sample nearest to t0 may already be in the buffer (LiDAR stamp <= t0)
        if feed_last:
            self.trial.on_leader(self.last_leader)
        return list(self.trial.events)

    def on_timer(self, _evt):
        now = rospy.Time.now().to_sec()
        events = []
        with self.lock:
            if self.trial is not None and not self.trial.ended:
                events = self.trial.step(now)
                if self.trial.ended:
                    self._finish_trial()
        for ev in events:
            self._publish(ev)
            self._log_event(ev)

    def _finish_trial(self):
        t = self.trial
        if t is None:
            return
        self.csv.write_trial(t, self.yellow_len)
        self.last_trial_end = t.end_time if not math.isnan(t.end_time) else rospy.Time.now().to_sec()
        rospy.loginfo('[dz_decider] trial %d written: P0=%.3f P_mlp=[%s] commit=%s@%.1fs (%s) actual=%s correct=%s',
                      t.trial_id, t.P0, ' '.join('%.2f' % t.P[k] if not math.isnan(t.P[k]) else 'nan' for k in t.P),
                      t.commit_result, t.commit_time if not math.isnan(t.commit_time) else -1, t.commit_reason,
                      t.label, t.correct())
        self.trial = None

    def _log_event(self, ev):
        k = ev.get('event')
        if k == 'yellow':
            rospy.loginfo('[dz_decider] === YELLOW: trial %d start (leader valid=%s d=%s v=%s)', ev['trial_id'],
                          ev.get('leader_valid'), _fmt(ev.get('d')), _fmt(ev.get('v')))
        elif k == 'onset':
            rospy.loginfo('[dz_decider] Stage 1: d=%.1f v=%.2f a=%s d/v=%.2fs -> P0=%.3f (t50 %.2fs: %s)%s',
                          ev['d'], ev['v'], _fmt(ev.get('a')), ev['tt'], ev['P0'], ev['t50'], ev['rule_t50'],
                          ' [band]' if ev.get('in_band') else '')
        elif k == 'stage':
            rospy.loginfo('[dz_decider] t+%.1fs MLP P=%s (d=%s v=%s a=%s)%s', ev['t_rel'], _fmt(ev.get('P')),
                          _fmt(ev.get('d')), _fmt(ev.get('v')), _fmt(ev.get('a')),
                          ' NO SAMPLE' if ev.get('missing') else '')
        elif k == 'commit':
            rospy.logwarn('[dz_decider] >>> COMMIT %s at t+%.1fs (%s, P=%s)', ev['decision'], ev['t_rel'], ev['reason'],
                          _fmt(ev.get('P')))
        elif k == 'label':
            rospy.logwarn('[dz_decider] <<< ACTUAL %s at t+%.2fs (d=%.2f v=%.2f)', ev['label'].upper(), ev['t_rel'],
                          ev['d'], ev['v'])
        elif k == 'end':
            rospy.loginfo('[dz_decider] trial %d end (%s) decision=%s actual=%s correct=%s', ev['trial_id'],
                          ev['reason'], ev.get('decision'), ev.get('label'), ev.get('correct'))

    def on_status(self, _evt):
        with self.lock:
            ll = self.last_leader
            st = {'event': 'status', 'signal': self.signal_state, 'remaining': self.signal_remaining,
                  'trial': (self.trial.trial_id if self.trial else None),
                  'trials_done': self.trial_count - (1 if self.trial else 0),
                  'leader': ({'valid': ll['valid'], 'd': ll['d'], 'v': ll['v'], 'a': ll['a'], 'g': ll['g'],
                              'tt': (ll['d'] / ll['v'] if ll['valid'] and ll['v'] and ll['v'] > 0.1 else None)}
                             if ll else None),
                  'log_dir': self.log_dir}
        self._publish(st)

    def on_shutdown(self):
        with self.lock:
            if self.trial is not None and not self.trial.ended:
                self.trial.end(rospy.Time.now().to_sec(), 'shutdown')
                self._finish_trial()
            self.csv.close()


def _fmt(x):
    if x is None:
        return 'nan'
    try:
        return '%.3f' % float(x)
    except (TypeError, ValueError):
        return str(x)


if __name__ == '__main__':
    try:
        DeciderNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
