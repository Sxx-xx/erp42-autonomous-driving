# -*- coding: utf-8 -*-
"""Signal phase sequencer and dilemma-zone band trigger (no ROS imports).

PhaseSequencer : GREEN -> YELLOW (yellow_s) -> RED (red_s) -> GREEN ...
  mode 'free'   : GREEN lasts a random U(green_min, green_max) and then turns yellow by itself
  mode 'auto'/'manual' : GREEN lasts at least the random length ("armed" afterwards) and turns yellow
                  on request_yellow() (band trigger from spat_dz_trigger.py or a key / /dz/trigger);
                  green_timeout_s > 0 forces yellow after that long without a request.

BandTrigger (auto mode): while the sequencer is armed, when the leader's d/v first enters
[band_lo, band_hi] a target tt ~ U(band_lo, current tt) is drawn; the yellow request fires when tt <= target.
One request per approach: re-arms only after the leader has been upstream of the band (tt > band_hi) again
or no leader was seen for rearm_gap_s.
"""
import random
from typing import Optional

SAE = {'GREEN': 'protected-Movement-Allowed', 'YELLOW': 'permissive-clearance', 'RED': 'stop-And-Remain'}


class PhaseSequencer(object):
    def __init__(self, mode: str = 'auto', green_min_s: float = 15.0, green_max_s: float = 40.0,
                 yellow_s: float = 4.0, red_s: float = 10.0, green_timeout_s: float = 0.0,
                 start_state: str = 'GREEN', seed: Optional[int] = None):
        if mode not in ('auto', 'manual', 'free'):
            raise ValueError('mode must be auto | manual | free, got %r' % mode)
        self.mode = mode
        self.green_min_s = green_min_s
        self.green_max_s = green_max_s
        self.yellow_s = yellow_s
        self.red_s = red_s
        self.green_timeout_s = green_timeout_s
        self.rng = random.Random(seed)
        self.state = start_state
        self.state_start = None
        self.green_len = self._draw_green()
        self.cycle = 0
        self.requested = False

    def _draw_green(self):
        return self.rng.uniform(self.green_min_s, self.green_max_s)

    def start(self, now: float):
        self.state_start = now

    def duration(self):
        return {'GREEN': self.green_len, 'YELLOW': self.yellow_s, 'RED': self.red_s}[self.state]

    def elapsed(self, now):
        return now - self.state_start

    def armed(self, now) -> bool:
        return self.state == 'GREEN' and self.elapsed(now) >= self.green_len

    def remaining(self, now) -> float:
        """Remaining seconds of the current phase; for GREEN in auto/manual: time until armed (>= 0)."""
        return max(0.0, self.duration() - self.elapsed(now))

    def request_yellow(self, now) -> bool:
        """Yellow request (band trigger / key / topic). Accepted only when GREEN and armed."""
        if self.state == 'GREEN' and self.armed(now):
            self.requested = True
            return True
        return False

    def tick(self, now) -> bool:
        """Advance phases. Returns True when the phase changed in this tick."""
        if self.state_start is None:
            self.start(now)
        changed = False
        if self.state == 'GREEN':
            e = self.elapsed(now)
            go_yellow = False
            if self.mode == 'free':
                go_yellow = e >= self.green_len
            else:
                if self.requested:
                    go_yellow = True
                elif self.green_timeout_s > 0 and e >= self.green_len + self.green_timeout_s:
                    go_yellow = True
            if go_yellow:
                self._switch('YELLOW', now); changed = True
        elif self.state == 'YELLOW':
            if self.elapsed(now) >= self.yellow_s:
                self._switch('RED', now); changed = True
        elif self.state == 'RED':
            if self.elapsed(now) >= self.red_s:
                self.green_len = self._draw_green()
                self.cycle += 1
                self._switch('GREEN', now); changed = True
        return changed

    def _switch(self, state, now):
        self.state = state
        self.state_start = now
        self.requested = False

    def next_phases(self, now, k=3):
        """[(state, start_rel, end_rel)] of the next k phases, relative seconds from now."""
        order = ['GREEN', 'YELLOW', 'RED']
        out = []
        cum = self.remaining(now)
        i = order.index(self.state)
        for _ in range(k):
            i = (i + 1) % 3
            st = order[i]
            dur = {'GREEN': self.green_len, 'YELLOW': self.yellow_s, 'RED': self.red_s}[st]
            out.append((st, cum, cum + dur))
            cum += dur
        return out

    def status(self, now):
        return {'state': self.state, 'sae': SAE[self.state], 'elapsed': self.elapsed(now),
                'remaining': self.remaining(now), 'armed': self.armed(now), 'green_len': self.green_len,
                'cycle': self.cycle, 'mode': self.mode}


class BandTrigger(object):
    def __init__(self, band_lo: float = 2.5, band_hi: float = 5.5, rearm_gap_s: float = 3.0,
                 seed: Optional[int] = None):
        self.band_lo = band_lo
        self.band_hi = band_hi
        self.rearm_gap_s = rearm_gap_s
        self.rng = random.Random(seed)
        self.target_tt = None
        self.fired = False
        self.last_leader_t = None
        self.upstream_seen = True   # true until the first trigger; re-set when tt > band_hi

    def update(self, now: float, armed: bool, valid: bool, tt: Optional[float]) -> bool:
        """Feed one leader sample. Returns True when the yellow request must be sent now."""
        if valid and tt is not None:
            if self.last_leader_t is not None and now - self.last_leader_t > self.rearm_gap_s:
                self._rearm()
            self.last_leader_t = now
            if tt > self.band_hi:
                self.upstream_seen = True
                if self.fired:
                    self._rearm()
        else:
            if self.last_leader_t is not None and now - self.last_leader_t > self.rearm_gap_s:
                self._rearm()
            return False
        if self.fired or not armed or not self.upstream_seen:
            return False
        if self.band_lo <= tt <= self.band_hi:
            if self.target_tt is None:
                self.target_tt = self.rng.uniform(self.band_lo, tt)
            if tt <= self.target_tt:
                self.fired = True
                return True
        elif tt < self.band_lo:
            self.fired = True
            if self.target_tt is not None:
                # a target was already drawn inside the band and tt jumped past it (and past band_lo) between
                # two samples (noisy v, accelerating leader): fire now, slightly late, instead of losing the approach
                return True
            # reached the band already below it (fast approach / late arming): skip this approach
        return False

    def _rearm(self):
        self.fired = False
        self.target_tt = None
        self.upstream_seen = False
        self.last_leader_t = None

    def status(self):
        return {'target_tt': self.target_tt, 'fired': self.fired, 'upstream_seen': self.upstream_seen}
