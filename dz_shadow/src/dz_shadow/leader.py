# -*- coding: utf-8 -*-
"""Leader (preceding vehicle) selection, id continuity and kinematics from LiDAR cluster centroids.

No ROS imports. Inputs per LiDAR frame: stamp [s], list of objects (x forward, y left, width) in the
LiDAR frame, ego speed [m/s] and the ego -> stop line distance [m] at that stamp.

Kinematics
  g_k           : ego front bumper -> leader centroid at frame k (observed)
  v_rel(t_{k-1}) = (g_k - g_{k-2}) / (t_k - t_{k-2})              central difference
  v_raw(t_{k-1}) = v_ego(t_{k-1}) + v_rel(t_{k-1})
  a_raw(t_{k-2}) = (v_raw(t_{k-1}) - v_raw(t_{k-3})) / (t_{k-1} - t_{k-3})  central difference
  v, a           : moving averages over a_ma_window_s / v_ma_window_s (0.3 s default)
The emitted sample refers to time t_{k-2} (two LiDAR frames behind the newest, 0.2 s at 10 Hz).
"""
import math
from collections import deque
from typing import List, Optional, Sequence, Tuple


class Obj(object):
    __slots__ = ('x', 'y', 'w', 'h')

    def __init__(self, x: float, y: float, w: float = 0.0, h: float = 0.0):
        self.x, self.y, self.w, self.h = float(x), float(y), float(w), float(h)

    def __repr__(self):
        return 'Obj(x=%.2f, y=%.2f, w=%.2f)' % (self.x, self.y, self.w)


class LeaderSample(object):
    """One output sample (fields mirror dz_shadow/LeaderState)."""
    __slots__ = ('stamp', 'valid', 'observed', 'leader_id', 'd', 'v', 'v_raw', 'a', 'a_raw', 'g', 'lat',
                 'd_ego', 'v_ego', 'age', 'n_objects')

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k, float('nan') if k not in ('valid', 'observed', 'leader_id', 'n_objects') else 0))
        self.valid = bool(kw.get('valid', False))
        self.observed = bool(kw.get('observed', False))

    def as_dict(self):
        return {k: getattr(self, k) for k in self.__slots__}

    def __repr__(self):
        return ('LeaderSample(t=%.2f id=%d valid=%s d=%.2f v=%.2f a=%.2f g=%.2f)'
                % (self.stamp, self.leader_id, self.valid, self.d, self.v, self.a, self.g))


def _central(ts: Sequence[float], xs: Sequence[float]) -> Optional[Tuple[float, float]]:
    """Central difference over the last three samples -> (t_center, derivative)."""
    if len(ts) < 3:
        return None
    dt = ts[-1] - ts[-3]
    if dt <= 1e-3:
        return None
    return ts[-2], (xs[-1] - xs[-3]) / dt


def _moving_average(ts: Sequence[float], xs: Sequence[float], window_s: float) -> float:
    if not ts:
        return float('nan')
    t_end = ts[-1]
    acc, n = 0.0, 0
    for t, x in zip(reversed(ts), reversed(xs)):
        if t_end - t > window_s + 1e-6:
            break
        acc += x
        n += 1
    return acc / n if n else float('nan')


class LeaderTracker(object):
    def __init__(self, half_width: float = 1.75, min_range: float = 2.0, max_range: float = 60.0,
                 lateral_offset: float = 0.0, max_gap_s: float = 0.5, gate_long_m: float = 2.5,
                 gate_lat_m: float = 1.5, v_ma_window_s: float = 0.3, a_ma_window_s: float = 0.3,
                 lidar_to_front_m: float = 0.0, leader_length_m: float = 0.0,
                 min_width_m: float = 0.0, max_width_m: float = 4.0,
                 cutin_margin_m: float = 3.0, cutin_frames: int = 3, history_s: float = 3.0):
        self.half_width = half_width
        self.min_range = min_range
        self.max_range = max_range
        self.lateral_offset = lateral_offset
        self.max_gap_s = max_gap_s
        self.gate_long_m = gate_long_m
        self.gate_lat_m = gate_lat_m
        self.v_ma_window_s = v_ma_window_s
        self.a_ma_window_s = a_ma_window_s
        self.lidar_to_front_m = lidar_to_front_m
        self.leader_length_m = leader_length_m
        self.min_width_m = min_width_m
        self.max_width_m = max_width_m
        self.cutin_margin_m = cutin_margin_m
        self.cutin_frames = cutin_frames
        self.history_s = history_s
        self._next_id = 1
        self._reset_track()

    # ------------------------------------------------------------------ track state
    def _reset_track(self):
        self.leader_id = 0
        self.last_obs_t = None       # stamp of the last observation
        self.last_x = None           # LiDAR-frame x of the last observation
        self.last_y = None
        self.v_rel = 0.0             # last relative speed estimate [m/s] (for the gate prediction)
        self.t_hist = deque()        # observation stamps
        self.g_hist = deque()        # ego front -> centroid
        self.vego_hist = deque()     # ego speed at those stamps
        self.dego_hist = deque()     # ego front -> stop line at those stamps
        self.lat_hist = deque()
        self.vraw_t = deque()        # (t, v_raw) at central-difference centres
        self.vraw = deque()
        self.araw_t = deque()
        self.araw = deque()
        self.last_sample = None      # last emitted LeaderSample (for coasting)
        self._cutin_count = 0
        self._cutin_x = None

    @property
    def has_track(self) -> bool:
        return self.leader_id != 0

    def _trim(self, t_now):
        while self.t_hist and t_now - self.t_hist[0] > self.history_s:
            self.t_hist.popleft(); self.g_hist.popleft(); self.vego_hist.popleft()
            self.dego_hist.popleft(); self.lat_hist.popleft()
        while self.vraw_t and t_now - self.vraw_t[0] > self.history_s:
            self.vraw_t.popleft(); self.vraw.popleft()
        while self.araw_t and t_now - self.araw_t[0] > self.history_s:
            self.araw_t.popleft(); self.araw.popleft()

    # ------------------------------------------------------------------ selection
    def candidates(self, objs: Sequence[Obj]) -> List[Obj]:
        out = []
        for o in objs:
            if not (self.min_range <= o.x <= self.max_range):
                continue
            if abs(o.y - self.lateral_offset) > self.half_width:
                continue
            if o.w and not (self.min_width_m <= o.w <= self.max_width_m):
                continue
            out.append(o)
        out.sort(key=lambda o: o.x)
        return out

    def _match(self, stamp: float, cands: Sequence[Obj]) -> Optional[Obj]:
        """Nearest-neighbour association of the tracked leader with the candidates."""
        if not self.has_track or self.last_obs_t is None:
            return None
        dt = stamp - self.last_obs_t
        if dt > self.max_gap_s + 1e-6:
            return None
        x_pred = self.last_x + self.v_rel * dt
        best, best_c = None, float('inf')
        for o in cands:
            dx = abs(o.x - x_pred)
            dy = abs(o.y - self.last_y)
            if dx <= self.gate_long_m + 0.5 * max(0.0, dt - 0.1) * 10.0 and dy <= self.gate_lat_m:
                c = dx + 0.5 * dy
                if c < best_c:
                    best, best_c = o, c
        return best

    # ------------------------------------------------------------------ update
    def update(self, stamp: float, objs: Sequence[Obj], v_ego: float, d_ego: float,
               ego_lat_bias: float = 0.0) -> LeaderSample:
        """Process one /object_info frame. Returns the sample to publish (valid may be False)."""
        n_objects = len(objs)
        cands = self.candidates(objs)
        matched = self._match(stamp, cands)

        # cut-in: a clearly nearer candidate persisting for cutin_frames frames replaces the leader
        if matched is not None and cands and cands[0] is not matched and \
                matched.x - cands[0].x > self.cutin_margin_m:
            self._cutin_count += 1
            if self._cutin_count >= self.cutin_frames:
                self._reset_track()
                matched = None
        else:
            self._cutin_count = 0

        if matched is None:
            if self.has_track and self.last_obs_t is not None and stamp - self.last_obs_t <= self.max_gap_s:
                # detection gap: coast the previous sample
                return self._coast(stamp, v_ego, d_ego, n_objects)
            # track lost (or none yet): start a new one on the nearest candidate
            self._reset_track()
            if not cands:
                return LeaderSample(stamp=stamp, valid=False, observed=False, leader_id=0,
                                    d_ego=d_ego, v_ego=v_ego, n_objects=n_objects, age=float('inf'))
            matched = cands[0]
            self.leader_id = self._next_id
            self._next_id += 1

        return self._observe(stamp, matched, v_ego, d_ego, n_objects)

    def _observe(self, stamp, o: Obj, v_ego, d_ego, n_objects) -> LeaderSample:
        if self.last_obs_t is not None and stamp <= self.last_obs_t:
            # duplicate / out-of-order stamp: ignore for kinematics, re-emit the last sample
            if self.last_sample is not None:
                return self.last_sample
        g = o.x - self.lidar_to_front_m
        self.t_hist.append(stamp); self.g_hist.append(g); self.vego_hist.append(v_ego)
        self.dego_hist.append(d_ego); self.lat_hist.append(o.y - self.lateral_offset)
        self._trim(stamp)
        self.last_obs_t, self.last_x, self.last_y = stamp, o.x, o.y

        cd = _central(self.t_hist, self.g_hist)
        if cd is not None:
            tc, dgdt = cd
            self.v_rel = dgdt
            v_ego_c = self.vego_hist[-2]
            self.vraw_t.append(tc); self.vraw.append(v_ego_c + dgdt)
            ca = _central(self.vraw_t, self.vraw)
            if ca is not None:
                ta, a_raw = ca
                self.araw_t.append(ta); self.araw.append(a_raw)

        # emit the sample at the time where d, v and a are all defined
        if self.araw_t:
            t_s = self.araw_t[-1]
            idx = self._index_of(t_s)
            v_raw = self.vraw[-2]
            v = _moving_average(list(self.vraw_t)[:-1], list(self.vraw)[:-1], self.v_ma_window_s)
            a_raw = self.araw[-1]
            a = _moving_average(self.araw_t, self.araw, self.a_ma_window_s)
        elif self.vraw_t:
            t_s = self.vraw_t[-1]
            idx = self._index_of(t_s)
            v_raw = v = self.vraw[-1]
            a_raw = a = float('nan')
        else:
            t_s, idx = stamp, len(self.t_hist) - 1
            v_raw = v = a_raw = a = float('nan')
        g_s = self.g_hist[idx]
        d_ego_s = self.dego_hist[idx]
        s = LeaderSample(stamp=t_s, valid=True, observed=True, leader_id=self.leader_id,
                         d=d_ego_s - g_s - self.leader_length_m, v=v, v_raw=v_raw, a=a, a_raw=a_raw,
                         g=g_s, lat=self.lat_hist[idx], d_ego=d_ego_s, v_ego=self.vego_hist[idx],
                         age=0.0, n_objects=n_objects)
        self.last_sample = s
        return s

    def _index_of(self, t):
        for i in range(len(self.t_hist) - 1, -1, -1):
            if abs(self.t_hist[i] - t) < 1e-6:
                return i
        return len(self.t_hist) - 1

    def _coast(self, stamp, v_ego, d_ego, n_objects) -> LeaderSample:
        age = stamp - self.last_obs_t
        ls = self.last_sample
        if ls is None:
            return LeaderSample(stamp=stamp, valid=False, observed=False, leader_id=self.leader_id,
                                d_ego=d_ego, v_ego=v_ego, n_objects=n_objects, age=age)
        dt = stamp - ls.stamp
        v = ls.v if not math.isnan(ls.v) else 0.0
        s = LeaderSample(stamp=stamp, valid=age <= self.max_gap_s, observed=False, leader_id=ls.leader_id,
                         d=ls.d - v * dt, v=ls.v, v_raw=ls.v_raw, a=ls.a, a_raw=ls.a_raw,
                         g=ls.g + (ls.v - ls.v_ego) * dt if not math.isnan(ls.v) else ls.g,
                         lat=ls.lat, d_ego=d_ego, v_ego=v_ego, age=age, n_objects=n_objects)
        return s
