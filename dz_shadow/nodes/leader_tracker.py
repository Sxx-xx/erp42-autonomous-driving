#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""leader_tracker.py -- pick the preceding vehicle from /object_info and publish /dz/leader (LeaderState).

Shadow mode: publishes nothing but /dz/leader. Never touches /ctrl_cmd or /ERP42_* commands.

Subscribes
  /object_info      vehicle_msgs/ObjectInfo   adaptive_clustering centroids, LiDAR frame (x forward, y left) [m]
  /odom/filtered    nav_msgs/Odometry         UTM position (gps_umd utm_odometry_node, patched)
  /ublox/navpvt     ublox_msgs/NavPVT         heading (patched node publishes headMot_deg - 180)
  /ERP42_velocity   control_msgs/Velocity     ERP42 speed feedback (raw, km/h x 10 -> ~ego_speed_scale)

Stop line: ~stopline_utm_x/~stopline_utm_y (+ optional ~stopline_heading_deg, compass deg) or
~stopline_wp_index into ~path_file (erp42_control_ob/path/*.txt, as erp42_planner_cits.py).
"""
import math
import os
import sys
import threading

import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from dz_shadow.msg import LeaderState
from dz_shadow.geometry import StopLine, read_path_txt, stopline_from_waypoint, wrap180, heading_from_points
from dz_shadow.leader import LeaderTracker, Obj

try:
    from vehicle_msgs.msg import ObjectInfo
except ImportError as e:  # pragma: no cover
    rospy.logfatal('vehicle_msgs not found: %s', e)
    raise
try:
    from control_msgs.msg import Velocity
except ImportError:
    Velocity = None
try:
    from ublox_msgs.msg import NavPVT
except ImportError:
    NavPVT = None


class LeaderTrackerNode(object):
    def __init__(self):
        rospy.init_node('leader_tracker')
        gp = rospy.get_param
        # leader selection
        self.tracker = LeaderTracker(
            half_width=gp('~half_width_m', 1.75), min_range=gp('~min_range_m', 2.0),
            max_range=gp('~max_range_m', 60.0), lateral_offset=gp('~lateral_offset_m', 0.0),
            max_gap_s=gp('~max_gap_s', 0.5), gate_long_m=gp('~gate_long_m', 2.5), gate_lat_m=gp('~gate_lat_m', 1.5),
            v_ma_window_s=gp('~v_ma_window_s', 0.3), a_ma_window_s=gp('~a_ma_window_s', 0.3),
            lidar_to_front_m=gp('~lidar_to_front_m', 0.0), leader_length_m=gp('~leader_length_m', 0.0),
            min_width_m=gp('~min_width_m', 0.0), max_width_m=gp('~max_width_m', 4.0),
            cutin_margin_m=gp('~cutin_margin_m', 3.0), cutin_frames=int(gp('~cutin_frames', 3)))
        # axis convention of /object_info (default: x forward, y left as used by the ERP42 stack)
        self.forward_axis = gp('~lidar_forward_axis', 'x')
        self.left_sign = float(gp('~lidar_left_sign', 1.0))
        # ego
        self.ego_speed_source = gp('~ego_speed_source', 'erp42')      # erp42 | odom
        self.ego_speed_scale = float(gp('~ego_speed_scale', 1.0 / 36.0))  # raw ERP42 (km/h x 10) -> m/s
        self.ego_speed_abs = bool(gp('~ego_speed_abs', True))         # see cb_vel: sign of the ERP42 feedback is unreliable
        self.gps_to_front_m = float(gp('~gps_to_front_m', 0.0))
        self.heading_offset = float(gp('~navpvt_heading_offset_deg', 180.0))
        self.heading_source = gp('~heading_source', 'navpvt')          # navpvt | odom_track
        self.heading_check = bool(gp('~heading_check', True))
        self.min_speed_for_track_heading = float(gp('~min_speed_for_track_heading', 1.0))
        self.rate_hz = float(gp('~rate_hz', 10.0))
        self.odom_timeout = float(gp('~odom_timeout_s', 1.0))
        # stop line
        self.stopline = self._load_stopline()
        rospy.loginfo('[leader_tracker] stop line UTM (%.3f, %.3f), approach heading %s',
                      self.stopline.x, self.stopline.y,
                      ('%.1f deg' % self.stopline.approach_heading_deg) if self.stopline.approach_heading_deg is not None
                      else 'from ego heading (/ublox/navpvt %+.0f deg)' % self.heading_offset)

        self.lock = threading.Lock()
        self.ego_x = self.ego_y = None
        self.ego_t = None
        self.prev_odom = None
        self.v_odom = float('nan')
        self.heading_navpvt = None
        self.heading_track = None
        self.v_erp = float('nan')
        self.v_erp_t = None
        self.last_sample = None
        self.last_pub_stamp = None
        self._heading_warned = 0

        self.pub = rospy.Publisher('/dz/leader', LeaderState, queue_size=10)
        self.pub_dbg = rospy.Publisher('/dz/leader_debug', String, queue_size=1)
        rospy.Subscriber('/odom/filtered', Odometry, self.cb_odom, queue_size=5)
        if NavPVT is not None:
            rospy.Subscriber('/ublox/navpvt', NavPVT, self.cb_navpvt, queue_size=5)
        else:
            rospy.logwarn('[leader_tracker] ublox_msgs not available; heading from odom track only')
            self.heading_source = 'odom_track'
        if Velocity is not None:
            rospy.Subscriber('/ERP42_velocity', Velocity, self.cb_vel, queue_size=5)
        else:
            rospy.logwarn('[leader_tracker] control_msgs not available; ego speed from odom')
            self.ego_speed_source = 'odom'
        rospy.Subscriber('/object_info', ObjectInfo, self.cb_objects, queue_size=2)
        rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.loginfo('[leader_tracker] ready (shadow mode: no control output)')

    # ------------------------------------------------------------------ parameters
    def _load_stopline(self):
        gp = rospy.get_param
        wp = int(gp('~stopline_wp_index', -1))
        hdg = gp('~stopline_heading_deg', float('nan'))
        try:
            hdg = None if hdg is None or hdg == '' else float(hdg)
        except (TypeError, ValueError):
            rospy.logwarn('[leader_tracker] ~stopline_heading_deg=%r not a number; using the ego heading', hdg)
            hdg = None
        if hdg is not None and math.isnan(hdg):
            hdg = None
        if wp >= 0:
            path_file = gp('~path_file', '')
            if not path_file:
                import rospkg
                path_file = os.path.join(rospkg.RosPack().get_path('erp42_control_ob'), 'path', '24_kcity_bon.txt')
            elif not os.path.isabs(path_file):
                import rospkg
                path_file = os.path.join(rospkg.RosPack().get_path('erp42_control_ob'), 'path', path_file)
            pts = read_path_txt(path_file)
            x, y, h = stopline_from_waypoint(pts, wp, int(gp('~stopline_tangent_span', 5)))
            rospy.loginfo('[leader_tracker] stop line from waypoint %d of %s', wp, path_file)
            return StopLine(x, y, hdg if hdg is not None else h)
        x = gp('~stopline_utm_x', None)
        y = gp('~stopline_utm_y', None)
        if x is None or y is None:
            rospy.logfatal('[leader_tracker] set ~stopline_utm_x/~stopline_utm_y or ~stopline_wp_index')
            sys.exit(2)
        return StopLine(float(x), float(y), hdg)

    # ------------------------------------------------------------------ callbacks
    def cb_odom(self, msg):
        t = msg.header.stamp.to_sec() if msg.header.stamp.to_sec() > 0 else rospy.Time.now().to_sec()
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        with self.lock:
            if self.prev_odom is not None:
                px, py, pt = self.prev_odom
                dt = t - pt
                if dt > 1e-3:
                    dist = math.hypot(x - px, y - py)
                    self.v_odom = dist / dt
                    if self.v_odom >= self.min_speed_for_track_heading and dist > 0.05:
                        self.heading_track = heading_from_points(px, py, x, y)
            self.prev_odom = (x, y, t)
            self.ego_x, self.ego_y, self.ego_t = x, y, t

    def cb_navpvt(self, msg):
        with self.lock:
            self.heading_navpvt = (float(msg.heading) + self.heading_offset) % 360.0

    def cb_vel(self, msg):
        with self.lock:
            v = float(msg.velocity) * self.ego_speed_scale
            # ERP42_status.py Speed_Conv negates the value when bit 7 of the LOW speed byte is set, so the
            # feedback flips sign for raw 128..255 (12.8-25.5 km/h). The magnitude is right; forward driving only.
            self.v_erp = abs(v) if self.ego_speed_abs else v
            self.v_erp_t = rospy.Time.now().to_sec()

    def _ego_state(self):
        """(x, y, heading_deg or None, v_ego) under the lock."""
        if self.heading_source == 'odom_track':
            hdg = self.heading_track
        else:
            hdg = self.heading_navpvt if self.heading_navpvt is not None else self.heading_track
        if self.heading_check and self.heading_navpvt is not None and self.heading_track is not None:
            diff = abs(wrap180(self.heading_navpvt - self.heading_track))
            if diff > 90.0 and self._heading_warned < 20:
                self._heading_warned += 1
                rospy.logwarn_throttle(2.0, '[leader_tracker] navpvt heading (%.0f, offset %+.0f) differs from the '
                                       'odom track heading (%.0f) by %.0f deg -- check ~navpvt_heading_offset_deg',
                                       self.heading_navpvt, self.heading_offset, self.heading_track, diff)
        if self.ego_speed_source == 'odom':
            v = self.v_odom
        else:
            v = self.v_erp
            if self.v_erp_t is None or rospy.Time.now().to_sec() - self.v_erp_t > 1.0:
                v = self.v_odom  # fall back to GNSS speed when the ERP42 feedback is stale
        return self.ego_x, self.ego_y, hdg, v

    def cb_objects(self, msg):
        stamp = msg.header.stamp.to_sec() if msg.header.stamp.to_sec() > 0 else rospy.Time.now().to_sec()
        objs = []
        n = min(len(msg.centerX), len(msg.centerY))
        for i in range(n):
            cx, cy = float(msg.centerX[i]), float(msg.centerY[i])
            if self.forward_axis == 'y':
                fx, fy = cy, -cx * self.left_sign
            else:
                fx, fy = cx, cy * self.left_sign
            w = float(msg.lengthX[i]) if i < len(msg.lengthX) else 0.0
            h = float(msg.lengthY[i]) if i < len(msg.lengthY) else 0.0
            objs.append(Obj(fx, fy, w, h))
        with self.lock:
            ex, ey, hdg, v_ego = self._ego_state()
            if ex is None or (self.ego_t is not None and stamp - self.ego_t > self.odom_timeout):
                d_ego, lat_sl = float('nan'), float('nan')
            else:
                d_raw, lat_sl = self.stopline.distance_from(ex, ey, hdg)
                d_ego = d_raw - self.gps_to_front_m
            sample = self.tracker.update(stamp, objs, v_ego if not math.isnan(v_ego) else 0.0, d_ego)
            self.last_sample = sample
            self.last_lat_sl = lat_sl
        self.publish(sample)

    def on_timer(self, _evt):
        """Keep /dz/leader alive at ~rate_hz when /object_info is silent (coasting / invalid)."""
        with self.lock:
            s = self.last_sample
            if s is None:
                return
            now = rospy.Time.now().to_sec()
            if self.last_pub_stamp is not None and now - self.last_pub_stamp < 1.5 / self.rate_hz:
                return
            if self.tracker.last_obs_t is None:
                return
            ex, ey, hdg, v_ego = self._ego_state()
            d_ego = float('nan')
            if ex is not None:
                d_ego = self.stopline.distance_from(ex, ey, hdg)[0] - self.gps_to_front_m
            sample = self.tracker._coast(now, v_ego if not math.isnan(v_ego) else 0.0, d_ego, 0)
            sample.valid = sample.valid and (now - self.tracker.last_obs_t <= self.tracker.max_gap_s)
        self.publish(sample)

    def publish(self, s):
        m = LeaderState()
        m.header.stamp = rospy.Time.from_sec(s.stamp)
        m.header.frame_id = 'stopline'
        m.valid = bool(s.valid)
        m.observed = bool(s.observed)
        m.leader_id = int(s.leader_id)
        for k in ('d', 'v', 'v_raw', 'a', 'a_raw', 'g', 'lat', 'd_ego', 'v_ego', 'age'):
            val = getattr(s, k)
            setattr(m, k, float(val) if val is not None else float('nan'))
        m.n_objects = int(s.n_objects)
        self.pub.publish(m)
        self.last_pub_stamp = rospy.Time.now().to_sec()
        if self.pub_dbg.get_num_connections() > 0:
            self.pub_dbg.publish(String(data='id=%d valid=%d obs=%d d=%.2f v=%.2f a=%.2f g=%.2f d_ego=%.2f v_ego=%.2f n=%d' % (
                m.leader_id, m.valid, m.observed, m.d, m.v, m.a, m.g, m.d_ego, m.v_ego, m.n_objects)))


if __name__ == '__main__':
    try:
        LeaderTrackerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
