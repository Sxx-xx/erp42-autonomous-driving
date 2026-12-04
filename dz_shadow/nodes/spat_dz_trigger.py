#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""spat_dz_trigger.py -- decides WHEN the virtual signal turns yellow and publishes /dz/trigger (std_msgs/Empty).

~mode auto   : watches /dz/leader; when the leader's d/v enters the dilemma band [~band_lo, ~band_hi] (2.5-5.5 s)
               while the simulator is armed (/dz/sim_status), fires at a random tt inside the band.
~mode manual : passenger key input (press 'y' + Enter in this node's terminal) -> /dz/trigger. Anyone can also
               publish:  rostopic pub /dz/trigger std_msgs/Empty "{}" -1
~mode free   : nothing to do (spat_sim_dz cycles by itself); the node exits.
"""
import json
import sys
import threading
from collections import deque

import rospy
from std_msgs.msg import Empty, String

from dz_shadow.msg import LeaderState
from dz_shadow.spat_phase import BandTrigger


class TriggerNode(object):
    def __init__(self):
        rospy.init_node('spat_dz_trigger')
        gp = rospy.get_param
        self.mode = gp('~mode', 'auto')
        self.pub = rospy.Publisher('/dz/trigger', Empty, queue_size=1)
        self.pub_dbg = rospy.Publisher('/dz/trigger_status', String, queue_size=1)
        self.dego_hist = deque()     # (t, d_ego) over the last second
        self.armed = True            # assume armed when no simulator status is available (real OBU / original sim)
        self.sim_state = None
        self.last_status_t = None
        self.require_sim_status = bool(gp('~require_sim_status', True))
        self.lock = threading.Lock()
        rospy.Subscriber('/dz/sim_status', String, self.cb_status, queue_size=1)
        if self.mode == 'auto':
            seed = int(gp('~seed', -1))
            self.band = BandTrigger(band_lo=float(gp('~band_lo', 2.5)), band_hi=float(gp('~band_hi', 5.5)),
                                    rearm_gap_s=float(gp('~rearm_gap_s', 3.0)), seed=None if seed < 0 else seed)
            self.v_min = float(gp('~v_min', 0.5))
            rospy.Subscriber('/dz/leader', LeaderState, self.cb_leader, queue_size=10)
            rospy.loginfo('[spat_dz_trigger] auto: yellow when leader d/v in [%.1f, %.1f] s (random point inside)',
                          self.band.band_lo, self.band.band_hi)
        elif self.mode == 'manual':
            rospy.loginfo("[spat_dz_trigger] manual: press 'y' + Enter here, or: rostopic pub /dz/trigger std_msgs/Empty '{}' -1")
            threading.Thread(target=self.keyboard, daemon=True).start()
        elif self.mode == 'free':
            rospy.loginfo('[spat_dz_trigger] mode free: simulator cycles by itself, nothing to do')
            rospy.signal_shutdown('free mode')
        else:
            rospy.logfatal('[spat_dz_trigger] unknown ~mode %r (auto | manual | free)', self.mode)
            sys.exit(2)

    def cb_status(self, msg):
        try:
            st = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.armed = bool(st.get('armed', False)) and st.get('state') == 'GREEN'
            self.sim_state = st.get('state')
            self.last_status_t = rospy.Time.now().to_sec()

    def fire(self, why):
        rospy.logwarn('[spat_dz_trigger] >>> YELLOW trigger (%s)', why)
        self.pub.publish(Empty())

    def cb_leader(self, m):
        now = rospy.Time.now().to_sec()
        with self.lock:
            armed = self.armed
            if self.require_sim_status and self.last_status_t is None:
                armed = False
            if self.last_status_t is not None and now - self.last_status_t > 2.0:
                armed = False
        valid = bool(m.valid) and m.v > self.v_min and m.d > 0
        # Ego moving AWAY from the stop line (driving/reversing back to the start): the ERP42 speed feedback is
        # unsigned, so the leader looks like it approaches. Ignore the leader while d_ego grows.
        if m.d_ego == m.d_ego:
            self.dego_hist.append((now, float(m.d_ego)))
            while self.dego_hist and now - self.dego_hist[0][0] > 1.0:
                self.dego_hist.popleft()
            if now - self.dego_hist[0][0] >= 0.5 and m.d_ego - self.dego_hist[0][1] > 0.3:
                valid = False
        tt = (m.d / m.v) if valid else None
        if self.band.update(now, armed, valid, tt):
            self.fire('leader d/v = %.2f s (target %.2f s), d = %.1f m, v = %.2f m/s' % (tt, self.band.target_tt, m.d, m.v))
        if self.pub_dbg.get_num_connections() > 0:
            st = self.band.status(); st.update({'armed': armed, 'tt': tt, 'sim_state': self.sim_state})
            self.pub_dbg.publish(String(data=json.dumps(st)))

    def keyboard(self):
        if not sys.stdin or not sys.stdin.isatty():
            rospy.logwarn('[spat_dz_trigger] stdin is not a terminal (started from roslaunch?) -- key input disabled; '
                          "use: rostopic pub /dz/trigger std_msgs/Empty '{}' -1")
            return
        while not rospy.is_shutdown():
            try:
                line = sys.stdin.readline()
            except (IOError, ValueError):
                return
            if not line:
                return
            if line.strip().lower() in ('y', 'yellow', ''):
                self.fire('key')


if __name__ == '__main__':
    try:
        TriggerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
