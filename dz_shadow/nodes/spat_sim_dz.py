#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""spat_sim_dz.py -- SPaT simulator clone (v2x_msgs/Spat_new, same layout as v2x_signal_simulator.py) with an
external yellow trigger. The original simulator has no trigger interface and is left untouched.

  GREEN  : random U(~green_min_s, ~green_max_s); afterwards "armed" and waiting for a yellow request
           (~mode auto/manual) or switching by itself (~mode free). ~green_timeout_s > 0 forces yellow.
  YELLOW : ~yellow_s (4.0)      RED : ~red_s (10.0)

Subscribes /dz/trigger (std_msgs/Empty) = yellow request.
Publishes  /v2x_data (Spat_new) at ~rate_hz, immediately on every phase change, and /dz/sim_status (String JSON).
"""
import json
import time

import rospy
from std_msgs.msg import Empty, String

from dz_shadow.spat_phase import PhaseSequencer, SAE

from v2x_msgs.msg import Spat_new, IntersectionState, MovementState, MovementEvent, TimeChangeDetails


class SpatSimDZ(object):
    def __init__(self):
        rospy.init_node('spat_sim_dz')
        gp = rospy.get_param
        self.iid = int(gp('~intersection_id', 200))
        self.sg = int(gp('~signal_group', 1))
        self.movement_name = gp('~movement_name', 'STR')
        self.rate_hz = float(gp('~rate_hz', 10.0))
        seed = gp('~seed', -1)
        self.seq = PhaseSequencer(mode=gp('~mode', 'auto'), green_min_s=float(gp('~green_min_s', 15.0)),
                                  green_max_s=float(gp('~green_max_s', 40.0)), yellow_s=float(gp('~yellow_s', 4.0)),
                                  red_s=float(gp('~red_s', 10.0)), green_timeout_s=float(gp('~green_timeout_s', 0.0)),
                                  start_state=gp('~start_state', 'GREEN'), seed=None if int(seed) < 0 else int(seed))
        self.pub = rospy.Publisher('/v2x_data', Spat_new, queue_size=1)
        self.pub_status = rospy.Publisher('/dz/sim_status', String, queue_size=1, latch=True)
        rospy.Subscriber('/dz/trigger', Empty, self.cb_trigger, queue_size=5)
        self.seq.start(rospy.Time.now().to_sec())
        rospy.loginfo('[spat_sim_dz] iid %d sg %d mode %s; green %.0f-%.0f s (this green %.1f s), yellow %.1f s, red %.1f s',
                      self.iid, self.sg, self.seq.mode, self.seq.green_min_s, self.seq.green_max_s, self.seq.green_len,
                      self.seq.yellow_s, self.seq.red_s)

    def cb_trigger(self, _msg):
        now = rospy.Time.now().to_sec()
        if self.seq.request_yellow(now):
            rospy.logwarn('[spat_sim_dz] yellow request accepted (green %.1f s)', self.seq.elapsed(now))
            self.step(now)
        else:
            rospy.logwarn('[spat_sim_dz] yellow request ignored: state %s, armed %s (green %.1f / %.1f s)',
                          self.seq.state, self.seq.armed(now), self.seq.elapsed(now), self.seq.green_len)

    def message(self, now):
        msg = Spat_new()
        msg.header.stamp = rospy.Time.from_sec(now)
        msg.intersection_id = self.iid
        msg.status = 'active'
        msg.timeStamp = int(now * 1000) % (2 ** 16)
        istate = IntersectionState()
        istate.header.stamp = msg.header.stamp
        istate.id.id = self.iid
        istate.revision = 1
        istate.status = 0
        istate.moy = int(now / 60) % (2 ** 20)
        istate.timeStamp = int(now * 10) % (2 ** 16)
        m = MovementState()
        m.signalGroup = self.sg
        m.movementName = self.movement_name
        remaining = self.seq.remaining(now)
        ev = MovementEvent()
        ev.event_state = SAE[self.seq.state]
        tcd = TimeChangeDetails()
        tcd.startTime = 0
        tcd.minEndTime = int(round(remaining * 10))
        tcd.maxEndTime = tcd.minEndTime
        tcd.likelyTime = tcd.minEndTime
        tcd.confidence = 95
        ev.timing = tcd
        m.state_time_speed.append(ev)
        for st, t_start, t_end in self.seq.next_phases(now, 3):
            e2 = MovementEvent()
            e2.event_state = SAE[st]
            t2 = TimeChangeDetails()
            t2.startTime = int(round(t_start * 10))
            t2.minEndTime = int(round(t_end * 10))
            t2.maxEndTime = t2.minEndTime
            t2.likelyTime = t2.minEndTime
            t2.confidence = 90
            e2.timing = t2
            m.state_time_speed.append(e2)
        istate.states.append(m)
        msg.interchanges.append(istate)
        return msg

    def step(self, now):
        changed = self.seq.tick(now)
        if changed:
            rospy.logwarn('[spat_sim_dz] -> %s (%s)', self.seq.state, SAE[self.seq.state])
        self.pub.publish(self.message(now))
        st = self.seq.status(now)
        st['iid'] = self.iid; st['sg'] = self.sg
        self.pub_status.publish(String(data=json.dumps(st)))
        return changed

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            now = rospy.Time.now().to_sec()
            self.step(now)
            rospy.loginfo_throttle(2.0, '[spat_sim_dz] %s %.1fs left%s', self.seq.state, self.seq.remaining(now),
                                   ' (armed, waiting for trigger)' if self.seq.armed(now) else '')
            rate.sleep()


if __name__ == '__main__':
    try:
        SpatSimDZ().run()
    except rospy.ROSInterruptException:
        pass
