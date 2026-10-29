#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fake_sensors.py -- bench test publisher imitating /object_info, /odom/filtered, /ublox/navpvt, /ERP42_velocity.

Scenario (parameters): ego drives north (heading 0 deg) at ~v_ego toward a stop line at ~stopline_utm_y with the
leader ~gap0 m ahead. The leader keeps ~v_lead until ~t_brake s, then decelerates at ~decel (0 = goes through).
Optionally publishes /v2x_data (Spat_new) turning yellow at ~t_yellow (set ~publish_spat false when spat_sim_dz runs).
Noise: ~noise_xy (m) on the LiDAR centroid. Also publishes a second, off-lane object as a distractor.
"""
import math
import random

import rospy
from nav_msgs.msg import Odometry

from vehicle_msgs.msg import ObjectInfo
try:
    from control_msgs.msg import Velocity
except ImportError:
    Velocity = None
try:
    from ublox_msgs.msg import NavPVT
except ImportError:
    NavPVT = None
try:
    from v2x_msgs.msg import Spat_new, IntersectionState, MovementState, MovementEvent, TimeChangeDetails
except ImportError:
    Spat_new = None


def main():
    rospy.init_node('fake_sensors')
    gp = rospy.get_param
    v_ego = float(gp('~v_ego', 6.0)); v_lead = float(gp('~v_lead', 6.0))
    gap0 = float(gp('~gap0', 12.0)); y_sl = float(gp('~stopline_utm_y', 100.0)); x_sl = float(gp('~stopline_utm_x', 0.0))
    d0_lead = float(gp('~d0_lead', 60.0))        # leader front -> stop line at t = 0
    t_brake = float(gp('~t_brake', 1e9)); decel = float(gp('~decel', 0.0))
    t_yellow = float(gp('~t_yellow', 5.0)); yellow_s = float(gp('~yellow_s', 4.0)); red_s = float(gp('~red_s', 10.0))
    publish_spat = bool(gp('~publish_spat', True)); iid = int(gp('~intersection_id', 200)); sg = int(gp('~signal_group', 1))
    noise = float(gp('~noise_xy', 0.03)); rate_hz = float(gp('~rate_hz', 10.0)); heading_offset = float(gp('~navpvt_heading_offset_deg', 180.0))
    scale = float(gp('~ego_speed_scale', 1.0 / 36.0)); seed = int(gp('~seed', 1))
    rng = random.Random(seed)

    pub_obj = rospy.Publisher('/object_info', ObjectInfo, queue_size=2)
    pub_odom = rospy.Publisher('/odom/filtered', Odometry, queue_size=2)
    pub_vel = rospy.Publisher('/ERP42_velocity', Velocity, queue_size=2) if Velocity else None
    pub_pvt = rospy.Publisher('/ublox/navpvt', NavPVT, queue_size=2) if NavPVT else None
    pub_spat = rospy.Publisher('/v2x_data', Spat_new, queue_size=1) if (Spat_new and publish_spat) else None

    t_start = rospy.Time.now().to_sec()
    rate = rospy.Rate(rate_hz)
    lead_y = y_sl - d0_lead            # leader front position (north)
    ego_y = lead_y - gap0              # ego front bumper == GNSS antenna == LiDAR origin (all offsets 0)
    v_l = v_lead
    t_prev = t_start
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        t = now.to_sec() - t_start
        dt = now.to_sec() - t_prev; t_prev = now.to_sec()
        if t >= t_brake and decel > 0:
            v_l = max(0.0, v_l - decel * dt)
        lead_y += v_l * dt
        ego_y += v_ego * dt
        gap = lead_y - ego_y

        oi = ObjectInfo(); oi.header.stamp = now; oi.header.frame_id = 'PandarXT-16'
        oi.centerX = [gap + rng.gauss(0, noise), 0.5 * gap + 3.0]; oi.centerY = [rng.gauss(0, noise), 4.0]
        oi.lengthX = [1.8, 0.6]; oi.lengthY = [1.2, 0.8]; oi.objectCounts = 2
        pub_obj.publish(oi)

        od = Odometry(); od.header.stamp = now; od.header.frame_id = 'gps/utm_52'
        od.pose.pose.position.x = x_sl; od.pose.pose.position.y = ego_y; od.pose.pose.orientation.w = 1.0
        pub_odom.publish(od)
        if pub_vel:
            pub_vel.publish(Velocity(velocity=v_ego / scale))
        if pub_pvt:
            m = NavPVT(); m.heading = int(round(0.0 - heading_offset))  # int32 field; true heading 0 (north) as the patched node encodes it
            pub_pvt.publish(m)
        if pub_spat:
            if t < t_yellow: state, rem = 'protected-Movement-Allowed', t_yellow - t
            elif t < t_yellow + yellow_s: state, rem = 'permissive-clearance', t_yellow + yellow_s - t
            elif t < t_yellow + yellow_s + red_s: state, rem = 'stop-And-Remain', t_yellow + yellow_s + red_s - t
            else: state, rem = 'protected-Movement-Allowed', 30.0
            sp = Spat_new(); sp.header.stamp = now
            ist = IntersectionState(); ist.id.id = iid
            ms = MovementState(); ms.signalGroup = sg; ms.movementName = 'STR'
            ev = MovementEvent(); ev.event_state = state
            tcd = TimeChangeDetails(); tcd.minEndTime = int(rem * 10); tcd.maxEndTime = tcd.minEndTime; ev.timing = tcd
            ms.state_time_speed.append(ev); ist.states.append(ms); sp.interchanges.append(ist)
            pub_spat.publish(sp)
        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
