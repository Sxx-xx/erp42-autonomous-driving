#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""rostest: with fake_sensors.py (leader braking at yellow onset), /dz/leader must become valid and /dz/decision must
report a yellow -> stages -> commit -> label sequence with actual label 'stop'. Run: rostest dz_shadow dz_shadow_fake.test"""
import json
import sys
import unittest

import rospy
import rostest
from std_msgs.msg import String

from dz_shadow.msg import LeaderState


class TestFakePipeline(unittest.TestCase):
    def setUp(self):
        rospy.init_node('test_fake_pipeline')
        self.leader_valid = 0
        self.events = []
        rospy.Subscriber('/dz/leader', LeaderState, self.cb_leader)
        rospy.Subscriber('/dz/decision', String, self.cb_decision)

    def cb_leader(self, m):
        if m.valid:
            self.leader_valid += 1

    def cb_decision(self, m):
        try:
            self.events.append(json.loads(m.data))
        except ValueError:
            pass

    def test_pipeline(self):
        t_end = rospy.Time.now() + rospy.Duration(45.0)
        while rospy.Time.now() < t_end and not rospy.is_shutdown():
            if any(e.get('event') == 'end' for e in self.events):
                break
            rospy.sleep(0.2)
        kinds = [e.get('event') for e in self.events]
        self.assertGreater(self.leader_valid, 20, 'leader_tracker never produced a valid leader')
        self.assertIn('yellow', kinds)
        self.assertIn('onset', kinds)
        self.assertIn('commit', kinds)
        self.assertIn('end', kinds)
        end = [e for e in self.events if e.get('event') == 'end'][0]
        self.assertEqual(end.get('label'), 'stop')
        self.assertEqual(end.get('decision'), 'STOP')


if __name__ == '__main__':
    rostest.rosrun('dz_shadow', 'test_fake_pipeline', TestFakePipeline, sys.argv)
