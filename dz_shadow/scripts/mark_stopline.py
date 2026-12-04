#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mark_stopline.py -- measure the stop line for dz_shadow.launch from the live GNSS topics.

  1) Stop with the FRONT BUMPER on the stop line (RTK FIX), then:
         rosrun dz_shadow mark_stopline.py point
     -> averages /odom/filtered for a few seconds -> stopline_utm_x / stopline_utm_y
  2) Go 20-30 m upstream, start the script and drive straight toward the stop line:
         rosrun dz_shadow mark_stopline.py heading
     -> compass heading of the driven track           -> stopline_heading_deg
  3) rosrun dz_shadow mark_stopline.py show            -> prints the roslaunch arguments

Results are kept in a small YAML file (default /ws/logs/stopline.yaml inside the container, else
~/dz_shadow_logs/stopline.yaml; change with --out). Nothing is published; this only subscribes.

Topics: /odom/filtered (nav_msgs/Odometry, UTM, GNSS antenna position)
        /ublox/navpvt  (ublox_msgs/NavPVT; the patched node publishes ONLY heading = headMot_deg - 180, all other
                        fields are zero, so the RTK state is taken from /ublox/fix instead)
        /ublox/fix     (sensor_msgs/NavSatFix; status 2 = carrier-phase FIXED in ublox_gps, covariance -> h-accuracy)
"""
import argparse
import datetime
import math
import os
import sys

import yaml

STATUS_GBAS_FIX = 2                   # NavSatFix.status set by ublox_gps when the carrier solution is FIXED


def default_out():
    base = '/ws/logs' if os.path.isdir('/ws/logs') else os.path.expanduser('~/dz_shadow_logs')
    return os.path.join(base, 'stopline.yaml')


def load(path):
    if os.path.isfile(path):
        with open(path, 'r') as f:
            return yaml.safe_load(f) or {}
    return {}


def save(path, data):
    d = os.path.dirname(path)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False, sort_keys=True)


def heading_from_points(x0, y0, x1, y1):
    """Compass heading [deg, 0..360) from (x0, y0) to (x1, y1) in UTM (x east, y north)."""
    return math.degrees(math.atan2(x1 - x0, y1 - y0)) % 360.0


def circular_mean_deg(values):
    s = sum(math.sin(math.radians(v)) for v in values)
    c = sum(math.cos(math.radians(v)) for v in values)
    return math.degrees(math.atan2(s, c)) % 360.0


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def mean_std(vals):
    n = len(vals)
    m = sum(vals) / n
    return m, math.sqrt(sum((v - m) ** 2 for v in vals) / n)


def rtk_text(fix):
    """fix = (NavSatFix.status.status, horizontal accuracy [m] or None) or None."""
    if fix is None:
        return 'unknown (no /ublox/fix)'
    status, hacc = fix
    acc = '' if hacc is None else ', h-acc %.2f m' % hacc
    if status == STATUS_GBAS_FIX:
        return 'RTK FIX' + acc
    if status < 0:
        return 'NO FIX'
    return 'not RTK-fixed (float/DGNSS/standalone%s)' % acc


def launch_args(data):
    parts = []
    if 'stopline_utm_x' in data:
        parts.append('stopline_utm_x:=%.3f stopline_utm_y:=%.3f' % (data['stopline_utm_x'], data['stopline_utm_y']))
    if 'stopline_heading_deg' in data:
        parts.append('stopline_heading_deg:=%.1f' % data['stopline_heading_deg'])
    return ' '.join(parts)


def show(data, path):
    if not data:
        print('nothing measured yet (%s)' % path)
        return
    print('--- %s' % path)
    for k in sorted(data):
        print('  %-28s %s' % (k, data[k]))
    missing = [k for k in ('stopline_utm_x', 'stopline_heading_deg') if k not in data]
    if missing:
        print('still missing: %s' % ', '.join('point' if k == 'stopline_utm_x' else 'heading' for k in missing))
    print('\nroslaunch dz_shadow dz_shadow.launch %s gps_to_front_m:=0.0 ...' % launch_args(data))


class Collector(object):
    """Buffers /odom/filtered positions and /ublox/navpvt headings/flags."""

    def __init__(self, heading_offset):
        import rospy
        from nav_msgs.msg import Odometry
        self.rospy = rospy
        self.offset = heading_offset
        self.xy = []          # (t, x, y)
        self.navpvt = []      # true compass heading, deg
        self.fix = None       # (status, horizontal accuracy m)
        rospy.Subscriber('/odom/filtered', Odometry, self.cb_odom, queue_size=50)
        from sensor_msgs.msg import NavSatFix
        rospy.Subscriber('/ublox/fix', NavSatFix, self.cb_fix, queue_size=10)
        try:
            from ublox_msgs.msg import NavPVT
            rospy.Subscriber('/ublox/navpvt', NavPVT, self.cb_pvt, queue_size=50)
        except ImportError:
            rospy.logwarn('ublox_msgs not available: no navpvt heading check')

    def cb_odom(self, m):
        self.xy.append((self.rospy.get_time(), m.pose.pose.position.x, m.pose.pose.position.y))

    def cb_fix(self, m):
        cov = m.position_covariance
        hacc = math.sqrt(max(cov[0], cov[4])) if m.position_covariance_type > 0 and max(cov[0], cov[4]) > 0 else None
        self.fix = (int(m.status.status), hacc)

    def cb_pvt(self, m):
        self.navpvt.append((float(m.heading) + self.offset) % 360.0)

    def wait_first(self, timeout):
        t_end = self.rospy.get_time() + timeout
        while not self.xy and not self.rospy.is_shutdown() and self.rospy.get_time() < t_end:
            self.rospy.sleep(0.1)
        return bool(self.xy)

    def reset(self):
        self.xy = []
        self.navpvt = []


def run_point(args, data):
    import rospy
    col = Collector(args.navpvt_offset)
    if not col.wait_first(args.timeout):
        print('ERROR: no /odom/filtered within %.0f s (ublox_device + fix_translator running?)' % args.timeout)
        return 1
    col.reset()
    print('averaging /odom/filtered for %.0f s -- keep the car still, front bumper on the stop line ...' % args.seconds)
    rospy.sleep(args.seconds)
    xy = list(col.xy)
    if len(xy) < 5:
        print('ERROR: only %d samples in %.0f s' % (len(xy), args.seconds))
        return 1
    mx, sx = mean_std([p[1] for p in xy])
    my, sy = mean_std([p[2] for p in xy])
    spread = max(math.hypot(p[1] - mx, p[2] - my) for p in xy)
    rtk = rtk_text(col.fix)
    print('  samples %d   x = %.3f (std %.3f)   y = %.3f (std %.3f)   max spread %.3f m   %s'
          % (len(xy), mx, sx, my, sy, spread, rtk))
    ok = True
    if spread > args.max_spread:
        print('  WARNING: positions spread over %.2f m (> %.2f) -- the car moved or the fix is noisy. NOT saved; '
              'stop the car and run again (or --force).' % (spread, args.max_spread))
        ok = False
    if not rtk.startswith('RTK FIX'):
        print('  WARNING: GNSS is %s -- the point can be off by decimetres to metres.' % rtk)
    if not ok and not args.force:
        return 2
    data.update({'stopline_utm_x': round(mx, 3), 'stopline_utm_y': round(my, 3),
                 'point_std_m': round(max(sx, sy), 3), 'point_samples': len(xy), 'point_rtk': rtk,
                 'point_time': datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')})
    save(args.out, data)
    print('saved -> %s' % args.out)
    if 'stopline_heading_deg' in data:
        d = math.hypot(mx - data.get('heading_end_x', mx), my - data.get('heading_end_y', my))
        print('(heading was measured earlier; its track ended %.1f m from this point)' % d)
    print('\n' + launch_args(data))
    return 0


def run_heading(args, data):
    import rospy
    col = Collector(args.navpvt_offset)
    if not col.wait_first(args.timeout):
        print('ERROR: no /odom/filtered within %.0f s (ublox_device + fix_translator running?)' % args.timeout)
        return 1
    col.reset()
    print('drive STRAIGHT toward the stop line; measuring until %.0f m are covered (Ctrl-C to stop early) ...'
          % args.distance)
    t_end = rospy.get_time() + args.max_time
    dist = 0.0
    while not rospy.is_shutdown() and rospy.get_time() < t_end:
        rospy.sleep(0.2)
        if len(col.xy) >= 2:
            dist = math.hypot(col.xy[-1][1] - col.xy[0][1], col.xy[-1][2] - col.xy[0][2])
            sys.stdout.write('\r  travelled %5.1f m' % dist)
            sys.stdout.flush()
            if dist >= args.distance:
                break
    print('')
    xy = list(col.xy)
    if len(xy) < 2 or dist < args.min_distance:
        print('ERROR: only %.1f m travelled (need >= %.1f m) -- drive further and run again.' % (dist, args.min_distance))
        return 1
    x0, y0, x1, y1 = xy[0][1], xy[0][2], xy[-1][1], xy[-1][2]
    hdg = heading_from_points(x0, y0, x1, y1)
    # straightness: largest lateral deviation of the samples from the chord
    ux, uy = math.sin(math.radians(hdg)), math.cos(math.radians(hdg))
    lat = max(abs(-(p[1] - x0) * uy + (p[2] - y0) * ux) for p in xy)
    rtk = rtk_text(col.fix)
    print('  track heading %.1f deg (compass, 0 = north, 90 = east) over %.1f m, max lateral deviation %.2f m, %s'
          % (hdg, dist, lat, rtk))
    if lat > args.max_lateral:
        print('  WARNING: the track was not straight (%.2f m > %.2f) -- repeat on a straight approach.' % (lat, args.max_lateral))
    if not rtk.startswith('RTK FIX'):
        print('  WARNING: GNSS is %s.' % rtk)
    if col.navpvt:
        hn = circular_mean_deg(col.navpvt[len(col.navpvt) // 2:])     # second half: already moving
        diff = wrap180(hn - hdg)
        print('  /ublox/navpvt heading %+.0f deg -> %.1f deg (differs from the track by %+.1f deg)'
              % (args.navpvt_offset, hn, diff))
        if abs(diff) > 20.0:
            print('  WARNING: navpvt and track headings disagree -- check ~navpvt_heading_offset_deg (unpatched ublox node?). '
                  'The saved value is the TRACK heading, which does not depend on that offset.')
        data['navpvt_heading_deg'] = round(hn, 1)
    data.update({'stopline_heading_deg': round(hdg, 1), 'heading_track_m': round(dist, 1),
                 'heading_max_lateral_m': round(lat, 2), 'heading_rtk': rtk,
                 'heading_end_x': round(x1, 3), 'heading_end_y': round(y1, 3),
                 'heading_time': datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')})
    save(args.out, data)
    print('saved -> %s' % args.out)
    print('\n' + launch_args(data))
    return 0


def main():
    ap = argparse.ArgumentParser(description='Measure the dz_shadow stop line (UTM point + approach heading).')
    ap.add_argument('mode', choices=['point', 'heading', 'show'])
    ap.add_argument('--out', default=default_out(), help='YAML file with the results (default: %(default)s)')
    ap.add_argument('--seconds', type=float, default=5.0, help='point: averaging time')
    ap.add_argument('--max-spread', type=float, default=0.10, help='point: reject if samples spread more than this [m]')
    ap.add_argument('--force', action='store_true', help='point: save even if the spread check fails')
    ap.add_argument('--distance', type=float, default=10.0, help='heading: stop after this travelled distance [m]')
    ap.add_argument('--min-distance', type=float, default=5.0, help='heading: minimum distance for a valid result [m]')
    ap.add_argument('--max-lateral', type=float, default=0.5, help='heading: straightness warning threshold [m]')
    ap.add_argument('--max-time', type=float, default=120.0, help='heading: give up after this long [s]')
    ap.add_argument('--timeout', type=float, default=10.0, help='wait for the first /odom/filtered message [s]')
    ap.add_argument('--navpvt-offset', type=float, default=180.0, help='added to NavPVT.heading (patched node: 180)')
    argv = [a for a in sys.argv[1:] if not a.startswith('__') and ':=' not in a]      # drop rosrun remappings
    args = ap.parse_args(argv)
    data = load(args.out)
    if args.mode == 'show':
        show(data, args.out)
        return 0
    import rospy
    rospy.init_node('mark_stopline', anonymous=True, disable_signals=False)
    try:
        return run_point(args, data) if args.mode == 'point' else run_heading(args, data)
    except rospy.ROSInterruptException:
        return 130


if __name__ == '__main__':
    sys.exit(main())
