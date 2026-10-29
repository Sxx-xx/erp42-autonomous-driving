# -*- coding: utf-8 -*-
"""Stop-line geometry in UTM. No ROS imports (unit-testable).

Conventions (match the ERP42 stack):
  * /odom/filtered position = UTM easting (x), northing (y)  [m]
  * heading = compass heading in degrees, clockwise from north (u-blox headMot convention);
    the patched ublox node publishes NavPVT.heading = headMot_deg - 180, so the tracker adds
    ~navpvt_heading_offset_deg (default 180) before using it.
"""
import math
from typing import List, Optional, Sequence, Tuple


def wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def heading_unit(heading_deg: float) -> Tuple[float, float]:
    """Unit vector (east, north) of a compass heading."""
    h = math.radians(heading_deg)
    return math.sin(h), math.cos(h)


def heading_from_points(x0: float, y0: float, x1: float, y1: float) -> float:
    """Compass heading [deg, 0..360) of the direction from (x0, y0) to (x1, y1) in UTM."""
    return math.degrees(math.atan2(x1 - x0, y1 - y0)) % 360.0


def along_track(px: float, py: float, sx: float, sy: float, heading_deg: float) -> float:
    """Signed distance from point p to point s along the heading (positive = s is ahead of p)."""
    ux, uy = heading_unit(heading_deg)
    return (sx - px) * ux + (sy - py) * uy


def cross_track(px: float, py: float, sx: float, sy: float, heading_deg: float) -> float:
    """Signed lateral offset of s relative to the line through p with the heading (+ = left)."""
    ux, uy = heading_unit(heading_deg)
    # left of the heading direction is (-uy, ux)
    return (sx - px) * (-uy) + (sy - py) * ux


def read_path_txt(path: str) -> List[Tuple[float, float, float]]:
    """erp42_control_ob/path/*.txt : 'UTM_x UTM_y target_speed' per line."""
    pts = []
    with open(path, 'r') as f:
        for line in f:
            tmp = line.split()
            if len(tmp) < 2:
                continue
            v = float(tmp[2]) if len(tmp) > 2 else 0.0
            pts.append((float(tmp[0]), float(tmp[1]), v))
    return pts


def stopline_from_waypoint(pts: Sequence[Tuple[float, float, float]], idx: int,
                           tangent_span: int = 5) -> Tuple[float, float, float]:
    """Stop line = waypoint idx (as erp42_planner_cits.py keys intersections by waypoint index).
    Approach heading = direction from waypoint idx - tangent_span to idx."""
    if idx < 0 or idx >= len(pts):
        raise IndexError('stopline_wp_index %d outside path (%d points)' % (idx, len(pts)))
    j = max(0, idx - tangent_span)
    if j == idx:
        j, idx2 = idx, min(len(pts) - 1, idx + tangent_span)
        hdg = heading_from_points(pts[j][0], pts[j][1], pts[idx2][0], pts[idx2][1])
    else:
        hdg = heading_from_points(pts[j][0], pts[j][1], pts[idx][0], pts[idx][1])
    return pts[idx][0], pts[idx][1], hdg


class StopLine(object):
    """Stop line as a point in UTM plus the approach heading used for the longitudinal projection.

    approach_heading_deg may be None: then the caller passes the ego heading at every query
    (less robust at low speed, since GNSS course heading is undefined when the car is stopped)."""

    def __init__(self, x: float, y: float, approach_heading_deg: Optional[float] = None):
        self.x = float(x)
        self.y = float(y)
        self.approach_heading_deg = approach_heading_deg

    def distance_from(self, ex: float, ey: float, ego_heading_deg: Optional[float]) -> Tuple[float, float]:
        """(longitudinal distance ego->stop line, lateral offset of the stop line vs ego track).
        Uses the fixed approach heading when configured, else the ego heading."""
        hdg = self.approach_heading_deg if self.approach_heading_deg is not None else ego_heading_deg
        if hdg is None:
            return float('nan'), float('nan')
        return along_track(ex, ey, self.x, self.y, hdg), cross_track(ex, ey, self.x, self.y, hdg)
