"""Exact motion of one double wishbone corner with rigid links, and the table the simulation reads.

Axes: x forward, y left, z up. All hardpoints are for the RIGHT wheel, so y < 0. The left wheel mirrors it.
Layout: pushrod on the upper arm, rocker with one damper, anti-roll bar driven from the rocker by a droplink.

    corner = Corner(points)          points: {name: xyz in meters}
    pose = corner.at(travel, rack)   where everything is for this wheel travel and rack shift
    table = build_table(corner, ...) what the simulation needs, on a grid
"""
import csv
import hashlib
import json

import numpy as np
import yaml

from .units import IN

POINTS = {
    'upper_front': 'upper arm, front chassis pivot', 'upper_rear': 'upper arm, rear chassis pivot',
    'lower_front': 'lower arm, front chassis pivot', 'lower_rear': 'lower arm, rear chassis pivot',
    'upper_ball': 'upper ball joint', 'lower_ball': 'lower ball joint',
    'tie_inner': 'tie rod on the rack (or chassis)', 'tie_outer': 'tie rod on the upright',
    'pushrod_arm': 'pushrod on the upper arm', 'pushrod_rocker': 'pushrod on the rocker',
    'rocker_axis_a': 'one point on the rocker axis', 'rocker_axis_b': 'another point on the rocker axis',
    'damper_rocker': 'damper on the rocker', 'damper_chassis': 'damper on the chassis',
    'droplink_rocker': 'droplink on the rocker', 'droplink_bar': 'droplink on the bar arm',
    'bar_axis': 'a point on the bar axis, which runs along y', 'wheel_center': 'wheel center',
}
# points that move, in the order the table stores them
MOVING = ['upper_ball', 'lower_ball', 'pushrod_rocker', 'pushrod_arm', 'damper_rocker', 'tie_inner', 'tie_outer',
          'wheel_center', 'droplink_rocker']
# what the simulation reads, in the order of transim/engine/suspension.h
COLUMNS = ['damper_length', 'damper_slope', 'bar_angle', 'bar_slope', 'dx_contact', 'dy_contact', 'dz_contact', 'toe',
           'camber', 'dx_wheel']


def read_hardpoints(path):
    """-> {'front': {name: xyz}, 'rear': {...}} in meters"""
    data = yaml.safe_load(open(path))
    scale = {'in': IN, 'mm': 1e-3, 'm': 1.0}[data['units']]
    out = {}
    for end in ('front', 'rear'):
        missing, extra = set(POINTS) - set(data[end]), set(data[end]) - set(POINTS)
        if missing or extra:
            raise ValueError(f'{path}, {end}: missing points {sorted(missing)}, unknown points {sorted(extra)}')
        out[end] = {name: np.array(data[end][name], float) * scale for name in POINTS}
        if out[end]['wheel_center'][1] >= 0:
            raise ValueError(f'{path}, {end}: give the right hand wheel, where y (left) is negative')
    return out


# ------------------------------------------------------------------------------------------------ geometry
def unit(a):
    return a / np.linalg.norm(a)


def rotation(axis, angle):
    """matrix that turns a vector about an axis through the origin (Rodrigues)"""
    x, y, z = unit(axis)
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def swing(p, a, axis, target, length):
    """Angle that swings point p about the axis through a until it sits `length` away from target.
    The distance condition becomes A cos t + B sin t = C, which has two answers. Take the one nearest zero."""
    u = unit(axis)
    center = a + u * np.dot(p - a, u)
    e1 = p - center
    e2 = np.cross(u, e1)
    d = center - target
    A, B, C = 2 * e1 @ d, 2 * e2 @ d, length**2 - d @ d - e1 @ e1
    r = np.hypot(A, B)
    if abs(C) > r:
        raise ValueError('the links cannot reach this position')
    middle, half = np.arctan2(B, A), np.arccos(C / r)
    roots = [(middle + s * half + np.pi) % (2 * np.pi) - np.pi for s in (1, -1)]
    return min(roots, key=abs)


class Corner:
    def __init__(self, points, wheel_radius=0.2032, camber=None, toe=None, ride=0.0):
        """camber, toe (rad): set the car up to these static angles, camber with a shim at the upper ball joint and
        toe with the tie rod length. ride (m): raise the car with the pushrod length. None leaves a link as drawn."""
        self.p, self.radius = points, wheel_radius
        length = lambda a, b: np.linalg.norm(points[a] - points[b])
        self.tie, self.push = length('tie_inner', 'tie_outer'), length('pushrod_rocker', 'pushrod_arm')
        self.drop, self.damper = length('droplink_rocker', 'droplink_bar'), length('damper_rocker', 'damper_chassis')
        self.shim = 0.0
        if ride:
            self._set_ride(ride)
        if camber is not None or toe is not None:
            self._set_angles(camber or 0.0, toe or 0.0)

    def pose(self, arm_angle, rack=0.0):
        """positions of every point when the lower arm has turned by arm_angle"""
        p, q = self.p, dict(self.p)
        seat = p['upper_ball'] + np.array([0, self.shim, 0])        # where the shim puts the ball joint on the upright

        # 1. lower arm turns, 2. upper arm follows because the upright keeps the ball joints apart
        lower_axis, upper_axis = p['lower_rear'] - p['lower_front'], p['upper_rear'] - p['upper_front']
        q['lower_ball'] = p['lower_front'] + rotation(lower_axis, arm_angle) @ (p['lower_ball'] - p['lower_front'])
        t = swing(p['upper_ball'], p['upper_front'], upper_axis, q['lower_ball'], np.linalg.norm(seat - p['lower_ball']))
        upper = rotation(upper_axis, t)
        for n in ('upper_ball', 'pushrod_arm'):
            q[n] = p['upper_front'] + upper @ (p[n] - p['upper_front'])

        # 3. upright: turn the old steering axis onto the new one, then steer until the tie rod fits
        k0, k1 = unit(seat - p['lower_ball']), unit(q['upper_ball'] - q['lower_ball'])
        v = np.cross(k0, k1)
        tilt = np.eye(3) if np.linalg.norm(v) < 1e-14 else rotation(v, np.arctan2(np.linalg.norm(v), k0 @ k1))
        q['tie_inner'] = p['tie_inner'] + np.array([0, rack, 0])
        t = swing(q['lower_ball'] + tilt @ (p['tie_outer'] - p['lower_ball']), q['lower_ball'], k1, q['tie_inner'], self.tie)
        upright = rotation(k1, t) @ tilt
        for n in ('tie_outer', 'wheel_center'):
            q[n] = q['lower_ball'] + upright @ (p[n] - p['lower_ball'])
        axle = upright @ np.array([0, 1.0, 0])                      # the wheel's spin axis, straight across as drawn
        q['toe'] = np.arctan2(-axle[0], axle[1])                    # + turns left, which is toe in for the right wheel
        q['camber'] = np.arcsin(axle[2])                            # + leans out at the top
        q['contact'] = q['lower_ball'] + upright @ (p['wheel_center'] - [0, 0, self.radius] - p['lower_ball'])

        # 4. rocker follows the pushrod, 5. bar follows the droplink
        rocker_axis = p['rocker_axis_b'] - p['rocker_axis_a']
        t = swing(p['pushrod_rocker'], p['rocker_axis_a'], rocker_axis, q['pushrod_arm'], self.push)
        rocker = rotation(rocker_axis, t)
        for n in ('pushrod_rocker', 'damper_rocker', 'droplink_rocker'):
            q[n] = p['rocker_axis_a'] + rocker @ (p[n] - p['rocker_axis_a'])
        q['bar_angle'] = swing(p['droplink_bar'], p['bar_axis'], np.array([0, 1.0, 0]), q['droplink_rocker'], self.drop)
        q['damper_length'] = np.linalg.norm(q['damper_rocker'] - p['damper_chassis'])
        return q

    def at(self, travel, rack=0.0):
        """pose with the wheel center `travel` above where it was drawn. Newton's method on the arm angle"""
        angle = 0.0
        height = lambda a: self.pose(a, rack)['wheel_center'][2] - self.p['wheel_center'][2] - travel
        for _ in range(30):
            error = height(angle)
            step = -error / ((height(angle + 1e-6) - error) / 1e-6)
            angle += np.clip(step, -0.05, 0.05)
            if abs(step) < 1e-12:
                break
        return self.pose(angle, rack)

    # ---- garage adjustments
    def _set_ride(self, ride):
        """pushrod length that gives the drawn damper length with the wheel `ride` lower against the body"""
        drawn = self.push

        def error(extra):
            self.push = drawn + extra
            return self.at(-ride)['damper_length'] - self.damper
        a, b = 0.0, 1e-3
        fa, fb = error(a), error(b)
        for _ in range(12):
            if abs(fb - fa) < 1e-13:
                break
            a, b, fa = b, b - fb * (b - a) / (fb - fa), fb
            fb = error(b)

    def _set_angles(self, camber, toe):
        """shim thickness and tie rod length together, Newton with two unknowns"""
        for _ in range(6):
            now = lambda: np.array([(q := self.at(0.0))['camber'], q['toe']])
            here = now()
            self.shim += 1e-3; by_shim = (now() - here) / 1e-3; self.shim -= 1e-3
            self.tie += 1e-4; by_tie = (now() - here) / 1e-4; self.tie -= 1e-4
            shim, tie = np.linalg.solve(np.stack([by_shim, by_tie], 1), np.array([camber, toe]) - here)
            self.shim += shim; self.tie += tie


# ------------------------------------------------------------------------------------------------ table
def build_table(corner, travel, racks, h=2e-5):
    """Values for the simulation and positions of the moving points on a grid of wheel travel and rack shift.
    Slopes are central differences over 2h of wheel travel."""
    values = np.zeros((len(travel), len(racks), len(COLUMNS)))
    points = np.zeros((len(travel), len(racks), len(MOVING), 3))
    for j, rack in enumerate(racks):
        for i, z in enumerate(travel):
            try:
                low, mid, high = corner.at(z - h, rack), corner.at(z, rack), corner.at(z + h, rack)
            except ValueError as e:
                raise ValueError(f'{e}: wheel travel {z * 1e3:.1f} mm, rack {rack * 1e3:.1f} mm') from None
            slope = lambda name: (high[name] - low[name]) / (2 * h)
            values[i, j] = [mid['damper_length'], slope('damper_length'), mid['bar_angle'], slope('bar_angle'),
                            *slope('contact'), mid['toe'], mid['camber'], slope('wheel_center')[0]]
            points[i, j] = [mid[n] for n in MOVING]
    return dict(travel=travel, rack=racks, values=values, points=points)


def fingerprint(path):
    """changes when any hardpoint changes, so a table that no longer matches its hardpoints is noticed"""
    points = read_hardpoints(path)
    text = json.dumps({e: {n: [round(float(x), 9) for x in p] for n, p in sorted(points[e].items())} for e in points})
    return hashlib.sha256(text.encode()).hexdigest()[:16]


def write_table(folder, tables, info):
    folder.mkdir(parents=True, exist_ok=True)
    head = ['travel', 'rack', *COLUMNS, *(f'{n}_{a}' for n in MOVING for a in 'xyz')]
    for end, t in tables.items():
        with open(folder / f'{end}.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(head)
            for i, z in enumerate(t['travel']):
                for j, r in enumerate(t['rack']):
                    w.writerow([f'{x:.10g}' for x in (z, r, *t['values'][i, j], *t['points'][i, j].ravel())])
    (folder / 'info.yaml').write_text('# Written by tools/update_kinematics.py. SI units: m, rad.\n'
                                      + yaml.safe_dump(info, sort_keys=False))


def read_table(folder):
    out = {'info': yaml.safe_load(open(folder / 'info.yaml'))}
    for end in ('front', 'rear'):
        a = np.loadtxt(folder / f'{end}.csv', delimiter=',', skiprows=1, ndmin=2)
        travel, rack = np.unique(a[:, 0]), np.unique(a[:, 1])
        a = a.reshape(len(travel), len(rack), -1)
        n = 2 + len(COLUMNS)
        out[end] = dict(travel=travel, rack=rack, values=a[..., 2:n], points=a[..., n:].reshape(*a.shape[:2], len(MOVING), 3))
    return out


def pack_for_engine(tables):
    """the bytes suspension.h reads: grid sizes and steps, then the values"""
    parts = []
    for end in ('front', 'rear'):
        t = tables[end]; z, r = t['travel'], t['rack']
        for name, g in (('travel', z), ('rack', r)):
            if len(g) > 2 and np.ptp(np.diff(g)) > 1e-6:
                raise ValueError(f'the {end} table needs evenly spaced {name}')
        step = lambda g: (g[-1] - g[0]) / (len(g) - 1) if len(g) > 1 else 1.0
        parts += [[len(z), len(r), z[0], step(z), r[0], step(r)], t['values'].ravel()]
    return np.concatenate(parts).tobytes()
