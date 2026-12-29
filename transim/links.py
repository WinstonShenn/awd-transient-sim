"""Force in every suspension link at every moment of a run.

The upright is cut free. What pushes on it is known: tire forces, aligning moment, weight, inertia, gyroscopic moment.
What holds it is six unknown numbers: three components at the upper ball joint, one force along each lower arm tube
and one along the tie rod. Six balance equations (three forces, three moments) give them. The upper arm, hinged on
the chassis, then gives the pushrod and its own two tubes, and the rocker gives the droplink.

Everything is worked out as a right hand wheel. Left wheels are mirrored in. Tension is positive."""
import numpy as np

from .kinematics import COLUMNS, MOVING

LINKS = ['upper front', 'upper rear', 'lower front', 'lower rear', 'tie rod', 'pushrod', 'droplink', 'damper']
WHEELS = ['front left', 'front right', 'rear left', 'rear right']


def unit(a):
    return a / np.linalg.norm(a, axis=-1, keepdims=True)


def dot(a, b):
    return (a * b).sum(-1)


def look_up(table, travel, rack):
    """kinematics table values and point positions at each moment, straight lines between the four nearest entries"""
    def place(grid, at):
        if len(grid) == 1:
            return np.zeros(len(at), int), np.zeros(len(at)), 0
        u = np.clip((at - grid[0]) / (grid[1] - grid[0]), 0, len(grid) - 1.0001)
        return u.astype(int), u - u.astype(int), 1
    i, f, up = place(table['travel'], travel)
    j, g, across = place(table['rack'], rack)

    def mix(a):
        w = lambda x: x.reshape(-1, *[1] * (a.ndim - 2))
        return ((1 - w(f)) * ((1 - w(g)) * a[i, j] + w(g) * a[i, j + across])
                + w(f) * ((1 - w(g)) * a[i + up, j] + w(g) * a[i + up, j + across]))
    values, points = mix(table['values']), mix(table['points'])
    return ({n: values[:, c] for c, n in enumerate(COLUMNS)}, {n: points[:, c] for c, n in enumerate(MOVING)})


def wheel_loads(car, run, i):
    """what the upright of wheel i feels, in the right hand frame"""
    s = 1 if i % 2 else -1
    rack_rate = np.gradient(run['rack'], run['t']) / car.p['rack_per_steer'] if i < 2 else 0
    return dict(Fx=run['Fx'][:, i] - run['obstacle'][:, i], Fy=s * run['Fy'][:, i], Fz=run['Fz'][:, i], Mz=s * run['Mz'][:, i],
                obstacle=run['obstacle'][:, i], travel=run['travel'][:, i], rack=s * run['rack'] * (i < 2),
                ax=run['ax_wheel'][:, i], ay=s * run['ay_wheel'][:, i], az=run['az_wheel'][:, i],
                spin_accel=run['spin_accel'][:, i], gyro=s * run['spin'][:, i] * (run['yaw_rate'] + rack_rate),
                strut=run['spring'][:, i] + run['damper'][:, i], bar=s * run['bar_F' if i < 2 else 'bar_R'])


def solve(car, axle, w):
    """w: the dict of wheel_loads. Returns link forces (n, 8), upper ball joint force (n, 3), a second value for the
    pushrod from the rocker side, and the point positions"""
    p, chassis = car.p, car.points[axle]
    mass = p['unsprung_mass'][0 if axle == 'front' else 1]
    val, q = look_up(car.kin[axle], w['travel'], w['rack'])
    UO, LO, TO, WC = q['upper_ball'], q['lower_ball'], q['tie_outer'], q['wheel_center']
    toe, camber = val['toe'], val['camber']
    axle_dir = np.stack([-np.sin(toe) * np.cos(camber), np.cos(toe) * np.cos(camber), np.sin(camber)], 1)
    down = np.array([0, 0, -1.0]) + axle_dir * axle_dir[:, 2:3]     # from the hub to the ground, in the wheel's plane
    contact = WC + p['wheel_radius'] * unit(down)

    # loads on the upright, moments about the upper ball joint
    zero = np.zeros_like(w['Fx'])
    tire = np.stack([w['Fx'], w['Fy'], w['Fz']], 1)
    hub = np.stack([w['obstacle'] - mass * w['ax'], -mass * w['ay'], -mass * (w['az'] + p['gravity'])], 1)
    moment = np.cross(contact - UO, tire) + np.cross(WC - UO, hub) + np.stack([zero, zero, w['Mz']], 1)
    moment -= p['upright_spin_inertia'] * (w['spin_accel'][:, None] * axle_dir
                                          + w['gyro'][:, None] * np.cross([0, 0, 1.0], axle_dir))
    force = tire + hub

    # A x = b with x = ball joint force (3), lower front, lower rear, tie rod
    A = np.zeros((len(zero), 6, 6))
    A[:, :3, :3] = np.eye(3)
    ends = ((LO, chassis['lower_front']), (LO, chassis['lower_rear']), (TO, q['tie_inner']))
    for c, (outer, inner) in enumerate(ends):
        along = unit(outer - inner)
        A[:, :3, 3 + c] = -along
        A[:, 3:, 3 + c] = -np.cross(outer - UO, along)
    x = np.linalg.solve(A, -np.concatenate([force, moment], 1)[..., None])[..., 0]
    ball = x[:, :3]

    # upper arm: no moment about its hinge gives the pushrod, the rest goes into the two tubes
    UF, UR = chassis['upper_front'], chassis['upper_rear']
    hinge = unit(UR - UF)
    push_dir = unit(q['pushrod_rocker'] - q['pushrod_arm'])
    push = dot(hinge, np.cross(UO - UF, ball)) / dot(hinge, np.cross(q['pushrod_arm'] - UF, push_dir))
    rest = -ball + push[:, None] * push_dir
    a, b = unit(UO - UF), unit(UO - UR)
    tubes = np.linalg.solve(np.stack([a, b, unit(np.cross(a, b))], 2), rest[..., None])[..., 0]

    # rocker: droplink from the bar torque, then the pushrod again from spring, damper and bar as a check
    angle, arm0 = val['bar_angle'], chassis['droplink_bar'] - chassis['bar_axis']
    c, s = np.cos(angle), np.sin(angle)
    arm = np.stack([c * arm0[0] + s * arm0[2], np.full_like(c, arm0[1]), -s * arm0[0] + c * arm0[2]], 1)
    bar_end = chassis['bar_axis'] + arm
    drop_dir = unit(bar_end - q['droplink_rocker'])
    drop = w['bar'] / np.cross(arm, -drop_dir)[:, 1]
    A0 = chassis['rocker_axis_a']
    rocker = unit(chassis['rocker_axis_b'] - A0)
    damper_dir = unit(q['damper_rocker'] - chassis['damper_chassis'])
    turning = (np.cross(q['damper_rocker'] - A0, w['strut'][:, None] * damper_dir)
               + np.cross(q['droplink_rocker'] - A0, drop[:, None] * drop_dir)) @ rocker
    push_check = -turning / (np.cross(q['pushrod_rocker'] - A0, -push_dir) @ rocker)
    forces = np.stack([tubes[:, 0], tubes[:, 1], x[:, 3], x[:, 4], x[:, 5], push, drop, -w['strut']], 1)
    return forces, ball, push_check, q


def link_loads(car, run):
    """forces (n, 4, 8), pushrod check (n, 4), and what strength.py needs for each wheel"""
    forces, check, detail = np.zeros((len(run['t']), 4, 8)), np.zeros((len(run['t']), 4)), []
    for i in range(4):
        axle = 'front' if i < 2 else 'rear'
        forces[:, i], ball, check[:, i], q = solve(car, axle, wheel_loads(car, run, i))
        detail.append((ball, q))
    return forces, check, detail
