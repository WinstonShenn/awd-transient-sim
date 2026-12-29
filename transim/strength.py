"""Safety factors of the suspension tubes: yield, buckling, and bending of the upper arm by the pushrod."""
import numpy as np

from .links import dot, unit

TUBES = [('upper front', 'upper_arm', 'upper_front', 'upper_ball'), ('upper rear', 'upper_arm', 'upper_rear', 'upper_ball'),
         ('lower front', 'lower_arm', 'lower_front', 'lower_ball'), ('lower rear', 'lower_arm', 'lower_rear', 'lower_ball'),
         ('tie rod', 'tie_rod', 'tie_inner', 'tie_outer'), ('pushrod', 'pushrod', 'pushrod_rocker', 'pushrod_arm')]


def section(outer, wall):
    """area, second moment of area, distance from the middle to the outside"""
    inner = outer - 2 * wall
    return np.pi / 4 * (outer**2 - inner**2), np.pi / 64 * (outer**4 - inner**4), outer / 2


def buckling_load(length, outer, wall, E, strength):
    """Euler's formula for slender tubes, Johnson's for stocky ones, both ends free to turn"""
    A, I, _ = section(outer, wall)
    slender = length / np.sqrt(I / A)
    if slender > np.sqrt(2 * np.pi**2 * E / strength):
        return A * np.pi**2 * E / slender**2
    return A * strength * (1 - strength * slender**2 / (4 * np.pi**2 * E))


def cross_matrix(p):
    z = np.zeros(len(p))
    return np.stack([np.stack([z, p[:, 2], -p[:, 1]], 1), np.stack([-p[:, 2], z, p[:, 0]], 1), np.stack([p[:, 1], -p[:, 0], z], 1)], 1)


def upper_arm_stress(car, axle, ball, push, q):
    """The pushrod does not meet the arm at the ball joint, so it bends the tubes. Each tube is pinned at the chassis
    and clamped to a rigid fitting at the ball joint. The fitting has six motions; the tube stiffnesses give them, and
    those give each tube's end force and moment. Compression makes bending worse, by 1 / (1 - load / buckling load).
    Returns the highest stress in each of the two tubes at every moment, in Pa"""
    y = car.links
    A, I, c = section(*y['upper_arm'])
    E, fitting = y['modulus'], y['fitting_length']
    UO, chassis = q['upper_ball'], car.points[axle]
    ends = [chassis['upper_front'] - UO, chassis['upper_rear'] - UO]
    K, legs = 0, []
    for p in ends:
        L = np.linalg.norm(p, axis=1)
        u, s = p / L[:, None], L - fitting                          # direction, distance from the chassis pin to the clamp
        ka, kt = E * A / (s - fitting), 3 * E * I / (s**3 - fitting**3)
        k = (ka - kt)[:, None, None] * u[:, :, None] * u[:, None, :] + kt[:, None, None] * np.eye(3)
        J = np.concatenate([np.broadcast_to(np.eye(3), k.shape), cross_matrix(p)], 2)       # motion of the pin end
        K = K + np.swapaxes(J, 1, 2) @ k @ J
        legs.append((L, u, s, k, J))
    hinge = unit(ends[1] - ends[0])                                 # turning about the chassis hinge is free: tie it down
    free = np.concatenate([np.cross(hinge, -ends[0]), hinge], 1)
    K = K + 1e6 * free[:, :, None] * free[:, None, :]
    pushrod = push[:, None] * unit(q['pushrod_rocker'] - q['pushrod_arm'])
    load = np.concatenate([-ball + pushrod, np.cross(q['pushrod_arm'] - UO, pushrod)], 1)
    motion = np.linalg.solve(K, load[..., None])
    stress = []
    for L, u, s, k, J in legs:
        R = -(k @ (J @ motion))[..., 0]
        N = dot(R, u)
        side = np.linalg.norm(R - N[:, None] * u, axis=1)
        euler = np.pi**2 * E * I / L**2
        grow = np.where(N < 0, 1 / np.maximum(0.02, 1 + N / euler), 1)
        stress.append(np.abs(N) / A + side * s * grow * c / I)
    return np.stack(stress, 1)


def safety_factors(car, forces, detail, keep=slice(None)):
    """{axle: [(part, what limits it, safety factor, load in N)]}, the lowest over the run, both sides together"""
    y, out = car.links, {}
    for a, axle in enumerate(('front', 'rear')):
        rows, p = [], car.points[axle]
        F = forces[keep][:, 2 * a:2 * a + 2]
        for j, (name, tube, inner, outer) in enumerate(TUBES):
            size, pull, squeeze = y[tube], F[..., j].max(), -F[..., j].min()
            worst = max(pull, squeeze)
            rows.append((name, 'yield', y['yield_strength'] * section(*size)[0] / worst, worst))
            if squeeze > 0:
                length = np.linalg.norm(p[inner] - p[outer])
                rows.append((name, 'buckling', buckling_load(length, *size, y['modulus'], y['yield_strength']) / squeeze, -squeeze))
        stress = [upper_arm_stress(car, axle, detail[w][0][keep], forces[keep][:, w, 5], {k: v[keep] for k, v in detail[w][1].items()})
                  for w in (2 * a, 2 * a + 1)]
        rows.append(('upper arm', 'bending', y['yield_strength'] / max(s.max() for s in stress), abs(F[..., 5]).max()))
        out[axle] = rows
    return out
