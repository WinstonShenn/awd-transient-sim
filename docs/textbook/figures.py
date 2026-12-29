"""The worked example and the figure of Chapter 8, from the hardest moment of a full stop for the front right lower front tube."""
import numpy as np

from transim import links, scenarios
from transim.links import dot, unit


def number(v, n=0):
    return f'{v:.{n}f}' if abs(round(v, n)) > 0 else '0'


def vec(v, n=0):
    return r'\begin{bmatrix}' + r'\\'.join(number(x, n) for x in v) + r'\end{bmatrix}'


def mat(M, n=3):
    return r'\begin{bmatrix}' + r'\\'.join('&'.join(number(x, n) for x in r) for r in M) + r'\end{bmatrix}'


def with_right_side(M, b):
    rows = r'\\'.join('&'.join(number(x, 4) for x in r) + '&' + number(y, 2) for r, y in zip(M, b))
    return r'\left[\begin{array}{rrr|r}' + rows + r'\end{array}\right]'


def example(car):
    """one moment, worked through step by step. Every result is compared with transim/links.py"""
    run = scenarios.brake(car)
    w = links.wheel_loads(car, run, 1)
    forces, balls, _, q = links.solve(car, 'front', w)
    i = forces[:, 2].argmax()
    v = {k: float(x[i]) for k, x in w.items()}
    P = {k: x[i] for k, x in q.items()} | car.points['front'] | {k: x[i] for k, x in q.items()}
    p = car.p
    val = links.look_up(car.kin['front'], w['travel'][i:i + 1], w['rack'][i:i + 1])[0]
    toe, camber = float(val['toe'][0]), float(val['camber'][0])
    a = np.array([-np.sin(toe) * np.cos(camber), np.cos(toe) * np.cos(camber), np.sin(camber)])
    down = np.array([0, 0, -1.0]) + a * a[2]
    P['contact'] = P['wheel_center'] + p['wheel_radius'] * unit(down)
    mass, Is, g, UO = p['unsprung_mass'][0], p['upright_spin_inertia'], p['gravity'], P['upper_ball']
    F = np.array([v['Fx'], v['Fy'], v['Fz']])
    I = -mass * np.array([v['ax'], v['ay'], v['az'] + g])
    rc, rw = P['contact'] - UO, P['wheel_center'] - UO
    parts = [np.cross(rc, F), np.cross(rw, I), np.array([0, 0, v['Mz']]), -Is * v['spin_accel'] * a, -Is * v['gyro'] * np.cross([0, 0, 1.0], a)]
    W, M = F + I, sum(parts)
    A = np.zeros((6, 6)); A[:3, :3] = np.eye(3)
    for c, (inner, outer) in enumerate((('lower_front', 'lower_ball'), ('lower_rear', 'lower_ball'), ('tie_inner', 'tie_outer'))):
        u = unit(P[outer] - P[inner])
        A[:3, 3 + c], A[3:, 3 + c] = -u, -np.cross(P[outer] - UO, u)
    b = -np.r_[W, M]
    x = np.linalg.solve(A, b)
    assert np.allclose(x[3:], forces[i, 2:5], atol=0.5) and np.allclose(x[:3], balls[i], atol=0.5)

    # elimination on the three moment rows
    m, r = A[3:, 3:].copy(), b[3:].copy()
    s0, f1, f2 = with_right_side(m, r), m[1, 0] / m[0, 0], m[2, 0] / m[0, 0]
    m[1] -= f1 * m[0]; r[1] -= f1 * r[0]; m[2] -= f2 * m[0]; r[2] -= f2 * r[0]
    s1, f3 = with_right_side(m, r), m[2, 1] / m[1, 1]
    m[2] -= f3 * m[1]; r[2] -= f3 * r[1]
    s2 = with_right_side(m, r)
    t3 = r[2] / m[2, 2]; t2 = (r[1] - m[1, 2] * t3) / m[1, 1]; t1 = (r[0] - m[0, 1] * t2 - m[0, 2] * t3) / m[0, 0]
    assert np.allclose([t1, t2, t3], x[3:])

    # upper arm
    UF, UR, B = P['upper_front'], P['upper_rear'], x[:3]
    e, d = unit(UR - UF), unit(P['pushrod_rocker'] - P['pushrod_arm'])
    n1, n2 = dot(e, np.cross(UO - UF, B)), dot(e, np.cross(P['pushrod_arm'] - UF, d))
    push = n1 / n2
    assert abs(push - forces[i, 5]) < 0.5
    unknowns = r'\begin{bmatrix}B_x\\B_y\\B_z\\T_1\\T_2\\T_3\end{bmatrix}'
    f = number
    below = (P['lower_ball'][2] - P['contact'][2]) * 100
    text = rf'''
The front right wheel in a full stop from 31 m/s, <<{run['t'][i]:.2f}|s>> s after the start, at the moment the lower front tube is pulled hardest.

**The tire and the wheel's motion at that instant**

| $F_x$ | $F_y$ | $N$ | $M_z$ | $a_x$ | $a_y$ | $a_z$ | $\dot\omega$ | $\omega\Omega$ |
|---|---|---|---|---|---|---|---|---|
| {f(v['Fx'])} N | {f(v['Fy'])} N | {f(v['Fz'])} N | {f(v['Mz'], 1)} Nm | {f(v['ax'], 2)} m/s² | {f(v['ay'], 2)} m/s² | {f(v['az'], 2)} m/s² | {f(v['spin_accel'], 1)} rad/s² | {f(v['gyro'], 1)} rad²/s² |

**Forces.** The inertia of the wheel assembly is $-{mass:.2f}$ times its acceleration, with gravity added to the vertical one:

$$\mathbf I=-{mass:.2f}{vec([v['ax'], v['ay'], v['az'] + g], 2)}={vec(I)},\qquad \mathbf W=\mathbf F+\mathbf I={vec(F)}+{vec(I)}={vec(W)}\ \text{{N}}$$

**Moments about the upper ball joint.** Lever arms are in meters:

$$\mathbf r_c\times\mathbf F={vec(rc, 4)}\times{vec(F)}={vec(parts[0], 1)},\qquad \mathbf r_w\times\mathbf I={vec(rw, 4)}\times{vec(I)}={vec(parts[1], 1)}$$

$$\mathbf M={vec(parts[0], 1)}+{vec(parts[1], 1)}+\underbrace{{{vec(parts[2], 1)}}}_{{\text{{aligning}}}}+\underbrace{{{vec(parts[3], 1)}}}_{{\text{{wheel spin}}}}+\underbrace{{{vec(parts[4], 1)}}}_{{\text{{gyroscopic}}}}={vec(M, 1)}\ \text{{Nm}}$$

**The full system** $\mathbf A\mathbf x=\mathbf b$, where $\mathbf b$ is $\mathbf W$ and $\mathbf M$ with their signs turned around. $T_1$ is the lower front tube, $T_2$ the lower rear tube and $T_3$ the tie rod:

$${mat(A)}{unknowns}={vec(b, 1)}$$

The bottom three rows contain only the three link forces, because the ball joint has no lever arm. So solve those first. Below, the last column is the right-hand side.

**Eliminate $T_1$.** Take {f(f1, 3)} times row 1 from row 2, and {f(f2, 3)} times row 1 from row 3:

$${s0}\ \longrightarrow\ {s1}$$

**Eliminate $T_2$.** Take {f(f3, 3)} times row 2 from row 3:

$$\longrightarrow\ {s2}$$

**Come back up:**

$$T_3=\frac{{{f(r[2], 2)}}}{{{f(m[2, 2], 4)}}}={f(t3)}\ \text{{N}},\qquad T_2=\frac{{{f(r[1], 2)}-({f(m[1, 2], 4)})({f(t3)})}}{{{f(m[1, 1], 4)}}}={f(t2)}\ \text{{N}}$$

$$T_1=\frac{{{f(r[0], 2)}-({f(m[0, 1], 4)})({f(t2)})-({f(m[0, 2], 4)})({f(t3)})}}{{{f(m[0, 0], 4)}}}={f(t1)}\ \text{{N}}$$

If you type these in, expect to be a few newtons off, because the printed numbers are rounded.

**The ball joint** comes from the top three rows, one at a time:

$$\mathbf B={vec(B)}\ \text{{N}}$$

**This is the matrix multiplication.** Put the answer back into row 1. Each number in the row times its unknown, added up, must give the right-hand side:

$$1({f(x[0])})+0+0+({f(A[0, 3], 4)})({f(x[3])})+({f(A[0, 4], 4)})({f(x[4])})+({f(A[0, 5], 4)})({f(x[5])})={f(A[0] @ x)}\ \text{{N}}\quad\checkmark$$

**The upper arm.** The hinge balance and then the three equations for the tubes give

$$T_{{\text{{push}}}}=\frac{{{f(n1, 1)}}}{{{f(n2, 4)}}}={f(push)}\ \text{{N}},\qquad T_{{UF}}={f(forces[i, 0])}\ \text{{N}},\qquad T_{{UR}}={f(forces[i, 1])}\ \text{{N}}$$

**What it means.** Braking pushes the contact patch backward with {f(abs(v['Fx']))} N, about {below:.0f} cm below the lower ball joint. The lower front tube is pulled with {f(t1)} N, {t1 / abs(v['Fx']):.1f} times the force at the ground. The lower rear tube is pushed with {f(abs(t2))} N. The two lower tubes work as a pair against the braking moment, which is why they carry the most.
'''.replace('<<', '').replace('|s>>', '')
    return text, figure(P)


def figure(P):
    BLUE, RED = '#011f5b', '#990000'
    scale, radius = 560, 0.2032 * 560

    def view(axis, middle, title):
        out = []
        X = lambda n: middle + (P[n][axis] - P['wheel_center'][axis]) * scale
        Y = lambda n: 150 - (P[n][2] - 0.17) * scale

        def label(x, y, s, color='#111', anchor='middle', extra=''):
            out.append(f'<text x="{x:.1f}" y="{y:.1f}" fill="{color}" text-anchor="{anchor}" {extra}>{s}</text>')

        def line(a, b, color, width, extra=''):
            out.append(f'<line x1="{X(a):.1f}" y1="{Y(a):.1f}" x2="{X(b):.1f}" y2="{Y(b):.1f}" stroke="{color}" stroke-width="{width}" {extra}/>')

        def arrow(dx, dy):
            x, y = X('contact'), Y('contact')
            out.append(f'<line x1="{x:.1f}" y1="{y:.1f}" x2="{x + dx:.1f}" y2="{y + dy:.1f}" stroke="{RED}" stroke-width="2.4" marker-end="url(#tip)"/>')
        ground = Y('contact')
        if axis == 0:
            out.append(f'<circle cx="{X("wheel_center"):.1f}" cy="{Y("wheel_center"):.1f}" r="{radius:.1f}" fill="#f5f6f8" stroke="#bbb"/>')
        else:
            out.append(f'<rect x="{X("contact") - 50:.1f}" y="{ground - 2 * radius:.1f}" width="100" height="{2 * radius:.1f}" rx="12" fill="#f5f6f8" stroke="#bbb"/>')
        out.append(f'<line x1="{middle - 150}" x2="{middle + (150 if axis == 0 else 260)}" y1="{ground:.1f}" y2="{ground:.1f}" stroke="#888"/>')
        corners = ' '.join(f'{X(n):.1f},{Y(n):.1f}' for n in ('upper_ball', 'lower_ball', 'tie_outer'))
        out.append(f'<polygon points="{corners}" fill="#ccd5e4" stroke="#7a8aa5"/>')
        for n in ('upper_front', 'upper_rear'):
            line(n, 'upper_ball', '#999', 1.6, 'stroke-dasharray="4 3"')
        for a, b in (('lower_front', 'lower_ball'), ('lower_rear', 'lower_ball'), ('tie_inner', 'tie_outer')):
            line(a, b, BLUE, 2.6)
        for n in ('upper_ball', 'lower_ball', 'tie_outer'):
            out.append(f'<circle cx="{X(n):.1f}" cy="{Y(n):.1f}" r="4" fill="#111"/>')
        arrow(-46, 0); arrow(0, -46)
        cx = X('contact')
        label(cx - 46, ground + 17, f'F<tspan font-size="9" dy="3">{"xy"[axis]}</tspan>', RED)
        label(cx + 12, ground - 36, 'N', RED)
        label(middle if axis == 0 else middle + 60, 14, title, extra='font-weight="700"')
        return out, X, Y, label

    side, X, Y, label = view(0, 170, 'Side view, front of the car to the right')
    label(X('upper_ball') - 10, Y('upper_ball') - 9, 'upper ball joint', anchor='end')
    label(X('lower_ball') - 10, Y('lower_ball') - 9, 'lower ball joint', anchor='end')
    label(X('tie_outer') + 7, Y('tie_outer') - 10, 'tie rod end', anchor='start')
    label(X('lower_front') + 6, Y('lower_front') + 14, 'T₁', BLUE, 'start')
    label(X('lower_rear') - 4, Y('lower_rear') + 16, 'T₂', BLUE, 'end')
    front, X, Y, label = view(1, 500, 'Seen from behind, center of the car to the right')
    label(X('upper_front') + 8, Y('upper_front') + 4, 'upper arm to chassis', '#666', 'start')
    label(X('lower_front') + 8, Y('lower_front') + 12, 'lower tubes and tie rod', BLUE, 'start')
    label(X('upper_ball') + 4, Y('upper_ball') - 9, 'B acts here', anchor='start')
    tip = f'<marker id="tip" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto"><path d="M0 0L10 5L0 10z" fill="{RED}"/></marker>'
    return (f'<figure><svg viewBox="0 0 860 285" style="width:235mm" font-family="FreeSerif, serif" font-size="13"><defs>{tip}</defs>'
            f'{"".join(side + front)}</svg><figcaption>The front right corner, drawn to scale from the hardpoints at the moment used in Section 8.6. '
            'The shaded triangle is the upright. Blue lines are the three links with unknown forces.</figcaption></figure>')
