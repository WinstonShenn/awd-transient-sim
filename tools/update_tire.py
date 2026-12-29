#!/usr/bin/env python3
"""Fit a tire model to test data and write a tire file.

  python tools/update_tire.py MyTire --cornering run4.dat run5.dat --private
  python tools/update_tire.py MyTire --cornering run4.dat --drive-brake run72.dat --same-tire-cornering run31.dat --private

Reads Tire Test Consortium files as they come (SI .dat) or a CSV with the same column names and units:
  SA slip angle deg, IA lean deg, FZ load N (negative), FY side force N, MZ aligning moment Nm, FX drive force N,
  SL slip ratio, P pressure kPa, V speed km/h. A FY and MZ run needs SA IA FZ FY MZ; a drive run needs SL SA IA FZ FX FY.

--cornering            slip angle sweeps of the tire you want
--drive-brake          slip ratio sweeps. Often only another size was tested; that is fine, see the next option
--same-tire-cornering  slip angle sweeps of the tire in --drive-brake. The ratio of drive to side grip is measured on that
                       tire and carried over. Leave it out if both runs are the same tire
--pressure             psi, keeps only data within 0.5 psi of this. Leave out to use everything
--like                 tire file that supplies what the data does not cover (drive and brake, relaxation)
--private              write to data/tires/private/, which git ignores. TTC DATA AND FITS MUST STAY OUT OF PUBLIC
                       REPOSITORIES: the consortium's agreement does not allow posting its data online

The fit covers one pressure. Offsets between left and right (ply steer, conicity) are fitted and then dropped, because the
car carries the same tire on both sides. Lean above zero must mean leaning toward +FY, as in the consortium's files.
"""
import argparse
import re
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from transim import ROOT, tire

N0, STEP = 667.0, 222.41                                            # nominal load, and the 50 lb steps of the test loads
SIDE = 'PCY1 PDY1 PDY2 PDY3 PEY1 PEY2 PEY4 PKY1 PKY2 PKY3 PHY3 PVY3 PVY4'.split()
SHIFT = 'PEY3 PHY1 PHY2 PVY1 PVY2'.split()                          # left-right differences: fitted, then dropped
ALIGN = 'QBZ1 QBZ2 QCZ1 QDZ1 QDZ2 QDZ3 QEZ1 QHZ3 QDR2 QDR3 QBR'.split()
NOTES = dict(
    PCY1='shape', PDY1='peak friction at the nominal load', PDY2='change of peak friction with load',
    PDY3='loss of peak friction with lean squared', PEY1='curvature', PEY2='change of curvature with load',
    PEY4='change of curvature with lean', PKY1='stiffness at zero slip', PKY2='load where the stiffness tops out, over the nominal load',
    PKY3='loss of stiffness with lean squared', PHY3='slip shift per radian of lean', PVY3='camber thrust per radian of lean, over load',
    PVY4='change of camber thrust with load', QBZ1='how fast the trail falls with slip', QBZ2='change of that with load',
    QCZ1='shape of the trail curve', QDZ1='trail at zero slip over tire radius', QDZ2='change of trail with load',
    QDZ3='change of trail with lean squared', QEZ1='curvature of the trail curve', QHZ3='slip shift per radian of lean',
    QDR2='moment from lean', QDR3='change of that with load', QBR='how fast the lean moment falls with slip',
    KX0='slip stiffness over load at the nominal load', KX1='change of that with load', C='shape', E='curvature',
    DE='curvature difference, drive against brake', DCX='drive force lost while cornering', DCY='side force lost while driving')


# ------------------------------------------------------------------------------------------------ data
def read_run(path):
    lines = open(path, errors='replace').read().splitlines()
    if lines[0].startswith('TIRF') or '\t' in lines[1]:
        names, start, cut = lines[1].split('\t'), 3, None
    else:
        body = [k for k, line in enumerate(lines) if line.strip() and not line.startswith('#')]
        names, start, cut = lines[body[0]].split(','), body[0] + 1, ','
    a = np.loadtxt(lines[start:], delimiter=cut)
    return {n.strip().upper(): a[:, i] for i, n in enumerate(names)}


def smooth(v, k):
    return np.convolve(np.pad(v, k, 'edge'), np.ones(2 * k + 1) / (2 * k + 1), 'valid')


def points(paths, sweep, step, psi):
    """average the raw rows into one point per load, lean, slip angle setting, sweep direction and slice of slip"""
    parts = []
    for path in paths:
        d = read_run(path)
        need = {'SA', 'IA', 'FZ', 'FY'} | ({'SL', 'FX'} if sweep == 'SL' else {'MZ'})
        if need - set(d):
            raise SystemExit(f'{path}: missing the columns {", ".join(sorted(need - set(d)))}')
        k = 25 if sweep == 'SA' else 15
        N, load = -d['FZ'], np.round(smooth(-d['FZ'], k) / STEP)
        lean, slip = np.round(smooth(d['IA'], k) / 2) * 2, d[sweep]
        rate = np.gradient(smooth(slip, k))
        moving = abs(rate) > 0.3 * np.median(abs(rate)[abs(rate) > 0.05 * abs(rate).max()])
        ok = (load >= 1) & (abs(N - load * STEP) < 0.25 * load * STEP) & (abs(smooth(d['IA'], k) - lean) < 0.25) & moving
        if sweep == 'SA':                                           # steady sweeps only, not the jumps between tests
            steady = np.median(abs(rate)[moving])
            ok &= abs(abs(rate) - steady) < 0.3 * steady
        if 'V' in d:
            ok &= abs(smooth(d['V'], k) - np.median(d['V'])) < 1.5
        if psi and 'P' in d:
            ok &= abs(smooth(d['P'], k) / 6.895 - psi) < 0.5
        hold = np.round(smooth(d['SA'], k) / 3) * 3 if sweep == 'SL' else 0 * N
        if sweep == 'SL':
            ok &= abs(smooth(d['SA'], k) - hold) < 0.4
        zero = 0 * N
        parts.append(np.stack([load, lean, hold, np.sign(rate), np.round(slip / step), d[sweep], N, np.radians(d['IA']), d['FY'],
                               d.get('MZ', zero), d.get('FX', zero), np.radians(d['SA'])], 1)[ok])
    a = np.concatenate(parts)
    if len(a) < 100:
        raise SystemExit('almost no usable sweeps were found. Check the files, their units and --pressure')
    keys, which, n = np.unique(a[:, :5], axis=0, return_inverse=True, return_counts=True)
    mean = lambda c: np.bincount(which.ravel(), a[:, c]) / n
    keep = n >= 3
    out = dict(slip=mean(5), N=mean(6), lean=mean(7), Fy=mean(8), Mz=mean(9), Fx=mean(10), SA=mean(11), load=keys[:, 0], hold=keys[:, 2])
    return {k: v[keep] for k, v in out.items()}


def least_squares(f, x, rounds=100):
    """Levenberg-Marquardt: Gauss-Newton steps, shortened whenever one does not help"""
    x, damping, r = np.array(x, float), 1e-3, f(np.array(x, float))
    for _ in range(rounds):
        h = np.maximum(abs(x), 0.05) * 1e-6
        J = np.stack([(f(x + h[i] * e) - r) / h[i] for i, e in enumerate(np.eye(len(x)))], 1)
        A = J.T @ J
        for _ in range(12):
            step = np.linalg.solve(A + damping * np.diag(np.diag(A) + 1e-12), -J.T @ r)
            new = f(x + step)
            if new @ new < r @ r:
                break
            damping *= 4
        else:
            break
        gain, x, r, damping = r @ r - new @ new, x + step, new, max(damping / 5, 1e-9)
        if gain < 1e-10 * (r @ r):
            break
    return x


# ------------------------------------------------------------------------------------------------ fits
def side_with_shifts(c, x, g, N):
    """the side force formula, plus the left-right differences"""
    df = (N - N0) / N0
    a = x + c['PHY1'] + c['PHY2'] * df
    _, D, K = tire.side_force(c, a, g, N, N0)
    B = K / (c['PCY1'] * D) * (a + c['PHY3'] * g)
    s = np.sign(B)
    E = np.minimum((c['PEY1'] + c['PEY2'] * df) * (1 - (c['PEY3'] + c['PEY4'] * g) * s), 1)
    return (D * np.sin(c['PCY1'] * np.arctan(B - E * (B - np.arctan(B))))
            + N * (c['PVY1'] + c['PVY2'] * df + (c['PVY3'] + c['PVY4'] * df) * g))


def fit_side(p):
    names = SIDE + SHIFT
    start = np.array([1.4, 2.5, -.1, .5, -.5, 0, 0, 40, 2, .5, 0, 0, 0, 0, 0, 0, 0, 0])
    stay = np.array([.02, .02, .02, .05, .02, .02, .02, .002, .02, .02, 1, 1, 1, .02, 1, 1, 1, 1]) * 0.015   # weak pull to the start
    x, w = -np.radians(p['slip']), 1 / np.sqrt(len(p['N']))
    f = lambda q: np.concatenate([(side_with_shifts(dict(zip(names, q)), x, p['lean'], p['N']) - p['Fy']) / p['N'] * w, stay * (q - start)])
    c = dict(zip(names, least_squares(f, start)))
    error = side_with_shifts(c, x, p['lean'], p['N']) - p['Fy']
    print(f'  side force:       {len(x)} points, error {100 * np.sqrt(np.mean((error / p["N"]) ** 2)) / c["PDY1"]:.1f} % of peak')
    return c


def fit_aligning(p, c, radius, top):
    names = ALIGN + ['QHZ1', 'QDR1']
    start = np.array([8, 0, 1.3, .1, 0, 0, -1, 0, 0, 0, 8., 0, 0])
    stay = np.array([.03] * 7 + [3, 1, 1, .03, 20, 3])
    x, F = -np.radians(p['slip']), side_with_shifts(c, -np.radians(p['slip']), p['lean'], p['N'])
    sign = np.sign(np.corrcoef(p['Mz'], -x)[0, 1])

    def model(q):
        m = dict(zip(names, q))
        shifted = x + m['QHZ1']
        base = tire.aligning(m, shifted, p['lean'], p['N'], N0, F, radius, top)
        return base + p['N'] * radius * m['QDR1'] * np.cos(np.arctan(m['QBR'] * (shifted + m['QHZ3'] * p['lean'])))
    f = lambda q: np.concatenate([(model(q) - sign * p['Mz']) / (0.02 * p['N'] + 2), stay * (q - start)])
    q = least_squares(f, start, 200)
    print(f'  aligning moment:  error {np.sqrt(np.mean((model(q) - sign * p["Mz"]) ** 2)):.1f} Nm, peak {abs(p["Mz"]).max():.0f} Nm')
    return dict(zip(names, q))


def fit_drive(p, c):
    """c: side force of the SAME tire. The curve is one shape for all loads, its height a table of ratios to the side peak"""
    straight = (p['hold'] == 0) & (abs(p['slip']) < 0.25)
    k, g, N, F = (p[n][straight] for n in ('slip', 'lean', 'N', 'Fx'))
    loads = np.unique(p['load'][straight]) * STEP
    if len(loads) < 2:
        raise SystemExit('the drive and brake run needs at least two loads')
    n = len(loads)
    start = np.r_[np.full(n, 2.3), 0, 0, 47, 0, 1.5, 0, 0, 0, 0]
    stay = 0.004 / np.r_[np.full(n, .3), .1, 10, 10, 10, .3, .5, .3, .005, .05]

    def model(q, k, g, N):
        mu = np.interp(N, loads, q[:n]) * (1 - q[n] * np.sign(k)) * (1 - q[n + 1] * g**2)
        u = (q[n + 2] + q[n + 3] * (N - N0) / N0) * (k + q[n + 7]) / mu
        return N * (mu * tire.drive_shape(dict(C=q[n + 4], E=q[n + 5], DE=q[n + 6]), u) + q[n + 8]), mu
    soft = lambda e: np.arcsinh(e / 0.15) * 0.15                    # points far off count less
    q = least_squares(lambda q: np.concatenate([soft((model(q, k, g, N)[0] - F) / N) / np.sqrt(len(N)), stay * (q - start)]), start)
    s, ratio = np.linspace(0.001, 0.2, 200), []
    for L in loads:
        up, down = model(q, s, 0 * s, 0 * s + L)[0].max() / L, -model(q, -s, 0 * s, 0 * s + L)[0].min() / L
        ratio.append((up + down) / 2 / tire.peak_friction(c, L, N0))
    d = dict(load=[round(float(x), 1) for x in loads], peak_ratio=[round(float(r), 4) for r in ratio],
             KX0=q[n + 2], KX1=q[n + 3], C=q[n + 4], E=q[n + 5], DE=q[n + 6], DCX=0.0, DCY=0.0)
    e = (model(q, k, g, N)[0] - F) / N / np.interp(N, loads, q[:n])
    print(f'  drive and brake:  {len(k)} points, error {100 * np.sqrt(np.mean(e**2)):.1f} % of peak, peak over side peak {np.round(ratio, 2)}')
    both = (p['hold'] != 0) & (abs(p['slip']) < 0.2)
    if both.sum() > 30:                                             # force lost when the tire does both at once
        k, a, N = p['slip'][both], -p['SA'][both], p['N'][both]
        block = dict(side_force=c, drive_brake=d, nominal_load=N0, aligning_moment={m: 0.0 for m in ALIGN} | dict(QCZ1=1.0))
        fx, fy, _ = tire.combined(block, k, a, 0 * k, N, 0.2)
        _, Dy, Ky = tire.side_force(c, abs(a), 0 * k, N, N0)
        Dx = np.interp(N, d['load'], d['peak_ratio']) * Dy
        kb, ab = (d['KX0'] + d['KX1'] * (N - N0) / N0) * N * k / Dx, Ky * abs(a) / Dy
        cx, cy = abs(kb) / np.hypot(kb, ab), ab / np.hypot(kb, ab)
        hx, hy = fx / Dx * cx * cy, fy / Dy * cx
        d['DCX'] = float(((fx - p['Fx'][both]) / Dx * hx).sum() / (hx**2).sum())
        d['DCY'] = float(((fy - p['Fy'][both]) / Dy * hy).sum() / (hy**2).sum())
        print(f'  both at once:     drive force loses up to {100 * d["DCX"]:.0f} %, side force up to {100 * d["DCY"]:.0f} %')
    return d


# ------------------------------------------------------------------------------------------------ file
def write_tire(path, name, header, side, align, drive, relaxation):
    grid = np.arange(1, 6) * STEP                                   # straight line through the best friction at each load
    line = np.polyfit(grid, [tire.peak_friction(side, L, N0, (0, 1, 2, 3, 4)) for L in grid], 1)
    num = lambda v: re.sub(r'^(-?\d+)e', r'\1.0e', f'{float(v):.6g}')        # YAML reads 1e-05 as text, 1.0e-05 as a number
    rows = lambda block, names: ''.join(f'  {k + ":":6s}{num(block[k]):13s}# {NOTES[k]}\n' for k in names)
    text = (''.join(f'# {x}\n' for x in header) + f'name: {name}\nnominal_load: {N0:g}   # N, the load the coefficients are written around\n'
            f'\nside_force:          # Magic Formula, pure cornering\n{rows(side, SIDE)}'
            f'\naligning_moment:     # trail times side force, plus a part from lean\n{rows(align, ALIGN)}'
            f'\ndrive_brake:         # nondimensional, sized from the side force\n  load: {list(map(float, drive["load"]))}   # N\n'
            f'  peak_ratio: {list(map(float, drive["peak_ratio"]))}   # peak drive force over peak side force at those loads\n'
            f'{rows(drive, "KX0 KX1 C E DE DCX DCY".split())}'
            f'\nfriction:            # straight line through the peak side friction, for the driver and the speed plan\n'
            f'  at_zero_load: {num(line[1])}\n  per_newton: {num(line[0])}\n'
            f'\nrelaxation:          # distance rolled while the tire builds its force\n  load: {relaxation["load"]}   # N\n'
            f'  side_length: {relaxation["side_length"]}   # m\n  drive_length: {relaxation["drive_length"]}   # m\n')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return line


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('name'); a.add_argument('--cornering', nargs='+', required=True)
    a.add_argument('--drive-brake', nargs='+'); a.add_argument('--same-tire-cornering', nargs='+')
    a.add_argument('--pressure', type=float); a.add_argument('--radius', type=float, default=203.2, help='mm')
    a.add_argument('--like', default=str(ROOT / 'data/tires/example_tire.yaml')); a.add_argument('--private', action='store_true')
    o = a.parse_args()
    like, radius = yaml.safe_load(open(o.like)), o.radius / 1e3
    print('Fitting', o.name)
    p = points(o.cornering, 'SA', 0.5, o.pressure)
    side = fit_side(p)
    drive = like['drive_brake']
    header = [f'Fitted by tools/update_tire.py to {len(o.cornering)} cornering run(s)' + (f' at {o.pressure:g} psi' if o.pressure else '') + '.']
    if o.drive_brake:
        other = fit_side(points(o.same_tire_cornering, 'SA', 0.5, o.pressure)) if o.same_tire_cornering else side
        drive = fit_drive(points(o.drive_brake, 'SL', 0.005, o.pressure), other)
    else:
        header.append(f'Drive and brake were not in the data: copied from {Path(o.like).name}.')
    top = drive['load'][-1]
    align = fit_aligning(p, side, radius, top)
    header.append(f'Relaxation was not fitted: copied from {Path(o.like).name}.')
    if o.private:
        header.insert(0, 'PRIVATE: keep this file off public repositories.')
    path = ROOT / 'data/tires' / ('private' if o.private else '') / f'{o.name}.yaml'
    line = write_tire(path, o.name, header, side, align, drive, like['relaxation'])
    print(f'  peak side friction on the belt {line[1] + line[0] * N0:.2f} at {N0:g} N')
    print(f'Wrote {path.relative_to(ROOT)}\nTo use it, set  files.tire: {path.relative_to(ROOT)}  in AWD_Car.yaml')


if __name__ == '__main__':
    main()
