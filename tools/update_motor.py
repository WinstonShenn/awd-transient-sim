#!/usr/bin/env python3
"""Add a motor: turns an efficiency map and a torque curve into the files the simulation reads.

  python tools/update_motor.py MyMotor --map map.csv --torque-curve curve.csv --rotor-inertia "2.7e-4 kg*m^2"

--map            a grid (first row: shaft torque in Nm, first column: rpm, inside: efficiency in percent),
                 or a list with the columns rpm, torque_Nm, efficiency_pct (any order, scattered points are fine)
--torque-curve   columns rpm, torque_Nm: the most torque at each speed. The motor makes none above the last rpm
--copper-loss    optional, columns torque_Nm, loss_W. Used for torques above the top of the map

The map rarely covers every speed and torque a car uses, so the tool fills in the rest from the losses:
  below the lowest speed   the loss in watts stays what it was at the lowest speed (at low speed nearly all of it is
                           copper loss, which depends on torque and not on speed)
  above the highest torque the loss grows with the copper loss table, or with torque squared if there is none
"""
import argparse
import csv
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from transim import ROOT
from transim.config import read_csv
from transim.units import parse


def read_map(path):
    """-> rpm, torque, efficiency[rpm, torque] as a fraction"""
    rows = [r for r in csv.reader(line for line in open(path) if line.strip() and not line.startswith('#')) if any(r)]
    names = [c.strip().lower() for c in rows[0]]
    if {'rpm', 'torque_nm', 'efficiency_pct'} <= set(names):
        a = np.array(rows[1:], float)
        rpm, torque, eta = (a[:, names.index(n)] for n in ('rpm', 'torque_nm', 'efficiency_pct'))
        R, T = np.unique(rpm), np.unique(torque)
        if len(R) * len(T) == len(a):
            grid = np.full((len(R), len(T)), np.nan)
            grid[np.searchsorted(R, rpm), np.searchsorted(T, torque)] = eta
        else:                                           # scattered: average of the nearest points, closer ones count more
            R, T = np.linspace(rpm.min(), rpm.max(), 15), np.linspace(torque.min(), torque.max(), 15)
            d = (((R[:, None, None] - rpm) / np.ptp(rpm)) ** 2 + ((T[None, :, None] - torque) / np.ptp(torque)) ** 2) + 1e-6
            w = d**-2
            grid = (w * eta).sum(-1) / w.sum(-1)
    else:
        T = np.array(rows[0][1:], float)
        a = np.array(rows[1:], float)
        R, grid = a[:, 0], a[:, 1:]
    if np.nanmax(grid) <= 1.0:
        grid = grid * 100
    if np.isnan(grid).any() or grid.min() <= 0 or grid.max() > 100:
        raise SystemExit(f'{path}: efficiencies must be between 0 and 100 percent with no gaps')
    return R, T, grid / 100


def extend(R, T, eta, top_torque, copper=None):
    """the same map on a grid that also covers low speed and high torque"""
    if R[0] <= 0 or T[0] <= 0:
        raise SystemExit('start the map above 0 rpm and 0 Nm: efficiency has no meaning at zero power')
    power = lambda r, t: t * r * 2 * np.pi / 60
    loss = power(R[:, None], T[None]) * (1 / eta - 1)
    if top_torque > T[-1]:
        more = np.arange(np.ceil(T[-1] / 2 + 0.01) * 2, top_torque + 2, 2.0)
        if copper is not None:
            c = lambda t: np.interp(t, *copper)
            if more[-1] > copper[0][-1]:                # past the end of the table: torque squared
                last = copper[0][-1]
                c = lambda t: np.interp(t, *copper) * np.maximum(1, t / last) ** 2
            extra = c(more) - c(T[-1])
            loss = np.hstack([loss, loss[:, -1:] + extra[None]])
        else:
            loss = np.hstack([loss, loss[:, -1:] * (more / T[-1])[None] ** 2])
        T = np.concatenate([T, more])
    slow = np.array([r for r in (100, 200, 300, 400, 500, 700, 1000, 1400, 2000, 3000) if r < R[0] * 0.9])
    loss = np.vstack([np.repeat(loss[:1], len(slow), 0), loss])
    R = np.concatenate([slow, R])
    P = power(R[:, None], T[None])
    return R, T, P / (P + loss)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('name'); a.add_argument('--map', required=True); a.add_argument('--torque-curve', required=True)
    a.add_argument('--copper-loss'); a.add_argument('--rotor-inertia', required=True)
    a.add_argument('--note', default='', help='where the numbers come from')
    o = a.parse_args()
    parse(o.rotor_inertia, 'inertia', '--rotor-inertia')
    curve = read_csv(o.torque_curve)
    if not {'rpm', 'torque_Nm'} <= set(curve) or np.any(np.diff(curve['rpm']) <= 0):
        raise SystemExit('the torque curve needs the columns rpm, torque_Nm with rpm going up')
    copper = None
    if o.copper_loss:
        c = read_csv(o.copper_loss); copper = (c['torque_Nm'], c['loss_W'])
    R0, T0, eta0 = read_map(o.map)
    R, T, eta = extend(R0, T0, eta0, curve['torque_Nm'].max(), copper)
    folder = ROOT / 'data/motors' / o.name; (folder / 'source').mkdir(parents=True, exist_ok=True)
    for src in filter(None, (o.map, o.torque_curve, o.copper_loss)):
        to = folder / 'source' / Path(src).name
        if to.resolve() != Path(src).resolve():
            shutil.copy(src, to)
    with open(folder / 'efficiency_map.csv', 'w') as f:
        f.write(f'# Motor efficiency, percent. Rows: rpm. Columns: shaft torque, Nm. Written by tools/update_motor.py from {Path(o.map).name}.\n'
                f'# Filled in from the losses: below {R0[0]:g} rpm and above {T0[-1]:g} Nm.\n')
        w = csv.writer(f); w.writerow(['rpm', *(f'{t:g}' for t in T)])
        for r, row in zip(R, eta):
            w.writerow([f'{r:g}', *(f'{100 * x:.2f}' for x in row)])
    with open(folder / 'torque_curve.csv', 'w') as f:
        f.write('rpm,torque_Nm\n' + ''.join(f'{r:g},{t:g}\n' for r, t in zip(curve['rpm'], curve['torque_Nm'])))
    (folder / 'motor.yaml').write_text(yaml.safe_dump(dict(
        name=o.name, note=o.note, rotor_inertia=o.rotor_inertia, torque_curve='torque_curve.csv',
        efficiency_map='efficiency_map.csv'), sort_keys=False, width=110))
    print(f'Wrote {folder.relative_to(ROOT)}: {len(R)} speeds x {len(T)} torques, best efficiency {100 * eta.max():.1f} %, '
          f'peak torque {curve["torque_Nm"].max():g} Nm')
    print(f'To use it, set  files.motor: {(folder / "motor.yaml").relative_to(ROOT)}  in AWD_Car.yaml')


if __name__ == '__main__':
    main()
