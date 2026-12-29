#!/usr/bin/env python3
"""Add a track from the x, y points of its centerline.

  python tools/update_track.py MyTrack points.csv                 # columns x, y in meters, in driving order
  python tools/update_track.py MyTrack points.csv --width 3.0     # drive the smoothest line inside a 3 m wide track

The points may be 0.2 to 5 m apart. They are smoothed, spaced every 0.1 m, and given a heading and a curvature.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from transim import ROOT
from transim.config import read_csv


def resample(P, step):
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    at = np.arange(0, s[-1], step)
    return np.stack([np.interp(at, s, P[:, i]) for i in (0, 1)], 1)


def smooth(P, sigma):
    """Gaussian average over `sigma` points, ends kept"""
    n = int(3 * sigma)
    w = np.exp(-0.5 * (np.arange(-n, n + 1) / sigma) ** 2); w /= w.sum()
    return np.stack([np.convolve(np.pad(P[:, i], n, 'reflect', reflect_type='odd'), w, 'valid') for i in (0, 1)], 1)


def smoothest_line(P, half):
    """offsets d from the centerline, |d| <= half, that make the sum of squared second differences least.
    Quadratic problem with bounds, solved by ADMM: solve without bounds, clip, correct, repeat"""
    n = len(P)
    t = np.gradient(P, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]
    normal = np.stack([-t[:, 1], t[:, 0]], 1)
    D = np.zeros((n - 2, n)); i = np.arange(n - 2)
    D[i, i], D[i, i + 1], D[i, i + 2] = 1, -2, 1
    A, b = 1e-7 * np.eye(n), np.zeros(n)
    for c in (0, 1):
        M = D * normal[:, c]
        A += M.T @ M; b -= M.T @ (D @ P[:, c])
    rho = 1e-3
    solve = np.linalg.inv(A + rho * np.eye(n))
    z = u = np.zeros(n)
    for _ in range(4000):
        d = solve @ (b + rho * (z - u)); z = np.clip(d + u, -half, half); u = u + d - z
    return P + normal * z[:, None]


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('name'); a.add_argument('points'); a.add_argument('--width', type=float, default=0, help='m the car may use, car width already taken off')
    a.add_argument('--smoothing', type=float, default=0.8, help='m, how much corners are rounded')
    o = a.parse_args()
    d = read_csv(o.points)
    P = resample(np.stack([d['x'], d['y']], 1), 0.5)
    if o.width:
        P = smoothest_line(P, o.width / 2)
    P = resample(smooth(resample(P, 0.1), o.smoothing / 0.1), 0.1)
    heading = np.unwrap(np.arctan2(np.gradient(P[:, 1]), np.gradient(P[:, 0])))
    h = smooth(np.stack([heading, heading], 1), 5)[:, 0]
    curvature = np.gradient(h, 0.1)
    out = ROOT / 'data/tracks' / f'{o.name}.csv'
    with open(out, 'w') as f:
        f.write(f'# From {Path(o.points).name}. s: distance (m), curvature: 1/m, + turns left, x y: m, heading: rad\ns,curvature,x,y,heading\n')
        for k in range(len(P)):
            f.write(f'{k * 0.1:.1f},{curvature[k]:.7g},{P[k, 0]:.5f},{P[k, 1]:.5f},{heading[k]:.7g}\n')
    print(f'Wrote {out.relative_to(ROOT)}: {len(P) * 0.1:.0f} m, tightest radius {1 / abs(curvature).max():.1f} m')
    if abs(curvature).max() > 0.33:
        print('Warning: corners tighter than 3 m radius. The car cannot steer that tight; check the points or raise --smoothing')
    print(f'To use it, set  files.track: {out.relative_to(ROOT)}  in AWD_Car.yaml')


if __name__ == '__main__':
    main()
