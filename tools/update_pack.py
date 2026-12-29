#!/usr/bin/env python3
"""Add a battery pack from two constant current discharge tests of one cell.

  python tools/update_pack.py MyPack --low low.csv --low-current 6 --high high.csv --high-current 95 \\
      --series 136 --parallel 1 --max-current 270 --min-voltage 3.0

Each test is a CSV with the columns discharged_Ah, voltage_V. At the same charge the two tests differ only by current:
  resistance   = (voltage at low current - voltage at high current) / (high current - low current)
  open voltage = voltage at low current + low current x resistance
Already have a table? Give --table with the columns soc, ocv_V, resistance_mohm and --capacity instead of the tests.
"""
import argparse
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from transim import ROOT
from transim.config import read_csv


def from_tests(low, i_low, high, i_high):
    """-> capacity in Ah, state of charge, open voltage, resistance in ohm, for one cell"""
    a, b = read_csv(low), read_csv(high)
    for name, t in ((low, a), (high, b)):
        if not {'discharged_Ah', 'voltage_V'} <= set(t):
            raise SystemExit(f'{name}: needs the columns discharged_Ah, voltage_V')
    capacity = a['discharged_Ah'][-1]
    soc = np.array([0, .02, .05, .1, .15, .2, .3, .4, .5, .6, .7, .8, .9, .95, 1.0])
    used = (1 - soc) * capacity
    Va, Vb = np.interp(used, a['discharged_Ah'], a['voltage_V']), np.interp(used, b['discharged_Ah'], b['voltage_V'])
    R = (Va - Vb) / (i_high - i_low)
    covered = (used <= b['discharged_Ah'][-1] * 0.97) & (used >= capacity * 0.02)    # the ends of a test are not steady
    R = np.interp(soc, soc[covered], R[covered])
    if np.any(R <= 0):
        raise SystemExit('the high current test must sit below the low current test everywhere')
    return capacity, soc, Va + i_low * R, R


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('name')
    for n in ('low', 'high', 'table'):
        a.add_argument('--' + n)
    for n in ('low-current', 'high-current', 'capacity'):
        a.add_argument('--' + n, type=float)
    a.add_argument('--series', type=int, required=True); a.add_argument('--parallel', type=int, required=True)
    a.add_argument('--max-current', type=float, required=True, help='A, for one cell')
    a.add_argument('--min-voltage', type=float, required=True, help='V, for one cell')
    a.add_argument('--wiring-resistance', type=float, default=0, help='mohm, busbars, fuse, contactors and cables together')
    a.add_argument('--note', default='')
    o = a.parse_args()
    if o.table:
        t = read_csv(o.table)
        if o.capacity is None or not {'soc', 'ocv_V', 'resistance_mohm'} <= set(t):
            raise SystemExit('--table needs the columns soc, ocv_V, resistance_mohm, and --capacity in Ah')
        capacity, soc, ocv, R = o.capacity, t['soc'], t['ocv_V'], t['resistance_mohm'] / 1e3
        if np.any(np.diff(soc) <= 0) or soc[0] < 0 or soc[-1] > 1:
            raise SystemExit('soc must go up from 0 to 1')
    elif o.low and o.high and o.low_current and o.high_current:
        capacity, soc, ocv, R = from_tests(o.low, o.low_current, o.high, o.high_current)
    else:
        raise SystemExit('give both tests with their currents, or --table with --capacity')
    folder = ROOT / 'data/packs' / o.name; (folder / 'source').mkdir(parents=True, exist_ok=True)
    for src in filter(None, (o.low, o.high, o.table)):
        to = folder / 'source' / Path(src).name
        if to.resolve() != Path(src).resolve():
            shutil.copy(src, to)
    with open(folder / 'cell_curve.csv', 'w') as f:
        f.write('# One cell. soc: 1 is full. Written by tools/update_pack.py\nsoc,ocv_V,resistance_mohm\n')
        f.write(''.join(f'{s:g},{v:.4f},{r * 1e3:.3f}\n' for s, v, r in zip(soc, ocv, R)))
    (folder / 'pack.yaml').write_text(yaml.safe_dump(dict(
        name=o.name, note=o.note, curve='cell_curve.csv', series=o.series, parallel=o.parallel, capacity=f'{capacity:g} Ah',
        max_current=f'{o.max_current:g} A', min_voltage=f'{o.min_voltage:g} V',
        wiring_resistance=f'{o.wiring_resistance:g} mohm'), sort_keys=False, width=110))
    mean = np.trapezoid(ocv, soc) if hasattr(np, 'trapezoid') else np.trapz(ocv, soc)
    print(f'Wrote {folder.relative_to(ROOT)}: {o.series * ocv[-1]:.0f} V full, {o.series * ocv[0]:.0f} V empty, '
          f'{mean * o.series * capacity * o.parallel / 1e3:.2f} kWh, {o.series / o.parallel * np.interp(.5, soc, R):.3f} ohm at half charge')
    print(f'To use it, set  files.cell: {(folder / "pack.yaml").relative_to(ROOT)}  in AWD_Car.yaml')


if __name__ == '__main__':
    main()
