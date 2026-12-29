#!/usr/bin/env python3
"""Make the kinematics table from a set of hardpoints. Run it whenever a hardpoint changes.

  python tools/update_kinematics.py                               # rebuild the table AWD_Car.yaml uses
  python tools/update_kinematics.py data/hardpoints/REV13.yaml    # new set of points -> data/kinematics/REV13
  python tools/update_kinematics.py --from-csv points.csv --units in --name REV13
  python tools/update_kinematics.py --camber -2 --toe 0.2 --name REV12_camber2

A new set of points: copy data/hardpoints/REV12.yaml, change the numbers, and give the new file to this tool.
--from-csv takes the columns axle,point,x,y,z (axle is front or rear, point names as in REV12.yaml, right hand wheel,
x forward, y left, z up) and writes the YAML file for you.

--camber, --toe (deg) and --ride (mm, + raises the car) set the car up the way you would in the garage, with an upper ball
joint shim, the tie rod length and the pushrod length, and work out the whole motion again. Small camber and toe changes
can also be made in AWD_Car.yaml, which only adds the angle and keeps the rest of the motion. Ride height can only be
changed here.
"""
import argparse
import csv
import shutil
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from transim import ROOT, kinematics as kin
from transim.units import parse


def from_csv(path, units, name):
    points = {'front': {}, 'rear': {}}
    for r in csv.DictReader(line for line in open(path) if line.strip() and not line.startswith('#')):
        points[r['axle'].strip()][r['point'].strip()] = [float(r[a]) for a in 'xyz']
    out = ROOT / 'data/hardpoints' / f'{name}.yaml'
    text = f'# Hardpoints from {Path(path).name}, right hand wheel, [x forward, y left, z up]\nunits: {units}\n'
    for axle, p in points.items():
        text += f'\n{axle}:\n'
        for n in p:
            text += f'  {n + ":":17s}{str(p[n]):42s}# {kin.POINTS.get(n, "")}\n'
    out.write_text(text)
    return out


def summary(axle, c, table):
    """the numbers a suspension designer checks first"""
    t = lambda z=0.0, r=0.0: c.at(z, r)
    h, q = 1e-4, t()
    a, b = t(-h), t(h)
    per = lambda name: (b[name] - a[name]) / (2 * h)
    k = q['upper_ball'] - q['lower_ball']
    ground = q['lower_ball'] + k * (q['contact'][2] - q['lower_ball'][2]) / k[2]
    dy = per('contact')[1]
    travel, L = table['travel'], table['values'][:, len(table['rack']) // 2, 0]
    print(f'\n{axle.upper()}')
    rows = [('static camber, toe', f'{np.degrees(q["camber"]):.2f}, {np.degrees(q["toe"]):.2f} deg'),
            ('spring motion ratio', f'{-per("damper_length"):.3f} damper travel per wheel travel'),
            ('camber change', f'{np.degrees(per("camber")) / 1e3 * 25.4:.2f} deg per inch of bump'),
            ('bump steer', f'{np.degrees(per("toe")) / 1e3 * 25.4:.3f} deg toe in per inch of bump'),
            ('roll center height', f'{-dy * abs(q["contact"][1]) * 1e3:.1f} mm'),
            ('caster, kingpin angle', f'{np.degrees(np.arctan2(-k[0], k[2])):.2f}, {np.degrees(np.arctan2(k[1], k[2])):.2f} deg'),
            ('scrub radius, trail', f'{(ground[1] - q["contact"][1]) * 1e3:.1f}, {(ground[0] - q["contact"][0]) * 1e3:.1f} mm'),
            ('damper length', f'{L[0] * 1e3:.1f} mm at {travel[0] * 1e3:.0f} mm droop, {L[-1] * 1e3:.1f} mm at {travel[-1] * 1e3:.0f} mm bump')]
    if len(table['rack']) > 1:
        rack, toe = table['rack'], table['values'][np.argmin(abs(travel)), :, kin.COLUMNS.index('toe')]
        slope = abs(np.polyfit(toe, rack, 1)[0])
        rows += [('steer at the rack ends', f'{np.degrees(toe[0]):.1f} to {np.degrees(toe[-1]):.1f} deg'),
                 ('rack per wheel angle', f'{slope * 1e3:.1f} mm/rad on average, for steering.rack_per_wheel_angle')]
    for n, v in rows:
        print(f'  {n:24s}{v}')


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('hardpoints', nargs='?'); a.add_argument('--name', help='folder under data/kinematics')
    a.add_argument('--from-csv'); a.add_argument('--units', choices=['in', 'mm', 'm'], default='mm')
    a.add_argument('--camber', type=float); a.add_argument('--toe', type=float); a.add_argument('--ride', type=float, default=0)
    a.add_argument('--front-only', action='store_true', help='apply --camber, --toe, --ride to the front only')
    a.add_argument('--rear-only', action='store_true', help='apply --camber, --toe, --ride to the rear only')
    a.add_argument('--bump', type=float, default=55, help='mm of wheel travel up'); a.add_argument('--droop', type=float, default=45, help='mm down')
    a.add_argument('--rack', type=float, default=26, help='mm of rack each way')
    o = a.parse_args()
    car = yaml.safe_load(open(ROOT / 'AWD_Car.yaml'))
    current = ROOT / car['files']['kinematics']
    if o.from_csv:
        if not o.name:
            raise SystemExit('--from-csv needs --name')
        source = from_csv(o.from_csv, o.units, o.name)
    elif o.hardpoints:
        source = Path(o.hardpoints).resolve()
        inside = ROOT / 'data/hardpoints' / source.name
        if ROOT not in source.parents:
            shutil.copy(source, inside); source = inside
    else:
        source = ROOT / yaml.safe_load(open(current / 'info.yaml'))['hardpoints']
    adjusted = o.camber is not None or o.toe is not None or o.ride
    if adjusted and not o.name:
        raise SystemExit('give the adjusted car its own --name')
    folder = ROOT / 'data/kinematics' / (o.name or (source.stem if (o.hardpoints or o.from_csv) else current.name))

    points, radius = kin.read_hardpoints(source), parse(car['tire']['radius'], 'length', 'tire.radius')
    step = 2.5
    travel = np.arange(-round(o.droop / step), round(o.bump / step) + 1) * step * 1e-3
    racks = np.linspace(-o.rack, o.rack, 2 * round(o.rack / 2) + 1) * 1e-3      # about 2 mm apart, one of them at 0
    tables, corners = {}, {}
    for axle in ('front', 'rear'):
        apply = not (o.front_only and axle == 'rear') and not (o.rear_only and axle == 'front')
        angle = lambda v: None if v is None or not apply else np.radians(v)
        try:
            corners[axle] = kin.Corner(points[axle], radius, angle(o.camber), angle(o.toe), o.ride * 1e-3 if apply else 0)
            tables[axle] = kin.build_table(corners[axle], travel, racks if axle == 'front' else np.zeros(1))
        except ValueError as e:
            raise SystemExit(f'{axle}: {e}. Check the points, or ask for less with --bump, --droop or --rack') from None
        summary(axle, corners[axle], tables[axle])
    setup = {k: v for k, v in dict(camber_deg=o.camber, toe_deg=o.toe, ride_mm=o.ride or None).items() if v is not None}
    kin.write_table(folder, tables, dict(hardpoints=str(source.relative_to(ROOT).as_posix()), fingerprint=kin.fingerprint(source),
                                         wheel_radius=radius, adjusted=setup))
    print(f'\nWrote {folder.relative_to(ROOT)}')
    if folder != current:
        print(f'To use it, set  files.kinematics: {folder.relative_to(ROOT)}  in AWD_Car.yaml')
    if setup:
        print('Set suspension.*.camber and .toe in AWD_Car.yaml to the same angles, otherwise the difference is added on top.')


if __name__ == '__main__':
    main()
