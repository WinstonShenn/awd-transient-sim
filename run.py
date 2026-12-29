#!/usr/bin/env python3
"""Run the car in AWD_Car.yaml through an event.

  python run.py lap                         one lap of the track in files.track
  python run.py brake  --speed 31           full brakes to a stop
  python run.py launch --to-speed 33        full throttle from standstill
  python run.py corner --speed 11 --radius 9.125 [--crossover]
  python run.py spin   --speed 19 --radius 30
  python run.py drop   --height 100         mm, all four wheels
  python run.py bump   --height 25.4 --length 400 --speed 15 --side both|right|left [--braking]      height < 0 is a pothole
  python run.py worst                       every event at test belt grip, for sizing parts

Options for every event:
  --set path=value    change a YAML value for this run only, as often as you like
  --compare           run the car as it is in the YAML too, and print both
  --worst-grip        test belt grip, highest downforce, no losses
  --csv file.csv      every signal, one row per millisecond (--csv-step 10 for every 10 ms)
  --plot file.html    charts to look at in a browser
"""
import argparse
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from transim import links, report, scenarios as sc, strength
from transim.config import Car


def simulate(a, car):
    if a.worst_grip:
        car = sc.worst_case(car)
    if a.event == 'lap':
        return sc.lap(car)
    if a.event == 'brake':
        return sc.brake(car, a.speed or 31, a.steer)
    if a.event == 'launch':
        return sc.launch(car, a.to_speed, a.steer)
    if a.event == 'corner':
        return sc.corner(car, a.speed or 11, a.radius or 9.125, crossover=a.crossover)
    if a.event == 'spin':
        return sc.spin(car, a.speed or 19, a.radius or 30)
    if a.event == 'drop':
        return sc.drop(car, (100 if a.height is None else a.height) / 1e3, np.radians(a.pitch))
    return sc.bump(car, (25.4 if a.height is None else a.height) / 1e3, a.length / 1e3, a.speed or 15, a.side, a.braking)


def worst_events(car):
    """the events that size parts. {name: (function, arguments, keep only the part before a spin)}"""
    w, track = sc.worst_case(car), car.change(grip_scale=car.p['grip_scale'])
    out = {'brake from 38 m/s': (sc.brake, (w, 38), False), 'launch to 38 m/s': (sc.launch, (w, 38), False)}
    for s in (1, -1):
        for t in (0.8, 1.1, 1.5):
            out[f'brake and steer {"left" if s > 0 else "right"} at {t} s'] = (sc.brake, (w, 38, s, t), False)
        for t in (0.7, 1.2, 2.0):
            out[f'launch and steer {"left" if s > 0 else "right"} at {t} s'] = (sc.launch, (w, 38, s, t), True)
        for v, R in ((12, 6), (16, 10), (20, 15), (25, 22), (30, 30)):
            out[f'corner {v} m/s, {R} m, {"left" if s > 0 else "right"}'] = (sc.corner, (w, v, s * R, 3), True)
    for v in (5, 10, 15, 20, 30):
        for side in ('both', 'right'):
            out[f'25 mm curb at {v} m/s, {side}'] = (sc.bump, (w, 0.0254, 0.4, v, side), False)
            out[f'51 mm hole at {v} m/s, {side}'] = (sc.bump, (w, -0.0508, 0.3, v, side), False)
    asphalt = w.change(grip_scale=car.p['grip_scale'])
    for v in (10, 15, 25):
        out[f'25 mm curb at {v} m/s on the brakes'] = (sc.bump, (asphalt, 0.0254, 0.4, v, 'both', True), False)
        out[f'51 mm hole at {v} m/s on the brakes'] = (sc.bump, (asphalt, -0.0508, 0.3, v, 'both', True), False)
    out['100 mm drop'] = (sc.drop, (track, 0.1), False)
    out['spin with locked wheels'] = (sc.spin, (track,), False)
    out['lap'] = (sc.lap, (track,), False)
    return out


def _worst_job(job):
    name, (f, args, cut) = job
    run = f(*args)
    keep = sc.before_spinning(run) if cut else slice(None)
    forces, _, detail = links.link_loads(run.car, run)
    return name, strength.safety_factors(run.car, forces, detail, keep), forces[keep].max((0,)), forces[keep].min((0,))


def worst(car):
    with Pool() as pool:
        rows = pool.map(_worst_job, worst_events(car).items(), chunksize=1)
    print(report.worst_table(rows))


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('event', choices=['lap', 'brake', 'launch', 'corner', 'spin', 'drop', 'bump', 'worst'])
    a.add_argument('--car', default=str(Path(__file__).resolve().parent / 'AWD_Car.yaml'))
    a.add_argument('--set', action='append', default=[], metavar='path=value')
    for flag in ('compare', 'worst-grip', 'crossover', 'braking'):
        a.add_argument('--' + flag, action='store_true')
    for number in ('speed', 'radius', 'height'):
        a.add_argument('--' + number, type=float)
    a.add_argument('--to-speed', type=float, default=33); a.add_argument('--steer', type=float, default=0, help='-1 to 1, one steering sweep during brake or launch')
    a.add_argument('--length', type=float, default=400); a.add_argument('--pitch', type=float, default=0, help='deg, for drop. Below 0 the rear lands first')
    a.add_argument('--side', choices=['both', 'right', 'left'], default='both')
    a.add_argument('--csv'); a.add_argument('--csv-step', type=int, default=1, help='ms between rows'); a.add_argument('--plot')
    a = a.parse_args()
    try:
        car = Car(a.car, a.set)
        if a.event == 'worst':
            return worst(car)
        cars = {'as set': car}
        if a.compare:
            cars = {'YAML': Car(a.car), 'with --set': car}
        runs = {}
        for name, c in cars.items():
            run = simulate(a, c)
            run.forces, run.pushrod_check, detail = links.link_loads(run.car, run)
            run.safety = strength.safety_factors(run.car, run.forces, detail)
            runs[name] = run
    except (ValueError, RuntimeError, FileNotFoundError) as e:
        sys.exit(f'Error: {e}')
    print(report.summary(a.event, runs))
    last = runs[list(runs)[-1]]
    if a.csv:
        report.write_csv(last, a.csv, a.csv_step); print(f'Signals: {a.csv}')
    if a.plot:
        report.write_plots(a.event, runs, a.plot); print(f'Charts: {a.plot}')


if __name__ == '__main__':
    try:
        main()
    except BrokenPipeError:                 # output piped into head or less
        sys.stderr.close()
