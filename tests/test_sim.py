#!/usr/bin/env python3
"""Checks of the whole package. Run:  python tests/test_sim.py      (or pytest). Takes well under a minute."""
import contextlib
import io
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / 'tools')]
from transim import engine, kinematics as kin, links, powertrain, scenarios as sc, strength, tire  # noqa: E402
from transim.config import Car  # noqa: E402
from transim.units import parse  # noqa: E402

EXAMPLE = 'files.tire=data/tires/example_tire.yaml'                 # the tests do not depend on anyone's private tire
FLAT = 'road.roughness=0'


def car(*overrides):
    return Car(overrides=[EXAMPLE, *overrides])


def close(a, b, tolerance, what=''):
    assert abs(a - b) <= tolerance, f'{what}: {a} is not within {tolerance} of {b}'


def fails(f, word):
    try:
        f()
    except (ValueError, SystemExit) as e:
        assert word in str(e), f'the message should mention "{word}": {e}'
        return
    raise AssertionError(f'should have stopped with a message about "{word}"')


# ------------------------------------------------------------------------------------------- inputs
def test_units():
    close(parse('175 lb/in', 'stiffness'), 30647.2, 0.1)
    close(parse('30.647 N/mm', 'stiffness'), 30647, 0.1)
    fails(lambda: parse('175', 'stiffness', 'spring'), 'needs a stiffness unit')
    fails(lambda: parse('175 mm', 'stiffness', 'spring'), 'needs a stiffness unit')


def test_yaml_mistakes_stop_the_run():
    fails(lambda: car('suspension.front.sprng_rate=100 lb/in'), 'there is no')
    d = yaml.safe_load(open(ROOT / 'AWD_Car.yaml'))
    d['mass']['totl'] = '1 kg'
    path = ROOT / '_test_car.yaml'
    path.write_text(yaml.safe_dump(d))
    try:
        fails(lambda: Car(path), 'mass.totl')
    finally:
        path.unlink()


def test_stale_kinematics_table_is_noticed():
    d = yaml.safe_load(open(ROOT / 'data/hardpoints/REV12.yaml'))
    d['front']['upper_ball'][2] += 0.1
    points, table, path = ROOT / 'data/hardpoints/_test.yaml', ROOT / 'data/kinematics/_test', ROOT / '_test_car.yaml'
    points.write_text(yaml.safe_dump(d))
    shutil.copytree(ROOT / 'data/kinematics/REV12', table)
    info = yaml.safe_load(open(table / 'info.yaml')); info['hardpoints'] = 'data/hardpoints/_test.yaml'
    (table / 'info.yaml').write_text(yaml.safe_dump(info))
    try:
        fails(lambda: car('files.kinematics=data/kinematics/_test'), 'update_kinematics.py')
    finally:
        points.unlink(); shutil.rmtree(table)


# ------------------------------------------------------------------------------------------- parts
def test_links_keep_their_length():
    for axle, points in kin.read_hardpoints(ROOT / 'data/hardpoints/REV12.yaml').items():
        c = kin.Corner(points)
        for z, rack in ((-0.03, 0.01), (0, 0), (0.025, -0.02)):
            q = c.at(z, rack)
            for a, b in (('upper_ball', 'lower_ball'), ('tie_inner', 'tie_outer'), ('pushrod_arm', 'pushrod_rocker'),
                         ('droplink_rocker', 'droplink_bar'), ('upper_front', 'upper_ball'), ('lower_rear', 'lower_ball')):
                if b == 'droplink_bar':
                    arm = kin.rotation(np.array([0, 1.0, 0]), q['bar_angle']) @ (points[b] - points['bar_axis'])
                    end = points['bar_axis'] + arm
                else:
                    end = q[b]
                close(np.linalg.norm(q[a] - end), np.linalg.norm(points[a] - points[b]), 1e-9, f'{axle} {a} {b}')
            close(q['wheel_center'][2] - points['wheel_center'][2], z, 1e-9, 'wheel travel')


def test_table_matches_the_hardpoints():
    c = car()
    for axle, t in c.kin.items():
        if axle == 'info':
            continue
        i, j = 7, len(t['rack']) // 3
        fresh = kin.build_table(kin.Corner(c.points[axle]), t['travel'][i:i + 1], t['rack'][j:j + 1])
        assert np.allclose(fresh['values'][0, 0], t['values'][i, j], atol=1e-7)


def test_garage_adjustments():
    points = kin.read_hardpoints(ROOT / 'data/hardpoints/REV12.yaml')['front']
    q = kin.Corner(points, camber=np.radians(-2), toe=np.radians(0.3)).at(0.0)
    close(np.degrees(q['camber']), -2, 1e-6); close(np.degrees(q['toe']), 0.3, 1e-6)
    raised = kin.Corner(points, ride=0.01)
    close(raised.at(-0.01)['damper_length'], raised.damper, 1e-9, 'spring length after raising the car')


def test_tire_in_c_matches_python():
    c = car('tire.track_grip=1.0')
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        (d / 'p.txt').write_text('\n'.join(f'{n} {np.size(v)} ' + ' '.join(repr(float(x)) for x in np.ravel(v)) for n, v in c.p.items()))
        subprocess.run([engine.compiler(), '-std=c99', '-O2', '-o', d / 't', ROOT / 'tests/tire_harness.c', '-lm'], check=True)
        a = np.loadtxt(io.StringIO(subprocess.run([d / 't', d / 'p.txt'], capture_output=True, text=True, check=True).stdout))
    fx, fy, mz = tire.combined(c.tire, a[:, 0], a[:, 1], 0.02, a[:, 2], c.p['wheel_radius'])
    for name, mine, theirs in (('Fx', fx, a[:, 3]), ('Fy', fy, a[:, 4]), ('Mz', mz, a[:, 5])):
        assert np.allclose(mine, theirs, atol=1e-4), f'{name} differs by up to {abs(mine - theirs).max()}'


# ------------------------------------------------------------------------------------------- physics
def test_standing_car_weighs_what_it_should():
    r = sc.brake(car(FLAT, 'aero.downforce_area=0 m^2', 'aero.drag_area=0 m^2'), speed=10)
    before = r['t'] < 0.4
    p = r.car.p
    close(r['Fz'][before].sum(1).mean(), p['mass'] * p['gravity'], 3, 'sum of the tire loads')
    close(r['Fz'][before][:, :2].sum(1).mean() / (p['mass'] * p['gravity']),
          0.4766 + p['rolling_resistance'] * 0.279 / r.car.wheelbase, 0.001, 'front share, with a little from rolling resistance')


def test_braking_load_transfer():
    r = sc.brake(car(FLAT, 'aero.downforce_area=0 m^2', 'aero.drag_area=0 m^2'), speed=25)
    steady = (r['t'] > 1.0) & (r['t'] < 1.4)
    p, x = r.car.p, r.car.x
    front = r['Fz'][steady][:, :2].sum(1).mean()
    expected = p['mass'] * (p['gravity'] * x['mass.front_share'] - r['ax'][steady].mean() * x['mass.cg_height'] / r.car.wheelbase)
    close(front, expected, 25, 'front axle load while braking')


def test_corner_has_the_right_acceleration():
    r = sc.corner(car(FLAT), speed=9, radius=9.125)
    end = r['t'] > 5
    v, rate = np.hypot(r['vx'], r['vy'])[end].mean(), r['yaw_rate'][end].mean()
    close(abs(r['ay'][end].mean()), v * abs(rate), 0.1, 'v times yaw rate')


def test_battery_power_and_voltage():
    r = sc.launch(car())
    p = r.car.p
    assert r['dc_power'].max() < p['power_limit'] * 1.02
    U = p['cells_series'] * np.interp(r['soc'], p['cell_soc'], p['cell_ocv'])
    R = p['cells_series'] / p['cells_parallel'] * np.interp(r['soc'], p['cell_soc'], p['cell_resistance'])
    assert np.allclose(r['pack_voltage'], U - r['pack_current'] * R, atol=0.05)
    assert np.allclose(r['pack_voltage'] * r['pack_current'], r['dc_power'], atol=5)
    close(powertrain.motor_dc_power(r.car, r['motor'][3000], r['spin'][3000]).sum(), r['dc_power'][3000], 20, 'motor map, Python against C')


def test_two_ways_to_the_pushrod_force():
    r = sc.launch(car())
    forces, check, _ = links.link_loads(r.car, r)
    difference = abs(forces[..., 5] - check)
    assert difference.max() < 150 and difference.mean() < 25, f'{difference.max():.0f} N, mean {difference.mean():.0f} N'


def test_lap_and_time_step():
    a = sc.lap(car())
    assert not a.left_track
    close(a.time, 71.55, 0.05, 'lap time of the example car')
    b = sc.lap(car('simulation.time_step=0.025 ms'))
    close(a.time, b.time, 0.02, 'lap time with half the time step')
    forces, _, detail = links.link_loads(a.car, a)
    for rows in strength.safety_factors(a.car, forces, detail).values():
        assert min(r[2] for r in rows) > 1


# ------------------------------------------------------------------------------------------- tools
def run_tool(module, *arguments):
    old, sys.argv = sys.argv, [module.__name__, *map(str, arguments)]
    try:
        with contextlib.redirect_stdout(io.StringIO()) as out:
            module.main()
        return out.getvalue()
    finally:
        sys.argv = old


def test_tire_tool_recovers_a_known_tire():
    import update_tire
    c = yaml.safe_load(open(ROOT / 'data/tires/example_tire.yaml'))
    rng, rows, drive = np.random.default_rng(0), [], []
    for load in (222, 445, 667, 890, 1112):
        for lean in (0, 2, 4):
            sa = np.concatenate([np.linspace(0, 12, 300), np.linspace(12, -12, 600), np.linspace(-12, 0, 300)])
            g = np.radians(lean)
            _, fy, mz = tire.combined(c, 0 * sa, np.radians(-sa), g, 0 * sa + load, 0.2032)
            rows.append(np.stack([sa, 0 * sa + lean, 0 * sa - load, fy + rng.normal(0, 5, len(sa)), mz], 1))
        for hold in (0, -3, -6):
            sl = np.concatenate([np.linspace(0, .2, 300), np.linspace(.2, -.2, 600), np.linspace(-.2, 0, 300)])
            fx, fy, _ = tire.combined(c, sl, np.radians(-hold + 0 * sl), 0, 0 * sl + load, 0.2032)
            drive.append(np.stack([sl, 0 * sl + hold, 0 * sl, 0 * sl - load, fx, fy], 1))
    with tempfile.TemporaryDirectory() as d:
        np.savetxt(f'{d}/a.csv', np.concatenate(rows), delimiter=',', header='SA,IA,FZ,FY,MZ', comments='')
        np.savetxt(f'{d}/b.csv', np.concatenate(drive), delimiter=',', header='SL,SA,IA,FZ,FX,FY', comments='')
        path = ROOT / 'data/tires/private/_test.yaml'
        try:
            run_tool(update_tire, '_test', '--cornering', f'{d}/a.csv', '--drive-brake', f'{d}/b.csv', '--private')
            new = yaml.safe_load(open(path))
        finally:
            path.unlink(missing_ok=True)
    a, N = np.radians(np.linspace(-10, 10, 41)), 800.0
    for k in (0.0, 0.05):
        for n, (x, y) in enumerate(zip(tire.combined(c, k, a, 0.03, N, 0.2032), tire.combined(new, k, a, 0.03, N, 0.2032))):
            limit = (0.06 * 2.4 * N, 0.05 * 2.4 * N, 5)[n]
            assert abs(x - y).max() < limit, f'{("Fx", "Fy", "Mz")[n]} at slip ratio {k}: off by {abs(x - y).max():.1f}'


def test_motor_tool():
    import update_motor
    with tempfile.TemporaryDirectory() as d:
        Path(d, 'map.csv').write_text('rpm,5,10,20\n2000,90,88,80\n10000,92,95,94\n')
        Path(d, 'curve.csv').write_text('rpm,torque_Nm\n0,25\n10000,25\n15000,15\n')
        folder = ROOT / 'data/motors/_test'
        try:
            run_tool(update_motor, '_test', '--map', f'{d}/map.csv', '--torque-curve', f'{d}/curve.csv', '--rotor-inertia', '1e-4 kg*m^2')
            c = car('files.motor=data/motors/_test/motor.yaml')
        finally:
            shutil.rmtree(folder, ignore_errors=True)
    close(float(powertrain.efficiency(c, 10000, 10)), 0.95, 1e-6)
    assert powertrain.efficiency(c, 500, 20) < 0.6                  # copper loss dominates at low speed


def test_pack_tool():
    import update_pack
    with tempfile.TemporaryDirectory() as d:
        ah = np.linspace(0, 10, 101)
        for name, i in (('low', 5), ('high', 100)):
            np.savetxt(f'{d}/{name}.csv', np.stack([ah, 4.2 - 0.09 * ah - i * 0.002], 1), delimiter=',', header='discharged_Ah,voltage_V', comments='')
        try:
            run_tool(update_pack, '_test', '--low', f'{d}/low.csv', '--low-current', 5, '--high', f'{d}/high.csv', '--high-current', 100,
                     '--series', 100, '--parallel', 2, '--max-current', 200, '--min-voltage', 3)
            c = car('files.cell=data/packs/_test/pack.yaml')
        finally:
            shutil.rmtree(ROOT / 'data/packs/_test', ignore_errors=True)
    assert np.allclose(c.p['cell_resistance'], 0.002, atol=1e-5)
    close(np.interp(0.5, c.p['cell_soc'], c.p['cell_ocv']), 3.75, 1e-3)


def test_track_tool():
    import update_track
    a = np.linspace(0, 2 * np.pi, 200)
    path = ROOT / 'data/tracks/_test.csv'
    with tempfile.TemporaryDirectory() as d:
        np.savetxt(f'{d}/circle.csv', np.stack([20 * np.cos(a), 20 * np.sin(a)], 1), delimiter=',', header='x,y', comments='')
        try:
            run_tool(update_track, '_test', f'{d}/circle.csv')
            c = car('files.track=data/tracks/_test.csv')
        finally:
            path.unlink(missing_ok=True)
    close(np.median(c.track['curvature']), 1 / 20, 5e-4)


if __name__ == '__main__':
    failed = 0
    for name, f in list(globals().items()):
        if name.startswith('test_'):
            try:
                f(); print(f'ok      {name}')
            except Exception as e:                                  # keep going and list every failure
                failed += 1; print(f'FAILED  {name}: {type(e).__name__}: {e}')
    sys.exit(bool(failed))
