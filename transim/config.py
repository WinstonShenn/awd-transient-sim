"""Reads AWD_Car.yaml and every data file it names, checks them, and turns them into the engine's inputs."""
import copy
import csv
from pathlib import Path

import numpy as np
import yaml

from . import ROOT, kinematics
from .units import parse

AXLES = ('front', 'rear')

# YAML path -> (engine name, kind of unit). "front/rear" entries become two numbers.
ONE = {
    'mass.total': ('mass', 'mass'),
    'mass.roll_inertia': ('Ixx', 'inertia'),
    'mass.pitch_inertia': ('Iyy', 'inertia'),
    'mass.yaw_inertia': ('Izz', 'inertia'),
    'aero.downforce_area': ('ClA', 'area'),
    'aero.drag_area': ('CdA', 'area'),
    'aero.use_map': ('aero_map_on', 'switch'),
    'tire.radius': ('wheel_radius', 'length'),
    'tire.track_grip': ('grip_scale', 'number'),
    'tire.vertical_stiffness': ('tire_stiffness', 'stiffness'),
    'tire.vertical_damping': ('tire_damping', 'damping'),
    'tire.squash_to_rim': ('rim_gap', 'length'),
    'tire.rim_stiffness': ('rim_stiffness', 'stiffness'),
    'tire.rolling_resistance': ('rolling_resistance', 'number'),
    'tire.relaxation_scale': ('relax_scale', 'number'),
    'tire.windup_damping': ('carcass_damping', 'time'),
    'steering.rack_per_wheel_angle': ('rack_per_steer', 'length per angle'),
    'steering.rack_travel': ('rack_travel', 'length'),
    'steering.rack_speed': ('rack_speed', 'speed'),
    'brakes.front_share': ('brake_bias_front', 'number'),
    'powertrain.gear_ratio': ('gear_ratio', 'number'),
    'powertrain.gear_efficiency': ('gear_efficiency', 'number'),
    'powertrain.inverter_efficiency': ('inverter_efficiency', 'number'),
    'powertrain.constant_efficiency': ('constant_efficiency', 'number'),
    'powertrain.power_limit': ('power_limit', 'power'),
    'powertrain.torque_lag': ('torque_lag', 'time'),
    'powertrain.grip_share': ('grip_share', 'number'),
    'powertrain.slip_limit_start': ('slip_start', 'number'),
    'powertrain.slip_limit_band': ('slip_band', 'number'),
    'powertrain.torque_vectoring_gain': ('yaw_gain', 'yaw gain'),
    'powertrain.torque_vectoring_max': ('yaw_moment_max', 'torque'),
    'battery.start_charge': ('initial_soc', 'number'),
    'driver.look_ahead': ('look_base', 'length'),
    'driver.look_ahead_time': ('look_time', 'time'),
    'driver.path_gain': ('path_gain', 'number'),
    'driver.curve_preview': ('curv_preview_m', 'length'),
    'driver.curve_preview_time': ('curv_preview_s', 'time'),
    'driver.yaw_rate_gain': ('yaw_rate_gain', 'number'),
    'driver.speed_gain': ('speed_gain', 'number'),
    'driver.slide_start': ('slide_start', 'angle'),
    'driver.slide_band': ('slide_band', 'angle'),
    'road.roughness': ('road_scale', 'number'),
    'simulation.time_step': ('dt', 'time'),
    'simulation.gravity': ('gravity', 'acceleration'),
    'simulation.air_density': ('air_density', 'density'),
}
PER_AXLE = {
    'mass.unsprung_per_wheel': ('unsprung_mass', 'mass'),
    'suspension.{}.spring_rate': ('spring_rate', 'stiffness'),
    'suspension.{}.damper_extended_length': ('damper_free_length', 'length'),
    'suspension.{}.bump_rubber.touch_length': ('bump_touch_length', 'length'),
    'suspension.{}.bump_rubber.stiffness': ('rubber_stiffness', 'stiffness'),
    'suspension.{}.bump_rubber.damping': ('rubber_damping', 'damping'),
    'suspension.{}.bump_rubber.travel': ('rubber_travel', 'length'),
    'suspension.{}.hard_stop.stiffness': ('stop_stiffness', 'stiffness'),
    'suspension.{}.hard_stop.damping': ('stop_damping', 'damping'),
    'suspension.{}.damper.bump_low_speed': ('bump_low', 'damping'),
    'suspension.{}.damper.bump_high_speed': ('bump_high', 'damping'),
    'suspension.{}.damper.rebound_low_speed': ('rebound_low', 'damping'),
    'suspension.{}.damper.rebound_high_speed': ('rebound_high', 'damping'),
    'suspension.{}.damper.knee_speed': ('damper_knee', 'speed'),
    'suspension.{}.damper.friction': ('damper_friction', 'force'),
    'suspension.{}.anti_roll_bar': ('arb_rate', 'torsion'),
}
# used by the Python side only
OTHER = {
    'mass.front_share': 'number', 'mass.cg_height': 'length', 'aero.front_share': 'number',
    'tire.wheel_spin_inertia': 'inertia', 'driver.grip_used': 'number', 'driver.drive_brake_share': 'number',
    'road.seed': 'number', 'road.spectrum_level': 'number',
}
LINKS = {
    'links.yield_strength': 'stress', 'links.modulus': 'stress', 'links.fitting_length': 'length',
    **{f'links.{t}.{d}': 'length' for t in ('upper_arm', 'lower_arm', 'tie_rod', 'pushrod') for d in ('outer', 'wall')},
}
ALIGNMENT = ('suspension.{}.camber', 'suspension.{}.toe')
FILES = ('kinematics', 'tire', 'motor', 'cell', 'aero_map', 'track')
CHOICES = {'powertrain.efficiency': ('map', 'constant'), 'battery.model': ('on', 'off')}

# engine inputs that belong to a scenario, not to the car. transim/scenarios.py changes them
SCENARIO = dict(mode=0, t_end=200., v_start=8., v_stop=1e3, radius=9., pedal=0., drop_height=0., pitch_start=0.,
                roll_start=0., snap_time=2., steer_sweep=0., steer_sweep_start=0.8, steer_sweep_time=1.,
                obstacle_height=0., obstacle_length=0.4, obstacle_at=20., obstacle_side=0)


def flatten(d, before=''):
    out = {}
    for k, v in d.items():
        out.update(flatten(v, f'{before}{k}.') if isinstance(v, dict) else {before + k: v})
    return out


def read_csv(path):
    """{column: numbers} of a CSV with one header line. Lines that start with # are notes"""
    rows = list(csv.reader(line for line in open(path) if line.strip() and not line.startswith('#')))
    a = np.array(rows[1:], float)
    return {name.strip(): a[:, i] for i, name in enumerate(rows[0])}


class Car:
    """car.p: the engine's inputs in SI. car.kin, car.track, car.tire, car.motor, car.cell: what the files hold.
    car.change(name=value, ...) gives a copy with other engine inputs, for scenarios and sweeps."""

    def __init__(self, path=ROOT / 'AWD_Car.yaml', overrides=()):
        self.path = Path(path)
        self.yaml = yaml.safe_load(open(path))
        for text in overrides:
            self._override(text)
        self._load()

    def _override(self, text):
        """--set suspension.front.spring_rate="200 lb/in" """
        key, _, value = text.partition('=')
        node = self.yaml
        *path, last = key.strip().split('.')
        try:
            for k in path:
                node = node[k]
            old = node[last]
        except (KeyError, TypeError):
            raise ValueError(f'--set: there is no "{key}" in {self.path.name}') from None
        node[last] = yaml.safe_load(value) if not isinstance(old, str) else value.strip()

    def file(self, name):
        p = Path(self.yaml['files'][name])
        return p if p.is_absolute() else self.path.parent / p

    def _load(self):
        flat = flatten(self.yaml)
        used = {'name', *(f'files.{f}' for f in FILES)}

        def get(key, kind):
            if key not in flat:
                raise ValueError(f'{self.path.name}: "{key}" is missing')
            used.add(key)
            if kind == 'switch':
                if not isinstance(flat[key], bool):
                    raise ValueError(f'{self.path.name}: {key} must be yes or no')
                return float(flat[key])
            return parse(flat[key], kind, f'{self.path.name}: {key}')
        p = {name: get(key, kind) for key, (name, kind) in ONE.items()}
        for key, (name, kind) in PER_AXLE.items():
            keys = [key.format(a) for a in AXLES] if '{}' in key else [f'{key}.{a}' for a in AXLES]
            p[name] = [get(k, kind) for k in keys]
        x = {key: get(key, kind) for key, kind in OTHER.items()}
        links = {key[6:]: get(key, kind) for key, kind in LINKS.items()}
        self.links = {k: v for k, v in links.items() if '.' not in k}
        for t in ('upper_arm', 'lower_arm', 'tie_rod', 'pushrod'):
            self.links[t] = (links[f'{t}.outer'], links[f'{t}.wall'])
        choice = {}
        for key, options in CHOICES.items():
            value = {True: 'on', False: 'off'}.get(flat.get(key), flat.get(key))
            if value not in options:
                raise ValueError(f'{self.path.name}: {key} must be one of {", ".join(options)}')
            choice[key] = value; used.add(key)
        align = {key.format(a): get(key.format(a), 'angle') for key in ALIGNMENT for a in AXLES}
        unknown = set(flat) - used
        if unknown:
            raise ValueError(f'{self.path.name}: nothing reads {", ".join(sorted(unknown))}. Check the spelling')

        # ---- kinematics table: must belong to the hardpoints
        self.kin = kinematics.read_table(self.file('kinematics'))
        info = self.kin['info']
        self.hardpoint_file = self.path.parent / info['hardpoints']
        self.points = kinematics.read_hardpoints(self.hardpoint_file)
        if kinematics.fingerprint(self.hardpoint_file) != info['fingerprint']:
            raise SystemExit(f'{info["hardpoints"]} changed after the kinematics table was made. Run:\n'
                             f'  python tools/update_kinematics.py {info["hardpoints"]}')
        wc = {a: self.points[a]['wheel_center'] for a in AXLES}
        wheelbase = wc['front'][0] - wc['rear'][0]
        x_front = wheelbase * (1 - x['mass.front_share'])
        p['x_axle'] = [x_front, x_front - wheelbase]
        p['half_track'] = [-wc[a][1] for a in AXLES]
        p['x_cp'] = x_front - wheelbase * (1 - x['aero.front_share'])
        static = {a: self.at_rest(a) for a in AXLES}
        p['static_camber'] = [align[f'suspension.{a}.camber'] - static[a]['camber'] for a in AXLES]
        p['static_toe'] = [align[f'suspension.{a}.toe'] - static[a]['toe'] for a in AXLES]

        # ---- masses
        unsprung = 2 * sum(p['unsprung_mass'])
        p['sprung_mass'] = p['mass'] - unsprung
        if p['sprung_mass'] <= 0:
            raise ValueError('mass.total is less than the four unsprung masses')
        p['sprung_cg_height'] = (p['mass'] * x['mass.cg_height'] - unsprung * p['wheel_radius']) / p['sprung_mass']

        # the wheels are not where the body's weight is, so the body's own center of gravity is a little off the car's
        p['sprung_cg_x'] = -2 * sum(m * x_ for m, x_ in zip(p['unsprung_mass'], p['x_axle'])) / p['sprung_mass']

        # ---- tire
        self.tire = t = yaml.safe_load(open(self.file('tire')))
        for block in ('side_force', 'aligning_moment', 'friction'):
            t[block] = {k: float(v) for k, v in t[block].items()}   # YAML takes 1e-5 without a point for text
        side, align_, drive, lag = t['side_force'], t['aligning_moment'], t['drive_brake'], t['relaxation']
        p['tire_fy'] = [side[k] for k in 'PCY1 PDY1 PDY2 PDY3 PEY1 PEY2 PEY4 PKY1 PKY2 PKY3 PHY3 PVY3 PVY4'.split()] + [t['nominal_load']]
        p['tire_mz'] = [align_[k] for k in 'QBZ1 QBZ2 QCZ1 QDZ1 QDZ2 QDZ3 QEZ1 QHZ3 QDR2 QDR3 QBR'.split()]
        p['tire_fx'] = [drive[k] for k in 'KX0 KX1 C E DE DCX DCY'.split()]
        p['tire_fx_load'], p['tire_fx_ratio'] = drive['load'], drive['peak_ratio']
        p['tire_mu'] = [t['friction']['at_zero_load'], t['friction']['per_newton']]
        p['relax_load'], p['relax_length'], p['relax_long'] = lag['load'], lag['side_length'], lag['drive_length']

        # ---- motor
        self.motor = m = yaml.safe_load(open(self.file('motor')))
        folder = self.file('motor').parent
        curve = read_csv(folder / m['torque_curve'])
        p['motor_rpm'], p['motor_torque'] = curve['rpm'], curve['torque_Nm']
        rows = [r for r in csv.reader(line for line in open(folder / m['efficiency_map']) if not line.startswith('#')) if r]
        p['eff_torque'] = np.array(rows[0][1:], float)
        grid = np.array(rows[1:], float)
        p['eff_rpm'], p['eff_map'] = grid[:, 0], grid[:, 1:] / 100
        if not (np.all(p['eff_map'] > 0) and np.all(p['eff_map'] <= 1)):
            raise ValueError(f'{m["efficiency_map"]}: efficiencies must be between 0 and 100 percent')
        p['use_efficiency_map'] = float(choice['powertrain.efficiency'] == 'map')
        rotor = parse(m['rotor_inertia'], 'inertia', 'rotor_inertia')
        # seen from the wheel the rotor counts by the gear ratio squared. Its spin momentum felt by the upright only by the ratio
        p['wheel_inertia'] = x['tire.wheel_spin_inertia'] + rotor * p['gear_ratio']**2
        p['upright_spin_inertia'] = x['tire.wheel_spin_inertia'] + rotor * p['gear_ratio']

        # ---- battery
        self.cell = c = yaml.safe_load(open(self.file('cell')))
        curve = read_csv(self.file('cell').parent / c['curve'])
        p['cell_soc'], p['cell_ocv'], p['cell_resistance'] = curve['soc'], curve['ocv_V'], curve['resistance_mohm'] / 1e3
        p.update(use_pack=float(choice['battery.model'] == 'on'), cells_series=c['series'], cells_parallel=c['parallel'],
                 cell_capacity_ah=parse(c['capacity'], 'charge', 'capacity'), cell_current_max=parse(c['max_current'], 'current', 'max_current'),
                 cell_voltage_min=parse(c['min_voltage'], 'voltage', 'min_voltage'),
                 pack_extra_resistance=parse(c['wiring_resistance'], 'resistance', 'wiring_resistance'))

        # ---- aero map, factors against the values in AWD_Car.yaml
        a = yaml.safe_load(open(self.file('aero_map')))
        p['aero_pitch'], p['aero_pitch_cl'], p['aero_pitch_cd'] = a['pitch']['nose_up_deg'], a['pitch']['downforce'], a['pitch']['drag']
        share = np.array(a['pitch']['front_share'], float)
        p['aero_pitch_cop'] = share - np.interp(0, p['aero_pitch'], share)
        p['aero_roll'], p['aero_roll_cl'], p['aero_roll_cd'] = a['roll']['deg'], a['roll']['downforce'], a['roll']['drag']

        self.track = read_csv(self.file('track'))
        self.p, self.x = {**p, **SCENARIO}, x
        self._kin_bytes = kinematics.pack_for_engine(self.kin)

    def at_rest(self, axle):
        """static camber and toe already in the kinematics table"""
        t = self.kin[axle]
        i, j = np.argmin(abs(t['travel'])), np.argmin(abs(t['rack']))
        return {n: t['values'][i, j, kinematics.COLUMNS.index(n)] for n in ('camber', 'toe')}

    def change(self, **values):
        """a copy with other engine inputs, in SI"""
        unknown = set(values) - set(self.p)
        if unknown:
            raise ValueError(f'the engine has no input called {sorted(unknown)}')
        c = copy.copy(self)
        c.p = {**self.p, **values}
        return c

    @property
    def wheelbase(self):
        return self.p['x_axle'][0] - self.p['x_axle'][1]
