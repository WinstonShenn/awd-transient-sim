"""What the car does: a lap, or one of the standard events. Each function returns a Result (see engine.py) with
result.car set to the car that was driven.

    from transim.config import Car
    from transim import scenarios
    run = scenarios.lap(Car())
    run['Fz'][:, 0]              # load on the front left tire at every millisecond
"""
import numpy as np

from . import engine, track

FOLLOW_TRACK, DROP, SPIN, CIRCLE, STRAIGHT = range(5)               # the "mode" values of engine/sim.c
IDLE_TRACK = np.concatenate([[2, 0.1], np.zeros(14)]).tobytes()     # for events that do not follow a track

# worst case assumptions for sizing parts: test belt grip, best case downforce, no losses, the rules power limit
WORST = dict(grip_scale=1.0, use_pack=0, use_efficiency_map=0, constant_efficiency=1.0, power_limit=80e3)


def worst_case(car):
    best = max(car.p['aero_pitch_cl']) if car.p['aero_map_on'] else 1.0
    return car.change(**WORST, aero_map_on=0, ClA=car.p['ClA'] * best)


def _run(car, track_data=IDLE_TRACK):
    out = engine.run(car.p, car._kin_bytes, track_data, track.road_bytes(car))
    out.car = car
    return out


def lap(car):
    """one lap of the track in files.track"""
    v, accel = track.speed_plan(car)
    car = car.change(mode=FOLLOW_TRACK, t_end=400.0, v_start=v[0])
    out = _run(car, track.track_bytes(car, v, accel))
    out.plan = v
    return out


def brake(car, speed=31.0, steer=0.0, steer_at=0.8):
    """full brakes from 0.5 s until the car stops. steer: also one steering sweep, -1 to 1 of full lock"""
    return _run(car.change(mode=STRAIGHT, pedal=-1, v_start=speed, t_end=8.0, steer_sweep=steer, steer_sweep_start=steer_at))


def launch(car, to_speed=33.0, steer=0.0, steer_at=0.7):
    """full throttle from standstill"""
    return _run(car.change(mode=STRAIGHT, pedal=1, v_start=0.3, v_stop=to_speed, t_end=10.0, steer_sweep=steer, steer_sweep_start=steer_at))


def corner(car, speed=13.0, radius=9.125, seconds=6.0, crossover=False):
    """hold a circle at one speed. crossover: change direction after 3 s, like the middle of a skidpad"""
    sweep = dict(steer_sweep=1, steer_sweep_start=3.0, steer_sweep_time=0.5) if crossover else {}
    return _run(car.change(mode=CIRCLE, v_start=speed, radius=radius, t_end=seconds, **sweep))


def spin(car, speed=19.0, radius=30.0):
    """a corner, then a steering snap with locked wheels until the car stops"""
    return _run(car.change(mode=SPIN, v_start=speed, radius=radius, snap_time=2.0, t_end=9.0))


def drop(car, height=0.10, pitch=0.0):
    """let go with the tires `height` above the ground. pitch < 0 lands the rear first"""
    return _run(car.change(mode=DROP, v_start=0, drop_height=height + abs(pitch) * car.p['x_axle'][0], pitch_start=pitch, t_end=1.2,
                           road_scale=0))


def bump(car, height=0.0254, length=0.4, speed=15.0, side='both', braking=False):
    """a square curb (height > 0) or pothole (height < 0), hit at constant speed or on the brakes"""
    at = speed * (0.75 if braking else 0.3) + (0 if braking else 0.5)
    t_end = 2.0 if braking else (at + car.wheelbase + length + 0.6) / speed + 0.35
    return _run(car.change(mode=STRAIGHT, pedal=-1 if braking else 0, v_start=speed, obstacle_height=height, obstacle_length=length,
                           obstacle_at=at, obstacle_side={'both': 0, 'right': 1, 'left': 2}[side], t_end=t_end, road_scale=0))


def before_spinning(run):
    """slice of a worst case run up to where the car slides past 45 degrees. After that it is a spin, a case of its own"""
    bad = ((run['vx'] < 1) | (abs(run['vy']) > run['vx'])) & (run['t'] > 0.6)
    return slice(0, max(int(bad.argmax()), 300) if bad.any() else None)
