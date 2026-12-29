"""The powertrain formulas of engine/powertrain.h again in Python, for the speed plan and the reports."""
import numpy as np


def efficiency(car, rpm, torque):
    """motor efficiency from the map, straight lines between its points, held at the edges"""
    p = car.p
    R, T, E = p['eff_rpm'], p['eff_torque'], p['eff_map']
    rpm, torque = np.clip(rpm, R[0], R[-1]), np.clip(np.abs(torque), T[0], T[-1])
    i = np.clip(np.searchsorted(R, rpm, 'right') - 1, 0, len(R) - 2)
    j = np.clip(np.searchsorted(T, torque, 'right') - 1, 0, len(T) - 2)
    f, g = (rpm - R[i]) / (R[i + 1] - R[i]), (torque - T[j]) / (T[j + 1] - T[j])
    return (1 - f) * ((1 - g) * E[i, j] + g * E[i, j + 1]) + f * ((1 - g) * E[i + 1, j] + g * E[i + 1, j + 1])


def wheel_torque_limit(car, wheel_speed):
    p = car.p
    rpm = np.abs(wheel_speed) * p['gear_ratio'] * 60 / (2 * np.pi)
    T = np.interp(rpm, p['motor_rpm'], p['motor_torque']) * p['gear_ratio'] * p['gear_efficiency']
    return np.where(rpm >= p['motor_rpm'][-1], 0, T)


def motor_dc_power(car, wheel_torque, wheel_speed):
    """power one motor takes from the pack. Driving only"""
    p, w = car.p, np.abs(wheel_speed)
    if not p['use_efficiency_map']:
        return wheel_torque * w / p['constant_efficiency']
    shaft = wheel_torque / (p['gear_ratio'] * p['gear_efficiency'])
    speed = w * p['gear_ratio']
    return shaft * speed / (efficiency(car, speed * 60 / (2 * np.pi), shaft) * p['inverter_efficiency'])


def power_available(car, soc=None):
    """what the pack can give at this state of charge, at most the rules limit"""
    p = car.p
    if not p['use_pack']:
        return p['power_limit']
    soc = p['initial_soc'] if soc is None else soc
    U = p['cells_series'] * np.interp(soc, p['cell_soc'], p['cell_ocv'])
    R = p['cells_series'] / p['cells_parallel'] * np.interp(soc, p['cell_soc'], p['cell_resistance']) + p['pack_extra_resistance']
    I = min(p['cell_current_max'] * p['cells_parallel'], (U - p['cell_voltage_min'] * p['cells_series']) / R, U / (2 * R))
    return min(p['power_limit'], I * (U - I * R))


def drive_force_limit(car, v):
    """most drive force of four equal motors at each speed: motor torque first, then battery power"""
    w = np.maximum(np.asarray(v, float), 1) / car.p['wheel_radius']
    top = wheel_torque_limit(car, w)
    share = power_available(car) / 4
    low, high = np.zeros_like(top), top.copy()
    for _ in range(40):
        mid = (low + high) / 2
        ok = motor_dc_power(car, mid, w) <= share
        low, high = np.where(ok, mid, low), np.where(ok, high, mid)
    T = np.where(motor_dc_power(car, top, w) <= share, top, low)
    return 4 * T / car.p['wheel_radius']
