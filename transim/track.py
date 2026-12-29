"""Road bumps, and the speed plan the driver follows."""
import numpy as np

from .powertrain import drive_force_limit


def road(level, seed, length=1300.0, step=0.05):
    """Two bump profiles (left, right wheel track) with the ISO 8608 spectrum: roughness falls with the square of
    spatial frequency. `level` is the spectrum at 0.1 cycles per meter in m^3 (class A about 16e-6)."""
    n = int(length / step)
    rng = np.random.default_rng(int(seed))
    f = np.fft.rfftfreq(n, step); f[0] = 1
    S = level * (f / 0.1) ** -2
    S[(f < 0.02) | (f > 4)] = 0

    def one():
        phase = rng.uniform(0, 2 * np.pi, len(f))
        return np.fft.irfft(np.sqrt(S / (2 * n * step)) * np.exp(1j * phase) * n, n)
    a, b = one(), one()
    same = 0.6                                                      # the two wheel tracks are partly alike
    smooth = lambda h: np.convolve(h, np.ones(3) / 3, 'same')       # the contact patch averages about 0.15 m
    return smooth(a), smooth(same * a + np.sqrt(1 - same**2) * b)


def road_bytes(car):
    left, right = road(car.x['road.spectrum_level'], car.x['road.seed'])
    return np.concatenate([[len(left), 0.05], left, right]).tobytes()


def side_friction(car, load):
    load = np.clip(load, 0, 4000)
    return car.p['grip_scale'] * (car.p['tire_mu'][0] + car.p['tire_mu'][1] * load)


def speed_plan(car):
    """Fastest speed at every track point for a car that is a point with four wheel loads:
    corner speed first, then a pass forward for acceleration and a pass backward for braking.
    driver.grip_used says how much of the tire's grip the plan may ask for."""
    p, t = car.p, car.track
    k, step = np.abs(t['curvature']), t['s'][1] - t['s'][0]
    m, g, wheelbase = p['mass'], p['gravity'], car.wheelbase
    front, h = car.x['mass.front_share'], car.x['mass.cg_height']
    aero_front = car.x['aero.front_share']
    q = 0.5 * p['air_density']
    use, along = car.x['driver.grip_used'], car.x['driver.drive_brake_share']
    track_width, front_roll = sum(p['half_track']), 0.53            # share of load transfer the front takes

    def grip(v, ay, ax):
        """total force the four tires can make, over the mass"""
        down, total = q * v * v * p['ClA'], 0
        for sign, weight, aero, roll in ((-1, front, aero_front, front_roll), (1, 1 - front, 1 - aero_front, 1 - front_roll)):
            axle = m * g * weight + down * aero + sign * m * ax * h / wheelbase
            shift = m * ay * h / track_width * roll
            for load in (np.maximum(axle / 2 - shift, 0), np.maximum(axle / 2 + shift, 0)):
                total = total + side_friction(car, load) * load
        return total * use / m

    # corners: highest speed where the grip still covers v^2 k, by halving
    low, high = np.full(len(k), 1.0), np.full(len(k), 32.0)
    for _ in range(30):
        v = (low + high) / 2
        ok = grip(v, v * v * k, 0) >= v * v * k
        low, high = np.where(ok, v, low), np.where(ok, high, v)
    corner = low

    speeds = np.linspace(0, 45, 1801)
    limit = drive_force_limit(car, speeds) / m

    def along_grip(v, k, ax, driving):
        ay = v * v * k
        G = grip(v, ay, ax)
        a = G * along * np.sqrt(max(0, 1 - min(1, ay / G) ** 2))    # friction circle: what side force leaves over
        drag = q * v * v * p['CdA'] / m
        return min(a, np.interp(v, speeds, limit)) - drag if driving else 0.93 * a + drag

    n = len(k)
    forward, a = corner.copy(), 0
    forward[0] = min(forward[0], 10)
    for i in range(1, n):
        a = along_grip(forward[i - 1], k[i - 1], a / 2, True)
        forward[i] = min(corner[i], np.sqrt(max(1, forward[i - 1] ** 2 + 2 * a * step)))
    backward, a = corner.copy(), 0
    for i in range(n - 2, -1, -1):
        a = along_grip(backward[i + 1], k[i + 1], -a / 2, False)
        backward[i] = min(corner[i], np.sqrt(backward[i + 1] ** 2 + 2 * a * step))
    v = np.minimum(forward, backward)
    accel = np.gradient(v**2 / 2, step)
    accel = np.convolve(np.pad(accel, 5, 'edge'), np.ones(11) / 11, 'valid')
    return v, accel


def track_bytes(car, v, accel):
    t = car.track
    columns = [t['s'], t['curvature'], t['x'], t['y'], v, accel, t['heading']]
    return np.concatenate([[len(v), t['s'][1] - t['s'][0]], *columns]).tobytes()
