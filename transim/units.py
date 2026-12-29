"""Numbers with units. Every quantity in the YAML files is written like "175 lb/in" and turned into SI here."""
import math

IN, LBF, LBM = 0.0254, 4.4482216152605, 0.45359237
UNITS = {
    'mass': {'kg': 1, 'lb': LBM},
    'length': {'m': 1, 'mm': 1e-3, 'cm': 1e-2, 'in': IN},
    'force': {'N': 1, 'lbf': LBF},
    'stiffness': {'N/m': 1, 'N/mm': 1e3, 'lb/in': LBF / IN},
    'damping': {'N*s/m': 1, 'N*s/mm': 1e3, 'lb*s/in': LBF / IN},
    'torsion': {'Nm/rad': 1, 'Nm/deg': 180 / math.pi},
    'angle': {'rad': 1, 'deg': math.pi / 180},
    'speed': {'m/s': 1, 'km/h': 1 / 3.6, 'mph': 0.44704},
    'inertia': {'kg*m^2': 1, 'kg*mm^2': 1e-6},
    'area': {'m^2': 1},
    'power': {'W': 1, 'kW': 1e3},
    'torque': {'Nm': 1},
    'time': {'s': 1, 'ms': 1e-3},
    'charge': {'Ah': 1},
    'current': {'A': 1},
    'voltage': {'V': 1},
    'resistance': {'ohm': 1, 'mohm': 1e-3},
    'stress': {'Pa': 1, 'MPa': 1e6, 'GPa': 1e9},
    'density': {'kg/m^3': 1},
    'acceleration': {'m/s^2': 1},
    'length per angle': {'m/rad': 1, 'mm/deg': 1e-3 * 180 / math.pi, 'mm/rad': 1e-3},
    'yaw gain': {'Nm*s/rad': 1},
    'number': {'': 1, '%': 1e-2},
}


def parse(value, kind, where=''):
    """"175 lb/in", "stiffness" -> 30647.2. A bare number is accepted only where no unit is needed (or for 0)."""
    text = str(value).strip()
    parts = text.split(None, 1)
    try:
        number = float(parts[0])
    except (ValueError, IndexError):
        raise ValueError(f'{where}: "{text}" is not a number with a unit') from None
    unit = parts[1].strip() if len(parts) > 1 else ''
    table = UNITS[kind]
    if unit not in table:
        if unit == '' and number == 0:
            return 0.0
        options = ', '.join(u or '(no unit)' for u in table)
        raise ValueError(f'{where}: "{text}" needs a {kind} unit, one of: {options}')
    return number * table[unit]
