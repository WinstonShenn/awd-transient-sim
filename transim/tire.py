"""The tire formulas of engine/tire.h again in Python, on whole arrays. Used to fit tire files and to draw them.
Slip angle and lean in radians, force in the direction the slip pushes, load in N, on the test belt (grip scale 1)."""
import numpy as np


def side_force(c, a, g, N, N0):
    """c: the side_force block of a tire file. Returns force, peak, stiffness at zero slip"""
    df = (N - N0) / N0
    D = np.maximum((c['PDY1'] + c['PDY2'] * df) * (1 - c['PDY3'] * g**2), 0.5) * N
    K = c['PKY1'] * N0 * np.sin(2 * np.arctan(N / (c['PKY2'] * N0))) * (1 - c['PKY3'] * g**2)
    x = a + c['PHY3'] * g
    E = np.minimum((c['PEY1'] + c['PEY2'] * df) * (1 - c['PEY4'] * g * np.where(x < 0, -1, 1)), 1)
    Bx = K / (c['PCY1'] * D) * x
    return D * np.sin(c['PCY1'] * np.arctan(Bx - E * (Bx - np.arctan(Bx)))) + N * (c['PVY3'] + c['PVY4'] * df) * g, D, K


def drive_shape(d, u):
    """drive or brake force over its peak against slip times stiffness over peak"""
    E, b = np.minimum(d['E'] + d['DE'] * np.where(u < 0, -1, 1), 1), u / d['C']
    return np.sin(d['C'] * np.arctan(b - E * (b - np.arctan(b))))


def aligning(m, s, g, N, N0, F, radius, top_load):
    """moment that tries to turn the wheel back: trail times side force, plus a part from lean. The load trends stop
    at top_load, the highest load in the tire file"""
    df = (np.minimum(N, top_load) - N0) / N0
    a = s + m['QHZ3'] * g
    B = m['QBZ1'] * (1 + m['QBZ2'] * df) * a
    trail = N / N0 * radius * (m['QDZ1'] + m['QDZ2'] * df) * (1 + m['QDZ3'] * g**2) * np.cos(
        m['QCZ1'] * np.arctan(B - m['QEZ1'] * (B - np.arctan(B))))
    return -trail * F + N * radius * (m['QDR2'] + m['QDR3'] * df) * g * np.cos(np.arctan(m['QBR'] * a))


def peak_friction(c, N, N0, leans=(0,)):
    a = np.radians(np.linspace(0, 14, 281))
    return max(side_force(c, a, np.radians(g), N, N0)[0].max() for g in leans) / N


def combined(tire, k, a, g, N, radius):
    """slip ratio k and slip angle a at once -> drive force, side force, aligning moment"""
    c, m, d, N0 = tire['side_force'], tire['aligning_moment'], tire['drive_brake'], tire['nominal_load']
    s, a = np.where(np.asarray(a) < 0, -1, 1), np.abs(a)
    g = np.clip(s * g, -0.12, 0.12)
    _, Dy, Ky = side_force(c, a, g, N, N0)
    Dx = np.interp(N, d['load'], d['peak_ratio']) * Dy
    Kx = (d['KX0'] + d['KX1'] * np.minimum((N - N0) / N0, 1)) * N
    kb, ab = Kx * k / Dx, Ky * a / Dy
    rho = np.hypot(kb, ab) + 1e-9
    cx, cy, a_eq = np.abs(kb) / rho, ab / rho, rho * Dy / Ky
    mix = cx**2 * np.abs(drive_shape(d, np.where(kb < 0, -rho, rho))) + (1 - cx**2) * side_force(c, a_eq, g, N, N0)[0] / Dy
    Fy = Dy * mix * cy * (1 - d['DCY'] * cx)
    Mz = aligning(m, a_eq, g, N, N0, Fy, radius, d['load'][-1])
    return Dx * mix * kb / rho * (1 - d['DCX'] * cy * cx), s * Fy, s * Mz
