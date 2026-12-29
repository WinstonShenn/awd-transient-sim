"""Compiles and runs the C program in transim/engine, and reads its output."""
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np

from . import ROOT

SOURCE = Path(__file__).parent / 'engine'
FLAGS = ['-std=c99', '-O3', '-march=native', '-ffast-math', '-fno-finite-math-only']


def compiler():
    return os.environ.get('CC', 'gcc')


def build():
    """compile if a source file is newer than the program"""
    program = ROOT / 'build' / ('sim.exe' if os.name == 'nt' else 'sim')
    sources = [*SOURCE.glob('*.c'), *SOURCE.glob('*.h')]
    if program.exists() and program.stat().st_mtime > max(f.stat().st_mtime for f in sources):
        return program
    program.parent.mkdir(exist_ok=True)
    temporary = program.with_name(f'{program.name}.{os.getpid()}')      # safe when several runs start at once
    try:
        r = subprocess.run([compiler(), *FLAGS, '-o', temporary, SOURCE / 'sim.c', '-lm'], capture_output=True, text=True)
    except FileNotFoundError:
        raise SystemExit(f'No C compiler: "{compiler()}" was not found. See "Install" in README.md.') from None
    if r.returncode:
        raise SystemExit('The C program did not compile:\n' + r.stderr)
    temporary.replace(program)
    return program


class Result(dict):
    """columns by name. Body columns are (n,), wheel columns are (n, 4) in the order FL FR RL RR.
    .time, .distance, .left_track, .worst_path_error and .car hold the run itself"""


def run(params, kinematics, track, road):
    """params: {name: number or list}, everything engine/params.h lists. The other three are bytes ready for the program"""
    program = build()
    with tempfile.TemporaryDirectory(prefix='transim_') as d:
        d = Path(d)
        lines = []
        for name, value in params.items():
            v = np.atleast_1d(np.asarray(value, float)).ravel()
            lines.append(f'{name} {len(v)} ' + ' '.join(repr(float(x)) for x in v))
        (d / 'params.txt').write_text('\n'.join(lines) + '\n')
        for name, data in (('kinematics', kinematics), ('track', track), ('road', road)):
            (d / f'{name}.bin').write_bytes(data)
        r = subprocess.run([program, *(d / f for f in ('params.txt', 'kinematics.bin', 'track.bin', 'road.bin', 'out.bin'))],
                           capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError('The simulation stopped: ' + r.stderr.strip())
        raw = (d / 'out.bin').read_bytes()
    head, data = raw.split(b'\n', 1)
    body, wheel = (part.split() for part in head.decode().split('|'))
    a = np.frombuffer(data, 'f4').reshape(-1, len(body) + 4 * len(wheel)).astype(float)
    out = Result({n: a[:, i] for i, n in enumerate(body)})
    out.update({n: a[:, len(body) + 4 * j:len(body) + 4 * j + 4] for j, n in enumerate(wheel)})
    time, distance, left, worst = r.stdout.split()
    out.time, out.distance, out.left_track, out.worst_path_error = float(time), float(distance), left == '1', float(worst)
    return out
