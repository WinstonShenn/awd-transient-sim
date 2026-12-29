"""Builds docs/transient_sim_textbook.pdf from content.py, the source code and AWD_Car.yaml.

    python docs/textbook/build.py

Needs pandoc and Chrome or Chromium on the PATH. The sim itself needs neither. The build stops if a piece of code that the
text points at is no longer in the source, so the book cannot fall behind the program."""
import re
import shutil
import subprocess
import sys
import tempfile
from multiprocessing import Pool
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path[:0] = [str(HERE), str(ROOT)]
import run as cli
from content import CONTENT
from figures import example
from transim import config, links, powertrain, scenarios, strength
from transim.units import parse

OUT = ROOT / 'docs' / 'transient_sim_textbook.pdf'


# ------------------------------------------------------------------------------------------------ numbers used in the text
def worst_rows(car):
    with Pool() as pool:
        events = pool.map(cli._worst_job, cli.worst_events(car).items(), chunksize=1)
    best = {}
    for name, factors, *_ in events:
        for axle, rows in factors.items():
            for part, how, sf, load in rows:
                if (axle, part, how) not in best or sf < best[axle, part, how][0]:
                    best[axle, part, how] = (sf, load, name)
    return len(events), sorted(((v, k) for k, v in best.items()), key=lambda r: r[0][0])


def namespace(car):
    p, x = car.p, car.x
    lap = scenarios.lap(car)
    forces, check, _ = links.link_loads(lap.car, lap)
    n, rows = worst_rows(car)
    table = '| Part | Fails by | Safety factor | Load | Event |\n|---|---|---|---|---|\n' + '\n'.join(
        f'| {a} {part} | {how} | {sf:.2f} | {abs(load):,.0f} N | {event} |' for (sf, load, event), (a, part, how) in rows[:12])
    speeds, torques = [500, 2000, 5000, 10000, 15000, 20000], [2, 5, 10, 15, 20, 25, 30]
    eff = lambda r, t: float(powertrain.efficiency(car, r, t))
    grid = '| rpm | ' + ' | '.join(f'{t} Nm' for t in torques) + ' |\n|---|' + '---|' * len(torques) + '\n' + '\n'.join(
        f'| {r:,} | ' + ' | '.join(f'{100 * eff(r, t):.1f}' if t <= np.interp(r, p['motor_rpm'], p['motor_torque']) + 0.5 else '' for t in torques) + ' |'
        for r in speeds)
    points = car.points['front']
    size, length = car.links['lower_arm'], np.linalg.norm(points['lower_front'] - points['lower_ball'])
    area, inertia, _ = strength.section(*size)
    U = p['cells_series'] * np.interp(1, p['cell_soc'], p['cell_ocv'])
    R = p['cells_series'] / p['cells_parallel'] * np.interp(1, p['cell_soc'], p['cell_resistance']) + p['pack_extra_resistance']

    def motion_ratio(axle):
        t = car.kin[axle]
        return t['values'][np.argmin(abs(t['travel'])), np.argmin(abs(t['rack'])), 1]
    return dict(car=car, p=p, x=x, t=car.tire['side_force'], pi=np.pi, interp=np.interp, eff=eff, MAP='\n' + grid + '\n', MR=motion_ratio,
                RPM=[0, 5000, 10000, 12000, 15000, 20000], TW=p['motor_torque'][0] * p['gear_ratio'] * p['gear_efficiency'],
                JM=parse(car.motor['rotor_inertia'], 'inertia', 'rotor'), U0=U, R0=R, V0=(U + np.sqrt(U * U - 4 * R * p['power_limit'])) / 2,
                CHECK=abs(forces[..., 5] - check).max(), PUSHMAX=abs(forces[..., 5]).max(), NWORST=n, WORST='\n' + table + '\n',
                BL=length, BS=length / np.sqrt(inertia / area), BP=strength.buckling_load(length, *size, car.links['modulus'], car.links['yield_strength']),
                BY=area * car.links['yield_strength'])


def inputs_table(car):
    flat = config.flatten(car.yaml)
    rows = []
    for key, value in flat.items():
        generic = re.sub(r'\.(front|rear)(?=\.|$)', '.{}', key, count=1)
        name = (config.ONE.get(key) or config.PER_AXLE.get(generic) or config.PER_AXLE.get(key.rsplit('.', 1)[0]) or (None,))[0]
        if isinstance(value, bool):
            value = ('on' if value else 'off') if key in config.CHOICES else ('yes' if value else 'no')
        rows.append((key, f'`{name}`' if name else 'used in Python', value))
    half = (len(rows) + 1) // 2
    side = lambda r: f'`{r[0]}` | {r[1]} | {r[2]}' if r else ' | | '
    return ('::: inputs\n\n| Path in AWD_Car.yaml | Input | Value | Path in AWD_Car.yaml | Input | Value |\n|---|---|---|---|---|---|\n'
            + '\n'.join(f'| {side(rows[i])} | {side(rows[i + half] if i + half < len(rows) else None)} |' for i in range(half)) + '\n\n:::\n')


# ------------------------------------------------------------------------------------------------ text to HTML
def excerpt(file, first, last):
    lines = (ROOT / file).read_text().split('\n')
    start = next((i for i, l in enumerate(lines) if first in l), None)
    end = None if start is None else next((i for i in range(start, len(lines)) if last in lines[i]), None)
    if end is None:
        raise SystemExit(f'{file}: "{first}" to "{last}" was not found. Update docs/textbook/content.py')
    part = lines[start:end + 1]
    margin = min(len(l) - len(l.lstrip()) for l in part if l.strip())
    # comments lined up far to the right would only wrap in a narrow column
    return start + 1, '\n'.join(re.sub(r'(?<=\S) {3,}(?=#|/\*)', '  ', l[margin:]) for l in part)


def fill(s, names):
    def one(m):
        expression, _, form = m[1].rpartition('|')
        return format(eval(expression, names), form)
    return re.sub(r'<<(.+?)>>', one, s, flags=re.S)


def markdown(car):
    names = namespace(car)
    worked, figure = example(car)
    special = {'@@WORKED@@': worked, '@@FIGURE@@': figure, '@@INPUTS@@': inputs_table(car)}
    out, toc, chapter, section = [], [], 0, 0
    for kind, *item in CONTENT:
        if kind == 'chapter':
            chapter, section = chapter + 1, 0
            out.append(f'\n\n<h1 id="c{chapter}"><small>Chapter {chapter}</small>{item[0]}</h1>\n\n::: intro\n{fill(item[1], names)}\n:::\n')
            toc.append((1, chapter, item[0], f'c{chapter}'))
            continue
        if kind == 'text':
            out.append('\n::: full\n' + special.get(item[0], fill(item[0], names)) + '\n:::\n')
            continue
        section += 1
        number, anchor = f'{chapter}.{section}', f's{chapter}-{section}'
        toc.append((2, number, item[0], anchor))
        head = f'<h2 id="{anchor}"><b>{number}</b>{item[0]}</h2>'
        if kind == 'section':
            out.append(f'\n\n{head}\n')
            continue
        _, body, file, first, last, notes = item
        line, code = excerpt(file, first, last)
        language = 'python' if file.endswith('.py') else 'c'
        notes = '\n'.join('1. ' + fill(n, names) for n in notes)
        out.append(f'\n\n:::: row\n::: left\n{head}\n\n{fill(body, names)}\n:::\n::: right\n<div class="fn">{file}<span>line {line}</span></div>\n\n'
                   f'```{language}\n{code}\n```\n\n::: note\n**Reading the code**\n\n{notes}\n:::\n:::\n::::\n')
    return '\n'.join(out), toc


def html(md, toc):
    pandoc = lambda *a, text: subprocess.run(['pandoc', *a], input=text, capture_output=True, text=True, check=True).stdout
    h = pandoc('-f', 'markdown-implicit_figures-smart', '-t', 'html5', '--mathml', '--highlight-style=tango', '--wrap=none', text=md)
    colors = '\n'.join(l for l in pandoc('-s', '--highlight-style=tango', '--metadata', 'title=x', text='~~~c\nint a;\n~~~').split('\n') if 'code span.' in l)
    h = re.sub(r'<colgroup>.*?</colgroup>', '', h, flags=re.S)
    h = re.sub(r'(<pre\b.*?</pre>)', lambda m: re.sub(r'\n(?=<span id)', '', m[0]), h, flags=re.S)
    # keep punctuation on the same line as the formula it belongs to
    h = re.sub(r'(\(?)(<math display="inline".*?</math>)([.,:;?)]*)',
               lambda m: f'<span class="nw">{m[0]}</span>' if m[1] or m[3] else m[0], h, flags=re.S)
    # some fonts draw combining dots too small
    dots = {'\u0307': '\u02d9', '\u0308': '\u00a8'}
    h = re.sub('<mo([^>]*)>([\u0307\u02d9\u0308\u00a8])</mo>', lambda m: f'<mo{m[1]} class="mdot">{dots.get(m[2], m[2])}</mo>', h)
    count = [0, 0]

    def equation(m):
        if m[1]:
            count[:] = [count[0] + 1, 0]
            return m[0]
        count[1] += 1
        return f'<span class="eq"><span class="em">{m[2]}</span><i>({count[0]}.{count[1]})</i></span>'
    h = re.sub(r'(<h1 )|(<math display="block".*?</math>)', equation, h, flags=re.S)
    contents = ''.join(f'<a class="t{level}" href="#{anchor}"><b>{n}</b>{title}</a>' for level, n, title, anchor in toc)
    css = (HERE / 'style.css').read_text()
    return (f'<!DOCTYPE html><html lang="en"><meta charset="utf-8"><title>AWD transient sim: equations and code, side by side</title>'
            f'<style>{colors}{css}</style><body><div class="cover"><h3>AWD transient sim<br>Equations and code, side by side</h3>'
            '<p>From the track, through the tire, the motors and the 6×6 matrix, to the safety factor of each tube. '
            'Every formula sits next to the lines that compute it.</p>'
            '<p class="d">Built from the source code of this repository.<br>All tire numbers in this book are made up. It contains no tire test data.</p></div>'
            f'<div class="toc"><h3>Contents</h3>{contents}</div>{h}</body></html>')


def main():
    browser = next((b for b in ('google-chrome', 'chromium', 'chromium-browser', 'chrome') if shutil.which(b)), None)
    if not browser or not shutil.which('pandoc'):
        raise SystemExit('Building the book needs pandoc and Chrome or Chromium on the PATH.')
    page = html(*markdown(config.Car()))
    with tempfile.TemporaryDirectory() as d:
        f = Path(d, 'book.html'); f.write_text(page)
        subprocess.run([browser, '--headless', '--no-sandbox', '--disable-gpu', '--no-pdf-header-footer', '--generate-pdf-document-outline',
                        f'--print-to-pdf={OUT}', f.as_uri()], check=True, capture_output=True)
    print(f'Wrote {OUT.relative_to(ROOT)}')


if __name__ == '__main__':
    main()
