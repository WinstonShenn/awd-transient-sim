"""Text summaries, a CSV of every signal, and a page of charts."""
import html
import json

import numpy as np

from .links import LINKS, WHEELS


def mean_drive_efficiency(run):
    """energy into the wheels over energy out of the battery while the motors drive"""
    drive = run['motor'] > 0
    out = (run['motor'] * run['spin'] * drive).sum()
    return out / max(run['dc_power'][run['dc_power'] > 0].sum(), 1)


def key_numbers(event, run):
    """[(name, value, format)]"""
    p, g = run.car.p, run.car.p['gravity']
    rows = []
    if event == 'lap':
        rows += [('lap time, s', run.time, '.2f'), ('largest path error, m', run.worst_path_error, '.2f')]
    if event == 'brake':
        go = run['t'] >= 0.5
        rows += [('stopping distance, m', run['s'][-1] - run['s'][go][0], '.1f')]
    if event == 'launch':
        s0 = run['s'][run['t'] >= 0.5][0]
        if run['s'][-1] - s0 > 75:
            rows += [('75 m from standstill, s', np.interp(75, run['s'] - s0, run['t']) - 0.5, '.3f')]
        if run['vx'].max() > 100 / 3.6:
            rows += [('0 to 100 km/h, s', run['t'][(run['vx'] > 100 / 3.6).argmax()] - 0.5, '.2f')]
    if event == 'corner':
        end = run['t'] > run['t'][-1] - 1
        rows += [('steady side acceleration, g', abs(run['ay'][end]).mean() / g, '.2f'),
                 ('radius driven, m', (run['vx'][end] / np.maximum(abs(run['yaw_rate'][end]), 1e-3)).mean(), '.2f')]
    rows += [('top speed, m/s', run['vx'].max(), '.1f'), ('side acceleration, g', abs(run['ay']).max() / g, '.2f'),
             ('braking, g', -run['ax'].min() / g, '.2f'), ('acceleration, g', run['ax'].max() / g, '.2f'),
             ('roll, deg', np.degrees(abs(run['roll']).max()), '.2f'),
             ('highest tire load, N', run['Fz'].max(), '.0f'),
             ('shortest damper, mm', run['damper_length'].min() * 1e3, '.1f'),
             ('bump rubber squash, mm', max(0, (np.repeat(p['bump_touch_length'], 2) - run['damper_length'].min(0)).max()) * 1e3, '.1f')]
    if run['dc_power'].max() > 100:
        rows += [('highest battery power, kW', run['dc_power'].max() / 1e3, '.1f'),
                 ('energy from battery, kWh', run['energy_out'][-1] / 3.6e6, '.3f'),
                 ('battery to wheel efficiency', mean_drive_efficiency(run), '.3f')]
        if p['use_pack']:
            rows += [('lowest pack voltage, V', run['pack_voltage'].min(), '.0f'), ('highest pack current, A', run['pack_current'].max(), '.0f'),
                     ('charge used, %', (p['initial_soc'] - run['soc'][-1]) * 100, '.2f'),
                     ('heat in the cells, Wh', run['energy_lost'][-1] / 3600, '.1f')]
    return rows


def summary(event, runs):
    names, out = list(runs), []
    width = 16
    tables = [key_numbers(event, r) for r in runs.values()]
    title = f'{next(iter(runs.values())).car.yaml["name"]}, {event}'
    out += [title, '-' * len(title)]
    if len(names) > 1:
        out.append(' ' * 32 + ''.join(f'{n:>{width}s}' for n in names))
    for n, _, f in tables[0]:
        cells = [next((format(v, f) for m, v, _ in t if m == n), '-') for t in tables]
        out.append(f'{n:32s}' + ''.join(f'{c:>{width}s}' for c in cells))
    for n, r in runs.items():
        if r.left_track:
            out.append(f'!! {n}: the car left the track after {r.distance:.0f} m. The driver asked for more grip than there is: '
                       'lower driver.grip_used')
        out += ['', f'Link forces, N, lowest and highest (+ is tension){", " + n if len(runs) > 1 else ""}',
                ' ' * 13 + ''.join(f'{k:>15s}' for k in LINKS)]
        for i, w in enumerate(WHEELS):
            F = r.forces[:, i]
            out.append(f'{w:13s}' + ''.join(f'{f"{F[:, j].min():.0f} / {F[:, j].max():.0f}":>15s}' for j in range(len(LINKS))))
        out += ['', f'Lowest safety factors{", " + n if len(runs) > 1 else ""}']
        for axle, rows in r.safety.items():
            low = sorted(rows, key=lambda q: q[2])[:3]
            out.append(f'  {axle:6s}' + ',  '.join(f'{part} {why} {sf:.2f}' for part, why, sf, _ in low))
    return '\n'.join(out)


def worst_table(rows):
    """rows: (event, safety factors, highest link forces (4, 8), lowest)"""
    out = ['Largest force in each link over all events, N, and the event it comes from']
    for a, axle in enumerate(('front', 'rear')):
        out.append(axle.upper())
        for j, link in enumerate(LINKS):
            pull = max(rows, key=lambda r: r[2][2 * a:2 * a + 2, j].max())
            push = min(rows, key=lambda r: r[3][2 * a:2 * a + 2, j].min())
            out.append(f'  {link:12s} tension {pull[2][2 * a:2 * a + 2, j].max():7.0f}  {pull[0]:38s} '
                       f'compression {-push[3][2 * a:2 * a + 2, j].min():7.0f}  {push[0]}')
    out += ['', 'Lowest safety factor of each part, and the event it comes from']
    for axle in ('front', 'rear'):
        out.append(axle.upper())
        parts = {}
        for event, safety, _, _ in rows:
            for part, why, sf, load in safety[axle]:
                if (part, why) not in parts or sf < parts[part, why][0]:
                    parts[part, why] = (sf, load, event)
        for (part, why), (sf, load, event) in sorted(parts.items(), key=lambda q: q[1][0]):
            out.append(f'  {part:12s} {why:9s} {sf:5.2f}  {event}')
    return '\n'.join(out)


def write_csv(run, path, step=1):
    """step: keep every step-th millisecond"""
    every = max(1, round(step * 1e-3 / (run['t'][1] - run['t'][0])))
    columns = {n: v for n, v in run.items() if v.ndim == 1}
    short = ['FL', 'FR', 'RL', 'RR']
    for n, v in run.items():
        if v.ndim == 2:
            columns.update({f'{n}_{w}': v[:, i] for i, w in enumerate(short)})
    for j, link in enumerate(LINKS):
        columns.update({f'force_{link.replace(" ", "_")}_{w}': run.forces[:, i, j] for i, w in enumerate(short)})
    np.savetxt(path, np.stack(list(columns.values()), 1)[::every], '%.6g', ',', header=','.join(columns), comments='')


def write_plots(event, runs, path):
    """one HTML page, no other files needed. One run: four wheels per chart. Two runs: one line per run"""
    first = next(iter(runs.values()))
    x_name, x_unit = ('s', 'm') if event == 'lap' else ('t', 's')
    g = first.car.p['gravity']
    body = [('Speed', 'm/s', lambda r: r['vx']), ('Side acceleration', 'g', lambda r: r['ay'] / g),
            ('Forward acceleration', 'g', lambda r: r['ax'] / g), ('Body roll', 'deg', lambda r: np.degrees(r['roll'])),
            ('Battery power', 'kW', lambda r: r['dc_power'] / 1e3)]
    if first.car.p['use_pack']:
        body.append(('Pack voltage', 'V', lambda r: r['pack_voltage']))
    wheel = [('Tire load', 'N', lambda r: r['Fz'], np.max), ('Wheel travel, + is bump', 'mm', lambda r: r['travel'] * 1e3, np.max),
             ('Slip angle', 'deg', lambda r: np.degrees(r['slip_angle']), lambda a, axis: abs(a).max(axis)),
             ('Slip ratio', '', lambda r: r['slip_ratio'], lambda a, axis: abs(a).max(axis)),
             ('Pushrod force, + is tension', 'N', lambda r: r.forces[..., 5], np.min),
             ('Tie rod force, + is tension', 'N', lambda r: r.forces[..., 4], lambda a, axis: abs(a).max(axis))]
    x0, x1 = min(r[x_name][0] for r in runs.values()), max(r[x_name][-1] for r in runs.values())
    grid = np.linspace(x0, x1, 900)

    def line(r, v):
        x = np.maximum.accumulate(r[x_name])
        return [None if g_ > x[-1] else float(f'{y:.4g}') for g_, y in zip(grid, np.interp(grid, x, v))]
    charts = [dict(title=t, unit=u, lines=[dict(name=n if len(runs) > 1 else '', y=line(r, f(r))) for n, r in runs.items()]) for t, u, f in body]
    for t, u, f, worst in wheel:
        if len(runs) == 1:
            v = f(first)
            charts.append(dict(title=t, unit=u, lines=[dict(name=w, y=line(first, v[:, i])) for i, w in enumerate(WHEELS)]))
        else:
            charts.append(dict(title=t + ', worst of the four wheels', unit=u, lines=[dict(name=n, y=line(r, worst(f(r), axis=1))) for n, r in runs.items()]))
    data = json.dumps(dict(x=[float(f'{v:.5g}') for v in grid], xUnit=x_unit, charts=charts)).replace('</', '<\\/')
    title = html.escape(f'{first.car.yaml["name"]}, {event}')
    with open(path, 'w') as f:
        f.write(PAGE.replace('@TITLE@', title).replace('@TEXT@', html.escape(summary(event, runs))).replace('@DATA@', data))


PAGE = '''<!DOCTYPE html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>@TITLE@</title>
<style>
:root{color-scheme:light dark;--bg:#fff;--ink:#191919;--soft:#666;--grid:#e6e6e6;--c0:#257de0;--c1:#f47230;--c2:#00b894;--c3:#f2a600}
@media(prefers-color-scheme:dark){:root{--bg:#191919;--ink:#efefef;--soft:#9c9c9c;--grid:#333;--c0:#338ced;--c1:#e76624;--c2:#00a888;--c3:#d28e05}}
body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.45 system-ui,sans-serif}main{max-width:1180px;margin:auto;padding:24px 16px}
h1{font-size:22px;margin:0 0 12px}h2{font-size:15px;margin:0}.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,500px),1fr));gap:28px 32px}
.key{display:flex;flex-wrap:wrap;gap:4px 14px;font-size:13px;color:var(--soft);min-height:20px}.key i{display:inline-block;width:14px;height:0;border-top:2px solid;vertical-align:middle;margin-right:5px}
.key b{color:var(--ink);font-variant-numeric:tabular-nums}svg{display:block;width:100%;height:auto;touch-action:pan-y}text{fill:var(--soft);font-size:12px}
pre{overflow:auto;font-size:12.5px;line-height:1.4}summary{cursor:pointer;margin:24px 0 8px}
</style><main><h1>@TITLE@</h1><div class="grid"></div><details open><summary>Numbers</summary><pre>@TEXT@</pre></details></main>
<script>
const D=@DATA@,W=560,H=210,L=46,R=8,T=8,B=26,NS='http://www.w3.org/2000/svg',all=[];
const el=(t,a,p)=>{const e=document.createElementNS(NS,t);for(const k in a)e.setAttribute(k,a[k]);p.append(e);return e};
const step=(a,b,n)=>{const r=(b-a)/n,p=10**Math.floor(Math.log10(r)),m=r/p;return p*(m<1.5?1:m<3.5?2:m<7.5?5:10)};
const x0=D.x[0],x1=D.x.at(-1),X=v=>L+(v-x0)/(x1-x0)*(W-L-R),fmt=v=>v==null?'':Math.abs(v)>=100?v.toFixed(0):Math.abs(v)>=10?v.toFixed(1):v.toFixed(2);
for(const c of D.charts){
 const box=document.createElement('section'),h=document.createElement('h2'),key=document.createElement('div');h.textContent=c.title+(c.unit?' ('+c.unit+')':'');key.className='key';box.append(h,key);
 const s=el('svg',{viewBox:`0 0 ${W} ${H}`,role:'img','aria-label':c.title},box),v=c.lines.flatMap(l=>l.y).filter(q=>q!=null);let lo=Math.min(...v),hi=Math.max(...v);if(hi-lo<1e-9){hi+=1;lo-=1}
 const d=step(lo,hi,4);lo=Math.floor(lo/d)*d;hi=Math.ceil(hi/d)*d;const Y=q=>H-B-(q-lo)/(hi-lo)*(H-T-B);
 for(let j=0;j<=Math.round((hi-lo)/d);j++){const q=+((Math.round(lo/d)+j)*d).toPrecision(6);el('line',{x1:L,x2:W-R,y1:Y(q),y2:Y(q),stroke:'var(--grid)'},s);el('text',{x:L-6,y:Y(q)+4,'text-anchor':'end'},s).textContent=q}
 const dx=step(x0,x1,6);for(let q=Math.ceil(x0/dx)*dx;q<=x1;q+=dx)el('text',{x:X(q),y:H-8,'text-anchor':'middle'},s).textContent=+q.toPrecision(6)+(q+dx>x1?' '+D.xUnit:'');
 c.lines.forEach((l,i)=>{let p='',pen=0;l.y.forEach((q,k)=>{if(q==null){pen=0;return}p+=(pen?'L':'M')+X(D.x[k]).toFixed(1)+' '+Y(q).toFixed(1);pen=1});el('path',{d:p,fill:'none',stroke:`var(--c${i})`,'stroke-width':1.6,'stroke-linejoin':'round'},s)});
 const cur=el('line',{y1:T,y2:H-B,stroke:'var(--soft)',visibility:'hidden'},s),vals=c.lines.map((l,i)=>{const w=document.createElement('span'),k=document.createElement('i'),b=document.createElement('b');k.style.borderColor=`var(--c${i})`;if(l.name)w.append(k,l.name+' ');w.append(b);key.append(w);return b});
 all.push(k=>{cur.setAttribute('visibility',k==null?'hidden':'visible');if(k!=null){cur.setAttribute('x1',X(D.x[k]));cur.setAttribute('x2',X(D.x[k]))}vals.forEach((b,i)=>b.textContent=k==null?'':fmt(c.lines[i].y[k]))});
 const at=e=>{const r=s.getBoundingClientRect(),f=((e.clientX-r.left)/r.width*W-L)/(W-L-R);all.forEach(u=>u(Math.max(0,Math.min(D.x.length-1,Math.round(f*(D.x.length-1))))))};
 s.addEventListener('pointermove',at);s.addEventListener('pointerleave',()=>all.forEach(u=>u(null)));document.querySelector('.grid').append(box);
}
</script></html>
'''
