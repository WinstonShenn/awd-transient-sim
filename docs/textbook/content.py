"""The text of the textbook. build.py turns it into docs/transient_sim_textbook.pdf.

chapter(title, intro)
text(markdown)                                      full width
row(title, markdown, file, first, last, notes)      formula on the left, code on the right. The code is copied from `file`,
                                                    from the line that contains `first` to the line that contains `last`,
                                                    so it is always the code that runs
<<expression|format>> in the text is worked out while building, from AWD_Car.yaml and its data files.
"""
SIM, TIRE, SUS, POW = (f'transim/engine/{n}' for n in ('sim.c', 'tire.h', 'suspension.h', 'powertrain.h'))
KIN, LINKS, STRENGTH, TRACK, CONFIG = (f'transim/{n}.py' for n in ('kinematics', 'links', 'strength', 'track', 'config'))
CONTENT = []


def chapter(title, intro):
    CONTENT.append(('chapter', title, intro))


def section(title):
    CONTENT.append(('section', title))


def text(markdown):
    CONTENT.append(('text', markdown))


def row(title, markdown, file, first, last, notes):
    CONTENT.append(('row', title, markdown, file, first, last, notes))


# =====================================================================================================================
chapter('The whole calculation on one page', r'''
The sim answers three questions. How does the car move? How hard does each suspension link get pulled or pushed? What do the motors and the battery do? It gets there in six stages, and each stage feeds the next.

| Stage | Goes in | Comes out | File | Chapter |
|---|---|---|---|---|
| 1. Read the car | `AWD_Car.yaml` and the data files | Numbers in SI units | `config.py` | 2 |
| 2. Speed plan | Track shape, grip, power | How fast to drive at every point | `track.py` | 3 |
| 3. Car motion | Speed plan, car | Position, roll, pitch, wheel travel, 20,000 times a second | `sim.c` | 3, 4, 7 |
| 4. Forces on the car | Slip, load, battery charge | Tire force, motor torque, battery power | `tire.h`, `powertrain.h` | 5, 6 |
| 5. Link forces | Tire forces, wheel motion, hardpoints | Eight forces per wheel, 1,000 times a second | `links.py` | 8 |
| 6. Strength | Link forces, tube sizes | Safety factors | `strength.py` | 9 |

**How to read the pages.** Left: the formula and what it means. Right: the code that computes it. The code is copied from the program when this book is built, so the two cannot drift apart. The number after the file name is the line it starts on. The notes under the code walk through it.

**The tire in this book is made up.** Real test data may not be published, so every tire number here comes from the example file. The formulas are the ones you would use with real data.
''')
section('Axes, signs and symbols')
text(r'''
Everything inside the program is in SI units: meters, newtons, seconds, radians. The car's axes are $x$ forward, $y$ to the left and $z$ up. A positive yaw is a left turn. A positive link force is a pull (tension). Link forces are solved for a right-hand wheel; a left wheel is mirrored first. $\times$ between two vectors is the cross product, and a dot over a symbol means "rate of change".

| Symbol | Meaning | Value here | In code |
|---|---|---|---|
| $m$, $m_s$, $m_u$ | Car with driver, body on its springs, one wheel assembly | <<p['mass']|.1f>>, <<p['sprung_mass']|.1f>>, <<p['unsprung_mass'][0]|.2f>> kg | `mass`, `sprung_mass`, `unsprung_mass` |
| $I_{xx}, I_{yy}, I_{zz}$ | Resistance to roll, pitch, yaw | <<p['Ixx']|.1f>>, <<p['Iyy']|.1f>>, <<p['Izz']|.1f>> kg·m² | `Ixx`, `Iyy`, `Izz` |
| $x_i, y_i$ | Wheel position from the center of gravity | front $x$ = +<<p['x_axle'][0]|.3f>>, rear $x$ = <<p['x_axle'][1]|.3f>> m | `xw`, `yw` |
| $H$ | Height of the body's center of gravity | <<p['sprung_cg_height']|.3f>> m | `sprung_cg_height` |
| $R$ | Wheel radius | <<p['wheel_radius']|.4f>> m | `wheel_radius` |
| $\rho$, $C_LA$, $C_DA$ | Air density, downforce area, drag area | <<p['air_density']|.3f>> kg/m³, <<p['ClA']|.2f>> m², <<p['CdA']|.2f>> m² | `ClA`, `CdA` |
| $S$ | Track grip as a share of test belt grip | <<p['grip_scale']|.2f>> | `grip_scale` |
| $N$ | Vertical load on a tire | changes | `N`, `Q.Fz` |
| $\alpha$, $\kappa$, $\gamma$ | Slip angle, slip ratio, lean of the tire | change | `slip_angle`, `slip_ratio`, `lean` |
| $\omega$, $\Omega$ | Wheel speed, yaw rate of the car | change | `spin`, `yaw_rate` |
| $G$ | Gear ratio | <<p['gear_ratio']|.2f>> | `gear_ratio` |

In the C program, `P` holds the inputs, `S` holds everything that is integrated, and `Q` holds the forces of the current step.
''')

# =====================================================================================================================
chapter('From the YAML file to the engine', 'One file holds everything you would tune. This chapter shows how a line in it becomes a number in a formula.')
row('One line of the file, one input', r'''
A line such as `spring_rate: 175 lb/in` goes through three steps.

1. **Find it.** The table on the right says that the YAML path `suspension.front.spring_rate` feeds the input `spring_rate`, and that it must be a stiffness.
2. **Convert it.** The unit is looked up in `units.py`:

$$175\ \frac{\text{lb}}{\text{in}}=175\times\frac{4.4482\ \text{N}}{0.0254\ \text{m}}=30{,}647\ \text{N/m}$$

3. **Hand it over.** Python writes a small text file with one line per input, and the C program reads it.

**What stops the run:** a path nobody reads, a path that is missing, a number without its unit, or a unit of the wrong kind. The C program checks again that every input arrived exactly once.
''', CONFIG, "PER_AXLE = {", "'suspension.{}.bump_rubber.stiffness'", [
    'The left side is the path in `AWD_Car.yaml`. `{}` stands for `front` and then `rear`.',
    'The right side is the name in the C program and the kind of unit.',
    'Section 11.3 lists every path with its input and its value.'])
row('Numbers that follow from others', r'''
Some inputs are not typed in, because they follow from the rest.

**Wheel positions.** With wheelbase $L$ and front weight share $f$, the center of gravity sits a distance $(1-f)L$ behind the front axle:

$$x_f=(1-f)\,L=(1-<<x['mass.front_share']|.4f>>)\,<<car.wheelbase|.3f>>=<<p['x_axle'][0]|.3f>>\ \text{m}$$

**The body on its springs** is the car minus its four wheels. Weighing both sides gives the height of its center of gravity:

$$m_s=m-4m_u,\qquad H=\frac{m\,h-4m_uR}{m_s}=<<p['sprung_cg_height']|.3f>>\ \text{m}$$

The wheels are not centered on the car's weight, so the body's own center of gravity is <<abs(p['sprung_cg_x'])*1000|.0f>> mm <<'ahead of' if p['sprung_cg_x']>0 else 'behind'|s>> the car's:

$$x_s=-\frac{\sum m_{u,i}\,x_i}{m_s}$$

It is a small number, but without it the standing car would have the wrong weight on each axle.
''', CONFIG, "p['sprung_mass'] = p['mass'] - unsprung", "p['sprung_cg_x'] =", [
    '`unsprung` is the mass of all four wheel assemblies.',
    '`x[\'mass.cg_height\']` is $h$, the height for the whole car, as in the YAML file.',
    'The last line is $x_s$. The 2 counts the left and the right wheel.'])

# =====================================================================================================================
chapter('The speed plan and the driver', 'Before the detailed car drives, a simple one works out how fast each part of the track can be taken. It has no springs, only a mass and four wheel loads. The driver of the detailed car then follows that plan.')
row('Grip of the whole car', r'''
Start with weight and downforce $D$, split front to rear. Then move some load rearward when the car accelerates, and outward when it corners:

$$N_{f}=m g f+f_aD-\frac{m\,a_x h}{L},\qquad N_{\text{in/out}}=\frac{N_f}{2}\mp f_r\,\frac{m\,a_yh}{t}$$

The most the four tires can give, as an acceleration, is

$$\frac{F}{m}=\frac{\eta}{m}\sum_{i=1}^4\mu(N_i)\,N_i,\qquad \mu(N)=S\,(<<p['tire_mu'][0]|.3f>><<p['tire_mu'][1]|+.6f>>\,N)$$

- $f_a=<<x['aero.front_share']|.2f>>$ is the front share of downforce, $f_r=0.53$ the front share of the sideways load transfer, and $t=<<sum(p['half_track'])|.2f>>$ m the track width.
- $\eta=<<x['driver.grip_used']|.2f>>$ is `driver.grip_used`: how much of the limit the plan asks for.
- $\mu$ falls with load. That is why load transfer costs grip: the outside tire gains less than the inside one loses.
''', TRACK, "def grip(v, ay, ax):", "return total * use / m", [
    'The loop runs twice: `sign=-1` is the front axle, `+1` the rear. Acceleration takes load off the front and adds it to the rear.',
    '`shift` is the sideways load transfer. The inside wheel loses it, the outside wheel gains it.',
    '`np.maximum(..., 0)` stops a lifted wheel from having a negative load.'])
row('Fastest cornering speed', r'''
On a bend with curvature $k=1/\text{radius}$, holding speed $v$ needs a sideways acceleration $a_y=v^2k$. The car can do it as long as

$$\frac{F(v)}{m}\ \ge\ v^2k$$

**Why a search?** The loads depend on speed, so $v$ is on both sides. The code tries the middle of a range, keeps the half that works, and repeats 30 times. That narrows 31 m/s down to less than a millionth.
''', TRACK, "low, high = np.full(len(k), 1.0)", "corner = low", [
    '`low` and `high` start at 1 and 32 m/s, for every point of the track at once.',
    '`ok` says if there is enough grip in the middle. If yes, the answer is higher, so `low` moves up. If no, `high` moves down.'])
row('Speeding up and braking between corners', r'''
A tire that is cornering has less left to accelerate with. The two share one circle:

$$a_{\text{tire}}=<<x['driver.drive_brake_share']|.2f>>\,\frac Fm\sqrt{1-\left(\frac{a_y}{F/m}\right)^2}$$

Speeding up is also capped by the motors and the battery (Chapter 5), and drag always takes some away. Between two points $\Delta s$ apart, a constant acceleration gives

$$v_{i+1}^2=v_i^2+2\,a\,\Delta s$$

1. **Forward pass:** start at the first point and speed up as hard as allowed.
2. **Backward pass:** start at the last point and work back, using braking.
3. At every point, keep the lowest of the two and the cornering speed.

The backward pass is what puts the braking points in the right place. It asks: how fast may I be here and still make the next corner?
''', TRACK, "def along_grip(v, k, ax, driving):", "v = np.minimum(forward, backward)", [
    '`limit` is the drive force of four motors at each speed, over the mass.',
    'When braking, drag helps, so its sign flips. The 0.93 is there because the brake split is fixed and never perfect.',
    '`range(n - 2, -1, -1)` counts down from the finish.'])
row('The driver: where to steer', r'''
The driver looks ahead a distance $\ell=<<p['look_base']|.1f>>+<<p['look_time']|.2f>>\,v$ and corrects toward the line. With $e$ the distance off the line and $\psi_e$ the heading error, including the car's own drift angle:

$$k_c=k_{\text{track}}-<<p['path_gain']|.1f>>\,\frac{2\,(e+\ell\sin\psi_e)}{\ell^2},\qquad \Omega_{\text{goal}}=k_c\,v$$

The front tires must supply the force for that turn, plus some to bring the yaw rate to its goal:

$$F_{y,f}=\frac{m\,|x_r|}{L}\,v\,\Omega_{\text{goal}}+\frac{<<p['yaw_rate_gain']|.0f>>\,I_{zz}\,(\Omega_{\text{goal}}-\Omega)}{L}$$

**Last step.** The code asks the tire curve backwards: what slip angle makes this force? It steers to that angle, $\delta=\beta_f+\alpha(F_{y,f})$, where $\beta_f$ is the direction the front axle is already moving.
''', SIM, "double slide = atan2(S.vy", "d->steer = atan2(S.vy + P.x_axle[0]", [
    '`clamp` limits the turn to a 2.9 m radius, which is $1/0.34$.',
    '`r_max` is the yaw rate the tires can hold at this speed. The driver never asks for more. `target` is smoothed over 30 ms and only used by torque vectoring.',
    '`used` is the share of front grip needed, capped at 0.97.',
    '`slip_for_force` is the tire curve read backwards, again by halving a range.'])
row('The driver: pedals and steering rack', r'''
The force asked for is the plan's acceleration plus a correction for being too slow or too fast:

$$F_{\text{ask}}=m\,\big[a_{\text{plan}}+<<p['speed_gain']|.0f>>\,(v_{\text{plan}}-v)\big]$$

The <<p['speed_gain']|.0f>> means that a 1 m/s error asks for <<p['speed_gain']|.0f>> m/s² extra. If the rear steps out by more than <<p['slide_start']|.2f>> rad beyond normal, drive force is cut, like a driver lifting off.

The rack follows the steering demand, but only as fast and as far as the YAML file allows (<<p['rack_speed']*1000|.0f>> mm/s and <<p['rack_travel']*1000|.1f>> mm). That matters in a quick change of direction.
''', SIM, "/* pedals: planned acceleration plus a correction", "if (d->force > 0) d->force *=", [
    '`along_track(track.v, ...)` reads the planned speed a little ahead of the car, since a driver reacts early.',
    '`extra` compares the slide angle with the one the bend itself needs, $x_r k$.',
    '`clamp(1 - ..., 0, 1)` fades the pedal from full to nothing over `slide_band`.'])

# =====================================================================================================================
chapter('The whole car', 'This is the "14 degrees of freedom" part: 6 for the body, 4 wheels moving up and down, and 4 wheels spinning. Each one is Newton\'s law: force over mass, or moment over inertia.')
row('Forward, sideways and yaw', r'''
Add up the ground forces of all four tires, turned into the car's axes:

$$a_x=\frac{\sum F_{x,i}-F_{\text{drag}}}{m},\qquad a_y=\frac{\sum F_{y,i}}{m}$$

$$\dot\Omega=\frac{1}{I_{zz}}\sum_{i=1}^{4}\big(x_iF_{y,i}-y_iF_{x,i}+M_{z,i}\big)$$

The yaw line is force times lever arm. A sideways force at the front ($x_i>0$) turns the car in. A drive force on the right ($y_i<0$) also turns it left. That second term is how torque vectoring works.
''', SIM, "Fz_body += up;", "Q.ax = (Fx - drag) / P.mass;", [
    'The first four lines sit inside the loop over the wheels, so `+=` is the sum sign $\\sum$.',
    '`Q.Mz[i]` is the aligning moment of the tire (Section 6.6).',
    'The two lines after the loop are Newton\'s law for each axis. The heave, roll and pitch parts are explained in Section 4.3.'])
row('From acceleration to speed and position', r'''
The car's axes turn with it, so the speeds pick up an extra turning term:

$$\dot v_x=a_x+\Omega\,v_y,\qquad \dot v_y=a_y-\Omega\,v_x$$

Position on the map comes from rotating the car's speed by its heading $\psi$:

$$\dot X=v_x\cos\psi-v_y\sin\psi,\qquad \dot Y=v_x\sin\psi+v_y\cos\psi$$

**Check with steady cornering:** if $v_y$ is constant then $a_y=\Omega v_x$, which is the usual $v^2/\text{radius}$.
''', SIM, "double vx = S.vx + (Q.ax", "S.x += (vx * cos", [
    '`vx` and `vy` are worked out together, then copied. Otherwise the second would use an already changed `S.vx`.',
    '`S.yaw_rate += ...` turns yaw acceleration into yaw rate, and `S.yaw += ...` turns yaw rate into heading.'])
row('Heave, roll and pitch', r'''
$Q_i$ is the vertical force the suspension of wheel $i$ passes to the body (Section 7.4). $\phi$ is roll, $\theta$ is pitch, and $x_{b,i}=x_i-x_s$ is measured from the body's own center of gravity:

$$\ddot z=\frac{\sum Q_i-D}{m_s}-g$$

$$\ddot\phi=\frac{1}{I_{xx}}\sum\big[y_iQ_i+HF_{y,i}-(H-R)\,m_ua_{y,i}\big]$$

$$\ddot\theta=\frac{1}{I_{yy}}\Big[\sum\big(-x_{b,i}Q_i-HF_{x,i}+(H-R)\,m_ua_{x,i}\big)+(x_{cp}-x_s)D\Big]$$

- The $HF_y$ term is what rolls the car: the tire pushes at the ground, below the center of gravity.
- The $m_ua$ term takes out the part of the tire force that only accelerates the wheel itself.
- Load transfer is **not** typed in as a formula. It appears by itself, because roll squeezes the outside springs.
''', SIM, "Fz_body += up;", "double az = (Fz_body - down)", [
    '`up` is $Q_i$. `Q.ax_wheel` and `Q.ay_wheel` are the accelerations of that wheel, `mu_mass` is $m_u$.',
    '`x_cp` is where downforce acts, measured from the car\'s center of gravity.',
    '`az`, `roll_accel` and `pitch_accel` are $\\ddot z$, $\\ddot\\phi$ and $\\ddot\\theta$.'])
row('Downforce and drag', r'''
$$D=\tfrac12\rho v^2\,C_LA\,c_L(\theta,\phi),\qquad F_{\text{drag}}=\tfrac12\rho v^2\,C_DA\,c_D(\theta,\phi)$$

**Example at 15 m/s:** $D=\tfrac12(<<p['air_density']|.3f>>)(15)^2(<<p['ClA']|.2f>>)=<<0.5*p['air_density']*225*p['ClA']|.0f>>$ N, which is <<100*0.5*p['air_density']*225*p['ClA']/(p['mass']*p['gravity'])|.0f>>% of the car's weight.

$c_L$ and $c_D$ are factors read from the aero map. They are 1 at the attitude the car stands at, and change with pitch and roll. The point where downforce acts also moves with pitch. Set `aero.use_map: no` to hold all three fixed.

The angles are measured from the car standing still, so the map answers: what changes when the car moves on its springs?
''', SIM, "double q = 0.5 * P.air_density", "if (S.vx < 0) *down *= 0.3;", [
    '`TABLE(x, y, at)` reads a table with straight lines between its points.',
    '`S.vx * fabs(S.vx)` is speed squared with its sign kept, so drag always works against the motion.',
    'The last line is only used in a spin, when the car goes backwards.'])
row('Stepping through time', r'''
Every step is $\Delta t=<<p['dt']*1e6|.0f>>$ microseconds. The speed is updated first, and the **new** speed moves the position:

$$\dot z_{n+1}=\dot z_n+\ddot z_n\,\Delta t,\qquad z_{n+1}=z_n+\dot z_{n+1}\,\Delta t$$

This order is called semi-implicit Euler. Using the old speed instead would slowly add energy to the springs.

**Is the step small enough?** Halving it changes the lap by less than 0.02 s. The test suite checks this.

**The start.** For the first 1.5 seconds the car only settles on its springs. Tire forces along the ground are off, and nothing is saved.
''', SIM, "S.dz += az * dt;", "S.spin[i] = settling", [
    'First line: three speeds. Second line: three positions, which use them.',
    'Then the same for each wheel, plus its spin.',
    'The order of the statements is the whole method.'])

# =====================================================================================================================
chapter('Motors, battery and brakes', 'This decides how much torque reaches each wheel, what it costs the battery, and how fast each wheel spins up.')
row('Motor torque against speed', r'''
Motor speed in rpm is $n=\dfrac{60}{2\pi}\,G\,\omega$. The peak torque at that speed comes from the motor's torque curve, and reaches the wheel through the gears:

$$T_{\text{wheel}}=\eta_g\,G\,T_m(n)$$

| Motor speed, rpm | <<' | '.join(f'{r:,.0f}' for r in RPM)|s>> |
|---|<<'---|'*len(RPM)|s>>
| Road speed, m/s | <<' | '.join(f'{r*2*pi/60/p["gear_ratio"]*p["wheel_radius"]:.1f}' for r in RPM)|s>> |
| Peak torque, Nm | <<' | '.join(f'{interp(r,p["motor_rpm"],p["motor_torque"]):.1f}' for r in RPM)|s>> |

**At low speed:** $<<p['gear_efficiency']|.2f>>\times<<p['gear_ratio']|.2f>>\times<<p['motor_torque'][0]|.1f>>=<<TW|.0f>>$ Nm, or <<TW/p['wheel_radius']|,.0f>> N at the ground per wheel. Above the last speed in the curve the motor gives nothing.
''', POW, "static double motor_rpm(double wheel_speed)", "return TABLE(motor_rpm, motor_torque, rpm)", [
    '`fabs` makes the limit the same in both directions.',
    '`P.motor_rpm[P.n_motor_rpm - 1]` is the last speed in the torque curve file.'])
row('The efficiency map', r'''
A motor wastes some of the power it is given, and how much depends on speed and torque. The map lists the efficiency $\eta_m(n,T)$ on a grid. Between grid points the code goes in straight lines, first along torque, then along speed.

<<MAP|s>>

This is the <<car.motor['name']|s>>, in percent. The power one motor takes from the battery is

$$P_{dc}=\frac{T_s\,\omega_s}{\eta_m(n,T_s)\;\eta_{inv}},\qquad T_s=\frac{T_{\text{wheel}}}{G\,\eta_g},\quad \omega_s=G\,\omega$$

**Example:** at 10,000 rpm and 20 Nm the shaft gives <<20*10000*2*pi/60/1000|.2f>> kW. The map says <<100*eff(10000,20)|.1f>>%, so with an inverter at <<100*p['inverter_efficiency']|.0f>>% the battery supplies <<20*10000*2*pi/60/1000/eff(10000,20)/p['inverter_efficiency']|.2f>> kW.

If torque is negative the power flows back, and the losses take their share on the way: the efficiency multiplies instead of divides.
''', POW, "static int cell(const double *x", "return shaft_power > 0 ? shaft_power / eta", [
    '`cell` finds the grid square and how far into it the point lies, 0 to 1. Outside the map the edge value is held.',
    '`motor_efficiency` mixes the four corners of that square.',
    'With `efficiency: constant` in the YAML file, one number replaces the motor, inverter and gears.'])
row('The battery', r'''
The pack is a voltage source $U$ behind a resistance $R_p$. Both depend on the state of charge, and come from the cell file:

$$U=n_s\,U_{\text{cell}},\qquad R_p=\frac{n_s}{n_p}R_{\text{cell}}+R_{\text{wiring}}$$

Drawing power $P$ makes the voltage sag. Current is $I=(U-V)/R_p$ and power is $P=VI$, so

$$V^2-UV+R_pP=0\quad\Rightarrow\quad V=\frac{U+\sqrt{U^2-4R_pP}}{2}$$

**Example, full pack at <<p['power_limit']/1000|.0f>> kW:** $U=<<U0|.0f>>$ V and $R_p=<<R0|.3f>>\ \Omega$ give $V=<<V0|.0f>>$ V and $I=<<p['power_limit']/V0|.0f>>$ A. The pack itself then heats up with $I^2R_p=<<(p['power_limit']/V0)**2*R0/1000|.1f>>$ kW.

The charge falls with the current: $\dot q=-I/(3600\,C\,n_p)$, with the capacity $C=<<p['cell_capacity_ah']|.1f>>$ Ah.
''', POW, "static double pack_ocv(void)", "pack.soc -= pack.current * dt", [
    '`power_available` takes the lowest of three limits: the rules, the cell current, and the lowest allowed cell voltage.',
    '`U / (2 * R)` is the current of most power. Beyond it, more current gives less power.',
    '`energy_out` leaves the pack, `energy_lost` is heat inside it.'])
row('Sharing torque between the wheels', r'''
First, how much drive force can each tire still take after its side force?

$$C_i=<<p['grip_share']|.2f>>\,\lambda(N_i)\,\mu(N_i)N_i\sqrt{1-\left(\frac{F_{y,i}}{\mu(N_i)N_i}\right)^2}$$

$\lambda$ is the drive-to-side ratio of Section 6.4. The <<p['grip_share']|.2f>> keeps a margin. Each wheel gets a share in proportion:

$$T_i=R\,F_{\text{total}}\frac{C_i}{\sum C}$$

A loaded outside tire has a larger $C_i$, so it gets more torque. Then come the motor limit and a simple traction control: above <<p['slip_start']|.2f>> slip, torque fades to zero over the next <<p['slip_band']|.2f>>.

**Brakes** use a fixed split, <<100*p['brake_bias_front']|.0f>>% front, with the same grip cap and the same fade. They are friction brakes. The motors do not regenerate.
''', SIM, "double R = P.wheel_radius, grip[4];", "brake[i] = -T * clamp", [
    '`side_most` is $\\mu N$, the most side force. `used` is the share already taken. The part under the root is kept above 0.02.',
    '`F > 0` is driving, otherwise braking.',
    '`T` goes through three limits in order: the tire, the motor, the slip.'])
row('Staying within the battery limit', r'''
The four motors together may not take more than the pack can give:

$$\sum_{i=1}^4P_{dc,i}\ \le\ P_{\text{available}}$$

If they do, all driving torques are multiplied by the same factor, $P_{\text{available}}/\sum P_{dc}$.

**Why repeat it?** Less torque means another point on the efficiency map, so the power does not fall by exactly that factor. Two or three rounds are enough. The code allows five.
''', POW, "static void limit_power(", "for (int i = 0; i < 4; i++) if (torque[i] > 0)", [
    '`drive` adds up the motors that take power, `returned` those that give it back. With torque vectoring there can be both.',
    'The function ends as soon as the total fits.'])
row('Torque vectoring', r'''
With `torque_vectoring_gain` above zero, the motors also help to turn the car. The yaw moment asked for grows with the yaw rate error:

$$M_w=K\,(\Omega_{\text{goal}}-\Omega)$$

A force difference $\Delta F$ between right and left makes that moment, with half the track width as the lever on each side:

$$\Delta F=\frac{M_w}{t_f/2+t_r/2}$$

Front and rear share it in proportion to the grip they have left. The gain is zero in the file, so this is off until you set it.
''', SIM, "/* torque vectoring on the yaw rate error */", "motor[i] = clamp(motor[i] + T", [
    '`side(i)` is +1 on the right and −1 on the left: more torque on the right turns the car left.',
    '`other` is the wheel on the same side at the other axle.',
    'The motor may go negative here, so one side can brake while the other drives.'])
row('Spinning the wheel up', r'''
Motor torque pushes the wheel around, and the ground force holds it back:

$$\dot\omega=\frac{T-F_xR-c_r N R}{I_w},\qquad I_w=I_{\text{wheel}}+J_m G^2$$

**Why $G^2$?** The rotor spins $G$ times faster than the wheel, and its torque is multiplied by $G$ again on the way to the wheel. So a tiny rotor of $J_m=<<JM|.6f>>$ kg·m² acts like <<JM*p['gear_ratio']**2|.3f>> kg·m² at the wheel:

$$I_w=<<x['tire.wheel_spin_inertia']|.4f>>+<<JM|.6f>>\,(<<p['gear_ratio']|.2f>>)^2=<<p['wheel_inertia']|.3f>>\ \text{kg·m}^2$$

$c_r=<<p['rolling_resistance']|.2f>>$ is rolling resistance. $T$ follows the torque demand with a lag of <<p['torque_lag']*1000|.0f>> ms.
''', SIM, "double rolling = P.rolling_resistance", "Q.spin_accel[i] = locked[i]", [
    '`tanh(S.spin[i])` makes the rolling resistance fade to zero at standstill, so it cannot push the wheel backward.',
    '`locked[i]` is only used in the spin event, to hold the wheels.'])

# =====================================================================================================================
chapter('The tire', 'Everything that pushes on the car, apart from air and gravity, goes through four contact patches. The coefficients in this chapter are the made up ones of the example file.')
row('How the tire slips', r'''
Take the speed of the wheel over the ground and turn it into the wheel's own directions with the steer angle $\delta$:

$$u_x=v_x-\Omega\,y_i,\qquad u_y=v_y+\Omega\,x_i+\frac{dy_c}{dz}\,\dot z_t+H\dot\phi$$

$$V_x=u_x\cos\delta+u_y\sin\delta,\qquad V_y=-u_x\sin\delta+u_y\cos\delta$$

The last two terms of $u_y$ are there because wheel travel and roll push the contact patch sideways. Once things settle, slip is $\kappa=(\omega R-V_x)/|V_x|$ and $\alpha=-V_y/|V_x|$.

**The lag.** Rubber needs to roll a little distance before its force builds up:

$$\dot\kappa=\frac{(\omega R-V_x)-|V_x|\,\kappa}{\sigma_x},\qquad \dot\alpha=\frac{-V_y-|V_x|\,\alpha}{\sigma_y(N)}$$

$\sigma_x=<<p['relax_long']*1000|.0f>>$ mm, and $\sigma_y$ grows with load, from <<p['relax_length'][0]*1000|.0f>> to <<p['relax_length'][-1]*1000|.0f>> mm. Set the left sides to zero and the plain definitions come back. This form also avoids dividing by zero when the car stands still.
''', SIM, "double ux = S.vx - S.yaw_rate", "S.slip_angle[i] += dt *", [
    '`k[i][DY_CP]` is $dy_c/dz$ from the kinematics table. `right` mirrors it for the left wheels.',
    '`along` and `across` are $V_x$ and $V_y$.',
    '`slip_rate` is $\\dot\\kappa$. Times `dt` and added to the old slip, it is one step of the lag.',
    'A little damping, `tire.windup_damping` times $\\dot\\kappa$, is added to the slip before the force is read. Without it the tire and the wheel can swing against each other at standstill.'])
row('Vertical load', r'''
The tire is a spring and a small damper between the ground height $z_g$ and the wheel height $z_u$:

$$N=k_t\,(z_g-z_u)+c_t\,(\dot z_g-\dot z_u),\qquad N\ge0$$

with $k_t=<<p['tire_stiffness']/1000|.1f>>$ N/mm and $c_t=<<p['tire_damping']|.0f>>$ N·s/m. The load is never below zero, because the ground can push but not pull. That is what lets a wheel leave the ground.

Once the tire is squashed by <<p['rim_gap']*1000|.0f>> mm the rim takes over, with a much stiffer spring:

$$N\ \leftarrow\ N+k_{rim}\,(z_g-z_u-z_{rim})$$
''', SIM, "double squash = ground - S.zw[i]", "N = N <= 0 ? 0 :", [
    '`squash` is how far the tire is flattened. `dground` is how fast the ground rises under the moving car.',
    'The last line does two things: no load without contact, and never less than zero.'])
row('Side force: the Magic Formula', r'''
Let $N_0=<<car.tire['nominal_load']|.0f>>$ N and $d=(N-N_0)/N_0$.

**Peak grip** falls as load rises. This is load sensitivity:
$$\mu=(<<t['PDY1']|.2f>><<t['PDY2']|+.2f>>\,d)(1-<<t['PDY3']|.0f>>\gamma^2),\qquad D_y=S\,\mu\,N$$

**Stiffness** is the slope at zero slip:
$$K_y=<<t['PKY1']|.0f>>\,N_0\sin\!\Big[2\arctan\frac{N}{<<t['PKY2']|.1f>>\,N_0}\Big](1-<<t['PKY3']|.0f>>\gamma^2)$$

**Shape:** $C=<<t['PCY1']|.2f>>$ and $B=K_y/(C\,D_y)$. $E$ sets how the curve drops after its peak. Then

$$F_y=D_y\sin\!\Big\{C\arctan\big[Bx-E\,(Bx-\arctan Bx)\big]\Big\}+F_\gamma$$

- $x=\alpha+<<t['PHY3']|.2f>>\,\gamma$: a leaning tire pulls to one side even with no slip. $F_\gamma$ is the rest of that pull.
- $S$ scales the peak, but **not** $K_y$. That is the step from test belt to asphalt.

**Example at <<car.tire['nominal_load']|.0f>> N, no lean:** the belt peak is $<<t['PDY1']|.2f>>\times<<car.tire['nominal_load']|.0f>>=<<t['PDY1']*car.tire['nominal_load']|,.0f>>$ N, and on track $<<p['grip_scale']|.2f>>$ times that, <<p['grip_scale']*t['PDY1']*car.tire['nominal_load']|,.0f>> N.
''', TIRE, "static double side_force(", "return D * sin(p[PCY1]", [
    '`a` is the slip angle, `g` the lean, `N` the load.',
    '`p[PDY1]` and so on are the coefficients in the tire file, under the same names.',
    '`fmax(..., 0.5)` keeps the grip sensible at loads far above any test.'])
row('Drive and brake force without units', r'''
**The problem.** Drive and brake tests often exist only for another size of tire.

**The idea.** Divide each force by that tire's own peak side force at the same load. The size cancels, and only a ratio is left. Then multiply by *your* tire's peak side force:

$$\lambda(N)=\frac{\mu_x^{\text{other}}(N)}{\mu_y^{\text{other}}(N)},\qquad D_x^{\text{yours}}(N)=\lambda(N)\,D_y^{\text{yours}}(N)$$

In the example file $\lambda$ is <<p['tire_fx_ratio'][0]|.2f>> at every load. A real tire has a list that changes with load.

**The slip is scaled too,** by stiffness over peak:

$$u=\frac{K_x\kappa}{D_x},\qquad \frac{F_x}{D_x}=\sin\!\Big\{C_x\arctan\big[b-E_x(b-\arctan b)\big]\Big\},\quad b=\frac{u}{C_x}$$

Near zero any tire follows $F_x=K_x\kappa$, so $F_x/D_x=u$. Every load starts with slope 1 and ends at height 1. That is why one curve is enough for all of them.

This assumes the ratio is the same for both tires. That is reasonable for the same compound, and still a guess.
''', TIRE, "/* drive and brake force over its peak", "return sin(p[FX_C]", [
    '`u` is the scaled slip. `FX_DE` allows a different shape for driving and braking.',
    'The ratio $\\lambda$ is the function `fx_ratio`, a table in the tire file.'])
row('Cornering and driving at once', r'''
Scale both slips, then combine them like the sides of a right triangle:

$$\bar\kappa=\frac{K_x\kappa}{D_x},\quad\bar\alpha=\frac{K_y|\alpha|}{D_y},\quad\varrho=\sqrt{\bar\kappa^2+\bar\alpha^2}$$

Look up both curves at the total slip $\varrho$. Mix them by direction, with $c_x=|\bar\kappa|/\varrho$ and $c_y=\bar\alpha/\varrho$:

$$P=c_x^2\,P_x(\varrho)+(1-c_x^2)\,P_y(\varrho)$$

$$F_x=D_xP\,\frac{\bar\kappa}{\varrho}\,(1-<<car.tire['drive_brake']['DCX']|.2f>>\,c_xc_y),\qquad F_y=D_yP\,c_y\,(1-<<car.tire['drive_brake']['DCY']|.2f>>\,c_x)$$

The last brackets take off a little more when the tire does both. `tools/update_tire.py` fits them when your drive and brake runs include some at a slip angle.
''', TIRE, "/* scale both slips, add them", "*Fy = side * F;", [
    '`rho` is $\\varrho$. The `1e-9` avoids dividing by zero.',
    '`a_eq` turns the total slip back into a slip angle, so the side force formula can be used as it is.',
    '`side` is the sign of the slip angle. The formulas work with positive slip and mirror the result.'])
row('Aligning moment', r'''
The side force acts a little behind the wheel center. That distance is the trail $t$, and force times trail tries to straighten the wheel:

$$M_z=-t\,F_y+M_r$$

$$t=\frac{N}{N_0}R\,(q_1+q_2d)(1+q_3\gamma^2)\cos\!\Big[C_t\arctan\big(B_tx-E_t(B_tx-\arctan B_tx)\big)\Big]$$

The cosine shrinks the trail as the tire slides, so the moment fades before the side force does. The driver feels that as the wheel going light. $M_r$ is a small part caused by lean.

This moment goes into the third moment equation in Chapter 8. Most of it ends up in the tie rod.
''', TIRE, "/* aligning moment: side force times trail", "*Mz = side *", [
    '`Nmax` is the highest load in the tire file. The trends with load stop there.',
    '`a_eq / S` stretches the slip axis: asphalt has less grip, so the tire slides at a smaller angle.',
    '`residual` is $M_r$.'])
row('Road bumps', r'''
A real road has long, tall waves and short, small ones. The ISO 8608 standard describes this with one number and one rule: the bump energy falls with the square of the spatial frequency $n$,

$$G(n)=G_0\left(\frac{n}{0.1}\right)^{-2}$$

$G_0=<<x['road.spectrum_level']*1e6|.0f>>\times10^{-6}$ m³ is a good road. The code adds up waves of every length with random phases, with the right energy each. The same seed always gives the same road.

The left and right wheel tracks are 60% alike, as on a real road. The rear wheels run over the same bumps as the front ones, a wheelbase later.
''', TRACK, "f = np.fft.rfftfreq(n, step)", "return smooth(a), smooth(same * a", [
    'Waves longer than 50 m and shorter than 0.25 m are left out.',
    '`irfft` adds all the waves together.',
    '`np.sqrt(1 - same**2)` keeps the right track as rough as the left one.'])
row('A curb or a pothole', r'''
A wheel does not follow a sharp corner. It touches the edge early and rolls over it. The height of the wheel center is the highest point at which a circle of radius $R$ still touches the ground $g(x)$:

$$z(x)=\max_{|u|<R}\Big[g(x+u)+\sqrt{R^2-u^2}\Big]-R$$

Averaging over 31 mm stands in for the rubber wrapping around the edge.

The slope of this path has a second effect. On a slope the ground pushes back as well as up, so a force $-N\,dz/dx$ acts on the wheel. It goes through the wheel center, because it does not turn the wheel.
''', SIM, "static void build_obstacle(void)", "obstacle[i] = sum / 31;", [
    'The path is worked out once, every millimeter, and read back while driving.',
    '`ground` is the curb: its height inside its length, zero outside.',
    'A pothole is a curb with negative height.'])

# =====================================================================================================================
chapter('The suspension', 'Springs and links sit between the wheel and the body. The geometry is solved once for many positions and stored in a table, because the sim needs it 80,000 times for each second of driving.')
row('Where the hardpoints go when the wheel moves', r'''
Links do not stretch, so every joint moves on a circle or keeps a fixed distance. Take a point turning by an angle $t$ about an axis, which must end up a distance $\ell$ from another point. That gives

$$A\cos t+B\sin t=C$$

$$A=2\,\mathbf e_1\!\cdot\mathbf d,\quad B=2\,\mathbf e_2\!\cdot\mathbf d,\quad C=\ell^2-|\mathbf d|^2-|\mathbf e_1|^2$$

$$t=\operatorname{atan2}(B,A)\pm\arccos\frac{C}{\sqrt{A^2+B^2}}$$

$\mathbf e_1$ is the arm from the axis to the point, $\mathbf e_2$ is that arm turned by 90°, and $\mathbf d$ goes from the target to the center of the circle. This one formula is used four times:

1. Upper ball joint: a fixed distance from the lower one.
2. Tie rod end: a fixed length from the rack.
3. Rocker: a fixed pushrod length.
4. Anti-roll bar: a fixed droplink length.

The lower arm is the input. Newton's method finds the lower arm angle that puts the wheel at the height we want.
''', KIN, "def swing(p, a, axis, target, length):", "return min(roots, key=abs)", [
    '`p` is the point, `a` a point on the axis, `length` is $\\ell$.',
    '`abs(C) > r` means the circle and the link never meet: the suspension cannot reach that position.',
    'There are two answers, one of them with the parts folded over. The one nearest to the drawn position is right.'])
row('Toe, camber and motion ratio', r'''
Once the upright's position is known, the wheel's spin axis $\mathbf a$ gives both angles:

$$\delta=\operatorname{atan2}(-a_x,a_y),\qquad \gamma=\arcsin a_z$$

Slopes come from moving the wheel up and down by a tiny $h=0.02$ mm:

$$\frac{dL_d}{dz}\approx\frac{L_d(z+h)-L_d(z-h)}{2h}$$

$L_d$ is the damper length, so this is the motion ratio. It is negative because the damper gets shorter in bump. At the drawn position it is <<MR('front')|.3f>> at the front and <<MR('rear')|.3f>> at the rear.

The same is done for the anti-roll bar and for the contact point. The contact point slopes $dx_c/dz$ and $dy_c/dz$ carry the anti-dive, anti-squat and roll center effects.
''', KIN, "low, mid, high = corner.at(z - h", "points[i, j] = [mid[n]", [
    'Three exact positions: a hair below, at, and a hair above the wanted travel.',
    '`slope(name)` is the formula above, for any quantity.',
    'The table has <<car.kin["front"]["values"].shape[0]|d>> wheel heights and <<car.kin["front"]["values"].shape[1]|d>> rack positions at the front.'])
row('Setting camber, toe and ride height', r'''
There are two ways, and they answer different questions.

**In `AWD_Car.yaml`:** the difference between the camber you ask for and the one in the table is added everywhere. The motion of the links stays as it was. That is right for changes of about a degree.

**In `tools/update_kinematics.py`:** the tool moves the parts you would move in the garage. Camber is a shim at the upper ball joint, toe is the length of the tie rod, ride height is the length of the pushrod. Then it solves the whole motion again.

For camber and toe there are two unknowns, shim $s$ and tie rod length $\ell_t$, and both affect both angles. Newton's method solves them together:

$$\begin{bmatrix}\partial\gamma/\partial s&\partial\gamma/\partial\ell_t\\\partial\delta/\partial s&\partial\delta/\partial\ell_t\end{bmatrix}\begin{bmatrix}\Delta s\\\Delta\ell_t\end{bmatrix}=\begin{bmatrix}\gamma_{\text{goal}}-\gamma\\\delta_{\text{goal}}-\delta\end{bmatrix}$$
''', KIN, "def _set_angles(self, camber, toe):", "self.shim += shim; self.tie += tie", [
    '`now()` gives camber and toe with the current shim and tie rod.',
    'Each length is changed a little, to see how both angles react. Those are the columns of the matrix.',
    'Six rounds bring the error down to rounding.'])
row('Force from the suspension into the body', r'''
Imagine the wheel moves up by a tiny $dz$. The work done at the wheel equals the work done on every spring and force along the way. This is **virtual work**, and it handles all the lever arms at once:

$$Q=-(F_s+F_d)\frac{dL_d}{dz}+T_{b}\frac{d\theta_{b}}{dz}-F_y\frac{dy_c}{dz}-F_x\frac{dx_c}{dz}-F_o\frac{dx_w}{dz}$$

- Term 1: spring and damper, through the motion ratio.
- Term 2: anti-roll bar.
- Terms 3 and 4: the part of the ground force that goes **through the links** instead of the springs. Term 3 is jacking, term 4 is anti-dive and anti-squat.
- Term 5: the push of a curb, which acts at the wheel center.

$F_x$ and $F_y$ have the force that accelerates the wheel itself taken out.

**One more, while the wheel spins up.** The motor sits on the upright. Speeding up the wheel and rotor twists the upright back with $I_s\dot\omega$. That acts like a force $I_s\dot\omega/R$ at the ground and the opposite one at the hub, which is the last line.
''', SIM, "double fx_net = Q.Fx[i] - mu_mass", "up -= P.upright_spin_inertia", [
    '`k[i][DAMPER_SLOPE]` is $dL_d/dz$. The minus in front of it is the one in term 1.',
    '`right` is +1 on the right and −1 on the left, because the table is made for the right wheel.',
    '`DX_CP` is the contact point, `DX_WC` the wheel center.'])
row('Spring, damper and stops', r'''
**Spring,** with $k_s=<<p['spring_rate'][0]/1000|.1f>>$ N/mm and the damper fully extended at $L_{\max}=<<p['damper_free_length'][0]*1000|.0f>>$ mm:
$$F_s=k_s\,(L_{\max}-L_d)$$

**Damper,** with a first slope up to the knee speed $v_k=<<p['damper_knee'][0]|.2f>>$ m/s, a second slope after it, and <<p['damper_friction'][0]|.0f>> N of friction:

$$|F_d|=\begin{cases}c_l|v|&|v|<v_k\\c_lv_k+c_h(|v|-v_k)&\text{otherwise}\end{cases}\;+\;<<p['damper_friction'][0]|.0f>>\tanh\frac{|v|}{0.003}$$

| N·s/m | $c_l$ | $c_h$ |
|---|---|---|
| Bump | <<p['bump_low'][0]|,.0f>> | <<p['bump_high'][0]|,.0f>> |
| Rebound | <<p['rebound_low'][0]|,.0f>> | <<p['rebound_high'][0]|,.0f>> |

**Bump rubber.** Below <<p['bump_touch_length'][0]*1000|.0f>> mm of damper length it adds <<p['rubber_stiffness'][0]/1000|.0f>> N/mm. After another <<p['rubber_travel'][0]*1000|.0f>> mm it is solid, and metal takes over with <<p['stop_stiffness'][0]/1000|.0f>> N/mm. A second metal stop holds the damper at full extension.
''', SUS, "static double damper_force(int axle", "if (over > 0)", [
    '`v > 0` is compression.',
    '`Fs` holds the forces that depend on position, `Fd` those that depend on speed.',
    '`squash` is how far the rubber is pressed, `solid` how far the metal is.'])
row('Anti-roll bars', r'''
The bar is a spring between the left and right side. The droplinks turn its two arms, and the torque depends on the difference:

$$T_b=k_b\,(\theta_{\text{right}}-\theta_{\text{left}})$$

with $k_b=<<p['arb_rate'][0]*pi/180|.2f>>$ Nm/deg at the front and $<<p['arb_rate'][1]*pi/180|.2f>>$ at the rear. If both wheels go up together the angles are equal and the bar does nothing. In roll they differ, and it pushes back.

The stiffness in the YAML file is for the whole assembly: bar, arms and droplinks together.
''', SIM, "for (int a = 0; a < 2; a++) Q.bar_torque[a]", "for (int a = 0; a < 2; a++) Q.bar_torque[a]", [
    'Wheel `2 * a + 1` is the right one of that axle, `2 * a` the left one.',
    'The torque reaches the wheels through `ARB_SLOPE` in Section 7.4, with opposite signs left and right.'])
row('The wheel going up and down', r'''
Three forces act on the wheel assembly in the vertical direction: the ground pushes up with $N$, gravity pulls down, and the suspension pushes down with $Q$:

$$\ddot z_u=\frac{N-m_ug-Q}{m_u}$$

A light wheel with a stiff tire bounces quickly. With $m_u=<<p['unsprung_mass'][0]|.2f>>$ kg and $k_t=<<p['tire_stiffness']/1000|.0f>>$ N/mm the frequency is about

$$\frac1{2\pi}\sqrt{\frac{k_t}{m_u}}=<<(p['tire_stiffness']/p['unsprung_mass'][0])**.5/2/pi|.0f>>\ \text{Hz}$$

This wheel hop is why the time step has to be small.
''', SIM, "Q.az_wheel[i] = (N - mu_mass * G - up)", "Q.az_wheel[i] = (N - mu_mass * G - up)", [
    '`up` is $Q$, the force into the body. The wheel feels the opposite.'])
row('Reading the table while driving', r'''
The table has a value at every grid point. Between them, the code mixes the four nearest entries. With $f$ and $g$ how far the point lies into the grid square (0 to 1):

$$o=(1-f)\big[(1-g)\,a_0+g\,a_1\big]+f\big[(1-g)\,b_0+g\,b_1\big]$$

Row $a$ is the wheel height below, row $b$ the one above. The rear has one rack position only, so $g=0$ there.

**Past the ends** the damper and the bar keep moving with the last slope. Otherwise a hard hit would find a spring that suddenly stops getting shorter.
''', SUS, "static void kin_lookup(", "o[DAMPER_LEN] += o[DAMPER_SLOPE] * past;", [
    '`u` is the position counted in grid steps, `i` the whole part and `f` the rest.',
    '`1.000001` keeps `i + 1` inside the table.'])

# =====================================================================================================================
chapter('Forces in the links: the 6 by 6 matrix', 'After the run, every upright is cut free at every millisecond. What pushes on it is known. What holds it is six unknown numbers, and there are six balance equations.')
text('@@FIGURE@@')
row('Step 1: what pushes on the upright', r'''
**At the contact point:** the tire force $\mathbf F=(F_x,F_y,N)$ and the aligning moment $M_z$.

**At the wheel center:** gravity and inertia of the wheel assembly, plus the push of a curb if there is one. Moving the mass times acceleration to the force side is d'Alembert's trick. It turns a moving part into a balance problem:

$$\mathbf I=\begin{bmatrix}F_o-m_ua_x\\-m_ua_y\\-m_u(a_z+g)\end{bmatrix}$$

**From the spinning wheel:** speeding it up twists the upright back about the wheel axis $\mathbf a$. Turning a spinning wheel with the car also needs a moment, the gyroscopic one:

$$\mathbf M_s=-I_s\,\dot\omega\,\mathbf a-I_s\,\omega\,\Omega\,(\hat{\mathbf z}\times\mathbf a),\qquad I_s=I_{\text{wheel}}+J_mG=<<p['upright_spin_inertia']|.4f>>\ \text{kg·m}^2$$

Here the rotor counts by $G$ and not by $G^2$. The upright feels the angular momentum of the rotor, which is $J_m\,G\,\omega$.
''', LINKS, "zero = np.zeros_like(w['Fx'])", "force = tire + hub", [
    '`UO` is the upper ball joint. All moments are taken about it, see Step 2.',
    '`np.cross(contact - UO, tire)` is lever arm times force.',
    'Every line works on all moments of the run at once. `w[\'Fx\']` is a list with one number per millisecond.'])
row('Step 2: what holds it', r'''
The upright is held at three places.

- **Upper ball joint:** a force $\mathbf B$ in any direction. Three unknowns.
- **Lower ball joint:** the two lower tubes. A tube with a ball joint at each end can only pull or push along its own line. Two unknowns.
- **Tie rod:** the same. One unknown.

Six unknowns. All moments are taken about the upper ball joint, because $\mathbf B$ then has no lever arm and drops out of the moment equations.

Each tube has a direction $\hat{\mathbf u}$ from the chassis to the upright. When it pulls with $T$, it pulls the upright *toward* the chassis, so it adds the force $-T\hat{\mathbf u}$ and the moment $-T\,\mathbf r\times\hat{\mathbf u}$.
''', LINKS, "A = np.zeros((len(zero), 6, 6))", "A[:, 3:, 3 + c] =", [
    '`np.eye(3)` is the 3 by 3 identity: each part of $\\mathbf B$ goes straight into one force equation.',
    'The loop fills one column for each tube: direction on top, moment below.',
    '`A` has one matrix for every millisecond, because the links move.'])
row('Step 3: six balance equations', r'''
Forces in three directions and moments about three axes must all add up to zero:

$$\underbrace{\begin{bmatrix}\mathbf 1&-\hat{\mathbf u}_1&-\hat{\mathbf u}_2&-\hat{\mathbf u}_3\\\mathbf 0&-\mathbf r_1\!\times\hat{\mathbf u}_1&-\mathbf r_2\!\times\hat{\mathbf u}_2&-\mathbf r_3\!\times\hat{\mathbf u}_3\end{bmatrix}}_{\mathbf A\ (6\times6)}\begin{bmatrix}\mathbf B\\T_1\\T_2\\T_3\end{bmatrix}=-\begin{bmatrix}\mathbf F+\mathbf I\\\mathbf M\end{bmatrix}$$

**How to read a matrix times a vector.** Row 1 of $\mathbf A$ is the $x$ force balance. Multiply each number in the row by the unknown in the same position, add them up, and the sum must equal the first number on the right. The other five rows do the same.

**Solving it.** Take a multiple of one row away from another until each unknown stands alone. This is elimination. `np.linalg.solve` does it for all the matrices at once. Section 8.6 does one by hand.
''', LINKS, "x = np.linalg.solve(A,", "ball = x[:, :3]", [
    '`np.concatenate` stacks force on top of moment. The minus sign moves them to the right-hand side.',
    'The first three answers are the ball joint force. The other three are the link forces.'])
row('Step 4: the pushrod and the upper arm', r'''
The upper arm carries the ball joint force, and the pushrod holds it up. The arm hinges on the chassis along the axis $\mathbf e$. A hinge cannot hold a moment about its own axis, so

$$T_{\text{push}}=\frac{\mathbf e\cdot(\mathbf r_B\times\mathbf B)}{\mathbf e\cdot(\mathbf r_P\times\hat{\mathbf d})}$$

$\hat{\mathbf d}$ is the pushrod's direction, $\mathbf r_B$ and $\mathbf r_P$ the lever arms of the ball joint and of the pushrod.

What is left of the force, $\mathbf R=-\mathbf B+T_{\text{push}}\hat{\mathbf d}$, goes into the two tubes of the arm. Three equations, with the direction square to the arm as the third unknown:

$$\big[\hat{\mathbf a}\ \ \hat{\mathbf b}\ \ \hat{\mathbf n}\big]\begin{bmatrix}T_{UF}\\T_{UR}\\\ast\end{bmatrix}=\mathbf R$$

The part marked $\ast$ is carried by bending. Section 9.3 deals with it.
''', LINKS, "hinge = unit(UR - UF)", "tubes = np.linalg.solve", [
    '`dot(hinge, np.cross(...))` is the moment about the hinge line only.',
    '`a` and `b` point along the two tubes, from the chassis to the ball joint.'])
row('Step 5: the droplink, and a second way to the pushrod', r'''
The bar torque gives the droplink force: torque over lever arm, with the droplink's angle taken into account.

The pushrod force can now be found a second time, from the other side. The rocker turns freely on its axis $\mathbf k$, so everything that pushes on it must balance about that axis:

$$T_{\text{push}}=\frac{-\mathbf k\cdot\big(\mathbf r_D\times\mathbf F_{\text{damper}}+\mathbf r_L\times\mathbf F_{\text{droplink}}\big)}{\mathbf k\cdot(\mathbf r_P\times-\hat{\mathbf d})}$$

**Why do it twice?** The first route starts at the ground and goes through the 6 by 6 matrix. The second starts at the spring. They share almost no code. Over a lap of the example car the largest difference is <<CHECK|.0f>> N, against a largest pushrod force of <<PUSHMAX|,.0f>> N. A wrong lever arm or a wrong sign anywhere on the way would make the gap much larger.
''', LINKS, "angle, arm0 = val['bar_angle']", "push_check = -turning", [
    '`arm` is the bar arm after it has turned by `angle`.',
    '`turning` is the moment of the damper and the droplink on the rocker, about its axis.',
    'A bearing puts no moment on the rocker, so the pushrod has to cancel `turning`.'])
section('One case by hand')
text('@@WORKED@@')

# =====================================================================================================================
chapter('Will the tubes hold?', 'A tube can fail in three ways: it is pulled or squeezed past its strength, it buckles, or it bends.')
row('Yield and buckling', r'''
**Yield.** Force over area must stay below the yield strength $\sigma_y=<<car.links['yield_strength']/1e6|.0f>>$ MPa:

$$SF=\frac{\sigma_yA}{|T|},\qquad A=\frac\pi4\,(d_o^2-d_i^2)$$

**Buckling.** A long tube bows out sideways before it yields. The slenderness is $s=L/\sqrt{I/A}$. A slender tube follows Euler, a stocky one Johnson:

$$P_{cr}=\begin{cases}\dfrac{\pi^2EA}{s^2}&s>\sqrt{2\pi^2E/\sigma_y}=<<(2*pi**2*car.links['modulus']/car.links['yield_strength'])**.5|.1f>>\\[8pt]A\sigma_y\Big(1-\dfrac{\sigma_ys^2}{4\pi^2E}\Big)&\text{otherwise}\end{cases}$$

**Example, front lower front tube:** <<BL*1000|.0f>> mm long, outside diameter <<car.links['lower_arm'][0]*1000|.1f>> mm, wall <<car.links['lower_arm'][1]*1000|.2f>> mm. Its slenderness is <<BS|.0f>> and it buckles at <<BP|,.0f>> N. It yields at <<BY|,.0f>> N.
''', STRENGTH, "def section(outer, wall):", "return A * strength * (1 -", [
    '`section` returns area, second moment of area $I$, and the distance to the outer fiber.',
    '`slender` is $s$. Both ends are free to turn, as with rod ends.'])
row('Which moment counts', r'''
Every tube has its own force at every millisecond, and the worst moment for one is not the worst for another. The code takes, for each tube, the largest pull and the largest push over the whole run. Left and right count together, because both sides use the same part.

- **Yield** uses the larger of the two.
- **Buckling** uses the push only.
- **Bending** of the upper arm needs all forces at the same moment, so it is worked out for every millisecond first, and the worst is kept.
''', STRENGTH, "for j, (name, tube, inner, outer)", "rows.append(('upper arm', 'bending'", [
    '`F[..., j]` holds link `j` for both wheels of the axle and all moments.',
    '`keep` cuts off the part of a run after the car has spun.'])
row('Bending of the upper arm', r'''
The pushrod does not meet the arm at the ball joint, so it tries to bend the tubes. Each tube is pinned at the chassis and clamped into a stiff fitting at the ball joint. A clamped tube resists being pulled and being pushed sideways:

$$k_a=\frac{EA}{\ell},\qquad k_t=\frac{3EI}{s^3-e^3}$$

$s$ is the distance from the chassis pin to the center of the fitting, $e$ the stiff length, and $\ell=s-e$. The fitting can move in six ways. Adding up what both tubes resist gives a 6 by 6 stiffness matrix. Solving it gives the motion, and from that the force $N$ along each tube and $F_t$ across it. The highest stress is

$$\sigma=\frac{|N|}{A}+\frac{F_t\,s\,c}{I}\cdot\frac{1}{1-|N|/P_e}$$

The last factor only applies when the tube is squeezed. Pushing on a bent tube bends it more, and it goes to infinity at the Euler load $P_e$.
''', STRENGTH, "L = np.linalg.norm(p, axis=1)", "stress.append(", [
    '`k` is the stiffness of one tube against moving its end. `J` turns the six motions of the fitting into motion of that end.',
    '`free` is the one motion nothing resists, turning about the chassis hinge. A dummy stiffness ties it down, since the pushrod already balances it.',
    '`grow` is the last factor of the formula.'])
section('Sizing against the worst case')
text(r'''
`python run.py worst` runs <<NWORST|d>> severe events and lists the lowest safety factor of every part, with the event it came from. This is the result for the example car with the made up tire:

<<WORST|s>>

**What makes these cases severe.** The tires have full test belt grip, which is about <<1/p['grip_scale']|.1f>> times what this car had on asphalt. Downforce is at the best point of the map, power is at the rules limit, and nothing is lost on the way. Curbs and potholes with the brakes on use asphalt grip, since both at once at belt grip does not happen.

**What they are not.** They are not the largest loads that can ever occur. Hitting a cone, a wall or another car is not in the list. The tubes are assumed straight, with no welds and no damage.
''')

# =====================================================================================================================
chapter('How the tools make the data', 'Each tool in `tools/` turns something you can measure or download into a file the sim reads. The kinematics tool is Chapter 7. These are the others.')
row('Fitting a tire', r'''
The tool turns thousands of rows of test data into a few points, one for each load, lean and slice of slip. It keeps sweeps in both directions, so most of the lag of the test cancels in the fit.

Then it searches for the coefficients $\mathbf q$ that make the sum of squared errors least:

$$\min_{\mathbf q}\ \sum_j\left(\frac{F_{\text{formula}}(\mathbf q)-F_{\text{test}}}{N}\right)_j^2+\sum_i w_i^2(q_i-q_{i,0})^2$$

The second sum pulls weakly toward a normal tire. It decides coefficients that the data does not, instead of letting them run off.

**The search** is Levenberg-Marquardt. With $\mathbf J$ the slope of every error against every coefficient, one step solves

$$(\mathbf J^T\mathbf J+\nu\,\text{diag})\,\Delta\mathbf q=-\mathbf J^T\mathbf r$$

If a step makes things worse, $\nu$ goes up and the step gets shorter.
''', 'tools/update_tire.py', "def least_squares(f, x, rounds=100):", "return x", [
    '`f(x)` gives all errors as one long list. `J` is found by nudging each coefficient a little.',
    '`r @ r` is the sum of squares.',
    'It stops when a step gains less than a ten billionth.'])
row('Extending a motor map', r'''
A map from a data sheet stops somewhere, and a car goes further. Efficiency is a poor thing to extend, because it falls to zero at standstill. **Losses** behave better, so the tool turns efficiency into watts first:

$$P_{\text{loss}}=T\omega\left(\frac1\eta-1\right)$$

- **Above the highest torque,** the copper loss grows. If you give a table of it, the tool adds the difference. If not, the whole loss grows with torque squared.
- **Below the lowest speed,** the loss is held at the value of the lowest speed. Most of it there is copper loss, which does not depend on speed.

Then it turns watts back into efficiency:

$$\eta=\frac{T\omega}{T\omega+P_{\text{loss}}}$$
''', 'tools/update_motor.py', "power = lambda r, t:", "return R, T, P / (P + loss)", [
    '`more` are the extra torque columns, `slow` the extra speed rows.',
    '`np.repeat(loss[:1], ...)` copies the losses of the lowest speed downward.'])
row('A battery from two discharge tests', r'''
Discharge the same cell twice, once slowly and once fast. At the same charge, the two voltages differ only because of the resistance:

$$R(q)=\frac{V_{\text{slow}}(q)-V_{\text{fast}}(q)}{I_{\text{fast}}-I_{\text{slow}}}$$

$$U(q)=V_{\text{slow}}(q)+I_{\text{slow}}\,R(q)$$

The first moments of a test are not steady yet, and the fast one ends early. Those ends take the nearest good value.

This is a resistance for steady current. A short burst sags a little less, and a cold cell a lot more.
''', 'tools/update_pack.py', "used = (1 - soc) * capacity", "return capacity, soc, Va", [
    '`used` is the charge taken out at each state of charge.',
    '`covered` marks the part where both tests are steady.'])
row('A line through a track', r'''
The points you give are placed at even steps. With `--width`, the car may move sideways by an offset $d_i$ at each point, and the tool finds the offsets that make the path as smooth as it can be:

$$\min_{\mathbf d}\ \sum_i\big|\mathbf p_{i-1}-2\mathbf p_i+\mathbf p_{i+1}\big|^2,\qquad |d_i|\le\tfrac{w}{2}$$

The second difference is large where the path bends sharply, so this cuts corners the way a driver would. It is the line of least curvature. The fastest line is a little different, since it also cares about long straights.
''', 'tools/update_track.py', "D = np.zeros((n - 2, n))", "return P + normal", [
    '`D` is the second difference written as a matrix.',
    'The loop solves without the width limit, clips to the width, and corrects, until the two agree. This method is called ADMM.'])

# =====================================================================================================================
chapter('What has been checked, and what is still inaccurate', 'A simulation is only as good as its weakest input. This chapter says what you can rely on.')
section('Checks that run every time')
text(r'''
`python tests/test_sim.py` runs them all in about 15 seconds.

| Check | What it compares |
|---|---|
| Links keep their length | Every link, at several wheel heights and rack positions, against its drawn length |
| Table against hardpoints | Entries of the kinematics table against a fresh solution. A changed hardpoint file stops the run |
| Garage adjustments | Camber and toe after a shim and tie rod change, against what was asked |
| Two versions of the tire | The C formulas against the Python ones used for fitting |
| Standing car | Weight on each axle against the weight distribution |
| Braking | Load transfer against $m\,a\,h/L$ |
| Cornering | Sideways acceleration against speed times yaw rate, and the sum of the tire loads |
| Battery | Power stays below the limit, and voltage follows from current and resistance |
| Pushrod | The force from the ground side against the force from the spring side |
| Time step | A lap with half the step |
| Tools | Each tool on made up input with a known answer |

These show that the formulas are solved correctly. They do **not** show that the car behaves like this. For that, compare with logs: shock pots for wheel travel, strain gauges on a pushrod, wheel speeds and motor torque for grip.
''')
section('What is still inaccurate')
text(r'''
| What | Why it matters | Where it enters |
|---|---|---|
| **Grip on asphalt** is one factor, $S=<<p['grip_scale']|.2f>>$ | Every force scales with it. It came from cornering in one log, and braking may differ | Section 6.3 |
| **Tires above the tested load.** Severe cases load a tire far beyond any test | The trend is extended in a straight line. This affects the largest link forces | Section 6.3 |
| **Dampers** are four guessed slopes and a friction | They decide how hard a curb hits | Section 7.5 |
| **Bump rubber** is a guess of <<p['rubber_stiffness'][0]/1000|.0f>> N/mm. Real rubber gets stiffer as it is squashed | It only matters when the damper gets that short | Section 7.5 |
| **Rigid parts.** Links, uprights and chassis do not flex | Real parts share a peak over time, so real peaks are usually lower. Toe and camber change more than here | Section 7.1 |
| **Aero map** from last year's car, without ride height or yaw | Balance in fast corners | Section 4.4 |
| **Relaxation length** changes with load, but not with slip or lean | How sharply force builds up in a change of direction | Section 6.1 |
| **Tire temperature, pressure and wear** are constant | Grip over an endurance run | Section 6.3 |
| **Motor map** is for one temperature and one voltage | Hot motors lose more | Section 5.2 |
| **Rotor inertia** is a placeholder | How fast the wheels spin up | Section 5.7 |
| **Wiring resistance** of the pack is zero | A few volts more sag | Section 5.3 |
| **No regeneration.** Braking is friction only | Energy per lap, and brake balance | Section 5.4 |
| **The driver** is a simple controller that follows a plan | Lap time is not a prediction of a real driver, and does not rank springs or dampers | Chapter 3 |
''')
section('Every input, its name in the program, and its value')
text('@@INPUTS@@')
