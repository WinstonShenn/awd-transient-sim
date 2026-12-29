# AWD transient sim

A transient simulation of a four motor Formula SAE car. It drives the car around a track or through a single event, 20,000 steps per simulated second, and tells you:

- how the car moves: speed, slip, roll, pitch, wheel travel, tire load
- how hard every suspension link is pulled or pushed, at every millisecond, and the safety factor of each tube
- what the motors, inverters and battery do: torque, efficiency, power, voltage, charge used

The car is described by one file, [`AWD_Car.yaml`](AWD_Car.yaml). Bigger data sets (hardpoints, tire, motor map, battery cell, aero map, track) are separate files under `data/`, and each has a tool that makes it from new input.

Two documents explain the physics. This README covers how to use everything and how the pieces fit. The textbook, [`docs/transient_sim_textbook.pdf`](docs/transient_sim_textbook.pdf), derives every formula and shows the code that computes it on the same page. It is built from the source with `python docs/textbook/build.py` (needs pandoc and Chrome), so rebuild it after you change a formula.

> **The tire in this repository is made up.** Real tire data from the Tire Test Consortium may not be published, so `data/tires/example_tire.yaml` holds invented numbers that only make the sim run. Fit your own before you use a result: [Update the tire](#update-the-tire).

**Contents:** [Install](#install) · [Run it](#run-it) · [Tune the car](#tune-the-car) · [Update the data](#update-the-data) · [How it works](#how-it-works) · [Outputs](#outputs) · [Use it from Python](#use-it-from-python) · [What to trust](#what-to-trust) · [Files](#files)

---

## Install

You need Python 3.10 or newer and a C compiler. The simulation loop is in C because Python would take minutes per lap instead of seconds. It is compiled by itself the first time you run it, and again whenever its source changes.

```bash
pip install -r requirements.txt        # numpy and PyYAML, nothing else
python tests/test_sim.py               # 17 checks, about 15 seconds
```

| System | C compiler |
|---|---|
| Linux | `sudo apt install gcc` |
| macOS | `xcode-select --install`, then `export CC=clang` |
| Windows | Easiest is WSL. Otherwise install MinGW-w64 and make sure `gcc` is on the PATH |

It was developed and tested on Linux. The other two rows should work but have not been tried.

## Run it

```bash
python run.py lap                                  # the 2023 Michigan autocross
python run.py brake  --speed 31                    # full brakes to a stop
python run.py launch --to-speed 33                 # full throttle from standstill
python run.py corner --speed 11 --radius 9.125 --crossover     # skidpad with a change of direction
python run.py spin   --speed 19 --radius 30        # steering snap with locked wheels
python run.py drop   --height 100                  # mm
python run.py bump   --height 25.4 --speed 15      # a curb. A negative height is a pothole
python run.py worst                                # 53 severe events, for sizing parts
```

Options that work with every event except `worst`:

| Option | What it does |
|---|---|
| `--set path=value` | Changes one value of the YAML file for this run only. Repeat it for more |
| `--compare` | Also runs the car as it is in the file, and prints the two side by side |
| `--worst-grip` | Test belt grip, highest downforce, no losses |
| `--plot page.html` | Charts of 12 signals. Open the file in a browser and point at a line to read it |
| `--csv file.csv` | Every signal. `--csv-step 10` keeps one row every 10 ms, since a full lap is large |

`--set` also works with `worst`. Example: is a stiffer front spring worth it?

```bash
python run.py lap --compare --set suspension.front.spring_rate="225 lb/in" --plot springs.html
```

What a lap prints, with the made up tire:

```text
REV12, lap
----------
lap time, s                                71.55
top speed, m/s                              31.9
side acceleration, g                        1.64
highest tire load, N                        2016
highest battery power, kW                   79.3
energy from battery, kWh                   0.389
battery to wheel efficiency                0.913
lowest pack voltage, V                       514
...
Link forces, N, lowest and highest (+ is tension)
                 upper front     upper rear    lower front     lower rear        tie rod        pushrod ...
front left       -1069 / 998    -416 / 1377   -2922 / 3905   -3789 / 2582    -714 / 1030      -1971 / 3
...
Lowest safety factors
  front upper arm bending 1.77,  lower rear buckling 3.72,  lower front buckling 4.58
```

## Tune the car

Open [`AWD_Car.yaml`](AWD_Car.yaml), change a number, save, run. Every value has a comment saying what it is and how sure we are of it.

- **Units are part of the value.** `175 lb/in` and `30.6 N/mm` are the same spring. Any unit of the right kind works. A missing or wrong unit stops the run with a message that lists the right ones.
- **Spelling is checked.** A name nothing reads, or a missing line, stops the run. Nothing is ever ignored silently.
- **One car per file.** Copy the file to keep two setups, and run `python run.py lap --car MyOtherCar.yaml`. Paths under `files:` start from the folder the YAML file is in.

| Section | What you can change |
|---|---|
| `files` | Which hardpoints, tire, motor, cell, aero map and track to use |
| `mass` | Mass, weight distribution, center of gravity height, unsprung mass, inertias |
| `aero` | Downforce and drag area, balance, whether attitude changes them |
| `suspension.front`, `.rear` | Springs, dampers, bump rubber, hard stops, anti-roll bars, camber, toe |
| `tire` | Track grip, radius, vertical stiffness and damping, rim contact |
| `steering`, `brakes` | Rack ratio, travel and speed; brake balance |
| `powertrain` | Gear ratio, power limit, efficiency map or constant, traction control, torque vectoring |
| `links` | Tube sizes and steel strength, for the safety factors |
| `battery` | Whether voltage sag is modeled, and the charge at the start |
| `driver` | How much of the grip the plan uses, how the driver steers and brakes |
| `road`, `simulation` | Roughness, time step, gravity, air density |

**Three things that are not in the YAML file, because they come from somewhere else**

- *Wheelbase and track width* come from the wheel centers in the hardpoint file.
- *Ride height* changes the whole motion of the suspension. Use `tools/update_kinematics.py --ride`.
- *Large camber or toe changes.* The YAML values add an angle and keep the rest of the motion. That is good for a degree or so. For more, build it into the table with `tools/update_kinematics.py --camber -3 --name ...`.

**Lap time is not a setup score.** The driver follows a speed plan that uses a fixed share of the grip (`driver.grip_used`). The plan knows about mass, downforce, power and tire grip, so those change the lap time. It does not know about springs, dampers or bars, so those barely do. Judge them by tire load variation, roll, wheel travel and link forces.

## Update the data

Every tool explains itself with `--help`. Each writes a new folder or file under `data/` and prints the line to put under `files:` in `AWD_Car.yaml`. Nothing is overwritten unless you reuse a name.

### Update the kinematics table

When a hardpoint moves, the table of suspension motion has to be made again.

```bash
cp data/hardpoints/REV12.yaml data/hardpoints/REV13.yaml     # then edit the numbers
python tools/update_kinematics.py data/hardpoints/REV13.yaml
```

Or start from a spreadsheet, saved as a CSV with the columns `axle,point,x,y,z`:

```bash
python tools/update_kinematics.py --from-csv points.csv --units in --name REV13
```

Points are for the **right hand wheel**, `x` forward, `y` left (so negative), `z` up. The 18 names are in [`REV12.yaml`](data/hardpoints/REV12.yaml) with a description each. The layout must be the same: double wishbones, pushrod on the upper arm, rocker with one damper, and an anti-roll bar driven from the rocker by a droplink.

The tool prints what you would check first: motion ratio, camber change, bump steer, roll center, caster, kingpin angle, scrub radius, trail, damper length at both ends of travel, and the rack ratio to put in the YAML file. If the links cannot reach a position it says which one.

The table remembers its hardpoints. If you edit a hardpoint and forget to run the tool, the next run stops and tells you.

### Update the tire

```bash
python tools/update_tire.py MyTire --cornering run4.dat run5.dat --pressure 10 \
    --drive-brake run72.dat --same-tire-cornering run31.dat run32.dat --private
```

It reads Tire Test Consortium files as they come, or a CSV with the same column names. It averages the sweeps, fits the side force, the aligning moment and the drive and brake curve, and reports the error of each fit.

- Drive and brake tests often exist only for another size. Give cornering runs of that same other tire with `--same-tire-cornering`. The tool then measures the *ratio* of drive grip to side grip on that tire and applies it to yours.
- The distance a tire rolls before its force builds up (`relaxation`) is not fitted. It is copied from the example, or from another tire file with `--like`. Type in your own values if you have them.
- `--private` writes to `data/tires/private/`, which git ignores. **Use it for anything fitted to consortium data.** The consortium's agreement keeps its data inside your school and off the internet. See [`data/README.md`](data/README.md).

You can also copy `example_tire.yaml` and type in coefficients. Each one has a comment.

### Update the motor

```bash
python tools/update_motor.py MyMotor --map map.csv --torque-curve curve.csv \
    --copper-loss copper.csv --rotor-inertia "2.7e-4 kg*m^2"
```

| File | Contents |
|---|---|
| `--map` | A grid with shaft torque (Nm) along the top, rpm down the side, and efficiency in percent. Or a list with the columns `rpm,torque_Nm,efficiency_pct` |
| `--torque-curve` | `rpm,torque_Nm`: peak torque at each speed |
| `--copper-loss` | Optional, `torque_Nm,loss_W` |

Maps rarely cover the whole range a car uses. The tool fills the gaps from the losses: below the lowest speed the loss in watts is held, and above the highest torque it grows with the copper loss. The included map is the DTI F-MOT-A, and its source files show the format: [`data/motors/DTI_F-MOT-A/source`](data/motors/DTI_F-MOT-A/source).

### Update the battery

```bash
python tools/update_pack.py MyPack --low 6A.csv --low-current 6 --high 95A.csv --high-current 95 \
    --series 136 --parallel 1 --max-current 270 --min-voltage 3.0 --wiring-resistance 20
```

Two constant current discharge tests of one cell (`discharged_Ah,voltage_V`) give both the open circuit voltage and the resistance at every charge level. If you already have a table, use `--table` with the columns `soc,ocv_V,resistance_mohm`.

### Update the track

```bash
python tools/update_track.py MyTrack points.csv --width 2.0
```

`points.csv` has the columns `x,y` in meters. With `--width` the car drives the smoothest line inside that width. Without it, it drives the points.

### Update the aero map

Edit a copy of [`data/aero/REV11_CFD.yaml`](data/aero/REV11_CFD.yaml) by hand. It lists how downforce, drag and balance change with pitch and roll, as factors on the numbers in `AWD_Car.yaml`.

---

## How it works

```mermaid
flowchart LR
  Y[AWD_Car.yaml] --> C[config.py]
  D[data files] --> C
  C --> P[track.py<br>speed plan]
  P --> S[sim.c<br>car motion]
  C --> S
  S --> L[links.py<br>link forces]
  L --> T[strength.py<br>safety factors]
  S --> R[report.py]
  T --> R
```

**Axes and signs.** SI units inside. $x$ forward, $y$ left, $z$ up. A left turn is positive yaw. Tension is positive. Wheels are numbered front left, front right, rear left, rear right.

### 1. The speed plan (`transim/track.py`)

Before the detailed car drives, a simple one works out how fast each part of the track can be taken. It is a point with four wheel loads.

1. *Corners.* At each track point, find the highest speed where the grip of the four loaded tires still covers $v^2/\text{radius}$. Loads include downforce and load transfer.
2. *Forward pass.* From the start, speed up as hard as the leftover grip, motor torque and battery power allow: $v_{i+1}^2 = v_i^2 + 2a\,\Delta s$.
3. *Backward pass.* From the finish, do the same with braking.
4. Take the lowest of the three at each point.

`driver.grip_used` scales the grip in this plan. The sim's driver needs some in reserve. If you ask for too much, the car leaves the track and the run says so. How much is too much depends on the tire: with the example tire the line gets loose above about 0.80, and a tire that lets go more suddenly can need less than 0.75. Watch `largest path error` in the output.

### 2. The time loop (`transim/engine/sim.c`)

The car has 14 degrees of freedom: six for the body, four wheel heights and four wheel spins. There are also two slip lags per tire, the rack position and the battery charge. Every 0.05 ms the loop does this:

| Step | What happens | Where |
|---|---|---|
| Driver | Looks ahead on the path, works out the front side force needed, and reads the tire curve backwards to get a steering angle. Pedals follow the planned speed and lift off in a slide | `follow_track` |
| Rack | Chases the demand, with limits on travel and speed | `move_rack` |
| Suspension position | Wheel travel and rack position go into the kinematics table. Out come damper length, bar angle, toe, camber and all their slopes | `kin_lookup` |
| Aero | Downforce and drag from speed squared, changed by pitch and roll | `aero` |
| Torque split | Each motor gets a share in proportion to the grip its tire has left. Motor limit, traction control and battery limit follow | `split_torque` |
| Corners | Road height, tire load, slip, tire forces, spring, damper, stops, wheel acceleration | main loop, step 4 |
| Body | Newton's law for each of the six motions | main loop, step 5 |
| Integrate | New speeds first, then new positions with those speeds | main loop, step 7 |

The first 1.5 seconds let the car settle on its springs and are not saved.

### 3. The tire (`transim/engine/tire.h`)

- **Load** is a spring and damper between road and wheel. It cannot go below zero, so wheels can lift. When the tire is squashed flat the rim takes over.
- **Side force** is a Magic Formula with load and lean. `tire.track_grip` scales its peak from test belt to asphalt, but not its stiffness at small slip.
- **Drive and brake force** is one dimensionless curve. Its height is a ratio times the side force peak, so it can come from another tire size.
- **Both at once.** Each slip is scaled by stiffness over peak, the two are added like the sides of a right triangle, and both curves are read at that combined slip.
- **Lag.** Slip builds up over a rolled distance (relaxation length) that grows with load.

### 4. The suspension (`transim/kinematics.py`, `transim/engine/suspension.h`)

The links are rigid. The position of each joint follows from one formula, used four times: turn a point about an axis until it is a given distance from another point. The table is made once from the exact solution, on a grid of 41 wheel heights and 27 rack positions.

The force a wheel passes to the body comes from virtual work: each force times how far it moves per meter of wheel travel. That one line contains motion ratios, anti-dive, anti-squat and roll center effects without a separate formula for any of them.

$$Q = -(F_{spring}+F_{damper})\frac{dL}{dz} + T_{bar}\frac{d\theta}{dz} - F_y\frac{dy}{dz} - F_x\frac{dx}{dz}$$

### 5. Motors and battery (`transim/engine/powertrain.h`)

Each motor is limited by its torque curve. The power it takes from the battery is

$$P_{battery} = \frac{T_{shaft}\,\omega_{shaft}}{\eta_{motor}(n,T)\;\eta_{inverter}},\qquad T_{shaft}=\frac{T_{wheel}}{G\,\eta_{gear}}$$

with $\eta_{motor}$ read from the efficiency map. The battery is an open circuit voltage behind a resistance, both depending on charge, so its voltage sags with current. Its limit is the lowest of the rules limit, the cell current limit and the lowest allowed voltage. If the four motors ask for more, all four torques are scaled down. Efficiency changes with torque, so this is repeated until it fits.

`powertrain.efficiency: constant` replaces the map with one number, for comparison. Brakes are friction brakes only. There is no regeneration.

### 6. Link forces (`transim/links.py`)

After the run, each upright is cut free at each millisecond. The tire forces, weight and inertia on it are known. Six numbers are not: three components of force at the upper ball joint, and one force along each lower arm tube and the tie rod. Six balance equations give them:

$$\mathbf A\,\mathbf x=\mathbf b$$

$\mathbf A$ holds link directions and lever arms, and $\mathbf b$ the loads. The upper arm then gives the pushrod and its own two tubes. As a check, the pushrod force is worked out a second time from the spring side. The two agree to within about 100 N over a lap, and the test suite watches that.

### 7. Strength (`transim/strength.py`)

Each tube is checked for yield and for buckling (Euler or Johnson, by slenderness). The upper arm is also checked for bending, because the pushrod does not meet it at the ball joint.

`run.py worst` runs 53 severe events and lists the largest force and the lowest safety factor of every part, with the event it came from. Most of them use test belt grip, which is more than asphalt gives. That makes them conservative on purpose.

---

## Outputs

`--csv` writes one row per saved step (1 ms, or 0.25 ms when there is a curb). Columns for the whole car:

| Column | Unit | Meaning |
|---|---|---|
| `t`, `s` | s, m | Time and distance |
| `x`, `y`, `yaw` | m, rad | Place on the map and heading |
| `vx`, `vy`, `yaw_rate` | m/s, rad/s | Speeds in the car's axes |
| `z`, `roll`, `pitch` | m, rad | Body on its springs. Roll + lifts the left side, pitch + drops the nose |
| `ax`, `ay`, `yaw_accel` | m/s², rad/s² | Accelerations |
| `rack`, `path_error`, `v_target` | m, m, m/s | Steering and driver |
| `bar_F`, `bar_R` | Nm | Anti-roll bar torque |
| `dc_power`, `pack_voltage`, `pack_current`, `soc` | W, V, A, share | Battery |
| `energy_out`, `energy_lost` | J | From the battery, and lost as heat inside it |

Columns for each wheel end in `_FL`, `_FR`, `_RL` or `_RR`:

| Column | Unit | Meaning |
|---|---|---|
| `Fx`, `Fy`, `Fz`, `Mz` | N, Nm | Tire forces in the car's axes, aligning moment |
| `travel`, `damper_length` | m | + is bump |
| `spring`, `damper` | N | Along the damper, + pushes the wheel down. Stops are included |
| `ax_wheel`, `ay_wheel`, `az_wheel` | m/s² | Acceleration of the wheel |
| `spin`, `spin_accel` | rad/s, rad/s² | Wheel speed |
| `slip_ratio`, `slip_angle` | -, rad | After the lag |
| `obstacle` | N | Push back from the face of a curb |
| `motor`, `brake` | Nm | Torque at the wheel |
| `force_upper_front` ... `force_damper` | N | Link forces, + is tension |

## Use it from Python

```python
from transim.config import Car
from transim import links, scenarios

car = Car(overrides=['suspension.rear.anti_roll_bar=14 Nm/deg'])
run = scenarios.lap(car)
print(run.time, run['Fz'].max())                # seconds, newtons

forces, check, _ = links.link_loads(run.car, run)   # (moments, 4 wheels, 8 links)
print(forces[:, 1, 5].min())                    # largest push in the front right pushrod
```

`car.change(name=value)` changes an engine input directly, in SI units. The names are in [`params.h`](transim/engine/params.h).

**Add a parameter.** Put it in `SCALARS` or `ARRAYS` in `params.h`, use it in the C code as `P.name`, and add a line to `ONE` or `PER_AXLE` in [`config.py`](transim/config.py) that names its place in the YAML file. If you miss a step, the run stops and says what is missing.

**Add an event.** Add a function to [`scenarios.py`](transim/scenarios.py). If the driver has to do something new, add a mode to `driver()` in `sim.c`.

## What to trust

**Checked.** Links keep their length to a billionth of a meter. The standing car weighs what it should, front and rear. Load transfer under braking matches $m\,a\,h/L$. Pushrod forces agree between two independent routes. Halving the time step changes the lap by less than 0.02 s. The C and Python versions of the tire and motor formulas agree.

**Never checked:** the car as a whole against a real one. There is no strain gauge or shock pot data behind any of this yet. Treat link forces as estimates, and keep a margin.

Known gaps, most important first:

| What | How it is treated | What would fix it |
|---|---|---|
| Grip on asphalt | One factor of 0.65, from cornering in one autocross log | More logs, and a braking test that reaches lockup |
| Tire loads above the tested range | The trend is extended in a straight line | Compare with logs; no rig tests this high |
| Dampers, friction, bump rubber | Estimated slopes | Damper dyno, a squash test of the rubber |
| Rigid parts | Links, uprights and chassis do not flex | FEA, or a bench stiffness test |
| Aero map | From last year's car, and pitch and roll only | CFD of this car, with ride height |
| Motor rotor inertia | Placeholder | Ask the manufacturer |
| Tire temperature and pressure | Constant | Pyrometer and pressure logs |
| Steering | No compliance or friction. The left and right toe come from the hardpoints | A steering stiffness test |
| Torque vectoring | A simple yaw rate controller, off by default | Your controller's logic |
| Upper arm weld and heat | Yield strength is for the plain tube | A strength reduction for welds |

## Files

```text
AWD_Car.yaml               the car: start here
run.py                     run an event from the command line
transim/
  config.py                reads and checks the YAML and data files, converts units
  units.py                 the units you can use
  kinematics.py            exact suspension motion, and the table
  track.py                 road bumps, speed plan
  tire.py, powertrain.py   tire and motor formulas in Python, for fitting and planning
  scenarios.py             the events
  engine.py                compiles and runs the C program
  engine/                  the C program
    sim.c                  time loop, driver, torque split, body
    tire.h suspension.h powertrain.h params.h
  links.py                 link forces
  strength.py              safety factors
  report.py                text, CSV and charts
tools/                     update_kinematics, update_tire, update_motor, update_pack, update_track
data/                      input data, with its sources in data/README.md
docs/                      the textbook, and the files that build it
tests/test_sim.py          17 checks
```

## Data and credit

Sources for every data file are in [`data/README.md`](data/README.md). The motor figures are from DTI and Fischer Elektromotoren, and the cell tests from the Melasta SLPBA580140. No Tire Test Consortium data, and nothing fitted to it, is in this repository. Please keep it that way in forks and pull requests.
