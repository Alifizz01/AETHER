<p align="center"><img src="assets/mark.svg" alt="" width="84"></p>

# AETHER

**Electric propulsion modelling, pre-sizing and hardware validation, as a compiled C++ program.**

[![ci](https://github.com/Alifizz01/AETHER/actions/workflows/ci.yml/badge.svg)](https://github.com/Alifizz01/AETHER/actions/workflows/ci.yml)

Sibling framework to [GAIA](https://github.com/Alifizz01/GAIA). GAIA models the energy
source. AETHER models what it drives.

> In Greek cosmogony Gaia is the earth and Aether is the upper air. Same family,
> different element.

![AETHER Studio: a quadcopter holding position in 8 m/s wind](docs/img/studio_multirotor.png)

Every view of the program, each one a screenshot it made itself: [docs/GALLERY.md](docs/GALLERY.md).

AETHER is a set of C++17 libraries (cell, pack, inverter, motor, propeller, powertrain, flight
simulations, bench protocol, validation) and **AETHER Studio**, a Qt 6 desktop program on top
of them. It was first written in Python with a browser front end. That version is kept in
[`archive/`](archive) as the reference the C++ is tested against.

---

## What it does

You give it **one number**, the throttle. It returns the whole chain: where the shaft
settles, what the pack pays for it, and where every watt went.

```cpp
#include <aether/powertrain.hpp>
#include <aether/vehicle.hpp>

auto v = aether::load_vehicle("missions/mission_demo.json");
aether::Powertrain pt(*v->pack, *v->inverter, *v->motor, v->propeller.get());

aether::Point p = pt.solve_loaded(0.6);     // 11336 rpm, 18.20 N, 20.52 A from the pack at 23.76 V
double duty     = pt.duty_for_thrust(8.0);  // 0.367: the duty a perfect controller would hold for 8 N
```

```
   PACK  -->  INVERTER  -->  MOTOR  -->  PROPELLER
   (DC)       (DC->AC)      (AC->Nm)     (load)
     ^                                       |
     +-------- POWERTRAIN solves the loop ---+
```

Nothing in that chain can be computed first. The pack sags by an amount that depends on
the current, the current depends on the voltage the motor sees, and the motor's speed
depends on how hard the propeller resists. `Powertrain` solves the circle.

---

## AETHER Studio

One window, laid out like the engineering tools it sits next to:

| Area | What it holds |
|---|---|
| Toolstrip | SIMULATION, MODEL, HARDWARE, ANALYSIS, VIEW. Every button is also in the menu bar |
| Model Browser | the vehicle as a tree: pack, cell, ESC, motor, propeller, airframe, environment, bench |
| Centre | the block diagram, the free-body diagram, and one tab per study |
| Property Inspector | parameters of the selected block (editable), its controls, its live values |
| Scopes | four time plots, one unit each |
| Diagnostic Viewer | every warning once when it appears and once when it clears |

**The block diagram is the model, not a picture of it.** A block exists only if the simulation
uses that object, and every label on a wire is a field of the simulation record, with its unit.
Change a parameter in the inspector and the model is rebuilt from the edited spec.

The throttle is **computed, never set**. You set the conditions (payload, wind and gusts,
altitude, air temperature, drag area), and the chain finds the duty that holds the aircraft
there.

### Three vehicles on the same chain

**Multirotor** (quad, hexa or octo) holding position in wind. The free-body diagram is drawn to
scale from the same record: weight, drag, thrust and the tilt into the wind, `tilt = atan(D / W)`.

![Free-body diagram of the quadcopter in wind](docs/img/studio_forces.png)

**Fixed wing.** A multirotor asks the powertrain for **weight**. An aeroplane asks it only for
**drag**, because the wing carries the weight. The pilot holds an airspeed; the simulation turns
it into lift coefficient, drag polar (`CD = cd0 + CL^2 / (pi e AR)`), angle of attack and thrust
needed, and the chain finds the duty. The power curve is the aeroplane's signature: induced drag
falls as `1/V^2`, parasite drag rises as `V^2`, so there is a best speed.

![Pack power and drag power against airspeed](docs/img/studio_plane_power.png)

**Best endurance** and **best range** are read off that curve, with a 1.2 x stall margin. For the
demo airframe both land on 7.95 m/s in still air, the first point of the 20 point sweep above
that margin (stall 6.61 m/s). The minimum-drag speed by hand,
`V_md = sqrt(2 W / (rho S sqrt(pi e AR cd0)))`, is 8.05 m/s. Into an 8 m/s headwind best range
moves up to 13.5 m/s while best endurance stays where it was: the rule pilots are taught.

The propeller model changes with it. A static coefficient is wrong in forward flight: thrust
falls as the advance ratio `J = V / (n D)` rises. `model/propeller_table` uses **measured**
wind-tunnel tables for the APC Slow Flyer 10x7 from the
[UIUC Propeller Data Site](https://m-selig.ae.illinois.edu/props/propDB.html), unmodified, in
[`data/props/uiuc/`](data/props/uiuc). A point past the last measured J is flagged, not trusted.

**VTOL quadplane.** Four lift rotors and one cruise motor on **one pack**, flying a whole
mission: climb, transition, cruise, back-transition, descent. In the transitions both chains
draw from the pack at the same instant, so each sees the other's current and the bus sags by
the total.

![Quadplane in cruise: two chains from one pack](docs/img/studio_vtol.png)

Energy is booked per phase. On the default 2 km mission (197 s) the aircraft uses 1.70 Wh in
the climb and 2.27 Wh in the descent out of 7.62 Wh: **52 % of its energy in vertical flight**,
at about 306 W in hover against 76 W in cruise. That is the quadplane trade in one table, and
why mission planners keep the hover legs short.

Stated simplifications: climb and descent are flown at hover thrust (the static propeller has
no axial-inflow data); rotors in edgewise flow are treated as in hover; no translational lift
for the multirotor, so its thrust in wind is slightly conservative. The airframe numbers in
[`missions/`](missions) are illustrative, not measured aircraft: `cd0`, `oswald_e`, `cl_max`
and `cda_m2` are the calibration knobs.

---

## The core idea: one duty in, one operating point out

![Motor torque lines against the propeller load line](docs/img/study_operating_point.png)

**Motor torque falls with rpm. Propeller torque rises as rpm².** They cross exactly once,
and that crossing is where the shaft actually settles. Move the throttle and the motor
line shifts; the crossing slides along the load line.

rpm is therefore not an input. It is an answer.

## What the chain does across the throttle range

![Chain sweep: speed, thrust, current, bus voltage and efficiency against duty](docs/img/study_chain_sweep.png)

```
 duty     rpm   thrust    i_dc    u_dc    pack->shaft
 0.20    4237    2.54 N   1.09 A  25.13 V    78.3 %
 0.35    7108    7.16 N   4.87 A  24.88 V    82.7 %   peak
 0.40    7995    9.05 N   6.96 A  24.75 V    82.3 %
 0.60   11162   17.65 N  19.98 A  23.90 V    78.1 %
 0.80   13679   26.50 N  39.82 A  22.61 V    72.1 %
 1.00   15560   34.29 N  64.33 A  21.02 V    65.7 %
```

Two results worth noticing, neither of which was put in by hand:

**Efficiency peaks at 82.7 % near duty 0.35 and falls off both ways.** Low throttle wastes
on switching and no-load drag; high throttle wastes on `I²R` and on pack sag. The peak is
an output of the model, not an assumption in it.

**The bus collapses from 25.1 V to 21.0 V** across the sweep. That sag is what eventually
ends a flight: when even full duty cannot hold the required thrust, `duty_for_thrust`
throws `ThrustUnreachable`. That is not a solver failure, it is the controller running out
of adjustment.

Both studies above run on the fixed demo rig of the figure code, and their tab says so. The
motor map, the inverter map and the mission study run on the vehicle that is loaded.

---

## How it will be proved against hardware

**No hardware has been measured yet.** Everything in this section runs against a **virtual
bench**: an emulator whose parameters are deliberately offset from the model (k_e 2 % low,
phase resistance 5 % high, a 150 mA controller draw the model lacks). The program labels those
series as virtual bench data wherever it shows them.

The method, and the order matters more than the code:

```
1. run the model over the scenario           -> predictions
2. freeze() them to disk, refuses to overwrite
3. go to the bench and measure
4. compare()   -> PASS / FAIL per signal per point
5. summary()   -> separates systematic BIAS from random SCATTER
```

`freeze()` is the whole discipline. Once predictions carry a timestamp and a fingerprint of
the model parameters, tuning a coefficient afterwards to make the numbers agree becomes
visible. `compare()` refuses outright if the fingerprint changed.

**A failing requirement is not yet a defect.** It becomes one when you can name the
parameter that caused it:

```
systematic bias  ->  a parameter in the model is wrong
scatter          ->  the measurement is noisy, or the rig is not settling
```

![Bench campaign: predicted against measured, bias against scatter, the report](docs/img/study_bench_campaign.png)

The requirements live in [`missions/spec_1.json`](missions/spec_1.json), each with a
tolerance, a justification, and the list of parameters it can falsify. ANALYSIS > Bench
Campaign runs SPEC-1 through the whole loop. Against the offset virtual bench 20 of 40 checks
fail, and the table says which signals are off systematically (bus voltage, speed) and which
only scatter.

### Shadow run: the program takes the throttle, the model runs alongside

![Shadow run: real against simulated traces and their grades](docs/img/study_shadow_run.png)

On a drone the ESC's throttle comes from the RC receiver through the flight controller. On the
bench that wire is unplugged and the bench controller generates it instead, so the program
**is** the pilot. HARDWARE > Shadow Run plays a throttle profile into the bench and, at every
tick, runs the model on the same throttle and the same supply. Real and simulated traces are
logged side by side and graded per signal, so the result says **which** signal disagrees and
whether it is a wrong parameter (bias) or noise (scatter). In the run above it flags the
planted current offset as systematic.

The bench is either the virtual one inside the program or a real rig that speaks the wire
protocol of `hardware/protocol`, over TCP or over a serial port. The TCP path has been tested on
loopback only (`aether_studio --bench-server <port>` serves the virtual bench).

### The real bench: in preparation, nothing has spun yet

[`firmware/bench_bridge`](firmware/bench_bridge) is the firmware for an STM32F407 board that
sits between the PC and the motor: it turns the throttle command into the drive signal and
measures bus voltage, DC current and shaft speed. It has two profiles. The first bench is a
small brushed DC motor on an H-bridge driver at 5 V, measured with the STM32's own ADC, with
the speed estimated from the back-EMF. The second, for later, is a brushless motor on a hobby
ESC with an INA226 current sensor and a temperature probe. Where it stands:

| Part | State |
|---|---|
| Protocol and safety logic (arming, command timeout, ramp limits, latched trips, hard throttle limit) | plain C that runs on the chip and on the PC. The `bridge_core` test checks it 21.2 million times, including 3.2 million random steps against its invariants, for both profiles |
| AETHER Studio against that logic | the self-test runs whole shadow runs against the firmware's own code in process: keep-alive, arming, a trip, a lost sensor, Stop, Disconnect |
| Hardware drivers (timers, ADC, I2C, 1-Wire, UART, watchdog) | compiled to a 12 kB binary per profile, **never run on the board** |
| Bench v0 (brushed DC motor, driver board, 5 V source) | parts on hand, not wired yet |

The bring-up steps, the pin table and every limit with its default are in
[`docs/bench/BRIDGE.md`](docs/bench/BRIDGE.md).

Guards: the throttle is slew-limited (0.1 per tick), any fault flag or a current over the
limit stops the run, **every exit path commands throttle 0**, a throttle command that is not
a number is refused before anything is sent, and the first run on a TCP bench asks for the
safety checklist below. `duty_gain` is the knob for the ESC's throttle-to-duty map; fit it from
a no-load run first. A bench without a propeller needs a load: `model/loads` has a `Brake`
(friction plus eddy-current term), and a fan is simply a `Propeller` with the fan's
coefficients.

---

## How the C++ is verified

The Python version is the reference. Scripts in [`tests/golden`](tests/golden) run it over
scripted scenarios and write every number to JSON. The C++ tests recompute the same scenarios
and compare every value (relative tolerance 1e-6, in practice the difference is rounding).

| Layer | Values compared with the Python reference | Largest relative difference |
|---|---|---|
| `model` | 22,258 | 1.94e-16 |
| `sim` | 116,006 | 2.75e-16 |
| `hardware` | 17,733 | 2.18e-16 |
| `analysis` | 119,980 | 2.74e-16 |

A fifth test, the app self-test, drives the program without a window: it builds each vehicle,
steps it through the same code path as the timer, and checks that the values on screen equal
the values the sim layer returns when called directly. It also runs the TCP bench link against
a loopback server in both wire modes.

One deliberate deviation from the reference, marked `// safety:` in the code: in the Python a
throttle command of NaN ended as duty 1.0 on the virtual bench, and the JSON wire mode sent any
duty unchecked. The C++ refuses both.

Each of the tests can fail: for every golden file a copy with one perturbed value was run and
rejected.

The program is built and tested on Windows with MinGW g++, and the differences in the table are
from that build. On every push a CI job also builds the four libraries with GCC on Linux and
runs the golden tests there. On Linux the last digits differ more, because glibc rounds `pow`,
`sin` and `exp` differently, and all compared values stay within the 1e-6 tolerance.

Fourteen values of the model layer are counted but not compared: efficiencies beyond +-10. They
occur where a propeller windmills and the input power passes through zero, so the quotient
reaches values like -1e8 and its last digits depend on the math library. Every other field of
those operating points is compared.

---

## Build and run

Windows with [MSYS2](https://www.msys2.org) (UCRT64 environment):

```
pacman -S mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja \
          mingw-w64-ucrt-x86_64-qt6-base mingw-w64-ucrt-x86_64-qt6-svg mingw-w64-ucrt-x86_64-nlohmann-json

cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build                 # 4 golden tests, the bridge core test, the app self-test

build/app/aether_studio                # the program
build/app/aether_studio --vehicle plane
build/app/aether_studio --vehicle vtol
```

The libraries build without Qt (`-DAETHER_BUILD_APP=OFF`) and need only a C++17 compiler and
nlohmann/json, which CMake fetches if it is not installed.

To get a folder that runs on a Windows machine without MSYS2 (the exe, the Qt and runtime DLLs,
`data`, `missions`, the licence texts), and a zip of it:

```
powershell -File tools/package.ps1 -Zip
```

The script builds, runs the tests, collects every DLL the program imports, and then starts the
packaged program with a PATH that holds only the Windows folders to prove nothing is missing.

The screenshots in this README are made by the program itself:

```
powershell -File tools/make_screenshots.ps1
```

## Layout

```
model/      physics. one module per block: cell, pack, BMS, inverter, motor, propeller, powertrain.
sim/        the machinery that runs a model through time: mission, multirotor, fixed wing, VTOL.
hardware/   bench interface, virtual bench, wire protocol, shadow run. no sockets in here.
analysis/   sweeps, validation against a spec, the data behind every study.
app/        AETHER Studio (Qt 6 Widgets). draws, never computes physics.
firmware/   the bench bridge for an STM32F407. logic proven on the PC, drivers not yet run.
missions/   vehicle specs, mission profiles and the bench spec, as JSON.
data/       OCV tables and measured propeller tables. read the provenance before trusting a number.
tests/      cpp/ the tests, golden/ the reference numbers and the scripts that write them.
archive/    the Python version and its browser studio, kept as the reference.
```

Each layer is a static library that links only the layers above it in that list. Three rules
keep it from rotting:

- **Compute in the libraries, draw in the app.** No library includes a Qt header.
- **A block knows itself, never its neighbours.** A cell does not know whether it powers a
  motor or a lamp. Interactions belong to `Powertrain`.
- **Every non-trivial piece of logic leaves a runnable check behind.** Prefer invariants
  over hand-calculated values.

### On invariants

The strongest checks need no expected value at all:

```
power balance       P_in = P_out + every loss, at every operating point
coulomb round trip  take charge out, put it back, land where you started
shaft power         at the crossing, the motor's output IS the propeller's input
lossless limit      set r_ds_on and e_sw to zero, i_dc must equal duty * i_ac exactly
```

They hold for any parameter values, so one assert covers the whole operating range. In the
Python version they caught four real defects, including pack heat understated by a factor of
six and a propeller torque that was dimensionally wrong.

## Status

| Part | State |
|---|---|
| `model` | done. Rint cell with linear or measured OCV, pack, PMSM, PWM-averaged inverter, propeller (coefficients and measured tables), powertrain loops, BMS |
| `sim` | done. phased missions, multirotor in wind, fixed wing cruise and power curve, VTOL mission with two chains on one pack |
| `hardware` | done. bench interface, virtual bench, ASCII and JSON protocol, shadow run |
| `analysis` | done. motor and inverter sweeps, freeze / compare / summary, study data |
| `app` | done. live simulation of three vehicles, studies, bench campaign, shadow run, TCP bench link |
| `firmware/bench_bridge` | **in preparation.** protocol and safety logic proven on the PC, drivers compiled only, never flashed |
| validation on a real bench | **not started.** virtual bench only so far |
| thermal propagation | **not started.** temperature exists per block, not through the chain |
| Monte Carlo and sensitivity | **not started** |

## Phases

1. **Model** the chain end to end. Torque-speed demand in, currents, losses and temperature
   rise out. *Substantially done, thermal propagation outstanding.*
2. **Pre-size** from a mission profile: climb, cruise, reserve for an electric aircraft.
   Trade-offs stated explicitly, not one answer.
3. **Validate** against a real motor on the bench and quantify where the model is wrong.
4. **Automate** the characterisation: configure, sweep, log, pass/fail, report.

## Safety, not optional

- **Under 60 V DC.** No high-voltage traction setup at home.
- **Motor clamped, no propeller.** Brake or fan load only on the bench.
- LiPo charged in a fireproof bag, never unattended.
- Current sensing on the DC bus before anything spins.

## Rules for this repo

- **Never claim anything the code does not do.** This project exists to be evidence.
- Numbers in any write-up come from an actual run, not an estimate.
- Physical models keep a **calibration knob** exposed. Real hardware is not ideal.
- Deliberate simplifications carry a comment naming the ceiling, for example
  `// simplification: static coefficients, valid for hover and bench, not cruise`.

## Licence

MIT. See [LICENSE](LICENSE). AETHER Studio links Qt 6 dynamically (LGPL-3.0) and uses
nlohmann/json (MIT). The propeller tables come from the UIUC Propeller Data Site, see
[`data/props/uiuc/README.md`](data/props/uiuc/README.md).
