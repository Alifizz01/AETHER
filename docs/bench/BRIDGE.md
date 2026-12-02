# Bench bridge: STM32F407 firmware for the real motor test bench

**Status: written and built, never run on a board.** Two hardware profiles share one core: **`dcmotor`**
(the default: a brushed DC motor behind an H-bridge board, measured with the STM32's own ADC, "Bench v0" below) and **`esc`** (a
brushless motor with a hobby ESC, INA226, DS18B20). The core logic (protocol, safety supervisor,
conversions) is proven on the PC by `bridge_core` in CTest. The hardware layer (`hal/`) has only been
compiled. Nothing has been flashed, nothing has spun. Every on-board step below is marked
`NEVER EXECUTED`.

Safety rule of the owner, which this firmware exists to serve: **Low voltage only, under 60 V DC. Motor
clamped, no propeller, brake or fan load. LiPo charged in a fireproof bag and never unattended.**
**Current sensing on the DC bus before anything spins.** When in doubt the output is throttle 0.

## 1. What it is

```
AETHER Studio (PC)                        STM32F407 board                       bench
  throttle command  --- serial 115200 -->  parse, check, supervise
  telemetry         <-- serial ---------   answer per command     PA2  --- servo pulse 50 Hz --> ESC --> motor
                                                                  PB8/PB9  I2C  <-- INA226 (bus V, DC current)
                                                                  PC1      1-Wire <-- DS18B20 (motor temperature)
                                                                  PA5      edges  <-- speed sensor (IR or Hall)
```

The PC sends `SET:DUTY=<d>,U_BUS=<v>` lines. In the **esc** profile the bridge turns the duty into the servo pulse of a hobby
ESC (default 1000 us at duty 0, 2000 us at duty 1), measures bus voltage, DC current, shaft speed and
motor temperature, and answers every valid command with one telemetry line. In the **dcmotor** profile the duty is the duty cycle of a 20 kHz PWM to an H-bridge board,
the measurements come from the STM32's own ADC, the speed is estimated from the back-EMF and there is no temperature sensor (the diagram below is the esc profile; the dcmotor diagram is in "Bench v0"). It does the same job for
the real bench that `serve_request` in `hardware/src/wire.cpp` does for the virtual one.

Layout of `firmware/bench_bridge/`:

| Folder or file | What |
|---|---|
| `core/` | plain C99, no hardware: `proto.c` (framer, decoder, formatter), `supervisor.c` (state machine), `conv.c` (conversions, defaults), `bridge.c` (one tick of the whole bridge, used by `main.c` and by the PC simulation). Built for the PC and for the chip. The PC library is the CMake target `aether_bridge_core`, defined whenever the top level is configured. |
| `hal/` | register level drivers for the STM32F407: clock, SysTick, UART, speed capture, watchdog, and per profile: `hal_pwm.c`, `hal_i2c.c`, `hal_onewire.c` (esc) or `hal_dcmotor.c` (dcmotor: PWM, output pins, ADC sampling) |
| `profile.h` | the profile of the build (`BR_FW_ESC` or `BR_FW_DCMOTOR`, chosen by `build.ps1 -Profile`) and the ADC sampling constants of the DC profile |
| `pins.h` | every pin of the bridge, one block per signal and per profile. Nothing else names a pin. |
| `main.c`, `startup.c`, `link.ld` | 10 ms control loop, vector table, memory map |
| `build.ps1`, `flash.ps1` | build to `%USERPROFILE%\build\aether\bridge` (`-Profile dcmotor` default or `esc`, `-Driver` for the DC profile), flash (guarded) |
| `CMakeLists.txt` | builds only the core, for the PC tests |

## 2. Protocol

ASCII, one line per frame, `\n` at the end (`\r\n` is accepted). Identical to `hardware/src/protocol.cpp`.

```
command    SET:DUTY=<number>[,U_BUS=<number>]\n
telemetry  TLM:U_BUS=<%.2f>,I_DC=<%.3f>,RPM=<%.1f>,TEMP_C=<%.1f>,STATUS=<int>\n
```

`<number>` is digits with at most one dot, no sign, no exponent. `U_BUS` is the supply voltage the PC
believes it is using; the bridge reads it and ignores it (the supply is set by hand on the bench).
The telemetry U_BUS is the voltage measured by the INA226.

Example 1, normal. The PC arms, then asks for 10 % (the numbers in the answers are examples written
by hand to show the format, not measurements):

```
PC     SET:DUTY=0.0000,U_BUS=12.00
bridge TLM:U_BUS=11.98,I_DC=0.021,RPM=0.0,TEMP_C=24.5,STATUS=0
         (repeat duty 0 for at least 1 s: arming; then the output may rise)
PC     SET:DUTY=0.1000,U_BUS=12.00
bridge TLM:U_BUS=11.91,I_DC=0.480,RPM=1020.0,TEMP_C=24.6,STATUS=0
```

Example 2, a trip. The current limit (default 4 A) is exceeded, the throttle ramps to 0 and the bit is reported:

```
PC     SET:DUTY=0.2000,U_BUS=12.00
bridge TLM:U_BUS=11.20,I_DC=4.512,RPM=2310.0,TEMP_C=41.0,STATUS=1
PC     SET:DUTY=0.2000,U_BUS=12.00
bridge TLM:U_BUS=12.00,I_DC=0.020,RPM=1500.0,TEMP_C=41.0,STATUS=1
         (latched: still 1 although the current is gone; the PC side stops on any non-zero status)
PC     SET:DUTY=0.0000,U_BUS=12.00          (a fresh duty 0 command re-arms, once the cause is gone)
bridge TLM:U_BUS=12.00,I_DC=0.020,RPM=900.0,TEMP_C=41.0,STATUS=0
```

Rules of the line reader (`br_rx_feed`):

- A line is at most **64 bytes** (without the newline). A longer line is skipped to its newline, counted, never executed.
  The C++ library has no such limit: this is the one deliberate difference.
- A malformed line is dropped and counted, and **gets no answer** (the PC server closes the connection in that case).
- A line that decodes but has a duty outside 0..1 (`SET:DUTY=1.5`), or a negative or huge U_BUS, is dropped like a malformed one.
  The C++ decoder accepts such a line, the bridge does not.
- Empty lines are skipped silently. Non-ASCII bytes, NUL and line errors of the UART reject the line.
- Telemetry never carries a negative U_BUS or RPM (the PC decoder would reject them): `main.c` clamps both at 0.

Timing: one answer per valid command, sent after the next 10 ms control tick (so within about 10 ms).

**Open point for the PC side:** the shadow run default is `dt = 0.5 s` per tick (`hardware/include/aether/shadow.hpp`) and the
default command timeout of the bridge is 500 ms. A command that arrives 500 ms after the last one is
still in time, any later one is not. Use a `dt` clearly below 0.5 s (0.2 s for example) or raise
`cmd_timeout_ms`. The first command of a run must be duty exactly 0, and the PC must keep sending duty 0
for at least `arm_hold_ms` (1 s) before it asks for more, otherwise the bridge answers with STATUS 256
and the PC stops. This is not tested against the Qt program.

## 3. Status word

`STATUS` is one integer. **0 means running normally.** The PC side stops on any non-zero value, so every bit is a stop.

| Value | Name | Meaning |
|---|---|---|
| 1 | OVERCURRENT | the absolute DC current is above `i_max_a` (a regeneration current counts, and so does a nan) |
| 2 | OVERVOLTAGE | bus voltage above `v_max_v` |
| 4 | UNDERVOLTAGE | bus voltage below `v_min_v` while a throttle is applied (a dead bus at rest is not a fault) |
| 8 | OVERTEMP | motor temperature above `temp_max_c` |
| 16 | SENSOR_POWER | the INA226 read failed `sensor_fail_ticks` times in a row, or it does not identify as an INA226 |
| 32 | SENSOR_TEMP | the DS18B20 has no reading younger than `temp_stale_ms` (also right after reset) |
| 64 | OVERSPEED | speed above `rpm_max` |
| 128 | LINK_TIMEOUT | no command for `cmd_timeout_ms` while running: throttle ramped down, bridge disarmed |
| 256 | NOT_ARMED | a command with duty above 0 arrived while the bridge is not running (disarmed or still in the arming hold) |
| 512 | WDG_RESET | the last reset was the independent watchdog |
| 1024 | DUTY_LIMITED | the bridge is RUNNING and the last valid command asks for more than `duty_max`: the output is held at `duty_max`, the PC would compare its model with a throttle the motor never got |

Bits 1 to 64 are trip causes: **latched** (they stay in the status although the cause is gone) until a fresh
arming command (duty exactly 0) arrives after every cause is gone. Bits 128 to 512 are information and
clear with the next arming command. Bit 1024 is information that is **not latched**: it is set exactly while the state is RUNNING and the last valid
command exceeds `duty_max` (state stays RUNNING, nothing latches), and clears with the next command within the limit. A command exactly at
`duty_max` is not limited. The PC side stops a run on it, as on any non-zero status. Values add up: 48 means INA226 and DS18B20 both missing.

In the **dcmotor** profile bit 16 (SENSOR_POWER) means the ADC failed (a time out in any conversion, or no sample in the tick); bits 8 and 32 never occur, because `temp_sensor_present` is 0 there.

## 4. State machine

```
DISARMED  after reset or a lost link. Output 0 (ramps down if it was above 0).
ARMING    a new command with duty exactly 0, nothing wrong, output already 0. Output 0 for arm_hold_ms.
RUNNING   output follows the command: capped at duty_max, rises by at most rise_step per tick,
          falls by at most fall_step per tick.
TRIPPED   any cause active. Latched. Output falls by fall_step_trip per tick (the fastest allowed ramp, never an instant step).

any state       --cause-->                              TRIPPED
DISARMED/TRIPPED --new duty-0 command, no cause, out 0--> ARMING
ARMING          --arm_hold_ms elapsed-->                RUNNING        (command stale: DISARMED)
RUNNING         --command older than cmd_timeout_ms-->  DISARMED       (status bit 128)
```

Other rules: after reset the output is throttle 0 and stays 0 until duty 0 has been received. The sensors must be
healthy to arm, so with a sensor missing the bridge sits in TRIPPED. A single INA226 failure (below `sensor_fail_ticks`)
does not trip but also stops the throttle from rising during that tick. Every comparison is written
so that a nan trips instead of passing.

Safety paths outside the supervisor (all in `hal/`, none of them has run):

- The **PWM timer is started by the first instruction block of `Reset_Handler`**, before RAM is initialised, at the
  1000 us pulse. After a watchdog reset the ESC sees throttle 0 at once.
- The **independent watchdog** (about 200 ms, LSI is 17 to 47 kHz so 136 to 376 ms) is kicked only at the end of a complete loop iteration.
- A **dead man switch** in the 1 kHz SysTick interrupt writes the 1000 us pulse if the main loop has not reported in for 50 ms,
  and stops the watchdog kicks, so the chip resets. This covers a hung main loop that would otherwise leave the last pulse running until the watchdog bites.
- Every I2C wait has a 1 ms time out. The 1-Wire conversion is spread over loop iterations (at most about 2 ms per step).
- **dcmotor profile:** the first instruction block of `Reset_Handler` drives PA2, PB12, PB13 and PB14 low as plain outputs (motor undriven, in every driver family).
  The pins carry the running levels and the PWM **only while the state is RUNNING**: a trip, a disarm, a link time out, the dead man switch (it drives all four low) and a watchdog reset all leave the motor undriven in the same tick,
  without waiting for the reported output to ramp down. ADC waits time out after about 100 us and stop the sampling for good.

## 5. Configuration (the calibration knobs)

All in `br_config` (`core/bridge_core.h`), defaults in `br_config_default()` (esc profile, the table below) and `br_config_default_dcmotor()` (dcmotor profile:
its own limits and the new knobs are in "Bench v0", `core/conv.c`). The defaults are **conservative
guesses, not measurements**. Change them in `conv.c` and rebuild.

| Field | Default | Unit | Meaning |
|---|---|---|---|
| `i_max_a` | 4.0 | A | trip above this absolute current |
| `v_max_v` | 13.0 | V | trip above this bus voltage (3S is 12.6 V full) |
| `v_min_v` | 9.0 | V | trip below this while the throttle is applied (3S ESC cutoff in its manual) |
| `temp_max_c` | 80.0 | degC | trip above this motor temperature (winding limit of the motor not known) |
| `rpm_max` | 8000 | rpm | trip above this (ideal free speed 920 x 12 = 11040 rpm, computed, not measured) |
| `sensor_fail_ticks` | 3 | ticks of 10 ms | consecutive INA226 failures before the trip |
| `temp_stale_ms` | 3000 | ms | DS18B20 reading age that counts as a sensor failure |
| `duty_max` | 0.30 | duty | hard maximum, no command can exceed it (also caps the pulse at 1300 us) |
| `rise_step` | 0.005 | duty per tick | largest rise per 10 ms tick: 0 to 0.3 takes 0.6 s |
| `fall_step` | 0.010 | duty per tick | normal ramp-down: 0.3 to 0 takes 0.3 s |
| `fall_step_trip` | 0.050 | duty per tick | ramp-down after a trip, the fastest allowed: 0.3 to 0 takes 60 ms. Check the regeneration spike |
| `cmd_timeout_ms` | 500 | ms | a command older than this forces throttle 0 |
| `arm_hold_ms` | 1000 | ms | output stays 0 after the arming command |
| `pulse_min_us` | 1000 | us | pulse width of duty 0 (ESC calibration) |
| `pulse_max_us` | 2000 | us | pulse width of duty 1 (ESC calibration) |
| `shunt_ohm` | 0.002 | ohm | INA226 shunt of the planned module |
| `marks_per_rev` | 1 | marks per rev | speed sensor marks on the bell |
| `counts_per_s` | 16 000 000 | Hz | capture timer clock, equals the CPU clock on HSI |
| `speed_timeout_s` | 0.5 | s | no edge for this long reads 0 rpm (so below 120 rpm with one mark reads 0) |
| `speed_filter_alpha` | 0.3 | 0..1 | weight of a new speed sample (1 = no filter) |
| `speed_glitch_rpm` | 30000 | rpm | an edge that would mean a faster speed is ignored as noise |

The control tick is 10 ms and fixed (`CONTROL_PERIOD_MS` in `main.c`); the `*_step` fields are per tick.
Not configurable by the PC. `build.ps1 -Calibration` raises `duty_max` to 1.0 and sets `v_min_v` to 0 for the ESC calibration only (step 8).

Simplifications with a ceiling: speed is held between edges (a stopping motor reads high until the 0.5 s time out); the INA226 runs in its
power-on configuration (1.1 ms conversions, no averaging); the speed sensor has no stall detection; the I2C has no bus clear for a slave that holds SDA low.

## Bench v0: brushed DC motor from parts on hand

**Status: NEVER EXECUTED on a board.** Everything here compiles and the logic (conversions, limits, output pin levels, tick) is
proven on the PC by `bridge_core`. No pin, no register, no timing of this profile has ever run on the chip.

The owner does not order the brushless set for the first bench. This profile (`build.ps1 -Profile dcmotor`, the default) runs a
small brushed DC motor behind an H-bridge board and measures with the STM32's own ADC. The protocol, the supervisor, the
status word, the tick function, the watchdog and the serial link are the same as in the brushless profile. What changes: the
output stage (a PWM whose duty cycle is the throttle, plus three static pins), the measurements (no INA226, no DS18B20, no speed sensor),
the speed (an estimate from the back-EMF) and the limits (5 to 6 V).

### What is needed

| Part | Notes |
|---|---|
| the STM32F407 board, ST-Link V2, USB-to-TTL adapter | as before. The adapter must be **3.3 V** logic: check it |
| a driver board | chip not identified yet: an H-bridge of the L298N, TB6612, DRV8833 or L9110 kind. Read the print on the chip |
| a small brushed DC motor with two wires | held in the hand or clamped, no load, no propeller, no fan |
| 5 V from a USB power bank, or about 6 V from four AA cells | **never the PC's USB port for the motor**. Four fresh alkaline cells are about 6.0 to 6.4 V |
| resistors | 4 x 10 kOhm (pull-downs), the two dividers (20 kOhm over 10 kOhm, twice), 2 x 10 kOhm for the 3.3 V test, the shunt |
| capacitors up to 0.1 uF | 100 nF across the driver supply pins, 100 nF from the bus divider midpoint to ground |
| logic analyzer, multimeter, a few jumper wires | |

Nothing has to be ordered if a suitable shunt is among the resistors.

**The shunt.** A low-side resistor between the driver's ground and the supply's ground. The firmware default is **1.0 ohm**
(`shunt_ohm`), good for a motor current limit of 0.3 A (default `i_max_a`). Two things decide the value:

```
ground shift   U_shift = I_max * R_shunt            keep U_shift <= about 0.3 V (see "What the shunt does to the ground")
heat           P = I_max^2 * R_shunt                choose parts whose rating adds up to at least 3 x P (my rule of thumb, not a datasheet value)
resolution     one ADC count = 3.3 V / 4095 / R     0.8 mA per count at 1 ohm, 2.7 mA at 0.3 ohm
```

For a motor that draws 0.2 to 1 A at its limit:

| Wanted limit I_max | R_shunt = 0.3 V / I_max | Combine from common values | P at the limit |
|---|---|---|---|
| 0.2 A | 1.5 ohm | 1 x 1.5 ohm, or 2 x 3.3 ohm in parallel = 1.65 ohm | 0.06 W |
| 0.3 A | 1.0 ohm (default) | 1 x 1 ohm, or **10 x 10 ohm in parallel**, or 5 x 4.7 ohm in parallel = 0.94 ohm | 0.09 W |
| 0.5 A | 0.6 ohm | 2 x 1.2 ohm in parallel, or 6 x 3.3 ohm in parallel = 0.55 ohm | 0.15 W |
| 1.0 A | 0.3 ohm | 3 x 1 ohm in parallel = 0.33 ohm, or 10 x 3.3 ohm in parallel = 0.33 ohm | 0.3 W (1 W of parts in total) |

N equal resistors in parallel give R / N and N times the power rating of one. Example: ten 10 ohm, 0.25 W resistors in parallel are 1.0 ohm, 2.5 W,
and each one carries a tenth of the current. After building the shunt **measure it with the multimeter and set `shunt_ohm` to the measured value**
(and `i_max_a` to what you want, not above 0.3 V / R). Resistor tolerance (often 5 %) is the reason.

### What the shunt does to the ground

```
supply minus ----+---- MCU GND (board, adapter, ST-Link, bus and motor dividers)
                 |
              [R_shunt]
                 |
                 +---- driver GND  ----> PB1 (current: this voltage relative to the MCU GND is I * R)
```

- **The MCU ground must be on the supply side of the shunt** (the end that goes to the supply minus). Then the ADC sees +I * R on PB1, single sided, no amplifier.
  On the other side of the shunt only the driver GND pin sits. **The driver GND must reach the supply minus only through the shunt**, never through a second wire.
- The driver's ground is therefore **I * R above** the MCU ground. The driver's logic inputs are referenced to its own ground: a high from the MCU (3.3 V) looks
  like 3.3 V - I * R to it, and a low (0 V) looks like **-I * R, below the driver's ground**. Most inputs tolerate only a few tenths of a volt below ground (limit from the driver
  datasheet: check it). That is the reason for the rule I * R <= about 0.3 V at the current limit. It is also the reason for the 10 kOhm pull-downs: they go to the **driver GND**.
- The bus voltage divider is referenced to the MCU ground and sits on the supply side: it reads the true supply voltage. The voltage across the driver and the motor is U_bus - I * R.
- The motor terminal divider is also referenced to the MCU ground. It is sampled near the end of the off-time, when the driver coasts and the current through the shunt is about 0,
  so the ground shift is about 0 there. While the motor is driven the same divider would read too high by I * R.

### How the firmware samples (all values are guesses until seen on the board)

```
timer period 50 us (20 kHz)
|<------------- on-time (duty x 50 us) ------------>|<----------- off-time, driver coasts ----------->|
 update event: ADC current (PB1), then bus (PB0)                    compare 1, 6 us before the end: ADC motor terminal (PC0)
```

- One interrupt of the PWM timer (TIM5) does it. One PWM period in four is sampled (`DC_ADC_EVERY_N_PERIODS` in `profile.h`): about 50 samples per 10 ms tick, averaged by the core. The CPU load of the interrupt is about 15 % by my estimate from cycle counts, never measured.
- **Current and bus voltage** are valid at duty 0 (the current should read about 0) and from `on_duty_min` (default 0.15, on-time 7.5 us) up. Between 0 and `on_duty_min` the on-time is
  shorter than the two conversions: the last values are **held**. Ceiling: in that duty range the current is not measured, the limit there is only the duty itself.
- **Back-EMF** (the motor terminal voltage) is valid up to `emf_duty_max` (default 0.70, off-time 15 us). Above it the last value is kept and `emf_valid` is 0 inside the firmware. The reported rpm then keeps its last value too.
  The default `duty_max` of 0.5 stays below it.
- With both driver outputs high-impedance in the off-time, the other motor terminal is clamped by a body diode one diode drop below ground, so the terminal voltage reads **EMF minus about one diode drop**.
  `emf_offset_v` is the knob for it (default 0, find it on the bench: step 21).
- Every ADC wait has a time out (about 100 us). One time out stops the sampling for good until reset, and the bridge sees no samples: **SENSOR_POWER (16)** and a trip after `sensor_fail_ticks`.

### Speed without a sensor: an estimate

```
rpm = (U_motor_terminal / k_e) * 60 / (2 pi)          k_e in V s/rad   (also called the voltage constant)
```

**This is an ESTIMATE, not a measurement of speed.** It is only as good as `k_e`, and `k_e` is a parameter the PC model contains as well. If the same number
is used on both sides, a model-against-bench comparison of rpm is circular: it agrees by construction. The bridge reports **rpm 0 until `ke_v_s_per_rad` is set to a non-zero value**
(default 0.0, "not set"): no invented speed leaves the chip. There is no measured `k_e` for the owner's motor anywhere in this repo.

How `k_e` can be found independently, later:

1. **A real speed sensor** on PA5 (the capture input stays available in this profile: set `speed_source` to `BR_SPEED_EDGES`, with a mark or magnet and an IR or Hall sensor). Spin the motor at a steady duty, read the terminal voltage (step 21) and the edge rpm, then `k_e = U / omega` with `omega = rpm * 2 pi / 60`.
2. **The logic analyzer and a home-made mark**: a strip of foil on the shaft and a wire that touches it once per turn closes a contact: the analyzer measures the period. Same formula.
3. **A camera**: film a marked shaft in slow motion and count frames per turn. Same formula.

Do it at two or three duty values: the points must fall on a line through the origin; an offset means the diode drop (`emf_offset_v`) or the driver's own losses.

### Temperature: no sensor

`temp_sensor_present` is 0 in this profile. The temperature limit and the temperature sensor failure (bits 8 and 32) are **not armed**, and the telemetry line carries a fixed value in TEMP_C:

```
BR_TEMP_NONE_C = -999.0        the line reads  TLM:U_BUS=4.95,I_DC=0.081,RPM=0.0,TEMP_C=-999.0,STATUS=0
```

The existing PC decoder (`aether::decode_ascii_telemetry`) accepts any number of digits, dots and minus signs in TEMP_C, so `-999.0` parses; it is below absolute zero (-273.15 degC), so it can never be a reading.
**The PC program shows "--" for it.** The PC test `test_temperature_none_value` shows that the unchanged decoder accepts the line.

### Driver table (how each driver family is wired to the four outputs)

The firmware has four outputs: **PWM** (PA2), **DIR1** (PB12), **DIR2** (PB13), **EN** (PB14). Each of DIR1, DIR2, EN has a resting level (0 in every family) and a running level.
The PWM pin is a plain output held low whenever the bridge is not RUNNING. **Choose the family with `build.ps1 -Driver drv8833|l9110|l298n|tb6612`.**
All of the rows below are from my memory of the datasheets, **not re-read, to be confirmed on the board**.

| Family | PWM (PA2) to | DIR1 (PB12) to, running level | DIR2 (PB13) to, running level | EN (PB14) to, running level | What "PWM low" does | Row status |
|---|---|---|---|---|---|---|
| DRV8833 (`drv8833`) | xIN1 | xIN2, low | not used | nSLEEP, high | both inputs low: outputs high-impedance, **coast** (fast decay) | to be confirmed on the board |
| L9110 / L9110S (`l9110`) | A-IA | A-IB, low | not used | not used | both inputs low: outputs off, **coast** ("stop") | to be confirmed on the board |
| L298N board (`l298n`), **ENA jumper removed** | ENA | IN1, high | IN2, low | not used | enable low: outputs off, **coast** (free running stop) | to be confirmed on the board |
| TB6612FNG board (`tb6612`), coast style | AIN1 | AIN2, low | PWMA, high | STBY, high | AIN1 = AIN2 = low with PWMA high: outputs off, **coast** ("stop") | to be confirmed on the board |

Why "coast" matters: **the back-EMF can only be read while the driver lets the motor coast.** With a brake in the off-time the motor terminals are shorted and the terminal voltage is about 0.

- **L298N with the ENA jumper left on**: EN is always high. PWM on IN1 with IN2 low then gives IN1 = IN2 = low with enable high, which the datasheet calls a fast motor stop: a **brake**. There is no preset for that; remove the jumper.
- **TB6612 with PWM on the PWMA pin** and AIN1 high, AIN2 low (the usual wiring): PWM low gives a **short brake**. Use the coast style of the table instead (PWM on AIN1).
- **DRV8833 / L9110**: PWM on one input, the other input held low. The PWM pin is always the one that makes OUT1 high when forward.
- Add a **10 kOhm pull-down from every driver input to the driver GND**: at power-up and during a reset the STM32 pins float and the drivers must stay undriven. The firmware drives all four pins low as the first thing after reset (and again on every trip, disarm, time out and after a watchdog reset).
- A motor driver board may have its own logic supply selector or regulator (L298N boards: a 5 V regulator that needs about 7 V in, a jumper to disable it). With 5 V or 6 V supply, disable the board's regulator and feed the logic from the supply instead, if the board allows it (check the board's own marking).
- Voltage drop of the driver: a bipolar bridge (L298N) drops about 2 V per side (my memory): on 5 V the motor may get only about 2 V. MOSFET bridges (TB6612, DRV8833) drop little.
- The motor terminal divider (PC0) goes to **OUT1**, the output that is high in the forward direction (xOUT1, AO1, OUT1). Then the back-EMF of a motor turning forward is positive at that terminal.

### Wiring

Pin numbers are the ones of `pins.h`. **Every pin is confirmed electrically on the board** (steps 6 to 13), never by the printed labels: the labels of this board are unreliable.
The LQFP100 pin number is given as a help for a continuity check with the multimeter (from memory of the datasheet: verify).

| Signal | MCU pin (LQFP100 no.) | Connects to |
|---|---|---|
| PWM to the driver | PA2 (25), TIM5_CH3 AF2 | driver PWM input per the driver table, plus 10 kOhm to driver GND |
| DIR1 | PB12 (51) | per the driver table, plus 10 kOhm to driver GND |
| DIR2 | PB13 (52) | per the driver table, plus 10 kOhm to driver GND |
| EN | PB14 (53) | per the driver table, plus 10 kOhm to driver GND |
| Bus voltage | PB0 (35), ADC channel 8 | midpoint of 20 kOhm (to supply plus) over 10 kOhm (to MCU GND). 100 nF from the midpoint to MCU GND |
| Motor current | PB1 (36), ADC channel 9 | the driver-GND end of the shunt (I * R above the MCU GND) |
| Motor terminal voltage | PC0 (15), ADC channel 10 | midpoint of 20 kOhm (to OUT1) over 10 kOhm (to MCU GND). No capacitor here |
| Serial TX | PB10 (47) | RX of the USB-to-TTL adapter |
| Serial RX | PB11 (48) | TX of the USB-to-TTL adapter |
| Status LED (optional) | PA6 (31) | external LED with 1 kOhm to GND |
| Speed sensor (optional, not on hand) | PA5 (30), TIM2_CH1 AF1 | sensor output. Set `speed_source = BR_SPEED_EDGES` |
| MCU GND | GND | supply minus, shunt (supply side), adapter GND, both dividers |
| Driver GND | | the other end of the shunt only |

The ADC channel numbers and the alternate function numbers are from memory (verify against RM0090 and the datasheet). The 3.3 V of the board is the ADC reference (VDDA): measure it
with the multimeter and set `vref_v` if it is not 3.300.

```
 supply +  ----+---------------------------------------+---------------------------+
 (5 V bank     |                                       |                           |
  or 4 x AA) [20k]                                  driver VM                      |
               |                                  +----+---------------------+     |
               +----> PB0 (bus voltage)           |  DRIVER BOARD            |  [100 nF across VM/GND]
               |                                  |                          |
 [100 nF]    [10k]           PA2  -------[10k to driver GND]----> PWM input   |
               |             PB12 -------[10k to driver GND]----> DIR1 input  |
 supply - --+--+             PB13 -------[10k to driver GND]----> DIR2 input  |
 = MCU GND  |                PB14 -------[10k to driver GND]----> EN input    |
            |                                                                |
            |                                    OUT1 --+----------+         |
            |                                           |          |         |
            |                                           |        ( M )       |
            |                                           |          |         |
            |                                    OUT2 --+----------+         |
            |                                                                |
            |                                   driver GND                   |
            |                                  +----+-----------------------+
            |                                       |
            |                                       +----> PB1 (current: the voltage over the shunt)
            |                                       |
            +-----------[ R_shunt, 1 ohm ]----------+

  motor terminal voltage:   OUT1 --[20k]--+--> PC0 (back-EMF)
                                          |
                                        [10k]
                                          |
                                       MCU GND
  MCU GND also goes to: adapter GND, ST-Link GND. The MCU is powered from the USB-C cable, not from the supply.
```

Full scale of the dividers: 3.3 V x 3 = 9.9 V, so the over-voltage limit of 7.5 V can be seen. The source resistance of a 20k/10k divider is 6.7 kOhm; the sample times are chosen for that
(`profile.h`: guessed, to be checked on the board).

### Limits for a 5 V or 6 V bench (defaults of `br_config_default_dcmotor`)

**All of these are guesses to be tuned, not measurements.**

| Knob | DC default | Unit | Why |
|---|---|---|---|
| `i_max_a` | 0.3 | A | I * R_shunt = 0.3 V at the limit (ground shift rule). A small toy motor runs free at roughly 0.1 to 0.3 A (my estimate). Raise it only together with a smaller shunt |
| `v_max_v` | 7.5 | V | fresh 4 x AA is about 6.4 V; a USB power bank 5.0 to 5.3 V; the divider can see up to 9.9 V |
| `v_min_v` | 4.0 | V | only while a throttle is applied; a loaded power bank or tired cells sag to about 4.5 V |
| `rpm_max` | 20000 | rpm | a guess for a small motor; only meaningful once `ke_v_s_per_rad` is set |
| `duty_max` | 0.50 | duty | first runs at half of the supply voltage at most |
| `rise_step` | 0.005 | duty per tick | 0 to 0.5 in 1 s |
| `fall_step` | 0.010 | duty per tick | 0.5 to 0 in 0.5 s |
| `fall_step_trip` | 0.050 | duty per tick | **the DC output is undriven at the same tick on a trip, a disarm or a time out**: the ramp only paces the reported output (a brushed motor with a coasting driver has no regeneration problem like an ESC) |
| `pwm_hz` | 20000 | Hz | 50 us period. Lower it if the driver heats or if the off-time is too short to sample |
| `shunt_ohm` | 1.0 | ohm | measure the real resistor and set it |
| `vref_v` | 3.3 | V | measure the 3V3 pin |
| `bus_divider`, `emf_divider` | 3.0, 3.0 | ratio | (R1 + R2) / R2 of each divider: set the measured ratio |
| `bus_offset_v`, `i_offset_v`, `emf_offset_v` | 0, 0, 0 | V | zero corrections: the current offset is the ADC voltage at 0 A, the EMF offset is added after the divider (diode drop) |
| `emf_duty_max` | 0.70 | duty | above it the back-EMF is held and flagged invalid |
| `on_duty_min` | 0.15 | duty | below it (and above 0) the current and bus voltage are held |
| `ke_v_s_per_rad` | 0.0 (not set) | V s/rad | rpm reads 0 until set |
| `speed_source` | back-EMF | | `BR_SPEED_NONE`, `BR_SPEED_EDGES`, `BR_SPEED_BACKEMF` |
| `temp_sensor_present` | 0 | | 1 only with a DS18B20 |
| `i_report_scaled` | 0 | | 0: I_DC is the motor current in the on-time. 1: duty times that (the DC bus average, what the PC model predicts) |

All the other knobs (`cmd_timeout_ms` 500, `arm_hold_ms` 1000, `sensor_fail_ticks` 3) are as in the brushless table.
Knobs are changed in `br_config_default_dcmotor()` (`core/conv.c`) and rebuilt.

### Bring-up checklist, bench v0

**Every step from 2 on has NEVER BEEN EXECUTED.** One physical action per step, one thing to observe. Stop at the first step that does not match.
Rules of the owner: low voltage only (here under 7.5 V); motor clamped or held, no propeller, brake or fan load; never leave a charged battery unattended.
The supply (power bank or AA cells) stays **disconnected** until step 17. Pins are confirmed by what they do in the steps below; if a step shows nothing, move the wire to the
next candidate hole, note which hole it was, and change `pins.h`.

**1. Build, on the PC.** Run `powershell -ExecutionPolicy Bypass -File firmware\bench_bridge\build.ps1` (add `-Driver l298n`, `tb6612` or `l9110` if the driver chip says so).
Observe: `vector table check: ok` and no warning line. (Executed on the PC: compile only.)

**2. Flash.** Board on USB-C, ST-Link on PA13 and PA14, nothing else connected. Run `flash.ps1 -IUnderstandThisFlashesTheBoard`. Observe: the programmer reports a successful download and verify. If not: SWD wiring or power.

**3. Check the adapter level.** Multimeter between the adapter's TX pin and its GND, adapter plugged into the PC. Observe: about 3.3 V. If it reads 5 V: do not connect it to the board; use a 3.3 V adapter or a level shifter.

**4. Connect the serial link.** Adapter TX to PB11, adapter RX to PB10, adapter GND to the board GND. Open a terminal at 115200 8N1, line ending LF, send `SET:DUTY=0.0000,U_BUS=5.00`.
Observe: one line comes back, starting `TLM:U_BUS=` and containing `TEMP_C=-999.0` (the no-sensor value). The other numbers and STATUS may be random now: the ADC inputs float.
If nothing comes back: swap TX and RX, check GND, check the baud rate on the analyzer (PB10 shows the real bit time).

**5. Send garbage.** Send `hello` and a newline. Observe: no answer.

**6. Rest levels.** Logic analyzer channels on PA2, PB12, PB13, PB14, trigger on any edge, then press the board's reset button. Observe: all four lines flat low, no pulses.
If one is not low: that hole is not the pin (or the board pulls it up): find the right hole.

**7. Tie the current input to ground.** Jumper from PB1 to GND. Send `SET:DUTY=0.0000,U_BUS=5.00`. Observe: `I_DC=0.000` (a few mA of offset at most; more means the `i_offset_v` knob or a wrong pin).

**8. Tie the back-EMF input to ground.** Jumper from PC0 to GND. Send the same line. Observe: `RPM=0.0`, whatever happens (it is 0 anyway until `k_e` is set).

**9. Known voltage on the bus input.** Two 10 kOhm resistors in series between 3V3 and GND; their midpoint (1.65 V) to PB0. Send the line. Observe: `U_BUS` about **4.95** (1.65 V x 3, computed). A different value that is steady
means `vref_v` or the divider knob; a reading that wanders means a wrong pin.

**10. Arm.** With the three test wires still on, send `SET:DUTY=0.0000,U_BUS=5.00` every 100 ms for 2 s (AETHER Studio's bench connection, or a terminal macro). Observe: STATUS stays **0**, the LED (if wired) blinks medium then stays on, and PB14 goes high after about 1 s (the arming hold) with the DRV8833 build.
If STATUS is not 0: read it with the table in section 3 of this document. Overcurrent (1) means PB1 is not at ground.

**11. First PWM.** Analyzer still on PA2, send duty 0.2 about every 100 ms for 2 s. Observe on PA2: a pulse train of **50 us period** and a high time of **10 us** (duty 0.2), reached after about 0.4 s (the rise limit: 0.005 per 10 ms tick).
If the pin stays low: not the PWM pin, or the state is not RUNNING (read STATUS).

**12. Stop the commands.** Stop sending. Observe: after about 0.5 s the PWM on PA2 stops and the line is low, and PB14 is low again.

**13. The cap.** Send duty 0.9 about every 100 ms. Observe: PWM stops growing at a high time of **25 us** (duty 0.5, the `duty_max`), and STATUS is **1024** (the commanded duty is above the limit). Stop sending.

**14. Remove the test wires.** Take the jumpers and the 3V3 divider off PB1, PC0 and PB0. Observe: the multimeter between the PB1 hole and GND shows an open circuit (same for PC0 and PB0).

**15. Build the shunt and the ground.** Solder or twist the shunt. Multimeter on resistance between the two ends of the shunt. Observe: the value you wanted (1.0 ohm for 0.3 A). Write the measured value into `shunt_ohm`.
Then wire: MCU GND to the supply-minus end, **driver GND to the other end only**. Observe with the multimeter on resistance: driver GND to MCU GND reads the same resistance as the shunt (so there is no second path).

**16. Dividers and shunt tap.** Wire the bus divider (PB0), the motor divider to **OUT1** (PC0), and PB1 to the driver-GND end of the shunt. Driver inputs and 10 kOhm pull-downs wired as in the driver table. **Motor not connected. Supply not connected.**
Observe: send the line: `U_BUS=0.00`, `I_DC=0.000`.

**17. Connect the supply.** Power bank (or AA cells) to the driver's supply pins and the bus divider; the motor is still not connected. Observe: `U_BUS` agrees with the multimeter on the supply within about 0.1 V (else adjust `bus_divider`, `vref_v`). (A power bank may switch itself off at a very small load; if `U_BUS` falls to 0 after a few seconds, that is the bank, not the firmware.)
Also observe `I_DC` about 0.000: the driver idle current over the shunt (if it reads a steady value, set `i_offset_v` to that voltage over the shunt).

**18. Arm with the driver connected, motor off.** Arm as in step 10, then duty 0.2. Observe on the OUT1 pin with the analyzer (its input accepts 5 V logic; check): PWM at 20 kHz, 20 % high.
If OUT1 shows no pulses: wrong driver family (`-Driver`), wrong wiring in the driver table, or the board has a jumper (L298N ENA).

**19. Connect the motor.** Supply off (power bank unplugged). Connect the motor to OUT1 and OUT2, hold the motor in your hand (clamped is better), nothing on the shaft. Observe: nothing, check that nothing is touching the shaft.

**20. First movement at the lowest duty.** Plug the supply in. Arm, send duty 0.05, then raise by 0.02 about every 5 s. Observe: the shaft starts to turn at some duty; **write that duty down**. `I_DC` is positive and below 0.3 A, STATUS 0.
Stop at once (unplug the supply) for: any STATUS you did not expect, a smell, noise, the driver chip hot to the touch.

**21. Read the motor terminal voltage.** Set `ke_v_s_per_rad` to **0.95493** in `br_config_default_dcmotor()`, rebuild, flash, and turn the motor by hand with the driver undriven (no commands). Observe: `RPM` is **10 times the motor terminal voltage in volts**
(0.95493 makes `rpm = 10 x U`), so a reading of 25.0 is 2.5 V. Compare with a multimeter across the motor terminals while turning it: the difference is about one diode drop (the `emf_offset_v` knob). This is a measurement aid. Put the real `k_e` back afterwards (0 until it is found).

**22. Stop test.** Run at duty 0.1, then unplug the serial adapter. Observe: after 0.5 s the motor is undriven and coasts. Then (adapter back, same duty) press the board's reset button: the motor is undriven at once and stays so until you arm again.

**23. First shadow run.** In AETHER Studio, a short profile at low duty (at most 0.3, tick `dt` below 0.5 s). Observe: the bench traces move, STATUS stays 0; the run stops on any non-zero status. Treat the first run as a test of the link, not as a measurement:
the rpm is an estimate with an unset `k_e`, I_DC is the motor current in the on-time (not the bus average), and TEMP_C reads `-999.0`.

---

# Brushless profile (esc)

The rest of this document is about the **esc** profile (`build.ps1 -Profile esc`), except section 10.

## 6. Pins (esc profile)

All in `pins.h`. **Every pin is to be confirmed electrically**: the header labels of this board are unreliable.
Avoided: PA13 and PA14 (SWD), PA11 and PA12 (USB), PA8, PA3 and PA10 (circuit of the Takt project), PB3, PB4 and PA15 (JTAG).
The alternate function numbers come from memory of the datasheet table and are marked "verify" in `pins.h`.
**PA1 was avoided** because it could not be found on this board's header in the earlier project. **PA2 sits next to PA3**, which is a known pin of this board (PA3 itself stays reserved for that project).

| Signal | MCU pin | Function | Connects to | Status |
|---|---|---|---|---|
| ESC throttle | PA2 | TIM5_CH3, AF2 (verify against RM0090) | ESC white signal wire. ESC black wire to GND. **ESC red BEC wire not connected, insulate it.** | to be confirmed electrically |
| Speed input | PA5 | TIM2_CH1, AF1, internal pull-up | speed sensor output (IR module or Hall module), sensor on 3.3 V | to be confirmed electrically |
| Serial TX | PB10 | USART3_TX, AF7 | RX of the USB-to-TTL adapter | to be confirmed electrically |
| Serial RX | PB11 | USART3_RX, AF7 | TX of the USB-to-TTL adapter | to be confirmed electrically |
| I2C SCL | PB8 | I2C1_SCL, AF4, open drain | INA226 SCL | to be confirmed electrically |
| I2C SDA | PB9 | I2C1_SDA, AF4, open drain | INA226 SDA | to be confirmed electrically |
| 1-Wire | PC1 | GPIO open drain | DS18B20 data, plus 4.7 kOhm to 3.3 V | to be confirmed electrically |
| Status LED | PA6 | GPIO output, active high | external LED with 1 kOhm to GND (an on-board LED here is not known) | to be confirmed electrically |
| Ground | GND | | adapter GND, ESC black, INA226 GND, sensor GND, supply negative: **one common reference** | |
| 3.3 V | 3V3 | | INA226 VCC, speed sensor, DS18B20 red wire | |
| SWD | PA13, PA14 | | ST-Link V2 clone | known to work (Takt project) |

LED meaning: slow blink disarmed, medium blink arming, steady on running, fast blink tripped.
The INA226 sits in the **positive** supply line, after the fuse and the DC switch, before the ESC. Its I2C address is 0x40.

## 7. Build and PC tests

PC tests (core against the C++ library), build outside the repo:

```
$env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH
$b = "$env:USERPROFILE\build\aether\bridge-host"
& "C:\Program Files\CMake\bin\cmake.exe" -S . -B $b -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=C:/msys64/ucrt64/bin/g++.exe -DCMAKE_C_COMPILER=C:/msys64/ucrt64/bin/gcc.exe -DCMAKE_PREFIX_PATH=C:/msys64/ucrt64 -DAETHER_BUILD_APP=OFF
& "C:\Program Files\CMake\bin\cmake.exe" --build $b
& "C:\Program Files\CMake\bin\ctest.exe" --test-dir $b --output-on-failure
```

`bridge_core` (`tests/cpp/test_bridge.cpp`) checks: the C decoder against `aether::decode_ascii_command` on tens of thousands of lines (accept, reject, values);
the C formatter byte for byte against `aether::encode_ascii_telemetry`, parsed back by `decode_ascii_telemetry`; the framer with garbage, over-long lines,
single byte chunks, two commands in one chunk and CR LF; every supervisor rule as a time-stepped scenario; a randomized run of 1.2 million
supervisor steps with invariants after every step (including: the output never exceeds `duty_max`, and bit 1024 is set exactly when RUNNING with a command above `duty_max`); the whole bridge path (`br_bridge_*`, the code `main.c` runs) with bytes in, answers parsed by the C++ library, and a randomized run through it; the conversions against hand-computed values; for the DC profile the ADC conversions, the back-EMF validity rules, rpm 0 while `k_e` is unset, the no-sensor temperature line against the C++ decoder, and a randomized run in which the four output pins must be undriven whenever the state is not RUNNING. It prints its check count. It proves the core only.

Firmware (needs the ARM compiler of STM32CubeIDE, found by a glob, or one on PATH):

```
powershell -ExecutionPolicy Bypass -File firmware\bench_bridge\build.ps1                  (dcmotor, the default; -Driver drv8833|l9110|l298n|tb6612)
powershell -ExecutionPolicy Bypass -File firmware\bench_bridge\build.ps1 -Profile esc
```

It writes `bench_bridge_<profile>.elf`, `.bin` and `.map` to `%USERPROFILE%\build\aether\bridge`, prints the sizes, checks the vector table
(initial stack pointer inside RAM, reset handler odd and inside flash) and fails on any compiler warning. It does not flash.
The build is soft float (`-mfloat-abi=soft`), the FPU is not enabled anywhere, `-Os`, no C library.

## 8. Bring-up checklist (esc profile)

**Nothing below the first step has ever been executed.** Do the steps in this order; stop at the first one that does not match.
The ESC supply (DC switch) stays **off** until step 7.

| # | Step | Executed? |
|---|---|---|
| 1 | Build | yes, on the PC (compile and size only) |
| 2 to 9 | everything on the board | **NEVER EXECUTED** |

**1. Build (PC).** Run `build.ps1 -Profile esc` and the CTest command above. Observe: zero warnings, a size line, `vector table check: ok`, `bridge_core` passes.
If not: the compiler was not found (install path of STM32CubeIDE changed) or the tree is not the one this document describes.

**2. Flash. NEVER EXECUTED.** Board on USB-C, ST-Link V2 on PA13 and PA14, nothing else connected: no ESC, no sensor, no adapter.
Run `flash.ps1 -IUnderstandThisFlashesTheBoard -Profile esc`. It uses `STM32_Programmer_CLI.exe -c port=SWD freq=100 mode=HOTPLUG -halt -w <bin> 0x08000000 -v -rst`, the command known to work on this board.
Observe: the programmer reports a successful download and verify; the status LED (if wired on PA6) blinks slowly.
If not: no connection means wiring, power or the SWD pins; a verify error means flash content differs: do not continue.

**3. Serial link alive, nothing else connected. NEVER EXECUTED.**
- Check with a multimeter that the USB-to-TTL adapter's logic level is **3.3 V** (its TX idle level, and its VCC/level jumper). **5 V on a 3.3 V pin can damage the chip.** Use only 3.3 V.
- Wire adapter TX to PB11, adapter RX to PB10, GND to GND. Terminal 115200 8N1, line ending LF.
- Send `SET:DUTY=0.0000,U_BUS=24.00` and a newline. Observe: one telemetry line comes back, `U_BUS=0.00,I_DC=0.000,RPM=0.0`, and **STATUS=48** (INA226 and DS18B20 both missing: 16 + 32). The LED blinks fast (tripped).
- Send `hello` and a newline: no answer. Send `SET:DUTY=1.5` and a newline: no answer.
- If nothing comes back: swap TX and RX, check the baud rate (HSI is only about 1 % accurate, the logic analyzer on PB10 shows the real bit time), check GND, and that PB10 and PB11 are really those pins on this board.
  If the answer has another STATUS: 32 means the INA226 answered, 16 means the DS18B20 answered, 0 would mean sensors that were not connected (do not continue, a bug).

**4. PWM at rest, logic analyzer on PA2 and GND. NEVER EXECUTED.** ESC still not connected.
- Observe right after power-up, before any command: period 20 ms (50 Hz), high time **1000 us**.
- Press reset (or power-cycle): the 1000 us pulse is there within a few ms of the reset, no other width appears first.
- Stay disarmed or tripped (sensors missing, as in step 3): the pulse stays 1000 us whatever duty you send.
- If the width or period is off: the timer clock is not 16 MHz (HSI not selected) or PA2 is not TIM5_CH3 on this board. If the pulse is missing: wrong pin, check `pins.h`.

**5. Sensors one by one. NEVER EXECUTED.** Still no ESC. Each sensor changes the STATUS value as described.
- **5a. INA226** on PB8/PB9, 3.3 V, GND, address 0x40. Analyzer on SDA and SCL: expect address 0x40 acknowledged, then reads of registers 0x01 and 0x02. STATUS drops from 48 to 32. U_BUS reads 0.00 with the VBUS pin unpowered.
  Then connect a lab supply (current limit 1 A) to the VBUS and load terminals: U_BUS must match the supply display. Put a known resistor as load (power P = U^2 / R must be below the resistor rating): I_DC must match U / R and the supply display. A mismatch is the `shunt_ohm` knob (0.002 ohm is the planned module, not a measured value). Reversed current reads negative.
  If STATUS stays 48 or 16: no acknowledge means wiring or address; an acknowledge but status 16 means the manufacturer id register did not read 0x5449 (verify against the INA226 data sheet).
- **5b. DS18B20** on PC1, 4.7 kOhm to 3.3 V. Analyzer on PC1: reset pulse of about 480 us, presence pulse. Expect STATUS 32 for about 1.2 s after reset (computed from the state machine, not measured) and then 0. TEMP_C near room temperature, rises when the probe is held in a hand. Pull the probe: after 3 s STATUS 32 returns and stays.
  If never: no presence pulse (check the pull-up and that only one device is on the bus). A constant 85.0 is refused on purpose (power-on value).
- **5c. Speed sensor** on PA5, 3.3 V supply, one mark on the motor bell or a hand-held magnet/reflector in front of it. Turn by hand: RPM > 0, equal to 60 / (seconds per mark) times 1 / `marks_per_rev`. Stop: RPM returns to 0.0 after 0.5 s. Analyzer on PA5 shows clean edges.
  If RPM jumps or reads far too high: noise (the glitch limit is `speed_glitch_rpm`), or an IR sensor that sees ambient light.
- With all three working the idle status is **0**.

**6. PWM follows the command, still no ESC. NEVER EXECUTED.** All sensors connected (otherwise the bridge cannot arm). Analyzer on PA2.
- Send duty 0.0000 about every 100 ms for 2 s: STATUS stays 0, pulse 1000 us. Then duty 0.1000 every 100 ms: the pulse rises by about 5 us per 10 ms to **1100 us**.
- Send duty 1.0000: the pulse stops at **1300 us** (hard maximum 0.30).
- Stop sending: after 0.5 s the pulse falls back to 1000 us within about 0.3 s, it does not jump. A following command with duty above 0 is answered with STATUS 128 + 256 = 384 and does not move anything until you re-arm with duty 0.
- Send duty 0.1000 before arming: the pulse stays 1000 us and STATUS is 256.
- Pull the DS18B20 while the pulse is at 1300 us: after 3 s the pulse falls to 1000 us within about 60 ms and STATUS 32 is latched, also after you reconnect it, until a new duty 0 command.
- If the pulse follows a command that should have been refused, or never falls: stop, do not go on to step 7.

**7. ESC connected, motor clamped, shaft free, no propeller. NEVER EXECUTED.**
- Motor clamped with all four screws on a heavy board, guard closed, nobody near the bell. **LiPo in a fireproof bag, never unattended.** Use the lab supply, not the LiPo, for the first runs.
- Wire: ESC signal (white) to PA2, ESC black to GND, **red BEC wire not connected and insulated** (warning 1 of `bench_parts_research.md`). INA226 in the positive line after fuse and switch, before the ESC. A 1000 to 2200 uF, 25 V low-ESR capacitor across the ESC input is advised there (value not sourced, observe polarity).
- Supply voltage 11.1 to 12.0 V, **current limit 1 A**. Bridge running and sending 1000 us **before** the DC switch is closed. Close the switch: the ESC must play its start beeps ("123" in the Hobbywing manual). Continuous beeping means it does not see a low enough signal: step back to step 4.
- Observe: U_BUS near the supply, I_DC small (ESC idle current only), STATUS 0.
- If the supply voltage collapses or the supply shows constant-current mode: stop, open the DC switch.

**8. ESC throttle calibration. NEVER EXECUTED.** The ESC (Hobbywing Skywalker V2) ships with a 1100 to 1940 us range and must be calibrated
(manual: throttle at the top before power-up, two short beeps, throttle to the bottom within 5 s, one long beep). The bridge caps the duty at 0.30,
so this step needs the **calibration build**:
- `build.ps1 -Profile esc -Calibration` writes `bench_bridge_esc_calibration.bin` (hard maximum duty 1.0, undervoltage limit 0, because the ESC is powered after the high pulse has started). Flash it with `flash.ps1 -IUnderstandThisFlashesTheBoard -Bin %USERPROFILE%\build\aether\bridge\bench_bridge_esc_calibration.bin`. **Use it only for this step**, then flash the normal build again.
- DC switch open. Arm (duty 0 for 1 s), then duty 1.0: the bridge ramps to 2000 us in about 2 s. Close the DC switch with the supply at the safest setting (limit 1 A): the ESC must give two short beeps. Immediately send duty 0: the pulse falls to 1000 us in about 1 s; the ESC must give one long beep. Open the DC switch.
- Flash the normal build. The calibrated range now matches `pulse_min_us` 1000 and `pulse_max_us` 2000. If you calibrate to another range, set those two knobs to it.
- If the ESC does not beep as described, open the DC switch and stop. Never do this with a propeller or a loose motor.

**9. First spin. NEVER EXECUTED.** Normal build. Motor clamped, free shaft, guard closed, supply current limit 1 A, 11.1 to 12 V, hand on the DC switch.
- Arm, then duty 0.05 for 5 s. The motor may not start yet (ESC start threshold unknown). Raise by 0.02 per step up to the cap 0.30, one step per 5 s.
- Observe per step: STATUS 0; RPM rises with the duty; I_DC stays below the supply limit; U_BUS stays within a few tenths of volts of the supply; TEMP_C rises slowly. Compare RPM with the speed sensor on a second device if you have one.
- Stop at once (DC switch open) for: any non-zero STATUS you did not expect, current at the supply limit, a smell, noise, vibration, an RPM that does not follow the duty.
- Test the stops at a low duty: stop the command stream (the motor must ramp down within about 1 s), unplug the serial adapter (same), unplug the DS18B20 (trip, ramp in 60 ms).
- Watch U_BUS on the way down for a **regeneration spike**: the INA226 dies above 36 V, the bridge trips above 13 V. If the spike is large, lower `fall_step` and `fall_step_trip`.
- Only after all this: raise `duty_max` in small steps, with the notes of `docs/bench` and the model prediction frozen first.

## 9. What is not proven

- **Everything in `hal/`, `startup.c`, `main.c` and the pin plan has never run on the chip.** The register addresses, bit positions, alternate function numbers and interrupt numbers
  are written from memory of RM0090 and the datasheet; the ones the author is not certain of are marked `verify against RM0090` or `verify` in the source
  (`DBGMCU_APB1_FZ` bit 12, `RCC_CSR` bits, `IWDG` values, the TIM5 interrupt number, the alternate function table for PA2, PA5, PB8 to PB11, the I2C master receiver sequence
  for two bytes, the INA226 manufacturer id 0x5449, the 1-Wire slot times).
- The timing of the 1-Wire bit banging, the I2C at 100 kHz, the UART baud rate error of the HSI and the real duration of one control tick have never been measured. `dbg_max_tick_us` (a variable for the debugger) holds the longest tick.
- The default limits are guesses, not calibrated values. The ESC behaviour (regeneration, start threshold, signal logic level at 3.3 V) is not known.
- **DC motor profile (never run):** the ADC register offsets are those of `Takt/stm32/build.py`, which ran on this board, but the ADC channel numbers of PB0 (8), PB1 (9) and PC0 (10), the sample time codes (15 and 28 cycles), the ADC clock divider
  (`ADC_CCR` bits 17:16), the TIM5 update and compare-1 interrupts and the interrupt number 50 are from memory: **verify against RM0090**. The sampling instants (start of the period, 6 us before its end),
  the interrupt load, the settling of the motor terminal in the off-time, the driver table rows and the diode drop at the motor terminal are all unmeasured. The back-EMF speed is an estimate that depends on `k_e`, which is not known.
- The Qt program has not been tried against the bridge.

## 10. Running the bridge logic on the PC (for code in the Qt app)

The target `aether_bridge_core` (static library, plain C99, no dependencies) exists whenever the top-level `CMakeLists.txt` is configured, also with
`-DAETHER_BUILD_TESTS=OFF`. Link it with `target_link_libraries(<target> PRIVATE aether_bridge_core)`; the include directory `firmware/bench_bridge/core` is public.
`#include "bridge_core.h"` works from C++: the header has `extern "C"` guards.

`br_bridge_*` is the exact code `main.c` runs on the chip every 10 ms tick, so a PC simulation and the firmware share one code path. Time is a `uint32_t` in ms
that you advance yourself (it may wrap). Sequence, with the names and fields of `bridge_core.h`:

```cpp
br_bridge b;
br_bridge_init(&b, /*boot_info_bits*/ 0, /*ticks_per_us*/ 16.0);   // state DISARMED, output 0, pulse_ticks = 1000 us * 16
// optional knobs before the first tick: b.cfg.duty_max, b.cfg.cmd_timeout_ms, b.cfg.i_max_a, ... (struct br_config)

uint32_t now_ms = 0;
for (;;) {                                           // one pass = one control tick, 10 ms of simulated time
    // 1. bytes from the PC side, one call per byte; returns 1 when the byte completed a valid command
    for (unsigned char c : bytes_received_since_last_tick) br_bridge_feed(&b, c, now_ms);

    // 2. optional speed edges: br_speed_edge(&b.spd, &b.cfg, timer_count);  timer counts at b.cfg.counts_per_s (16e6)

    // 3. the sensor values of this tick
    br_inputs in{};
    in.ina_ok  = 1;                                  // 0 simulates a failed INA226 read (u_bus_v and i_dc_a are then ignored)
    in.u_bus_v = 12.0;  in.i_dc_a = 0.5;             // V, A (signed)
    in.temp_new = (this tick delivers a DS18B20 reading);  in.temp_c = 25.0;   // about once a second; without one the bridge trips with STATUS 32 after 3 s
    in.rpm     = br_speed_rpm(&b.spd, &b.cfg, timer_count_now);   // or 0.0
    now_ms += 10;
    br_bridge_tick(&b, now_ms, &in);                 // supervisor step, throttle ramp, trips, pulse width

    // 4. the answers: one line per valid command since the last tick (at most BR_MAX_PENDING = 8)
    char line[BR_TLM_MAX];
    size_t n;
    while ((n = br_bridge_reply(&b, line, sizeof line)) > 0) send_to_pc(line, n);   // "TLM:U_BUS=...<newline>", not zero terminated

    // 5. the outputs: b.sup.out (applied duty 0..cfg.duty_max), b.pulse_ticks (ESC pulse in 1/16 us),
    //    b.sup.state (BR_DISARMED, BR_ARMING, BR_RUNNING, BR_TRIPPED), b.sup.status (the STATUS word)
}
```

Notes for the caller: the first command after power-up must be duty exactly 0, repeated for at least `b.cfg.arm_hold_ms` (1000 ms) before the bridge follows a higher duty;
a command older than `b.cfg.cmd_timeout_ms` (500 ms) disarms it; a command above `b.cfg.duty_max` is held there and reported with status bit 1024;
`b.rx.n_bad`, `b.rx.n_overflow` and `b.reply_dropped` count what was refused. Without sensor input the bridge sits in TRIPPED, as it would on the real board.
An example of this sequence with checks is the `Sim` struct in `tests/cpp/test_bridge.cpp`.

### The DC motor profile on the PC

Same calls, three differences: the profile is chosen at init, the tick takes the ADC sums instead of `br_inputs`, and the outputs are the PWM compare value and the four pin levels.

```cpp
br_bridge b;
br_bridge_init_profile(&b, 0, 16.0, BR_PROFILE_DCMOTOR);   // br_config_default_dcmotor(): temp sensor off, back-EMF speed, 5 to 6 V limits
br_dc_driver_preset(&b.cfg, BR_DRV_DRV8833);               // optional: BR_DRV_L9110, BR_DRV_L298N, BR_DRV_TB6612
// optional knobs: b.cfg.ke_v_s_per_rad (0 = not set, rpm reads 0), b.cfg.shunt_ohm, b.cfg.bus_divider, b.cfg.emf_divider, b.cfg.vref_v, ...

br_bridge_feed(&b, byte, now_ms);                           // as before
br_adc_raw raw{};                                           // what the ADC interrupt summed in the last 10 ms
raw.n_on  = 50;  raw.sum_bus = 50 * bus_counts;  raw.sum_cur = 50 * current_counts;    // 12 bit counts, 0..4095
raw.n_off = 50;  raw.sum_emf = 50 * motor_terminal_counts;
raw.faults = 0;                                             // 1 simulates an ADC time out
now_ms += 10;
br_bridge_tick_dc(&b, now_ms, &raw, /*edge_rpm*/ 0.0);      // converts, applies the validity rules, then runs br_bridge_tick
while ((n = br_bridge_reply(&b, line, sizeof line)) > 0) send_to_pc(line, n);

// outputs: b.sup.out (applied duty), b.pwm_compare (of br_pwm_period_ticks(&b.cfg) = 800 ticks at 20 kHz),
//          b.dc.pwm_active, b.dc.dir1, b.dc.dir2, b.dc.en (pin levels: all 0 unless the state is RUNNING),
//          b.emf_v and b.emf_valid (the back-EMF the speed comes from, and whether it was measured in this tick)
```

What the PC program needs to know with this profile:

- **TEMP_C is `-999.0` (`BR_TEMP_NONE_C`) on a bench without a temperature sensor.** Show "--" and leave it out of every comparison and plot. The status bits 8 and 32 never occur there.
- **RPM is an estimate** from the back-EMF and `k_e`, and **0 until `k_e` is set**. A model-against-bench rpm comparison that uses the same `k_e` on both sides is circular. When the output duty is above `emf_duty_max` (0.70; above the default `duty_max` of 0.5, so not reached by default) the rpm keeps its last value.
- **I_DC is the motor current in the on-time** (`i_report_scaled` 0), not the DC bus average the virtual bench predicts (duty times the motor current). Set `i_report_scaled` to 1 in the firmware configuration to report the average.
- **U_BUS is the supply voltage measured at the supply side of the shunt**; it is not the `U_BUS=` value the PC puts in the command.
- The default `duty_max` is 0.50: a command above it is held and reported with status bit 1024, which stops a run. The first command must be duty 0, repeated for 1 s, before the bridge follows a higher duty.
- The DC motor is not the PMSM and inverter of the AETHER model; the virtual bench has its own `k_e` and phase resistance (`hardware/include/aether/emulator.hpp`). How to compare a brushed motor with that model is a modelling decision I did not make.
