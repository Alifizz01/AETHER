# Bench bridge: STM32F407 firmware for the real motor test bench

**Status: written and built, never run on a board.** The core logic (protocol, safety supervisor,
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

The PC sends `SET:DUTY=<d>,U_BUS=<v>` lines. The bridge turns the duty into the servo pulse of a hobby
ESC (default 1000 us at duty 0, 2000 us at duty 1), measures bus voltage, DC current, shaft speed and
motor temperature, and answers every valid command with one telemetry line. It does the same job for
the real bench that `serve_request` in `hardware/src/wire.cpp` does for the virtual one.

Layout of `firmware/bench_bridge/`:

| Folder or file | What |
|---|---|
| `core/` | plain C99, no hardware: `proto.c` (framer, decoder, formatter), `supervisor.c` (state machine), `conv.c` (conversions, defaults), `bridge.c` (one tick of the whole bridge, used by `main.c` and by the PC simulation). Built for the PC and for the chip. The PC library is the CMake target `aether_bridge_core`, defined whenever the top level is configured. |
| `hal/` | register level drivers for the STM32F407: clock, SysTick, UART, timers, I2C, 1-Wire, watchdog |
| `pins.h` | every pin of the bridge, one block per signal. Nothing else names a pin. |
| `main.c`, `startup.c`, `link.ld` | 10 ms control loop, vector table, memory map |
| `build.ps1`, `flash.ps1` | build to `%USERPROFILE%\build\aether\bridge`, flash (guarded) |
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

## 5. Configuration (the calibration knobs)

All in `br_config` (`core/bridge_core.h`), defaults in `br_config_default()` (`core/conv.c`). The defaults are **conservative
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

## 6. Pins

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
supervisor steps with invariants after every step (including: the output never exceeds `duty_max`, and bit 1024 is set exactly when RUNNING with a command above `duty_max`); the whole bridge path (`br_bridge_*`, the code `main.c` runs) with bytes in, answers parsed by the C++ library, and a randomized run through it; the conversions against hand-computed values. It prints its check count. It proves the core only.

Firmware (needs the ARM compiler of STM32CubeIDE, found by a glob, or one on PATH):

```
powershell -ExecutionPolicy Bypass -File firmware\bench_bridge\build.ps1
```

It writes `bench_bridge.elf`, `.bin` and `.map` to `%USERPROFILE%\build\aether\bridge`, prints the sizes, checks the vector table
(initial stack pointer inside RAM, reset handler odd and inside flash) and fails on any compiler warning. It does not flash.
The build is soft float (`-mfloat-abi=soft`), the FPU is not enabled anywhere, `-Os`, no C library.

## 8. Bring-up checklist

**Nothing below the first step has ever been executed.** Do the steps in this order; stop at the first one that does not match.
The ESC supply (DC switch) stays **off** until step 7.

| # | Step | Executed? |
|---|---|---|
| 1 | Build | yes, on the PC (compile and size only) |
| 2 to 9 | everything on the board | **NEVER EXECUTED** |

**1. Build (PC).** Run `build.ps1` and the CTest command above. Observe: zero warnings, a size line, `vector table check: ok`, `bridge_core` passes.
If not: the compiler was not found (install path of STM32CubeIDE changed) or the tree is not the one this document describes.

**2. Flash. NEVER EXECUTED.** Board on USB-C, ST-Link V2 on PA13 and PA14, nothing else connected: no ESC, no sensor, no adapter.
Run `flash.ps1 -IUnderstandThisFlashesTheBoard`. It uses `STM32_Programmer_CLI.exe -c port=SWD freq=100 mode=HOTPLUG -halt -w <bin> 0x08000000 -v -rst`, the command known to work on this board.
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
- `build.ps1 -Calibration` writes `bench_bridge_calibration.bin` (hard maximum duty 1.0, undervoltage limit 0, because the ESC is powered after the high pulse has started). Flash it with `flash.ps1 -IUnderstandThisFlashesTheBoard -Bin %USERPROFILE%\build\aether\bridge\bench_bridge_calibration.bin`. **Use it only for this step**, then flash the normal build again.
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
    while ((n = br_bridge_reply(&b, line, sizeof line)) > 0) send_to_pc(line, n);   // "TLM:U_BUS=...
", not zero terminated

    // 5. the outputs: b.sup.out (applied duty 0..cfg.duty_max), b.pulse_ticks (ESC pulse in 1/16 us),
    //    b.sup.state (BR_DISARMED, BR_ARMING, BR_RUNNING, BR_TRIPPED), b.sup.status (the STATUS word)
}
```

Notes for the caller: the first command after power-up must be duty exactly 0, repeated for at least `b.cfg.arm_hold_ms` (1000 ms) before the bridge follows a higher duty;
a command older than `b.cfg.cmd_timeout_ms` (500 ms) disarms it; a command above `b.cfg.duty_max` is held there and reported with status bit 1024;
`b.rx.n_bad`, `b.rx.n_overflow` and `b.reply_dropped` count what was refused. Without sensor input the bridge sits in TRIPPED, as it would on the real board.
An example of this sequence with checks is the `Sim` struct in `tests/cpp/test_bridge.cpp`.
