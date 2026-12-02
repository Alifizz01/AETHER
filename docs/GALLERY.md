# AETHER Studio: every view

This page shows each toolstrip tab, centre view, study and Property Inspector page of AETHER Studio. Every image is a 1440 x 900 screenshot made by the program itself through `tools\make_screenshots.ps1`, with no retouching, and every number in a caption is read from its image. To regenerate all of them, run `powershell -NoProfile -ExecutionPolicy Bypass -File tools\make_screenshots.ps1` from the repository root, and add `-Exe <path to aether_studio.exe>` if the program is not at `build\app\aether_studio.exe`. The Diagnostic Viewer clock in the study images shows the time of the run, so those pixels differ on every run.

## Live simulation

### Multirotor

![Multirotor model view, 8 m/s wind](img/studio_multirotor.png)

Model view of the default 4-rotor multirotor, 8 m/s wind with gust intensity 0.3, 30 s in. The Environment block reads 9.3 m/s, the ESC duty is 22 % and the status bar reads Endurance 65.2 min.

![Multirotor Forces view](img/studio_forces.png)

Forces view of the same run. Thrust is 12.1 N against a weight of 11.9 N, drag is 1.57 N and the tilt is 7.6 deg.

![Hexarotor model view](img/studio_hexa.png)

Multirotor with 6 rotors and 1 kg payload, 20 s in. Each propeller carries 3.61 N, the all-up mass is 2.21 kg and the status bar reads Endurance 32.8 min.

![Octorotor model view in strong wind](img/studio_octo.png)

Multirotor with 8 rotors in 12 m/s wind with gust intensity 0.5, 30 s in. The Environment block reads 15.1 m/s at this instant, each propeller carries 1.57 N and the status bar reads Endurance 77.8 min.

### Fixed wing

![Fixed wing model view in cruise](img/studio_plane.png)

Fixed wing cruising at the default 13.0 m/s, 60 s in. The ESC duty is 44 %, the propeller delivers 1.50 N and the status bar reads Endurance 112.9 min.

![Fixed wing Forces view in a climb](img/studio_plane_forces.png)

Forces view with a commanded climb of 2 m/s, 30 s in, climb angle 8.8 deg. Lift is 10.5 N, weight 10.6 N, drag 1.49 N and thrust 3.12 N.

![Fixed wing power curve, no wind](img/studio_plane_power.png)

Power Curve at 13.0 m/s airspeed with no wind, 60 s in. The stall speed is 6.6 m/s, and best endurance and best range fall at the same speed, 7.95 m/s.

![Fixed wing power curve with 8 m/s headwind](img/studio_plane_headwind.png)

Power Curve with an 8 m/s headwind, 60 s in. Best endurance stays at 7.95 m/s while best range moves to 13.50 m/s, and the ground speed is 5.0 m/s.

### VTOL

![VTOL model view in cruise](img/studio_vtol.png)

Default VTOL quadplane 60 s into its mission, status CRUISE at 40.0 m altitude and 15.0 m/s airspeed. The lift rotors are off and the cruise motor draws a pack power of 76 W.

![VTOL flight path](img/studio_vtol_path.png)

Flight Path 150 s into the mission: a vertical climb to 40 m followed by level cruise. Cruise flown is 1.839 km and the distance axis runs to about 1800 m.

![VTOL Forces view inside the transition](img/studio_vtol_forces.png)

Forces view 24 s into the mission, status TRANSITION at 6.1 m/s airspeed. The lift rotors give 14.7 N and the wing 6.04 N against a weight of 20.7 N, with 3.83 N of cruise thrust.

![VTOL after landing with energy per phase](img/studio_vtol_landed.png)

The VTOL with the Vehicle node selected after a requested 230 s run, which ended at 197.07 s with status LANDED. Energy per phase is 1.70 Wh in climb, 0.50 Wh in transition, 2.80 Wh in cruise, 0.35 Wh in back-transition and 2.27 Wh in descent, and the state of charge is 94.9 %.

## Property Inspector

![Inspector for the motor](img/studio_inspector.png)

Motor node selected on the default multirotor, 10 s in. The spec block lists a phase resistance of 0.0500 ohm and a current limit of 35.0 A, and the live block shows a phase current of 6.13 A.

![Inspector for the pack](img/inspector_pack.png)

Pack node selected, 10 s in. The pack is 6 cells in series and 2 in parallel with a wiring resistance of 0.0100 ohm, and it delivers 5.40 A at 24.80 V.

![Inspector for the cell](img/inspector_cell.png)

Cell node selected, 10 s in. The cell has a capacity of 3.00 Ah, an internal resistance of 0.0200 ohm and a voltage of 3.00 V empty and 4.20 V full.

![Inspector for the ESC](img/inspector_esc.png)

ESC node selected, 10 s in. The switching frequency is 20000 Hz, the phase current limit is 45.0 A and the live duty is 21.7 %.

![Inspector for the propeller](img/inspector_propeller.png)

Propeller node selected, 10 s in. The propeller is 10.0 in in diameter with 4.5 in pitch, and it makes 2.97 N per rotor at a tip speed of 60.9 m/s.

![Inspector for the airframe](img/inspector_airframe.png)

Airframe node selected, 10 s in. The dry mass is 0.550 kg, the weight is 11.87 N and the thrust at full throttle is 19.63 N, a headroom of 6.62 x.

![Inspector for the environment](img/inspector_environment.png)

Environment node selected with 8 m/s wind and gust intensity 0.30, 10 s in. The wind at this instant is 8.43 m/s and the air density is 1.225 kg/m3.

![Inspector for the bench](img/inspector_bench.png)

Bench node selected with the HARDWARE tab shown, 10 s in. The shadow run options are a tick of 0.50 s, a bus voltage command (u_bus) of 24.0 V, an over-current stop (i_limit) of 30.0 A and a supply resistance (r_source) of 0.065 ohm.

## Warnings and limits

![Fault borders on an overloaded multirotor](img/state_warning.png)

Multirotor with 5 kg payload, 10 s in, with the Diagnostic Viewer in front. The Pack and Airframe blocks have red borders, the status bar reads "FLYING | pack over-current, low thrust headroom (<1.3x)", and the viewer lists the two warnings "pack over-current (Pack)" and "low thrust headroom (<1.3x) (Airframe)". The pack current is 75.4 A at 19.7 V.

![Fixed wing that cannot hold from the first step](img/state_first_step_hold.png)

Fixed wing commanded to 60 m/s, which it cannot reach. The status bar reads "CANNOT HOLD: thrust unreachable: 27.79 N needed, -20.81 N at full throttle at 60.0 m/s" at T = 0.10 s, and the values that do not exist (duty, rpm, thrust, ground speed, endurance) show -- while the all-up mass is 1.080 kg and rho is 1.225 kg/m3.

![Multirotor that cannot hold](img/state_cannot_hold.png)

The multirotor with 5 kg payload, run for 400 s. The run ended itself at 144.50 s because thrust is unreachable (not an empty pack): the status bar reads "LANDED: Thrust unreachable: 15.23 N needed per rotor, 15.23 N available at full throttle" followed by the two active warnings, with the duty at 100 % and the state of charge at 41.0 %.

## Toolstrip

The SIMULATION tab is visible in every image of the Live simulation section.

![MODEL toolstrip tab](img/tab_model.png)

MODEL tab before any run (T = 0.00 s, signals show --). It has Fit View, Zoom In and Zoom Out under NAVIGATE and a Signal Values toggle under DISPLAY.

![HARDWARE toolstrip tab](img/tab_hardware.png)

HARDWARE tab with Bench set to Virtual bench, Host 127.0.0.1 and Port 8888. Connect, Disconnect, Shadow Run and Stop are the four buttons; the status bar reads "Bench: not connected".

![ANALYSIS toolstrip tab](img/tab_analysis.png)

ANALYSIS tab with six studies under STUDIES (Operating Point to Load Types), Run Mission under MISSION, and Bench Campaign and Open Report under VALIDATION.

![VIEW toolstrip tab](img/tab_view.png)

VIEW tab with four panel toggles (Model Browser, Property Inspector, Scopes, Diagnostic Viewer) and Reset Layout under LAYOUT.

## Studies

![Operating point study](img/study_operating_point.png)

Operating Point study on the demo rig of the figure script (6S2P LiPo, ESC 60 A, 900 Kv motor, 10x4.5 propeller). Duty 0.40 settles at 7995 rpm and 9.05 N, duty 1.00 at 15560 rpm and 34.29 N.

![Chain sweep study](img/study_chain_sweep.png)

Chain Sweep study on the same demo rig, duty from 0.20 to 1.00. Pack to shaft efficiency peaks at 82.7 % at duty 0.35 and falls to 65.7 % at duty 1.00, where the pack current is 64.33 A.

![Motor map study](img/study_motor_map.png)

Motor Map study of the loaded vehicle's motor at four terminal voltages up to 26.0 V. Peak efficiency is 92.3 % at 22500 rpm and 211 of 376 points are over the 35 A current limit.

![Inverter map study](img/study_inverter_map.png)

Inverter Map study of the loaded vehicle's 45 A, 20 kHz inverter on a 21.6 V bus. Peak efficiency is 99.87 % at duty 1.0 and 1 A, and the loss splits 92.1 % conduction and 7.9 % switching.

![Capacity study](img/study_capacity.png)

Capacity study of a 1.0 Ah and a 3.0 Ah demo cell, both discharged at 6.0 A. The runtimes are 10.00 min and 30.02 min, a ratio of 3.002.

![Load types study](img/study_load_types.png)

Load Types study of a 3 Ah NMC demo cell, all three loads starting at 6.0 A. The runtimes are 35.0 min for constant resistance, 30.0 min for constant current and 25.8 min for constant power.

![Mission study](img/study_mission.png)

Mission study of "Inspection Mission 1" at 1 s steps. It stops with MISSION_COMPLETED after 100 steps, using 1.06 Wh and ending at 99.3 % state of charge.

## Hardware

![Bench campaign study](img/study_bench_campaign.png)

Bench Campaign study, SPEC-1 config B with 8 points and 40 checks: 20 pass and 20 fail, overall verdict FAIL. Measured series come from the virtual bench, not hardware data; the i_dc bias is 0.899 A.

![Shadow run study](img/study_shadow_run.png)

Shadow Run on the in-process virtual bench, 60 ticks over 30 s. Real series come from the virtual bench, not hardware data; 139 of 168 rows pass, 29 fail, and the i_dc bias is 0.740 A.
