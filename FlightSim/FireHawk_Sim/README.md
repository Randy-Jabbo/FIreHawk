# FireHawk_Sim

MATLAB/Simulink flight simulation for FireHawk, a hand-launched fixed-wing wildfire-detection UAV (SDSU Senior Design, sponsored by Northrop Grumman). The airframe is deliberately pitch-unstable (CG 5% MAC behind the neutral point), so the simulation exists to show the autopilot can fly it with margin: 45 deg of phase margin and 6 dB of gain margin across speed, CG, servo lag and delay.

The model is built from the aircraft geometry and mass list in one parameter file. From that it derives a linear pitch model, a nonlinear pitch-plane model with stall, propulsion and battery, a linear roll/yaw model, turbulence, sensors and an estimator, and it can stand in as the physics for ArduPlane SITL.

## Requirements

- MATLAB R2026b with Simulink
- Control System Toolbox (only `firehawk_block1_analysis` and `firehawk_tecs_check` need it)
- For SITL only: ArduPilot built in WSL, and Mission Planner or QGroundControl

## Quick start

1. Open MATLAB and set this folder as the Current Folder.
2. Run everything:

   ```matlab
   firehawk_run_all
   ```

   This runs every check below except SITL. It takes about 35 minutes (25 of them are the landing check), prints the results to the Command Window, saves them to `firehawk_results.txt`, and saves every figure to `graphs/` as PNG and PDF.

3. Or run one script by typing its name, for example:

   ```matlab
   firehawk_block1_analysis
   ```

Every script calls `firehawk_params` itself, so there is no setup step. To change the aircraft (weights, geometry, gains, battery), edit `firehawk_params.m` and rerun.

To open a Simulink model by hand, run `firehawk_params` first so `fh` is in the workspace, then open the `.slx` and press Run.

## Check scripts

Run these. Each prints tables and saves its figures to `graphs/`.

| Script | What it answers | Run time | Needs |
|---|---|---|---|
| `firehawk_aero_report` | Where is the neutral point, how unstable is the airframe, and how does that change with CG? | seconds | |
| `firehawk_block1_analysis` | Is it unstable open loop, and does the pitch loop meet 45 deg / 6 dB across airspeed, CG, servo lag and delay? | seconds | Control System Toolbox, `FireHawk_PitchLoop_v2.slx` |
| `firehawk_power` | Cruise power, endurance, battery size sweep, and the 45 minute mission | seconds | `FireHawk_Power.slx` |
| `firehawk_nonlinear_check` | Trim, propulsion efficiency, best-range speed, climb rate, top speed, and whether the nonlinear model agrees with the linear one | seconds | `FireHawk_Nonlinear.slx`, `FireHawk_PitchLoop_v2.slx` |
| `firehawk_tecs_check` | Pitch-loop margins on the nonlinear model (20 cases), then four climb and speed-change scenarios with the energy controller | under a minute | Control System Toolbox, `FireHawk_TECS.slx` |
| `firehawk_launch_check` | Slowest hand throw that still flies away | 1-2 min | |
| `firehawk_servo_compare` | SG90 vs Xwave X20MG: how much servo deadband and gear slop hurt pitch holding | 1 min | |
| `firehawk_wind_check` | Height and speed hold in light, moderate and severe turbulence | 1-2 min | |
| `firehawk_noise_check` | The same flight on noisy sensors, comparing fused, gyro-only and accelerometer-only pitch | 3 min | |
| `firehawk_sim_gust_check` | Turbulence and sensor noise again, in Simulink, as a cross-check | under a minute | `FireHawk_Gusts.slx` |
| `firehawk_lat_report` | Roll and yaw: natural modes, dihedral, roll rate, crosswind, turns, roll autopilot margins | seconds | |
| `firehawk_sim_lat_check` | A 30 deg bank command in Simulink, as a cross-check | seconds | `FireHawk_Lateral.slx` |
| `firehawk_turn_check` | Steady turns, pitch margins in turns and on approach, flown turns with and without turn compensation | 2 min | |
| `firehawk_landing_check` | Glide, approach, flare and belly touchdown, clean and with flaps or airbrakes, in calm air and headwind | 25 min | |
| `firehawk_run_all` | Runs all of the above in order and saves the output | 35 min | |

`firehawk_sim_lat_check` is not part of `firehawk_run_all`; run it on its own.

## Model files

These are functions the check scripts and Simulink models call. You do not run them directly.

| File | What it is |
|---|---|
| `firehawk_params.m` | Every parameter, in one struct `fh`: geometry, part-by-part mass list, servo, controller gains, battery, propulsion, mission, sensors. Also places the CG, builds the inertias and trims the model. Everything else reads from here |
| `firehawk_plant.m` | Linear 4-state pitch model from the geometry: neutral point, static margin, stability derivatives, A and B matrices |
| `firehawk_eom_wind.m` | Nonlinear pitch-plane equations of motion: aero with stall, flaps, airbrakes and ground effect, APC 12x8E prop data, motor, wind and bank inputs |
| `firehawk_eom.m` | The same model with no wind, wings level |
| `firehawk_trim.m` | Solves for the elevator, throttle and prop speed that hold level flight at a given airspeed |
| `firehawk_turn_trim.m` | The same for a steady banked turn |
| `firehawk_gain_scale.m` | Airspeed scaling of the pitch gains, (18/V)^2 |
| `firehawk_tecs.m` | Simplified TECS energy controller: pitch and throttle from height and airspeed demands |
| `firehawk_pitch_margins.m` | Pitch-loop phase and gain margins at any speed, bank, CG, flap or airbrake setting (no toolbox) |
| `firehawk_lat_plant.m` | Linear roll/yaw model from the geometry: sideslip, roll rate, yaw rate, bank |
| `firehawk_lat_loop.m` | Phase and gain margins of the roll autopilot and yaw damper (no toolbox) |
| `firehawk_gust.m` | Dryden turbulence time history (MIL-F-8785C) |
| `firehawk_randn.m` | Repeatable random numbers, so gust and noise results are the same on every machine |
| `firehawk_gust_setup.m` | Loads a wind table and sensor noise into `fh` for `FireHawk_Gusts.slx` |
| `firehawk_sensors.m` | Simulated gyro, accelerometer, airspeed, barometer and GPS readings |
| `firehawk_estimator.m` | Complementary filter that turns those readings into pitch, airspeed, height and climb rate |
| `firehawk_estimator_init.m` | Starting state for the estimator |
| `firehawk_savefig.m` | Saves a figure to `graphs/` as PNG and PDF |
| `servo_params.m` | Placeholder servo values for `servo_model.slx` only |

## Simulink models

| File | What it is | Used by |
|---|---|---|
| `FireHawk_PitchLoop_v2.slx` | Linear pitch loop: state-space airframe, PI + pitch-rate controller with airspeed gain scaling, sampled IMU, computation delay, elevator servo. Runs a 5 deg pitch step and an elevator disturbance | `firehawk_block1_analysis`, `firehawk_nonlinear_check` |
| `FireHawk_PitchLoop.slx` | First version of the same loop, with the servo as separate lag, rate-limit and travel blocks and no gain scaling. Kept as a fallback | fallback only |
| `FireHawk_Power.slx` | Mission power model: mission profile, flight power, power to current, battery with state of charge | `firehawk_power` |
| `FireHawk_Nonlinear.slx` | The pitch loop around the nonlinear airframe (`firehawk_eom`), for comparison with the linear loop | `firehawk_nonlinear_check` |
| `FireHawk_TECS.slx` | Nonlinear airframe, pitch controller and the TECS energy controller, with height and airspeed demands | `firehawk_tecs_check` |
| `FireHawk_Gusts.slx` | `FireHawk_TECS` plus a Wind block (Dryden turbulence) and a Sensors block (noise + estimator) | `firehawk_sim_gust_check` |
| `FireHawk_Lateral.slx` | Linear roll/yaw airframe, roll controller, yaw damper, servos and delay | `firehawk_sim_lat_check` |
| `servo_model.slx` | Bench model of one servo: lag, rate limit and travel limit on a step input | standalone |
| `batterty_test.slx` | Bench model of the battery on a constant load | standalone |

## SITL with ArduPlane

The two SITL scripts make MATLAB the physics engine for the real ArduPlane firmware, over ArduPilot's JSON interface (UDP port 9002).

| File | What it is |
|---|---|
| `firehawk_sitl.m` | Pitch-plane physics only. Fly straight missions due north |
| `firehawk_sitl.parm` | ArduPlane parameters for it |
| `firehawk_north.waypoints` | Straight mission due north |
| `firehawk_sitl3d.m` | Physics with roll and yaw, wind and gusts, so ArduPlane can turn, fly a circuit and loiter |
| `firehawk_sitl_step.m` | One physics frame for `firehawk_sitl3d` |
| `firehawk_sitl_lat_table.m` | Roll/yaw model at a range of airspeeds for `firehawk_sitl3d` |
| `firehawk_sitl3d.parm` | ArduPlane parameters for it (adds aileron, rudder, bank limit, loiter radius) |
| `firehawk_circuit.waypoints` | Circuit mission with turns, a climb, a descent and a loiter |

To run it:

1. In MATLAB, run `firehawk_sitl3d` (or `firehawk_sitl`). It opens a small window with LAUNCH and STOP buttons and waits on UDP 9002. Allow MATLAB through Windows Firewall the first time.
2. In WSL, from the ArduPilot folder, start ArduPlane with the JSON model pointed at the Windows host, loading the plane defaults first and then the FireHawk file:

   ```bash
   sim_vehicle.py -v ArduPlane --model JSON:<Windows host IP> \
       --add-param-file=Tools/autotest/models/plane.parm \
       --add-param-file=<path to this repo>/firehawk_sitl3d.parm \
       --console --map
   ```

3. Connect Mission Planner, load the `.waypoints` file, switch to CRUISE and arm.
4. Press LAUNCH in the MATLAB window. The plane is released at 18 m/s, 100 m above home, and ArduPlane flies it.
5. Press STOP when done. The log is saved to `firehawk_sitl3d_log.mat` and plotted.

## Results and graphs

- `firehawk_results_2026-11-27_final.txt` is the printed output of the full run on the current airframe (9.8 lb).
- `graphs/` holds the figures from that run, plus two SITL flights from Nov 18 (`sitl3d_flight_*`).
- `firehawk_sitl3d_log_*.mat` are the logs behind those SITL flights. `firehawk_sitl_log_2026-10-23_old_airframe.mat` is an earlier pitch-only flight on the old airframe.

## What is measured and what is still an estimate

From AE or a spec sheet: wing span and chord, tail chord, dihedral, vertical tail and fuselage size, wing and tail incidence, wing CLmax, battery, motor Kv, servo speed, APC 12x8E prop data, avionics masses with a spec.

Still estimates: wing and tail leading-edge positions, structure masses, part positions and the inertias built from them, CD0, motor resistance and no-load current, battery resistance, servo deadband and gear slop, elevator, aileron and rudder chords, flap and airbrake numbers, sensor noise levels.

Each estimate is marked where it is set in `firehawk_params.m`.

## Docs

| File | What it is |
|---|---|
| `Docs/Pixhawk_6C_Selection_Paper.docx` | Flight controller selection paper |
| `Docs/Thermal_Camera_Trade_Study.docx` | Thermal camera trade study (TC001 selected) |
| `Docs/FireHawk_ECE_BOM.xlsx` | ECE BOM: costs, mass budget, power budget, link sizing |
