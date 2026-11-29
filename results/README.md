# PI roll loop: stability check results

Model: `roll_loop_stability.slx` (Simulink + `linmod`, delays as Pade-2), gains from
`roll_gain_table.mat` (root-locus design, `roll_rl_flightdata.m`, zeta 0.7, wz 6 rad/s,
Mach table extended to 5.7). Servo tau 20 ms, total loop delay 5.52 ms (ASSUMED values).
Anti-windup `sat(v) - v` (inactive in the linear range). 131 frozen flight points,
t = 2.0-43.6 s, Mach 0.24-5.19.

## 1. Root-locus gain schedule: margins

| method | PM [deg] | GM [dB] | stable (131 pts) |
|---|---|---|---|
| `roll_rl_flightdata.m` STEP 5 | 45.59-48.75 | 18.47-18.66 | yes |
| Simulink, schedule gains | 45.59-48.75 | 18.47-18.66 | yes |
| Simulink, flight-computer gains (Mach table) | 45.58-48.78 | 18.46-18.69 | yes |

Point by point, Simulink vs `roll_rl_flightdata`: max |dPM| 7e-8 deg, max |dGM| 4e-5 dB.
Max q (t = 20 s, M 3.5): PM 47.6 deg, GM 18.6 dB, dominant zeta 0.700.
Lowest PM 45.6 deg at t = 43.6 s (M 4.12).
File: `margins_root_locus_schedule.csv`.

Tool check against `roll_gain_design.m` (its own loop-shaping gains, 7 points):
identical to 1e-7 deg / 4e-5 dB (Pade-2), 1e-12 (Pade-4, exact delay).
File: `margins_roll_gain_design_crosscheck.csv`.

## 2. Canard effectiveness error (b = 0.5x, 2x the model, gains unchanged)

| b / b_model | PM [deg] | GM [dB] | crossover [rad/s] | stable |
|---|---|---|---|---|
| 1 | 45.6-48.8 | 18.5-18.7 | 19.2 | yes |
| 0.5 | 45.5-51.1 | 24.5-24.7 | 10.9 | yes |
| 2 | 35.6-37.5 | 12.4-12.7 | 33.2 | yes |

`roll_gain_design.m` (its gains): printed PM 41.3-46.6 (0.5x) / 38.8-39.2 (2x);
recomputed with its formula: same; Simulink at its 7 points: same to 4e-7 deg.
Files: `eta_error_root_locus_schedule.csv`, `eta_error_roll_gain_design_crosscheck.csv`.

## 3. Extra delay on GyroDelay (24 points incl. max q)

| extra [ms] | min PM [deg] | PM max q [deg] | min GM [dB] | stable |
|---|---|---|---|---|
| 0 | 45.6 | 47.6 | 18.5 | yes |
| 1 | 44.5 | 46.5 | 17.1 | yes |
| 2 | 43.4 | 45.4 | 15.9 | yes |
| 3 | 42.3 | 44.3 | 14.8 | yes |
| 5 | 40.1 | 42.1 | 13.0 | yes |
| 10 | 34.6 | 36.6 | 9.8 | yes |
| 20 | 23.6 | 25.6 | 5.6 | yes |
| 30 | 12.6 | 14.6 | 2.7 | yes |
| 40 | 1.6 | 3.6 | 0.3 | yes |
| 45 | -3.9 | -1.9 | -0.7 | NO |

PM drops 1.10 deg per ms (= wc 19.2 rad/s x 1 ms). File: `extra_delay_sweep.csv`.

## 4. Airspeed estimate error (EKF)

`V_est_ratio` = eps = V_est / V_true set in the model; `GainSchedule` computes
Kp = f(eps M) Ixx / (eps^2 qbar). 17 frozen points x 32 values of eps (0.3-3), `linmod`.

| criterion | allowed V_est / V_true (worst point over the flight) |
|---|---|
| PM >= 45 deg & GM >= 6 dB | 0.94 - 1.57 |
| PM >= 30 deg & GM >= 6 dB | 0.62 - >=3.0 |
| stable | 0.35 - >=3.0 |

Underestimating the airspeed raises the gain (PM and GM drop, unstable near 0.35).
Large overestimates lower the gain until the crossover nears the PI zero, so PM also drops
(below 45 deg beyond ~1.6 at low Mach and late in the flight) but the loop stays stable.
True Mach 3 read as Mach 4 (eps = 1.33): PM 50.0 deg, GM 22.0 dB at Mach 3.

Fin-cant step at Mach 3.0 (t = 18.3 s), eps 0.6 / 0.8 / 1.0 / 1.33 / 2.0:
PM 35.9 / 43.3 / 47.9 / 50.0 / 48.8 deg, peak |p| 7.4 / 9.1 / 11.2 / 14.2 / 19.0 deg/s.
Whole flight: no saturation, max |p| after t = 10 s 0.09-0.47 deg/s.

Figures: `airspeed_margins_vs_error.png`, `airspeed_allowed_error_vs_time.png`,
`airspeed_step_mach3.png`, `airspeed_whole_flight.png`. Data: `airspeed_allowed_error.csv`,
`airspeed_sim_cases.csv`, `airspeed_pm_vs_error.csv`, `airspeed_error_results.mat`.

## 5. Canard free play 0-1 deg (servo-side angle sensor, no aero preload = worst case)

Frozen points, fin-cant step, steady limit cycle: amplitude grows linearly with the
free play; at max q 3.36 deg/s and +-0.43 deg roll per 1 deg free play, period 0.81 s.
Noise-free runs can settle inside the gap for small widths (zeros in the table);
any disturbance starts the limit cycle. File: `backlash_sweep_frozen_points.csv`.

Whole flight (scheduled gains, fin cant builds with q): max |p| after t = 10 s
0.19 (0 deg) -> 1.53 (0.5 deg) -> 3.50 deg/s (1 deg). File: `backlash_sweep_flight.csv`.

Comparison with `backlash_check.m`: pending (file not found on this machine).
