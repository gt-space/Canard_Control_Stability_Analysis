# Canard_Control_Stability_Analysis

Simulink stability analysis of the PI roll-rate loop (canard roll control).
Full write-up (method, verification, results, limitations): [`stability_analysis_summary.md`](stability_analysis_summary.md).
Numbers and figures: [`results/README.md`](results/README.md).
The gains are designed in **Canard_Control_Algorithm** (`roll_rl_flightdata.m`) and
only read here, from `../Canard_Control_Algorithm/roll_gain_table.mat`
(see `roll_gain_table_path.m`; override with the environment variable `ROLL_GAIN_TABLE`).

Needs MATLAB + Simulink only.

## Model: `roll_loop_stability.slx` (roll channel only, 1 DOF)

- plant `pdot = -a p + b delta + dL` (a, b, dL frozen or tabulated vs time)
- servo `1/(tau_s s + 1)` with rate and travel limits, dead time
- gyro delay (incl. half-sample hold), canard free play
- PI with `sat(v) - v` back-calculation anti-windup
- `GainSchedule`: `Kp = f(M_est) Ixx / qbar_est`, `Ki = wz Kp` (flight-computer form)
- delays as Pade-2 for `linmod`; `LoopSwitch` opens the loop for margins

## Controller

The discrete (960 Hz) flight-code controller lives in its own folder,
**Canard_Roll_Controller** (`roll_pi_controller.slx`). The loop model here uses a
continuous PI with the half-sample delay; the two are the same controller in the
linear range.

## Canard free play (backlash)

Simulink **Backlash** block `CanardFreePlay`, between the servo and the canard:

```
IntServo ──► CanardFreePlay ──► b_canard (× b) ──► roll plant
δ_servo (servo shaft)   δ_canard (canard)  └──► outport delta_canard (logging)
```

| parameter | value | meaning |
|---|---|---|
| `BacklashWidth` | `backlash_w` | **total** free play [rad] (half on each side); swept 0-1 deg |
| `InitialOutput` | 0 | canard starts at 0 |
| `ZeroCross` | on | contact/release instants located by the variable-step solver |

Behaviour (kinematic only): the canard stays put while the servo moves inside the gap
and follows the servo, offset by w/2, once the servo pushes on an edge:

```
δ_canard = min( max(δ_canard, δ_servo − w/2), δ_servo + w/2 )
```

Same model as `roll_sim` in `canard_roll_envelope.m` (`cn = min(max(cn, dl - Bh), dl + Bh)`,
`Bh = backlash/2`).

Assumptions (worst case):
- no aerodynamic hinge-moment preload: the canard may rest anywhere in the gap
  (in flight the hinge moment usually holds it against one side, which shrinks the effect);
- no stiffness, inertia or impact between servo and canard (ideal hard stop);
- the controller does not read the canard angle (anti-windup on `sat(v) - v`), so the
  free play acts on the canard deflection only and does not enter the integrator.

Limit-cycle numbers:
- frozen point (`roll_backlash_analysis` → `roll_loop_sim`): fin-cant step dL at t = 0,
  `p_ref = 0`, 30 s, `ode23t`, max step 0.5 ms; amplitude = half peak-to-peak of p over the
  last 40 % of the run, period from upward crossings with hysteresis (half amplitude),
  roll-angle amplitude from integrating p minus its mean;
- whole flight (`roll_flight_sim`): a, b, dL, gains vs time, fin cant building with q;
  max |p| after t = 10 s.

Limitations:
- noise-free runs can come to rest inside the gap for small widths (zeros in the
  frozen-point table); any disturbance (e.g. a 0.05 s pulse) starts the limit cycle;
- continuous PI (the flight code runs at 960 Hz, see `../Canard_Roll_Controller`);
- linear analyses (margins, poles) use `backlash_w = 0`; the free play is nonlinear and
  only shows in simulation.

## Scripts

| script | purpose |
|---|---|
| `roll_loop_params(k)` | frozen flight point k (default max q) |
| `roll_loop_flight_params(opts)` | whole ascent, tables vs time |
| `roll_loop_stability_analysis(opts)` | poles and margins along the flight (`b_scale`, `delay_extra`, `V_est_ratio`, fixed gains) |
| `roll_loop_sim`, `roll_flight_sim` | nonlinear simulation, frozen point / whole flight |
| `roll_backlash_analysis` | free-play limit cycle |
| `roll_fixed_gain_comparison` | fixed vs scheduled gains |
| `roll_velocity_error_analysis` | airspeed-estimate error tolerance |
Results: `results/` (see `results/README.md`).
