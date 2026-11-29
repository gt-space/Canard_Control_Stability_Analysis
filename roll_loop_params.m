function prm = roll_loop_params(k, tblfile)
%ROLL_LOOP_PARAMS  Workspace parameters of roll_loop_stability.slx at one flight point.
%
%   prm = roll_loop_params()       max-q point of roll_gain_table.mat
%   prm = roll_loop_params(k)      k-th row of roll_gain_table.schedule
%
%   Assigns the variables used by roll_loop_stability.slx in the base
%   workspace and returns them as a struct. The plant (a, b, dL) comes from
%   roll_gain_table.schedule; the gains are computed inside the model by the
%   GainSchedule subsystem exactly as on the flight computer
%       Kp = f(M_est) * Ixx / qbar_est,  Ki = wz * Kp
%   with f = roll_gain_table.Kp_qbar_over_Ixx (Mach clipped to the table),
%   M_est = V_est_ratio * M and qbar_est = V_est_ratio^2 * qbar.
%   Servo, delays and anti-windup follow roll_rl_flightdata /
%   canard_roll_envelope (ASSUMED). Loop (canard_linearization.pdf, 17.2):
%       pdot = -a p + b delta + dL,  servo 1/(tau_s s + 1) with rate and
%       travel limits, PI with back-calculation anti-windup on sat(v) - v
%       (as in the flight code; inactive in the linear region, so the
%       margins match the design loop of roll_rl_flightdata).
%   All Sched_* / GainSchedule tables are flat here (frozen point);
%   roll_loop_flight_params fills them along the flight.

if nargin < 2, tblfile = roll_gain_table_path(); end
S = load(tblfile);  g = S.roll_gain_table;  s = g.schedule;
if nargin < 1 || isempty(k), [~, k] = max(s.qbar); end

prm.k_point   = k;
prm.t_point   = s.t(k);
prm.mach      = s.mach(k);
prm.qbar      = s.qbar(k);
prm.a_roll    = s.a(k);                 % roll damping [1/s]
prm.b_roll    = s.b(k);                 % canard effectiveness [1/s^2]
prm.dL_roll   = s.dL(k);                % fin-cant disturbance [rad/s^2]
% ---- gain schedule (flight computer)
prm.fc_mach   = g.mach(:).';            % table breakpoints [-]
prm.fc_Kp_qbar_over_Ixx = g.Kp_qbar_over_Ixx(:).';
prm.wz_roll   = g.wz;                   % PI zero, Ki = wz Kp [rad/s]
prm.V_est_ratio   = 1;                  % EKF airspeed / true airspeed
prm.gain_fixed_on = 0;                  % 1 = use Kp_fixed instead of the schedule
prm.Kp_fixed  = 0;                      % [s]
prm.gain_mult = 1;                      % extra multiplier on Kp and Ki
prm.Kp_roll   = interp1(g.mach, g.Kp_qbar_over_Ixx, min(max(s.mach(k), g.mach(1)), g.mach(end))) ...
                * s.Ixx(k) / s.qbar(k); % what GainSchedule outputs here [s]
prm.Ki_roll   = prm.wz_roll*prm.Kp_roll;
prm.Tt_aw     = max(1/prm.wz_roll, 0.05);   % anti-windup tracking time [s]
% ---- servo, delays, limits
prm.tau_s     = g.tau_s;                % servo time constant [s]
prm.Td_servo  = 0.003;                  % servo dead time [s]
prm.Td_sensor = g.Td - prm.Td_servo;    % half-sample hold + gyro latency [s]
prm.pade_order = 2;                     % delay approximation used by linmod
prm.dmax      = g.dmax_deg*pi/180;      % canard travel [rad]
prm.dmax_rate = 250*pi/180;             % canard rate limit [rad/s]
prm.backlash_w = 0;                     % total canard free play servo -> canard [rad]
prm.LoopClosed = 1;                     % 1 = closed loop, 0 = open at the gyro
% ---- tables vs simulation time: flat = frozen point
prm.sched_bp  = [0 1e4];                % breakpoints [s]
prm.sched_a   = [1 1];  prm.sched_b = [1 1];   % multiply a_roll, b_roll
prm.sched_dL  = [0 0];                  % fin-cant table [rad/s^2] (frozen point: via dL_dist)
prm.sched_M   = s.mach(k)*[1 1];        % true Mach
prm.sched_q   = s.qbar(k)*[1 1];        % true dynamic pressure [Pa]
prm.sched_Ixx = s.Ixx(k)*[1 1];         % roll inertia [kg m^2]

fn = fieldnames(prm);
for i = 1:numel(fn), assignin('base', fn{i}, prm.(fn{i})); end
end
