function prm = roll_loop_flight_params(opts, tblfile)
%ROLL_LOOP_FLIGHT_PARAMS  Workspace parameters of roll_loop_stability.slx for a whole flight.
%
%   prm = roll_loop_flight_params()
%   prm = roll_loop_flight_params(opts)
%
%   Starts from roll_loop_params (servo, delays, limits, gain table) and
%   fills the Sched_* and GainSchedule tables with roll_gain_table.schedule
%   against simulation time t_sim = t_flight - t_flight(1), i.e. the
%   control-on ascent segment. a(t), b(t), dL(t) are the true plant;
%   Mach(t), qbar(t), Ixx(t) feed the flight-computer gain schedule.
%
%   opts fields (defaults)
%     V_est_ratio 1   EKF airspeed / true airspeed (Mach and qbar estimates)
%     Kp          []  fixed gain instead of the schedule (Ki = wz Kp)
%     gain_mult   1   extra multiplier on Kp and Ki
%     b_scale     1   true canard effectiveness / model
%     dL_scale    1   true fin-cant disturbance / sizer value

if nargin < 1 || isempty(opts), opts = struct(); end
if nargin < 2, tblfile = roll_gain_table_path(); end
def = struct('V_est_ratio', 1, 'Kp', [], 'gain_mult', 1, 'b_scale', 1, 'dL_scale', 1);
fn = fieldnames(def);
for i = 1:numel(fn), if ~isfield(opts, fn{i}), opts.(fn{i}) = def.(fn{i}); end, end

prm = roll_loop_params([], tblfile);
S = load(tblfile);  s = S.roll_gain_table.schedule;

prm.t0_flight = s.t(1);
prm.t_end     = s.t(end) - s.t(1);
prm.sched_bp  = s.t(:).' - s.t(1);
prm.sched_a   = s.a(:).';
prm.sched_b   = opts.b_scale*s.b(:).';
prm.sched_dL  = opts.dL_scale*s.dL(:).';
prm.sched_M   = s.mach(:).';
prm.sched_q   = s.qbar(:).';
prm.sched_Ixx = s.Ixx(:).';
[prm.a_roll, prm.b_roll] = deal(1);
prm.V_est_ratio = opts.V_est_ratio;
prm.gain_mult   = opts.gain_mult;
if ~isempty(opts.Kp), prm.gain_fixed_on = 1;  prm.Kp_fixed = opts.Kp; end

fn = fieldnames(prm);
for i = 1:numel(fn), assignin('base', fn{i}, prm.(fn{i})); end
end
