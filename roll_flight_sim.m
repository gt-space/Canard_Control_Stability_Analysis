function S = roll_flight_sim(opts, over)
%ROLL_FLIGHT_SIM  Whole-flight simulation of roll_loop_stability.slx with time-varying a, b, dL, Kp, Ki.
%
%   S = roll_flight_sim()                    scheduled gains, nominal plant
%   S = roll_flight_sim(opts, over)          opts: see roll_loop_flight_params
%                                            over: extra workspace overrides,
%                                            e.g. struct('backlash_w', 0.5*pi/180)
%
%   Control-on ascent segment of roll_gain_table.schedule, p_ref = 0, the
%   fin-cant moment builds up with q through the Sched_dL table, the loop
%   starts at rest (p = 0, canard at 0). Times in S.t are flight times.

if nargin < 1, opts = []; end
if nargin < 2 || isempty(over), over = struct(); end
mdl = 'roll_loop_stability';
load_system(mdl);
prm = roll_loop_flight_params(opts);
fn = fieldnames(over);
for i = 1:numel(fn), assignin('base', fn{i}, over.(fn{i})); prm.(fn{i}) = over.(fn{i}); end

assignin('base', 'u_roll_ext', [0 0 0; prm.t_end 0 0]);   % [t p_ref dL_dist]: no extra disturbance
out = sim(mdl, 'StopTime', num2str(prm.t_end), 'LoadExternalInput', 'on', 'ExternalInput', 'u_roll_ext', ...
          'SaveOutput', 'on', 'SaveFormat', 'Array', 'OutputSaveName', 'yout', 'SaveTime', 'on', ...
          'MaxStep', '1e-3');
y = out.yout;
S.t = out.tout + prm.t0_flight;  S.p = y(:,1);  S.d_servo = y(:,2);  S.v = y(:,3);  S.d_canard = y(:,4);
S.prm = prm;
S.peak_p = max(abs(S.p));
S.sat_time = sum(diff(S.t).*(abs(S.v(1:end-1)) > prm.dmax));
roll_loop_params();                                        % back to the frozen max-q point
end
