function S = roll_loop_sim(k, over, t_end)
%ROLL_LOOP_SIM  Nonlinear simulation of roll_loop_stability.slx at one flight point.
%
%   S = roll_loop_sim(k)                     max-q point if k empty, no overrides
%   S = roll_loop_sim(k, over, t_end)        over: struct of workspace overrides,
%       e.g. struct('backlash_w', 0.5*pi/180, 'V_est_ratio', 4/3)
%       or fixed gains struct('gain_fixed_on', 1, 'Kp_fixed', 0.3)
%
%   The fin-cant disturbance dL of the flight point is applied as a step at
%   t = 0 with p_ref = 0 (worst case, as in canard_roll_envelope). Returns
%   time histories and, over the last 40% of the run, the steady oscillation
%   of p (limit-cycle amplitude and frequency).

if nargin < 2 || isempty(over), over = struct(); end
if nargin < 3 || isempty(t_end), t_end = 4; end
mdl = 'roll_loop_stability';
load_system(mdl);
prm = roll_loop_params(k);
fn = fieldnames(over);
for i = 1:numel(fn), assignin('base', fn{i}, over.(fn{i})); prm.(fn{i}) = over.(fn{i}); end

assignin('base', 'u_roll_ext', [0 0 prm.dL_roll; t_end 0 prm.dL_roll]);   % [t p_ref dL]
out = sim(mdl, 'StopTime', num2str(t_end), 'LoadExternalInput', 'on', 'ExternalInput', 'u_roll_ext', ...
          'SaveOutput', 'on', 'SaveFormat', 'Array', 'OutputSaveName', 'yout', 'SaveTime', 'on', ...
          'MaxStep', '5e-4');
y = out.yout;  t = out.tout;
S.t = t;  S.p = y(:,1);  S.d_servo = y(:,2);  S.v = y(:,3);  S.d_canard = y(:,4);
S.prm = prm;
S.peak_p = max(abs(S.p));
tail = t >= 0.6*t_end;
pt = S.p(tail);  tt = t(tail);
S.lc_amp = (max(pt) - min(pt))/2;                       % limit-cycle half amplitude [rad/s]
S.lc_mean = mean(pt);
S.lc_freq = NaN;                                        % [rad/s], upward crossings with hysteresis
if S.lc_amp > 1e-5
    hi = pt - S.lc_mean > 0.5*S.lc_amp;  lo = pt - S.lc_mean < -0.5*S.lc_amp;
    st = 0;  up = [];
    for i = 1:numel(pt)
        if lo(i), st = -1; elseif hi(i) && st == -1, st = 1; up(end+1) = i; end %#ok<AGROW>
    end
    if numel(up) >= 2, S.lc_freq = 2*pi*(numel(up) - 1)/(tt(up(end)) - tt(up(1))); end
end
S.lc_damp = (max(S.d_canard(tail)) - min(S.d_canard(tail)))/2;   % canard oscillation [rad]
phi = cumtrapz(tt, pt - S.lc_mean);
S.lc_phi = (max(phi) - min(phi))/2;                     % roll-angle oscillation [rad]
roll_loop_params();                                      % restore max-q nominal values
end
