function B = roll_backlash_analysis(bw_deg, ks, t_end)
%ROLL_BACKLASH_ANALYSIS  Canard free-play limit cycle of the scheduled PI roll loop.
%
%   B = roll_backlash_analysis()
%   B = roll_backlash_analysis(bw_deg, ks, t_end)
%       bw_deg  total free play [deg]           (default [0 0.1 0.25 0.5 1 2])
%       ks      rows of roll_gain_table.schedule (default: first point,
%               Mach ~1, max q, last point)
%
%   Runs roll_loop_stability.slx (servo-side angle sensor, no aero preload
%   on the canard = worst case) with the fin-cant step of each flight point
%   and reports the steady limit cycle: roll-rate amplitude, period, roll
%   angle and canard oscillation.

S0 = load(roll_gain_table_path());  s = S0.roll_gain_table.schedule;
if nargin < 1 || isempty(bw_deg), bw_deg = [0 0.1 0.25 0.5 1 2]; end
if nargin < 2 || isempty(ks)
    [~, iq] = max(s.qbar);  [~, it] = min(abs(s.mach - 1));
    ks = unique([1, it, iq, numel(s.t)], 'stable');
end
if nargin < 3 || isempty(t_end), t_end = 30; end
ws = warning('off', 'Simulink:Engine:UsingDefaultMaxStepSize');

nb = numel(bw_deg);  nk = numel(ks);
[B.amp_p, B.period, B.amp_phi, B.amp_canard, B.peak_p] = deal(nan(nb, nk));
B.bw_deg = bw_deg(:);  B.k = ks(:).';  B.t = s.t(ks);  B.mach = s.mach(ks);  B.qbar = s.qbar(ks);
for j = 1:nk
    for i = 1:nb
        S = roll_loop_sim(ks(j), struct('backlash_w', bw_deg(i)*pi/180), t_end);
        B.amp_p(i,j) = S.lc_amp*180/pi;
        B.period(i,j) = 2*pi/S.lc_freq;
        B.amp_phi(i,j) = S.lc_phi*180/pi;
        B.amp_canard(i,j) = S.lc_damp*180/pi;
        B.peak_p(i,j) = S.peak_p*180/pi;
    end
end
warning(ws);

fprintf('\n--- Canard free play: steady limit cycle (servo-side sensor, no preload) ---\n');
for j = 1:nk
    fprintf('t = %.1f s, Mach %.2f, q = %.0f kPa\n', B.t(j), B.mach(j), B.qbar(j)/1e3);
    fprintf('  %8s %12s %10s %12s %12s %12s\n', 'bl [deg]', '|p| [deg/s]', 'T [s]', '|phi| [deg]', 'canard[deg]', 'peak p');
    for i = 1:nb
        fprintf('  %8.2f %12.3f %10.2f %12.3f %12.3f %12.2f\n', bw_deg(i), B.amp_p(i,j), B.period(i,j), ...
                B.amp_phi(i,j), B.amp_canard(i,j), B.peak_p(i,j));
    end
end
end
