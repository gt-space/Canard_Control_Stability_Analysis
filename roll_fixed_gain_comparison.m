function F = roll_fixed_gain_comparison(opts)
%ROLL_FIXED_GAIN_COMPARISON  Scheduled PI gains vs fixed gains along the flight.
%
%   F = roll_fixed_gain_comparison()
%
%   Fixed gains are the scheduled gains frozen at one design point:
%     - first point with control on (low q),
%     - Mach ~0.6 (ref_V = 200 m/s of canard_roll_envelope),
%     - max q.
%   For each gain set:
%     1. linear: closed-loop poles and open-loop margins of
%        roll_loop_stability.slx at every second schedule point
%        (roll_loop_stability_analysis with opts.Kp/Ki),
%     2. nonlinear: fin-cant step at four flight points (roll_loop_sim):
%        peak |p|, time until |p| stays below 1 deg/s, canard saturation.

if nargin < 1, opts = struct(); end
if ~isfield(opts, 'plot'), opts.plot = true; end
S0 = load(roll_gain_table_path());  s = S0.roll_gain_table.schedule;
N = numel(s.t);
[~, iq] = max(s.qbar);  [~, i06] = min(abs(s.mach - 0.6));  [~, it] = min(abs(s.mach - 1));
kd = [1, i06, iq];
F.names = {'scheduled', sprintf('fixed @ M%.2f (t=%.0fs)', s.mach(1), s.t(1)), ...
           sprintf('fixed @ M%.2f (t=%.1fs)', s.mach(i06), s.t(i06)), ...
           sprintf('fixed @ max q (M%.2f)', s.mach(iq))};
F.Kp = [NaN, s.Kp(kd).'];  F.Ki = [NaN, s.Ki(kd).'];
ks = unique([1:2:N, iq, N]);
ksim = unique([1, it, iq, N], 'stable');
F.ksim = ksim;  F.t_sim = s.t(ksim);  F.mach_sim = s.mach(ksim);
ng = numel(F.names);  ws = warning('off', 'Simulink:Engine:UsingDefaultMaxStepSize');

for g = 1:ng
    o = struct('quiet', true, 'ks', ks);
    if g > 1, o.Kp = F.Kp(g);  o.Ki = F.Ki(g); end
    F.lin(g) = roll_loop_stability_analysis(o);
    for j = 1:numel(ksim)
        over = struct();
        if g > 1
            over = struct('gain_fixed_on', 1, 'Kp_fixed', F.Kp(g), 'wz_roll', F.Ki(g)/F.Kp(g), ...
                          'Tt_aw', max(F.Kp(g)/F.Ki(g), 0.05));
        end
        S = roll_loop_sim(ksim(j), over, 6);
        F.peak(g,j) = S.peak_p*180/pi;
        above = abs(S.p) > 1*pi/180;
        if any(isnan(S.p)) || abs(S.p(end)) > 1*pi/180, F.t1(g,j) = Inf;
        elseif any(above), F.t1(g,j) = S.t(find(above, 1, 'last'));
        else, F.t1(g,j) = 0; end
        F.sat(g,j) = mean(abs(S.v) > S.prm.dmax);
        F.final(g,j) = S.p(end)*180/pi;
    end
end
warning(ws);

fprintf('\n--- Fixed vs scheduled PI gains ---\n');
fprintf('%-28s %10s %10s %9s %9s %9s %12s\n', 'gain set', 'Kp [s]', 'Ki', 'stable', 'min PM', 'min GM', 'max Re(pole)');
for g = 1:ng
    L = F.lin(g);
    fprintf('%-28s %10.4g %10.4g %9s %9.1f %9.1f %12.2f\n', F.names{g}, F.Kp(g), F.Ki(g), ...
            yesno(all(L.maxRe < 0)), min(L.pm), min(L.gm), max(L.maxRe));
    if any(L.maxRe >= 0)
        fprintf('%28s unstable for t = %.1f-%.1f s (Mach %.2f-%.2f)\n', '', min(L.t(L.maxRe >= 0)), ...
                max(L.t(L.maxRe >= 0)), min(L.mach(L.maxRe >= 0)), max(L.mach(L.maxRe >= 0)));
    end
end
fprintf('\nFin-cant step (p_ref = 0): peak |p| [deg/s] / time until |p| < 1 deg/s [s]\n');
fprintf('%-28s', '');  fprintf('   t=%4.1fs M%4.2f   ', [F.t_sim(:) F.mach_sim(:)].');  fprintf('\n');
for g = 1:ng
    fprintf('%-28s', F.names{g});
    for j = 1:numel(ksim), fprintf('  %7.2f / %6.2f   ', F.peak(g,j), F.t1(g,j)); end
    fprintf('\n');
end

if opts.plot
    cs = {'k', [0.85 0.4 0], [0.2 0.6 0.2], 'b'};
    figure('Name', 'Fixed vs scheduled gains', 'Color', 'w', 'Position', [60 60 1200 420]);
    subplot(1,2,1); hold on; grid on
    for g = 1:ng, plot(F.lin(g).t, F.lin(g).pm, 'Color', cs{g}, 'LineWidth', 1.3); end
    yline(45, 'r:'); yline(0, 'r'); ylim([-60 90]); xlabel('t [s]'); ylabel('PM [deg]');
    title('Phase margin along the flight'); legend(F.names, 'Location', 'best');
    subplot(1,2,2); hold on; grid on
    for g = 1:ng, plot(F.lin(g).t, F.lin(g).maxRe, 'Color', cs{g}, 'LineWidth', 1.3); end
    yline(0, 'r'); xlabel('t [s]'); ylabel('max Re(\lambda) [1/s]');
    title('Slowest closed-loop pole (> 0 unstable)');
end
end

function s = yesno(x)
if x, s = 'yes'; else, s = 'NO'; end
end
