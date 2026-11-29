function E = roll_velocity_error_analysis(opts)
%ROLL_VELOCITY_ERROR_ANALYSIS  How wrong may the EKF airspeed be before the scheduled roll loop fails?
%
%   E = roll_velocity_error_analysis()
%
%   The flight computer schedules (roll_gain_table usage string)
%       Kp = f(M_est) * Ixx / qbar_est,   f(M) = K / (G dCN/ddelta(M)),  Ki = wz Kp
%   while the true canard effectiveness is b = qbar G dCN/ddelta(M) / Ixx.
%   With airspeed V_est = eps * V_true at the correct altitude (same rho and
%   speed of sound, so M_est = eps * M_true and qbar_est = eps^2 qbar_true),
%   the realised loop gain is the design gain times
%       r(eps) = dCN/ddelta(M_true) / (eps^2 dCN/ddelta(eps M_true)).
%
%   STEP 1  gain-multiplier sweep of roll_loop_stability.slx (linmod, Pade
%           delays, with anti-windup) at several flight points: the range
%           of r that keeps the loop stable / meets PM >= 45 deg & GM >= 6 dB
%           / meets PM >= 30 deg & GM >= 6 dB.
%   STEP 2  map those r ranges to eps = V_est/V_true along the flight.
%   Altitude (rho) is assumed correct; the Mach table is clamped at its ends.
%
%   opts fields (defaults): plot true, ksweep [] (first, Mach 1, max q, Mach~5, last)

if nargin < 1, opts = struct(); end
if ~isfield(opts, 'plot'), opts.plot = true; end
S0 = load(roll_gain_table_path());  g = S0.roll_gain_table;  s = g.schedule;
N = numel(s.t);
[~, iq] = max(s.qbar);  [~, it] = min(abs(s.mach - 1));  [~, i5] = max(s.mach);
if ~isfield(opts, 'ksweep') || isempty(opts.ksweep), opts.ksweep = unique([1, it, iq, i5, N]); end
ksw = opts.ksweep;

%% ---- STEP 1: acceptable loop-gain multiplier at each sweep point --------
gs = logspace(-2, log10(30), 41);
crit = {'stable', 'PM>=45 & GM>=6dB', 'PM>=30 & GM>=6dB'};
E.r_lo = nan(numel(ksw), 3);  E.r_hi = E.r_lo;
for j = 1:numel(ksw)
    R = roll_loop_stability_analysis(struct('quiet', true, 'ks', repmat(ksw(j), 1, numel(gs)), 'gain_scale', gs));
    ok = [R.maxRe < 0, R.maxRe < 0 & R.pm >= 45 & R.gm >= 6, R.maxRe < 0 & R.pm >= 30 & R.gm >= 6];
    for c = 1:3
        [E.r_lo(j,c), E.r_hi(j,c)] = edge_interval(gs(:), ok(:,c), R, c);
    end
    E.sweep(j) = R;
end
E.ksweep = ksw;  E.t_sweep = s.t(ksw);  E.mach_sweep = s.mach(ksw);  E.crit = crit;

%% ---- STEP 2: map to airspeed error along the flight ------------------
cnd = @(M) interp1(g.mach, g.dCN_ddelta, min(max(M, g.mach(1)), g.mach(end)));
r_of = @(eps, M) cnd(M) ./ (eps.^2 .* cnd(eps.*M));
epsg = logspace(log10(0.3), log10(3), 2001);
E.t = s.t(:);  E.mach = s.mach(:);
E.eps_lo = nan(N, 3);  E.eps_hi = E.eps_lo;
for c = 1:3
    rlo = interp1(E.t_sweep, E.r_lo(:,c), E.t, 'linear', 'extrap');
    rhi = interp1(E.t_sweep, E.r_hi(:,c), E.t, 'linear', 'extrap');
    for k = 1:N
        r = r_of(epsg, s.mach(k));
        ok = r >= rlo(k) & r <= rhi(k);
        i1 = find(epsg >= 1, 1);
        if ~ok(i1), continue; end
        a = find(~ok(1:i1), 1, 'last');  b = find(~ok(i1:end), 1) + i1 - 1;
        if isempty(a), E.eps_lo(k,c) = epsg(1); else, E.eps_lo(k,c) = epsg(a+1); end
        if isempty(b), E.eps_hi(k,c) = epsg(end); else, E.eps_hi(k,c) = epsg(b-1); end
    end
end
E.r_of = r_of;

%% ---- report -------------------------------------------------------------
fprintf('\n--- Acceptable loop-gain multiplier r (realised / designed) ---\n');
fprintf('%8s %6s', 't [s]', 'Mach');  fprintf('   %-22s', crit{:});  fprintf('\n');
for j = 1:numel(ksw)
    fprintf('%8.1f %6.2f', E.t_sweep(j), E.mach_sweep(j));
    for c = 1:3, fprintf('   %6.3f - %-13.3f', E.r_lo(j,c), E.r_hi(j,c)); end
    fprintf('\n');
end
fprintf('\n--- Acceptable airspeed estimate V_est/V_true (altitude correct) ---\n');
for c = 1:3
    fprintf('%-18s: V_est/V_true from %.2f to %.2f over the whole flight (worst point)\n', crit{c}, ...
            max(E.eps_lo(:,c)), min(E.eps_hi(:,c)));
end
fprintf('\nExamples (r = realised loop gain / design gain):\n');
ex = [3 4; 4 3; 3 2; 1 1.3; 1 0.7; 0.9 1.2; 2 2.5];
for i = 1:size(ex, 1)
    fprintf('  true Mach %.1f, EKF Mach %.1f: r = %.2f\n', ex(i,1), ex(i,2), r_of(ex(i,2)/ex(i,1), ex(i,1)));
end

if opts.plot
    figure('Name', 'Airspeed estimate tolerance', 'Color', 'w', 'Position', [60 60 1200 450]);
    subplot(1,2,1); hold on; grid on
    cs = {[0.8 0.2 0.2], 'b', [0.2 0.6 0.2]};
    for c = 1:3
        plot(E.mach, E.eps_hi(:,c), '-', E.mach, E.eps_lo(:,c), '-', 'Color', cs{c}, 'LineWidth', 1.4);
    end
    yline(1, 'k:'); set(gca, 'YScale', 'log'); ylim([0.3 3]);
    xlabel('true Mach'); ylabel('V_{est} / V_{true}');
    title('Allowed airspeed error (band between curves)');
    h = findobj(gca, 'Type', 'line');  legend(flipud(h([6 4 2])), crit, 'Location', 'best');
    subplot(1,2,2); hold on; grid on
    Mt = linspace(0.3, 5, 200);  Me = linspace(0.3, 6, 200);
    [MT, ME] = meshgrid(Mt, Me);
    Rr = r_of(ME./MT, MT);
    contourf(MT, ME, log10(Rr), 30, 'LineColor', 'none'); colorbar;
    contour(MT, ME, Rr, [median(E.r_lo(:,2)) median(E.r_hi(:,2))], 'b', 'LineWidth', 1.6);
    contour(MT, ME, Rr, [median(E.r_hi(:,1)) median(E.r_hi(:,1))], 'r', 'LineWidth', 1.6);
    plot(Mt, Mt, 'k:');  plot(3, 4, 'kx', 'MarkerSize', 10, 'LineWidth', 2);
    xlabel('true Mach'); ylabel('EKF Mach'); title('log_{10} r  (blue: PM45/GM6 band, red: stability limit)');
end
end

function [lo, hi] = edge_interval(gs, ok, ~, ~)
% contiguous interval of ok around gain 1, edges interpolated in log(gain)
i1 = find(gs >= 1, 1);
lo = NaN;  hi = NaN;
if ~ok(i1) && ~ok(i1-1), return; end
if ~ok(i1), i1 = i1 - 1; end
a = find(~ok(1:i1), 1, 'last');  b = find(~ok(i1:end), 1) + i1 - 1;
if isempty(a), lo = gs(1); else, lo = sqrt(gs(a)*gs(a+1)); end
if isempty(b), hi = gs(end); else, hi = sqrt(gs(b-1)*gs(b)); end
end
