function E = roll_velocity_error_analysis(opts)
%ROLL_VELOCITY_ERROR_ANALYSIS  How wrong may the EKF airspeed be before the scheduled roll loop fails?
%
%   E = roll_velocity_error_analysis()
%   E = roll_velocity_error_analysis(struct('savedir', 'results'))
%
%   Everything is run on roll_loop_stability.slx with the flight-computer
%   gain schedule inside the model (GainSchedule subsystem):
%       Kp = f(M_est) * Ixx / qbar_est,  Ki = wz Kp,
%       M_est = eps * M,  qbar_est = eps^2 * qbar   (eps = V_est/V_true, altitude correct)
%   set through the workspace variable V_est_ratio = eps.
%
%   STEP 1  linmod sweep of eps at frozen flight points: closed-loop poles,
%           phase and gain margin vs eps; the interval of eps around 1 that
%           keeps the loop stable / PM >= 45 deg & GM >= 6 dB / PM >= 30 deg
%           & GM >= 6 dB (edges interpolated in log eps).
%   STEP 2  fin-cant step at the frozen point nearest Mach 3 for several eps.
%   STEP 3  whole-flight simulation (roll_flight_sim) for several eps.
%
%   opts fields (defaults)
%     ks        []   schedule rows for STEP 1 (default every 10th row, Mach 1,
%                    max q, max Mach, last row)
%     eps       logspace(log10(0.3), log10(3), 31) and 1
%     eps_sim   [0.6 0.8 1 4/3 2]   values for STEP 2 and 3
%     plot      true
%     savedir   ''   if set, figures (PNG) and tables (CSV) are written there

if nargin < 1, opts = struct(); end
S0 = load(roll_gain_table_path());  s = S0.roll_gain_table.schedule;
N = numel(s.t);
[~, iq] = max(s.qbar);  [~, it] = min(abs(s.mach - 1));  [~, i5] = max(s.mach);  [~, k3] = min(abs(s.mach - 3));
def = struct('ks', unique([1:10:N, it, iq, i5, N]), 'eps', unique([logspace(log10(0.3), log10(3), 31), 1]), ...
             'eps_sim', [0.6 0.8 1 4/3 2], 'plot', true, 'savedir', '');
fn = fieldnames(def);
for i = 1:numel(fn), if ~isfield(opts, fn{i}) || isempty(opts.(fn{i})), opts.(fn{i}) = def.(fn{i}); end, end
ks = opts.ks(:).';  ep = opts.eps(:).';  ne = numel(ep);  nk = numel(ks);
crit = {'stable', 'PM>=45 & GM>=6dB', 'PM>=30 & GM>=6dB'};
ws = warning('off', 'all');

%% ---- STEP 1: eps sweep at frozen points ------------------------------
[E.pm, E.gm, E.maxRe] = deal(nan(nk, ne));
E.eps_lo = nan(nk, 3);  E.eps_hi = E.eps_lo;
for j = 1:nk
    R = roll_loop_stability_analysis(struct('quiet', true, 'ks', repmat(ks(j), 1, ne), 'V_est_ratio', ep));
    E.pm(j,:) = R.pm.';  E.gm(j,:) = R.gm.';  E.maxRe(j,:) = R.maxRe.';
    m = {-E.maxRe(j,:), min(E.pm(j,:) - 45, 4*(E.gm(j,:) - 6)), min(E.pm(j,:) - 30, 4*(E.gm(j,:) - 6))};
    for c = 1:3, [E.eps_lo(j,c), E.eps_hi(j,c)] = interval(ep, m{c}); end
end
E.ks = ks;  E.t = s.t(ks);  E.mach = s.mach(ks);  E.eps = ep;  E.crit = crit;

%% ---- STEP 2: fin-cant step at Mach ~3 --------------------------------
es = opts.eps_sim;  ns = numel(es);
E.k3 = k3;  E.step = struct('eps', es, 'peak', nan(1, ns), 'pm', nan(1, ns), 'gm', nan(1, ns));
for i = 1:ns
    Sv = roll_loop_sim(k3, struct('V_est_ratio', es(i)), 4);
    Rv = roll_loop_stability_analysis(struct('quiet', true, 'ks', k3, 'V_est_ratio', es(i)));
    E.step.peak(i) = Sv.peak_p*180/pi;  E.step.pm(i) = Rv.pm;  E.step.gm(i) = Rv.gm;
    E.step.t{i} = Sv.t;  E.step.p{i} = Sv.p*180/pi;
end

%% ---- STEP 3: whole flight ---------------------------------------------
E.flight = struct('eps', es, 'peak', nan(1, ns), 'max_after10', nan(1, ns), 'sat_time', nan(1, ns));
for i = 1:ns
    Sf = roll_flight_sim(struct('V_est_ratio', es(i)));
    tl = Sf.t > 10;
    E.flight.peak(i) = Sf.peak_p*180/pi;  E.flight.max_after10(i) = max(abs(Sf.p(tl)))*180/pi;
    E.flight.sat_time(i) = Sf.sat_time;  E.flight.t{i} = Sf.t;  E.flight.p{i} = Sf.p*180/pi;
end
warning(ws);  roll_loop_params();

%% ---- report -------------------------------------------------------------
fprintf('\n--- Airspeed estimate error, roll_loop_stability.slx (V_est_ratio), %d frozen points ---\n', nk);
fprintf('%7s %6s', 't [s]', 'Mach');  fprintf('   %-20s', crit{:});  fprintf('\n');
for j = 1:nk
    fprintf('%7.1f %6.2f', E.t(j), E.mach(j));
    for c = 1:3, fprintf('   %5.2f - %-12s', E.eps_lo(j,c), edge_str(E.eps_hi(j,c), ep(end))); end
    fprintf('\n');
end
fprintf('Worst point over the flight (V_est/V_true):\n');
for c = 1:3
    fprintf('  %-18s %.2f - %s\n', crit{c}, max(E.eps_lo(:,c)), edge_str(min(E.eps_hi(:,c)), ep(end)));
end
fprintf('\nFin-cant step at t = %.1f s, Mach %.2f:\n', s.t(k3), s.mach(k3));
fprintf('  %8s %8s %8s %14s\n', 'V_est/V', 'PM', 'GM [dB]', 'peak |p| deg/s');
fprintf('  %8.2f %8.1f %8.1f %14.2f\n', [es; E.step.pm; E.step.gm; E.step.peak]);
fprintf('Whole flight:\n  %8s %14s %18s %10s\n', 'V_est/V', 'peak |p| deg/s', 'max |p| t>10 s', 'sat [s]');
fprintf('  %8.2f %14.2f %18.3f %10.2f\n', [es; E.flight.peak; E.flight.max_after10; E.flight.sat_time]);

%% ---- figures and files ---------------------------------------------------
if ~opts.plot && isempty(opts.savedir), return; end
cs = lines(max(nk, ns));
ck = turbo(nk + 2);  ck = ck(2:end-1, :);              % flight points: colour by time
f(1) = figure('Name', 'Margins vs airspeed error', 'Color', 'w', 'Position', [40 40 1150 450]);
subplot(1,2,1); hold on; grid on
for j = 1:nk, plot(ep, E.pm(j,:), 'Color', ck(j,:), 'LineWidth', 1.2); end
yline(45, 'r--'); yline(30, 'r:'); xline(1, 'k:'); set(gca, 'XScale', 'log'); ylim([-20 80]);
xlabel('V_{est} / V_{true}'); ylabel('phase margin [deg]'); title('Phase margin vs airspeed estimate error');
lg = arrayfun(@(t, m) sprintf('t=%.1fs M%.2f', t, m), E.t, E.mach, 'UniformOutput', false);
legend(lg, 'Location', 'eastoutside', 'FontSize', 7);
subplot(1,2,2); hold on; grid on
for j = 1:nk, plot(ep, E.gm(j,:), 'Color', ck(j,:), 'LineWidth', 1.2); end
yline(6, 'r--'); xline(1, 'k:'); set(gca, 'XScale', 'log');
xlabel('V_{est} / V_{true}'); ylabel('gain margin [dB]'); title('Gain margin vs airspeed estimate error');

f(2) = figure('Name', 'Allowed airspeed error along the flight', 'Color', 'w', 'Position', [60 60 800 450]);
hold on; grid on;  cc = {[0.85 0.85 0.85], [0.6 0.75 1], [0.2 0.45 0.9]};
[~, o] = sort(E.t);
for c = [1 3 2]
    lo = E.eps_lo(o,c);  hi = E.eps_hi(o,c);  tt = E.t(o);
    fill([tt; flipud(tt)], [lo; flipud(hi)], cc{c}, 'EdgeColor', 'none', 'FaceAlpha', 0.8);
end
yline(1, 'k:'); set(gca, 'YScale', 'log'); ylim([ep(1) ep(end)]);
xlabel('flight time [s]'); ylabel('allowed V_{est} / V_{true}');
legend(crit([1 3 2]), 'Location', 'best'); title('Airspeed estimate error that keeps each criterion');

f(3) = figure('Name', 'Fin-cant step vs airspeed error', 'Color', 'w', 'Position', [80 80 800 420]);
hold on; grid on
for i = 1:ns, plot(E.step.t{i}, E.step.p{i}, 'Color', cs(i,:), 'LineWidth', 1.3); end
xlim([0 2]); xlabel('t [s]'); ylabel('p [deg/s]');
title(sprintf('Fin-cant step at t = %.1f s, Mach %.2f', s.t(k3), s.mach(k3)));
legend(arrayfun(@(e, pm) sprintf('V_{est}/V = %.2f (PM %.1f^\\circ)', e, pm), es, E.step.pm, 'UniformOutput', false), 'Location', 'best');

f(4) = figure('Name', 'Whole flight vs airspeed error', 'Color', 'w', 'Position', [100 100 900 420]);
hold on; grid on
for i = 1:ns, semilogy(E.flight.t{i}, max(abs(E.flight.p{i}), 1e-3), 'Color', cs(i,:), 'LineWidth', 1.1); end
set(gca, 'YScale', 'log'); ylim([1e-3 10]); xlabel('flight time [s]'); ylabel('|p| [deg/s]');
title('Whole flight, scheduled gains with airspeed estimate error');
legend(arrayfun(@(e) sprintf('V_{est}/V = %.2f', e), es, 'UniformOutput', false), 'Location', 'best');

if ~isempty(opts.savedir)
    if ~isfolder(opts.savedir), mkdir(opts.savedir); end
    nm = {'airspeed_margins_vs_error', 'airspeed_allowed_error_vs_time', 'airspeed_step_mach3', 'airspeed_whole_flight'};
    for i = 1:4, exportgraphics(f(i), fullfile(opts.savedir, [nm{i} '.png']), 'Resolution', 150); end
    T = table(E.t, E.mach, E.eps_lo(:,1), E.eps_hi(:,1), E.eps_lo(:,2), E.eps_hi(:,2), E.eps_lo(:,3), E.eps_hi(:,3), ...
        'VariableNames', {'t_s', 'mach', 'stable_lo', 'stable_hi', 'PM45_GM6_lo', 'PM45_GM6_hi', 'PM30_GM6_lo', 'PM30_GM6_hi'});
    writetable(T, fullfile(opts.savedir, 'airspeed_allowed_error.csv'));
    T2 = table(es(:), E.step.pm(:), E.step.gm(:), E.step.peak(:), E.flight.peak(:), E.flight.max_after10(:), E.flight.sat_time(:), ...
        'VariableNames', {'V_est_ratio', 'PM_mach3_deg', 'GM_mach3_dB', 'step_peak_mach3_degps', 'flight_peak_degps', 'flight_max_after10s_degps', 'flight_sat_s'});
    writetable(T2, fullfile(opts.savedir, 'airspeed_sim_cases.csv'));
    Tm = array2table([ep(:) E.pm.'], 'VariableNames', [{'V_est_ratio'}, strcat('PM_', matlab.lang.makeValidName(lg(:).'))]);
    writetable(Tm, fullfile(opts.savedir, 'airspeed_pm_vs_error.csv'));
end
if ~opts.plot, close(f); end
end

function [lo, hi] = interval(ep, m)
% contiguous interval around eps = 1 where m >= 0, edges interpolated in log(eps)
i1 = find(ep == 1, 1);  lo = NaN;  hi = NaN;
if isempty(i1) || ~(m(i1) >= 0), return; end
a = find(~(m(1:i1) >= 0), 1, 'last');  b = find(~(m(i1:end) >= 0), 1) + i1 - 1;
x = log(ep);
if isempty(a), lo = ep(1); else, lo = exp(x(a) + (x(a+1) - x(a))*m(a)/(m(a) - m(a+1))); end
if isempty(b), hi = ep(end); else, hi = exp(x(b-1) + (x(b) - x(b-1))*m(b-1)/(m(b-1) - m(b))); end
end

function s = edge_str(v, emax)
if v >= emax, s = sprintf('>=%.2f', emax); else, s = sprintf('%.2f', v); end
end
