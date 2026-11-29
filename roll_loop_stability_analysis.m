function R = roll_loop_stability_analysis(opts)
%ROLL_LOOP_STABILITY_ANALYSIS  Frozen-point stability of the PI roll loop in roll_loop_stability.slx.
%
%   R = roll_loop_stability_analysis()
%   R = roll_loop_stability_analysis(struct('plot', false))
%
%   For every row of roll_gain_table.schedule (scheduled gains along the
%   flight) the Simulink model is linearized with linmod (delays as Pade-2):
%     1. closed loop (LoopClosed = 1): poles, max real part, dominant damping
%     2. open loop at the gyro (LoopClosed = 0): L(jw) = p/e, gain margin,
%        phase margin, crossover frequency, delay margin
%   The open loop is computed twice: with the anti-windup path and without
%   it (Tt -> inf, the loop roll_rl_flightdata designed on). The model uses
%   sat(v) - v, which is zero in the linear region, so both must agree; a
%   difference means the anti-windup acts on the linear loop (Eq. 51).
%   A Routh check (Eq. 52, no delay) is reported as a cross-check.
%   Needs only MATLAB + Simulink.
%
%   opts fields (defaults)
%     plot true
%     Kp, Ki      []  fixed gains instead of the schedule (scalars)
%     gain_scale  1   multiplier on Kp and Ki (scalar or one per point)
%     V_est_ratio 1   EKF airspeed / true airspeed seen by the gain schedule
%                     (scalar or one per point)
%     b_scale     1   true canard effectiveness / model (eta error), gains unchanged
%     delay_extra 0   extra delay added to GyroDelay [s]
%     ks          []  rows of the schedule to analyse (default all)
%     quiet       false

if nargin < 1, opts = struct(); end
def = struct('plot', true, 'Kp', [], 'Ki', [], 'gain_scale', 1, 'V_est_ratio', 1, 'b_scale', 1, ...
             'delay_extra', 0, 'ks', [], 'quiet', false);
fn = fieldnames(def);
for i = 1:numel(fn), if ~isfield(opts, fn{i}), opts.(fn{i}) = def.(fn{i}); end, end
mdl = 'roll_loop_stability';
load_system(mdl);
S = load(roll_gain_table_path());  s = S.roll_gain_table.schedule;
ks = opts.ks;  if isempty(ks), ks = 1:numel(s.t); end
N = numel(ks);
gsc = opts.gain_scale(:).*ones(N, 1);
vsc = opts.V_est_ratio(:).*ones(N, 1);
w = logspace(-1, 4, 4000);

R.t = s.t(ks);  R.mach = s.mach(ks);  R.qbar = s.qbar(ks);  R.ks = ks(:);  R.gain_scale = gsc;
[R.maxRe, R.zetaDom, R.wnDom, R.routh, R.pm, R.gm, R.wc, R.dm, R.pm_noAW, R.gm_noAW] = deal(nan(N, 1));
R.poles = cell(N, 1);
ws = warning('off', 'Simulink:Engine:UsingDefaultMaxStepSize');
for k = 1:N
    prm = roll_loop_params(ks(k));
    prm.gain_mult = gsc(k);  prm.V_est_ratio = vsc(k);
    prm.b_roll = opts.b_scale*prm.b_roll;                 % true canard effectiveness (eta error)
    prm.Td_sensor = prm.Td_sensor + opts.delay_extra;     % extra delay on GyroDelay
    assignin('base', 'b_roll', prm.b_roll);  assignin('base', 'Td_sensor', prm.Td_sensor);
    if ~isempty(opts.Kp)                                  % fixed gains replace the schedule
        prm.gain_fixed_on = 1;  prm.Kp_fixed = opts.Kp;  prm.wz_roll = opts.Ki/opts.Kp;
    end
    prm.Kp_roll = kp_model(prm);  prm.Ki_roll = prm.wz_roll*prm.Kp_roll;   % for the Routh check
    prm.Tt_aw = max(1/prm.wz_roll, 0.05);
    for f = {'gain_fixed_on', 'Kp_fixed', 'wz_roll', 'gain_mult', 'V_est_ratio', 'Tt_aw'}
        assignin('base', f{1}, prm.(f{1}));
    end
    % ---- closed loop
    assignin('base', 'LoopClosed', 1);
    [A, ~, ~, ~] = linmod(mdl);
    ev = eig(A);
    ev = ev(abs(ev) < 500);                               % keep loop poles, drop fast Pade poles
    R.poles{k} = ev;
    R.maxRe(k) = max(real(eig(A)));
    osc = ev(imag(ev) > 1e-6);
    if ~isempty(osc)
        [~, j] = max(real(osc));
        R.wnDom(k) = abs(osc(j));  R.zetaDom(k) = -real(osc(j))/abs(osc(j));
    end
    R.routh(k) = routh_ok(prm);
    % ---- open loop at the gyro, with and without anti-windup path
    assignin('base', 'LoopClosed', 0);
    [A, B, C, D] = linmod(mdl);
    L = freq(A, B(:,1), C(5,:), D(5,1), w);               % p_ref -> p_meas (after the gyro delay)
    [R.gm(k), R.pm(k), R.wc(k)] = margins(L, w);
    assignin('base', 'Tt_aw', Inf);
    [A, B, C, D] = linmod(mdl);
    L0 = freq(A, B(:,1), C(5,:), D(5,1), w);
    [R.gm_noAW(k), R.pm_noAW(k)] = margins(L0, w);
end
R.dm = R.pm*pi/180 ./ R.wc * 1e3;                         % delay margin [ms]
warning(ws);
roll_loop_params();                                       % leave the max-q point in the workspace

[~, iq] = max(R.qbar);
if opts.quiet, opts.plot = false; end
if ~opts.quiet
fprintf('\n--- PI roll loop, %d frozen flight points (t = %.1f-%.1f s) ---\n', N, R.t(1), R.t(end));
fprintf('Closed loop stable at all points: %s (max Re(pole) = %.2f 1/s)\n', ...
        yesno(all(R.maxRe < 0)), max(R.maxRe));
fprintf('Routh (Eq. 52, no delay) satisfied at all points: %s\n', yesno(all(R.routh)));
fprintf('Dominant damping  zeta: %.2f-%.2f,  wn %.1f-%.1f rad/s\n', min(R.zetaDom), max(R.zetaDom), min(R.wnDom), max(R.wnDom));
fprintf('Phase margin   : %.1f-%.1f deg   (no anti-windup path: %.1f-%.1f deg)\n', min(R.pm), max(R.pm), min(R.pm_noAW), max(R.pm_noAW));
fprintf('Gain margin    : %.1f-%.1f dB    (no anti-windup path: %.1f-%.1f dB)\n', min(R.gm), max(R.gm), min(R.gm_noAW), max(R.gm_noAW));
fprintf('Crossover      : %.1f-%.1f rad/s, delay margin %.0f-%.0f ms\n', min(R.wc), max(R.wc), min(R.dm), max(R.dm));
fprintf('At max q (t = %.1f s, M %.2f): PM %.1f deg, GM %.1f dB, wc %.1f rad/s\n', ...
        R.t(iq), R.mach(iq), R.pm(iq), R.gm(iq), R.wc(iq));
end

if opts.plot
    figure('Name', 'Roll loop stability along the flight', 'Color', 'w', 'Position', [60 60 1200 760]);
    subplot(2,2,1); plot(R.t, R.pm, 'b', R.t, R.pm_noAW, 'b--', 'LineWidth', 1.3); hold on
    yline(45, 'r:'); grid on; ylabel('PM [deg]'); xlabel('t [s]');
    legend('with anti-windup path', 'without (design loop)', 'Location', 'best'); title('Phase margin');
    subplot(2,2,2); plot(R.t, R.gm, 'b', R.t, R.gm_noAW, 'b--', 'LineWidth', 1.3); hold on
    yline(6, 'r:'); grid on; ylabel('GM [dB]'); xlabel('t [s]'); title('Gain margin');
    subplot(2,2,3); plot(R.t, R.maxRe, 'k', 'LineWidth', 1.3); grid on
    ylabel('max Re(\lambda) [1/s]'); xlabel('t [s]'); title('Slowest closed-loop pole (< 0 = stable)');
    subplot(2,2,4); hold on; grid on
    for k = 1:N, plot(real(R.poles{k}), imag(R.poles{k}), '.', 'Color', [0.2 0.4 0.9]); end
    pq = R.poles{iq};  plot(real(pq), imag(pq), 'rx', 'MarkerSize', 9, 'LineWidth', 1.5);
    th = acos(0.7);  r = 60;  plot([0 -r*cos(th)], [0 r*sin(th)], 'k:', [0 -r*cos(th)], [0 -r*sin(th)], 'k:');
    xlim([-60 5]); ylim([-40 40]); xlabel('Re'); ylabel('Im');
    title('Closed-loop poles, all points (red: max q, dotted: \zeta = 0.7)');
end
end

function H = freq(A, B, C, D, w)
n = size(A, 1);  H = zeros(size(w));
for i = 1:numel(w), H(i) = C*((1i*w(i)*eye(n) - A)\B) + D; end
end

function [gm, pm, wc] = margins(L, w)
mag = abs(L);  ph = unwrap(angle(L))*180/pi;
gm = Inf;  pm = NaN;  wc = NaN;
k = find(mag(1:end-1) >= 1 & mag(2:end) < 1, 1);          % gain crossover
if ~isempty(k)
    f  = log(mag(k)) / (log(mag(k)) - log(mag(k+1)));
    wc = exp(log(w(k)) + f*(log(w(k+1)) - log(w(k))));
    pm = 180 + ph(k) + f*(ph(k+1) - ph(k));
end
j = find((ph(1:end-1) + 180).*(ph(2:end) + 180) <= 0, 1); % phase crossover
if ~isempty(j)
    f  = (ph(j) + 180) / (ph(j) - ph(j+1));
    gm = -20*log10(mag(j) + f*(mag(j+1) - mag(j)));
end
end

function Kp = kp_model(p)
% Kp as the GainSchedule subsystem computes it at a frozen point
if p.gain_fixed_on
    Kp = p.Kp_fixed;
else
    M = min(max(p.V_est_ratio*p.sched_M(1), p.fc_mach(1)), p.fc_mach(end));
    Kp = interp1(p.fc_mach, p.fc_Kp_qbar_over_Ixx, M) * p.sched_Ixx(1) / max(p.V_est_ratio^2*p.sched_q(1), 1);
end
Kp = p.gain_mult*Kp;
end

function ok = routh_ok(p)
a = p.a_roll;  b = p.b_roll;  ts = p.tau_s;  Tt = p.Tt_aw;
ok = (1 + a*ts + ts/Tt)*(a*(1 + ts/Tt) + b*p.Kp_roll) > ts*b*p.Ki_roll;
end

function s = yesno(x)
if x, s = 'yes'; else, s = 'NO'; end
end
