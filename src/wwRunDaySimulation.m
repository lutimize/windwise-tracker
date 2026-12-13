function R = wwRunDaySimulation(p, C, doy, makeFigures)
%WWRUNDAYSIMULATION Simulate one windy day in Simulink with both stow policies.
%   R = wwRunDaySimulation(p, C) builds models/windwise_tracker.slx if needed,
%   simulates the demo day with binary and graded stow, checks the dynamic
%   results against the quasi-static model on the same window, and writes
%   results/day_results.json plus figures.

if nargin < 1 || isempty(p), p = wwParams(); end
if nargin < 2 || isempty(C), C = wwDesignController(p, false); end
if nargin < 3, doy = []; end
if nargin < 4, makeFigures = true; end
outDir = fullfile(p.root, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end
modelFile = fullfile(p.root, 'models', 'windwise_tracker.slx');
model = wwBuildModel(p, C, modelFile);
load_system(modelFile);

policies = {'binary', 'graded'};
for k = 1:2
    D = wwPrepareDay(p, policies{k}, doy);
    doy = D.doy;                                   % same day for both policies
    in = Simulink.SimulationInput(model);
    in = in.setModelParameter('StopTime', sprintf('%d', D.stopTime));
    names = fieldnames(D.in);
    for j = 1:numel(names)
        in = in.setVariable(names{j}, D.in.(names{j}));
    end
    tic;
    out = sim(in);
    simSeconds = toc;
    s = readLogs(out);
    m = dayMetrics(s, p, D);
    m.sim_wall_time_s = simSeconds;
    q = wwRunScheduler(D.Y, p, p.tracker.deadband_deg, policies{k}, D.minutes);
    m.quasi_static.pv_kWh = q.pv_kWh;
    m.quasi_static.motor_kWh = q.motor_kWh;
    m.quasi_static.moves = q.moves;
    m.quasi_static.starts_el = q.starts_el;
    m.quasi_static.starts_az = q.starts_az;
    R.(policies{k}) = m;
    S.(policies{k}) = s;
    S.(policies{k}).sun = D.in.wwSunIn;
end
R.doy = doy;
R.window = D.startLocal;
R.graded_gain_kWh = R.graded.pv_kWh - R.binary.pv_kWh;

try
    txt = jsonencode(R, 'PrettyPrint', true);
catch
    txt = jsonencode(R);
end
fid = fopen(fullfile(outDir, 'day_results.json'), 'w');
fwrite(fid, txt);
fclose(fid);
if makeFigures
    plotDay(S, R, p, outDir);
end
end

% ======================================================================
function s = readLogs(out)
names = {'ww_pos', 'ww_cmd', 'ww_en', 'ww_vel', 'ww_cur', 'ww_force', 'ww_P', 'ww_Epv', 'ww_Emot', 'ww_lim'};
for k = 1:numel(names)
    ts = out.get(names{k});
    d = squeeze(ts.Data);
    if isvector(d)
        d = d(:);
    elseif size(d, 1) < size(d, 2) && size(d, 1) <= 2
        d = d.';
    end
    s.(names{k}(4:end)) = d;
    s.t = ts.Time(:);
end
end

function m = dayMetrics(s, p, D)
m.pv_kWh = s.Epv(end) / 3.6e6;
m.motor_kWh = s.Emot(end) / 3.6e6;
on = s.en > 0.5;
rise = diff([false(1, 2); on]) > 0;
fall = [false(1, 2); on(1:end-1, :) & ~on(2:end, :)];   % first sample after the motor stops
m.starts_el = sum(rise(:, 1));
m.starts_az = sum(rise(:, 2));
anyOn = any(on, 2);
m.moves = sum(diff([false; anyOn]) > 0);
% Pointing error when each axis switches off (arrival accuracy).
err = abs(s.cmd - s.pos);
arrival = [err(fall(:, 1), 1); err(fall(:, 2), 2)];
m.arrival_error_max_deg = max([arrival; 0]);
m.current_max_A = max(abs(s.cur(:)));
m.stall_current_A = p.motor.stall_current_A;
m.force_max_N = max(s.force);
m.design_force_N = p.wind.design_force_N;
over = s.pos(:, 1) > s.lim + 0.1;
m.time_over_tilt_limit_max_s = longestRun(over) * 0.2;   % logs are 0.2 s apart
m.tilt_max_deg = max(s.pos(:, 1));
m.window_minutes = numel(D.minutes);
end

function n = longestRun(x)
n = 0; c = 0;
for k = 1:numel(x)
    if x(k), c = c + 1; n = max(n, c); else, c = 0; end
end
end

function plotDay(S, R, p, outDir)
cb = [0.85 0.40 0.20]; cg = [0.10 0.55 0.35];
b = S.binary; g = S.graded;
th = b.t / 3600;
ts = b.sun(:, 1) / 3600;                             % sun and gust inputs are 1 s samples
f = figure('Visible', 'off', 'Position', [100 100 1000 760]);
subplot(3, 1, 1);
plot(ts, min(b.sun(:, 2), p.tracker.tilt_max_deg), 'k:', 'LineWidth', 1.2); hold on;
plot(th, g.lim, '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.2);
plot(th, b.pos(:, 1), '-', 'Color', cb, 'LineWidth', 1.5);
plot(th, g.pos(:, 1), '-', 'Color', cg, 'LineWidth', 1.5);
ylabel('Tilt [deg]');
legend('Sun zenith (ideal tilt)', 'Graded wind limit', 'Binary stow: actual', 'Graded stow: actual', 'Location', 'best');
title(sprintf('Simulink day simulation, day of year %d (%s)', R.doy, R.window));
grid on;
subplot(3, 1, 2);
plot(ts, b.sun(:, 3), 'k:', 'LineWidth', 1.2); hold on;
plot(th, b.pos(:, 2), '-', 'Color', cb, 'LineWidth', 1.5);
plot(th, g.pos(:, 2), '-', 'Color', cg, 'LineWidth', 1.5);
ylabel('Azimuth [deg]');
legend('Sun azimuth', 'Binary', 'Graded', 'Location', 'best');
grid on;
subplot(3, 1, 3);
yyaxis left;
plot(th, b.P / 1000, '-', 'Color', cb); hold on;
plot(th, g.P / 1000, '-', 'Color', cg);
ylabel('PV power [kW]');
yyaxis right;
plot(ts, b.sun(:, 7), '-', 'Color', [0.3 0.3 0.8]);
ylabel('Gust [m/s]');
xlabel('Hours since window start');
legend(sprintf('Binary  %.2f kWh', R.binary.pv_kWh), sprintf('Graded  %.2f kWh', R.graded.pv_kWh), 'Gust', 'Location', 'best');
grid on;
wwSaveFig(f, fullfile(outDir, 'fig6_day_simulation.png'));

% Zoom on one elevation move: motor current and axis angle.
on = g.en(:, 1) > 0.5;
k0 = find(diff([false; on]) > 0, 1, 'first');
if ~isempty(k0)
    idx = max(k0 - 10, 1):min(k0 + 60, numel(g.t));
    f = figure('Visible', 'off', 'Position', [100 100 900 420]);
    yyaxis left;
    plot(g.t(idx) - g.t(k0), g.pos(idx, 1), '-', 'LineWidth', 1.5); hold on;
    plot(g.t(idx) - g.t(k0), g.cmd(idx, 1), '--', 'LineWidth', 1.2);
    ylabel('Tilt [deg]');
    yyaxis right;
    plot(g.t(idx) - g.t(k0), g.cur(idx, 1), '-', 'LineWidth', 1.2);
    ylabel('Motor current [A]');
    xlabel('Time from move start [s]');
    title('One elevation step: PI position loop, motor off after arrival');
    grid on;
    wwSaveFig(f, fullfile(outDir, 'fig7_single_move.png'));
end
end
