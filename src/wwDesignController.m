function C = wwDesignController(p, makeFigures)
%WWDESIGNCONTROLLER PI position controllers for the elevation and azimuth axes.
%   Uses Control System Toolbox pidtune (target crossover and phase margin from
%   config). Without the toolbox it falls back to an analytic loop-shaping
%   design that places the same crossover and phase margin exactly.
%   Results go to results/controller_gains.json (and figures if requested).

if nargin < 1 || isempty(p), p = wwParams(); end
if nargin < 2, makeFigures = true; end
outDir = fullfile(p.root, 'results');
if ~exist(outDir, 'dir'), mkdir(outDir); end
wc = p.control.crossover_rad_s;
pm = p.control.phase_margin_deg;
hasCST = license('test', 'Control_Toolbox') && ~isempty(ver('control'));   % pidtune is a class method, exist() misses it

axesList = {'elevation', 'azimuth'};
for k = 1:numel(axesList)
    name = axesList{k};
    [num, den] = wwAxisPlant(p, name);
    if hasCST
        G = tf(num, den);
        opts = pidtuneOptions('PhaseMargin', pm);
        Cpi = pidtune(G, 'PI', wc, opts);
        g.Kp = Cpi.Kp;
        g.Ki = Cpi.Ki;
        g.method = 'pidtune (Control System Toolbox)';
        L = Cpi * G;
        [gm, pmA, ~, wcA] = margin(L);
        g.crossover_rad_s = wcA;
        g.phase_margin_deg = pmA;
        g.gain_margin_dB = 20 * log10(gm);
        T = feedback(L, 1);
        si = stepinfo(T);
        g.step_rise_time_s = si.RiseTime;
        g.step_settling_time_s = si.SettlingTime;
        g.step_overshoot_pct = si.Overshoot;
    else
        [g.Kp, g.Ki] = analyticPI(num, den, wc, pm);
        g.method = 'analytic loop shaping (fallback, no Control System Toolbox)';
        g.crossover_rad_s = wc;
        g.phase_margin_deg = pm;
    end
    % Saturation: the PI output is the motor voltage.
    g.u_max_V = p.motor.supply_V;
    C.(name) = g;
    if makeFigures && hasCST
        f = figure('Visible', 'off', 'Position', [100 100 900 380]);
        subplot(1, 2, 1);
        margin(L);
        grid on;
        subplot(1, 2, 2);
        step(T, 3);
        grid on;
        title(sprintf('%s axis: closed-loop step (small signal)', name));
        wwSaveFig(f, fullfile(outDir, sprintf('fig5_controller_%s.png', name)));
    end
end
try
    txt = jsonencode(C, 'PrettyPrint', true);
catch
    txt = jsonencode(C);
end
fid = fopen(fullfile(outDir, 'controller_gains.json'), 'w');
fwrite(fid, txt);
fclose(fid);
end

function [Kp, Ki] = analyticPI(num, den, wc, pmDeg)
% Solve C(j*wc)*G(j*wc) = exp(j*(-180 + PM)) for a PI controller C = Kp + Ki/s.
s = 1i * wc;
G = num / polyval(den, s);
Cstar = exp(1i * (-pi + pmDeg * pi / 180)) / G;
Kp = real(Cstar);
Ki = -wc * imag(Cstar);
if Kp <= 0 || Ki <= 0
    error('wwDesignController:infeasible', 'PI cannot meet PM %.0f deg at %.1f rad/s.', pmDeg, wc);
end
end
