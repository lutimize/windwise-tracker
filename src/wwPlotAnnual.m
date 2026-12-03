function wwPlotAnnual(S, p, Y, outDir)
%WWPLOTANNUAL Figures for the annual study (saved as PNG in results/).

col = struct('fixed', [0.55 0.55 0.55], 'single', [0.30 0.55 0.75], 'ideal', [0.75 0.75 0.75], ...
    'binary', [0.85 0.40 0.20], 'graded', [0.10 0.55 0.35]);

% Figure 1: annual energy by configuration
f = figure('Visible', 'off', 'Position', [100 100 900 420]);
vals = [S.fixed_kWh, S.single_axis_kWh, S.dual_ideal_kWh, S.dual_binary.net_kWh, S.dual_graded.net_kWh];
names = {'Fixed (opt. tilt)', 'Single-axis', 'Dual ideal (no wind limit)', 'Dual + binary stow', 'Dual + graded stow'};
cols = [col.fixed; col.single; col.ideal; col.binary; col.graded];
hold on;
for k = 1:numel(vals)
    bar(k, vals(k), 0.6, 'FaceColor', cols(k, :));
end
set(gca, 'XTick', 1:numel(vals), 'XTickLabel', names, 'FontSize', 10);
ylabel('Annual energy [kWh]');
title(sprintf('Busan TMY, %.0f m^2 array, design gust %.0f m/s', p.pv.area_m2, p.wind.design_gust_ms));
ylim([0.9 * min(vals), 1.04 * max(vals)]);
for k = 1:numel(vals)
    text(k, vals(k), sprintf('%.0f', vals(k)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom');
end
grid on;
wwSaveFig(f, fullfile(outDir, 'fig1_annual_energy.png'));

% Figure 2: stow loss versus design gust (same design load per point)
f = figure('Visible', 'off', 'Position', [100 100 760 420]);
g = [S.design_gust_sweep.design_gust_ms];
lb = arrayfun(@(d) 100 * (1 - d.binary.pv_kWh / S.dual_ideal_kWh), S.design_gust_sweep);
lg = arrayfun(@(d) 100 * (1 - d.graded.pv_kWh / S.dual_ideal_kWh), S.design_gust_sweep);
plot(g, lb, '-o', 'Color', col.binary, 'LineWidth', 2); hold on;
plot(g, lg, '-s', 'Color', col.graded, 'LineWidth', 2);
xlabel('Design gust the structure is sized for [m/s]');
ylabel('Energy lost to wind protection [% of ideal]');
legend('Binary stow (flat above design gust)', 'Graded stow (tilt capped by wind load)', 'Location', 'northeast');
title('Same structural load, less energy lost');
grid on;
wwSaveFig(f, fullfile(outDir, 'fig2_design_gust_sweep.png'));

% Figure 3: deadband trade-off
f = figure('Visible', 'off', 'Position', [100 100 760 420]);
d = [S.deadband_sweep.deadband_deg];
pvv = [S.deadband_sweep.pv_kWh];
starts = arrayfun(@(x) x.starts_az + x.starts_el, S.deadband_sweep);
yyaxis left;
plot(d, 100 * (1 - pvv / pvv(1)), '-o', 'LineWidth', 2);
ylabel(sprintf('Energy loss vs %.2f deg deadband [%%]', d(1)));
yyaxis right;
plot(d, starts / 1000, '-s', 'LineWidth', 2);
ylabel('Actuator starts per year [thousands]');
xlabel('Deadband [deg]');
title('Pointing deadband: energy versus actuator wear');
grid on;
wwSaveFig(f, fullfile(outDir, 'fig3_deadband_tradeoff.png'));

% Figure 4: tilt limit and wind force versus gust
f = figure('Visible', 'off', 'Position', [100 100 760 420]);
v = linspace(0, 25, 251);
plot(v, wwTiltLimit(v, p, 'binary'), '-', 'Color', col.binary, 'LineWidth', 2); hold on;
plot(v, wwTiltLimit(v, p, 'graded'), '-', 'Color', col.graded, 'LineWidth', 2);
hv = histc(Y.gustHourly(Y.tmy.GHI > 50), 0:1:25); %#ok<HISTC>
hv = hv / max(hv) * 30;
bar(0.5:1:25.5, hv, 1, 'FaceColor', [0.85 0.85 0.85], 'EdgeColor', 'none');
xlabel('Peak gust at panel height [m/s]');
ylabel('Allowed tilt [deg]');
legend('Binary stow', 'Graded stow', 'Daylight gust distribution (scaled)', 'Location', 'northeast');
title(sprintf('Tilt limit for a %.0f N design wind force', p.wind.design_force_N));
grid on;
wwSaveFig(f, fullfile(outDir, 'fig4_tilt_limit.png'));
end
