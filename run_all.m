%RUN_ALL Reproduce every result of the WindWise Tracker project.
%   Works in MATLAB Online (free basic tier: MATLAB, Simulink, Control System
%   Toolbox) and desktop MATLAB R2023b or newer. Takes a few minutes.
%     1. PI controller design for both axes (pidtune)          -> results/controller_gains.json
%     2. Annual study on the Busan TMY, minute resolution       -> results/annual_*.{json,md}, fig1-4
%     3. Simulink day simulation, binary vs graded stow         -> models/windwise_tracker.slx, results/day_results.json, fig6-7
%     4. Unit and requirement tests                             -> results/test_report.txt

root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'src'));
p = wwParams();

fprintf('\n[1/4] Designing axis controllers...\n');
C = wwDesignController(p);
disp(C.elevation);

fprintf('[2/4] Annual study (this runs 16 year-long scheduler simulations)...\n');
S = wwAnnualStudy(p);
disp(S.headline);
type(fullfile(root, 'results', 'annual_summary.md'));

fprintf('[3/4] Simulink day simulation...\n');
R = wwRunDaySimulation(p, C);
fprintf('Day %d: binary %.2f kWh, graded %.2f kWh (+%.2f kWh)\n', R.doy, R.binary.pv_kWh, R.graded.pv_kWh, R.graded_gain_kWh);

fprintf('[4/4] Tests...\n');
results = runtests(fullfile(root, 'tests'));
% A test class that MATLAB cannot load is skipped with only a warning: stop instead.
classes = unique(strtok({results.Name}, '/'));
files = dir(fullfile(root, 'tests', 'Test*.m'));
assert(numel(classes) == numel(files), 'Only %d of %d test classes ran.', numel(classes), numel(files));
disp(table(results));
fid = fopen(fullfile(root, 'results', 'test_report.txt'), 'w');
for k = 1:numel(results)
    fprintf(fid, '%-60s %s %.2f s\n', results(k).Name, ternary(results(k).Passed), results(k).Duration);
end
fprintf(fid, '\n%d passed, %d failed, %d incomplete\n', sum([results.Passed]), sum([results.Failed]), sum([results.Incomplete]));
fclose(fid);
type(fullfile(root, 'results', 'test_report.txt'));

function s = ternary(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
