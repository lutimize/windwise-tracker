function model = wwBuildModel(p, C, modelFile)
%WWBUILDMODEL Build the WindWise dual-axis tracker Simulink model from code.
%   model = wwBuildModel(p, C) creates models/windwise_tracker.slx:
%
%     Sun & wind (From Workspace) --> Scheduler (MATLAB Function, 1 s)
%                                        |  cmd tilt / cmd azimuth / enables
%                                        v
%     Elevation axis  [PI -> DC motor -> worm gear -> axis inertia + load]
%     Azimuth axis    [PI -> DC motor -> worm gear -> axis inertia + load]
%                                        |  actual angles
%                                        v
%     Wind load (MATLAB Function) -> axis load torques, wind normal force
%     PV array (MATLAB Function, Hay-Davies + NOCT) -> power -> energy
%
%   The Scheduler block calls wwSchedulerStep.m, the same function that the
%   annual study uses, so the dynamic and the quasi-static models share logic.
%   Inputs are supplied by wwPrepareDay through Simulink.SimulationInput.

if nargin < 1 || isempty(p), p = wwParams(); end
if nargin < 2 || isempty(C), C = wwDesignController(p, false); end
if nargin < 3 || isempty(modelFile)
    modelFile = fullfile(p.root, 'models', 'windwise_tracker.slx');
end
[folder, model] = fileparts(modelFile);
if ~exist(folder, 'dir'), mkdir(folder); end
load_system('simulink');
if bdIsLoaded(model), close_system(model, 0); end
if exist(modelFile, 'file'), delete(modelFile); end
new_system(model);

L = struct( ...
    'fromWs', 'simulink/Sources/From Workspace', 'const', 'simulink/Sources/Constant', ...
    'toWs', 'simulink/Sinks/To Workspace', 'mux', 'simulink/Signal Routing/Mux', ...
    'mfun', 'simulink/User-Defined Functions/MATLAB Function', 'integ', 'simulink/Continuous/Integrator', ...
    'gain', 'simulink/Math Operations/Gain', 'sum', 'simulink/Math Operations/Sum', ...
    'prod', 'simulink/Math Operations/Product', 'sat', 'simulink/Discontinuities/Saturation', ...
    'in', 'simulink/Sources/In1', 'out', 'simulink/Sinks/Out1');

m = model;
% ---------------------------------------------------------------- sources
add_block(L.fromWs, [m '/SunWind'], 'VariableName', 'wwSunIn', 'Interpolate', 'off', ...
    'SampleTime', '1', 'OutputAfterFinalValue', 'Holding final value', 'Position', box(30, 60, 110, 40));
add_block(L.fromWs, [m '/Weather'], 'VariableName', 'wwWxIn', 'Interpolate', 'off', ...
    'SampleTime', '1', 'OutputAfterFinalValue', 'Holding final value', 'Position', box(30, 420, 110, 40));
add_block(L.const, [m '/SchedulerConfig'], 'Value', 'wwCfg', 'Position', box(30, 200, 110, 30));
add_block(L.const, [m '/WindConfig'], 'Value', 'wwWindCfg', 'Position', box(30, 330, 110, 30));
add_block(L.const, [m '/PVConfig'], 'Value', 'wwPvCfg', 'Position', box(30, 500, 110, 30));

% ---------------------------------------------------------------- scheduler
add_block(L.mfun, [m '/Scheduler'], 'Position', box(250, 50, 160, 200));
setScript([m '/Scheduler'], schedulerCode(), 'Discrete', num2str(p.control.scheduler_tick_s));

% ---------------------------------------------------------------- wind load + PV
add_block(L.mfun, [m '/WindLoad'], 'Position', box(250, 300, 160, 90));
setScript([m '/WindLoad'], windLoadCode(), 'Inherited', '-1');
add_block(L.mfun, [m '/PVArray'], 'Position', box(820, 420, 160, 110));
setScript([m '/PVArray'], pvCode(), 'Inherited', '-1');

% ---------------------------------------------------------------- axes
theta0 = [0, p.tracker.night_azimuth_deg];          % parked flat, facing east
names = {'ElevationAxis', 'AzimuthAxis'};
axisKeys = {'elevation', 'azimuth'};
for k = 1:2
    addAxis([m '/' names{k}], p, axisKeys{k}, C.(axisKeys{k}), theta0(k), L);
    set_param([m '/' names{k}], 'Position', box(520, 40 + (k - 1) * 170, 170, 130));
end
add_block(L.mux, [m '/PosMux'], 'Inputs', '2', 'Position', box(760, 60, 8, 160));
add_block(L.mux, [m '/VelMux'], 'Inputs', '2', 'Position', box(790, 60, 8, 160));

% ---------------------------------------------------------------- energy
add_block(L.integ, [m '/PVEnergy'], 'InitialCondition', '0', 'Position', box(1030, 455, 40, 40));
add_block(L.sum, [m '/MotorEnergy'], 'Inputs', '++', 'Position', box(1030, 300, 30, 50));

% ---------------------------------------------------------------- logging
logs = {'ww_pos', 'ww_cmd', 'ww_en', 'ww_vel', 'ww_cur', 'ww_force', 'ww_P', 'ww_Epv', 'ww_Emot', 'ww_lim'};
for k = 1:numel(logs)
    add_block(L.toWs, [m '/' logs{k}], 'VariableName', logs{k}, 'SaveFormat', 'Timeseries', ...
        'SampleTime', '0.2', 'Position', box(1180, 20 + 60 * (k - 1), 80, 30));
end
add_block(L.mux, [m '/CmdMux'], 'Inputs', '2', 'Position', box(450, 600, 8, 50));
add_block(L.mux, [m '/EnMux'], 'Inputs', '2', 'Position', box(450, 680, 8, 50));
add_block(L.mux, [m '/CurMux'], 'Inputs', '2', 'Position', box(760, 600, 8, 50));

% ---------------------------------------------------------------- wiring
ln(m, 'SunWind/1', 'Scheduler/1');
ln(m, 'PosMux/1', 'Scheduler/2');
ln(m, 'VelMux/1', 'Scheduler/3');
ln(m, 'SchedulerConfig/1', 'Scheduler/4');
ln(m, 'Scheduler/1', 'ElevationAxis/1');   % cmd tilt
ln(m, 'Scheduler/2', 'AzimuthAxis/1');     % cmd azimuth
ln(m, 'Scheduler/3', 'ElevationAxis/2');   % enable elevation
ln(m, 'Scheduler/4', 'AzimuthAxis/2');     % enable azimuth
ln(m, 'SunWind/1', 'WindLoad/1');
ln(m, 'PosMux/1', 'WindLoad/2');
ln(m, 'WindConfig/1', 'WindLoad/3');
ln(m, 'WindLoad/1', 'ElevationAxis/3');
ln(m, 'WindLoad/2', 'AzimuthAxis/3');
for k = 1:2
    ln(m, sprintf('%s/1', names{k}), sprintf('PosMux/%d', k));
    ln(m, sprintf('%s/2', names{k}), sprintf('VelMux/%d', k));
    ln(m, sprintf('%s/3', names{k}), sprintf('CurMux/%d', k));
    ln(m, sprintf('%s/4', names{k}), sprintf('MotorEnergy/%d', k));
end
ln(m, 'Weather/1', 'PVArray/1');
ln(m, 'SunWind/1', 'PVArray/2');
ln(m, 'PosMux/1', 'PVArray/3');
ln(m, 'PVConfig/1', 'PVArray/4');
ln(m, 'PVArray/1', 'PVEnergy/1');
ln(m, 'Scheduler/1', 'CmdMux/1');
ln(m, 'Scheduler/2', 'CmdMux/2');
ln(m, 'Scheduler/3', 'EnMux/1');
ln(m, 'Scheduler/4', 'EnMux/2');
ln(m, 'PosMux/1', 'ww_pos/1');
ln(m, 'CmdMux/1', 'ww_cmd/1');
ln(m, 'EnMux/1', 'ww_en/1');
ln(m, 'VelMux/1', 'ww_vel/1');
ln(m, 'CurMux/1', 'ww_cur/1');
ln(m, 'WindLoad/3', 'ww_force/1');
ln(m, 'PVArray/1', 'ww_P/1');
ln(m, 'PVEnergy/1', 'ww_Epv/1');
ln(m, 'MotorEnergy/1', 'ww_Emot/1');
ln(m, 'Scheduler/5', 'ww_lim/1');

% ---------------------------------------------------------------- solver
set_param(m, 'Solver', 'ode15s', 'MaxStep', '1', 'RelTol', '1e-5', 'StopTime', '3600', ...
    'ReturnWorkspaceOutputs', 'on');
addpath(fullfile(p.root, 'src'));
save_system(m, modelFile);
end

% ======================================================================
function addAxis(sys, p, key, g, theta0Deg, L)
% One tracker axis: gated PI position loop, DC motor, gearbox, inertia, load.
mo = p.motor;
a = p.axes.(key);
add_block('built-in/Subsystem', sys);
add_block(L.in, [sys '/cmd_deg'], 'Position', box(20, 40, 30, 14));
add_block(L.in, [sys '/enable'], 'Position', box(20, 120, 30, 14));
add_block(L.in, [sys '/tauLoad_Nm'], 'Position', box(20, 330, 30, 14));
add_block(L.gain, [sys '/deg2rad'], 'Gain', 'pi/180', 'Position', box(80, 35, 40, 24));
add_block(L.sum, [sys '/error'], 'Inputs', '+-', 'Position', box(150, 35, 24, 24));
add_block(L.prod, [sys '/gateError'], 'Inputs', '2', 'Position', box(200, 40, 30, 40));
addPI([sys '/PI'], g, mo.supply_V, L);
set_param([sys '/PI'], 'Position', box(260, 45, 60, 34));
add_block(L.prod, [sys '/gateVoltage'], 'Inputs', '2', 'Position', box(350, 50, 30, 40));
add_block(L.sum, [sys '/backEMF'], 'Inputs', '+-', 'Position', box(410, 55, 24, 24));
add_block(L.gain, [sys '/invR'], 'Gain', num(1 / mo.R_ohm), 'Position', box(460, 55, 40, 24));
add_block(L.gain, [sys '/Kt'], 'Gain', num(mo.Kt_NmA), 'Position', box(530, 55, 40, 24));
add_block(L.sum, [sys '/torque'], 'Inputs', '+--', 'Position', box(600, 50, 24, 40));
add_block(L.gain, [sys '/invJ'], 'Gain', num(1 / a.J_eq), 'Position', box(650, 55, 50, 24));
add_block(L.integ, [sys '/omega_m'], 'InitialCondition', '0', 'Position', box(730, 55, 30, 30));
add_block(L.gain, [sys '/Ke'], 'Gain', num(mo.Ke_Vsrad), 'Position', box(600, 150, 40, 24), 'Orientation', 'left');
add_block(L.gain, [sys '/b'], 'Gain', num(mo.b_motor_Nms), 'Position', box(600, 200, 40, 24), 'Orientation', 'left');
add_block(L.gain, [sys '/invN'], 'Gain', num(1 / mo.gear_ratio), 'Position', box(800, 55, 40, 24));
add_block(L.integ, [sys '/theta'], 'InitialCondition', num(theta0Deg * pi / 180), 'Position', box(880, 55, 30, 30));
add_block(L.gain, [sys '/rad2deg'], 'Gain', '180/pi', 'Position', box(950, 55, 40, 24));
add_block(L.gain, [sys '/rad2degVel'], 'Gain', '180/pi', 'Position', box(950, 120, 40, 24));
% Load torque opposes motion (self-locking worm gear: the wind cannot back-drive it).
add_block(L.gain, [sys '/invEps'], 'Gain', num(1 / p.control.friction_smoothing_rad_s), 'Position', box(800, 260, 50, 24));
add_block('simulink/Math Operations/Trigonometric Function', [sys '/tanh'], 'Operator', 'tanh', 'Position', box(880, 260, 40, 24));
add_block(L.prod, [sys '/loadTimesSign'], 'Inputs', '2', 'Position', box(950, 300, 30, 40));
add_block(L.gain, [sys '/toMotorSide'], 'Gain', num(1 / (mo.gear_ratio * mo.gear_efficiency)), ...
    'Position', box(530, 300, 50, 24), 'Orientation', 'left');
% Electrical energy drawn from the supply (no regeneration through a worm gear).
add_block(L.prod, [sys '/elecPower'], 'Inputs', '2', 'Position', box(530, 400, 30, 40));
add_block(L.sat, [sys '/noRegen'], 'UpperLimit', 'inf', 'LowerLimit', '0', 'Position', box(600, 405, 30, 30));
add_block(L.integ, [sys '/energy'], 'InitialCondition', '0', 'Position', box(660, 405, 30, 30));
add_block(L.out, [sys '/theta_deg'], 'Position', box(1040, 60, 30, 14));
add_block(L.out, [sys '/omega_deg_s'], 'Position', box(1040, 125, 30, 14));
add_block(L.out, [sys '/current_A'], 'Position', box(1040, 190, 30, 14));
add_block(L.out, [sys '/energy_J'], 'Position', box(1040, 410, 30, 14));

ln(sys, 'cmd_deg/1', 'deg2rad/1');
ln(sys, 'deg2rad/1', 'error/1');
ln(sys, 'theta/1', 'error/2');
ln(sys, 'error/1', 'gateError/1');
ln(sys, 'enable/1', 'gateError/2');
ln(sys, 'gateError/1', 'PI/1');
ln(sys, 'PI/1', 'gateVoltage/1');
ln(sys, 'enable/1', 'gateVoltage/2');
ln(sys, 'gateVoltage/1', 'backEMF/1');
ln(sys, 'Ke/1', 'backEMF/2');
ln(sys, 'backEMF/1', 'invR/1');
ln(sys, 'invR/1', 'Kt/1');
ln(sys, 'Kt/1', 'torque/1');
ln(sys, 'b/1', 'torque/2');
ln(sys, 'toMotorSide/1', 'torque/3');
ln(sys, 'torque/1', 'invJ/1');
ln(sys, 'invJ/1', 'omega_m/1');
ln(sys, 'omega_m/1', 'Ke/1');
ln(sys, 'omega_m/1', 'b/1');
ln(sys, 'omega_m/1', 'invN/1');
ln(sys, 'invN/1', 'theta/1');
ln(sys, 'theta/1', 'rad2deg/1');
ln(sys, 'invN/1', 'rad2degVel/1');
ln(sys, 'invN/1', 'invEps/1');
ln(sys, 'invEps/1', 'tanh/1');
ln(sys, 'tanh/1', 'loadTimesSign/1');
ln(sys, 'tauLoad_Nm/1', 'loadTimesSign/2');
ln(sys, 'loadTimesSign/1', 'toMotorSide/1');
ln(sys, 'gateVoltage/1', 'elecPower/1');
ln(sys, 'invR/1', 'elecPower/2');
ln(sys, 'elecPower/1', 'noRegen/1');
ln(sys, 'noRegen/1', 'energy/1');
ln(sys, 'rad2deg/1', 'theta_deg/1');
ln(sys, 'rad2degVel/1', 'omega_deg_s/1');
ln(sys, 'invR/1', 'current_A/1');
ln(sys, 'energy/1', 'energy_J/1');
end

function addPI(path, g, uMax, L)
% PI with output saturation and clamping anti-windup. Uses the PID Controller
% block; if a release rejects one of its parameters, builds the same PI from
% basic blocks (Gain + limited Integrator + Sum + Saturation).
try
    add_block('simulink/Continuous/PID Controller', path, 'Controller', 'PI', ...
        'P', num(g.Kp), 'I', num(g.Ki), 'LimitOutput', 'on', ...
        'UpperSaturationLimit', num(uMax), 'LowerSaturationLimit', num(-uMax), ...
        'AntiWindupMode', 'clamping');
catch err
    warning('wwBuildModel:pidFallback', 'PID Controller block not configurable (%s); using basic blocks.', err.message);
    if getSimulinkBlockHandle(path) > 0, delete_block(path); end
    add_block('built-in/Subsystem', path);
    add_block(L.in, [path '/e']);
    add_block(L.gain, [path '/Kp'], 'Gain', num(g.Kp));
    add_block(L.gain, [path '/Ki'], 'Gain', num(g.Ki));
    add_block(L.integ, [path '/I'], 'LimitOutput', 'on', 'UpperSaturationLimit', num(uMax), ...
        'LowerSaturationLimit', num(-uMax), 'InitialCondition', '0');
    add_block(L.sum, [path '/sum'], 'Inputs', '++');
    add_block(L.sat, [path '/sat'], 'UpperLimit', num(uMax), 'LowerLimit', num(-uMax));
    add_block(L.out, [path '/u']);
    ln(path, 'e/1', 'Kp/1'); ln(path, 'e/1', 'Ki/1'); ln(path, 'Ki/1', 'I/1');
    ln(path, 'Kp/1', 'sum/1'); ln(path, 'I/1', 'sum/2'); ln(path, 'sum/1', 'sat/1'); ln(path, 'sat/1', 'u/1');
end
end

function setScript(blk, code, method, ts)
cfg = get_param(blk, 'MATLABFunctionConfiguration');
cfg.FunctionScript = code;
cfg.UpdateMethod = method;
if strcmp(method, 'Discrete')
    cfg.SampleTime = ts;
end
% Every output is a scalar. Declare it: inside the position feedback loop
% Simulink cannot infer the size of the scheduler outputs on its own.
chart = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', blk);
outs = find(chart, '-isa', 'Stateflow.Data', 'Scope', 'Output');
for k = 1:numel(outs)
    outs(k).Props.Array.Size = '1';
end
end

function c = schedulerCode()
c = strjoin({
'function [cmdTilt, cmdAz, enEl, enAz, lim] = scheduler(sw, pos, vel, cfg)'
'%#codegen'
'% sw  = [zen az zenLead azLead tiltLimit gust]  (deg, deg, deg, deg, deg, m/s)'
'% pos = [tilt azimuth] actual (deg), vel = axis speeds (deg/s)'
'% cfg = [deadband tiltMax azMin azMax nightAz checkEveryNTicks arriveTol arriveSpeed]'
'persistent curT curA eEl eAz tick'
'if isempty(curT)'
'    curT = pos(1); curA = pos(2); eEl = 0; eAz = 0; tick = 0;'
'end'
'% Motor off once the axis has arrived: the self-locking gear holds it for free.'
'if eEl > 0 && abs(curT - pos(1)) < cfg(7) && abs(vel(1)) < cfg(8), eEl = 0; end'
'if eAz > 0 && abs(curA - pos(2)) < cfg(7) && abs(vel(2)) < cfg(8), eAz = 0; end'
'if mod(tick, cfg(6)) == 0'
'    [tT, tA, need] = wwSchedulerStep(curT, curA, sw(1), sw(2), sw(3), sw(4), sw(5), cfg(1:5));'
'    if need'
'        if abs(tT - curT) > 1e-6, eEl = 1; end'
'        if abs(tA - curA) > 1e-6, eAz = 1; end'
'        curT = tT; curA = tA;'
'    end'
'end'
'tick = tick + 1;'
'cmdTilt = curT; cmdAz = curA; enEl = eEl; enAz = eAz; lim = sw(5);'
}, newline);
end

function c = windLoadCode()
c = strjoin({
'function [tauEl, tauAz, force] = windload(sw, pos, wc)'
'%#codegen'
'% wc = [rho area cnFlat cnMax cpOffsetEl cpOffsetAz coulombEl coulombAz]'
'v = sw(6);'
'cn = wc(3) + (wc(4) - wc(3)) * sin(pos(1) * pi / 180);'
'force = 0.5 * wc(1) * v^2 * wc(2) * cn;'
'tauEl = wc(7) + force * wc(5);'
'tauAz = wc(8) + force * wc(6);'
}, newline);
end

function c = pvCode()
c = strjoin({
'function P = pvarray(wx, sw, pos, pc)'
'%#codegen'
'% wx = [dni dhi ghi tAir doy], pc = [area eff tempCoeff noct systemLoss albedo]'
'poa = wwPoaHayDavies(pos(1), pos(2), sw(1), sw(2), wx(1), wx(2), wx(3), wx(5), pc(6));'
'P = wwPvPowerVec(poa, wx(4), pc(1:5));'
}, newline);
end

function ln(sys, a, b)
add_line(sys, a, b, 'autorouting', 'on');
end

function s = num(x)
s = sprintf('%.12g', x);
end

function b = box(x, y, w, h)
b = [x, y, x + w, y + h];
end
