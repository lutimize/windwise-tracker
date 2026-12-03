function p = wwParams(jsonFile)
%WWPARAMS Load tracker, site and model parameters from config/tracker_params.json.
%   p = wwParams() reads the default file. The same JSON file is read by the
%   independent Python reference (reference/windwise_ref.py), so both
%   implementations always use identical parameters.

if nargin < 1 || isempty(jsonFile)
    jsonFile = fullfile(wwRoot(), 'config', 'tracker_params.json');
end
p = jsondecode(fileread(jsonFile));
p.root = wwRoot();

% Derived motor/axis quantities used by the controller design and the Simulink model.
m = p.motor;
axisNames = {'elevation', 'azimuth'};
for k = 1:numel(axisNames)
    a = p.axes.(axisNames{k});
    a.J_eq = m.J_motor_kgm2 + a.J_load_kgm2 / m.gear_ratio^2;   % inertia seen by the motor [kg m^2]
    a.stall_torque_axis_Nm = m.Kt_NmA * m.supply_V / m.R_ohm * m.gear_ratio * m.gear_efficiency;
    p.axes.(axisNames{k}) = a;
end
p.motor.stall_current_A = m.supply_V / m.R_ohm;
p.motor.no_load_axis_speed_deg_s = m.supply_V / m.Ke_Vsrad / m.gear_ratio * 180 / pi;
p.wind.design_force_N = wwWindForce(p.wind.design_gust_ms, p.tracker.tilt_max_deg, p);
end
