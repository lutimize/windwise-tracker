function r = wwRunScheduler(Y, p, deadbandDeg, policy, minutes)
%WWRUNSCHEDULER Quasi-static dual-axis tracker driven by wwSchedulerStep.
%   r = wwRunScheduler(Y, p, deadband, policy) simulates the whole year at the
%   scheduler period (1 min). Moves are treated as instantaneous; their motor
%   energy comes from wwMoveEnergy. policy is 'binary' or 'graded' stow.
%   r = wwRunScheduler(..., minutes) restricts the run to a set of minute
%   indices (used to compare one day against the Simulink model).

if nargin < 5 || isempty(minutes)
    minutes = (1:Y.n).';
end
tr = p.tracker;
w = p.wind;
[zenL, azL] = wwSunLead(Y, p, deadbandDeg);
limHourly = wwTiltLimit(Y.gustHourly, p, policy);
cfg = [deadbandDeg, tr.tilt_max_deg, tr.azimuth_min_deg, tr.azimuth_max_deg, tr.night_azimuth_deg];
coulAz = p.axes.azimuth.coulomb_Nm;
coulEl = p.axes.elevation.coulomb_Nm;

n = numel(minutes);
tilt = zeros(n, 1);
paz = zeros(n, 1);
curT = 0;
curA = tr.night_azimuth_deg;
moves = 0; startsAz = 0; startsEl = 0; travelAz = 0; travelEl = 0; eMotor = 0;
for j = 1:n
    k = minutes(j);
    h = Y.hour(k);
    [tgtT, tgtA, need] = wwSchedulerStep(curT, curA, Y.zen(k), Y.az(k), zenL(k), azL(k), limHourly(h), cfg);
    if need
        dEl = abs(tgtT - curT);
        dAz = abs(tgtA - curA);
        if dEl > 1e-6 || dAz > 1e-6
            moves = moves + 1;
            fMid = wwWindForce(Y.gustHourly(h), 0.5 * (curT + tgtT), p);
            if dAz > 1e-6
                startsAz = startsAz + 1;
                travelAz = travelAz + dAz;
                eMotor = eMotor + wwMoveEnergy(dAz, coulAz + fMid * w.cp_offset_azimuth_m, p);
            end
            if dEl > 1e-6
                startsEl = startsEl + 1;
                travelEl = travelEl + dEl;
                eMotor = eMotor + wwMoveEnergy(dEl, coulEl + fMid * w.cp_offset_elevation_m, p);
            end
        end
        curT = tgtT;
        curA = tgtA;
    end
    tilt(j) = curT;
    paz(j) = curA;
end

r.policy = policy;
r.deadband_deg = deadbandDeg;
r.tilt = tilt;
r.paz = paz;
r.moves = moves;
r.starts_az = startsAz;
r.starts_el = startsEl;
r.travel_az_deg = travelAz;
r.travel_el_deg = travelEl;
r.motor_kWh = eMotor / 3.6e6;
force = wwWindForce(Y.gustHourly(Y.hour(minutes)), tilt, p);
r.max_force_N = max(force);
r.design_force_N = p.wind.design_force_N;
if n == Y.n
    Ysub = Y;
else
    Ysub = struct('zen', Y.zen(minutes), 'az', Y.az(minutes), 'dni', Y.dni(minutes), ...
        'dhi', Y.dhi(minutes), 'ghi', Y.ghi(minutes), 'doy', Y.doy(minutes), 'tair', Y.tair(minutes));
end
r.pv_kWh = wwEnergy(Ysub, p, tilt, paz);
r.standby_kWh = tr.standby_power_W * (n / 60) / 1000;
r.net_kWh = r.pv_kWh - r.motor_kWh - r.standby_kWh;
end
