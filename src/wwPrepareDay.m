function D = wwPrepareDay(p, policy, doy)
%WWPREPAREDAY Inputs for one simulated day of the Simulink model.
%   D = wwPrepareDay(p, policy) picks the demo day automatically: the day on
%   which graded stow gains the most energy over binary stow (a windy, sunny
%   day). D = wwPrepareDay(p, policy, doy) uses the given day of year.
%   The window runs from one hour before sunrise to 30 min after sunset (local).
%   D.in holds the workspace variables the model reads; D.minutes the minute
%   indices of the year, so the quasi-static model can run the same window.

tmy = wwLoadTMY(fullfile(p.root, p.site.weather_file));
Y = wwYear(p, tmy);
if nargin < 3 || isempty(doy)
    doy = pickDemoDay(Y, p);
end
localMidnight = (doy - 1) * 1440 - p.site.utc_offset_h * 60;     % minute index (0-based) of 00:00 local
dayMin = (localMidnight:localMidnight + 1439).' + 1;               % 1-based minute indices
dayMin = dayMin(dayMin >= 1 & dayMin <= Y.n);
upMin = dayMin(Y.zen(dayMin) < 90);
first = max(upMin(1) - 60, 1);
last = min(upMin(end) + 30, Y.n);
minutes = (first:last).';
nMin = numel(minutes);

[zenL, azL] = wwSunLead(Y, p, p.tracker.deadband_deg);
lim = wwTiltLimit(Y.gustHourly(Y.hour(minutes)), p, policy);
% The moving panel needs seconds to get under a lower limit, so the scheduler looks
% one period (1 min) ahead and is already there when the stronger gust arrives. The
% small margin covers the arrival tolerance and the overshoot of the position loop.
lim = min(lim, lim([2:end, end]));
lowered = lim < p.tracker.tilt_max_deg;
lim(lowered) = max(lim(lowered) - p.control.wind_limit_margin_deg, 0);
gust = Y.gustHourly(Y.hour(minutes));
t = (0:nMin - 1).' * 60;

tr = p.tracker;
w = p.wind;
D.doy = doy;
D.policy = policy;
D.minutes = minutes;
D.startLocal = minuteToLocal(first, p);
D.Y = Y;
D.stopTime = (nMin - 1) * 60 + 59;
D.in.wwSunIn = [t, Y.zen(minutes), Y.az(minutes), zenL(minutes), azL(minutes), lim, gust];
D.in.wwWxIn = [t, Y.dni(minutes), Y.dhi(minutes), Y.ghi(minutes), Y.tair(minutes), Y.doy(minutes)];
D.in.wwCfg = [tr.deadband_deg, tr.tilt_max_deg, tr.azimuth_min_deg, tr.azimuth_max_deg, tr.night_azimuth_deg, ...
    tr.check_period_s / p.control.scheduler_tick_s, p.control.arrive_tol_deg, p.control.arrive_speed_deg_s];
D.in.wwWindCfg = [w.air_density_kgm3, p.pv.area_m2, w.cn_flat, w.cn_max, w.cp_offset_elevation_m, ...
    w.cp_offset_azimuth_m, p.axes.elevation.coulomb_Nm, p.axes.azimuth.coulomb_Nm];
D.in.wwPvCfg = [p.pv.area_m2, p.pv.efficiency_stc, p.pv.temp_coeff_per_K, p.pv.noct_C, p.pv.system_loss, p.site.albedo];
end

function doy = pickDemoDay(Y, p)
rb = wwRunScheduler(Y, p, p.tracker.deadband_deg, 'binary');
rg = wwRunScheduler(Y, p, p.tracker.deadband_deg, 'graded');
[~, Pb] = wwEnergy(Y, p, rb.tilt, rb.paz);
[~, Pg] = wwEnergy(Y, p, rg.tilt, rg.paz);
localDay = floor(((0:Y.n - 1).' + p.site.utc_offset_h * 60) / 1440) + 1;
localDay = min(localDay, 365);
gain = accumarray(localDay, Pg - Pb) / 60 / 1000;      % kWh per local day
gain([1 end]) = -Inf;                                   % keep whole days inside the year
[~, doy] = max(gain);
end

function s = minuteToLocal(minute1, p)
m = minute1 - 1 + p.site.utc_offset_h * 60;
d = floor(m / 1440) + 1;
r = mod(m, 1440);
s = sprintf('day %d, %02d:%02d local', d, floor(r / 60), mod(r, 60));
end
