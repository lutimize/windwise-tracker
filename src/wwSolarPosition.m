function [zen, az] = wwSolarPosition(jd, latDeg, lonDeg)
%WWSOLARPOSITION Apparent solar zenith and azimuth (NOAA algorithm).
%   [zen, az] = wwSolarPosition(jd, lat, lon) for Julian day(s) jd in UTC.
%   zen: refraction-corrected zenith [deg]; az: azimuth clockwise from north [deg].
%   Equations follow the NOAA Solar Calculator (Meeus-based). Checked against
%   NREL SPA (pvlib) in tests/TestSolarPosition.m: max error 0.013 deg zenith.
%   Element-wise and code-generation compatible (used inside Simulink too).

d2r = pi / 180;
jc = (jd - 2451545.0) / 36525.0;
L0 = mod(280.46646 + jc .* (36000.76983 + jc * 0.0003032), 360);
M = 357.52911 + jc .* (35999.05029 - 0.0001537 * jc);
e = 0.016708634 - jc .* (0.000042037 + 0.0000001267 * jc);
C = sin(M * d2r) .* (1.914602 - jc .* (0.004817 + 0.000014 * jc)) ...
    + sin(2 * M * d2r) .* (0.019993 - 0.000101 * jc) + sin(3 * M * d2r) * 0.000289;
omega = 125.04 - 1934.136 * jc;
appLong = L0 + C - 0.00569 - 0.00478 * sin(omega * d2r);
eps0 = 23 + (26 + (21.448 - jc .* (46.815 + jc .* (0.00059 - jc * 0.001813))) / 60) / 60;
epsc = eps0 + 0.00256 * cos(omega * d2r);
decl = asin(sin(epsc * d2r) .* sin(appLong * d2r));
y = tan(epsc * d2r / 2).^2;
eot = 4 / d2r * (y .* sin(2 * L0 * d2r) - 2 * e .* sin(M * d2r) ...
    + 4 * e .* y .* sin(M * d2r) .* cos(2 * L0 * d2r) ...
    - 0.5 * y.^2 .* sin(4 * L0 * d2r) - 1.25 * e.^2 .* sin(2 * M * d2r));
minutesUtc = mod(jd - 0.5, 1) * 1440;
tst = mod(minutesUtc + eot + 4 * lonDeg, 1440);
ha = tst / 4 - 180;
ha(tst / 4 < 0) = ha(tst / 4 < 0) + 360;   % never true after mod; kept to mirror NOAA

lat = latDeg * d2r;
cosz = sin(lat) .* sin(decl) + cos(lat) .* cos(decl) .* cos(ha * d2r);
cosz = min(max(cosz, -1), 1);
zen = acos(cosz) / d2r;
sinz = sin(zen * d2r);
sinz(abs(sinz) < 1e-12) = 1e-12;
x = (sin(lat) .* cosz - sin(decl)) ./ (cos(lat) .* sinz);
x = min(max(x, -1), 1);
acx = acos(x) / d2r;
az = mod(540 - acx, 360);
az(ha > 0) = mod(acx(ha > 0) + 180, 360);

% Atmospheric refraction (NOAA approximation), in degrees.
el = 90 - zen;
el(abs(el) < 1e-6) = 1e-6;
te = tan(el * d2r);
refr = -20.772 ./ te;
k = el > -0.575;
refr(k) = 1735 + el(k) .* (-518.2 + el(k) .* (103.4 + el(k) .* (-12.79 + el(k) * 0.711)));
k = el > 5;
refr(k) = 58.1 ./ te(k) - 0.07 ./ te(k).^3 + 0.000086 ./ te(k).^5;
refr(el > 85) = 0;
zen = zen - refr / 3600;
end
