function Y = wwYear(p, tmy)
%WWYEAR Minute-resolution sun geometry and hourly weather for one TMY year.
%   Y.zen, Y.az: sun position at the middle of every minute of 2026 (525600x1)
%   Y.hour: hourly weather row for each minute; weather columns expanded to minutes.
%   Hourly PVGIS values are centred on hh:30 (irradiance time offset 0.5 h), so
%   each value is applied to the minutes hh:00..hh:59.

JD2026 = 2461041.5;                      % 2026-01-01 00:00 UTC
Y.n = 8760 * 60;
k = (0:Y.n-1).';
Y.jd = JD2026 + (k + 0.5) / 1440;
[Y.zen, Y.az] = wwSolarPosition(Y.jd, p.site.latitude_deg, p.site.longitude_deg);
Y.hour = floor(k / 60) + 1;
Y.doy = tmy.doy(Y.hour);
Y.dni = tmy.DNI(Y.hour);
Y.dhi = tmy.DHI(Y.hour);
Y.ghi = tmy.GHI(Y.hour);
Y.tair = tmy.T2m(Y.hour);
Y.gustHourly = wwGust(tmy.WS10, p);
Y.tmy = tmy;
end
