function poa = wwPoaHayDavies(tilt, paz, zen, az, dni, dhi, ghi, doy, albedo)
%WWPOAHAYDAVIES Plane-of-array irradiance [W/m^2] with the Hay-Davies sky model.
%   All angles in degrees; panel azimuth paz clockwise from north. Element-wise.
%   beam + circumsolar (anisotropy index Ai = DNI/DNI_extra) + isotropic sky
%   + ground reflection. Matches pvlib.irradiance.haydavies (tests/TestIrradiance.m).

d2r = pi / 180;
cosAoi = cos(zen * d2r) .* cos(tilt * d2r) + sin(zen * d2r) .* sin(tilt * d2r) .* cos((az - paz) * d2r);
up = zen < 90;
proj = max(cosAoi, 0) .* up;
dniExtra = 1361 * (1 + 0.033 * cos(2 * pi * doy / 365));
ai = (dni ./ dniExtra) .* up;
rb = proj ./ max(cos(zen * d2r), 0.01745);
beam = dni .* proj;
sky = max(dhi .* ai .* rb, 0) + max(dhi .* (1 - ai) .* 0.5 .* (1 + cos(tilt * d2r)), 0);
ground = ghi .* albedo .* 0.5 .* (1 - cos(tilt * d2r));
poa = beam + sky + ground;
end
