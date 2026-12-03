function ang = wwAngleBetween(t1, a1, t2, a2)
%WWANGLEBETWEEN Angle [deg] between two panel normals given (tilt, azimuth) in deg.
%   Code-generation compatible (called from the Simulink scheduler block).
d2r = pi / 180;
c = cos(t1 * d2r) .* cos(t2 * d2r) + sin(t1 * d2r) .* sin(t2 * d2r) .* cos((a1 - a2) * d2r);
ang = acos(min(max(c, -1), 1)) / d2r;
end
