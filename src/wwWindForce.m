function F = wwWindForce(v, tiltDeg, p)
%WWWINDFORCE Wind normal force on the panel [N] for gust v [m/s] at tilt [deg].
%   F = 0.5*rho*v^2*A*CN(tilt),  CN(tilt) = CN_flat + (CN_max - CN_flat)*sin(tilt)
%   A simplified flat-plate model (worst-case wind direction); see docs/MODEL.md.
w = p.wind;
cn = w.cn_flat + (w.cn_max - w.cn_flat) * sin(tiltDeg * pi / 180);
F = 0.5 * w.air_density_kgm3 * v.^2 * p.pv.area_m2 .* cn;
end
