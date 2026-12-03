function lim = wwTiltLimit(v, p, policy)
%WWTILTLIMIT Largest allowed panel tilt [deg] for gust speed v [m/s].
%   policy 'binary' : conventional stow. Full tilt below the design gust, flat
%                     (tilt 0) at or above it.
%   policy 'graded' : load-limited tracking (this project). The tilt is capped so
%                     that the wind normal force never exceeds the force the
%                     binary policy already accepts (full tilt at the design gust):
%                        CN(lim) * v^2 = CN(tilt_max) * v_design^2
%   Both policies therefore have the same structural design load.

tMax = p.tracker.tilt_max_deg;
w = p.wind;
switch lower(policy)
    case 'binary'
        lim = tMax * ones(size(v));
        lim(v >= w.design_gust_ms) = 0;
    case 'graded'
        cnDesign = w.cn_flat + (w.cn_max - w.cn_flat) * sin(tMax * pi / 180);
        cnAllow = cnDesign * (w.design_gust_ms ./ max(v, 1e-6)).^2;
        s = (cnAllow - w.cn_flat) / (w.cn_max - w.cn_flat);
        lim = asin(min(max(s, 0), 1)) * 180 / pi;
        lim(cnAllow >= w.cn_max) = 90;
        lim = min(lim, tMax);
    otherwise
        error('wwTiltLimit:policy', 'Unknown stow policy "%s".', policy);
end
end
