function [tilt, paz] = wwSingleAxis(zen, az, p)
%WWSINGLEAXIS Ideal horizontal north-south single-axis tracker (no backtracking).
%   Rotation R = atan2(sin(zen)*sin(az), cos(zen)), limited to +-max_rotation.
%   Returns panel tilt and azimuth [deg]; flat at night. Matches
%   pvlib.tracking.singleaxis(axis_azimuth=180, backtrack=False).
d2r = pi / 180;
R = atan2(sin(zen * d2r) .* sin(az * d2r), cos(zen * d2r)) / d2r;   % > 0 faces east
lim = p.single_axis.max_rotation_deg;
R = min(max(R, -lim), lim);
tilt = abs(R);
tilt(zen >= 90) = 0;
paz = 270 * ones(size(R));
paz(R >= 0) = 90;
end
