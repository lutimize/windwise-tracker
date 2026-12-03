function [zenLead, azLead] = wwSunLead(Y, p, deadbandDeg)
%WWSUNLEAD Sun position half a deadband ahead (lead time = 2*deadband minutes).
%   The sun crosses the sky at roughly 0.25 deg per minute, so leading by
%   deadband/2 degrees means looking 2*deadband minutes ahead.
leadMin = 2 * deadbandDeg;
[zenLead, azLead] = wwSolarPosition(Y.jd + leadMin / 1440, p.site.latitude_deg, p.site.longitude_deg);
end
