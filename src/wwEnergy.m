function [kWh, P] = wwEnergy(Y, p, tilt, paz)
%WWENERGY Annual PV energy [kWh] for minute-by-minute panel orientation.
poa = wwPoaHayDavies(tilt, paz, Y.zen, Y.az, Y.dni, Y.dhi, Y.ghi, Y.doy, p.site.albedo);
P = wwPvPower(poa, Y.tair, p.pv);
kWh = sum(P) / 60 / 1000;
end
