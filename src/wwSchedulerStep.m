function [tgtTilt, tgtAz, need] = wwSchedulerStep(curTilt, curAz, zen, az, zenLead, azLead, lim, cfg)
%WWSCHEDULERSTEP One decision of the energy- and wind-aware tracking scheduler.
%   Shared by the annual quasi-static study (wwRunScheduler) and the Simulink
%   "Scheduler" MATLAB Function block, so both use exactly the same logic.
%
%   Inputs (degrees): current commanded orientation, sun zenith/azimuth now and
%   at the lead time, wind tilt limit lim.  cfg = [deadband tiltMax azMin azMax nightAz].
%   Outputs: target orientation and whether a move is required now.
%
%   Rules
%   1. Sun below the horizon -> park flat, facing east (ready for sunrise).
%   2. Current tilt above the wind limit -> move immediately (safety first).
%   3. Pointing error to the best allowed orientation > deadband -> move.
%      The target leads the sun by half the deadband, so the error swings
%      between -deadband/2 and +deadband/2 instead of 0..deadband.

deadband = cfg(1); tMax = cfg(2); aMin = cfg(3); aMax = cfg(4); nightAz = cfg(5);
if zen >= 90
    tgtTilt = 0;
    tgtAz = nightAz;
    need = abs(curTilt - tgtTilt) > 1e-6 || abs(curAz - tgtAz) > 1e-6;
else
    bestTilt = min(min(zen, tMax), lim);
    bestAz = min(max(az, aMin), aMax);
    tgtTilt = min(min(zenLead, tMax), lim);
    tgtAz = min(max(azLead, aMin), aMax);
    need = (curTilt > lim + 1e-9) || (wwAngleBetween(curTilt, curAz, bestTilt, bestAz) > deadband);
end
end
