classdef TestSolarPosition < matlab.unittest.TestCase
    %TESTSOLARPOSITION NOAA sun position versus NREL SPA (computed with pvlib).
    %   tests/reference/spa_samples.csv: 1168 daytime minutes of 2026 in Busan,
    %   SPA apparent zenith and azimuth, written by reference/validate_with_pvlib.py.

    methods (Test)
        function matchesSpa(tc)
            p = wwParams();
            M = readmatrix(fullfile(p.root, 'tests', 'reference', 'spa_samples.csv'));
            jd = 2461041.5 + (M(:, 1) + 0.5) / 1440;
            [zen, az] = wwSolarPosition(jd, p.site.latitude_deg, p.site.longitude_deg);
            dz = abs(zen - M(:, 2));
            da = abs(mod(az - M(:, 3) + 180, 360) - 180);
            tc.verifyLessThan(max(dz), 0.05, 'zenith error vs SPA above 0.05 deg');
            tc.verifyLessThan(max(da), 0.10, 'azimuth error vs SPA above 0.10 deg');
        end

        function noonIsSouth(tc)
            % Around local solar noon in Busan the sun must be close to due south.
            p = wwParams();
            jd = 2461041.5 + 171 + (12 - p.site.longitude_deg / 15) / 24;   % ~ solar noon (UTC), 21 June 2026
            jdn = jd + (-60:60) / 1440;
            [zen, az] = wwSolarPosition(jdn, p.site.latitude_deg, p.site.longitude_deg);
            [~, k] = min(zen);
            tc.verifyLessThan(abs(az(k) - 180), 2);
            tc.verifyLessThan(abs(zen(k) - (p.site.latitude_deg - 23.44)), 0.5);
        end
    end
end
