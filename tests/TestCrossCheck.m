classdef TestCrossCheck < matlab.unittest.TestCase
    %TESTCROSSCHECK MATLAB annual model versus the independent Python reference.
    %   reference/reference_values.json is produced by reference/windwise_ref.py,
    %   which re-implements the equations separately (and whose sun position and
    %   Hay-Davies model are themselves checked against pvlib).

    properties
        p
        ref
        Y
    end

    methods (TestClassSetup)
        function load(tc)
            tc.p = wwParams();
            tc.ref = jsondecode(fileread(fullfile(tc.p.root, 'reference', 'reference_values.json')));
            tc.Y = wwYear(tc.p, wwLoadTMY(fullfile(tc.p.root, tc.p.site.weather_file)));
        end
    end

    methods (Test)
        function weatherFile(tc)
            tmy = tc.Y.tmy;
            tc.verifyEqual(numel(tmy.GHI), 8760);
            tc.verifyEqual(sum(tmy.GHI) / 1000, tc.ref.sum_GHI_kWh_m2, 'RelTol', 1e-9);
        end

        function sunSamples(tc)
            s = tc.ref.sun_samples;
            k = s.minute + 1;
            tc.verifyEqual(tc.Y.zen(k), s.zen(:), 'AbsTol', 1e-6);
            tc.verifyEqual(tc.Y.az(k), s.az(:), 'AbsTol', 1e-6);
        end

        function singleAndIdeal(tc)
            [t1, a1] = wwSingleAxis(tc.Y.zen, tc.Y.az, tc.p);
            tc.verifyEqual(wwEnergy(tc.Y, tc.p, t1, a1), tc.ref.single_axis_kWh, 'RelTol', 1e-6);
            tr = tc.p.tracker;
            up = tc.Y.zen < 90;
            tI = min(tc.Y.zen, tr.tilt_max_deg) .* up;
            aI = min(max(tc.Y.az, tr.azimuth_min_deg), tr.azimuth_max_deg);
            aI(~up) = tr.night_azimuth_deg;
            tc.verifyEqual(wwEnergy(tc.Y, tc.p, tI, aI), tc.ref.dual_ideal_kWh, 'RelTol', 1e-6);
        end

        function fixedTilt(tc)
            e = wwEnergy(tc.Y, tc.p, tc.ref.fixed_opt_tilt_deg * ones(tc.Y.n, 1), 180 * ones(tc.Y.n, 1));
            tc.verifyEqual(e, tc.ref.fixed_kWh, 'RelTol', 1e-6);
        end

        function scheduledPolicies(tc)
            pol = {'binary', 'graded'};
            for k = 1:2
                r = wwRunScheduler(tc.Y, tc.p, tc.p.tracker.deadband_deg, pol{k});
                e = tc.ref.(['dual_' pol{k}]);
                tc.verifyEqual(r.pv_kWh, e.pv_kWh, 'RelTol', 1e-4, pol{k});
                tc.verifyEqual(r.moves, e.moves, 'RelTol', 1e-3, pol{k});
                tc.verifyEqual(r.motor_kWh, e.motor_kWh, 'RelTol', 1e-3, pol{k});
            end
        end
    end
end
