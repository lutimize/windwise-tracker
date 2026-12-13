classdef TestRequirements < matlab.unittest.TestCase
    %TESTREQUIREMENTS Year-long checks of the requirements in docs/REQUIREMENTS.md
    %   (quasi-static model, every minute of the Busan TMY year).

    properties
        p
        Y
        R
    end

    methods (TestClassSetup)
        function simulateYear(tc)
            tc.p = wwParams();
            tc.Y = wwYear(tc.p, wwLoadTMY(fullfile(tc.p.root, tc.p.site.weather_file)));
            tc.R.binary = wwRunScheduler(tc.Y, tc.p, tc.p.tracker.deadband_deg, 'binary');
            tc.R.graded = wwRunScheduler(tc.Y, tc.p, tc.p.tracker.deadband_deg, 'graded');
        end
    end

    methods (Test)
        function R1_windForceWithinDesign(tc)
            % The wind normal force never exceeds the design force with either policy.
            for pol = {'binary', 'graded'}
                r = tc.R.(pol{1});
                tc.verifyLessThanOrEqual(r.max_force_N, r.design_force_N * (1 + 1e-9), pol{1});
            end
        end

        function R2_tiltNeverAboveWindLimit(tc)
            lim = wwTiltLimit(tc.Y.gustHourly(tc.Y.hour), tc.p, 'graded');
            tc.verifyLessThanOrEqual(max(tc.R.graded.tilt - lim), 1e-9);
        end

        function R3_parkedFlatAtNight(tc)
            night = tc.Y.zen >= 90;
            tc.verifyEqual(max(tc.R.graded.tilt(night)), 0);
            tc.verifyEqual(unique(tc.R.graded.paz(night)), tc.p.tracker.night_azimuth_deg);
        end

        function R4_pointingWithinDeadband(tc)
            % Where wind and mechanical limits do not bind, the panel stays within the
            % deadband (plus one minute of sun motion) of the sun.
            r = tc.R.graded;
            tr = tc.p.tracker;
            lim = wwTiltLimit(tc.Y.gustHourly(tc.Y.hour), tc.p, 'graded');
            free = tc.Y.zen < min(tr.tilt_max_deg, lim) - 1 & tc.Y.az > tr.azimuth_min_deg + 1 & tc.Y.az < tr.azimuth_max_deg - 1;
            err = wwAngleBetween(r.tilt(free), r.paz(free), tc.Y.zen(free), tc.Y.az(free));
            tc.verifyLessThanOrEqual(max(err), tr.deadband_deg + 0.3);
        end

        function R5_actuatorCanMoveAtDesignWind(tc)
            % At the design force the motor still moves both axes (load below stall).
            F = tc.p.wind.design_force_N;
            for ax = {'elevation', 'azimuth'}
                a = tc.p.axes.(ax{1});
                cp = tc.p.wind.(['cp_offset_' ax{1} '_m']);
                load = a.coulomb_Nm + F * cp;
                tc.verifyLessThan(load, 0.5 * a.stall_torque_axis_Nm, ax{1});
                tc.verifyTrue(isfinite(wwMoveEnergy(10, load, tc.p)));
            end
        end

        function R6_gradedKeepsMoreEnergy(tc)
            % Same design load, but graded stow keeps at least 3 % more PV energy than
            % binary stow on this site at the configured design gust.
            tc.verifyGreaterThan(tc.R.graded.pv_kWh, 1.03 * tc.R.binary.pv_kWh);
        end
    end
end
