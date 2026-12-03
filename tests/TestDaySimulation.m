classdef TestDaySimulation < matlab.unittest.TestCase
    %TESTDAYSIMULATION Requirements checked on the Simulink day simulation, and
    %   agreement between the dynamic (Simulink) and quasi-static models.
    %   Uses results/day_results.json written by wwRunDaySimulation (run_all.m
    %   runs it first); runs the simulation itself if the file is missing.

    properties
        R
        p
    end

    methods (TestClassSetup)
        function load(tc)
            tc.assumeTrue(license('test', 'Simulink') == 1, 'Simulink not available');
            tc.p = wwParams();
            f = fullfile(tc.p.root, 'results', 'day_results.json');
            if ~exist(f, 'file')
                wwRunDaySimulation(tc.p, [], [], false);
            end
            tc.R = jsondecode(fileread(f));
        end
    end

    methods (Test)
        function requirements(tc)
            for pol = {'binary', 'graded'}
                m = tc.R.(pol{1});
                tc.verifyLessThanOrEqual(m.arrival_error_max_deg, tc.p.control.arrive_tol_deg + 1e-6, [pol{1} ': arrival accuracy']);
                tc.verifyLessThanOrEqual(m.current_max_A, m.stall_current_A * 1.1, [pol{1} ': motor current']);
                tc.verifyLessThanOrEqual(m.force_max_N, m.design_force_N * 1.001, [pol{1} ': wind force']);
                tc.verifyLessThanOrEqual(m.time_over_tilt_limit_max_s, 60, [pol{1} ': time above wind limit']);
            end
        end

        function agreesWithQuasiStatic(tc)
            for pol = {'binary', 'graded'}
                m = tc.R.(pol{1});
                q = m.quasi_static;
                tc.verifyEqual(m.pv_kWh, q.pv_kWh, 'RelTol', 0.01, [pol{1} ': PV energy']);
                tc.verifyEqual(m.starts_el + m.starts_az, q.starts_el + q.starts_az, 'AbsTol', 3, [pol{1} ': actuator starts']);
                tc.verifyEqual(m.motor_kWh, q.motor_kWh, 'RelTol', 0.35, [pol{1} ': motor energy']);
            end
        end
    end
end
