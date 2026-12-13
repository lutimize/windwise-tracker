# Requirements and how they are verified

Each requirement was first written in plain language and then encoded as an automated
`matlab.unittest` check, both by Claude Code (see `docs/GENAI.md`). Run all of them with
`runtests('tests')`.

| ID | Requirement | Verified by |
|---|---|---|
| R1 | The wind normal force on the panel never exceeds the design force (both stow policies, every minute of the year). | `TestRequirements/R1_windForceWithinDesign` |
| R2 | Graded stow never commands a tilt above the wind limit for the current gust. | `TestRequirements/R2_tiltNeverAboveWindLimit` |
| R3 | At night the tracker is parked flat, facing east. | `TestRequirements/R3_parkedFlatAtNight` |
| R4 | When no limit binds, the panel stays within the deadband (+0.3 deg of sun motion) of the sun. | `TestRequirements/R4_pointingWithinDeadband` |
| R5 | At the design wind force both actuators can still move (load below half the stall torque). | `TestRequirements/R5_actuatorCanMoveAtDesignWind` |
| R6 | At the same design load, graded stow keeps at least 3 % more PV energy than binary stow (Busan, 10 m/s design gust). | `TestRequirements/R6_gradedKeepsMoreEnergy` |
| D1 | Simulink: each move ends within 0.05 deg of the command. | `TestDaySimulation/requirements` |
| D2 | Simulink: motor current stays within 1.1 x the stall current. | `TestDaySimulation/requirements` |
| D3 | Simulink: wind force stays within the design force, also while the panel is moving (0.1 % tolerance). | `TestDaySimulation/requirements` |
| D4 | Simulink: after the wind limit drops, the tilt is back under it within 60 s. | `TestDaySimulation/requirements` |
| D5 | Simulink and the quasi-static model agree: PV energy within 1 %, actuator starts within 3, motor energy within 35 %. | `TestDaySimulation/agreesWithQuasiStatic` |
| V1 | Sun position within 0.05 deg (zenith) / 0.10 deg (azimuth) of NREL SPA. | `TestSolarPosition` |
| V2 | MATLAB annual results equal the independent Python reference. | `TestCrossCheck` |
