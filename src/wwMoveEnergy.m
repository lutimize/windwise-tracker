function E = wwMoveEnergy(deltaDeg, loadTorqueAxis, p)
%WWMOVEENERGY Quasi-static electrical energy [J] of one slew at full supply voltage.
%   Steady state of the DC motor + gearbox model used in Simulink:
%     omega_m = (V - R*tauL/Kt) / (Ke + R*b/Kt),  i = (tauL + b*omega_m)/Kt,
%     tauL = load torque at the axis / (N*eta),  E = V*i*t,  t = delta*N/omega_m.
%   The Simulink day simulation (wwRunDaySimulation) checks this estimate.

m = p.motor;
E = 0;
if deltaDeg <= 0
    return
end
tl = loadTorqueAxis / (m.gear_ratio * m.gear_efficiency);
wm = (m.supply_V - m.R_ohm * tl / m.Kt_NmA) / (m.Ke_Vsrad + m.R_ohm * m.b_motor_Nms / m.Kt_NmA);
if wm <= 0
    E = Inf;   % stalled: the actuator cannot move this load
    return
end
i = (tl + m.b_motor_Nms * wm) / m.Kt_NmA;
t = deltaDeg * pi / 180 * m.gear_ratio / wm;
E = m.supply_V * i * t;
end
