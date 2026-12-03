function [num, den] = wwAxisPlant(p, axisName)
%WWAXISPLANT Linear model of one tracker axis: motor voltage [V] -> axis angle [rad].
%   DC motor (armature inductance neglected) driving the axis through a gear N:
%       theta_axis(s)/V(s) = (Kt/N) / ( s * (J_eq*R*s + b*R + Kt*Ke) )
%   Returned as polynomial coefficients so it works with or without the
%   Control System Toolbox: G = tf(num, den).
m = p.motor;
a = p.axes.(axisName);
num = m.Kt_NmA / m.gear_ratio;
den = [a.J_eq * m.R_ohm, m.b_motor_Nms * m.R_ohm + m.Kt_NmA * m.Ke_Vsrad, 0];
end
