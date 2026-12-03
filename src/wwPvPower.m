function P = wwPvPower(poa, tAir, pv)
%WWPVPOWER AC-side PV power [W] from plane-of-array irradiance.
%   pv is the p.pv struct. Cell temperature: NOCT model Tc = Ta + POA*(NOCT-20)/800.
%   The numeric core wwPvPowerVec is also called from the Simulink PV block.
P = wwPvPowerVec(poa, tAir, [pv.area_m2, pv.efficiency_stc, pv.temp_coeff_per_K, pv.noct_C, pv.system_loss]);
end
