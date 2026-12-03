function P = wwPvPowerVec(poa, tAir, pv)
%WWPVPOWERVEC PV power [W]; pv = [area eff tempCoeff noct systemLoss]. Codegen-safe.
tc = tAir + poa .* (pv(4) - 20) / 800;
P = pv(1) * pv(2) .* poa .* (1 + pv(3) .* (tc - 25)) .* (1 - pv(5));
P = max(P, 0);
end
