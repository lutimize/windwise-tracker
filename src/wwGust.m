function v = wwGust(ws10, p)
%WWGUST Peak gust speed at panel height [m/s] from the hourly 10 m mean wind.
%   v = G * WS10 * (z/10)^alpha  (gust factor G, power-law shear exponent alpha)
w = p.wind;
v = w.gust_factor * ws10 * (w.panel_height_m / 10)^w.shear_exponent;
end
