# Model description

All parameters live in `config/tracker_params.json`, read by both the MATLAB code (`wwParams`)
and the independent Python reference (`reference/windwise_ref.py`). Values marked *assumed*
are representative engineering values for a small pole-mounted dual-axis tracker; they are
not taken from a specific product datasheet.

## 1. Site and weather

* Busan, Republic of Korea, 35.18 N, 129.08 E, UTC+9.
* PVGIS typical meteorological year (hourly GHI, DNI, DHI, air temperature, 10 m wind speed),
  see `data/DATA_SOURCE.md`. Months come from different years; all are placed in 2026 for sun geometry.
* Sun geometry is evaluated every minute (525,600 points per year); hourly weather is held
  over its clock hour.

## 2. Sun position

NOAA Solar Calculator equations (Meeus based) with the NOAA refraction approximation
(`wwSolarPosition`). Checked against NREL SPA as implemented in pvlib 0.16.1 over a full year:
max zenith error 0.013 deg, max azimuth error 0.033 deg (elevation above 5 deg).

## 3. Plane-of-array irradiance and PV power

Hay-Davies transposition (`wwPoaHayDavies`):

```
POA = DNI*cos(AOI) + DHI*[ Ai*Rb + (1 - Ai)*(1 + cos(beta))/2 ] + GHI*albedo*(1 - cos(beta))/2
Ai  = DNI / DNI_extra,   Rb = max(cos AOI, 0) / max(cos Z, 0.01745)
```

identical to `pvlib.irradiance.haydavies` (max difference 5e-13 W/m^2). PV power (`wwPvPower`):

```
Tc = Ta + POA*(NOCT - 20)/800
P  = A * eta * POA * (1 + gamma*(Tc - 25)) * (1 - L_sys)
```

A = 10 m^2, eta = 21.5 %, gamma = -0.34 %/K, NOCT = 45 C, system losses 14 % (*assumed*).
Reflection (IAM), soiling and inverter clipping are not modelled; they affect all configurations alike.

## 4. Wind load

Peak gust at panel height from the hourly 10 m mean wind:

```
v = G * WS10 * (z/10)^alpha,   G = 1.5, z = 4 m, alpha = 0.14  (assumed)
```

Wind normal force on the panel, flat-plate approximation, worst-case wind direction:

```
F(v, beta) = 0.5 * rho * v^2 * A * CN(beta),   CN(beta) = CN_flat + (CN_max - CN_flat) * sin(beta)
CN_flat = 0.15, CN_max = 1.2  (assumed)
```

This is a deliberately simple model. It is enough to compare two stow policies under the
*same* structural load, which is the question this project answers. It is not a
structural design method; real projects use wind-tunnel coefficients and the local code.

## 5. Stow policies (the contribution)

Both policies accept the same design force: the force at full tilt (80 deg) at the design gust
`v_d` (10 m/s by default, 725 N).

* **Binary stow** (conventional): track normally below `v_d`; at or above it, lay flat.
* **Graded stow** (WindWise): never lay flat unless necessary. Cap the tilt so the wind
  force stays at the design force:

  ```
  CN(beta_max) * v^2 = CN(80 deg) * v_d^2   ->   beta_max(v) = asin( (CN(80)*(v_d/v)^2 - CN_flat) / (CN_max - CN_flat) )
  ```

  and keep tracking the sun in azimuth. Above about 28 m/s even flat exceeds the design
  force; both policies are then flat (never reached in the TMY).

## 6. Scheduler (`wwSchedulerStep`, shared by the annual model and Simulink)

Every 60 s:
1. Sun below the horizon: park flat, facing east.
2. Current tilt above the wind limit: move now.
3. Angle between the panel normal and the best allowed orientation greater than the
   deadband (1 deg): move to the position the sun will reach half a deadband later
   (lead of 2 x deadband minutes), so the pointing error swings around zero.

## 7. Axis dynamics (Simulink, `wwBuildModel`)

Each axis: 24 V DC motor (armature inductance neglected), gearbox N = 9000 with efficiency 0.40
(self-locking worm stage), axis inertia, Coulomb load torque plus wind torque.

```
i        = (V - Ke*w_m) / R
J_eq*dw_m/dt = Kt*i - b*w_m - (tau_c + F*e_cp) * tanh(w_axis/eps) / (N*eta)
d(theta)/dt  = w_m / N
```

Load torque always opposes motion: a self-locking gear cannot be back-driven by the wind,
so holding position costs no energy.

Moving down to a lower wind limit takes a few seconds, while the hourly gust input steps in an
instant. The first Simulink run showed the consequence: for 2.4 s the force was 764.5 N, 5 % above
the 725.2 N design force, which the quasi-static study cannot show. In the Simulink model the scheduler
therefore looks one period (1 min) ahead for the wind limit and keeps 0.2 deg of margin for the
arrival tolerance and the overshoot. The peak drops to 725.0 N and costs less than 0.01 kWh on that day.
On a real tracker the look-ahead has to come from a wind forecast or an upwind anemometer.

Motor: R = 1.2 ohm, Kt = Ke = 0.05, J_m = 2e-5 kg m^2
(*assumed*), giving about 3 deg/s axis speed and 3600 N m stall torque at the axis.
Axis inertia 250/400 kg m^2 and Coulomb torque 40/60 N m (elevation/azimuth, *assumed*).

Position control: PI on the axis angle, output limited to +-24 V with clamping anti-windup,
designed with `pidtune` for a 4 rad/s crossover and 70 deg phase margin. A PI (not PID) is
used because near crossover the plant is almost a pure integrator: the analytic design showed
that meeting the phase margin with derivative action would need a negative derivative gain.
The scheduler enables an axis for a move and switches it off once the error is below 0.05 deg
and the axis speed below 0.2 deg/s.

Electrical energy is the integral of max(V*i, 0) (no regeneration through a worm gear).
The quasi-static annual model uses the steady-slew energy of the same equations (`wwMoveEnergy`);
the Simulink day simulation checks it.

## 8. Limitations

* Hourly mean wind with a fixed gust factor; real stow decisions use measured gusts.
* One isolated tracker: no row-to-row shading, so no backtracking.
* Single TMY year, clear-sky effects come only from the TMY irradiance.
* Wind direction ignored (worst case for every hour).
