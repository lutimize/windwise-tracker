"""Cross-check the reference equations against pvlib (NREL SPA and pvlib's Hay-Davies).

pvlib is an independent, widely used open-source PV library. This script writes
reference/pvlib_check.json with the largest deviations found.
"""
import json
import os
import sys

import numpy as np
import pandas as pd
import pvlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import windwise_ref as w  # noqa: E402

p = w.load_params()
s = p["site"]
tmy = w.load_tmy(os.path.join(w.ROOT, s["weather_file"]))

# 1) solar position: every 7th minute of 2026
k = np.arange(0, 8760 * 60, 7)
times = pd.Timestamp("2026-01-01T00:00Z") + pd.to_timedelta(k + 0.5, unit="min")
spa = pvlib.solarposition.spa_python(times, s["latitude_deg"], s["longitude_deg"], altitude=27, pressure=101325, temperature=12)
zen, az = w.solar_position(w.minute_jd(k), s["latitude_deg"], s["longitude_deg"])
up = spa["apparent_elevation"].to_numpy() > 5
dz = np.abs(zen - spa["apparent_zenith"].to_numpy())[up]
daz = np.abs((az - spa["azimuth"].to_numpy() + 180) % 360 - 180)[up]

# 2) Hay-Davies plane-of-array on a dual-axis orientation, hourly at mid-hour
h = np.arange(8760)
ht = pd.Timestamp("2026-01-01T00:30Z") + pd.to_timedelta(h, unit="h")
sp = pvlib.solarposition.spa_python(ht, s["latitude_deg"], s["longitude_deg"])
zen_h, az_h = w.solar_position(w.JD_2026 + (h * 60 + 30) / 1440.0, s["latitude_deg"], s["longitude_deg"])
tilt = np.where(zen_h < 90, np.minimum(zen_h, 80.0), 0.0)
paz = np.where(zen_h < 90, np.clip(az_h, 50, 310), 90.0)
dni_extra = 1361.0 * (1 + 0.033 * np.cos(2 * np.pi * tmy["doy"] / 365.0))
ours = w.poa_haydavies(tilt, paz, zen_h, az_h, tmy["DNI"], tmy["DHI"], tmy["GHI"], tmy["doy"], s["albedo"])
ref = pvlib.irradiance.get_total_irradiance(tilt, paz, zen_h, az_h, tmy["DNI"], tmy["GHI"], tmy["DHI"],
                                            dni_extra=dni_extra, albedo=s["albedo"], model="haydavies")["poa_global"]
ref = np.nan_to_num(np.asarray(ref, dtype=float))
day = zen_h < 90
rel_annual = abs(ours[day].sum() - ref[day].sum()) / ref[day].sum()

# 3) single-axis tracker angle against pvlib.tracking.singleaxis (no backtracking)
st = pvlib.tracking.singleaxis(zen_h, az_h, axis_tilt=0, axis_azimuth=180, max_angle=60, backtrack=False)
t_ours, _ = w.single_axis_orientation(zen_h, az_h, p)
mask = (zen_h < 85) & ~np.isnan(np.asarray(st["surface_tilt"], dtype=float))
dtilt = np.abs(t_ours[mask] - np.asarray(st["surface_tilt"], dtype=float)[mask])

res = {
    "pvlib_version": pvlib.__version__,
    "solar_zenith_max_abs_err_deg": float(dz.max()), "solar_zenith_mean_abs_err_deg": float(dz.mean()),
    "solar_azimuth_max_abs_err_deg": float(daz.max()), "solar_azimuth_mean_abs_err_deg": float(daz.mean()),
    "poa_haydavies_annual_rel_err": float(rel_annual),
    "poa_haydavies_max_abs_err_Wm2": float(np.abs(ours[day] - ref[day]).max()),
    "single_axis_tilt_max_abs_err_deg": float(dtilt.max()),
}
with open(os.path.join(w.ROOT, "reference", "pvlib_check.json"), "w", encoding="utf-8") as f:
    json.dump(res, f, indent=1)
print(json.dumps(res, indent=1))

# SPA samples for tests/TestSolarPosition.m (daytime minutes, every 30th sample above 5 deg elevation)
idx = np.flatnonzero(up)[::30]
with open(os.path.join(w.ROOT, "tests", "reference", "spa_samples.csv"), "w", encoding="utf-8") as f:
    f.write("minute_of_year,spa_apparent_zenith_deg,spa_azimuth_deg\n")
    for i in idx:
        f.write(f"{k[i]},{spa['apparent_zenith'].iloc[i]:.6f},{spa['azimuth'].iloc[i]:.6f}\n")
print("spa samples:", idx.size)
