"""Independent Python reference implementation of the WindWise tracker models.

This file re-implements, line by line from the equations in docs/MODEL.md, the
quasi-static annual model that the MATLAB code in src/ implements. It exists only
to cross-check the MATLAB results (tests/TestCrossCheck.m reads the JSON this
script writes). The MATLAB/Simulink code is the project deliverable.

Usage (from the repository root):
    python reference/windwise_ref.py            # writes reference/reference_values.json
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
D2R = math.pi / 180.0
R2D = 180.0 / math.pi
JD_2026 = 2461041.5          # Julian day of 2026-01-01 00:00 UTC
DAYS_BEFORE_MONTH = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334]


# ---------------------------------------------------------------- inputs
def load_params(path=None):
    with open(path or os.path.join(ROOT, "config", "tracker_params.json"), encoding="utf-8") as f:
        return json.load(f)


def load_tmy(path):
    """Read a PVGIS TMY csv. Returns dict of hourly arrays (8760) in UTC order."""
    rows = []
    with open(path, encoding="utf-8") as f:
        lines = f.read().splitlines()
    start = next(i for i, l in enumerate(lines) if l.startswith("time(UTC)"))
    for line in lines[start + 1:]:
        parts = line.split(",")
        if len(parts) < 10 or ":" not in parts[0]:
            break
        stamp = parts[0]
        month, day, hour = int(stamp[4:6]), int(stamp[6:8]), int(stamp[9:11])
        rows.append((month, day, hour, *map(float, parts[1:10])))
    a = np.array(rows, dtype=float)
    doy = np.array([DAYS_BEFORE_MONTH[int(m) - 1] + int(d) for m, d in a[:, :2]])
    hour_of_year = (doy - 1) * 24 + a[:, 2]
    order = np.argsort(hour_of_year, kind="stable")
    a, hour_of_year, doy = a[order], hour_of_year[order], doy[order]
    return {
        "hour_of_year": hour_of_year, "doy": doy,
        "T2m": a[:, 3], "GHI": a[:, 5], "DNI": a[:, 6], "DHI": a[:, 7], "WS10": a[:, 9],
    }


# ---------------------------------------------------------------- sun
def solar_position(jd, lat_deg, lon_deg):
    """NOAA solar position (refraction corrected). jd: Julian day (UTC).
    Returns (apparent zenith deg, azimuth deg clockwise from north)."""
    jd = np.asarray(jd, dtype=float)
    jc = (jd - 2451545.0) / 36525.0
    L0 = np.mod(280.46646 + jc * (36000.76983 + jc * 0.0003032), 360.0)
    M = 357.52911 + jc * (35999.05029 - 0.0001537 * jc)
    e = 0.016708634 - jc * (0.000042037 + 0.0000001267 * jc)
    C = (np.sin(M * D2R) * (1.914602 - jc * (0.004817 + 0.000014 * jc))
         + np.sin(2 * M * D2R) * (0.019993 - 0.000101 * jc)
         + np.sin(3 * M * D2R) * 0.000289)
    true_long = L0 + C
    omega = 125.04 - 1934.136 * jc
    app_long = true_long - 0.00569 - 0.00478 * np.sin(omega * D2R)
    eps0 = 23.0 + (26.0 + (21.448 - jc * (46.815 + jc * (0.00059 - jc * 0.001813))) / 60.0) / 60.0
    eps = eps0 + 0.00256 * np.cos(omega * D2R)
    decl = np.arcsin(np.sin(eps * D2R) * np.sin(app_long * D2R))
    y = np.tan(eps * D2R / 2.0) ** 2
    eot = 4.0 * R2D * (y * np.sin(2 * L0 * D2R) - 2 * e * np.sin(M * D2R)
                       + 4 * e * y * np.sin(M * D2R) * np.cos(2 * L0 * D2R)
                       - 0.5 * y * y * np.sin(4 * L0 * D2R) - 1.25 * e * e * np.sin(2 * M * D2R))
    minutes_utc = np.mod(jd - 0.5, 1.0) * 1440.0
    tst = np.mod(minutes_utc + eot + 4.0 * lon_deg, 1440.0)
    ha = np.where(tst / 4.0 < 0, tst / 4.0 + 180.0, tst / 4.0 - 180.0)
    lat = lat_deg * D2R
    cosz = np.sin(lat) * np.sin(decl) + np.cos(lat) * np.cos(decl) * np.cos(ha * D2R)
    cosz = np.clip(cosz, -1.0, 1.0)
    zen = np.arccos(cosz) * R2D
    sinz = np.sin(zen * D2R)
    den = np.cos(lat) * np.where(np.abs(sinz) < 1e-12, 1e-12, sinz)
    x = np.clip((np.sin(lat) * cosz - np.sin(decl)) / den, -1.0, 1.0)
    acosx = np.arccos(x) * R2D
    az = np.where(ha > 0, np.mod(acosx + 180.0, 360.0), np.mod(540.0 - acosx, 360.0))
    elev = 90.0 - zen
    te = np.tan(np.where(np.abs(elev) < 1e-6, 1e-6, elev) * D2R)
    refr = np.where(elev > 85.0, 0.0,
           np.where(elev > 5.0, 58.1 / te - 0.07 / te ** 3 + 0.000086 / te ** 5,
           np.where(elev > -0.575,
                    1735.0 + elev * (-518.2 + elev * (103.4 + elev * (-12.79 + elev * 0.711))),
                    -20.772 / te))) / 3600.0
    return zen - refr, az


def minute_jd(minute_index, offset_min=0.0):
    return JD_2026 + (np.asarray(minute_index, dtype=float) + 0.5 + offset_min) / 1440.0


# ---------------------------------------------------------------- irradiance / PV
def poa_haydavies(tilt, paz, zen, az, dni, dhi, ghi, doy, albedo):
    tilt_r, zen_r = np.radians(tilt), np.radians(zen)
    cos_aoi = np.cos(zen_r) * np.cos(tilt_r) + np.sin(zen_r) * np.sin(tilt_r) * np.cos(np.radians(az - paz))
    up = zen < 90.0
    proj = np.where(up, np.maximum(cos_aoi, 0.0), 0.0)
    dni_extra = 1361.0 * (1.0 + 0.033 * np.cos(2.0 * math.pi * doy / 365.0))
    ai = np.where(up, dni / dni_extra, 0.0)
    rb = proj / np.maximum(np.cos(zen_r), 0.01745)
    beam = dni * proj
    sky = np.maximum(dhi * ai * rb, 0.0) + np.maximum(dhi * (1.0 - ai) * 0.5 * (1.0 + np.cos(tilt_r)), 0.0)
    ground = ghi * albedo * 0.5 * (1.0 - np.cos(tilt_r))
    return beam + sky + ground


def pv_power(poa, t_air, pv):
    tc = t_air + poa * (pv["noct_C"] - 20.0) / 800.0
    p = pv["area_m2"] * pv["efficiency_stc"] * poa * (1.0 + pv["temp_coeff_per_K"] * (tc - 25.0)) * (1.0 - pv["system_loss"])
    return np.maximum(p, 0.0)


# ---------------------------------------------------------------- wind
def gust_speed(ws10, w):
    return w["gust_factor"] * ws10 * (w["panel_height_m"] / 10.0) ** w["shear_exponent"]


def normal_coeff(tilt_deg, w):
    return w["cn_flat"] + (w["cn_max"] - w["cn_flat"]) * np.sin(np.radians(tilt_deg))


def tilt_limit_graded(v, w, tilt_max):
    """Largest tilt whose wind normal force stays at or below the design force."""
    v = np.asarray(v, dtype=float)
    cn_design = normal_coeff(tilt_max, w)       # binary stow's worst case: full tilt at the design gust
    cn_allow = cn_design * (w["design_gust_ms"] / np.maximum(v, 1e-6)) ** 2
    s = (cn_allow - w["cn_flat"]) / (w["cn_max"] - w["cn_flat"])
    lim = np.degrees(np.arcsin(np.clip(s, 0.0, 1.0)))
    lim = np.where(cn_allow >= w["cn_max"], 90.0, lim)
    return np.minimum(lim, tilt_max)


def design_force(p):
    w = p["wind"]
    return float(wind_force(w["design_gust_ms"], p["tracker"]["tilt_max_deg"], p))


def tilt_limit_binary(v, w, tilt_max):
    return np.where(np.asarray(v) >= w["design_gust_ms"], 0.0, tilt_max)


def wind_force(v, tilt_deg, p):
    w = p["wind"]
    return 0.5 * w["air_density_kgm3"] * v * v * p["pv"]["area_m2"] * normal_coeff(tilt_deg, w)


# ---------------------------------------------------------------- motor energy (quasi-static)
def move_energy(delta_deg, load_torque_axis, p):
    """Electrical energy [J] for a slew of delta_deg at full supply voltage."""
    if delta_deg <= 0.0:
        return 0.0
    m = p["motor"]
    tl = load_torque_axis / (m["gear_ratio"] * m["gear_efficiency"])
    w_m = (m["supply_V"] - m["R_ohm"] * tl / m["Kt_NmA"]) / (m["Ke_Vsrad"] + m["R_ohm"] * m["b_motor_Nms"] / m["Kt_NmA"])
    if w_m <= 0.0:
        return float("inf")
    i = (tl + m["b_motor_Nms"] * w_m) / m["Kt_NmA"]
    t = math.radians(delta_deg) * m["gear_ratio"] / w_m
    return m["supply_V"] * i * t


# ---------------------------------------------------------------- strategies
def single_axis_orientation(zen, az, p):
    zr, ar = np.radians(zen), np.radians(az)
    rot = np.degrees(np.arctan2(np.sin(zr) * np.sin(ar), np.cos(zr)))  # >0 faces east
    rot = np.clip(rot, -p["single_axis"]["max_rotation_deg"], p["single_axis"]["max_rotation_deg"])
    up = zen < 90.0
    tilt = np.where(up, np.abs(rot), 0.0)
    paz = np.where(rot >= 0.0, 90.0, 270.0)
    return tilt, paz


def angle_between(t1, a1, t2, a2):
    t1, a1, t2, a2 = (math.radians(x) for x in (t1, a1, t2, a2))
    c = math.cos(t1) * math.cos(t2) + math.sin(t1) * math.sin(t2) * math.cos(a1 - a2)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def run_scheduler(sun, wind_hourly, p, deadband_deg, stow="graded"):
    """Minute-step dual-axis scheduler. Returns orientation arrays + move statistics."""
    tr, w = p["tracker"], p["wind"]
    zen, az, zen_l, az_l = sun["zen"], sun["az"], sun["zen_lead"], sun["az_lead"]
    n = zen.size
    lim_fun = tilt_limit_graded if stow == "graded" else tilt_limit_binary
    lim_h = lim_fun(wind_hourly, w, tr["tilt_max_deg"])
    tilt = np.empty(n)
    paz = np.empty(n)
    cur_t, cur_a = 0.0, tr["night_azimuth_deg"]
    moves = starts_az = starts_el = 0
    travel_az = travel_el = 0.0
    e_motor = 0.0
    amin, amax = tr["azimuth_min_deg"], tr["azimuth_max_deg"]
    tmax = tr["tilt_max_deg"]
    coul_az = p["axes"]["azimuth"]["coulomb_Nm"]
    coul_el = p["axes"]["elevation"]["coulomb_Nm"]
    for k in range(n):
        h = k // 60
        v = wind_hourly[h]
        if zen[k] >= 90.0:
            tgt_t, tgt_a = 0.0, tr["night_azimuth_deg"]
            need = abs(cur_t - tgt_t) > 1e-6 or abs(cur_a - tgt_a) > 1e-6
        else:
            lim = lim_h[h]
            best_t = min(zen[k], tmax, lim)
            best_a = min(max(az[k], amin), amax)
            tgt_t = min(zen_l[k], tmax, lim)
            tgt_a = min(max(az_l[k], amin), amax)
            need = cur_t > lim + 1e-9 or angle_between(cur_t, cur_a, best_t, best_a) > deadband_deg
        if need:
            d_el, d_az = abs(tgt_t - cur_t), abs(tgt_a - cur_a)
            if d_el > 1e-6 or d_az > 1e-6:
                moves += 1
                f_mid = wind_force(v, 0.5 * (cur_t + tgt_t), p)
                if d_az > 1e-6:
                    starts_az += 1
                    travel_az += d_az
                    e_motor += move_energy(d_az, coul_az + f_mid * w["cp_offset_azimuth_m"], p)
                if d_el > 1e-6:
                    starts_el += 1
                    travel_el += d_el
                    e_motor += move_energy(d_el, coul_el + f_mid * w["cp_offset_elevation_m"], p)
            cur_t, cur_a = tgt_t, tgt_a
        tilt[k], paz[k] = cur_t, cur_a
    force = wind_force(wind_hourly[np.arange(n) // 60], tilt, p)
    return {"max_force_N": float(force.max()), "design_force_N": design_force(p),"tilt": tilt, "paz": paz, "moves": moves, "starts_az": starts_az, "starts_el": starts_el,
            "travel_az_deg": travel_az, "travel_el_deg": travel_el, "motor_kWh": e_motor / 3.6e6}


class Year:
    """Minute-resolution geometry and hourly weather for one TMY year."""

    def __init__(self, p, tmy):
        self.p, self.tmy = p, tmy
        s = p["site"]
        self.n = 8760 * 60
        k = np.arange(self.n)
        self.hour = k // 60
        self.zen, self.az = solar_position(minute_jd(k), s["latitude_deg"], s["longitude_deg"])
        self.doy = tmy["doy"][self.hour]
        self.dni = tmy["DNI"][self.hour]
        self.dhi = tmy["DHI"][self.hour]
        self.ghi = tmy["GHI"][self.hour]
        self.tair = tmy["T2m"][self.hour]
        self.gust_h = gust_speed(tmy["WS10"], p["wind"])
        self._lead_cache = {}

    def sun(self, deadband_deg):
        lead_min = 2.0 * deadband_deg       # sun moves about 0.25 deg/min
        if lead_min not in self._lead_cache:
            s = self.p["site"]
            self._lead_cache[lead_min] = solar_position(minute_jd(np.arange(self.n), lead_min),
                                                        s["latitude_deg"], s["longitude_deg"])
        zl, al = self._lead_cache[lead_min]
        return {"zen": self.zen, "az": self.az, "zen_lead": zl, "az_lead": al}

    def energy_kWh(self, tilt, paz):
        poa = poa_haydavies(tilt, paz, self.zen, self.az, self.dni, self.dhi, self.ghi, self.doy, self.p["site"]["albedo"])
        return float(np.sum(pv_power(poa, self.tair, self.p["pv"])) / 60.0 / 1000.0)

    def fixed(self, tilt_deg):
        return self.energy_kWh(np.full(self.n, tilt_deg), np.full(self.n, self.p["fixed"]["azimuth_deg"]))

    def single_axis(self):
        t, a = single_axis_orientation(self.zen, self.az, self.p)
        return self.energy_kWh(t, a)

    def dual_ideal(self):
        tr = self.p["tracker"]
        up = self.zen < 90.0
        t = np.where(up, np.minimum(self.zen, tr["tilt_max_deg"]), 0.0)
        a = np.where(up, np.clip(self.az, tr["azimuth_min_deg"], tr["azimuth_max_deg"]), tr["night_azimuth_deg"])
        return self.energy_kWh(t, a)

    def dual_scheduled(self, deadband_deg, stow):
        r = run_scheduler(self.sun(deadband_deg), self.gust_h, self.p, deadband_deg, stow)
        r["pv_kWh"] = self.energy_kWh(r["tilt"], r["paz"])
        r["standby_kWh"] = self.p["tracker"]["standby_power_W"] * 8760 / 1000.0
        r["net_kWh"] = r["pv_kWh"] - r["motor_kWh"] - r["standby_kWh"]
        return r


def golden_max(f, a, b, tol=0.05):
    g = (math.sqrt(5) - 1) / 2
    c, d = b - g * (b - a), a + g * (b - a)
    fc, fd = f(c), f(d)
    while b - a > tol:
        if fc > fd:
            b, d, fd = d, c, fc
            c = b - g * (b - a)
            fc = f(c)
        else:
            a, c, fc = c, d, fd
            d = a + g * (b - a)
            fd = f(d)
    x = 0.5 * (a + b)
    return x, f(x)


def main():
    p = load_params()
    tmy = load_tmy(os.path.join(ROOT, p["site"]["weather_file"]))
    yr = Year(p, tmy)
    out = {"n_hours": int(tmy["GHI"].size)}
    out["sum_GHI_kWh_m2"] = float(tmy["GHI"].sum() / 1000.0)
    beta_opt, e_fixed = golden_max(yr.fixed, 0.0, 60.0)
    out["fixed_opt_tilt_deg"] = beta_opt
    out["fixed_kWh"] = e_fixed
    out["single_axis_kWh"] = yr.single_axis()
    out["dual_ideal_kWh"] = yr.dual_ideal()
    db = p["tracker"]["deadband_deg"]
    for stow in ("binary", "graded"):
        r = yr.dual_scheduled(db, stow)
        out[f"dual_{stow}"] = {k: (float(v) if not isinstance(v, np.ndarray) else None)
                               for k, v in r.items() if not isinstance(v, np.ndarray)}
    def scalars(r):
        return {k: float(v) for k, v in r.items() if not isinstance(v, np.ndarray)}

    # design-gust sweep: same peak wind force for both stow policies at each design gust
    sweep = []
    for vd in (8.0, 10.0, 12.0, 15.0):
        q = json.loads(json.dumps(p))
        q["wind"]["design_gust_ms"] = vd
        yr.p = q
        sweep.append({"design_gust_ms": vd,
                      "binary": scalars(yr.dual_scheduled(db, "binary")),
                      "graded": scalars(yr.dual_scheduled(db, "graded"))})
    yr.p = p
    out["design_gust_sweep"] = sweep
    # deadband sweep (graded policy)
    out["deadband_sweep"] = [dict(deadband_deg=d, **scalars(yr.dual_scheduled(d, "graded")))
                             for d in (0.25, 0.5, 1.0, 2.0, 3.0, 5.0)]
    # sample sun positions for unit tests (every 997th minute, daytime and night)
    ks = np.arange(0, yr.n, 997)
    out["sun_samples"] = {"minute": ks.tolist(), "zen": yr.zen[ks].tolist(), "az": yr.az[ks].tolist()}
    with open(os.path.join(ROOT, "reference", "reference_values.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != "sun_samples"}, indent=1))


if __name__ == "__main__":
    sys.exit(main())
