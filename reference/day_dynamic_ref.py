"""Python mirror of the Simulink day model (models/windwise_tracker.slx).

Same equations as the Simulink axis subsystems: gated PI position loop with
output saturation and clamping anti-windup, DC motor (L neglected), gearbox,
axis inertia, load torque that always opposes motion (self-locking worm gear).
Scheduler: 1 s tick, decision every 60 s via the same rules as wwSchedulerStep.
PI gains: the analytic loop-shaping design (same formula as the MATLAB fallback).

Writes reference/day_dynamic_ref.json and reference/day_dynamic_ref.png.
"""
import json
import math
import os
import sys

import numpy as np
from scipy.integrate import solve_ivp

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import windwise_ref as w  # noqa: E402


def axis_params(p, key):
    m, a = p["motor"], p["axes"][key]
    return {"J": m["J_motor_kgm2"] + a["J_load_kgm2"] / m["gear_ratio"] ** 2, "coul": a["coulomb_Nm"],
            "cp": p["wind"]["cp_offset_elevation_m" if key == "elevation" else "cp_offset_azimuth_m"]}


def analytic_pi(p, J):
    m, c = p["motor"], p["control"]
    num = m["Kt_NmA"] / m["gear_ratio"]
    den = [J * m["R_ohm"], m["b_motor_Nms"] * m["R_ohm"] + m["Kt_NmA"] * m["Ke_Vsrad"], 0.0]
    s = 1j * c["crossover_rad_s"]
    G = num / np.polyval(den, s)
    cstar = np.exp(1j * (-math.pi + math.radians(c["phase_margin_deg"]))) / G
    return float(cstar.real), float(-c["crossover_rad_s"] * cstar.imag)


def axis_rhs(t, x, cmd_rad, tau_axis, ax, kp, ki, p):
    m = p["motor"]
    wm, th, xi, e_el = x
    e = cmd_rad - th
    u_raw = kp * e + xi
    vmax = m["supply_V"]
    u = min(max(u_raw, -vmax), vmax)
    clamp = (u_raw != u) and (np.sign(e) == np.sign(u_raw))
    dxi = 0.0 if clamp else ki * e
    i = (u - m["Ke_Vsrad"] * wm) / m["R_ohm"]
    w_axis = wm / m["gear_ratio"]
    tl = tau_axis * math.tanh(w_axis / p["control"]["friction_smoothing_rad_s"]) / (m["gear_ratio"] * m["gear_efficiency"])
    dwm = (m["Kt_NmA"] * i - m["b_motor_Nms"] * wm - tl) / ax["J"]
    return [dwm, w_axis, dxi, max(u * i, 0.0)]


def main():
    p = w.load_params()
    tmy = w.load_tmy(os.path.join(w.ROOT, p["site"]["weather_file"]))
    yr = w.Year(p, tmy)
    db = p["tracker"]["deadband_deg"]
    rb = yr.dual_scheduled(db, "binary")
    rg = yr.dual_scheduled(db, "graded")
    P = {}
    for name, r in (("binary", rb), ("graded", rg)):
        poa = w.poa_haydavies(r["tilt"], r["paz"], yr.zen, yr.az, yr.dni, yr.dhi, yr.ghi, yr.doy, p["site"]["albedo"])
        P[name] = w.pv_power(poa, yr.tair, p["pv"])
    off = p["site"]["utc_offset_h"] * 60
    local_day = np.minimum((np.arange(yr.n) + off) // 1440 + 1, 365)
    gain = np.bincount(local_day, weights=P["graded"] - P["binary"], minlength=366)[1:] / 60 / 1000
    gain[[0, -1]] = -np.inf
    doy = int(np.argmax(gain)) + 1
    mid = (doy - 1) * 1440 - off
    day = np.arange(mid, mid + 1440)
    up = day[yr.zen[day] < 90]
    minutes = np.arange(up[0] - 60, up[-1] + 31)
    sun = yr.sun(db)
    tr = p["tracker"]
    cfg_tol, cfg_vtol = p["control"]["arrive_tol_deg"], p["control"]["arrive_speed_deg_s"]
    axes = {"elevation": axis_params(p, "elevation"), "azimuth": axis_params(p, "azimuth")}
    gains = {k: analytic_pi(p, a["J"]) for k, a in axes.items()}
    result = {"doy": doy, "gains": gains, "window_minutes": int(minutes.size)}
    for policy in ("binary", "graded"):
        lim_fun = w.tilt_limit_graded if policy == "graded" else w.tilt_limit_binary
        lim_h = lim_fun(yr.gust_h, p["wind"], tr["tilt_max_deg"])
        x = {"elevation": [0.0, 0.0, 0.0, 0.0], "azimuth": [0.0, math.radians(tr["night_azimuth_deg"]), 0.0, 0.0]}
        en = {"elevation": 0, "azimuth": 0}
        cur = {"elevation": 0.0, "azimuth": tr["night_azimuth_deg"]}
        starts = {"elevation": 0, "azimuth": 0}
        e_pv = 0.0
        max_force = 0.0
        max_arrival_err, max_current, max_move_s, move_t = 0.0, 0.0, 0.0, {"elevation": 0, "azimuth": 0}
        log = []
        for j, k in enumerate(minutes):
            h = k // 60
            v = yr.gust_h[h]
            for tick in range(60):
                pos = {a: math.degrees(x[a][1]) for a in x}
                vel = {a: math.degrees(x[a][0] / p["motor"]["gear_ratio"]) for a in x}
                for a in x:
                    if en[a] and abs(cur[a] - pos[a]) < cfg_tol and abs(vel[a]) < cfg_vtol:
                        en[a] = 0
                        max_arrival_err = max(max_arrival_err, abs(cur[a] - pos[a]))
                        max_move_s = max(max_move_s, move_t[a])
                        x[a][0] = 0.0
                if tick == 0:
                    if yr.zen[k] >= 90:
                        tgt = {"elevation": 0.0, "azimuth": tr["night_azimuth_deg"]}
                        need = abs(cur["elevation"]) > 1e-6 or abs(cur["azimuth"] - tgt["azimuth"]) > 1e-6
                    else:
                        # Look one scheduler period ahead: be under the next limit before the gust arrives.
                        lim = min(lim_h[h], lim_h[min((k + 1) // 60, lim_h.size - 1)])
                        if lim < tr["tilt_max_deg"]:
                            lim = max(lim - p["control"]["wind_limit_margin_deg"], 0.0)
                        bt = min(yr.zen[k], tr["tilt_max_deg"], lim)
                        ba = min(max(yr.az[k], tr["azimuth_min_deg"]), tr["azimuth_max_deg"])
                        tgt = {"elevation": min(sun["zen_lead"][k], tr["tilt_max_deg"], lim),
                               "azimuth": min(max(sun["az_lead"][k], tr["azimuth_min_deg"]), tr["azimuth_max_deg"])}
                        need = cur["elevation"] > lim + 1e-9 or w.angle_between(cur["elevation"], cur["azimuth"], bt, ba) > db
                    if need:
                        for a in x:
                            if abs(tgt[a] - cur[a]) > 1e-6:
                                if not en[a]:
                                    starts[a] += 1
                                    move_t[a] = 0
                                en[a] = 1
                            cur[a] = tgt[a]
                force = float(w.wind_force(v, pos["elevation"], p))
                max_force = max(max_force, force)
                for a in x:
                    if en[a]:
                        ax = axes[a]
                        tau = ax["coul"] + force * ax["cp"]
                        kp, ki = gains[a]
                        sol = solve_ivp(axis_rhs, (0.0, 1.0), x[a], method="LSODA", rtol=1e-6, atol=1e-9, max_step=0.01,
                                        args=(math.radians(cur[a]), tau, ax, kp, ki, p))
                        x[a] = list(sol.y[:, -1])
                        i_est = [(min(max(kp * (math.radians(cur[a]) - th) + xi, -24), 24) - p["motor"]["Ke_Vsrad"] * wm) / p["motor"]["R_ohm"]
                                 for wm, th, xi in zip(sol.y[0], sol.y[1], sol.y[2])]
                        max_current = max(max_current, max(abs(c) for c in i_est))
                        move_t[a] += 1
                pos = {a: math.degrees(x[a][1]) for a in x}
                poa = w.poa_haydavies(pos["elevation"], pos["azimuth"], yr.zen[k], yr.az[k], yr.dni[k], yr.dhi[k], yr.ghi[k], yr.doy[k], p["site"]["albedo"])
                e_pv += float(w.pv_power(poa, yr.tair[k], p["pv"])) * 1.0
            log.append((j, pos["elevation"], pos["azimuth"], cur["elevation"], cur["azimuth"], float(lim_h[h]), float(yr.zen[k])))
        result[policy] = {
            "pv_kWh": e_pv / 3.6e6, "motor_kWh": (x["elevation"][3] + x["azimuth"][3]) / 3.6e6,
            "starts_el": starts["elevation"], "starts_az": starts["azimuth"],
            "arrival_error_max_deg": max_arrival_err, "current_max_A": max_current, "longest_move_s": max_move_s,
            "force_max_N": max_force,
        }
        # quasi-static on the same window (same rules, instantaneous moves)
        tilt = np.empty(minutes.size); paz = np.empty(minutes.size)
        ct, ca = 0.0, tr["night_azimuth_deg"]; qs_starts_el = qs_starts_az = 0; e_mot = 0.0
        for jj, k in enumerate(minutes):
            h = k // 60
            if yr.zen[k] >= 90:
                tt, ta = 0.0, tr["night_azimuth_deg"]
                need = abs(ct) > 1e-6 or abs(ca - ta) > 1e-6
            else:
                lim = lim_h[h]
                tt = min(sun["zen_lead"][k], tr["tilt_max_deg"], lim)
                ta = min(max(sun["az_lead"][k], tr["azimuth_min_deg"]), tr["azimuth_max_deg"])
                need = ct > lim + 1e-9 or w.angle_between(ct, ca, min(yr.zen[k], tr["tilt_max_deg"], lim),
                                                          min(max(yr.az[k], tr["azimuth_min_deg"]), tr["azimuth_max_deg"])) > db
            if need:
                fm = float(w.wind_force(yr.gust_h[h], 0.5 * (ct + tt), p))
                if abs(tt - ct) > 1e-6:
                    qs_starts_el += 1
                    e_mot += w.move_energy(abs(tt - ct), axes["elevation"]["coul"] + fm * axes["elevation"]["cp"], p)
                if abs(ta - ca) > 1e-6:
                    qs_starts_az += 1
                    e_mot += w.move_energy(abs(ta - ca), axes["azimuth"]["coul"] + fm * axes["azimuth"]["cp"], p)
                ct, ca = tt, ta
            tilt[jj], paz[jj] = ct, ca
        poa = w.poa_haydavies(tilt, paz, yr.zen[minutes], yr.az[minutes], yr.dni[minutes], yr.dhi[minutes], yr.ghi[minutes], yr.doy[minutes], p["site"]["albedo"])
        result[policy]["quasi_static"] = {"pv_kWh": float(w.pv_power(poa, yr.tair[minutes], p["pv"]).sum() / 60 / 1000),
                                          "motor_kWh": e_mot / 3.6e6, "starts_el": qs_starts_el, "starts_az": qs_starts_az}
        result[policy]["_log"] = log
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        for policy, c in (("binary", "tab:orange"), ("graded", "tab:green")):
            L = np.array(result[policy]["_log"])
            ax[0].plot(L[:, 0] / 60, L[:, 1], c, label=f"{policy} tilt")
            ax[1].plot(L[:, 0] / 60, L[:, 2], c, label=f"{policy} azimuth")
        L = np.array(result["graded"]["_log"])
        ax[0].plot(L[:, 0] / 60, np.minimum(L[:, 6], 80), "k:", label="sun zenith")
        ax[0].plot(L[:, 0] / 60, L[:, 5], color="0.6", label="graded limit")
        ax[0].legend(); ax[1].legend(); ax[1].set_xlabel("hours since window start")
        fig.savefig(os.path.join(w.ROOT, "reference", "day_dynamic_ref.png"), dpi=110)
    except Exception as exc:  # plotting is optional
        print("plot skipped:", exc)
    for policy in ("binary", "graded"):
        result[policy].pop("_log")
    with open(os.path.join(w.ROOT, "reference", "day_dynamic_ref.json"), "w", encoding="utf-8") as f:
        json.dump(result, f, indent=1)
    print(json.dumps(result, indent=1))


if __name__ == "__main__":
    main()
