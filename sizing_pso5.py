#!/usr/bin/env python3
"""
sizing_pso3.py - PV + battery (BESS) sizing for a Kenyan C&I site, scenario-based PSO.
                 Runs on THREE datasets (one at a time, chosen by a switch):
                     MAT2      1-minute data, one 24 h template day        (pvLoadCostData.mat)
                     THIWASCO  1-minute data, measured load, several days  (per-minute CSV)
                     MENDELEY  30-minute data, year-long, two load sets:   (per-30-min CSVs)
                               "hospital" (Reference Hospital) or
                               "wastewater" (Commercial Wastewater Treatment Plant)

WHAT IT DOES
------------
Sizes three decision variables - PV array (kWp), battery energy (kWh) and battery
inverter/PCS (kW, parametrised as a C-rate) - to MINIMISE total lifecycle cost
(equipment + energy bill + demand charge) subject to
    * a cap on curtailed PV (self-consumption priority, zero export), and
    * an optional minimum peak-demand reduction.
Peak reduction, curtailment, self-consumption and every cost item are reported.

DATASET SWITCH
--------------
Edit CFG.dataset (and CFG.mendeley_set) below, or use the command line:
    python sizing_pso3.py --dataset MAT2
    python sizing_pso3.py --dataset THIWASCO
    python sizing_pso3.py --dataset MENDELEY --mendeley-set hospital
    python sizing_pso3.py --dataset MENDELEY --mendeley-set wastewater
Only ONE dataset is run per call. To add another Mendeley load set, add one entry to
MENDELEY_SETS (see below); it then becomes available through --mendeley-set.

MODEL
-----
* Load, per dataset
      MAT2      site base load + load profile k (loadSelect 1-4, 1 template day, W in the .mat)
      THIWASCO  measured TOTAL load (kW) from the per-minute CSV, split into 24 h days
      MENDELEY  measured TOTAL load (kW) from the per-30-minute CSV, split into 24 h days
  Every day of the dataset is simulated (--day-mode all). Use --day-mode mean / peak / N
  to collapse the dataset to ONE representative day (the old single-day behaviour).
* Irradiance: clearDay / cloudyDay (1-minute, from pvLoadCostData.mat) for ALL datasets; for
  the 30-minute dataset they are averaged into 30-minute blocks. Weights: --clear-weight.
  Each dataset day is simulated under each day type to a periodic steady state (SoC at the
  end of the day = SoC at the start), AND the transition days (e.g. cloudy right after clear,
  from the SoC the clear day left) are re-planned (disable with --no-robust).
* Demand charge: for a dataset of about a year (>= 360 days) it is billed on the highest peak
  of each CALENDAR MONTH (dataset day 1 = 1 January) and the twelve monthly peaks are summed.
  For shorter datasets the worst peak is billed in all 12 months (the original assumption).
* Tariff: MAT2 = flat costData (22.09 KES/kWh). THIWASCO and MENDELEY = the CI1 time-of-use
  rates of the MATLAB version (13.44 KES/kWh 06:00-22:00, 6.72 off-peak). Override with
  --tariff flat|tou. The dispatch rule itself is tariff-blind (peak shaving + self-consumption).
* Dispatch (day-ahead threshold rule, implementable in the Simulink EMS):
    PV -> load first; surplus PV -> battery; remaining surplus is curtailed (no export).
    Battery discharges only when net load > L (grid-import threshold).
    L is found by bisection = the LOWEST threshold the battery can hold without running
    dry, so the stored energy goes to the highest-load minutes (peak shaving) and the
    battery is empty before the next solar surplus (no avoidable curtailment).
    Optional grid charging.
* Cost = capex + O&M + one replacement + grid energy + demand charge (KES/kVA/month).
  Reported nominal and as NPV.
* PV panel area is reported for the Simulink PV block (kWp -> m2) with matching efficiencies.
* PSO: 3 normalised variables, decaying inertia, velocity clamp, boundary velocity
  reset, Latin-hypercube init, stall restarts, Deb feasibility rules (no giant penalties),
  multiple seeded restarts, pattern-search polish, optional grid-search cross-check.

DATA FILES (assumed formats)
----------------------------
  pvLoadCostData.mat   clearDay, cloudyDay (1440 x 1, W/m2, per minute), costData, and for MAT2
                       also loadData (1440 x 4, W)
  THIWASCO CSV         one row per MINUTE, a header row, a load column in kW (default name
                       "Pload_kW"); row 1 = 00:00 of day 1; 1440 rows per day
  MENDELEY CSVs        one row per 30 MINUTES, a header row, a load column in kW (default name
                       "Power [kW]"); 48 rows per day; row 1 = 00:00 of 1 January
  Change the file names in CFG / MENDELEY_SETS, or pass --load-file; pick the load column with
  --load-column (name or 1-based number) and rescale units with --load-scale (e.g. 0.001 for W).

USAGE
-----
    pip install numpy scipy matplotlib numba      (numba strongly recommended: ~100x faster)
    python sizing_pso3.py                         # MAT2, full run, 1-minute resolution, loadSelect = 2
    python sizing_pso3.py --dataset THIWASCO
    python sizing_pso3.py --dataset MENDELEY --mendeley-set wastewater
    python sizing_pso3.py --dataset MENDELEY --mendeley-set hospital --day-mode mean   # one average day
    python sizing_pso3.py --load-select 3         # MAT2 only: load profile (1-4)
    python sizing_pso3.py --quick                 # fast exploratory run (coarser data, fewer particles)
    python sizing_pso3.py --curt-cap 0.02 --peak-target 0.4 --clear-weight 0.6
    python sizing_pso3.py --sweep-peak 0.2,0.3,0.4 --sweep-curt 0.02,0.05,0.10
    python sizing_pso3.py --grid-charge auto      # let the model decide if grid charging pays
"""
import argparse
import csv
import json
import os
import re
import sys
import tempfile
import time
from collections import namedtuple
from types import SimpleNamespace

import numpy as np
import scipy.io
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

try:
    from numba import njit
    HAVE_NUMBA = True
except Exception:  # numba missing: run the same code as plain Python (slow)
    HAVE_NUMBA = False

    def njit(*args, **kwargs):
        if len(args) == 1 and callable(args[0]) and not kwargs:
            return args[0]

        def deco(f):
            return f
        return deco

# =============================================================================
# CONFIGURATION  (all assumptions live here; most can be overridden on the CLI)
# =============================================================================
CFG = SimpleNamespace(
    # ---- DATASET SWITCH ---------------------------------------------------
    dataset="MAT2",          # "MAT2" | "THIWASCO" | "MENDELEY"   (or --dataset NAME)
    mendeley_set="hospital", # only for MENDELEY: a key of MENDELEY_SETS (or --mendeley-set NAME)
    # ---- data files -------------------------------------------------------
    mat_file="pvLoadCostData.mat",   # per-minute irradiance for ALL datasets; MAT2 load and tariff
    thiwasco_file="THIWASCO_real_load_Apr19to25_2026_1min.csv",   # per-minute THIWASCO load (edit to your file)
    load_file=None,          # explicit CSV path for THIWASCO / MENDELEY (overrides the names above)
    load_column=None,        # CSV load column: name, or 1-based number (None = dataset default)
    load_scale=1.0,          # multiply the CSV values to get kW (1.0 if already kW)
    skip_samples=0,          # CSV rows to skip so that row 1 of the data is 00:00
    load_select=2,           # MAT2 only: 1 Residential | 2 Office | 3 Light industrial | 4 Heavy industrial
    n_samples=1440,          # 1-minute samples per day (24 h; row 1441 of the MAT2 file duplicates row 1)
    stride=1,                # >1 averages this many native samples into one step (exploration only)
    # ---- which days of the dataset are simulated --------------------------
    day_mode="all",          # "all" | "mean" | "peak" | N (1-based day number): collapse to ONE day
    day_step=1,              # with day_mode "all": simulate every k-th day only (exploration only)
    plot_day=None,           # 1-based dataset day shown in the plots (None = day with the highest load peak)
    # ---- scenarios --------------------------------------------------------
    w_clear=1,               # share of clear days; cloudy share = 1 - w_clear
    # ---- tariff -----------------------------------------------------------
    tariff_mode="auto",      # "auto" (MAT2 flat from costData, THIWASCO/MENDELEY ToU) | "flat" | "tou"
    flat_tariff=None,        # KES/kWh; None = mean of costData in the .mat file
    tou_peak=13.44,          # KES/kWh, CI1 peak rate
    tou_offpeak=6.72,        # KES/kWh, CI1 off-peak rate
    tou_peak_start=6.0,      # hour of day (peak period starts)
    tou_peak_end=22.0,       # hour of day (peak period ends)
    tariff_adder=0.0,        # KES/kWh added to every hour (FCC/FERFA etc., placeholder)
    demand_charge=1100.0,    # KES per kVA per month (EPRA CI1 415 V class; same as your Simulink)
    power_factor=0.91,       # kVA = kW / PF  (inferred from your Simulink kVA/kW ratio)
    tariff_escalation=0.0,   # yearly escalation of energy + demand charges
    # ---- finance ----------------------------------------------------------
    years=25,
    discount_rate=0.12,
    repl_year=12,            # battery + PCS replaced once in this year
    opt_basis="npv",         # objective: "npv" or "nominal"
    # ---- unit costs (KES) -------------------------------------------------
    c_pv=65000.0,            # per kWp (assumed to include the PV inverter)
    c_bat=55000.0,           # per kWh
    c_pcs=19000.0,           # per kW
    om_pv=1300.0,            # per kWp-year
    om_bat=1000.0,           # per kWh-year
    om_pcs=400.0,            # per kW-year
    rep_bat=30000.0,         # per kWh
    rep_pcs=13000.0,         # per kW
    # ---- technical --------------------------------------------------------
    eta_pv=0.95,             # PV conversion efficiency (as in the old model)
    pv_losses=0.97,          # soiling / temperature / mismatch
    pv_deg_avg=0.94,         # mean-life PV degradation (0.5 %/yr over 25 y)
    eta_ch=0.95,
    eta_dis=0.95,
    soc_min=0.15,
    soc_max=0.90,
    bat_fade_avg=0.90,       # mean-life usable-capacity factor (100 % -> 80 % over 12 y)
    pv_module_eff=0.21,      # module efficiency for the panel-area conversion (area = kWp / (1 kW/m2 x eff))
    # ---- search bounds ----------------------------------------------------
    pv_max=2000.0,           # kWp  (check against your roof area: ~4.76 m2 per kWp)
    bat_max=6000.0,          # kWh
    c_min=0.05,              # PCS C-rate range  (PCS kW = c * battery kWh)
    c_max=1.00,
    # ---- constraints ------------------------------------------------------
    curt_cap=0.05,           # max weighted curtailed share of PV generation
    peak_target=0.0,         # min peak reduction vs no-system (worst day); 0 = off
    grid_charge="auto",      # "off", "on" or "auto" (auto picks the cheaper of the two)
    robust=True,             # include day-type TRANSITIONS (e.g. clear -> cloudy) in the billed peak
    # ---- PSO --------------------------------------------------------------
    runs=8, particles=40, iters=120,
    w_start=0.9, w_end=0.4, c1=1.6, c2=1.6, vmax=0.25,
    stall_restart=20, stall_stop=45, seed=1,
    # ---- dispatch solver --------------------------------------------------
    bisect_it=14,            # bisection steps for the threshold L
    k_max=6,                 # passes to reach periodic steady state
)

# ---- dataset registry ------------------------------------------------------
# res_min = native time step of the load data in MINUTES. (The irradiance is always 1-minute and is
# averaged to the dataset step.) MAT2 and THIWASCO stay at 1 minute; MENDELEY runs at 30 minutes
# because a year of 1-minute data (525,600 rows) is too heavy for the PSO.
DATASETS = {
    "MAT2":     dict(res_min=1,  label="MAT2 (pvLoadCostData.mat)"),
    "THIWASCO": dict(res_min=1,  label="THIWASCO measured load"),
    "MENDELEY": dict(res_min=30, label="MENDELEY"),
}

# Load sets inside the MENDELEY dataset. Add a line here for any further set; it then works with
# --mendeley-set KEY. "file" = your per-30-minute CSV; "column" = preferred column name pattern(s).
MENDELEY_SETS = {
    "hospital":   dict(label="Reference Hospital",
                       file="Reference-Hospital_30min.csv",
                       column=[r"power.*kw", r"kw"]),
    "wastewater": dict(label="Commercial Wastewater Treatment Plant",
                       file="Commercial-Wastewater_Treatment_Plant_30min.csv",
                       column=[r"power.*kw", r"kw"]),
}
THIWASCO_COLUMN = [r"^pload_kw$", r"load.*kw", r"power.*kw"]

# MAT2 only - same table as the MATLAB `switch loadSelect`: (label, constant base load in kW)
LOAD_CASES = {
    1: ("Residential", 250.0),
    2: ("Office Building", 350.0),
    3: ("Light Industrial", 500.0),
    4: ("Heavy Industrial", 630.0),
}
LOAD_FALLBACK = ("Fallback default", 350.0)
MONTH_DAYS = (31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31)


def resolve_load():
    """MAT2: loadSelect -> (label, base kW, 0-based loadData column). Mirrors the MATLAB switch."""
    sel = int(CFG.load_select)
    if sel in LOAD_CASES:
        label, base = LOAD_CASES[sel]
        col = sel - 1
    else:                                   # "otherwise" branch: 350 kW base, profile 2
        label, base = LOAD_FALLBACK
        col = 1
    return dict(select=sel, label=label, base_kw=base, col=col, matlab_col=col + 1)


def canon_mendeley(name):
    """Accepts a key of MENDELEY_SETS or a loose name ('Reference-Hospital', 'wwtp', '2' ...)."""
    s = str(name).strip().lower()
    if s in MENDELEY_SETS:
        return s
    keys = list(MENDELEY_SETS)
    if s.isdigit() and 1 <= int(s) <= len(keys):
        return keys[int(s) - 1]
    for k, v in MENDELEY_SETS.items():
        if s in v["label"].lower().replace(" ", "-") or s in v["label"].lower() or k in s:
            return k
    if "hosp" in s and "hospital" in MENDELEY_SETS:
        return "hospital"
    if ("waste" in s or "wwtp" in s) and "wastewater" in MENDELEY_SETS:
        return "wastewater"
    raise SystemExit(f"Unknown MENDELEY set '{name}'. Available: {', '.join(MENDELEY_SETS)}")


def dataset_tag():
    ds = str(CFG.dataset).upper()
    return f"MENDELEY-{canon_mendeley(CFG.mendeley_set)}" if ds == "MENDELEY" else ds


def pv_area_m2(kwp):
    """Panel area needed for a rated (STC, 1000 W/m2) capacity at the module efficiency."""
    return kwp / (1.0 * CFG.pv_module_eff)


def pv_sim_efficiencies():
    """Effective efficiency a Simulink PV block (area x irradiance x eff) needs to reproduce
    the sizing model's PV output: module eff x conversion x losses (x mean-life degradation)."""
    y1 = CFG.pv_module_eff * CFG.eta_pv * CFG.pv_losses
    return y1, y1 * CFG.pv_deg_avg


Design = namedtuple("Design", "pv E pinv")
DATA = {}
_MEMO = {}


# =============================================================================
# DISPATCH KERNELS (numba-compiled when numba is available)
# =============================================================================
@njit(cache=True)
def _day_pass(load, pv, L, soc0, soc_min, soc_max, pinv, eta_ch, eta_dis, dt,
              gc_on, gc_cap, g, bat, socs, curt):
    """One 24 h pass. bat > 0 discharge, bat < 0 charge. Returns (soc_end, energy_shortfall_flag)."""
    soc = soc0
    short = False
    for t in range(load.shape[0]):
        net = load[t] - pv[t]
        c = 0.0
        if net < 0.0:                                  # PV surplus -> charge, curtail the rest
            s = -net
            room = (soc_max - soc) / (eta_ch * dt)
            if room < 0.0:
                room = 0.0
            ch = s
            if pinv < ch:
                ch = pinv
            if room < ch:
                ch = room
            soc += ch * eta_ch * dt
            c = s - ch
            g[t] = 0.0
            bat[t] = -ch
        elif net > L:                                  # above threshold -> discharge the excess
            want = net - L
            if pinv < want:
                want = pinv
            avail = (soc - soc_min) * eta_dis / dt
            if avail < 0.0:
                avail = 0.0
            d = want
            if avail < d:
                d = avail
            if d < want - 1e-6:                        # ran out of ENERGY (not power)
                short = True
            soc -= d / eta_dis * dt
            g[t] = net - d
            bat[t] = d
        else:                                          # below threshold
            gt = net
            b = 0.0
            if gc_on and soc < gc_cap:                 # optional grid charging in the headroom
                head = L - net
                room = (gc_cap - soc) / (eta_ch * dt)
                ch = head
                if pinv < ch:
                    ch = pinv
                if room < ch:
                    ch = room
                if ch > 0.0:
                    soc += ch * eta_ch * dt
                    gt += ch
                    b = -ch
            g[t] = gt
            bat[t] = b
        socs[t] = soc
        curt[t] = c
    return soc, short


@njit(cache=True)
def _steady(load, pv, L, soc_min, soc_max, pinv, eta_ch, eta_dis, dt, gc_on, gc_cap,
            k_max, g, bat, socs, curt):
    """Repeat the day until SoC(end) == SoC(start). Returns (start_soc, end_soc, shortfall)."""
    tol = 0.002 * (soc_max - soc_min) + 1e-9
    start = soc_min
    start_k = start
    soc_end = start
    short = False
    for k in range(k_max):
        start_k = start
        soc_end, short = _day_pass(load, pv, L, start_k, soc_min, soc_max, pinv, eta_ch,
                                   eta_dis, dt, gc_on, gc_cap, g, bat, socs, curt)
        if abs(soc_end - start_k) <= tol:
            break
        start = soc_end
    return start_k, soc_end, short


@njit(cache=True)
def _solve_day(load, pv, lam, soc_min, soc_max, pinv, eta_ch, eta_dis, dt, gc_on, gc_cap,
               bisect_it, k_max, g, bat, socs, curt):
    """Find the lowest feasible grid-import threshold L, then return day totals.
    Returns (L, peak_kw, grid_kwh, curtailed_kwh, charge_kwh, periodic_start_soc, energy_cost_kes)."""
    hi = 0.0
    for t in range(load.shape[0]):
        net = load[t] - pv[t]
        if net > hi:
            hi = net
    hi += 1e-3
    lo = 0.0
    s0, se, sh = _steady(load, pv, 0.0, soc_min, soc_max, pinv, eta_ch, eta_dis, dt,
                         gc_on, gc_cap, k_max, g, bat, socs, curt)
    if not sh:
        L = 0.0
    else:
        for i in range(bisect_it):
            mid = 0.5 * (lo + hi)
            s0, se, sh = _steady(load, pv, mid, soc_min, soc_max, pinv, eta_ch, eta_dis, dt,
                                 gc_on, gc_cap, k_max, g, bat, socs, curt)
            if sh:
                lo = mid
            else:
                hi = mid
        L = hi
    s0, se, sh = _steady(load, pv, L, soc_min, soc_max, pinv, eta_ch, eta_dis, dt,
                         gc_on, gc_cap, k_max, g, bat, socs, curt)   # final pass fills buffers
    peak = 0.0
    ge = 0.0
    ce = 0.0
    th = 0.0
    ec = 0.0
    for t in range(load.shape[0]):
        if g[t] > peak:
            peak = g[t]
        ge += g[t] * dt
        ec += g[t] * lam[t] * dt
        ce += curt[t] * dt
        if bat[t] < 0.0:
            th += -bat[t] * dt
    return L, peak, ge, ce, th, s0, ec


@njit(cache=True)
def _solve_open(load, pv, soc0, soc_target, soc_min, soc_max, pinv, eta_ch, eta_dis, dt,
                gc_on, gc_cap, bisect_it, g, bat, socs, curt):
    """Re-plan ONE day from an ACTUAL start SoC (e.g. after a different day type).
    Lowest threshold L such that the battery never runs out of energy AND ends the day at
    >= soc_target (so tomorrow is not starved). Returns (L, peak_kw, end_soc)."""
    hi = 0.0
    for t in range(load.shape[0]):
        net = load[t] - pv[t]
        if net > hi:
            hi = net
    hi += 1e-3
    se_hi, sh_hi = _day_pass(load, pv, hi, soc0, soc_min, soc_max, pinv, eta_ch, eta_dis, dt,
                             gc_on, gc_cap, g, bat, socs, curt)
    tgt = soc_target
    if se_hi - 1e-6 < tgt:                      # target unreachable even with no discharge
        tgt = se_hi - 1e-6
    lo = 0.0
    se, sh = _day_pass(load, pv, 0.0, soc0, soc_min, soc_max, pinv, eta_ch, eta_dis, dt,
                       gc_on, gc_cap, g, bat, socs, curt)
    if (not sh) and se >= tgt:
        L = 0.0
    else:
        for i in range(bisect_it):
            mid = 0.5 * (lo + hi)
            se, sh = _day_pass(load, pv, mid, soc0, soc_min, soc_max, pinv, eta_ch, eta_dis, dt,
                               gc_on, gc_cap, g, bat, socs, curt)
            if sh or se < tgt:
                lo = mid
            else:
                hi = mid
        L = hi
    se, sh = _day_pass(load, pv, L, soc0, soc_min, soc_max, pinv, eta_ch, eta_dis, dt,
                       gc_on, gc_cap, g, bat, socs, curt)
    peak = 0.0
    for t in range(load.shape[0]):
        if g[t] > peak:
            peak = g[t]
    return L, peak, se


@njit(cache=True)
def _eval_days(load2d, lam, pvk2, pv_kwp, soc_min, soc_max, pinv, eta_ch, eta_dis, dt, gc_on,
               bisect_it, k_max, robust, g, bat, socs, curt, pv,
               o_peak, o_grid, o_curt, o_pve, o_ec, o_thru, o_L, o_soc0, o_tpeak):
    """Run EVERY dataset day under EVERY day type (and the day-type transitions) in one compiled call.
    Outputs are (days x day types) arrays; o_tpeak is (days x types x types)."""
    D = load2d.shape[0]
    S = pvk2.shape[0]
    n = load2d.shape[1]
    for d in range(D):
        load = load2d[d]
        for s in range(S):
            surplus = 0.0
            pve = 0.0
            for t in range(n):
                pv[t] = pv_kwp * pvk2[s, t]
                pve += pv[t] * dt
                x = pv[t] - load[t]
                if x > 0.0:
                    surplus += x * dt
            gc_cap = soc_max - eta_ch * surplus
            if gc_cap < soc_min:
                gc_cap = soc_min
            L, peak, ge, ce, th, s0, ec = _solve_day(load, pv, lam, soc_min, soc_max, pinv, eta_ch,
                                                     eta_dis, dt, gc_on, gc_cap, bisect_it, k_max,
                                                     g, bat, socs, curt)
            o_peak[d, s] = peak
            o_grid[d, s] = ge
            o_curt[d, s] = ce
            o_pve[d, s] = pve
            o_ec[d, s] = ec
            o_thru[d, s] = th
            o_L[d, s] = L
            o_soc0[d, s] = s0
        if robust and S > 1:
            for a in range(S):
                for b in range(S):
                    if a != b:
                        surplus = 0.0
                        for t in range(n):
                            pv[t] = pv_kwp * pvk2[b, t]
                            x = pv[t] - load[t]
                            if x > 0.0:
                                surplus += x * dt
                        gc_cap = soc_max - eta_ch * surplus
                        if gc_cap < soc_min:
                            gc_cap = soc_min
                        L, peak, se = _solve_open(load, pv, o_soc0[d, a], o_soc0[d, b], soc_min, soc_max,
                                                  pinv, eta_ch, eta_dis, dt, gc_on, gc_cap, bisect_it,
                                                  g, bat, socs, curt)
                        o_tpeak[d, a, b] = peak


# =============================================================================
# DATA
# =============================================================================
def _script_dir():
    return os.path.dirname(os.path.abspath(__file__))


def find_file(name):
    """Look for a data file as given, next to this script, and in a MENDELEY sub-folder of either."""
    if os.path.isabs(name):
        cands = [name]
    else:
        cands = [name, os.path.join(_script_dir(), name),
                 os.path.join("MENDELEY", name), os.path.join(_script_dir(), "MENDELEY", name)]
    for c in cands:
        if os.path.exists(c):
            return c
    raise FileNotFoundError(f"data file not found: {name}\n  looked in: " + "\n             ".join(cands) +
                            "\n  -> edit the file name in CFG / MENDELEY_SETS or pass --load-file PATH")


def _isnum(s):
    try:
        float(s)
        return True
    except ValueError:
        return False


def read_csv_column(path, column=None, prefer=()):
    """Read ONE numeric column of a CSV (header row optional). `column` = name, 1-based number, or None;
    `prefer` = regex patterns tried against the header names when `column` is None."""
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = [r for r in csv.reader(f) if r and any(c.strip() for c in r)]
    if not rows:
        raise ValueError(f"{path}: file is empty")
    header = None
    if not all(_isnum(c) for c in rows[0] if c.strip()):
        header, rows = [c.strip() for c in rows[0]], rows[1:]
    ncol = len(rows[0])
    idx = None
    if column is not None:
        if str(column).strip().isdigit():
            idx = int(column) - 1
        elif header:
            low = [h.lower() for h in header]
            c = str(column).strip().lower()
            idx = low.index(c) if c in low else next((i for i, h in enumerate(low) if c in h), None)
    elif header:
        for pat in list(prefer):
            idx = next((i for i, h in enumerate(header) if re.search(pat, h, re.I) and not re.search(r"kva|kvar", h, re.I)), None)
            if idx is not None:
                break
    elif ncol == 1:
        idx = 0
    if idx is None or not (0 <= idx < ncol):
        raise ValueError(f"{path}: cannot tell which column is the load (columns: {header if header else ncol}). "
                         f"Use --load-column NAME_OR_NUMBER.")
    vals = np.full(len(rows), np.nan)
    for i, r in enumerate(rows):
        if idx < len(r) and _isnum(r[idx]):
            vals[i] = float(r[idx])
    bad = int(np.isnan(vals).sum())
    if bad == len(vals):
        raise ValueError(f"{path}: column {idx + 1} has no numbers")
    if bad:
        ok = ~np.isnan(vals)
        vals = np.interp(np.arange(len(vals)), np.flatnonzero(ok), vals[ok])
        print(f"  WARNING: {bad} blank/non-numeric load values in {os.path.basename(path)} were linearly interpolated.")
    name = header[idx] if header else f"column {idx + 1}"
    return vals, name


def _blocks(a, k):
    """Average the last axis of `a` in blocks of k samples."""
    if k <= 1:
        return a
    n = (a.shape[-1] // k) * k
    return a[..., :n].reshape(a.shape[:-1] + (n // k, k)).mean(axis=-1)


def _month_index(day_numbers, total_days):
    """Calendar month (0-11) of each dataset day (day 1 = 1 January) for a ~year-long dataset,
    otherwise one billing group (the original 'worst peak x 12 months' assumption)."""
    day_numbers = np.asarray(day_numbers)
    if total_days < 360:
        return np.zeros(len(day_numbers), dtype=np.int64)
    edges = np.cumsum(MONTH_DAYS)
    return np.minimum(np.searchsorted(edges, day_numbers, side="right"), 11).astype(np.int64)


def _tariff_vector(n, dt, m):
    """KES/kWh for each of the n samples of a day, plus a text description."""
    mode = str(CFG.tariff_mode).lower()
    if mode == "auto":
        mode = "flat" if str(CFG.dataset).upper() == "MAT2" else "tou"
    if mode == "flat":
        val = CFG.flat_tariff if CFG.flat_tariff is not None else float(np.mean(m["costData"].ravel()))
        return np.full(n, val + CFG.tariff_adder), f"flat {val + CFG.tariff_adder:.2f} KES/kWh"
    hour = np.arange(n) * dt
    peak = (hour >= CFG.tou_peak_start) & (hour < CFG.tou_peak_end)
    lam = np.where(peak, CFG.tou_peak, CFG.tou_offpeak) + CFG.tariff_adder
    return lam.astype(float), (f"ToU {CFG.tou_peak:.2f} KES/kWh {CFG.tou_peak_start:g}-{CFG.tou_peak_end:g} h, "
                               f"{CFG.tou_offpeak:.2f} off-peak")


def _load_days(m):
    """Returns (days array [D x samples per day at the native step], info dict)."""
    ds = str(CFG.dataset).upper()
    res = DATASETS[ds]["res_min"]
    spd = 1440 // res
    if ds == "MAT2":
        ld = resolve_load()
        if int(CFG.load_select) not in LOAD_CASES:
            print(f"  WARNING: loadSelect={CFG.load_select} is not 1-4 -> fallback {LOAD_FALLBACK[1]:.0f} kW base + profile 2")
        n = CFG.n_samples
        prof_kw = m["loadData"][:n, ld["col"]].astype(float) / 1000.0          # W -> kW
        day = ld["base_kw"] + prof_kw
        if day.min() < 0:
            print(f"  WARNING: total load goes negative (min {day.min():.0f} kW); clipping at 0.")
            day = np.maximum(day, 0.0)
        info = dict(dataset="MAT2", label=ld["label"], base_kw=ld["base_kw"], select=ld["select"],
                    matlab_col=ld["matlab_col"], file=CFG.mat_file, res_min=res)
        return day[None, :], info
    if ds == "THIWASCO":
        path = find_file(CFG.load_file or CFG.thiwasco_file)
        prefer, label = THIWASCO_COLUMN, DATASETS[ds]["label"]
    else:
        key = canon_mendeley(CFG.mendeley_set)
        ms = MENDELEY_SETS[key]
        path = find_file(CFG.load_file or ms["file"])
        prefer, label = ms["column"], f"MENDELEY - {ms['label']}"
    raw, col = read_csv_column(path, CFG.load_column, prefer)
    raw = raw[int(CFG.skip_samples):] * float(CFG.load_scale)
    if raw.min() < 0:
        print(f"  WARNING: load goes negative (min {raw.min():.1f} kW); clipping at 0.")
        raw = np.maximum(raw, 0.0)
    D = len(raw) // spd
    if D < 1:
        raise ValueError(f"{path}: only {len(raw)} rows, need at least {spd} for one {res}-minute day "
                         f"(is this really a {res}-minute file?)")
    if len(raw) % spd:
        print(f"  WARNING: {len(raw)} rows is not a whole number of days ({spd} rows/day at {res} min); "
              f"the last {len(raw) % spd} rows are ignored.")
    info = dict(dataset=ds, label=label, file=path, column=col, res_min=res, rows=len(raw))
    return raw[:D * spd].reshape(D, spd), info


def prepare():
    ds = str(CFG.dataset).upper()
    if ds not in DATASETS:
        raise SystemExit(f"Unknown dataset '{CFG.dataset}'. Choose one of: {', '.join(DATASETS)}")
    CFG.dataset = ds
    res = DATASETS[ds]["res_min"]
    m = scipy.io.loadmat(CFG.mat_file)
    days, info = _load_days(m)
    D_all, spd = days.shape
    k = max(1, int(CFG.stride))
    if spd % k:
        raise SystemExit(f"--stride {k} does not divide the {spd} samples of a {res}-minute day")
    days = _blocks(days, k)
    dt = res * k / 60.0                                  # hours per step
    n = days.shape[1]

    # ---- which days are simulated -----------------------------------------
    mode = str(CFG.day_mode).strip().lower()
    if mode == "all":
        sel = np.arange(0, D_all, max(1, int(CFG.day_step)))
        load2d, day_numbers = days[sel], sel + 1
        month_idx = _month_index(day_numbers - 1, D_all)
        day_label = (f"all {D_all} day" + ("s" if D_all != 1 else "")) + (f" (every {CFG.day_step}th: {len(sel)} simulated)" if len(sel) != D_all else "")
    else:
        if mode == "mean":
            load2d, day_numbers, day_label = days.mean(axis=0, keepdims=True), np.array([0]), f"mean of {D_all} days"
        elif mode == "peak":
            j = int(np.argmax(days.max(axis=1)))
            load2d, day_numbers, day_label = days[j:j + 1], np.array([j + 1]), f"peak day (day {j + 1})"
        elif mode.isdigit() and 1 <= int(mode) <= D_all:
            j = int(mode) - 1
            load2d, day_numbers, day_label = days[j:j + 1], np.array([j + 1]), f"day {j + 1}"
        else:
            raise SystemExit(f"--day-mode must be all, mean, peak or a day number 1..{D_all} (got '{CFG.day_mode}')")
        month_idx = np.zeros(1, dtype=np.int64)
    D = load2d.shape[0]
    load2d = np.ascontiguousarray(load2d, dtype=np.float64)
    day_scale = 365.0 / D

    # ---- irradiance at the dataset step -----------------------------------
    block = res * k
    clear = _blocks(m["clearDay"].ravel()[:1440].astype(float), block)
    cloudy = _blocks(m["cloudyDay"].ravel()[:1440].astype(float), block)
    if len(clear) != n:
        raise SystemExit(f"irradiance has {len(clear)} steps per day but the load has {n}")
    pv_scale = CFG.eta_pv * CFG.pv_losses * CFG.pv_deg_avg / 1000.0     # kW per kWp per W/m2
    lam, tariff_txt = _tariff_vector(n, dt, m)

    scen = []
    for name, irr, w in (("clear", clear, CFG.w_clear), ("cloudy", cloudy, 1.0 - CFG.w_clear)):
        if w <= 1e-9:
            continue
        scen.append(dict(name=name, irr=irr, w=w, pvk=irr * pv_scale,
                         bufs=dict(g=np.zeros(n), bat=np.zeros(n), soc=np.zeros(n), curt=np.zeros(n))))

    base_day_peak = load2d.max(axis=1)
    groups = np.unique(month_idx)
    base_dem_kva_year = 12.0 / len(groups) * sum(base_day_peak[month_idx == g].max() for g in groups) / CFG.power_factor
    pj = int(np.argmax(base_day_peak))
    if CFG.plot_day is not None and D > 1:
        hit = np.flatnonzero(day_numbers == int(CFG.plot_day))
        pj = int(hit[0]) if len(hit) else pj
    annual_load = day_scale * float(load2d.sum() * dt)
    DATA.clear()
    DATA.update(load2d=load2d, dt=dt, lam=lam, tariff_txt=tariff_txt, scen=scen,
                pvk2=np.ascontiguousarray(np.array([s["pvk"] for s in scen]), dtype=np.float64),
                wts=np.array([s["w"] for s in scen], dtype=float),
                load_info=info, day_numbers=day_numbers, month_idx=month_idx, D=D, D_all=D_all,
                day_label=day_label, day_scale=day_scale, plot_idx=pj, plot_load=load2d[pj],
                t_h=np.arange(n) * dt, n=n,
                base_day_peak=base_day_peak, base_peak_kw=float(base_day_peak.max()),
                base_dem_kva_year=float(base_dem_kva_year),
                base_energy_cost=day_scale * float((load2d * lam[None, :]).sum() * dt),
                annual_load_kwh=annual_load, daily_load_kwh=annual_load / 365.0,
                n_groups=len(groups),
                work=dict(g=np.zeros(n), bat=np.zeros(n), soc=np.zeros(n), curt=np.zeros(n), pv=np.zeros(n)))
    _MEMO.clear()


# =============================================================================
# ECONOMICS
# =============================================================================
def pv_factor(rate, years, esc=0.0):
    y = np.arange(1, years + 1)
    return float(np.sum((1.0 + esc) ** (y - 1) / (1.0 + rate) ** y))


def cost_breakdown(design, annual_energy_cost, dem_kva_year):
    """Nominal (undiscounted) and NPV cost items in KES.
    annual_energy_cost : KES per year of grid energy (tariff x kWh, already time-of-use aware)
    dem_kva_year       : sum over the 12 months of the monthly peak kVA (so demand = rate x this)."""
    pv, E, P = design
    r, N, esc = CFG.discount_rate, CFG.years, CFG.tariff_escalation
    capex = dict(capex_pv=CFG.c_pv * pv, capex_bat=CFG.c_bat * E, capex_pcs=CFG.c_pcs * P)
    om_a = CFG.om_pv * pv + CFG.om_bat * E + CFG.om_pcs * P
    rep = CFG.rep_bat * E + CFG.rep_pcs * P
    if CFG.repl_year >= N:
        rep = 0.0
    en_a = annual_energy_cost
    dem_a = dem_kva_year * CFG.demand_charge
    out = {}
    for basis in ("nominal", "npv"):
        if basis == "nominal":
            f_flat, f_esc, f_rep = N, pv_factor(0.0, N, esc), 1.0
        else:
            f_flat, f_esc, f_rep = pv_factor(r, N), pv_factor(r, N, esc), 1.0 / (1.0 + r) ** CFG.repl_year
        d = dict(capex)
        d["om"] = om_a * f_flat
        d["replacement"] = rep * f_rep
        d["energy"] = en_a * f_esc
        d["demand"] = dem_a * f_esc
        d["capex"] = capex["capex_pv"] + capex["capex_bat"] + capex["capex_pcs"]
        d["equipment"] = d["capex"] + d["om"] + d["replacement"]
        d["bill"] = d["energy"] + d["demand"]
        d["total"] = d["equipment"] + d["bill"]
        out[basis] = d
    out["annual"] = dict(om=om_a, energy=en_a, demand=dem_a)
    return out


# =============================================================================
# SIMULATION / EVALUATION
# =============================================================================
def _solve_one(design, sc, load, gc_on):
    """ONE dataset day under ONE day type, results left in sc['bufs'] (used for plots, checks, reporting)."""
    dt, lam = DATA["dt"], DATA["lam"]
    pv = design.pv * sc["pvk"]
    pv_e = float(pv.sum() * dt)
    b = sc["bufs"]
    E_eff = design.E * CFG.bat_fade_avg
    if E_eff <= 1e-9 or design.pinv <= 1e-9:                       # no battery
        net = load - pv
        g = np.maximum(net, 0.0)
        cu = np.maximum(-net, 0.0)
        b["g"][:] = g
        b["bat"][:] = 0.0
        b["soc"][:] = 0.0
        b["curt"][:] = cu
        return dict(L=float(g.max()), peak=float(g.max()), grid_e=float(g.sum() * dt),
                    curt_e=float(cu.sum() * dt), pv_e=pv_e, thru=0.0, soc0=0.0), pv
    soc_min, soc_max = CFG.soc_min * E_eff, CFG.soc_max * E_eff
    surplus = float(np.maximum(pv - load, 0.0).sum() * dt)
    gc_cap = max(soc_min, soc_max - CFG.eta_ch * surplus)          # only grid-charge what PV won't refill
    L, peak, ge, ce, th, s0, ec = _solve_day(load, pv, lam, soc_min, soc_max, float(design.pinv),
                                             CFG.eta_ch, CFG.eta_dis, dt, bool(gc_on), gc_cap,
                                             int(CFG.bisect_it), int(CFG.k_max),
                                             b["g"], b["bat"], b["soc"], b["curt"])
    return dict(L=float(L), peak=float(peak), grid_e=float(ge), curt_e=float(ce), pv_e=pv_e,
                thru=float(th), soc0=float(s0)), pv


def _transition(design, sc, load, gc_on, soc0, soc_target):
    """Day of type `sc` that starts from the SoC left by a DIFFERENT day type; threshold re-planned."""
    dt = DATA["dt"]
    pv = design.pv * sc["pvk"]
    E_eff = design.E * CFG.bat_fade_avg
    soc_min, soc_max = CFG.soc_min * E_eff, CFG.soc_max * E_eff
    surplus = float(np.maximum(pv - load, 0.0).sum() * dt)
    gc_cap = max(soc_min, soc_max - CFG.eta_ch * surplus)
    b = sc["bufs"]
    L, peak, se = _solve_open(load, pv, soc0, soc_target, soc_min, soc_max, float(design.pinv),
                              CFG.eta_ch, CFG.eta_dis, dt, bool(gc_on), gc_cap, int(CFG.bisect_it),
                              b["g"], b["bat"], b["soc"], b["curt"])
    return dict(L=float(L), peak=float(peak), soc_start=float(soc0), soc_end=float(se))


def _raw_eval(design, gc_on):
    """Every day x every day type. Returns a dict of arrays (days x types)."""
    load2d, lam, dt = DATA["load2d"], DATA["lam"], DATA["dt"]
    pvk2 = DATA["pvk2"]
    D, S = load2d.shape[0], pvk2.shape[0]
    R = {k: np.zeros((D, S)) for k in ("peak", "grid", "curt", "pve", "ec", "thru", "L", "soc0")}
    R["tpeak"] = np.zeros((D, S, S))
    E_eff = design.E * CFG.bat_fade_avg
    if E_eff <= 1e-9 or design.pinv <= 1e-9:                       # no battery: pure array maths
        for s in range(S):
            pv = design.pv * pvk2[s]
            net = load2d - pv[None, :]
            g, cu = np.maximum(net, 0.0), np.maximum(-net, 0.0)
            R["peak"][:, s] = g.max(axis=1)
            R["L"][:, s] = R["peak"][:, s]
            R["grid"][:, s] = g.sum(axis=1) * dt
            R["curt"][:, s] = cu.sum(axis=1) * dt
            R["pve"][:, s] = pv.sum() * dt
            R["ec"][:, s] = (g * lam[None, :]).sum(axis=1) * dt
        return R
    w = DATA["work"]
    _eval_days(load2d, lam, pvk2, float(design.pv), CFG.soc_min * E_eff, CFG.soc_max * E_eff,
               float(design.pinv), CFG.eta_ch, CFG.eta_dis, dt, bool(gc_on), int(CFG.bisect_it),
               int(CFG.k_max), bool(CFG.robust), w["g"], w["bat"], w["soc"], w["curt"], w["pv"],
               R["peak"], R["grid"], R["curt"], R["pve"], R["ec"], R["thru"], R["L"], R["soc0"], R["tpeak"])
    return R


def evaluate(design, gc_on, record=False):
    R = _raw_eval(design, gc_on)
    Wt = DATA["wts"]
    wsum = float(Wt.sum())
    names = [s["name"] for s in DATA["scen"]]
    scale = DATA["day_scale"]
    wavg = lambda a: (a * Wt[None, :]).sum(axis=1) / wsum          # per-day weighted value
    annual_grid = scale * float(wavg(R["grid"]).sum())
    annual_ec = scale * float(wavg(R["ec"]).sum())
    pv_tot, curt_tot = float(wavg(R["pve"]).sum()), float(wavg(R["curt"]).sum())
    curt_frac = curt_tot / pv_tot if pv_tot > 1e-9 else 0.0
    # demand charge basis: worst day type / transition of each day, then the worst day of each billing month
    day_peak = np.maximum(R["peak"].max(axis=1), R["tpeak"].max(axis=(1, 2)))
    mi = DATA["month_idx"]
    groups = np.unique(mi)
    month_peak = np.array([day_peak[mi == g].max() for g in groups])
    dem_kva_year = 12.0 / len(groups) * float(month_peak.sum()) / CFG.power_factor
    peak_kw = float(day_peak.max())
    peak_kva = peak_kw / CFG.power_factor
    peak_red = 1.0 - peak_kw / DATA["base_peak_kw"]
    cost = cost_breakdown(design, annual_ec, dem_kva_year)
    viol = max(0.0, curt_frac - CFG.curt_cap) / max(CFG.curt_cap, 0.01)
    if CFG.peak_target > 0:
        viol += max(0.0, CFG.peak_target - peak_red) / CFG.peak_target
    p = DATA["plot_idx"]
    per = {nm: dict(L=float(R["L"][p, i]), peak=float(R["peak"][p, i]), grid_e=float(R["grid"][p, i]),
                    curt_e=float(R["curt"][p, i]), pv_e=float(R["pve"][p, i]),
                    thru=float(R["thru"][p, i]), soc0=float(R["soc0"][p, i])) for i, nm in enumerate(names)}
    m = dict(design=design, gc_on=bool(gc_on), per=per, trans={}, annual_grid_kwh=annual_grid,
             annual_energy_cost=annual_ec, dem_kva_year=dem_kva_year, month_peak_kw=month_peak,
             day_peak_kw=day_peak, curt_frac=curt_frac, self_cons=1.0 - curt_frac,
             peak_kw=peak_kw, peak_kva=peak_kva, peak_red=peak_red, cost=cost,
             viol=viol if viol > 1e-9 else 0.0, obj=cost[CFG.opt_basis]["total"],
             solar_frac=1.0 - annual_grid / DATA["annual_load_kwh"])
    if record:
        load = DATA["plot_load"]
        rec = {}
        for sc in DATA["scen"]:
            _, pv = _solve_one(design, sc, load, gc_on)
            rec[sc["name"]] = dict(pv=pv.copy(), **{k: v.copy() for k, v in sc["bufs"].items()})
        trans = {}
        if CFG.robust and len(DATA["scen"]) > 1 and design.E > 0 and design.pinv > 0:
            for ia, sa in enumerate(DATA["scen"]):
                for ib, sb in enumerate(DATA["scen"]):
                    if ia != ib:
                        trans[f"{sa['name']}->{sb['name']}"] = _transition(
                            design, sb, load, gc_on, per[sa["name"]]["soc0"], per[sb["name"]]["soc0"])
        m["rec"], m["trans"] = rec, trans
    return m


def evaluate_design(design, record=False):
    mode = CFG.grid_charge
    if design.E <= 0 or mode == "off":
        return evaluate(design, False, record)
    if mode == "on":
        return evaluate(design, True, record)
    a, b = evaluate(design, False, record), evaluate(design, True, record)   # auto
    return a if (a["viol"], a["obj"]) <= (b["viol"], b["obj"]) else b


def decode(x):
    pv = float(x[0]) * CFG.pv_max
    E = float(x[1]) * CFG.bat_max
    c = CFG.c_min + float(x[2]) * (CFG.c_max - CFG.c_min)
    if pv < 1.0:
        pv = 0.0
    if E < 1.0:
        E = 0.0
    return Design(pv, E, c * E)


def fit(x):
    key = tuple(np.round(x, 6))
    r = _MEMO.get(key)
    if r is None:
        m = evaluate_design(decode(x))
        r = (m["viol"], m["obj"])
        _MEMO[key] = r
    return r


def better(a, b):
    if a[0] < b[0] - 1e-9:
        return True
    return abs(a[0] - b[0]) <= 1e-9 and a[1] < b[1]


# =============================================================================
# PSO
# =============================================================================
def lhs(n, dim, rng):
    cut = (np.arange(n)[:, None] + rng.random((n, dim))) / n
    for d in range(dim):
        cut[:, d] = cut[rng.permutation(n), d]
    return cut


def pso_run(seed, tag="", verbose=True):
    rng = np.random.default_rng(seed)
    n, dim, vmax = CFG.particles, 3, CFG.vmax
    pos = lhs(n, dim, rng)
    vel = rng.uniform(-1, 1, (n, dim)) * vmax * 0.5
    pkeys = [fit(p) for p in pos]
    pbest = pos.copy()
    gi = min(range(n), key=lambda i: pkeys[i])
    gpos, gkey = pbest[gi].copy(), pkeys[gi]
    hist = [gkey[1] if gkey[0] == 0 else np.nan]
    stall = 0
    for it in range(CFG.iters):
        w = CFG.w_start + (CFG.w_end - CFG.w_start) * it / max(1, CFG.iters - 1)
        r1, r2 = rng.random((n, dim)), rng.random((n, dim))
        vel = w * vel + CFG.c1 * r1 * (pbest - pos) + CFG.c2 * r2 * (gpos - pos)
        vel = np.clip(vel, -vmax, vmax)
        pos = pos + vel
        out = (pos < 0.0) | (pos > 1.0)
        pos = np.clip(pos, 0.0, 1.0)
        vel[out] = 0.0                                             # reset velocity at the wall
        significant = False
        for i in range(n):
            k = fit(pos[i])
            if better(k, pkeys[i]):
                pbest[i], pkeys[i] = pos[i].copy(), k
            if better(k, gkey):
                significant |= (k[0] < gkey[0] - 1e-9) or (k[1] < gkey[1] * (1 - 1e-7))
                gpos, gkey = pos[i].copy(), k
        stall = 0 if significant else stall + 1
        hist.append(gkey[1] if gkey[0] == 0 else np.nan)
        if stall and stall % CFG.stall_restart == 0:               # re-seed the worst half
            for i in sorted(range(n), key=lambda j: pkeys[j], reverse=True)[: n // 2]:
                pos[i] = rng.random(dim)
                vel[i] = rng.uniform(-1, 1, dim) * vmax * 0.5
                pbest[i], pkeys[i] = pos[i].copy(), fit(pos[i])
        if verbose and ((it + 1) % 20 == 0 or it == 0):
            d = decode(gpos)
            print(f"   {tag} it {it + 1:3d}/{CFG.iters}  viol {gkey[0]:.3f}  obj {gkey[1] / 1e6:9.1f} M  "
                  f"PV {d.pv:6.0f}  E {d.E:6.0f}  PCS {d.pinv:5.0f}")
        if stall >= CFG.stall_stop:
            if verbose:
                print(f"   {tag} converged (no improvement for {CFG.stall_stop} iterations)")
            break
    return gpos, gkey, hist


def polish(x, key, max_evals=150):
    """Deterministic pattern search around the PSO result + try dropping the battery."""
    x = x.copy()
    step, evals, dim = 0.05, 0, len(x)
    while step > 1e-3 and evals < max_evals:
        improved = False
        for d in range(dim):
            for sgn in (1.0, -1.0):
                y = x.copy()
                y[d] = np.clip(y[d] + sgn * step, 0.0, 1.0)
                ky = fit(y)
                evals += 1
                if better(ky, key):
                    x, key, improved = y, ky, True
        if not improved:
            step *= 0.5
    y = x.copy()
    y[1] = 0.0
    ky = fit(y)
    if better(ky, key):
        x, key = y, ky
    return x, key


def optimize_case(label, n_runs, verbose=True):
    _MEMO.clear()
    results = []
    for r in range(n_runs):
        t0 = time.time()
        if verbose:
            print(f" [{label}] run {r + 1}/{n_runs} (seed {CFG.seed + r})")
        x, key, hist = pso_run(CFG.seed + r, tag=f"r{r + 1}", verbose=verbose)
        x, key = polish(x, key)
        results.append(dict(x=x, key=key, hist=hist, seed=CFG.seed + r))
        if verbose:
            d = decode(x)
            print(f"   -> run {r + 1}: viol {key[0]:.3f}  obj {key[1] / 1e6:.1f} M  PV {d.pv:.0f}  "
                  f"E {d.E:.0f}  PCS {d.pinv:.0f}   ({time.time() - t0:.0f}s)")
    best = results[0]
    for res in results[1:]:
        if better(res["key"], best["key"]):
            best = res
    return best, results


def grid_check(best_key):
    """Coarse exhaustive scan as an independent check on the PSO."""
    bk, bx = None, None
    for pv in np.linspace(0, CFG.pv_max, 11):
        for E in np.linspace(0, CFG.bat_max, 9):
            for c in (0.1, 0.25, 0.5):
                x = np.array([pv / CFG.pv_max, E / CFG.bat_max, (c - CFG.c_min) / (CFG.c_max - CFG.c_min)])
                k = fit(x)
                if bk is None or better(k, bk):
                    bk, bx = k, x
    d = decode(bx)
    print(f"  Coarse grid best : viol {bk[0]:.3f}  obj {bk[1] / 1e6:.1f} M  PV {d.pv:.0f}  E {d.E:.0f}  PCS {d.pinv:.0f}")
    print(f"  PSO best         : viol {best_key[0]:.3f}  obj {best_key[1] / 1e6:.1f} M")
    if better(bk, best_key) and (bk[0] < best_key[0] or bk[1] < best_key[1] * 0.995):
        print("  WARNING: the coarse grid beat the PSO by >0.5% - increase --runs/--iters.")
    else:
        print("  OK: PSO is at least as good as the coarse grid.")


# =============================================================================
# CHECKS, REPORTING, PLOTS
# =============================================================================
def verify(m):
    """Energy balance / no export / SoC window / PCS limit on EVERY simulated day and day type."""
    ok = True
    d = m["design"]
    E_eff = d.E * CFG.bat_fade_avg
    bad = {}
    for di in range(DATA["D"]):
        load = DATA["load2d"][di]
        for sc in DATA["scen"]:
            _, pv = _solve_one(d, sc, load, m["gc_on"])
            b = sc["bufs"]
            resid = load - (pv - b["curt"]) - b["bat"] - b["g"]
            checks = {
                "energy balance": np.abs(resid).max() < 1e-6,
                "no export (grid >= 0)": b["g"].min() > -1e-9,
                "SoC within window": (b["soc"].min() >= CFG.soc_min * E_eff - 1e-6) and
                                     (b["soc"].max() <= CFG.soc_max * E_eff + 1e-6),
                "battery power <= PCS": np.abs(b["bat"]).max() <= d.pinv + 1e-6,
            }
            for k, v in checks.items():
                if not v:
                    ok = False
                    bad.setdefault(k, []).append(f"day {DATA['day_numbers'][di]} ({sc['name']})")
    for k, lst in bad.items():
        print(f"  CHECK FAILED [{k}] e.g. {', '.join(lst[:3])}" + (f" ... ({len(lst)} cases)" if len(lst) > 3 else ""))
    print(f"  Dispatch checks over {DATA['D']} day(s) x {len(DATA['scen'])} day type(s) "
          f"(energy balance, no export, SoC window, PCS limit): " + ("all passed" if ok else "FAILED"))
    return ok


def chain_check(m, seq=("clear", "cloudy", "cloudy", "clear")):
    """Carry SoC across consecutive day types using each day type's own threshold L (plotted day)."""
    d = m["design"]
    if d.E <= 0 or len(DATA["scen"]) < 2:
        return
    load, dt = DATA["plot_load"], DATA["dt"]
    sc_by = {s["name"]: s for s in DATA["scen"]}
    E_eff = d.E * CFG.bat_fade_avg
    smin, smax = CFG.soc_min * E_eff, CFG.soc_max * E_eff
    soc = m["per"][seq[0]]["soc0"]
    print(f"  Stress test WITHOUT re-planning (plotted day, SoC carried over, threshold frozen per day type = a naive EMS):")
    worst = 0.0
    for i, name in enumerate(seq):
        s, r = sc_by[name], m["per"][name]
        pv = d.pv * s["pvk"]
        surplus = float(np.maximum(pv - load, 0).sum() * dt)
        gc_cap = max(smin, smax - CFG.eta_ch * surplus)
        b = s["bufs"]
        soc_end, short = _day_pass(load, pv, r["L"], soc, smin, smax, float(d.pinv),
                                   CFG.eta_ch, CFG.eta_dis, dt, bool(m["gc_on"]), gc_cap,
                                   b["g"], b["bat"], b["soc"], b["curt"])
        pk = float(b["g"].max())
        worst = max(worst, pk)
        print(f"    day {i + 1} ({name:6s}): start SoC {100 * soc / E_eff:5.1f}%  peak {pk:6.1f} kW  "
              f"curtailed {b['curt'].sum() * dt:7.1f} kWh  energy shortfall: {'YES' if short else 'no'}")
        soc = soc_end
    day_pk = float(DATA["plot_load"].max())
    ref = max(float(max(r["peak"] for r in m["per"].values())), 1e-9)
    if worst > ref * 1.02 and CFG.robust:
        print(f"    NOTE: a frozen-threshold EMS would hit {worst:.0f} kW vs the re-planned plotted-day peak {ref:.0f} kW.")
    elif worst > ref * 1.02:
        print(f"    NOTE: chained peak {worst:.0f} kW exceeds the steady-state plotted-day peak "
              f"{ref:.0f} kW by {100 * (worst / ref - 1):.1f}% - consider a safety margin.")
    else:
        print("    Chained peak stays within 2% of the plotted-day peak.")
    print("    (The billed peak already uses re-planned transition days; a naive EMS should re-plan daily.)")


def _M(x):
    return f"{x / 1e6:10.2f}"


def report(m):
    d, c = m["design"], m["cost"]
    base = cost_breakdown(Design(0, 0, 0), DATA["base_energy_cost"], DATA["base_dem_kva_year"])
    area = pv_area_m2(d.pv)
    eff_y1, eff_mean = pv_sim_efficiencies()
    ld = DATA["load_info"]
    print("\n" + "=" * 74)
    print("DESIGN RESULT")
    print("=" * 74)
    if ld["dataset"] == "MAT2":
        print(f"  Dataset / load case : MAT2, loadSelect {ld['select']} = {ld['label']} "
              f"({ld['base_kw']:.0f} kW base + loadData column {ld['matlab_col']})")
    else:
        print(f"  Dataset / load case : {ld['label']}  [{os.path.basename(ld['file'])}, column '{ld['column']}']")
    print(f"  Time resolution     : {60 * DATA['dt']:.0f} min | days simulated: {DATA['day_label']}")
    print(f"  PV array            : {d.pv:9.1f} kWp")
    print(f"  PV panel area       : {area:9.0f} m2    = {d.pv:.1f} kWp / (1 kW/m2 x {100 * CFG.pv_module_eff:.0f}% module efficiency)"
          f"  [{pv_area_m2(1.0):.2f} m2/kWp]")
    print(f"  Battery energy      : {d.E:9.1f} kWh   (usable window {100 * CFG.soc_min:.0f}-{100 * CFG.soc_max:.0f}% x "
          f"{CFG.bat_fade_avg:.2f} mean-life factor)")
    print(f"  Battery PCS         : {d.pinv:9.1f} kW    (C-rate {d.pinv / d.E if d.E else 0:.2f})")
    print(f"  Grid charging used  : {'yes' if m['gc_on'] else 'no'}   (mode: {CFG.grid_charge})")
    print("-" * 74)
    print("  SIMULINK PV BLOCK INPUTS")
    print(f"    Panel area        : {area:,.1f} m2 at {100 * CFG.pv_module_eff:.0f}% efficiency -> nameplate {d.pv:.1f} kW at 1000 W/m2")
    print(f"    Match the sizing  : the model also applies conversion {CFG.eta_pv:.2f} x losses {CFG.pv_losses:.2f} x mean-life degradation {CFG.pv_deg_avg:.2f};")
    print(f"                        for the same PV output use effective efficiency {100 * eff_mean:.2f}% (mean life) / {100 * eff_y1:.2f}% (year 1)")
    print("-" * 74)
    print(f"  Day-type weights    : " + ", ".join(f"{s['name']} {100 * s['w']:.0f}%" for s in DATA["scen"]))
    pn = DATA["day_numbers"][DATA["plot_idx"]]
    print(f"  Detail below is for the PLOTTED day ({'dataset day ' + str(pn) if DATA['D'] > 1 else DATA['day_label']}):")
    print(f"  {'':8s}{'peak kW':>9s}{'peak kVA':>10s}{'reduct.':>9s}{'grid kWh':>10s}{'curtail kWh':>13s}{'(% PV)':>8s}"
          f"{'EFC':>6s}{'L kW':>8s}")
    usable = max(d.E * CFG.bat_fade_avg * (CFG.soc_max - CFG.soc_min), 1e-9)
    pbase = float(DATA["plot_load"].max())
    for n, r in m["per"].items():
        print(f"  {n:8s}{r['peak']:9.1f}{r['peak'] / CFG.power_factor:10.1f}"
              f"{100 * (1 - r['peak'] / pbase):8.1f}%{r['grid_e']:10.0f}{r['curt_e']:13.1f}"
              f"{100 * r['curt_e'] / max(r['pv_e'], 1e-9):7.1f}%{r['thru'] / usable if d.E else 0:6.2f}{r['L']:8.1f}")
    for k, t in m["trans"].items():
        print(f"  {k:14s} transition day: peak {t['peak']:6.1f} kW (start SoC {100 * t['soc_start'] / max(d.E * CFG.bat_fade_avg, 1e-9):4.1f}%, "
              f"threshold re-planned to {t['L']:.1f} kW)")
    print(f"  {'no system':8s}{pbase:9.1f}{pbase / CFG.power_factor:10.1f}"
          f"{'':9s}{float(DATA['plot_load'].sum() * DATA['dt']):10.0f}")
    if DATA["D"] > 1:
        mp = m["month_peak_kw"]
        print("-" * 74)
        print(f"  DEMAND-CHARGE BASIS ({'12 calendar months' if DATA['n_groups'] > 1 else 'one billing period x 12'})")
        print(f"    peak kW per billing period (with system): " + ", ".join(f"{v:.0f}" for v in mp))
        print(f"    sum of the 12 monthly peaks: {m['dem_kva_year']:.0f} kVA   (no system: {DATA['base_dem_kva_year']:.0f} kVA)")
    print("-" * 74)
    print("  SUCCESS METRICS")
    print(f"  Peak shaving        : {m['peak_kw']:.1f} kW ({m['peak_kva']:.1f} kVA billed) vs {DATA['base_peak_kw']:.1f} kW "
          f"-> {100 * m['peak_red']:.1f}% reduction (worst day)"
          + (f"   [target {100 * CFG.peak_target:.0f}%: {'MET' if m['peak_red'] >= CFG.peak_target - 1e-9 else 'NOT MET'}]"
             if CFG.peak_target > 0 else ""))
    print(f"  PV self-consumption : {100 * m['self_cons']:.1f}%  (curtailed {100 * m['curt_frac']:.1f}% of PV;"
          f" cap {100 * CFG.curt_cap:.0f}%: {'MET' if m['curt_frac'] <= CFG.curt_cap + 1e-9 else 'NOT MET'})")
    print(f"  Solar+battery share : {100 * m['solar_frac']:.1f}% of load energy not bought from the grid")
    print(f"  Annual grid energy  : {m['annual_grid_kwh'] / 1e6:.3f} GWh (no system: {DATA['annual_load_kwh'] / 1e6:.3f} GWh)")
    print(f"  Tariff used         : {DATA['tariff_txt']}; demand {CFG.demand_charge:.0f} KES/kVA/month (PF {CFG.power_factor})")
    print("-" * 74)
    print(f"  COSTS, KES million over {CFG.years} years            nominal        NPV @{100 * CFG.discount_rate:.0f}%")
    rows = [("PV array capex", "capex_pv"), ("Battery capex", "capex_bat"), ("PCS capex", "capex_pcs"),
            ("Total capex", "capex"), ("O&M", "om"), (f"Replacement (year {CFG.repl_year})", "replacement"),
            ("SYSTEM equipment total", "equipment"), ("Grid energy bill", "energy"), ("Demand charge", "demand"),
            ("UTILITY bill total", "bill"), ("TOTAL cost (system + bill)", "total")]
    for lab, k in rows:
        print(f"  {lab:34s}{_M(c['nominal'][k])}{_M(c['npv'][k])}")
    print(f"  {'Grid-only baseline (no system)':34s}{_M(base['nominal']['total'])}{_M(base['npv']['total'])}")
    print(f"  {'SAVINGS vs grid-only':34s}{_M(base['nominal']['total'] - c['nominal']['total'])}"
          f"{_M(base['npv']['total'] - c['npv']['total'])}")
    ann_sys = c["annual"]["om"] + c["annual"]["energy"] + c["annual"]["demand"]
    ann_base = base["annual"]["energy"] + base["annual"]["demand"]
    pay = c["nominal"]["capex"] / (ann_base - ann_sys) if ann_base - ann_sys > 1e-6 else float("inf")
    print(f"  Simple payback (year-1 flows)     : {pay:.1f} years")
    print("=" * 74)


def _fallback_paths(path):
    base, ext = os.path.splitext(path)
    stamp = time.strftime("%H%M%S")
    return [path, f"{base}_{stamp}{ext}",
            os.path.join(tempfile.gettempdir(), os.path.basename(base) + f"_{stamp}{ext}")]


def safe_savefig(fig, path):
    """Save a figure without ever crashing the run. On Windows the target can be locked (image viewer
    open, OneDrive placeholder, antivirus) -> try a time-stamped name, then the temp folder."""
    for c in _fallback_paths(os.path.abspath(path)):
        try:
            fig.savefig(c, dpi=130)
            return c
        except OSError as e:
            print(f"  WARNING: could not write {c}: {e}")
    return None


def safe_write_json(obj, path):
    for c in _fallback_paths(os.path.abspath(path)):
        try:
            with open(c, "w") as f:
                json.dump(obj, f, indent=2)
            return c
        except OSError as e:
            print(f"  WARNING: could not write {c}: {e}")
    return None


def plot_results(m, path):
    t = DATA["t_h"]
    load = DATA["plot_load"]
    names = list(m["rec"].keys())
    fig, ax = plt.subplots(3, len(names), figsize=(7 * len(names), 10), squeeze=False, sharex=True)
    d = m["design"]
    E_eff = max(d.E * CFG.bat_fade_avg, 1e-9)
    pn = DATA["day_numbers"][DATA["plot_idx"]]
    dl = f"dataset day {pn}" if DATA["D"] > 1 else DATA["day_label"]
    for j, n in enumerate(names):
        r, p = m["rec"][n], m["per"][n]
        a = ax[0, j]
        a.plot(t, load, "k", label="Load")
        a.plot(t, r["pv"], color="orange", label="PV available (AC)")
        a.plot(t, r["g"], "b--", label="Grid import")
        if d.E > 0:
            a.axhline(p["L"], color="r", ls=":", label=f"Threshold L = {p['L']:.0f} kW")
        a.axhline(float(load.max()), color="gray", ls="-.", lw=0.8, label="No-system peak")
        a.set_title(f"{n} PV day, {dl} - power"); a.set_ylabel("kW"); a.legend(fontsize=8, loc="upper left")
        a = ax[1, j]
        a.plot(t, r["bat"], "purple", label="Battery (+dis / -ch)")
        a.fill_between(t, 0, -r["curt"], color="red", alpha=0.35, label="Curtailed PV")
        a.axhline(0, color="k", lw=0.5)
        a.set_ylabel("kW"); a.set_title(f"{n} PV day - battery & curtailment"); a.legend(fontsize=8)
        a = ax[2, j]
        a.plot(t, 100 * r["soc"] / E_eff, "g")
        a.set_ylabel("SoC (% of mean-life capacity)"); a.set_xlabel("Hour"); a.set_title(f"{n} PV day - state of charge")
        a.set_ylim(0, 100)
    fig.suptitle(f"{dataset_tag()}  PV {d.pv:.0f} kWp | battery {d.E:.0f} kWh / {d.pinv:.0f} kW", fontsize=11)
    fig.tight_layout()
    out = safe_savefig(fig, path)
    plt.close(fig)
    return out


def plot_daily_peaks(m, path):
    """Peak of every simulated day: no system vs with the design (only for multi-day datasets)."""
    x = DATA["day_numbers"]
    fig, a = plt.subplots(figsize=(10, 4.5))
    a.plot(x, DATA["base_day_peak"], color="gray", label="No system")
    a.plot(x, m["day_peak_kw"], color="b", label="With PV + battery (worst day type)")
    a.set_xlabel("Dataset day"); a.set_ylabel("Daily peak grid import (kW)")
    a.set_title(f"{dataset_tag()} - daily peaks"); a.grid(alpha=0.3); a.legend()
    fig.tight_layout()
    out = safe_savefig(fig, path)
    plt.close(fig)
    return out


def plot_convergence(results, path):
    fig, a = plt.subplots(figsize=(8, 4.5))
    for r in results:
        a.plot(np.array(r["hist"]) / 1e6, label=f"seed {r['seed']}")
    a.set_xlabel("Iteration"); a.set_ylabel("Best feasible objective (KES M)")
    a.set_title("PSO convergence (gaps = no feasible design found yet)"); a.legend(fontsize=7)
    fig.tight_layout()
    out = safe_savefig(fig, path)
    plt.close(fig)
    return out


def to_jsonable(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, dict):
        return {k: to_jsonable(v) for k, v in o.items() if k != "rec"}
    if isinstance(o, (list, tuple)) and not hasattr(o, "_fields"):
        return [to_jsonable(v) for v in o]
    if hasattr(o, "_asdict"):
        return to_jsonable(o._asdict())
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    return o


# =============================================================================
# SWEEPS
# =============================================================================
def run_sweeps(args, base_m):
    cases = []
    for v in args.sweep_curt:
        cases.append((f"curt cap {100 * v:.0f}%", dict(curt_cap=v)))
    for v in args.sweep_peak:
        cases.append((f"peak target {100 * v:.0f}%", dict(peak_target=v)))
    for v in args.sweep_weight:
        cases.append((f"clear weight {100 * v:.0f}%", dict(w_clear=v)))
    if not cases:
        return
    saved = {k: getattr(CFG, k) for k in ("curt_cap", "peak_target", "w_clear")}
    rows = []
    for label, upd in cases:
        for k, v in saved.items():              # always restart from the base case (one-at-a-time)
            setattr(CFG, k, v)
        for k, v in upd.items():
            setattr(CFG, k, v)
        prepare()
        best, _ = optimize_case(label, args.sweep_runs, verbose=False)
        m = evaluate_design(decode(best["x"]))
        rows.append((label, m))
        print(f"  swept: {label}")
    for k, v in saved.items():
        setattr(CFG, k, v)
    prepare()
    print("\n" + "=" * 120)
    print("SWEEP (one-at-a-time around the base case; each row is a separate PSO optimisation)")
    print("=" * 120)
    print(f"{'case':20s}{'feasible':>9s}{'PV kWp':>9s}{'PV m2':>8s}{'E kWh':>9s}{'PCS kW':>8s}{'curt %':>8s}{'peak red %':>11s}"
          f"{'peak kVA':>10s}{'NPV tot M':>11s}{'nom tot M':>11s}{'bill M(nom)':>12s}")
    for label, m in rows:
        d = m["design"]
        print(f"{label:20s}{'yes' if m['viol'] == 0 else 'NO':>9s}{d.pv:9.0f}{pv_area_m2(d.pv):8.0f}{d.E:9.0f}{d.pinv:8.0f}"
              f"{100 * m['curt_frac']:8.1f}{100 * m['peak_red']:11.1f}{m['peak_kva']:10.0f}"
              f"{m['cost']['npv']['total'] / 1e6:11.1f}{m['cost']['nominal']['total'] / 1e6:11.1f}"
              f"{m['cost']['nominal']['bill'] / 1e6:12.1f}")


# =============================================================================
# MAIN
# =============================================================================
def parse_args():
    p = argparse.ArgumentParser(description="Scenario-based PSO sizing of PV + BESS (sizing_pso3) - MAT2 / THIWASCO / MENDELEY")
    p.add_argument("--dataset", default=None, help="MAT2 | THIWASCO | MENDELEY (one per run)")
    p.add_argument("--mendeley-set", default=None, help="MENDELEY only: " + " | ".join(MENDELEY_SETS))
    p.add_argument("--load-file", default=None, help="THIWASCO / MENDELEY: CSV file (overrides the default file name)")
    p.add_argument("--load-column", default=None, help="CSV load column: name or 1-based number")
    p.add_argument("--load-scale", type=float, default=None, help="multiply CSV values to get kW (e.g. 0.001 for W)")
    p.add_argument("--skip-samples", type=int, default=None, help="CSV rows to skip so that the data starts at 00:00")
    p.add_argument("--day-mode", default=None, help="all | mean | peak | N : simulate all days, or ONE representative day")
    p.add_argument("--day-step", type=int, default=None, help="with --day-mode all: simulate every k-th day only")
    p.add_argument("--plot-day", type=int, default=None, help="dataset day (1-based) shown in the plots")
    p.add_argument("--tariff", choices=["auto", "flat", "tou"], default=None)
    p.add_argument("--flat-tariff", type=float, default=None, help="KES/kWh for the flat tariff")
    p.add_argument("--tou-peak", type=float, default=None)
    p.add_argument("--tou-offpeak", type=float, default=None)
    p.add_argument("--mat", default=None, help="path to pvLoadCostData.mat")
    p.add_argument("--outdir", default=".")
    p.add_argument("--load-select", type=int, default=None,
                   help="MAT2 only: 1 Residential(250 kW) | 2 Office(350) | 3 Light industrial(500) | 4 Heavy industrial(630)")
    p.add_argument("--quick", action="store_true",
                   help="coarser data (5-min for 1-min datasets; every 7th day for a year), 2 runs x 16 particles x 40 iters")
    p.add_argument("--stride", type=int, default=None, help="average data into N native steps (exploration only)")
    p.add_argument("--runs", type=int, default=None)
    p.add_argument("--particles", type=int, default=None)
    p.add_argument("--iters", type=int, default=None)
    p.add_argument("--seed", type=int, default=None)
    p.add_argument("--clear-weight", type=float, default=None, help="share of clear days (0-1)")
    p.add_argument("--curt-cap", type=float, default=None, help="max curtailed share of PV (0-1)")
    p.add_argument("--peak-target", type=float, default=None, help="min peak reduction vs no system (0-1)")
    p.add_argument("--grid-charge", choices=["off", "on", "auto"], default=None)
    p.add_argument("--demand-charge", type=float, default=None, help="KES per kVA per month")
    p.add_argument("--pf", type=float, default=None, help="power factor for kVA billing")
    p.add_argument("--discount", type=float, default=None)
    p.add_argument("--basis", choices=["npv", "nominal"], default=None)
    p.add_argument("--pv-max", type=float, default=None)
    p.add_argument("--bat-max", type=float, default=None)
    p.add_argument("--sweep-curt", type=lambda s: [float(v) for v in s.split(",")], default=[])
    p.add_argument("--sweep-peak", type=lambda s: [float(v) for v in s.split(",")], default=[])
    p.add_argument("--sweep-weight", type=lambda s: [float(v) for v in s.split(",")], default=[])
    p.add_argument("--sweep-runs", type=int, default=3)
    p.add_argument("--no-robust", action="store_true", help="ignore day-type transitions (optimistic)")
    p.add_argument("--no-grid-check", action="store_true")
    p.add_argument("--no-plots", action="store_true")
    return p.parse_args()


def apply_args(a):
    if a.no_robust:
        CFG.robust = False
    if a.dataset is not None:
        CFG.dataset = a.dataset
    CFG.dataset = str(CFG.dataset).upper()
    if CFG.dataset not in DATASETS:
        raise SystemExit(f"Unknown dataset '{CFG.dataset}'. Choose one of: {', '.join(DATASETS)}")
    if a.mendeley_set is not None:
        CFG.mendeley_set = a.mendeley_set
    if CFG.dataset == "MENDELEY":
        CFG.mendeley_set = canon_mendeley(CFG.mendeley_set)
    if a.quick:
        CFG.runs, CFG.particles, CFG.iters = 2, 16, 40
        if DATASETS[CFG.dataset]["res_min"] == 1:
            CFG.stride = 5                                  # 5-minute steps
        elif a.day_step is None:
            CFG.day_step = 7                                # a year at 30 min: simulate every 7th day
    for src, dst in (("mat", "mat_file"), ("load_select", "load_select"), ("stride", "stride"), ("runs", "runs"),
                     ("particles", "particles"), ("iters", "iters"), ("seed", "seed"), ("clear_weight", "w_clear"),
                     ("curt_cap", "curt_cap"), ("peak_target", "peak_target"), ("grid_charge", "grid_charge"),
                     ("demand_charge", "demand_charge"), ("pf", "power_factor"), ("discount", "discount_rate"),
                     ("basis", "opt_basis"), ("pv_max", "pv_max"), ("bat_max", "bat_max"),
                     ("load_file", "load_file"), ("load_column", "load_column"), ("load_scale", "load_scale"),
                     ("skip_samples", "skip_samples"), ("day_mode", "day_mode"), ("day_step", "day_step"),
                     ("plot_day", "plot_day"), ("tariff", "tariff_mode"), ("flat_tariff", "flat_tariff"),
                     ("tou_peak", "tou_peak"), ("tou_offpeak", "tou_offpeak")):
        v = getattr(a, src)
        if v is not None:
            setattr(CFG, dst, v)
    if not os.path.isabs(CFG.mat_file) and not os.path.exists(CFG.mat_file):
        alt = os.path.join(_script_dir(), CFG.mat_file)
        if os.path.exists(alt):
            CFG.mat_file = alt


def main():
    args = parse_args()
    apply_args(args)
    os.makedirs(args.outdir, exist_ok=True)
    prepare()
    ld = DATA["load_info"]
    print("=" * 74)
    print("sizing_pso3 - scenario-based PV + BESS sizing")
    print("=" * 74)
    print(f"  Dataset   : {dataset_tag()}   (resolution {60 * DATA['dt']:.0f} min)")
    print(f"  Irradiance: {CFG.mat_file}")
    if ld["dataset"] == "MAT2":
        print(f"  Load      : loadSelect {ld['select']} = {ld['label']}: {ld['base_kw']:.0f} kW base + load profile "
              f"{ld['matlab_col']} (MATLAB column {ld['matlab_col']})")
    else:
        print(f"  Load      : {ld['label']} - file {ld['file']} (column '{ld['column']}', {ld['rows']} rows)")
    print(f"  Days      : {DATA['day_label']}; load {DATA['load2d'].min():.0f}-{DATA['load2d'].max():.0f} kW, "
          f"{DATA['daily_load_kwh']:.0f} kWh/day average")
    print(f"  Samples   : {DATA['n']} per day x {60 * DATA['dt']:.0f} min"
          + ("  (COARSE - exploration only)" if CFG.stride > 1 or CFG.day_step > 1 else ""))
    print(f"  Tariff    : {DATA['tariff_txt']} | demand {CFG.demand_charge:.0f} KES/kVA/month, PF {CFG.power_factor}"
          + (f" | billed on {DATA['n_groups']} calendar-month peaks" if DATA["n_groups"] > 1 else ""))
    print(f"  Day types : clear {100 * CFG.w_clear:.0f}% / cloudy {100 * (1 - CFG.w_clear):.0f}%")
    print(f"  Targets   : curtailment <= {100 * CFG.curt_cap:.0f}% of PV"
          + (f", peak reduction >= {100 * CFG.peak_target:.0f}%" if CFG.peak_target > 0 else "")
          + f" | objective: {CFG.opt_basis.upper()} total cost | grid charging: {CFG.grid_charge}")
    if not HAVE_NUMBA:
        print("  WARNING   : numba not found -> pure-Python speed (very slow). Run `pip install numba`, or use --quick.")

    t0 = time.time()
    fit(np.array([0.5, 0.5, 0.5]))                                  # compile / warm up
    t1 = time.time()
    _MEMO.clear()
    for x in ([0.3, 0.2, 0.4], [0.6, 0.6, 0.2]):
        fit(np.array(x))
    t_eval = (time.time() - t1) / 2.0
    n_eval = CFG.runs * CFG.particles * (CFG.iters + 1)
    print(f"  Warm-up {t1 - t0:.1f}s | ~{1000 * t_eval:.1f} ms per design | up to {n_eval} evaluations "
          f"(~{n_eval * t_eval / 60:.1f} min worst case)\n")

    best, results = optimize_case("base", CFG.runs, verbose=True)
    objs = [r["key"][1] / 1e6 for r in results if r["key"][0] == 0]
    if objs:
        print(f"\n  Restart spread (feasible runs): best {min(objs):.1f} M, worst {max(objs):.1f} M, "
              f"spread {100 * (max(objs) - min(objs)) / min(objs):.2f}%")
    else:
        print("\n  WARNING: no run found a design meeting the constraints - relax --curt-cap / --peak-target "
              "or widen --pv-max/--bat-max.")
    if not args.no_grid_check:
        print("\nCross-check against a coarse grid search:")
        grid_check(best["key"])

    design = decode(best["x"])
    for nm, val, hi in (("PV", design.pv, CFG.pv_max), ("Battery", design.E, CFG.bat_max)):
        if val >= 0.98 * hi:
            print(f"  WARNING: {nm} result sits at its search bound ({hi:.0f}) - raise --{'pv' if nm == 'PV' else 'bat'}-max and re-run.")
    if design.E > 0:
        c_rate = design.pinv / design.E
        if c_rate >= 0.98 * CFG.c_max or c_rate <= 1.02 * CFG.c_min:
            print(f"  WARNING: PCS C-rate {c_rate:.2f} is at the edge of its range ({CFG.c_min}-{CFG.c_max}).")
    m = evaluate_design(design, record=True)
    report(m)
    verify(m)
    chain_check(m)

    tag = dataset_tag()
    eff_y1, eff_mean = pv_sim_efficiencies()
    out_json = safe_write_json(
        to_jsonable(dict(design=m["design"], gc_on=m["gc_on"], dataset=tag,
                         dataset_info={k: v for k, v in DATA["load_info"].items()},
                         days=dict(label=DATA["day_label"], simulated=DATA["D"], in_file=DATA["D_all"],
                                   step_minutes=60 * DATA["dt"]),
                         load_case=DATA["load_info"],
                         pv_area_m2=pv_area_m2(m["design"].pv), pv_area_m2_per_kwp=pv_area_m2(1.0),
                         pv_module_efficiency=CFG.pv_module_eff,
                         pv_effective_efficiency_year1=eff_y1, pv_effective_efficiency_mean_life=eff_mean,
                         thresholds_L_kw={n: r["L"] for n, r in m["per"].items()},
                         peak_kw=m["peak_kw"], peak_kva=m["peak_kva"], peak_reduction=m["peak_red"],
                         monthly_peak_kw=m["month_peak_kw"],
                         curtailed_fraction=m["curt_frac"], annual_grid_kwh=m["annual_grid_kwh"],
                         tariff=DATA["tariff_txt"], cost=m["cost"], settings=vars(CFG))),
        os.path.join(args.outdir, f"sizing_pso3_design_{tag}.json"))
    print(f"  Design + EMS thresholds saved to {out_json}" if out_json else "  WARNING: design JSON could not be saved")
    if not args.no_plots:
        try:
            p1 = plot_results(m, os.path.join(args.outdir, f"sizing_pso3_results_{tag}.png"))
            p2 = plot_convergence(results, os.path.join(args.outdir, f"sizing_pso3_convergence_{tag}.png"))
            print(f"  Plots saved: {p1}\n               {p2}")
            if DATA["D"] > 1:
                p3 = plot_daily_peaks(m, os.path.join(args.outdir, f"sizing_pso3_daily_peaks_{tag}.png"))
                print(f"               {p3}")
        except Exception as e:                      # a plotting problem must never lose the results
            print(f"  WARNING: plotting failed ({type(e).__name__}: {e}); results above and the JSON are unaffected.")
    run_sweeps(args, m)


if __name__ == "__main__":
    main()
