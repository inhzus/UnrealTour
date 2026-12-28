#!/usr/bin/env python3
"""Driver-assist benchmark and regression gate for UnrealTour (Step 3).

Python 3 standard library only. Evaluates driver-assist behaviour (ABS, EBD,
traction control, ESC, torque vectoring, launch control) and regression gates
from gameplay captures (`power.csv` / `telemetry.csv`), UE logs, force-graph
reports and JSON study/sweep artifacts.

Usage:
  python Tools/DriverAssistBench.py PATH [PATH ...] [--json-out FILE]
  python Tools/DriverAssistBench.py --self-test

PATH may be:
  * a capture directory containing power.csv and/or telemetry.csv (+ game.log),
  * a capture CSV file (power.csv / telemetry.csv),
  * a UE log (.log/.txt) or force-graph report (.md),
  * a JSON study/sweep artifact (e.g. Step03-NumericsResults.json or kerb JSON).

New Step 3 telemetry columns are discovered generically through alias tables.
Columns or markers that are absent are reported as `not logged` and are not
fabricated. By default absent optional evidence does not fail the bench; use
--strict to require the full Step 3 evidence set, or --gates none to skip
straight-line baseline comparison while evaluating captures/logs.

Summary marker: `TOUR ASSIST BENCH PASS` / `TOUR ASSIST BENCH FAIL`.
Self-test marker: `TOUR ASSIST BENCH SELF-TEST PASS (N checks)`.
"""
import argparse
import csv
import json
import math
import re
import shutil
import sys
import tempfile
from pathlib import Path

VERSION = "1.0"
SCHEMA = "tour_assist_bench_v1"
WHEELS = ("fl", "fr", "rl", "rr")
PROGRAM_ROOT = Path(__file__).resolve().parents[1]

# Baseline 120 Hz active straight capture on merged main (2dd6429), from
# Docs/PhysicsBaseline.json (braking overhaul integrated over Step 1).
ACTIVE_BASELINE = {
    "to100_s": 2.38202,
    "to200_s": 5.865264,
    "to300_s": 14.01461,
    "time400_s": 9.25365,
    "trap400_kph": 252.83071,
    "peak_kph": 361.836526,
    "terminal_kph": 361.836526,
    "brake100_m": 26.896517,
    "brake200_m": 102.094347,
    "brake300_100_m": 186.02,
    "brake300_0_m": 212.92,
}
ACTIVE_TOLERANCE = {
    "to100_s": 0.03,
    "to200_s": 0.05,
    "to300_s": 0.08,
    "time400_s": 0.02,
    "trap400_kph": 0.8,
    "peak_kph": 1.0,
    "terminal_kph": 1.0,
    "brake100_m": 1.0,
    "brake200_m": 3.0,
    "brake300_100_m": 4.0,
    "brake300_0_m": 5.0,
}
COMPAT_BASELINE = {
    "to100_s": 2.38834,
    "to200_s": 5.83877,
    "time400_s": 9.24533,
    "trap400_kph": 253.046,
    "peak_kph": 361.773,
    "brake100_m": 32.1676,
    "brake200_m": 125.0819,
    "brake300_100_m": 236.86,
    "brake300_0_m": 269.03,
}
COMPAT_TOLERANCE = {
    "to100_s": 0.02,
    "to200_s": 0.04,
    "time400_s": 0.01,
    "trap400_kph": 0.5,
    "peak_kph": 0.5,
    "brake100_m": 0.15,
    "brake200_m": 0.5,
    "brake300_100_m": 1.0,
    "brake300_0_m": 1.5,
}

STOP_GATES = {
    "brake300_100_m_min": 170.0,
    "brake300_100_m_max": 200.0,
    "brake300_0_m_max": 235.0,
    "brake200_0_m_min": 88.0,
    "brake200_0_m_max": 112.0,
    "brake100_0_m_min": 23.0,
    "brake100_0_m_max": 30.0,
}

DEFAULT_TARGETS = {
    # Physics / identity gates
    "mass_kg": 2435.0,
    "gravity": 9.81,
    "force_identity_n": 0.02,
    "battery_identity_kw": 0.002,
    "grip_overshoot_n": 0.5,
    "grip_overshoot_frac": 0.01,
    "regen_power_cap_kw": 400.001,
    "loop_normal_p99_frac_weight": 0.01,
    "loop_normal_max_frac_weight": 0.05,
    "loop_gravity_spread_n": 0.05,
    "loop_aero_abs_n": 50.0,
    "loop_tire_p99_frac_weight": 0.02,
    "loop_tire_max_frac_weight": 0.10,
    "loop_force_lag_max_frames": 1,
    "ledger_gravity_lo": 9.70,
    "ledger_gravity_hi": 9.90,
    # Assist gates
    "wheel_radius_m": 0.35,
    "max_abs_lock_frac": 0.0,
    "abs_target_min": 0.035,
    "abs_target_max": 0.145,
    "abs_duty_min": 0.0,
    "abs_duty_max": 1.0,
    "abs_scale_min": 0.02,
    "abs_scale_max": 1.0,
    "abs_off_lock_slip": 0.30,
    "ebd_min_share": 0.55,
    "ebd_max_share": 0.76,
    "ebd_abs_min": 0.30,
    "ebd_abs_max": 0.85,
    "ebd_base_share": 0.668,
    "ebd_slew_per_s": 8.0,
    "ebd_delta_sum_tol_nm": 5.0,
    "ebd_delta_off_tol_nm": 5.0,
    "max_tc_cut": 0.95,
    "tc_cut_slip_rank_min": 0.50,
    "tc_spin_cut_frac_min": 0.50,
    "tc_min_speed_mps": 2.0,
    "tc_target_slip": 0.11,
    "esc_max_yaw_nm": 1800.0,
    "esc_min_speed_mps": 7.5,
    "esc_sign_agreement_min": 0.60,
    "esc_sign_deadband_rads": 0.002,
    "esc_response_yaw_dps_min": 0.05,
    "esc_response_sideslip_deg_min": 0.05,
    "esc_response_lat_g_min": 0.01,
    "max_esc_brake_nm": 2500.0,
    "max_tv_brake_nm": 2500.0,
    "max_vector_yaw_nm": 1800.0,
    "launch_scale_min": 0.0,
    "launch_scale_max": 1.0,
    "launch_scale_nonmono_tol": 0.002,
    "launch_stage_max": 4,
    "launch_reset_tol": 0.01,
    "launch_level0_tol": 0.001,
    "level_order_tol": 0.005,
    "surface_fraction_sum_tol": 0.0005,
    "surface_mu_min": 0.05,
    "surface_mu_max": 2.0,
    "hud_mismatch_frac_max": 0.02,
    "slip_max_abs": 2.5,
    "slip_sign_tol": 0.10,
    "slip_sign_threshold": 0.05,
    "slip_torque_corr_min": -0.5,
    "brake_torque_min_nm": -1.0,
    "drive_torque_min_nm": -1.0,
    # Straight / regression gates
    "straight_rate_spread_400m_s": 0.012,
    "straight_stop_monotonic_tol_mps": 0.2,
    "brake300_100_m_min": 170.0,
    "brake300_100_m_max": 200.0,
    "brake300_0_m_max": 235.0,
    "brake200_0_m_min": 88.0,
    "brake200_0_m_max": 112.0,
    "brake100_0_m_min": 23.0,
    "brake100_0_m_max": 30.0,
    "brake300_100_avg_g_min": 1.55,
    "brake_abs_cycles_min": 5,
    "brake_rate_spread_pct_max": 3.0,
    "fade100_ratio_max": 1.15,
    "fade300_ratio_max": 1.05,
    "min_editor_tests": 48,
    "enforce_check_gate_tests": 1,
    "c4_cases": 3072,
    "sampling_max_impulse_pct": 2.0,
    "sampling_max_crest_cm": 0.25,
    "contact_p99_us": 750.0,
    "contact_worst8_us": 6000.0,
    "autodrive_lap1_max_s": 138.936,
    "autodrive_lap2_max_s": 138.417,
    "autodrive_other_lap_max_s": 140.0,
    "autodrive_required_laps": 2,
    "force_graph_identity_max_n": 0.5,
    "progress_epsilon": 0.0,
    "is_ice_vehicle": False,
}

# Huracan GT3 EVO2 target overrides (1300 kg ICE RWD, EBD [0.42..0.78], no EV battery).
GT3_TARGET_OVERRIDES = {
    "mass_kg": 1300.0,
    "wheel_radius_m": 0.34,
    "ebd_min_share": 0.42,
    "ebd_max_share": 0.78,
    "ebd_base_share": 0.58,
    "ebd_slew_per_s": 15.0,
    "autodrive_lap1_max_s": 146.0,
    "autodrive_lap2_max_s": 143.0,
    "autodrive_other_lap_max_s": 145.0,
    # GT3 2.40 m^2 downforce ~2x static weight at 250 km/h -> 5% total load ~= 8% static weight.
    "loop_normal_max_frac_weight": 0.08,
    "is_ice_vehicle": True,
}

# Per-circuit autodrive lap ceiling overrides (--track monza / suzuka / spa / silverstone).
TRACK_LAP_OVERRIDES = {
    "silverstone": {
        "su7": {"autodrive_lap1_max_s": 138.936, "autodrive_lap2_max_s": 138.417, "autodrive_other_lap_max_s": 140.0},
        "gt3": {"autodrive_lap1_max_s": 146.0, "autodrive_lap2_max_s": 143.0, "autodrive_other_lap_max_s": 145.0},
    },
    "spa": {
        "su7": {"autodrive_lap1_max_s": 158.0, "autodrive_lap2_max_s": 155.0, "autodrive_other_lap_max_s": 157.0},
        "gt3": {"autodrive_lap1_max_s": 162.0, "autodrive_lap2_max_s": 158.0, "autodrive_other_lap_max_s": 160.0},
    },
    "suzuka": {
        "su7": {"autodrive_lap1_max_s": 136.0, "autodrive_lap2_max_s": 133.0, "autodrive_other_lap_max_s": 135.0},
        "gt3": {"autodrive_lap1_max_s": 138.0, "autodrive_lap2_max_s": 135.0, "autodrive_other_lap_max_s": 137.0},
    },
    "monza": {
        "su7": {"autodrive_lap1_max_s": 114.0, "autodrive_lap2_max_s": 111.0, "autodrive_other_lap_max_s": 112.0},
        "gt3": {"autodrive_lap1_max_s": 115.0, "autodrive_lap2_max_s": 112.0, "autodrive_other_lap_max_s": 113.0},
    },
}

# Check.cmd named gate tests on merged main (2dd6429, 27 names) + settings branch
# additions (Settings.Model / Settings.Apply are required when settings tests
# are present in the log).
CHECK_GATE_TESTS = [
    "UnrealTour.Audio.Bench", "UnrealTour.Audio.Drive", "UnrealTour.Camera.Look",
    "UnrealTour.Camera.Response", "UnrealTour.Display.Telemetry",
    "UnrealTour.Drive.GripAndTiming", "UnrealTour.Drive.Manual",
    "UnrealTour.Drive.ProductionUltra", "UnrealTour.Drive.RacingPlan",
    "UnrealTour.Drive.ActiveDefaults", "UnrealTour.Drive.BrakeHardware",
    "UnrealTour.Drive.BrakeThermal", "UnrealTour.Drive.BrakeController",
    "UnrealTour.Drive.BrakeDrivetrain", "UnrealTour.Drive.BrakeAero",
    "UnrealTour.Drive.BrakeGrip", "UnrealTour.Drive.BrakeModes",
    "UnrealTour.Drive.BrakeSurface", "UnrealTour.Drive.BrakePlanner",
    "UnrealTour.Drive.BrakeStopSuite", "UnrealTour.Drive.BrakeOverhaul",
    "UnrealTour.Drive.BrakeBench", "UnrealTour.Drive.BrakeIntegration",
    "UnrealTour.Drive.BrakeRobustness", "UnrealTour.Drive.BrakeTelemetry",
    "UnrealTour.Track.Circuit", "UnrealTour.Vehicle.Geometry",
]
SETTINGS_REQUIRED_TESTS = ["UnrealTour.Settings.Model", "UnrealTour.Settings.Apply"]

BASE_ALIASES = {
    "time": ["time_s"],
    "dt_s": ["dt_s"],
    "dt_ms": ["dt_ms"],
    "x": ["x_m"],
    "y": ["y_m"],
    "speed": ["vx_mps"],
    "speed_kph": ["speed_kph"],
    "throttle": ["throttle"],
    "brake": ["brake"],
    "steer_deg": ["front_deg"],
    "steer_norm": ["steer"],
    "yaw_rate_dps": ["yaw_rate_dps", "yaw_rate_deg_s"],
    "body_slip_deg": ["body_slip_deg"],
    "yaw_deg": ["yaw_deg"],
    "vy": ["vy_mps"],
    "drive_N": ["drive_n"],
    "brake_N": ["brake_n"],
    "regen_N": ["regen_n"],
    "rolling_N": ["rolling_n"],
    "drive_kW": ["drive_kw"],
    "regen_kW": ["regen_kw"],
    "dc_kW": ["dc_kw"],
    "physics_mode": ["physics_mode"],
    "loop_normal_N": ["loop_normal_n"],
    "loop_gravity_N": ["loop_gravity_n"],
    "loop_aero_down_N": ["loop_aero_down_n"],
    "loop_aero_drag_N": ["loop_aero_drag_n"],
    "aero_front_N": ["aero_front_n"],
    "aero_rear_N": ["aero_rear_n"],
    "aero_drag_N": ["aero_drag_n"],
    "loop_tire_fx_N": ["loop_tire_fx_n"],
    "loop_tire_fy_N": ["loop_tire_fy_n"],
    "loop_clamped": ["loop_clamped"],
    "loop_force_lag_frames": ["loop_force_lag_frames"],
    "loop_substeps_frame": ["loop_substeps_frame"],
    "loop_reset_epoch": ["loop_reset_epoch"],
    "brake_eff_pedal": ["brake_eff_pedal"],
    "brake_warning": ["brake_warning"],
}

AGG_ALIASES = {
    "abs_active": ["brake_abs_active", "abs_active"],
    "locked": ["brake_locked", "abs_locked"],
    "abs_mode": ["abs_mode", "brake_abs_mode"],
    "abs_enabled": ["abs_enabled", "brake_abs_enabled", "assist_abs_enabled"],
    "ebd_share": ["brake_ebd_front_share", "ebd_front_share", "ebd_share"],
    "ebd_enabled": ["ebd_enabled", "brake_ebd_enabled", "assist_ebd_enabled"],
    "ebd_base_share": ["ebd_base_share", "brake_ebd_base_share", "ebd_front_share_base"],
    "ebd_rear_share": ["ebd_rear_share", "brake_ebd_rear_share"],
    "ebd_front_delta": ["ebd_front_delta_nm", "brake_ebd_front_delta_nm"],
    "ebd_rear_delta": ["ebd_rear_delta_nm", "brake_ebd_rear_delta_nm"],
    "tc_cut": ["assist_tc_cut", "tc_cut", "tcs_cut"],
    "tc_drive_cut": ["assist_drive_cut", "drive_cut", "tcs_drive_cut"],
    "tc_active": ["assist_tc_active", "tc_active", "tcs_active"],
    "tc_target_slip": ["assist_tc_target_slip", "tc_target_slip", "tcs_target_slip"],
    "tc_level": ["assist_tc_level", "tc_level", "tcs_level"],
    "esc_yaw": ["assist_esc_yaw_nm", "esc_yaw_nm", "assist_yaw_moment_nm", "esc_yaw_moment_nm"],
    "esc_active": ["assist_esc_active", "esc_active"],
    "esc_level": ["assist_esc_level", "esc_level"],
    "esc_max_yaw": ["assist_esc_max_yaw_nm", "esc_max_yaw_nm"],
    "esc_min_speed": ["assist_esc_min_speed_mps", "esc_min_speed_mps"],
    "vector_yaw": ["assist_vector_nm", "assist_tv_yaw_nm", "assist_tv_nm", "vector_yaw_nm", "tv_yaw_nm"],
    "vector_level": ["assist_vector_level", "vector_level", "tv_level"],
    "launch_scale": ["assist_launch_scale"],
    "launch_scale_legacy": ["launch_scale"],
    "launch_active": ["assist_launch_active", "launch_active", "launch_control_active"],
    "launch_stage": ["assist_launch_stage", "launch_stage", "launch_control_stage"],
    "launch_aborted": ["assist_launch_aborted", "launch_aborted"],
    "launch_level": ["assist_launch_level", "launch_level", "launch_control_level"],
    "launch_runs": ["assist_launch_runs", "launch_runs"],
    "launch_aborts": ["assist_launch_aborts", "launch_aborts"],
    "assist_mode": ["assist_mode", "assist_drive_mode"],
    "tc_events": ["assist_tc_events", "tc_events"],
    "esc_events": ["assist_esc_events", "esc_events"],
    "yaw_target": ["assist_yaw_target_rads", "yaw_target_rads"],
    "yaw_error": ["assist_yaw_error_rads", "yaw_error_rads"],
    "sideslip": ["assist_sideslip_rad", "sideslip_rad"],
    "hud_abs": ["hud_abs_active", "hud_abs"],
    "hud_ebd": ["hud_ebd_active", "hud_ebd"],
    "hud_tc": ["hud_tc_active", "hud_tc"],
    "hud_esc": ["hud_esc_active", "hud_esc"],
    "hud_vector": ["hud_vector_active", "hud_vector", "hud_tv_active"],
    "hud_launch": ["hud_launch_active", "hud_launch"],
    "hud_warning": ["hud_assist_warning", "hud_brake_warning", "hud_warning"],
    "hud_flags": ["hud_assist_flags"],
}

WHEEL_ALIASES = {
    "kappa": ["kappa", "slip_ratio", "relax_kappa"],
    "omega_slip": ["omega_slip_ratio", "omega_slip"],
    "omega": ["wheel_omega_rads", "omega_rads", "wheel_omega", "omega", "wheel_speed_rads", "spin_rate_rads"],
    "lockup": ["lockup", "brake_locked", "locked", "lock_flag", "lockup_flag"],
    "wheelspin": ["wheelspin", "spin", "wheelspin_flag", "tc_spin", "spin_flag", "assist_spin"],
    "abs_active": ["abs_active", "brake_abs_active"],
    "abs_duty": ["abs_duty", "brake_abs_duty"],
    "abs_cycles": ["abs_cycles", "brake_abs_cycles"],
    "abs_target": ["abs_target_slip", "abs_target", "abs_slip_target"],
    "abs_slip": ["abs_slip", "abs_estimated_slip", "abs_slip_estimate"],
    "abs_scale": ["abs_scale", "abs_torque_scale"],
    "tc_cut": ["assist_tc_cut", "tc_cut", "tcs_cut", "tc_drive_cut"],
    "drive_cut": ["assist_drive_cut", "drive_cut"],
    "esc_brake": ["assist_esc_brake_nm", "esc_brake_nm", "esc_delta_nm",
                  "assist_brake_delta_nm", "assist_esc_delta_nm"],
    "tv_brake": ["assist_tv_brake_nm", "tv_brake_nm", "assist_vector_brake_nm",
                 "vector_brake_nm", "assist_tv_delta_nm"],
    "ebd_delta": ["ebd_brake_delta_nm", "brake_ebd_delta_nm", "assist_ebd_brake_nm"],
    "brake_torque": ["brake_torque_nm", "brake_friction_nm", "brake_total_torque_nm"],
    "brake_regen": ["brake_regen_nm", "brake_regen_torque_nm"],
    "brake_bar": ["brake_bar", "brake_pressure_bar"],
    "drive_torque": ["drive_torque_nm", "assist_drive_torque_nm", "drive_nm"],
    "fx": ["fx_n"],
    "fy": ["fy_n"],
    "grip": ["grip_n"],
    "load": ["load_n"],
    "surface_kind": ["surface"],
    "surface_kerb": ["surface_kerb_frac"],
    "surface_grass": ["surface_grass_frac"],
    "surface_wet": ["surface_wet_frac", "surface_water_frac"],
    "surface_mu": ["surface_mu_scale", "surface_mu", "surface_mu_eff"],
    "mu_scale": ["mu_scale"],
}

REQUIRED_STRICT_COVERAGE = [
    "capture", "straight", "identity", "brake", "check_cmd", "autodrive",
    "c4", "ground", "ground_rates", "force_graph", "assist", "mode_order",
    "abs_on", "abs_off", "tc", "esc", "vector", "launch", "ebd", "surface",
    "hud", "telemetry_contract", "telemetry_alignment",
]


def _finite(v):
    return isinstance(v, (int, float)) and math.isfinite(v)


def _mean(vals):
    vals = [v for v in vals if _finite(v)]
    return sum(vals) / len(vals) if vals else None


def _percentile(vals, pct):
    vals = sorted(v for v in vals if _finite(v))
    if not vals:
        return None
    if len(vals) == 1:
        return vals[0]
    pos = (len(vals) - 1) * pct / 100.0
    lo = int(math.floor(pos))
    hi = min(len(vals) - 1, lo + 1)
    frac = pos - lo
    return vals[lo] * (1.0 - frac) + vals[hi] * frac


def _pearson(xs, ys):
    pairs = [(x, y) for x, y in zip(xs, ys) if _finite(x) and _finite(y)]
    if len(pairs) < 3:
        return None
    n = len(pairs)
    mx = sum(x for x, _ in pairs) / n
    my = sum(y for _, y in pairs) / n
    vx = sum((x - mx) ** 2 for x, _ in pairs)
    vy = sum((y - my) ** 2 for _, y in pairs)
    if vx <= 1e-12 or vy <= 1e-12:
        return None
    cov = sum((x - mx) * (y - my) for x, y in pairs)
    return cov / math.sqrt(vx * vy)


def _parse_num(text):
    try:
        val = float(text)
        return val if math.isfinite(val) else None
    except (TypeError, ValueError):
        return None


def _parse_kv(line):
    """Extract key=value pairs (numeric when possible; brackets kept as list)."""
    out = {}
    for m in re.finditer(r"([A-Za-z_][A-Za-z0-9_]*)=(\[[^\]]*\]|\"[^\"]*\"|[^\s,]+)", line):
        key = m.group(1).lower()
        raw = m.group(2)
        if raw.startswith("[") and raw.endswith("]"):
            nums = []
            for tok in re.split(r"[\s,]+", raw[1:-1].strip()):
                if tok:
                    n = _parse_num(tok)
                    if n is not None:
                        nums.append(n)
            out[key] = nums
        else:
            raw = raw.strip('"')
            num = _parse_num(raw)
            out[key] = num if num is not None else raw
    return out


class Bench:
    def __init__(self, targets=None, gates_mode="default", strict=False):
        self.targets = dict(DEFAULT_TARGETS)
        if targets:
            self.targets.update(targets)
        self.gates_mode = gates_mode
        self.strict = strict
        self.checks = []
        self.coverage = {}
        self.sources = []
        self.capture_summaries = []
        self.log_summaries = []
        self.study_summaries = []
        self.info = {}

    def cover(self, category):
        if category:
            if isinstance(category, (list, tuple, set)):
                for cat in category:
                    self.coverage[cat] = True
            else:
                self.coverage[category] = True

    def gate(self, name, ok, detail="", category=None, logged=True, applicable=True):
        if not applicable:
            status = "NOT APPLICABLE"
        elif not logged:
            status = "NOT LOGGED"
        else:
            status = "PASS" if ok else "FAIL"
        chk = {"name": name, "status": status, "category": category or "", "detail": str(detail)}
        self.checks.append(chk)
        if status in ("PASS", "FAIL") and category:
            self.cover(category)
        return chk

    def info_check(self, name, detail="", category=None):
        chk = {"name": name, "status": "INFO", "category": category or "", "detail": str(detail)}
        self.checks.append(chk)
        return chk

    def failures(self):
        return [c for c in self.checks if c["status"] == "FAIL"]

    def not_logged(self):
        return [c for c in self.checks if c["status"] == "NOT LOGGED"]

    def passed(self):
        if self.failures():
            return False
        if not any(c["status"] in ("PASS", "FAIL") for c in self.checks):
            return False
        return True


# ---------------------------------------------------------------------------
# Source loading
# ---------------------------------------------------------------------------

def _needed_column(name):
    n = name.lower()
    if n in ("time_s", "dt_s", "dt_ms", "x_m", "y_m", "vx_mps", "vy_mps", "speed_kph",
             "throttle", "brake", "front_deg", "steer", "yaw_deg", "yaw_rate_dps",
             "yaw_rate_deg_s", "body_slip_deg", "drive_n", "brake_n", "regen_n",
             "rolling_n", "drive_kw", "regen_kw", "dc_kw", "physics_mode"):
        return True
    keywords = ("assist", "abs", "ebd", "tc", "tcs", "esc", "vector", "tv", "launch",
                "lock", "spin", "slip", "kappa", "omega", "surface", "mu", "hud",
                "brake", "regen", "drive", "yaw", "loop_", "aero_", "grip", "load",
                "fx", "fy", "warning")
    return any(k in n for k in keywords)


def read_capture_csv(path):
    path = Path(path)
    with path.open(newline="", encoding="utf-8-sig", errors="replace") as f:
        reader = csv.reader(f)
        try:
            header = next(reader)
        except StopIteration:
            raise ValueError(f"Empty CSV {path}")
        header = [h.strip() for h in header]
        lower = [h.lower() for h in header]
        if len(set(lower)) != len(lower):
            raise ValueError(f"Duplicate column names in {path}")
        selected = [i for i, name in enumerate(lower) if _needed_column(name)]
        lists = [[] for _ in selected]
        cols = {lower[i]: lists[k] for k, i in enumerate(selected)}
        invalid = 0
        bad_rows = 0
        rows = 0
        for raw in reader:
            if not raw:
                continue
            rows += 1
            if len(raw) != len(header):
                bad_rows += 1
                continue
            for k, i in enumerate(selected):
                try:
                    val = float(raw[i])
                    if not math.isfinite(val):
                        invalid += 1
                        val = float("nan")
                except (ValueError, TypeError):
                    invalid += 1
                    val = float("nan")
                lists[k].append(val)
    if bad_rows:
        # keep arrays aligned by padding with NaN
        for arr in lists:
            arr.extend([float("nan")] * bad_rows)
        invalid += bad_rows
    return {
        "path": str(path), "dir": str(path.parent), "kind": "csv",
        "rows": len(lists[0]) if lists else 0, "columns": len(header),
        "header": header, "cols": cols, "invalid": invalid,
        "bad_rows": bad_rows,
    }


def _resolve(cap, aliases):
    for alias in aliases:
        name = alias.lower()
        if name in cap["cols"]:
            return name, cap["cols"][name]
    return None, None


def col(cap, key):
    return _resolve(cap, BASE_ALIASES.get(key, [key]))


def agg(cap, key):
    return _resolve(cap, AGG_ALIASES.get(key, [key]))


def wheel(cap, w, key):
    for alias in WHEEL_ALIASES.get(key, [key]):
        for cand in (f"{w}_{alias}", f"wheel_{w}_{alias}"):
            if cand in cap["cols"]:
                return cand, cap["cols"][cand]
    return None, None


def has_series(cap, key):
    name, s = agg(cap, key)
    return name is not None and s is not None


def speed_series(cap):
    name, s = col(cap, "speed")
    if s is not None:
        _, vy = col(cap, "vy")
        if vy is not None and len(vy) >= len(s):
            horiz = []
            for i, vx in enumerate(s):
                if _finite(vx) and i < len(vy) and _finite(vy[i]):
                    horiz.append(math.hypot(vx, vy[i]))
                else:
                    horiz.append(vx)
            return name + "_horiz", horiz, False
        return name, s, False
    name, s = col(cap, "speed_kph")
    if s is not None:
        return name, [v / 3.6 if _finite(v) else v for v in s], True
    return None, None, False


def time_series(cap):
    return col(cap, "time")


def dt_series(cap, n):
    name, s = col(cap, "dt_s")
    if s is not None:
        return name, s
    name, s = col(cap, "dt_ms")
    if s is not None:
        return name, [v / 1000.0 if _finite(v) else v for v in s]
    _, t = time_series(cap)
    if t is not None and len(t) >= 2:
        out = [0.0]
        for a, b in zip(t, t[1:]):
            out.append((b - a) if _finite(a) and _finite(b) else float("nan"))
        return "time_diff", out
    return None, None


def _first_const(cap, candidates):
    for cand in candidates:
        name = cand.lower()
        if name in cap["cols"]:
            vals = [v for v in cap["cols"][name] if _finite(v)]
            if vals:
                return vals[0], name
    return None, None


def _level_series(cap, candidates):
    for cand in candidates:
        name = cand.lower()
        if name in cap["cols"]:
            s = cap["cols"][name]
            if any(_finite(v) for v in s):
                return name, s
    return None, None


def resolve_config(cap, log_conf):
    cfg = {}
    src = {}
    pm, pm_col = col(cap, "physics_mode")
    if pm is not None:
        vals = [v for v in pm if _finite(v)]
        if vals:
            cfg["physics_mode"] = int(round(vals[0]))
            src["physics_mode"] = f"column:{pm_col}"
    if "physics_mode" in log_conf and "physics_mode" not in cfg:
        cfg["physics_mode"] = int(log_conf["physics_mode"])
        src["physics_mode"] = "log"
    if "brake_mode" in log_conf:
        cfg["brake_mode"] = str(log_conf["brake_mode"])
        src["brake_mode"] = "log"
    compat = cfg.get("physics_mode") == 0
    if compat:
        defaults = {"abs": False, "ebd": False, "tc": 0.0, "esc": 0.0,
                    "vector": 0.0, "launch": 0.0}
        src["defaults"] = "inferred_compat"
    else:
        defaults = {"abs": True, "ebd": True, "tc": 0.25, "esc": 0.35,
                    "vector": 0.30, "launch": 1.0}
        src["defaults"] = "inferred_production_gt"
    cfg.update(defaults)
    for key in ("abs", "ebd", "tc", "esc", "vector", "launch"):
        if key in log_conf:
            val = log_conf[key]
            if key in ("abs", "ebd", "launch"):
                cfg[key] = bool(int(round(float(val)))) if _finite(val) or isinstance(val, (int, float)) else bool(val)
            else:
                num = _parse_num(str(val))
                if num is not None:
                    cfg[key] = num
            src[key] = "log"
    # Telemetry config columns take precedence over logs.
    for key, cands, conv in (
        ("abs", ["abs_enabled", "brake_abs_enabled", "assist_abs_enabled"], "bool"),
        ("ebd", ["ebd_enabled", "brake_ebd_enabled", "assist_ebd_enabled"], "bool"),
        ("tc", ["assist_tc_level", "tc_level", "tcs_level"], "float"),
        ("esc", ["assist_esc_level", "esc_level"], "float"),
        ("vector", ["assist_vector_level", "vector_level", "tv_level"], "float"),
        ("launch", ["assist_launch_level", "launch_level", "launch_control_level"], "float"),
    ):
        name, s = _level_series(cap, cands)
        if name is not None:
            vals = [v for v in s if _finite(v)]
            raw = vals[len(vals) // 2] if vals else 0.0
            cfg[key] = bool(int(round(raw))) if conv == "bool" else raw
            src[key] = f"column:{name}"
    # abs_mode is a fallback for abs_enabled.
    if "abs" not in src or src.get("abs", "").startswith("inferred"):
        name, s = _level_series(cap, ["abs_mode", "brake_abs_mode"])
        if name is not None:
            vals = [v for v in s if _finite(v)]
            if vals:
                cfg["abs"] = vals[len(vals) // 2] >= 0.5
                src["abs"] = f"column:{name}"
    return cfg, src


def parse_log_text(path):
    path = Path(path)
    text = path.read_text(encoding="utf-8", errors="replace")
    info = {
        "path": str(path), "kind": "log", "bytes": len(text),
        "tests": {"success": [], "failed": []},
        "markers": {},
        "brake_stops": [],
        "assist_modes": [],
        "assist_scenarios": [],
        "assist_pass": 0, "assist_fail": 0,
        "assist_lines": [],
        "straight_pass": 0, "straight_fail": 0,
        "autodrive_laps": [], "autodrive_pass": [], "autodrive_fail": 0,
        "ground_pass": [], "ground_fail": 0,
        "sampling": [], "seams": [], "contact_costs": [],
        "c4_fixed": [], "c4_replay": [], "c4_chaos": [], "c4_reference": [],
        "c4_fixed_fail_lines": 0,
        "force_graph_pass": 0, "force_graph_fail": 0,
        "force_graph_identity_max": None,
        "force_reports": [],
        "probe_pass": 0, "probe_fail": 0,
        "lap_pass": 0, "lap_fail": 0,
        "smoke_pass": 0, "smoke_fail": 0,
        "brake_markers": {},
        "config": {},
        "config_lines": [],
        "force_path": [],
    }
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if "Test Completed. Result=" in line:
            m = re.search(r"Test Completed\. Result=\{([^}]+)\}.*?Path=\{([^}]+)\}", line)
            if m:
                result, test_path = m.group(1), m.group(2)
                if result.lower() == "success":
                    info["tests"]["success"].append(test_path)
                else:
                    info["tests"]["failed"].append((test_path, result))
            continue
        if "TOUR STRAIGHT" in line:
            if "TOUR STRAIGHT PASS" in line:
                info["straight_pass"] += 1
            if "TOUR STRAIGHT FAIL" in line:
                info["straight_fail"] += 1
            continue
        if "TOUR AI " in line:
            if "TOUR AI PASS" in line:
                m = re.search(r"TOUR AI PASS laps=(\d+) station=([0-9.]+) m time=([0-9.]+) s", line)
                if m:
                    info["autodrive_pass"].append(
                        {"laps": int(m.group(1)), "station_m": float(m.group(2)),
                         "time_s": float(m.group(3))})
                else:
                    info["autodrive_pass"].append({"raw": line})
            elif "TOUR AI FAIL" in line:
                info["autodrive_fail"] += 1
            elif "TOUR AI lap=" in line:
                m = re.search(r"TOUR AI lap=(\d+) time=([0-9.]+) s", line)
                if m:
                    kv = _parse_kv(line)
                    info["autodrive_laps"].append(
                        {"lap": int(m.group(1)), "time_s": float(m.group(2)),
                         "max_kph": kv.get("maxkph"), "contact_loss": kv.get("contactloss"),
                         "raw": line})
            continue
        if "TOUR BRAKESTOP" in line:
            rest = line.split("TOUR BRAKESTOP", 1)[1].strip()
            tokens = rest.split()
            name = tokens[0] if tokens else ""
            kv = _parse_kv(rest)
            item = {"name": name, "kv": kv, "raw": line}
            info["brake_stops"].append(item)
            info["brake_markers"]["BRAKESTOP"] = info["brake_markers"].get("BRAKESTOP", 0) + 1
            continue
        if "TOUR BRAKE" in line:
            m = re.search(r"TOUR (BRAKE[A-Z0-9_]*)", line)
            tag = m.group(1) if m else "BRAKE"
            info["brake_markers"][tag] = info["brake_markers"].get(tag, 0) + 1
            continue
        if "TOUR ASSIST" in line:
            if "TOUR ASSIST config" in line:
                _merge_config_line(info, line)
            elif "TOUR ASSISTS modes" in line:
                tc_vals = _parse_kv(line).get("tc", [])
                kv = _parse_kv(line)
                info["assist_modes"].append(
                    {"tc": kv.get("tc", []), "esc": kv.get("esc", []),
                     "vec": kv.get("vec", kv.get("vector", [])), "raw": line})
            elif "TOUR ASSIST scenario" in line:
                kv = _parse_kv(line)
                info["assist_scenarios"].append({"kv": kv, "raw": line})
            elif "TOUR ASSIST PASS" in line:
                info["assist_pass"] += 1
            elif "TOUR ASSIST FAIL" in line:
                info["assist_fail"] += 1
            else:
                info["assist_lines"].append(line)
            continue
        if "TOUR C4" in line:
            if "TOUR C4 fixed mount" in line:
                kv = _parse_kv(line)
                info["c4_fixed"].append(kv)
            elif "TOUR C4 replay" in line:
                m = re.search(r"TOUR C4 replay (PASS|FAIL) cases=(\d+) failures=(\d+)", line)
                info["c4_replay"].append(
                    {"status": m.group(1) if m else "FAIL",
                     "cases": int(m.group(2)) if m else 0,
                     "failures": int(m.group(3)) if m else 1, "raw": line})
            elif "TOUR C4 Chaos" in line:
                info["c4_chaos"].append(_parse_kv(line))
            elif "TOUR C4 reference inertia" in line:
                info["c4_reference"].append(line)
            continue
        if "TOUR GROUND" in line:
            m = re.search(r"TOUR GROUND (PASS|FAIL) frames=(\d+) errors=(\d+)", line)
            if m:
                rec = {"status": m.group(1), "frames": int(m.group(2)),
                       "errors": int(m.group(3)), "raw": line}
                if m.group(1) == "PASS":
                    info["ground_pass"].append(rec)
                else:
                    info["ground_fail"] += 1
            continue
        if "TOUR sampling" in line:
            kv = _parse_kv(line)
            skipped = kv.get("skipped", "")
            skipped_num = 0
            skipped_den = 0
            if isinstance(skipped, str) and "/" in skipped:
                parts = skipped.split("/", 1)
                skipped_num = int(_parse_num(parts[0]) or 0)
                skipped_den = int(_parse_num(parts[1]) or 0)
            elif isinstance(skipped, (int, float)):
                skipped_num = int(skipped)
            info["sampling"].append(
                {"skipped_num": skipped_num, "skipped_den": skipped_den,
                 "impulse_pct": kv.get("impulseerrorpct"),
                 "crest_cm": kv.get("cresterrorcm"), "raw": line})
            continue
        if "TOUR seams and crossings" in line:
            kv = _parse_kv(line)
            info["seams"].append(kv)
            continue
        if "TOUR contact cost" in line:
            info["contact_costs"].append(_parse_kv(line))
            continue
        if "TOUR FORCE GRAPH" in line:
            if "TOUR FORCE GRAPH PASS" in line:
                info["force_graph_pass"] += 1
            if "TOUR FORCE GRAPH FAIL" in line:
                info["force_graph_fail"] += 1
            continue
        if "TOUR PROBE" in line:
            if "TOUR PROBE PASS" in line:
                info["probe_pass"] += 1
            if "TOUR PROBE FAIL" in line:
                info["probe_fail"] += 1
            continue
        if "TOUR LAP" in line:
            if "TOUR LAP PASS" in line:
                info["lap_pass"] += 1
            if "TOUR LAP FAIL" in line:
                info["lap_fail"] += 1
            continue
        if "TOUR SMOKE" in line:
            if "TOUR SMOKE PASS" in line:
                info["smoke_pass"] += 1
            if "TOUR SMOKE FAIL" in line:
                info["smoke_fail"] += 1
            continue
        lowered = line.lower()
        if "tour settings" in lowered or "tour assist config" in lowered:
            _merge_config_line(info, line)
            continue
        if "TOUR brake mode=" in line:
            m = re.search(r"TOUR brake mode=([A-Za-z0-9_]+)", line)
            if m:
                info["config"]["brake_mode"] = m.group(1)
                info["config_lines"].append(line)
        if "TOUR force report" in line.lower():
            info["force_path"].append(line)
    # force graph identity line (markdown)
    m = re.search(r"Longitudinal force identity.*?max=([0-9.]+)\s*N", text)
    if m:
        info["force_graph_identity_max"] = float(m.group(1))
    m = re.search(r"\*\*Verdict:\s*`([^`]+)`\*\*", text)
    if m:
        info["force_reports"].append(m.group(1))
    return info


def _merge_config_line(info, line):
    kv = _parse_kv(line)
    merged = {}
    for key, val in kv.items():
        if key in ("abs", "ebd"):
            if isinstance(val, str):
                merged[key] = val.strip().lower() in ("1", "true", "on", "yes")
            else:
                merged[key] = bool(int(round(val)))
        elif key in ("launch", "launchcontrol"):
            if isinstance(val, str):
                merged["launch"] = 1.0 if val.strip().lower() in ("1", "true", "on", "yes") else 0.0
            else:
                merged["launch"] = 1.0 if bool(int(round(val))) else 0.0
        elif key in ("tc", "esc", "vector"):
            num = val if isinstance(val, (int, float)) else _parse_num(str(val))
            if num is not None:
                merged[key] = float(num)
        elif key in ("brake_mode", "physics_mode", "mode"):
            merged[key] = val
    info["config"].update(merged)
    info["config_lines"].append(line)


def parse_json_artifact(path):
    path = Path(path)
    text = path.read_text(encoding="utf-8", errors="replace")
    def bad_constant(value):
        raise ValueError(f"Non-finite JSON constant {value}")
    data = json.loads(text, parse_constant=bad_constant)
    return {"path": str(path), "kind": "json", "data": data, "bytes": len(text)}


def collect_sources(paths):
    captures = []   # {"dir", "power", "telemetry", "log"}
    logs = []
    jsons = []
    seen_files = set()
    seen_caps = set()

    def add_log(p):
        rp = str(Path(p).resolve())
        if rp not in seen_files:
            seen_files.add(rp)
            logs.append(Path(p))

    def add_json(p):
        rp = str(Path(p).resolve())
        if rp not in seen_files:
            seen_files.add(rp)
            jsons.append(Path(p))

    def scan_dir(d, depth):
        d = Path(d)
        rp = str(d.resolve())
        power = d / "power.csv"
        telemetry = d / "telemetry.csv"
        if power.exists() or telemetry.exists():
            if rp not in seen_caps:
                seen_caps.add(rp)
                captures.append({
                    "dir": str(d),
                    "power": str(power) if power.exists() else None,
                    "telemetry": str(telemetry) if telemetry.exists() else None,
                    "log": str(d / "game.log") if (d / "game.log").exists() else None,
                })
                if (d / "game.log").exists():
                    add_log(d / "game.log")
            # still allow JSON artifacts in same capture dir? skip for clarity
            return
        try:
            entries = sorted(d.iterdir(), key=lambda p: p.name.lower())
        except OSError:
            return
        for entry in entries:
            if entry.is_dir():
                if depth < 3:
                    scan_dir(entry, depth + 1)
            elif entry.is_file():
                low = entry.name.lower()
                if low.endswith((".log", ".txt")):
                    add_log(entry)
                elif low.endswith(".json"):
                    if entry.stat().st_size <= 32 * 1024 * 1024:
                        add_json(entry)
                elif low.endswith(".md") and ("force" in low or "-report" in low or "report" in low):
                    add_log(entry)
                elif low.endswith(".csv"):
                    # standalone CSV capture (power/telemetry-like)
                    if low in ("power.csv", "telemetry.csv"):
                        pass
                    else:
                        # treat any CSV with capture columns as capture dir source
                        pass

    for raw in paths:
        p = Path(raw)
        if not p.exists():
            continue
        if p.is_dir():
            scan_dir(p, 0)
        else:
            low = p.name.lower()
            if low.endswith(".csv"):
                rp = str(p.resolve())
                if rp not in seen_caps:
                    seen_caps.add(rp)
                    captures.append({
                        "dir": str(p.parent),
                        "power": str(p) if "telemetry" not in low else None,
                        "telemetry": str(p) if "telemetry" in low else None,
                        "log": str(p.parent / "game.log") if (p.parent / "game.log").exists() else None,
                    })
                    if (p.parent / "game.log").exists():
                        add_log(p.parent / "game.log")
            elif low.endswith(".json"):
                add_json(p)
            else:
                add_log(p)
    # De-duplicate log paths list order
    return captures, logs, jsons


def load_json_baseline(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    metrics = data.get("metrics", {})
    tolerance = data.get("tolerance", {})
    return metrics, tolerance


# ---------------------------------------------------------------------------
# Capture measurement helpers
# ---------------------------------------------------------------------------

def _crossing_indices(indices, values, threshold, rising=True):
    for ia, ib in zip(indices, indices[1:]):
        a = values[ia]
        b = values[ib]
        if not (_finite(a) and _finite(b)):
            continue
        if (a < threshold <= b) if rising else (b <= threshold < a):
            if b == a:
                continue
            u = (threshold - a) / (b - a)
            return ia, ib, u
    return None


def measure_straight(cap):
    tname, t = time_series(cap)
    sname, speed, _ = speed_series(cap)
    xname, x = col(cap, "x")
    _, throttle = col(cap, "throttle")
    _, brake = col(cap, "brake")
    if t is None or speed is None or x is None or throttle is None or brake is None:
        return None
    n = min(len(t), len(speed), len(x), len(throttle), len(brake))
    if n < 50:
        return None
    drive = [i for i in range(n) if _finite(throttle[i]) and throttle[i] > 0.0]
    if len(drive) < 20:
        return None
    start = drive[0]
    if not _finite(speed[start]) or abs(speed[start]) > 0.05:
        return None
    if not _finite(x[start]) or abs(x[start]) > 0.05:
        return None
    stop = [i for i in range(n) if _finite(brake[i]) and brake[i] > 0.0]
    if len(stop) < 10 or not _finite(speed[stop[-1]]) or speed[stop[-1]] > 0.2:
        return None
    res = {
        "rows": n,
        "to100_s": None, "to200_s": None, "to300_s": None,
        "time400_s": None, "trap400_kph": None, "peak_kph": None,
        "terminal_kph": None,
        "brake100_m": None, "brake200_m": None, "brake300_100_m": None,
        "brake300_0_m": None, "brake200_100_m": None,
        "drift_m": None, "yaw_dps": None, "brake_start_kph": None,
    }
    for kph, key in ((100, "to100_s"), (200, "to200_s"), (300, "to300_s")):
        hit = _crossing_indices(drive, speed, kph / 3.6, True)
        if hit:
            ia, ib, u = hit
            res[key] = (t[ia] + u * (t[ib] - t[ia])) - t[start]
    hit = _crossing_indices(drive, x, x[start] + 400.0, True)
    if hit:
        ia, ib, u = hit
        res["time400_s"] = (t[ia] + u * (t[ib] - t[ia])) - t[start]
        vtrap = speed[ia] + u * (speed[ib] - speed[ia])
        res["trap400_kph"] = vtrap * 3.6
    res["peak_kph"] = max(v for v in speed if _finite(v)) * 3.6
    span = [speed[i] for i in drive if t[i] >= t[start] + 57.0 and _finite(speed[i])]
    if span:
        res["terminal_kph"] = sum(span) / len(span) * 3.6
    # stop metrics
    def stop_between(v0_kph, v1_kph):
        hit0 = _crossing_indices(stop, speed, v0_kph / 3.6, False)
        if not hit0:
            return None
        ia0, ib0, u0 = hit0
        x0 = x[ia0] + u0 * (x[ib0] - x[ia0])
        if v1_kph <= 0:
            x1 = x[stop[-1]]
        else:
            hit1 = _crossing_indices(stop, speed, v1_kph / 3.6, False)
            if not hit1:
                return None
            ia1, ib1, u1 = hit1
            x1 = x[ia1] + u1 * (x[ib1] - x[ia1])
        return x1 - x0
    d = stop_between(100, 0)
    if d is not None:
        res["brake100_m"] = d
    d = stop_between(200, 0)
    if d is not None:
        res["brake200_m"] = d
    d = stop_between(300, 100)
    if d is not None:
        res["brake300_100_m"] = d
    d = stop_between(300, 0)
    if d is not None:
        res["brake300_0_m"] = d
    d = stop_between(200, 100)
    if d is not None:
        res["brake200_100_m"] = d
    hit300 = _crossing_indices(stop, speed, 300.0 / 3.6, False)
    if hit300:
        ia, ib, u = hit300
        x300 = x[ia] + u * (x[ib] - x[ia])
        hit200 = _crossing_indices(stop, x, x300 + 200.0, True)
        if hit200:
            ia2, ib2, u2 = hit200
            res["at200m_kph"] = (speed[ia2] + u2 * (speed[ib2] - speed[ia2])) * 3.6
    if stop:
        res["brake_start_kph"] = speed[stop[0]] * 3.6
    yname, y = col(cap, "y")
    if y is not None:
        vals = [abs(y[i] - y[start]) for i in range(n) if _finite(y[i]) and _finite(y[start])]
        res["drift_m"] = max(vals) if vals else None
    yname, yaw = col(cap, "yaw_rate_dps")
    if yaw is not None:
        vals = [abs(v) for v in yaw if _finite(v)]
        res["yaw_dps"] = max(vals) if vals else None
    # stop monotonicity
    max_inc = 0.0
    for ia, ib in zip(stop, stop[1:]):
        if _finite(speed[ia]) and _finite(speed[ib]):
            max_inc = max(max_inc, speed[ib] - speed[ia])
    res["stop_max_speed_increase_mps"] = max_inc
    return res


# ---------------------------------------------------------------------------
# Capture evaluation
# ---------------------------------------------------------------------------

def _series_missing(cap, names):
    return not any(n in cap["cols"] for n in names)


def evaluate_capture(b, cap, cfg, src, log_info):
    t = b.targets
    n = min([len(s) for s in cap["cols"].values()], default=0) if cap["cols"] else cap["rows"]
    name_base = Path(cap["path"]).name
    node = str(cap["path"])
    summary = {
        "path": node, "file": name_base, "rows": cap["rows"], "columns": cap["columns"],
        "kind": cap.get("role", cap["kind"]), "config": dict(cfg), "config_source": dict(src),
        "metrics": {}, "straight": None, "physics_mode": cfg.get("physics_mode"),
    }
    b.capture_summaries.append(summary)
    b.sources.append({"kind": "capture", "path": node, "rows": cap["rows"], "columns": cap["columns"]})
    b.cover("capture")
    b.gate("capture_loaded", cap["rows"] > 1 and cap["columns"] > 0,
           f"rows={cap['rows']} cols={cap['columns']}", category="capture")
    b.gate("capture_finite_values", cap["invalid"] == 0 and cap["bad_rows"] == 0,
           f"invalid={cap['invalid']} bad_rows={cap['bad_rows']}", category="capture")
    if n <= 1:
        return summary
    tname, times = time_series(cap)
    if times is None:
        b.gate("capture_time_column", False, "time_s not logged", category="capture")
        return summary
    tname, dt = dt_series(cap, n)
    sname, speed, speed_from_kph = speed_series(cap)
    _, throttle = col(cap, "throttle")
    _, brake = col(cap, "brake")
    steer_name, steer = col(cap, "steer_deg")
    yaw_rate_name, yaw_rate_dps = col(cap, "yaw_rate_dps")
    body_slip_name, body_slip_deg = col(cap, "body_slip_deg")
    yaw_target_name, yaw_target = agg(cap, "yaw_target")
    yaw_error_name, yaw_error = agg(cap, "yaw_error")
    sideslip_name, sideslip = agg(cap, "sideslip")

    def brake_input(i):
        if brake is not None and i < len(brake) and _finite(brake[i]):
            return brake[i]
        return 0.0

    # --- Step 3 telemetry contract check --------------------------------
    contract = {
        "wheel_omega": any(wheel(cap, w, "omega")[1] is not None for w in WHEELS),
        "lockup_flags": any(wheel(cap, w, "lockup")[1] is not None for w in WHEELS) or has_series(cap, "locked"),
        "spin_flags": any(wheel(cap, w, "wheelspin")[1] is not None for w in WHEELS),
        "tc_cut_per_wheel": all(wheel(cap, w, "tc_cut")[1] is not None for w in WHEELS) or has_series(cap, "tc_cut"),
        "drive_cut_per_wheel": all(wheel(cap, w, "drive_cut")[1] is not None for w in WHEELS),
        "esc_brake_delta": any(wheel(cap, w, "esc_brake")[1] is not None for w in WHEELS),
        "tv_brake_delta": any(wheel(cap, w, "tv_brake")[1] is not None for w in WHEELS),
        "abs_mode": has_series(cap, "abs_mode") or has_series(cap, "abs_enabled"),
        "abs_target": any(wheel(cap, w, "abs_target")[1] is not None for w in WHEELS),
        "abs_duty": any(wheel(cap, w, "abs_duty")[1] is not None for w in WHEELS),
        "launch_stage": has_series(cap, "launch_stage"),
        "launch_active": has_series(cap, "launch_active"),
        "ebd_delta": has_series(cap, "ebd_front_delta") or any(wheel(cap, w, "ebd_delta")[1] is not None for w in WHEELS),
        "surface_fraction": any(wheel(cap, w, "surface_wet")[1] is not None or
                                wheel(cap, w, "surface_kerb")[1] is not None for w in WHEELS),
        "surface_mu": any(wheel(cap, w, "surface_mu")[1] is not None for w in WHEELS),
        "hud_flags": any(has_series(cap, key) for key in ("hud_abs", "hud_tc", "hud_esc", "hud_launch", "hud_flags")),
        "config_levels": any(k in src for k in ("abs", "ebd", "tc", "esc", "vector", "launch")),
    }
    missing_contract = [k for k, ok in contract.items() if not ok]
    b.gate("step3_telemetry_contract", not missing_contract,
           ("all Step 3 field groups logged" if not missing_contract
            else "missing/not logged: " + ",".join(missing_contract)),
           category="telemetry_contract", logged=not missing_contract)

    # --- Force / energy / telemetry identities ---------------------------
    _, drive_n = col(cap, "drive_N")
    _, brake_n = col(cap, "brake_N")
    _, rolling_n = col(cap, "rolling_N")
    wheel_fx = [wheel(cap, w, "fx") for w in WHEELS]
    wheel_fy = [wheel(cap, w, "fy") for w in WHEELS]
    wheel_grip = [wheel(cap, w, "grip") for w in WHEELS]
    wheel_load = [wheel(cap, w, "load") for w in WHEELS]
    if drive_n is not None and brake_n is not None and rolling_n is not None and all(s is not None for _, s in wheel_fx):
        max_res = 0.0
        for i in range(n):
            try:
                sfx = sum(wheel_fx[k][1][i] for k in range(4))
                res = abs(drive_n[i] - brake_n[i] - rolling_n[i] - sfx)
            except (IndexError, TypeError):
                continue
            if _finite(res):
                max_res = max(max_res, res)
        b.gate("force_identity", max_res <= t["force_identity_n"],
               f"max|drive-brake-rolling-sumFx|={max_res:.5f} N (tol {t['force_identity_n']})",
               category="identity")
    else:
        b.gate("force_identity", True, "drive_N/brake_N/rolling_N/{w}_fx_N not logged",
               category="identity", logged=False)
    _, dc_kw = col(cap, "dc_kW")
    _, drive_kw = col(cap, "drive_kW")
    _, regen_kw = col(cap, "regen_kW")
    if t.get("is_ice_vehicle"):
        b.gate("battery_energy_identity", True, "ICE vehicle (GT3 V10) has no EV battery bus; not applicable",
               category="identity", applicable=False)
    elif dc_kw is not None and drive_kw is not None and regen_kw is not None:
        max_res = 0.0
        for i in range(n):
            if all(_finite(x[i]) for x in (dc_kw, drive_kw, regen_kw)):
                if dc_kw[i] == 0.0 and drive_kw[i] == 0.0 and regen_kw[i] == 0.0:
                    continue  # row-0 initialisation sample (all-zero battery bus)
                res = abs(dc_kw[i] - 2.0 - drive_kw[i] / (0.97 * 0.928) + 0.8 * regen_kw[i])
                max_res = max(max_res, res)
        b.gate("battery_energy_identity", max_res <= t["battery_identity_kw"],
               f"max residual={max_res:.5f} kW (tol {t['battery_identity_kw']})",
               category="identity")
        max_regen = max((v for v in regen_kw if _finite(v)), default=0.0)
        b.gate("regen_power_cap", max_regen <= t["regen_power_cap_kw"],
               f"max regen_kW={max_regen:.3f}", category="identity")
        if has_series(cap, "tc_cut") or True:
            _, regen_n = col(cap, "regen_N")
            if regen_n is not None and brake_n is not None:
                bad = sum(1 for i in range(n)
                          if _finite(regen_n[i]) and _finite(brake_n[i]) and regen_n[i] > brake_n[i] + 0.1)
                b.gate("regen_brake_share", bad == 0, f"samples regen_N>brake_N: {bad}",
                       category="identity")
    else:
        b.gate("battery_energy_identity", True, "dc_kW/drive_kW/regen_kW not logged",
               category="identity", logged=False)
    if all(s is not None for _, s in wheel_fx) and all(s is not None for _, s in wheel_fy) and all(s is not None for _, s in wheel_grip):
        worst = 0.0
        bad = 0
        for i in range(n):
            for k in range(4):
                fx = wheel_fx[k][1][i]
                fy = wheel_fy[k][1][i]
                grip = wheel_grip[k][1][i]
                if _finite(fx) and _finite(fy) and _finite(grip):
                    over = math.hypot(fx, fy) - grip
                    worst = max(worst, over)
                    allowed = t["grip_overshoot_n"] + t["grip_overshoot_frac"] * max(0.0, grip)
                    if over > allowed:
                        bad += 1
        b.gate("grip_circle", bad == 0,
               f"max overshoot={worst:.4f} N, violations={bad} "
               f"(tol {t['grip_overshoot_n']} N + {t['grip_overshoot_frac']:.0%} grip)",
               category="identity")
    else:
        b.gate("grip_circle", True, "{w}_fx_N/{w}_fy_N/{w}_grip_N not logged",
               category="identity", logged=False)

    # --- Loop ledger checks ---------------------------------------------
    any_loop = any(key in cap["cols"] for key in ("loop_normal_n", "loop_gravity_n", "loop_tire_fx_n",
                                                   "loop_force_lag_frames", "loop_clamped"))
    if any_loop:
        total_load = None
        if all(s is not None for _, s in wheel_load):
            total_load = [sum(wheel_load[k][1][i] for k in range(4)) for i in range(n)]
        _, loop_normal = col(cap, "loop_normal_N")
        _, loop_gravity = col(cap, "loop_gravity_N")
        mask = []
        for i in range(n):
            tl = total_load[i] if total_load is not None else 0.0
            gv = loop_gravity[i] if loop_gravity is not None else 0.0
            if _finite(tl) and _finite(gv) and (tl > 1.0 or gv > 1.0):
                mask.append(i)
        if not mask:
            mask = list(range(n))
        W = t["mass_kg"] * t["gravity"]
        if loop_normal is not None and total_load is not None:
            res = [abs(loop_normal[i] - total_load[i]) for i in mask
                   if _finite(loop_normal[i]) and _finite(total_load[i])]
            p99 = _percentile(res, 99) or 0.0
            mx = max(res) if res else 0.0
            b.gate("loop_normal_ledger",
                   p99 <= W * t["loop_normal_p99_frac_weight"] and mx <= W * t["loop_normal_max_frac_weight"],
                   f"p99={p99:.2f} N max={mx:.2f} N (p99<=1%W, max<=5%W)", category="identity")
        if loop_gravity is not None:
            gvals = [loop_gravity[i] for i in mask if _finite(loop_gravity[i]) and abs(loop_gravity[i]) > 1.0]
            if gvals:
                med = sorted(gvals)[len(gvals) // 2]
                spread = max(abs(v - med) for v in gvals)
                implied = med / t["mass_kg"]
                b.gate("loop_gravity_ledger",
                       spread <= t["loop_gravity_spread_n"] and t["ledger_gravity_lo"] <= implied <= t["ledger_gravity_hi"],
                       f"median={med:.2f} N g={implied:.4f} spread={spread:.4f} N", category="identity")
        _, loop_ad = col(cap, "loop_aero_down_N")
        _, af = col(cap, "aero_front_N")
        _, ar = col(cap, "aero_rear_N")
        _, lag_series = col(cap, "loop_force_lag_frames")
        if loop_ad is not None and af is not None and ar is not None:
            mx = 0.0
            prev_endpoint = None
            for i in mask:
                if all(_finite(x[i]) for x in (loop_ad, af, ar)):
                    endpoint = af[i] + ar[i]
                    lag_val = lag_series[i] if lag_series is not None and _finite(lag_series[i]) else None
                    # Scheduled rows carry Step 1's documented one-frame force
                    # lag; skip transition rows where the endpoint downforce
                    # changed by more than the residual tolerance (merged-main
                    # braking-aero deploy/retract has the same convention as
                    # ContactCostReport/ContactSweepBench).
                    if not (lag_val is not None and lag_val >= 1 and prev_endpoint is not None
                            and abs(endpoint - prev_endpoint) > t["loop_aero_abs_n"]):
                        mx = max(mx, abs(loop_ad[i] - endpoint))
                    prev_endpoint = endpoint
            b.gate("loop_aero_down_ledger", mx <= t["loop_aero_abs_n"],
                   f"max residual={mx:.3f} N", category="identity")
        _, loop_drag = col(cap, "loop_aero_drag_N")
        _, aero_drag = col(cap, "aero_drag_N")
        if loop_drag is not None and aero_drag is not None:
            mx = max((abs(loop_drag[i] - aero_drag[i]) for i in mask
                      if _finite(loop_drag[i]) and _finite(aero_drag[i])), default=0.0)
            b.gate("loop_aero_drag_ledger", mx <= t["loop_aero_abs_n"],
                   f"max residual={mx:.3f} N", category="identity")
        _, loop_fx = col(cap, "loop_tire_fx_N")
        if loop_fx is not None and all(s is not None for _, s in wheel_fx):
            res = []
            prev_sum = None
            tol = W * t["loop_tire_p99_frac_weight"]
            for i in mask:
                if not all(_finite(wheel_fx[k][1][i]) for k in range(4)):
                    continue
                total = sum(wheel_fx[k][1][i] for k in range(4))
                lag_val = lag_series[i] if lag_series is not None and _finite(lag_series[i]) else None
                if not (lag_val is not None and lag_val >= 1 and prev_sum is not None
                        and abs(total - prev_sum) > tol):
                    res.append(abs(loop_fx[i] - total))
                prev_sum = total
            p99 = _percentile(res, 99) or 0.0
            mx = max(res) if res else 0.0
            b.gate("loop_tire_fx_ledger",
                   p99 <= W * t["loop_tire_p99_frac_weight"] and mx <= W * t["loop_tire_max_frac_weight"],
                   f"p99={p99:.2f} N max={mx:.2f} N", category="identity")
        _, loop_fy = col(cap, "loop_tire_fy_N")
        if loop_fy is not None and all(s is not None for _, s in wheel_fy):
            res = []
            prev_sum = None
            tol = W * t["loop_tire_p99_frac_weight"]
            for i in mask:
                if not all(_finite(wheel_fy[k][1][i]) for k in range(4)):
                    continue
                total = sum(wheel_fy[k][1][i] for k in range(4))
                lag_val = lag_series[i] if lag_series is not None and _finite(lag_series[i]) else None
                if not (lag_val is not None and lag_val >= 1 and prev_sum is not None
                        and abs(total - prev_sum) > tol):
                    res.append(abs(loop_fy[i] - total))
                prev_sum = total
            p99 = _percentile(res, 99) or 0.0
            mx = max(res) if res else 0.0
            b.gate("loop_tire_fy_ledger",
                   p99 <= W * t["loop_tire_p99_frac_weight"] and mx <= W * t["loop_tire_max_frac_weight"],
                   f"p99={p99:.2f} N max={mx:.2f} N", category="identity")
        _, clamped = col(cap, "loop_clamped")
        if clamped is not None:
            bad = sum(1 for v in clamped if _finite(v) and v != 0)
            b.gate("loop_clamped", bad == 0, f"clamped rows={bad}", category="identity")
        _, lag = col(cap, "loop_force_lag_frames")
        if lag is not None:
            mx = max((v for v in lag if _finite(v)), default=0.0)
            b.gate("loop_force_lag", mx <= t["loop_force_lag_max_frames"],
                   f"max lag={mx}", category="identity")

    # --- Straight-line baseline gates ------------------------------------
    straight = measure_straight(cap)
    summary["straight"] = straight
    if straight is not None:
        metrics_txt = ", ".join(f"{k}={v:.5f}" if isinstance(v, float) else f"{k}={v}"
                                for k, v in straight.items() if k in (
                                    "to100_s", "to200_s", "to300_s", "time400_s", "trap400_kph",
                                    "peak_kph", "brake100_m", "brake200_m", "brake300_100_m",
                                    "brake300_0_m"))
        b.info_check("straight_metrics", metrics_txt)
        if b.gates_mode != "none":
            mode = cfg.get("physics_mode")
            if mode == 0:
                baseline, tol = COMPAT_BASELINE, COMPAT_TOLERANCE
                tag = "compat"
            else:
                baseline, tol = ACTIVE_BASELINE, ACTIVE_TOLERANCE
                tag = "active"
            if b.gates_mode == "default" and b.info.get("baseline_override"):
                pass
            if b.info.get("baseline_override") and mode != 0:
                baseline, tol = b.info["baseline_override"]
            for key, ref in baseline.items():
                if straight.get(key) is None:
                    continue
                limit = tol.get(key)
                if limit is None:
                    continue
                delta = straight[key] - ref
                b.gate(f"straight_baseline:{key}", abs(delta) <= limit,
                       f"{tag} measured={straight[key]:.5f} ref={ref:.5f} delta={delta:+.5f} tol={limit}",
                       category="straight")
            if mode != 0:
                b.gate("straight_stop_300_100_gate",
                       t["brake300_100_m_min"] <= (straight.get("brake300_100_m") or 1e9) <= t["brake300_100_m_max"],
                       f"300->100={straight.get('brake300_100_m')}", category="straight")
                b.gate("straight_stop_300_0_gate",
                       (straight.get("brake300_0_m") or 1e9) <= t["brake300_0_m_max"],
                       f"300->0={straight.get('brake300_0_m')}", category="straight")
                b.gate("straight_stop_200_0_gate",
                       t["brake200_0_m_min"] <= (straight.get("brake200_m") or 0.0) <= t["brake200_0_m_max"],
                       f"200->0={straight.get('brake200_m')}", category="straight")
                b.gate("straight_stop_100_0_gate",
                       t["brake100_0_m_min"] <= (straight.get("brake100_m") or 0.0) <= t["brake100_0_m_max"],
                       f"100->0={straight.get('brake100_m')}", category="straight")
        max_inc = straight.get("stop_max_speed_increase_mps", 0.0)
        b.gate("straight_stop_monotonic", max_inc <= t["straight_stop_monotonic_tol_mps"],
               f"max speed increase during stop={max_inc:.4f} m/s", category="straight")
        b.cover("straight")
    else:
        b.gate("straight_metrics", True, "not a standing-start straight capture (no full stop); not applicable",
               category="straight", applicable=False)

    # --- Common masks ----------------------------------------------------
    has_brake_col = brake is not None
    braking_rows = [i for i in range(n) if brake_input(i) > 0.05]
    moving_rows = [i for i in range(n) if speed is not None and _finite(speed[i]) and abs(speed[i]) > 0.5]
    if not has_brake_col and has_series(cap, "brake_torque"):
        pass
    dry_surface = True
    surface_seen = False
    for w in WHEELS:
        for key in ("surface_kerb", "surface_grass", "surface_wet"):
            _, s = wheel(cap, w, key)
            if s is not None:
                surface_seen = True
                mx = max((v for v in s if _finite(v)), default=0.0)
                if mx > 0.15:
                    dry_surface = False
    if cfg.get("brake_mode") in ("wet",):
        dry_surface = False
    if not surface_seen and "brake_mode" not in src:
        dry_surface = True

    # --- Per-wheel slip vs brake/drive torque sanity ---------------------
    slip_series = {}
    slip_source = None
    for w in WHEELS:
        n1, s1 = wheel(cap, w, "omega_slip")
        n2, s2 = wheel(cap, w, "kappa")
        if s1 is not None:
            slip_series[w] = s1
            slip_source = "omega_slip_ratio"
        elif s2 is not None:
            slip_series[w] = s2
            slip_source = "kappa"
    if not slip_series:
        b.gate("slip_per_wheel", True, "per-wheel slip (kappa/relax_kappa/omega_slip_ratio) not logged",
               category="capture", logged=False)
    else:
        slip_min = 0.0
        slip_max = 0.0
        finite_ok = True
        for w, s in slip_series.items():
            for v in s[:n]:
                if not _finite(v):
                    finite_ok = False
                    continue
                slip_min = min(slip_min, v)
                slip_max = max(slip_max, v)
        b.gate("slip_bounds", finite_ok and abs(slip_min) <= t["slip_max_abs"] and abs(slip_max) <= t["slip_max_abs"],
               f"source={slip_source} min={slip_min:.4f} max={slip_max:.4f} finite={finite_ok}")
        thresholds = t["slip_sign_threshold"]
        if braking_rows and speed is not None:
            br = [i for i in braking_rows if _finite(speed[i]) and abs(speed[i]) > 2.0]
            if br:
                bad = 0
                for i in br:
                    if any(_finite(slip_series[w][i]) and slip_series[w][i] > thresholds for w in WHEELS):
                        bad += 1
                frac = bad / max(1, len(br))
                b.gate("slip_brake_sign", frac <= t["slip_sign_tol"],
                       f"braking samples with positive slip (> {thresholds})={bad}/{len(br)} ({frac:.3f})")
        if throttle is not None and speed is not None and brake is not None:
            acc = [i for i in range(n) if _finite(throttle[i]) and throttle[i] > 0.5 and brake_input(i) < 0.01
                   and _finite(speed[i]) and speed[i] > 2.0]
            if acc:
                bad = sum(1 for i in acc
                          if any(_finite(slip_series[w][i]) and slip_series[w][i] < -thresholds for w in WHEELS))
                frac = bad / max(1, len(acc))
                b.gate("slip_drive_sign", frac <= t["slip_sign_tol"],
                       f"acceleration samples with negative slip (< -{thresholds})={bad}/{len(acc)} ({frac:.3f})")
        # torque sanity + correlation
        torque_ok = True
        torque_detail = []
        brake_torque_cols = {w: wheel(cap, w, "brake_torque") for w in WHEELS}
        drive_torque_cols = {w: wheel(cap, w, "drive_torque") for w in WHEELS}
        if all(v[1] is not None for v in brake_torque_cols.values()):
            lo = min(min(v for v in s[:n] if _finite(v)) for _, s in brake_torque_cols.values())
            torque_ok = torque_ok and lo >= t["brake_torque_min_nm"]
            torque_detail.append(f"min brake_torque={lo:.2f} Nm")
        if all(v[1] is not None for v in drive_torque_cols.values()):
            lo = min(min(v for v in s[:n] if _finite(v)) for _, s in drive_torque_cols.values())
            torque_ok = torque_ok and lo >= t["drive_torque_min_nm"]
            torque_detail.append(f"min drive_torque={lo:.2f} Nm")
        if torque_detail:
            b.gate("slip_torque_bounds", torque_ok, "; ".join(torque_detail))
        # drive force/torque vs slip correlation on acceleration
        if throttle is not None and speed is not None and brake is not None:
            acc = [i for i in range(n) if _finite(throttle[i]) and throttle[i] > 0.5 and brake_input(i) < 0.01
                   and _finite(speed[i]) and speed[i] > 2.0]
            proxy_series = None
            if all(v[1] is not None for v in drive_torque_cols.values()):
                proxy_series = [sum(drive_torque_cols[w][1][i] for w in WHEELS) for i in range(n)]
            elif all(v[1] is not None for _, v in [(w, wheel(cap, w, "fx")) for w in WHEELS]):
                fxs = {w: wheel(cap, w, "fx")[1] for w in WHEELS}
                proxy_series = [sum(fxs[w][i] for w in WHEELS) for i in range(n)]
            if proxy_series is not None and len(acc) >= 10:
                xs = [proxy_series[i] for i in acc]
                ys = [sum(slip_series[w][i] for w in WHEELS) / 4.0 for i in acc]
                corr = _pearson(xs, ys)
                if corr is not None:
                    tc_cfg = cfg.get("tc")
                    if tc_cfg is not None and float(tc_cfg) <= 1e-6:
                        # TC off: high uncontrolled wheelspin is expected and
                        # its saturating slip is not linearly proportional to
                        # the speed-falling motor torque; physical wheel-DOF
                        # captures are checked by spin/slide telemetry instead.
                        b.info_check("slip_vs_drive_torque",
                                     f"TC off: uncontrolled wheelspin correlation={corr:.3f} "
                                     f"(n={len(acc)}); correlation gate skipped")
                    else:
                        b.gate("slip_vs_drive_torque",
                               corr >= t["slip_torque_corr_min"],
                               f"accel correlation slip vs drive proxy={corr:.3f} (n={len(acc)})",
                               logged=True)
                else:
                    b.info_check("slip_vs_drive_torque", f"not evaluable: low variance (n={len(acc)})")

    # --- ABS behaviour ---------------------------------------------------
    abs_agg_active = agg(cap, "abs_active")[1]
    abs_locked = agg(cap, "locked")[1]
    abs_mode_s = agg(cap, "abs_mode")[1]
    w_abs_active = {w: wheel(cap, w, "abs_active")[1] for w in WHEELS}
    w_abs_duty = {w: wheel(cap, w, "abs_duty")[1] for w in WHEELS}
    w_abs_cycles = {w: wheel(cap, w, "abs_cycles")[1] for w in WHEELS}
    w_abs_target = {w: wheel(cap, w, "abs_target")[1] for w in WHEELS}
    w_abs_slip = {w: wheel(cap, w, "abs_slip")[1] for w in WHEELS}
    w_abs_scale = {w: wheel(cap, w, "abs_scale")[1] for w in WHEELS}
    w_lockup = {w: wheel(cap, w, "lockup")[1] for w in WHEELS}
    w_omega = {w: wheel(cap, w, "omega")[1] for w in WHEELS}
    abs_cols_present = any(x is not None for x in [abs_agg_active, abs_locked, abs_mode_s] +
                           list(w_abs_active.values()) + list(w_abs_duty.values()) +
                           list(w_abs_cycles.values()))
    abs_cfg = cfg.get("abs")
    abs_evidence = braking_rows or [i for i in range(n) if any(
        w_abs_active.get(w) is not None and _finite(w_abs_active[w][i]) and w_abs_active[w][i] > 0.5 for w in WHEELS)]
    abs_summary = {}
    if not abs_cols_present and all(x is None for x in list(w_lockup.values()) + list(w_omega.values())):
        b.gate("abs_behavior", True, "ABS columns (abs_active/locked/omega/abs_*) not logged",
               category="abs_on", logged=False)
    elif not abs_evidence:
        b.gate("abs_behavior", True, "no braking samples or ABS telemetry not applicable",
               category="abs_on", applicable=False)
    else:
        b_idx = [i for i in abs_evidence if i < n]
        active_any = False
        for i in b_idx:
            if abs_agg_active is not None and _finite(abs_agg_active[i]) and abs_agg_active[i] > 0.5:
                active_any = True
                break
            if any(w_abs_active.get(w) is not None and _finite(w_abs_active[w][i]) and w_abs_active[w][i] > 0.5 for w in WHEELS):
                active_any = True
                break
            if any(w_abs_duty.get(w) is not None and _finite(w_abs_duty[w][i]) and w_abs_duty[w][i] > 0.05 for w in WHEELS):
                active_any = True
                break
            if any(w_abs_cycles.get(w) is not None and _finite(w_abs_cycles[w][i]) and w_abs_cycles[w][i] > 0.5 for w in WHEELS):
                active_any = True
                break
        lock_flag_rows = []
        omega_lock_rows = []
        max_abs_slip = 0.0
        for i in b_idx:
            flagged = False
            if abs_locked is not None and _finite(abs_locked[i]) and abs_locked[i] > 0.5:
                flagged = True
            if any(w_lockup.get(w) is not None and _finite(w_lockup[w][i]) and w_lockup[w][i] > 0.5 for w in WHEELS):
                flagged = True
            if flagged:
                lock_flag_rows.append(i)
            if speed is not None and _finite(speed[i]) and abs(speed[i]) > 2.0:
                omega_flagged = False
                for w in WHEELS:
                    om = w_omega.get(w)
                    if om is not None and _finite(om[i]):
                        ratio = abs(om[i]) * t["wheel_radius_m"] / max(abs(speed[i]), 0.1)
                        if ratio < 0.20:
                            omega_flagged = True
                        break
                if omega_flagged:
                    omega_lock_rows.append(i)
            for w in WHEELS:
                s = slip_series.get(w)
                if s is not None and _finite(s[i]):
                    max_abs_slip = max(max_abs_slip, abs(s[i]))
        nbr = max(1, len(b_idx))
        lock_frac = len(lock_flag_rows) / nbr
        omega_frac = len(omega_lock_rows) / nbr
        has_lock_evidence = abs_locked is not None or any(v is not None for v in w_lockup.values())
        has_omega_evidence = any(v is not None for v in w_omega.values())
        has_slip_evidence = bool(slip_series)
        abs_summary = {
            "active_observed": active_any, "lock_flag_rows": len(lock_flag_rows),
            "lock_flag_frac": lock_frac, "omega_lock_rows": len(omega_lock_rows),
            "omega_lock_frac": omega_frac, "max_abs_slip": max_abs_slip,
            "braking_rows": len(b_idx),
        }
        # per-wheel range checks (always when columns present)
        range_ok = True
        range_notes = []
        for w in WHEELS:
            for label, s, lo, hi in (
                ("abs_target", w_abs_target.get(w), t["abs_target_min"], t["abs_target_max"]),
                ("abs_duty", w_abs_duty.get(w), t["abs_duty_min"], t["abs_duty_max"]),
                ("abs_scale", w_abs_scale.get(w), t["abs_scale_min"], t["abs_scale_max"]),
            ):
                if s is not None:
                    vals = [v for v in s[:n] if _finite(v)]
                    if vals and (min(vals) < lo - 1e-6 or max(vals) > hi + 1e-6):
                        range_ok = False
                        range_notes.append(f"{w}_{label}={min(vals):.4f}..{max(vals):.4f}")
            cyc = w_abs_cycles.get(w)
            if cyc is not None:
                prev = None
                for v in cyc[:n]:
                    if not _finite(v):
                        range_ok = False
                        break
                    if v < 0:
                        range_ok = False
                        range_notes.append(f"{w}_abs_cycles<0")
                    if prev is not None and v < prev - 1e-6:
                        range_ok = False
                        range_notes.append(f"{w}_abs_cycles decreased")
                    prev = v
            for label, s in (("abs_active", w_abs_active.get(w)), ("lockup", w_lockup.get(w))):
                if s is not None:
                    vals = [v for v in s[:n] if _finite(v)]
                    if vals and any(abs(v) > 1.5 for v in vals):
                        range_ok = False
                        range_notes.append(f"{w}_{label} non-binary")
        if abs_mode_s is not None:
            vals = [v for v in abs_mode_s[:n] if _finite(v)]
            if vals and any(not any(abs(v - k) < 1e-6 for k in (0, 1)) for v in vals):
                range_ok = False
                range_notes.append("abs_mode not 0/1")
        if range_notes:
            b.gate("abs_per_wheel_ranges", range_ok, "; ".join(range_notes))
        if abs_cfg is True:
            if abs_cols_present:
                b.gate("abs_enabled_active_observed", active_any,
                       f"active observed={active_any} braking_rows={len(b_idx)} cycles/duty present",
                       category="abs_on")
            else:
                b.gate("abs_enabled_active_observed", True, "ABS active columns not logged",
                       category="abs_on", logged=False)
            if dry_surface:
                if has_lock_evidence or has_omega_evidence:
                    parts = []
                    ok = True
                    if has_lock_evidence:
                        parts.append(f"locked_flag_frac={lock_frac:.5f} ({len(lock_flag_rows)}/{len(b_idx)})")
                        ok = ok and lock_frac <= t["max_abs_lock_frac"]
                    if has_omega_evidence:
                        parts.append(f"omega_lock_frac={omega_frac:.5f} ({len(omega_lock_rows)}/{len(b_idx)})")
                        ok = ok and omega_frac <= t["max_abs_lock_frac"]
                    b.gate("abs_enabled_no_lockup", ok, "; ".join(parts), category="abs_on")
                else:
                    b.gate("abs_enabled_no_lockup", True,
                           "lockup flags and wheel omega not logged (cannot prove no lockup)",
                           category="abs_on", logged=False)
            else:
                b.gate("abs_enabled_no_lockup", True, "surface not dry (wet/kerb fraction present or wet mode); dry lockup gate not applied",
                       category="abs_on", applicable=False)
            if abs_mode_s is not None:
                vals = [v for v in abs_mode_s[:n] if _finite(v)]
                b.gate("abs_mode_consistency", all(abs(v - 1.0) < 1e-6 for v in vals) if vals else True,
                       f"abs_mode values={sorted(set(vals))}" if vals else "abs_mode not logged",
                       category="abs_on", logged=bool(vals))
        elif abs_cfg is False:
            if abs_cols_present:
                b.gate("abs_off_no_abs_active", not active_any,
                       f"ABS active observed={active_any} during braking (must be 0 when disabled)",
                       category="abs_off")
            lock_ok = (len(lock_flag_rows) > 0) or (len(omega_lock_rows) > 0) or (max_abs_slip > t["abs_off_lock_slip"])
            if has_lock_evidence or has_omega_evidence or has_slip_evidence:
                b.gate("abs_off_lockup_observable", lock_ok,
                       f"locked_flag={len(lock_flag_rows)} omega_lock={len(omega_lock_rows)} "
                       f"max_abs_slip={max_abs_slip:.3f} (threshold {t['abs_off_lock_slip']})",
                       category="abs_off")
            else:
                b.gate("abs_off_lockup_observable", True,
                       "lockup flags, wheel omega and slip not logged", category="abs_off", logged=False)
            if abs_mode_s is not None:
                vals = [v for v in abs_mode_s[:n] if _finite(v)]
                b.gate("abs_off_mode_consistency", all(abs(v - 0.0) < 1e-6 for v in vals) if vals else True,
                       f"abs_mode values={sorted(set(vals))}" if vals else "abs_mode not logged",
                       category="abs_off", logged=bool(vals))
        else:
            b.gate("abs_mode_evidence", True,
                   "ABS enabled/disabled config not logged; behaviour not classified",
                   category="abs_on", logged=False)
            if active_any and (has_lock_evidence or has_omega_evidence) and dry_surface:
                ok = lock_frac <= t["max_abs_lock_frac"] and omega_frac <= t["max_abs_lock_frac"]
                b.gate("abs_emergent_no_lockup", ok,
                       f"abs active observed; locked_flag={len(lock_flag_rows)} omega_lock={len(omega_lock_rows)}",
                       category="abs_on")
    summary["metrics"]["abs"] = abs_summary

    # --- EBD behaviour ---------------------------------------------------
    ebd_share_name, ebd_share = agg(cap, "ebd_share")
    ebd_base_name, ebd_base_col = agg(cap, "ebd_base_share")
    ebd_front_delta_name, ebd_front_delta = agg(cap, "ebd_front_delta")
    ebd_rear_delta_name, ebd_rear_delta = agg(cap, "ebd_rear_delta")
    w_ebd_delta = {w: wheel(cap, w, "ebd_delta") for w in WHEELS}
    ebd_cfg = cfg.get("ebd")
    base_share = t["ebd_base_share"]
    if ebd_base_col is not None:
        vals = [v for v in ebd_base_col if _finite(v)]
        if vals:
            base_share = vals[0]
    ebd_summary = {}
    if ebd_share is None and ebd_front_delta is None and ebd_rear_delta is None and all(v[1] is None for v in w_ebd_delta.values()):
        b.gate("ebd_share", True, "EBD share/delta columns not logged", category="ebd", logged=False)
    else:
        if ebd_share is not None:
            vals = [v for v in ebd_share[:n] if _finite(v)]
            if vals:
                smin, smax = min(vals), max(vals)
                ebd_summary.update({"share_min": smin, "share_max": smax, "share_mean": sum(vals) / len(vals),
                                    "base_share": base_share, "enabled": ebd_cfg})
                if ebd_cfg is False:
                    dev = max(abs(v - base_share) for v in vals)
                    b.gate("ebd_disabled_fixed_share", dev <= 1e-3,
                           f"share range={smin:.4f}..{smax:.4f} base={base_share:.4f} max deviation={dev:.5f}",
                           category="ebd")
                else:
                    ok_range = smin >= t["ebd_min_share"] - 1e-3 and smax <= t["ebd_max_share"] + 1e-3
                    b.gate("ebd_share_range", ok_range,
                           f"share range={smin:.4f}..{smax:.4f} allowed=[{t['ebd_min_share']},{t['ebd_max_share']}] "
                           f"base={base_share:.4f}",
                           category="ebd")
                # slew rate
                if dt is not None or times is not None:
                    worst_rate = 0.0
                    for i in range(1, min(n, len(ebd_share))):
                        a, bval_ = ebd_share[i - 1], ebd_share[i]
                        dv = None
                        if times is not None and i < len(times) and _finite(times[i - 1]) and _finite(times[i]):
                            dv = times[i] - times[i - 1]
                        if (dv is None or not (dv > 1e-6)) and dt is not None and i < len(dt):
                            dv = dt[i]
                        if _finite(a) and _finite(bval_) and _finite(dv) and dv > 1e-6:
                            worst_rate = max(worst_rate, abs(bval_ - a) / dv)
                    if ebd_cfg is not False:
                        b.gate("ebd_share_slew", worst_rate <= t["ebd_slew_per_s"] * 1.05 + 1e-3,
                               f"max rate={worst_rate:.4f}/s limit={t['ebd_slew_per_s']}/s",
                               category="ebd")
                else:
                    b.info_check("ebd_share_slew", "dt not logged")
            else:
                b.gate("ebd_share_range", True, "EBD share values not finite", category="ebd", logged=False)
        if ebd_front_delta is not None and ebd_rear_delta is not None:
            sum_err = max((abs(ebd_front_delta[i] + ebd_rear_delta[i]) for i in range(n)
                           if _finite(ebd_front_delta[i]) and _finite(ebd_rear_delta[i])), default=0.0)
            if ebd_cfg is False:
                mx = max((max(abs(ebd_front_delta[i]), abs(ebd_rear_delta[i])) for i in range(n)
                          if _finite(ebd_front_delta[i]) and _finite(ebd_rear_delta[i])), default=0.0)
                b.gate("ebd_disabled_zero_delta", mx <= t["ebd_delta_off_tol_nm"],
                       f"max |delta|={mx:.3f} Nm", category="ebd")
            b.gate("ebd_delta_sum_zero", sum_err <= t["ebd_delta_sum_tol_nm"],
                   f"max |front_delta+rear_delta|={sum_err:.3f} Nm", category="ebd")
            if ebd_share is not None:
                eligible = 0
                good = 0
                for i in range(n):
                    if not all(_finite(x[i]) for x in (ebd_share, ebd_front_delta, ebd_rear_delta)):
                        continue
                    dev = ebd_share[i] - base_share
                    if abs(dev) < 0.005:
                        continue
                    eligible += 1
                    if (dev > 0 and ebd_front_delta[i] >= -1e-6 and ebd_rear_delta[i] <= 1e-6) or \
                       (dev < 0 and ebd_front_delta[i] <= 1e-6 and ebd_rear_delta[i] >= -1e-6):
                        good += 1
                if eligible:
                    frac = good / eligible
                    b.gate("ebd_delta_sign", frac >= 0.95,
                           f"sign agreement={frac:.3f} ({good}/{eligible})", category="ebd")
        if all(v[1] is not None for v in w_ebd_delta.values()) and ebd_front_delta is not None and ebd_rear_delta is not None:
            fsum = [w_ebd_delta["fl"][1][i] + w_ebd_delta["fr"][1][i] for i in range(n)]
            rsum = [w_ebd_delta["rl"][1][i] + w_ebd_delta["rr"][1][i] for i in range(n)]
            err = max(max(abs(fsum[i] - ebd_front_delta[i]), abs(rsum[i] - ebd_rear_delta[i])) for i in range(n)
                      if _finite(fsum[i]) and _finite(rsum[i])) if n else 0.0
            b.gate("ebd_per_wheel_delta_sum", err <= t["ebd_delta_sum_tol_nm"],
                   f"max axle delta mismatch={err:.3f} Nm", category="ebd")
        elif any(v[1] is not None for v in w_ebd_delta.values()):
            b.info_check("ebd_per_wheel_delta_sum", "per-wheel EBD deltas logged without axle aggregates (not gated)")
    summary["metrics"]["ebd"] = ebd_summary

    # --- Traction control -------------------------------------------------
    tc_cut_name, tc_cut = agg(cap, "tc_cut")
    tc_drive_cut_name, tc_drive_cut = agg(cap, "tc_drive_cut")
    tc_active_name, tc_active = agg(cap, "tc_active")
    tc_level_col_name, tc_level_col = _level_series(cap, AGG_ALIASES["tc_level"])
    w_tc_cut = {w: wheel(cap, w, "tc_cut") for w in WHEELS}
    w_drive_cut = {w: wheel(cap, w, "drive_cut") for w in WHEELS}
    w_wheelspin = {w: wheel(cap, w, "wheelspin") for w in WHEELS}
    tc_cfg = cfg.get("tc")
    tc_summary = {}
    tc_cols_present = tc_cut is not None or tc_drive_cut is not None or tc_active is not None or \
        any(v[1] is not None for v in w_tc_cut.values()) or any(v[1] is not None for v in w_drive_cut.values())
    if not tc_cols_present:
        b.gate("tc_behavior", True, "TC cut/active columns not logged", category="tc", logged=False)
    else:
        tc_vals = []
        for s in [tc_cut, tc_drive_cut] + [v[1] for v in w_tc_cut.values()] + [v[1] for v in w_drive_cut.values()]:
            if s is not None:
                tc_vals.extend(v for v in s[:n] if _finite(v))
        tmax = max(tc_vals) if tc_vals else 0.0
        tmin = min(tc_vals) if tc_vals else 0.0
        bounds_ok = tmin >= -1e-6 and tmax <= t["max_tc_cut"] + 1e-6
        b.gate("tc_cut_bounds", bounds_ok,
               f"range={tmin:.4f}..{tmax:.4f} allowed=[0,{t['max_tc_cut']}]", category="tc")
        tc_summary["max_cut"] = tmax
        tc_summary["mean_cut"] = _mean(tc_vals) or 0.0
        if tc_active is not None and tc_cut is not None:
            mism = 0
            total = 0
            for i in range(n):
                if _finite(tc_active[i]) and _finite(tc_cut[i]):
                    total += 1
                    active = tc_active[i] > 0.5
                    expect = tc_cut[i] > 0.001
                    if active != expect and abs(tc_cut[i] - 0.001) > 0.002:
                        mism += 1
            frac = mism / max(1, total)
            b.gate("tc_active_flag_consistency", frac <= 0.01,
                   f"mismatches={mism}/{total} ({frac:.4f})", category="tc")
            tc_summary["active_frac"] = sum(1 for v in tc_active[:n] if _finite(v) and v > 0.5) / max(1, n)
        if tc_active is not None:
            vals = [v for v in tc_active[:n] if _finite(v)]
            b.gate("tc_active_binary", all(abs(v) <= 1e-6 or abs(v - 1) <= 1e-6 for v in vals),
                   "tc_active values in {0,1}", category="tc")
        if tc_cfg is not None and float(tc_cfg) <= 1e-6:
            off_ok = tmax <= 0.001
            if tc_active is not None:
                off_ok = off_ok and all((not _finite(v)) or v <= 0.5 for v in tc_active[:n])
            b.gate("tc_off_neutral", off_ok, f"max cut={tmax:.5f} (must be 0 when TC level=0)", category="tc")
        # per-wheel distribution / aggregate consistency
        per_wheel_present = any(v[1] is not None for v in w_tc_cut.values()) or any(v[1] is not None for v in w_drive_cut.values())
        if per_wheel_present:
            if all(v[1] is not None for v in w_tc_cut.values()):
                pw_max = [max(w_tc_cut[w][1][i] for w in WHEELS) for i in range(n)]
                if tc_cut is not None:
                    err = max((abs(pw_max[i] - tc_cut[i]) for i in range(n)
                               if _finite(pw_max[i]) and _finite(tc_cut[i])), default=0.0)
                    b.gate("tc_aggregate_matches_wheels", err <= 0.01,
                           f"max |agg tc_cut - max wheel tc_cut|={err:.4f}", category="tc")
                shares = {}
                for w in WHEELS:
                    s = w_tc_cut[w][1]
                    tot = sum(v for v in s[:n] if _finite(v))
                    shares[w] = round(tot / max(1e-9, sum(max(0.0, v) for s2 in [w_tc_cut[x][1] for x in WHEELS] for v in s2[:n] if _finite(v))), 4)
                tc_summary["wheel_cut_shares"] = shares
                b.gate("tc_per_wheel_distribution", tmax <= t["max_tc_cut"] + 1e-6,
                       f"per-wheel TC cut shares={shares} max={tmax:.4f}", category="tc")
                # rank relation with slip
                if slip_series and t["tc_cut_slip_rank_min"] >= 0:
                    eligible = 0
                    good = 0
                    for i in range(n):
                        cuts = []
                        slips = []
                        ok = True
                        for w in WHEELS:
                            cv = w_tc_cut[w][1][i]
                            sv = slip_series[w][i]
                            if not (_finite(cv) and _finite(sv)):
                                ok = False
                                break
                            cuts.append(cv)
                            slips.append(sv)
                        if not ok:
                            continue
                        if max(cuts) <= 0.01 or max(cuts) - min(cuts) <= 1e-4:
                            continue
                        eligible += 1
                        imax = max(range(4), key=lambda k: cuts[k])
                        others = [slips[k] for k in range(4) if k != imax]
                        if slips[imax] >= sum(others) / 3.0 - 1e-6:
                            good += 1
                    if eligible >= 5:
                        frac = good / eligible
                        b.gate("tc_cut_slip_rank", frac >= t["tc_cut_slip_rank_min"],
                               f"max-cut wheel has slip >= others' mean in {good}/{eligible} rows ({frac:.3f})",
                               category="tc")
                    else:
                        b.info_check("tc_cut_slip_rank", f"not evaluable (eligible rows={eligible})")
            if all(v[1] is not None for v in w_drive_cut.values()) and tc_drive_cut is not None:
                pw_max = [max(w_drive_cut[w][1][i] for w in WHEELS) for i in range(n)]
                err = max((abs(pw_max[i] - tc_drive_cut[i]) for i in range(n)
                           if _finite(pw_max[i]) and _finite(tc_drive_cut[i])), default=0.0)
                b.gate("tc_drive_cut_aggregate_matches_wheels", err <= 0.01,
                       f"max |agg drive_cut - max wheel drive_cut|={err:.4f}", category="tc")
            # spin flags vs cuts
            if any(v[1] is not None for v in w_wheelspin.values()) and throttle is not None and speed is not None:
                spin_rows = []
                for i in range(n):
                    if not (_finite(throttle[i]) and throttle[i] > 0.5 and brake_input(i) < 0.05):
                        continue
                    if speed is None or not _finite(speed[i]) or abs(speed[i]) < t["tc_min_speed_mps"]:
                        continue
                    if any(w_wheelspin[w][1] is not None and _finite(w_wheelspin[w][1][i]) and w_wheelspin[w][1][i] > 0.5 for w in WHEELS):
                        spin_rows.append(i)
                if spin_rows:
                    if tc_cfg is not None and float(tc_cfg) <= 1e-6:
                        bad = sum(1 for i in spin_rows
                                  if any((w_drive_cut[w][1] is not None and _finite(w_drive_cut[w][1][i]) and w_drive_cut[w][1][i] > 0.01)
                                         or (w_tc_cut[w][1] is not None and _finite(w_tc_cut[w][1][i]) and w_tc_cut[w][1][i] > 0.01)
                                         for w in WHEELS))
                        b.gate("tc_off_no_cut_on_spin", bad == 0, f"spin rows cut={bad}/{len(spin_rows)}",
                               category="tc")
                    else:
                        cut_count = 0
                        for i in spin_rows:
                            cut_any = False
                            for w in WHEELS:
                                spin = w_wheelspin[w][1]
                                if spin is not None and _finite(spin[i]) and spin[i] > 0.5:
                                    dc = w_drive_cut[w][1]
                                    tcw = w_tc_cut[w][1]
                                    if (dc is not None and _finite(dc[i]) and dc[i] > 0.01) or \
                                       (tcw is not None and _finite(tcw[i]) and tcw[i] > 0.01):
                                        cut_any = True
                            if cut_any:
                                cut_count += 1
                        frac = cut_count / len(spin_rows)
                        b.gate("tc_cuts_spinning_wheels", frac >= t["tc_spin_cut_frac_min"],
                               f"spin rows with per-wheel cut={cut_count}/{len(spin_rows)} ({frac:.3f})",
                               category="tc")
                else:
                    b.info_check("tc_cuts_spinning_wheels", "no wheelspin-flagged samples")
        else:
            b.info_check("tc_per_wheel_distribution", "per-wheel TC/drive cut columns not logged (aggregate only)")
    summary["metrics"]["tc"] = tc_summary

    # --- ESC / torque vectoring ------------------------------------------
    esc_yaw_name, esc_yaw = agg(cap, "esc_yaw")
    esc_active_name, esc_active = agg(cap, "esc_active")
    esc_max_yaw_name, esc_max_yaw_col = agg(cap, "esc_max_yaw")
    esc_min_speed_name, esc_min_speed_col = agg(cap, "esc_min_speed")
    w_esc_brake = {w: wheel(cap, w, "esc_brake") for w in WHEELS}
    esc_cfg = cfg.get("esc")
    esc_summary = {}
    esc_cols_present = esc_yaw is not None or esc_active is not None or \
        any(v[1] is not None for v in w_esc_brake.values()) or yaw_target is not None or yaw_error is not None
    if not esc_cols_present:
        b.gate("esc_behavior", True, "ESC yaw/active/delta columns not logged", category="esc", logged=False)
    else:
        esc_bound = t["esc_max_yaw_nm"]
        if esc_max_yaw_col is not None:
            vals = [v for v in esc_max_yaw_col if _finite(v) and v > 0]
            if vals:
                esc_bound = vals[0]
        if esc_yaw is not None:
            yvals = [v for v in esc_yaw[:n] if _finite(v)]
            max_abs_yaw = max((abs(v) for v in yvals), default=0.0)
            esc_summary["max_abs_yaw_nm"] = max_abs_yaw
            b.gate("esc_yaw_bounds", max_abs_yaw <= esc_bound * 1.001 + 1e-6,
                   f"max|yaw|={max_abs_yaw:.2f} Nm bound={esc_bound:.1f} Nm", category="esc")
            if esc_cfg is not None and float(esc_cfg) <= 1e-6:
                b.gate("esc_off_neutral", max_abs_yaw <= 0.001,
                       f"max|yaw|={max_abs_yaw:.4f} Nm (must be 0 when ESC level=0)", category="esc")
            if esc_active is not None:
                violations = 0
                active_count = 0
                for i in range(n):
                    a, y = esc_active[i], esc_yaw[i]
                    if not (_finite(a) and _finite(y)):
                        continue
                    if a > 0.5:
                        active_count += 1
                        if abs(y) < 0.5:
                            violations += 1
                    elif abs(y) > 2.0:
                        violations += 1
                esc_summary["active_samples"] = active_count
                b.gate("esc_active_flag_consistency", violations == 0,
                       f"active={active_count} strong_mismatches={violations}", category="esc")
            # speed gate
            if esc_active is not None and speed is not None:
                min_speed = esc_min_speed_col[0] if esc_min_speed_col is not None and any(_finite(v) for v in esc_min_speed_col) else 8.0
                threshold = min(min_speed * 0.95, t["esc_min_speed_mps"])
                bad_speed = sum(1 for i in range(n)
                                if _finite(esc_active[i]) and esc_active[i] > 0.5 and _finite(speed[i])
                                and abs(speed[i]) < threshold)
                if any(_finite(esc_active[i]) and esc_active[i] > 0.5 for i in range(n)):
                    b.gate("esc_speed_gate", bad_speed == 0,
                           f"active samples below {threshold:.2f} m/s: {bad_speed}", category="esc")
            # response proxy and sign proxy
            active_idx = []
            if esc_active is not None:
                active_idx = [i for i in range(n) if _finite(esc_active[i]) and esc_active[i] > 0.5]
            elif esc_yaw is not None:
                active_idx = [i for i in range(n) if _finite(esc_yaw[i]) and abs(esc_yaw[i]) > 1.0]
            if active_idx:
                # response proxy
                resp_available = False
                resp_max = 0.0
                resp_detail = []
                if yaw_rate_dps is not None:
                    resp_available = True
                    vals = [abs(yaw_rate_dps[i]) for i in active_idx if _finite(yaw_rate_dps[i])]
                    mx = max(vals, default=0.0)
                    resp_max = max(resp_max, mx)
                    resp_detail.append(f"max|yaw_rate|={mx:.3f} dps")
                if body_slip_deg is not None:
                    resp_available = True
                    vals = [abs(body_slip_deg[i]) for i in active_idx if _finite(body_slip_deg[i])]
                    mx = max(vals, default=0.0)
                    resp_max = max(resp_max, mx)
                    resp_detail.append(f"max|body_slip|={mx:.3f} deg")
                lat_g = None
                if yaw_rate_dps is not None and speed is not None:
                    resp_available = True
                    vals = []
                    for i in active_idx:
                        if _finite(yaw_rate_dps[i]) and _finite(speed[i]):
                            vals.append(abs(speed[i] * math.radians(yaw_rate_dps[i])) / 9.81)
                    lat_g = max(vals, default=0.0)
                    resp_detail.append(f"max_lat_g={lat_g:.3f}")
                if resp_available:
                    observable = (yaw_rate_dps is not None and max(abs(yaw_rate_dps[i]) for i in active_idx if _finite(yaw_rate_dps[i])) > t["esc_response_yaw_dps_min"]) or \
                        (body_slip_deg is not None and max(abs(body_slip_deg[i]) for i in active_idx if _finite(body_slip_deg[i])) > t["esc_response_sideslip_deg_min"]) or \
                        (lat_g is not None and lat_g > t["esc_response_lat_g_min"])
                    b.gate("esc_yaw_response_proxy", observable, "; ".join(resp_detail), category="esc")
                else:
                    b.gate("esc_yaw_response_proxy", True, "yaw_rate_dps/body_slip_deg not logged",
                           category="esc", logged=False)
                # sign agreement proxy
                proxy_error = None
                method = None
                if yaw_error is not None:
                    proxy_error = yaw_error
                    method = "logged yaw_error"
                elif yaw_target is not None and yaw_rate_dps is not None:
                    proxy_error = [yaw_target[i] - math.radians(yaw_rate_dps[i])
                                   if _finite(yaw_target[i]) and _finite(yaw_rate_dps[i]) else float("nan")
                                   for i in range(n)]
                    method = "yaw_target - yaw_rate"
                elif steer is not None and speed is not None and yaw_rate_dps is not None:
                    proxy_error = []
                    for i in range(n):
                        if _finite(steer[i]) and _finite(speed[i]) and _finite(yaw_rate_dps[i]):
                            v = max(0.0, abs(speed[i]))
                            srad = math.radians(max(-33.0, min(33.0, steer[i])))
                            target = v * math.tan(srad) / max(0.5, 3.0 + 0.0022 * v * v)
                            proxy_error.append(target - math.radians(yaw_rate_dps[i]))
                        else:
                            proxy_error.append(float("nan"))
                    method = "steer/speed yaw-rate target proxy"
                if esc_yaw is not None and proxy_error is not None:
                    eligible = 0
                    agree = 0
                    for i in active_idx:
                        if not _finite(esc_yaw[i]) or not _finite(proxy_error[i]):
                            continue
                        if abs(proxy_error[i]) <= t["esc_sign_deadband_rads"]:
                            continue
                        eligible += 1
                        if (esc_yaw[i] > 0) == (proxy_error[i] > 0):
                            agree += 1
                    if eligible >= 3:
                        frac = agree / eligible
                        b.gate("esc_yaw_moment_sign_proxy", frac >= t["esc_sign_agreement_min"],
                               f"method={method} agreement={agree}/{eligible} ({frac:.3f})", category="esc")
                    else:
                        b.gate("esc_yaw_moment_sign_proxy", True,
                               f"method={method} eligible={eligible} (not enough yaw-error samples)",
                               category="esc", logged=False)
                else:
                    b.gate("esc_yaw_moment_sign_proxy", True,
                           "yaw error/target/steer/yaw-rate proxy not logged", category="esc", logged=False)
            elif esc_cfg is not None and float(esc_cfg) > 0:
                b.info_check("esc_activity", "no ESC-active samples in this capture (no excitation inside deadband / straight line)")
        # per-wheel ESC brake deltas
        if any(v[1] is not None for v in w_esc_brake.values()):
            if all(v[1] is not None for v in w_esc_brake.values()):
                mx = 0.0
                for w in WHEELS:
                    s = w_esc_brake[w][1]
                    for v in s[:n]:
                        if _finite(v):
                            mx = max(mx, abs(v))
                b.gate("esc_brake_delta_bounds", mx <= t["max_esc_brake_nm"] * 1.001 + 1e-6,
                       f"max|esc_brake|={mx:.2f} Nm limit={t['max_esc_brake_nm']}", category="esc")
                if esc_yaw is not None:
                    eligible = 0
                    agree = 0
                    for i in range(n):
                        if not _finite(esc_yaw[i]) or abs(esc_yaw[i]) <= 1.0:
                            continue
                        vals = [w_esc_brake[w][1][i] for w in WHEELS]
                        if not all(_finite(v) for v in vals):
                            continue
                        eligible += 1
                        net_right_minus_left = (vals[1] + vals[3]) - (vals[0] + vals[2])
                        if net_right_minus_left == 0:
                            continue
                        if (esc_yaw[i] > 0) == (net_right_minus_left > 0):
                            agree += 1
                    if eligible >= 3:
                        frac = agree / eligible
                        b.gate("esc_brake_delta_sign", frac >= t["esc_sign_agreement_min"],
                               f"right/left delta sign agreement={agree}/{eligible} ({frac:.3f})", category="esc")
                    else:
                        b.info_check("esc_brake_delta_sign", f"not evaluable (eligible active rows={eligible})")
            else:
                b.info_check("esc_brake_delta_bounds", "per-wheel ESC brake deltas partially logged")
    summary["metrics"]["esc"] = esc_summary

    # --- Torque vectoring ------------------------------------------------
    vec_yaw_name, vec_yaw = agg(cap, "vector_yaw")
    vec_level_col_name, vec_level_col = _level_series(cap, AGG_ALIASES["vector_level"])
    w_tv_brake = {w: wheel(cap, w, "tv_brake") for w in WHEELS}
    vec_cfg = cfg.get("vector")
    vec_summary = {}
    vec_cols_present = vec_yaw is not None or any(v[1] is not None for v in w_tv_brake.values())
    if not vec_cols_present:
        b.gate("vector_behavior", True,
               "torque-vectoring columns (assist_vector_Nm/assist_tv_brake_Nm) not logged",
               category="vector", logged=False)
    else:
        if vec_yaw is not None:
            vals = [v for v in vec_yaw[:n] if _finite(v)]
            mx = max((abs(v) for v in vals), default=0.0)
            vec_summary["max_abs_yaw_nm"] = mx
            b.gate("vector_yaw_bounds", mx <= t["max_vector_yaw_nm"] * 1.001 + 1e-6,
                   f"max|vector_yaw|={mx:.2f} Nm limit={t['max_vector_yaw_nm']}", category="vector")
            if vec_cfg is not None and float(vec_cfg) <= 1e-6:
                b.gate("vector_off_neutral", mx <= 0.001, f"max|vector_yaw|={mx:.4f} Nm", category="vector")
            if any(v[1] is not None for v in w_tv_brake.values()):
                eligible = 0
                agree = 0
                for i in range(n):
                    if not _finite(vec_yaw[i]) or abs(vec_yaw[i]) <= 1.0:
                        continue
                    vals_w = [w_tv_brake[w][1][i] if w_tv_brake[w][1] is not None else 0.0 for w in WHEELS]
                    if not all(_finite(v) for v in vals_w):
                        continue
                    mxb = max(abs(v) for v in vals_w)
                    if mxb <= 0.001:
                        continue
                    eligible += 1
                    net = (vals_w[1] + vals_w[3]) - (vals_w[0] + vals_w[2])
                    if (vec_yaw[i] > 0) == (net > 0):
                        agree += 1
                b.gate("vector_brake_present_when_active",
                       eligible == 0 or agree / eligible >= t["esc_sign_agreement_min"],
                       f"active vector rows with per-wheel TV brake={eligible} sign agree={agree}",
                       category="vector")
        if all(v[1] is not None for v in w_tv_brake.values()):
            mx = max((abs(v) for w in WHEELS for v in w_tv_brake[w][1][:n] if _finite(v)), default=0.0)
            b.gate("vector_brake_delta_bounds", mx <= t["max_tv_brake_nm"] * 1.001 + 1e-6,
                   f"max|tv_brake|={mx:.2f} Nm limit={t['max_tv_brake_nm']}", category="vector")
    summary["metrics"]["vector"] = vec_summary

    # --- Launch control ---------------------------------------------------
    assist_scale_name, assist_scale = agg(cap, "launch_scale")
    legacy_scale_name, legacy_scale = agg(cap, "launch_scale_legacy")
    launch_active_name, launch_active = agg(cap, "launch_active")
    launch_stage_name, launch_stage = agg(cap, "launch_stage")
    launch_aborted_name, launch_aborted = agg(cap, "launch_aborted")
    launch_runs_name, launch_runs = agg(cap, "launch_runs")
    launch_aborts_name, launch_aborts = agg(cap, "launch_aborts")
    launch_cfg = cfg.get("launch")
    launch_summary = {}
    scale = assist_scale if assist_scale is not None else legacy_scale
    scale_source = assist_scale_name or legacy_scale_name
    if legacy_scale is not None and assist_scale is not None:
        legacy_vals = [v for v in legacy_scale[:n] if _finite(v)]
        if legacy_vals:
            launch_summary["legacy_launch_scale_range"] = [min(legacy_vals), max(legacy_vals)]
    launch_cols_present = scale is not None or launch_active is not None or launch_stage is not None or launch_aborted is not None
    if not launch_cols_present:
        b.gate("launch_behavior", True, "launch scale/active/stage columns not logged",
               category="launch", logged=False)
    else:
        if scale is not None:
            vals = [v for v in scale[:n] if _finite(v)]
            smin = min(vals) if vals else 1.0
            smax = max(vals) if vals else 1.0
            launch_summary.update({"scale_min": smin, "scale_max": smax, "scale_source": scale_source})
            b.gate("launch_scale_bounds",
                   smin >= t["launch_scale_min"] - 1e-6 and smax <= t["launch_scale_max"] + 1e-6,
                   f"source={scale_source} range={smin:.4f}..{smax:.4f}", category="launch")
        if launch_stage is not None:
            vals = [v for v in launch_stage[:n] if _finite(v)]
            ok_stage = all(v >= -1e-6 and v <= t["launch_stage_max"] + 1e-6 and abs(v - round(v)) < 1e-6 for v in vals)
            b.gate("launch_stage_bounds", ok_stage, f"stage range={min(vals) if vals else 0}..{max(vals) if vals else 0}",
                   category="launch")
            # monotonic stage inside episodes
            episodes = []
            cur = []
            for i in range(n):
                sv = launch_stage[i]
                if _finite(sv) and sv > 0.5:
                    cur.append(i)
                else:
                    if cur:
                        episodes.append(cur)
                        cur = []
            if cur:
                episodes.append(cur)
            mono_ok = True
            mono_note = []
            for ep in episodes:
                prev = None
                for i in ep:
                    sv = int(round(launch_stage[i]))
                    if prev is not None and sv < prev:
                        mono_ok = False
                        mono_note.append(f"stage decreased {prev}->{sv} at t={times[i]:.3f}")
                    prev = sv
            b.gate("launch_stage_monotonic", mono_ok, "; ".join(mono_note) or f"episodes={len(episodes)}",
                   category="launch")
            launch_summary["stage_max"] = max(vals) if vals else 0
        if launch_active is not None:
            vals = [v for v in launch_active[:n] if _finite(v)]
            b.gate("launch_active_binary", all(abs(v) <= 1e-6 or abs(v - 1) <= 1e-6 for v in vals),
                   "launch_active in {0,1}", category="launch")
            if launch_stage is not None:
                mism = 0
                for i in range(n):
                    if not (_finite(launch_active[i]) and _finite(launch_stage[i])):
                        continue
                    st = int(round(launch_stage[i]))
                    expect = st in (1, 2)
                    if (launch_active[i] > 0.5) != expect:
                        mism += 1
                b.gate("launch_stage_active_consistency", mism == 0,
                       f"stage/active mismatches={mism}", category="launch")
            if launch_aborted is not None:
                mism = sum(1 for i in range(n)
                           if _finite(launch_aborted[i]) and launch_aborted[i] > 0.5 and
                           launch_stage is not None and _finite(launch_stage[i]) and int(round(launch_stage[i])) != 4)
                b.gate("launch_aborted_stage_consistency", mism == 0,
                       f"aborted rows without stage=4: {mism}", category="launch")
            # episode activity
            if launch_cfg is not None and float(launch_cfg) > 1e-6 and throttle is not None and speed is not None:
                standstill_full = [i for i in range(n)
                                   if _finite(throttle[i]) and throttle[i] > 0.9 and brake_input(i) < 0.05
                                   and _finite(speed[i]) and abs(speed[i]) < 1.0]
                if standstill_full:
                    active_any_launch = any(_finite(launch_active[i]) and launch_active[i] > 0.5 for i in range(n))
                    stage_any = launch_stage is not None and any(_finite(launch_stage[i]) and launch_stage[i] > 0.5 for i in range(n))
                    b.gate("launch_activity_observable", active_any_launch or stage_any,
                           f"standstill full-throttle rows={len(standstill_full)} active={active_any_launch} stage={stage_any}",
                           category="launch")
            # scale monotonic inside active episodes + reset after
            if scale is not None:
                active_idx = [i for i in range(n) if _finite(launch_active[i]) and launch_active[i] > 0.5] if launch_active is not None else []
                episodes = []
                if launch_active is not None:
                    cur = []
                    for i in range(n):
                        if _finite(launch_active[i]) and launch_active[i] > 0.5:
                            cur.append(i)
                        elif cur:
                            episodes.append(cur)
                            cur = []
                    if cur:
                        episodes.append(cur)
                else:
                    in_ep = False
                    cur = []
                    for i in range(n):
                        if _finite(scale[i]) and scale[i] < 1.0 - 1e-4:
                            cur.append(i)
                            in_ep = True
                        elif in_ep:
                            episodes.append(cur)
                            cur = []
                            in_ep = False
                    if cur:
                        episodes.append(cur)
                mono_ok = True
                reset_ok = True
                notes = []
                tol = t["launch_scale_nonmono_tol"]
                for ep in episodes:
                    prev = None
                    for i in ep:
                        v = scale[i]
                        if not _finite(v):
                            continue
                        if prev is not None and v < prev - tol:
                            mono_ok = False
                            notes.append(f"scale decreased {prev:.4f}->{v:.4f} at t={times[i]:.3f}")
                        prev = v
                    if ep and ep[-1] + 1 < n:
                        nxt = scale[ep[-1] + 1]
                        if _finite(nxt) and abs(nxt - 1.0) > t["launch_reset_tol"]:
                            reset_ok = False
                            notes.append(f"scale after episode={nxt:.4f}")
                if episodes:
                    b.gate("launch_scale_monotonic", mono_ok, "; ".join(notes) or f"episodes={len(episodes)}",
                           category="launch")
                    b.gate("launch_scale_reset", reset_ok,
                           "scale returns to 1.0 after active launch episode" if reset_ok else "; ".join(notes),
                           category="launch")
                else:
                    b.info_check("launch_scale_monotonic",
                                 "no active launch episode with scale ramping in this capture (neutral scale / no launch)")
        # cumulative counters monotonic
        for label, s in (("launch_runs", launch_runs), ("launch_aborts", launch_aborts)):
            if s is not None:
                prev = None
                ok = True
                for v in s[:n]:
                    if not _finite(v) or v < -1e-6:
                        ok = False
                        break
                    if prev is not None and v < prev - 1e-6:
                        ok = False
                        break
                    prev = v
                b.gate(f"{label}_monotonic", ok, f"cumulative counter monotonic (max={max((v for v in s[:n] if _finite(v)), default=0):.0f})",
                       category="launch")
        if launch_cfg is not None and float(launch_cfg) <= 1e-6:
            off_ok = True
            parts = []
            if scale is not None:
                vals = [v for v in scale[:n] if _finite(v)]
                ok_scale = all(abs(v - 1.0) <= t["launch_level0_tol"] for v in vals)
                off_ok = off_ok and ok_scale
                parts.append(f"scale range={min(vals) if vals else 1:.4f}..{max(vals) if vals else 1:.4f}")
            if launch_active is not None:
                ok_act = all((not _finite(v)) or v <= 0.5 for v in launch_active[:n])
                off_ok = off_ok and ok_act
                parts.append("active observed" if not ok_act else "active=0")
            if launch_stage is not None:
                ok_stage = all((not _finite(v)) or abs(v) <= 1e-6 for v in launch_stage[:n])
                off_ok = off_ok and ok_stage
                parts.append("stage observed" if not ok_stage else "stage=0")
            b.gate("launch_off_inert", off_ok, "; ".join(parts), category="launch")
    summary["metrics"]["launch"] = launch_summary

    # --- Surface fractions / mu ------------------------------------------
    surface_cols = False
    frac_present = False
    mu_present = False
    kind_present = False
    surf_ok = True
    mu_ok = True
    surf_notes = []
    mu_min, mu_max = 1.0, 1.0
    for w in WHEELS:
        for key in ("surface_kerb", "surface_grass", "surface_wet"):
            name, s = wheel(cap, w, key)
            if s is not None:
                surface_cols = True
                frac_present = True
                vals = [v for v in s[:n] if _finite(v)]
                if vals and (min(vals) < -1e-6 or max(vals) > 1.0 + 1e-6):
                    surf_ok = False
                    surf_notes.append(f"{name}={min(vals):.3f}..{max(vals):.3f}")
        sums = []
        for i in range(n):
            tot = 0.0
            any_v = False
            for key in ("surface_kerb", "surface_grass", "surface_wet"):
                _, s = wheel(cap, w, key)
                if s is not None and _finite(s[i]):
                    tot += s[i]
                    any_v = True
            if any_v:
                sums.append(tot)
        if sums and max(sums) > 1.0 + t["surface_fraction_sum_tol"]:
            surf_ok = False
            surf_notes.append(f"{w} fraction sum max={max(sums):.4f}")
        name, smu = wheel(cap, w, "surface_mu")
        if smu is not None:
            surface_cols = True
            mu_present = True
            vals = [v for v in smu[:n] if _finite(v)]
            if vals:
                mu_min = min(mu_min, min(vals))
                mu_max = max(mu_max, max(vals))
                if min(vals) < t["surface_mu_min"] or max(vals) > t["surface_mu_max"]:
                    mu_ok = False
                    surf_notes.append(f"{name}={min(vals):.3f}..{max(vals):.3f}")
        _, skind = wheel(cap, w, "surface_kind")
        if skind is not None:
            surface_cols = True
            kind_present = True
            vals = [v for v in skind[:n] if _finite(v)]
            if vals and any(v < -1.5 or v > 3.5 or abs(v - round(v)) > 1e-6 for v in vals):
                surf_ok = False
                surf_notes.append(f"{w}_surface kind out of -1..3")
    if not surface_cols:
        b.gate("surface_behavior", True, "surface fraction/mu columns not logged", category="surface", logged=False)
    else:
        if frac_present:
            b.gate("surface_fraction_range", surf_ok, "; ".join(surf_notes) or "fractions in [0,1] and sum<=1",
                   category="surface")
        else:
            b.gate("surface_fraction_range", True, "surface fraction columns (kerb/grass/wet_frac) not logged",
                   category="surface", logged=False)
        if kind_present:
            b.gate("surface_kind_range", surf_ok, "; ".join(surf_notes) or "surface kind in -1..3",
                   category="surface")
        if mu_present:
            b.gate("surface_mu_range", mu_ok,
                   f"mu range={mu_min:.4f}..{mu_max:.4f} allowed=[{t['surface_mu_min']},{t['surface_mu_max']}]",
                   category="surface")
        else:
            b.gate("surface_mu_range", True, "surface_mu_scale not logged",
                   category="surface", logged=False)

    # --- HUD flags --------------------------------------------------------
    hud_map = {
        "hud_abs": agg(cap, "hud_abs"), "hud_ebd": agg(cap, "hud_ebd"),
        "hud_tc": agg(cap, "hud_tc"), "hud_esc": agg(cap, "hud_esc"),
        "hud_vector": agg(cap, "hud_vector"), "hud_launch": agg(cap, "hud_launch"),
        "hud_warning": agg(cap, "hud_warning"),
    }
    hud_flags = agg(cap, "hud_flags")[1]
    hud_present = any(v[1] is not None for v in hud_map.values()) or hud_flags is not None
    if not hud_present:
        b.gate("hud_behavior", True, "HUD assist flag columns (hud_*) not logged", category="hud", logged=False)
    else:
        # binary ranges
        bad_binary = []
        for key, (name, s) in hud_map.items():
            if s is not None:
                vals = [v for v in s[:n] if _finite(v)]
                if any(abs(v) > 1e-6 and abs(v - 1) > 1e-6 for v in vals):
                    bad_binary.append(name)
        if hud_flags is not None:
            vals = [v for v in hud_flags[:n] if _finite(v)]
            if any(v < 0 or v > 127 or abs(v - round(v)) > 1e-6 for v in vals):
                bad_binary.append("hud_assist_flags")
        b.gate("hud_flags_binary", not bad_binary, "non-binary: " + ",".join(bad_binary) if bad_binary else "all binary",
               category="hud")
        # bitmask decode
        if hud_flags is not None:
            bits = {"hud_abs": 1, "hud_ebd": 2, "hud_tc": 4, "hud_esc": 8,
                    "hud_vector": 16, "hud_launch": 32, "hud_warning": 64}
            mism = 0
            total = 0
            for i in range(n):
                if not _finite(hud_flags[i]):
                    continue
                for key, bit in bits.items():
                    _, s = hud_map[key]
                    if s is not None and _finite(s[i]):
                        total += 1
                        if (s[i] > 0.5) != bool(int(round(hud_flags[i])) & bit):
                            mism += 1
            if total:
                frac = mism / total
                b.gate("hud_bitmask_matches_flags", frac <= t["hud_mismatch_frac_max"],
                       f"mismatches={mism}/{total} ({frac:.4f})", category="hud")
        # match underlying state
        pairs = []
        if abs_agg_active is not None:
            pairs.append(("hud_abs", agg(cap, "hud_abs")[1], abs_agg_active, lambda v: v > 0.5))
        elif any(v is not None for v in w_abs_active.values()):
            wact = [1.0 if any(w_abs_active[w] is not None and _finite(w_abs_active[w][i]) and w_abs_active[w][i] > 0.5 for w in WHEELS) else 0.0
                    for i in range(n)]
            pairs.append(("hud_abs", agg(cap, "hud_abs")[1], wact, lambda v: v > 0.5))
        if tc_active is not None:
            pairs.append(("hud_tc", agg(cap, "hud_tc")[1], tc_active, lambda v: v > 0.5))
        if esc_active is not None:
            pairs.append(("hud_esc", agg(cap, "hud_esc")[1], esc_active, lambda v: v > 0.5))
        if launch_active is not None:
            pairs.append(("hud_launch", agg(cap, "hud_launch")[1], launch_active, lambda v: v > 0.5))
        if ebd_share is not None and cfg.get("ebd"):
            base = base_share
            ebd_expected = [1.0 if (brake_input(i) > 0.05 and _finite(ebd_share[i]) and abs(ebd_share[i] - base) > 0.002) else 0.0
                            for i in range(n)]
            pairs.append(("hud_ebd", agg(cap, "hud_ebd")[1], ebd_expected, lambda v: v > 0.5))
        if vec_yaw is not None:
            pairs.append(("hud_vector", agg(cap, "hud_vector")[1], vec_yaw, lambda v: abs(v) > 1.0))
        if has_series(cap, "brake_warning"):
            pairs.append(("hud_warning", agg(cap, "hud_warning")[1], agg(cap, "brake_warning")[1], lambda v: v > 0.5))
        tested = 0
        for hname, hs, underlying, conv in pairs:
            if hs is None or underlying is None:
                continue
            mism = 0
            total = 0
            for i in range(n):
                if _finite(hs[i]) and _finite(underlying[i]):
                    total += 1
                    if (hs[i] > 0.5) != conv(underlying[i]):
                        mism += 1
            if total:
                tested += 1
                frac = mism / total
                b.gate(f"{hname}_consistency", frac <= t["hud_mismatch_frac_max"],
                       f"mismatches={mism}/{total} ({frac:.4f})", category="hud")
        if tested == 0:
            b.info_check("hud_state_consistency", "HUD flags logged without underlying assist state columns")
        b.cover("hud")

    return summary


# ---------------------------------------------------------------------------
# Cross-capture ordering and telemetry alignment
# ---------------------------------------------------------------------------

def evaluate_cross(b, primary_summaries, capture_pairs):
    t = b.targets
    # Level ordering across captures (config level columns/logs).
    for param, metric_key, label in (
        ("tc", "tc_max_cut", "TC"),
        ("esc", "esc_max_abs_yaw_nm", "ESC"),
        ("vector", "vector_max_abs_yaw_nm", "vector"),
        ("launch", "launch_intervention", "launch"),
    ):
        groups = {}
        for s in primary_summaries:
            cfg = s.get("config", {})
            if param not in cfg:
                continue
            level = cfg[param]
            if not isinstance(level, (int, float)):
                continue
            if param == "tc":
                m = s.get("metrics", {}).get("tc", {}).get("max_cut")
            elif param == "esc":
                m = s.get("metrics", {}).get("esc", {}).get("max_abs_yaw_nm")
            elif param == "vector":
                m = s.get("metrics", {}).get("vector", {}).get("max_abs_yaw_nm")
            else:
                ls = s.get("metrics", {}).get("launch", {})
                m = None
                if "scale_min" in ls:
                    m = max(0.0, 1.0 - ls["scale_min"])
                elif "active_frac" in s.get("metrics", {}).get("launch", {}):
                    m = s["metrics"]["launch"]["active_frac"]
            if m is None:
                continue
            groups.setdefault(round(float(level), 6), []).append(m)
        if len(groups) >= 2:
            levels = sorted(groups)
            metric_vals = [max(groups[lv]) for lv in levels]
            ok = True
            notes = []
            prev = None
            for lv, mv in zip(levels, metric_vals):
                notes.append(f"{lv:g}:{mv:.4f}")
                if lv <= 1e-6 and mv > max(t["level_order_tol"], 0.001):
                    ok = False
                if prev is not None and mv < prev - t["level_order_tol"]:
                    ok = False
                prev = mv
            b.gate(f"level_ordering_{param}", ok,
                   f"{label} intervention by level: " + ", ".join(notes),
                   category="mode_order")
    # ABS on/off ordering across captures
    abs_groups = {}
    for s in primary_summaries:
        cfg = s.get("config", {})
        if "abs" not in cfg or cfg.get("abs") is None:
            continue
        a = s.get("metrics", {}).get("abs", {})
        if not a:
            continue
        key = bool(cfg["abs"])
        abs_groups.setdefault(key, []).append(a)
    if True in abs_groups and False in abs_groups:
        on_lock = min((max(x.get("lock_flag_frac", 0.0), x.get("omega_lock_frac", 0.0)) for x in abs_groups[True]), default=0.0)
        off_lock = max((max(x.get("lock_flag_frac", 0.0), x.get("omega_lock_frac", 0.0), 1.0 if x.get("max_abs_slip", 0.0) > t["abs_off_lock_slip"] else 0.0)
                        for x in abs_groups[False]), default=0.0)
        on_active = any(x.get("active_observed") for x in abs_groups[True])
        ok = on_active and (off_lock >= on_lock or off_lock > 0)
        b.gate("abs_on_off_ordering", ok,
               f"ABS-on active={on_active} lock_frac={on_lock:.4f}; ABS-off lock/deviation={off_lock:.4f}",
               category="mode_order")
    # Straight rate spread (active captures with different dt)
    straight_caps = []
    for s in primary_summaries:
        st = s.get("straight")
        if not st or s.get("physics_mode") == 0:
            continue
        rows = s.get("rows", 0)
        straight_caps.append((s, st))
    if len(straight_caps) >= 2:
        # derive dt from capture file would need raw rows; use stored dt if attached
        dt_vals = [s.get("dt_s") for s, _ in straight_caps if s.get("dt_s")]
        if len(dt_vals) >= 2:
            d400 = [st.get("time400_s") for _, st in straight_caps if st.get("time400_s") is not None]
            if len(d400) >= 2:
                spread = max(d400) - min(d400)
                b.gate("straight_rate_spread_400m", spread <= t["straight_rate_spread_400m_s"],
                       f"400m spread={spread:.6f} s over {len(d400)} captures (limit {t['straight_rate_spread_400m_s']})",
                       category="straight")
    # Telemetry alignment
    for pair in capture_pairs:
        pcap, tcap = pair.get("power"), pair.get("telemetry")
        if not pcap or not tcap:
            continue
        pn, tn = pcap["rows"], tcap["rows"]
        note = f"power rows={pn} telemetry rows={tn}"
        ok = abs(pn - tn) <= 1
        if ok:
            _, pt = time_series(pcap)
            _, tt = time_series(tcap)
            if pt is not None and tt is not None:
                m = min(len(pt), len(tt))
                diff = max((abs(pt[i] - tt[i]) for i in range(m)
                            if _finite(pt[i]) and _finite(tt[i])), default=0.0)
                note += f" max|dt|={diff:.6e} s"
                ok = ok and diff <= 1e-3
        b.gate("telemetry_alignment", ok, note, category="telemetry_alignment")


# ---------------------------------------------------------------------------
# Log evaluation
# ---------------------------------------------------------------------------

def evaluate_logs(b, log_infos):
    t = b.targets
    all_ground_frames = set()
    any_ground = False
    for info in log_infos:
        stem = Path(info["path"]).name
        b.sources.append({"kind": "log", "path": info["path"], "bytes": info["bytes"]})
        # --- Editor tests / Check.cmd ---
        if info["tests"]["success"] or info["tests"]["failed"]:
            succ = info["tests"]["success"]
            fail = info["tests"]["failed"]
            unique_succ = sorted(set(succ))
            b.gate(f"editor_tests[{stem}]",
                   len(fail) == 0 and len(unique_succ) >= int(t["min_editor_tests"]),
                   f"success={len(unique_succ)} failed={len(fail)} (min {int(t['min_editor_tests'])})"
                   + (f" failed_paths={[x[0] for x in fail][:5]}" if fail else ""),
                   category="check_cmd")
            if int(t["enforce_check_gate_tests"]):
                missing = [name for name in CHECK_GATE_TESTS if name not in set(unique_succ)]
                b.gate(f"check_cmd_gate_tests[{stem}]", not missing,
                       f"missing={missing}" if missing else f"all {len(CHECK_GATE_TESTS)} Check.cmd gate tests present",
                       category="check_cmd")
            if any(p.startswith("UnrealTour.Settings.") for p in unique_succ):
                missing = [name for name in SETTINGS_REQUIRED_TESTS if name not in set(unique_succ)]
                b.gate(f"settings_tests[{stem}]", not missing,
                       f"missing={missing}" if missing else "Settings.Model/Apply present",
                       category="check_cmd")
        # --- Check.cmd extras ---
        extras = (info["probe_pass"], info["probe_fail"], info["lap_pass"], info["lap_fail"],
                  info["smoke_pass"], info["smoke_fail"])
        if any(extras):
            ok = extras[1] == 0 and extras[3] == 0 and extras[5] == 0 and extras[0] >= 1 and extras[2] >= 1 and extras[4] >= 1
            b.gate(f"check_cmd_extras[{stem}]", ok,
                   f"Smoke={info['smoke_pass']}/{info['smoke_fail']} Probe={info['probe_pass']}/{info['probe_fail']} "
                   f"LapTest={info['lap_pass']}/{info['lap_fail']}", category="check_cmd")
        # --- Straight markers ---
        if info["straight_pass"] or info["straight_fail"]:
            b.gate(f"straight_markers[{stem}]", info["straight_fail"] == 0 and info["straight_pass"] >= 1,
                   f"PASS={info['straight_pass']} FAIL={info['straight_fail']}", category="straight")
        # --- AutoDrive ---
        if info["autodrive_laps"] or info["autodrive_pass"] or info["autodrive_fail"]:
            laps = info["autodrive_laps"]
            limit_ok = True
            notes = []
            for lap in laps:
                nlap = lap["lap"]
                time_s = lap["time_s"]
                if nlap == 1:
                    lim = t["autodrive_lap1_max_s"]
                elif nlap == 2:
                    lim = t["autodrive_lap2_max_s"]
                else:
                    lim = t["autodrive_other_lap_max_s"]
                notes.append(f"lap{nlap}={time_s:.3f}s")
                if time_s > lim:
                    limit_ok = False
                cl = lap.get("contact_loss")
                if isinstance(cl, (int, float)) and cl != 0:
                    limit_ok = False
            pass_ok = True
            if info["autodrive_fail"]:
                pass_ok = False
            if info["autodrive_pass"]:
                for p in info["autodrive_pass"]:
                    if "laps" in p and p["laps"] < int(t["autodrive_required_laps"]):
                        pass_ok = False
            elif laps:
                pass_ok = False
            ok = limit_ok and pass_ok
            b.gate(f"autodrive_2lap[{stem}]", ok,
                   f"{', '.join(notes)}; PASS markers={len(info['autodrive_pass'])} FAIL={info['autodrive_fail']}",
                   category="autodrive" if laps else "autodrive")
            if laps:
                b.cover("autodrive_laps")
        # --- Brake markers / stop scenarios ---
        if info["brake_markers"] or info["brake_stops"]:
            tags = ",".join(f"{k}x{v}" for k, v in sorted(info["brake_markers"].items()))
            b.gate(f"brake_test_markers[{stem}]", True,
                   f"brake test markers present: {tags}", category="brake")
            for item in info["brake_stops"]:
                name = item["name"]
                kv = item["kv"]
                if name.startswith("active_"):
                    dist = kv.get("dist")
                    avg = kv.get("avg")
                    abscyc = kv.get("abscyc")
                    duty = kv.get("duty")
                    ebd = kv.get("ebd")
                    stable = kv.get("stable")
                    ok = True
                    details = []
                    if name == "active_300_100":
                        ok = ok and dist is not None and t["brake300_100_m_min"] <= dist <= t["brake300_100_m_max"]
                        ok = ok and avg is not None and avg >= t["brake300_100_avg_g_min"]
                        ok = ok and abscyc is not None and abscyc >= t["brake_abs_cycles_min"]
                        details.append(f"dist={dist} avg={avg} absCyc={abscyc}")
                    elif name == "active_300_0":
                        ok = ok and dist is not None and dist <= t["brake300_0_m_max"]
                        details.append(f"dist={dist}")
                    elif name == "active_200_0":
                        ok = ok and dist is not None and t["brake200_0_m_min"] <= dist <= t["brake200_0_m_max"]
                        details.append(f"dist={dist}")
                    elif name == "active_100_0":
                        ok = ok and dist is not None and t["brake100_0_m_min"] <= dist <= t["brake100_0_m_max"]
                        details.append(f"dist={dist}")
                    if duty is not None:
                        ok = ok and 0.0 <= duty <= 1.0
                        details.append(f"duty={duty}")
                    if ebd is not None:
                        ok = ok and t["ebd_min_share"] - 1e-3 <= ebd <= t["ebd_max_share"] + 1e-3
                        details.append(f"ebd={ebd}")
                    if stable is not None:
                        ok = ok and stable == 1
                        details.append(f"stable={stable}")
                    b.gate(f"brake_stop:{name}[{stem}]", ok, "; ".join(details), category="brake")
                elif name == "abs_off":
                    locked = kv.get("locked")
                    stable = kv.get("stable")
                    ok = locked == 1 and (stable is None or stable == 1)
                    b.gate(f"brake_stop:abs_off_lockup[{stem}]", ok,
                           f"locked={locked} stable={stable} (ABS off must show lockup)", category="abs_off")
                elif name == "rate_spread":
                    vals = kv
                    # line keys: 300-100 / 100-0 are not valid identifiers, use raw parse
                    m = re.search(r"rate_spread 300-100=([0-9.]+)% 100-0=([0-9.]+)%", item["raw"])
                    if m:
                        s1, s2 = float(m.group(1)), float(m.group(2))
                        b.gate(f"brake_rate_spread[{stem}]",
                               s1 <= t["brake_rate_spread_pct_max"] and s2 <= t["brake_rate_spread_pct_max"],
                               f"300-100={s1:.3f}% 100-0={s2:.3f}%", category="brake")
                elif name == "fade100":
                    ratio = kv.get("ratio")
                    if "first" in kv:
                        ok = ratio is not None and ratio <= t["fade100_ratio_max"]
                        b.gate(f"brake_fade100[{stem}]", ok, f"first={kv.get('first')} last={kv.get('last')} ratio={ratio}",
                               category="brake")
                elif name == "fade300":
                    ratio = kv.get("ratio")
                    if "first" in kv:
                        ok = ratio is not None and ratio <= t["fade300_ratio_max"]
                        b.gate(f"brake_fade300[{stem}]", ok, f"first={kv.get('first')} last={kv.get('last')} ratio={ratio}",
                               category="brake")
        # --- Assist markers / scenarios / modes ---
        assist_any = bool(info["assist_modes"] or info["assist_scenarios"] or info["assist_lines"]
                          or info["assist_pass"] or info["assist_fail"])
        if assist_any:
            for modes in info["assist_modes"]:
                ok = True
                notes = []
                for key in ("tc", "esc", "vec"):
                    vals = modes.get(key) or []
                    if len(vals) == 5:
                        # order printed: Wet, Comfort, Sport, Race, Off (Off lowest)
                        mono = vals[4] <= vals[3] <= vals[2] <= vals[1] <= vals[0] and abs(vals[4]) <= 1e-9
                        ok = ok and mono
                        notes.append(f"{key}={vals}")
                    else:
                        ok = False
                        notes.append(f"{key}=invalid")
                b.gate(f"assist_modes_order[{stem}]", ok, "; ".join(notes), category="mode_order")
            if info["assist_scenarios"]:
                scen_fail = []
                scen_pass = 0
                for sc in info["assist_scenarios"]:
                    kv = sc["kv"]
                    name = str(kv.get("name", "scenario"))
                    status = str(kv.get("status", kv.get("result", kv.get("pass", "")))).upper()
                    passed = status in ("PASS", "1", "TRUE", "OK") or kv.get("pass") == 1
                    if not passed:
                        scen_fail.append(name)
                    else:
                        scen_pass += 1
                    low = name.lower()
                    if "abs" in low and "off" in low:
                        b.cover("abs_off")
                    elif "abs" in low:
                        b.cover("abs_on")
                    elif "tc" in low or "traction" in low:
                        b.cover("tc")
                    elif "esc" in low or "stability" in low or "sine" in low or "lift" in low:
                        b.cover("esc")
                    elif "vector" in low or "tv" in low:
                        b.cover("vector")
                    elif "launch" in low:
                        b.cover("launch")
                    elif "ebd" in low:
                        b.cover("ebd")
                    elif "wet" in low or "surface" in low or "mixed" in low:
                        b.cover("surface")
                    elif "hud" in low or "cli" in low or "settings" in low:
                        b.cover("hud")
                    if "lockup" in kv and isinstance(kv["lockup"], (int, float)) and kv["lockup"] < 0:
                        scen_fail.append(name + ":lockup")
                b.gate(f"assist_scenarios[{stem}]", not scen_fail,
                       f"PASS={scen_pass} FAIL={scen_fail}" if scen_fail else f"scenarios PASS={scen_pass}",
                       category="assist")
            if info["assist_pass"] or info["assist_fail"] or info["assist_lines"]:
                ok = info["assist_fail"] == 0 and (info["assist_pass"] >= 1 or info["assist_lines"])
                b.gate(f"assist_markers[{stem}]", ok,
                       f"TOUR ASSIST PASS={info['assist_pass']} FAIL={info['assist_fail']} rows={len(info['assist_lines'])}",
                       category="assist")
            # generic TOUR ASSISTS unit-test lines: ensure no explicit FAIL
            if info["assist_lines"]:
                bad = [ln for ln in info["assist_lines"] if "FAIL" in ln or "Result={Fail}" in ln]
                if bad:
                    b.gate(f"assist_unit_lines[{stem}]", False, f"{len(bad)} failing assist lines", category="assist")
                else:
                    b.cover("assist")
        # --- Ground / sampling / seams / contact cost / C4 ---
        if info["ground_pass"] or info["ground_fail"]:
            pass_count = len(info["ground_pass"])
            errors = sum(g["errors"] for g in info["ground_pass"])
            frames = sorted(set(g["frames"] for g in info["ground_pass"]))
            any_ground = True
            all_ground_frames.update(frames)
            b.gate(f"ground_gates[{stem}]", info["ground_fail"] == 0 and errors == 0 and pass_count >= 1,
                   f"PASS={pass_count} FAIL={info['ground_fail']} errors={errors} frames={frames}",
                   category="ground")
        if info["sampling"]:
            max_imp = max((s["impulse_pct"] for s in info["sampling"] if _finite(s["impulse_pct"])), default=0.0)
            max_crest = max((s["crest_cm"] for s in info["sampling"] if _finite(s["crest_cm"])), default=0.0)
            skipped_bad = sum(1 for s in info["sampling"] if s["skipped_num"] != 0 or s["skipped_den"] == 0)
            b.gate(f"sampling_accuracy[{stem}]",
                   max_imp <= t["sampling_max_impulse_pct"] and max_crest <= t["sampling_max_crest_cm"] and skipped_bad == 0,
                   f"rows={len(info['sampling'])} max impulse={max_imp:.3f}% crest={max_crest:.3f} cm "
                   f"skipped_bad={skipped_bad}", category="ground")
        if info["seams"]:
            for kv in info["seams"]:
                ok = kv.get("mismatches") == 0 and kv.get("wallrejected") == 1
                b.gate(f"seams_crossings[{stem}]", ok,
                       f"samples={kv.get('samples')} mismatches={kv.get('mismatches')} "
                       f"wallRejected={kv.get('wallrejected')}", category="ground")
        if info["contact_costs"]:
            p99s = [c.get("p99_us") for c in info["contact_costs"] if _finite(c.get("p99_us"))]
            w8s = [c.get("worst8_us") for c in info["contact_costs"] if _finite(c.get("worst8_us"))]
            mx_p99 = max(p99s, default=0.0)
            mx_w8 = max(w8s, default=0.0)
            b.gate(f"contact_cost_budget[{stem}]",
                   mx_p99 <= t["contact_p99_us"] and mx_w8 <= t["contact_worst8_us"],
                   f"max p99={mx_p99:.3f} us (<= {t['contact_p99_us']}), max worst8={mx_w8:.3f} us (<= {t['contact_worst8_us']})",
                   category="ground")
        if info["c4_fixed"] or info["c4_replay"] or info["c4_chaos"]:
            for kv in info["c4_fixed"]:
                ok = kv.get("cases", 0) >= int(t["c4_cases"]) and kv.get("misses") == 0 and kv.get("outsidetolerance") == 0
                b.gate(f"c4_fixed_mount[{stem}]", ok,
                       f"cases={kv.get('cases')} misses={kv.get('misses')} outside={kv.get('outsidetolerance')}",
                       category="c4")
            for rec in info["c4_replay"]:
                ok = rec["status"] == "PASS" and rec["cases"] >= int(t["c4_cases"]) and rec["failures"] == 0
                b.gate(f"c4_replay[{stem}]", ok,
                       f"{rec['status']} cases={rec['cases']} failures={rec['failures']}", category="c4")
            if info["c4_chaos"]:
                bad = [c for c in info["c4_chaos"] if c.get("failures") != 0]
                b.gate(f"c4_chaos[{stem}]", not bad,
                       f"rows={len(info['c4_chaos'])} failures={sum(int(c.get('failures', 0)) for c in info['c4_chaos'])}",
                       category="c4")
            if info["c4_fixed"] or info["c4_replay"]:
                b.cover("c4")
        # --- Force graph ---
        if info["force_graph_pass"] or info["force_graph_fail"] or info["force_reports"]:
            ok = info["force_graph_fail"] == 0 and (info["force_graph_pass"] >= 1 or any("PASS" in r for r in info["force_reports"]))
            detail = f"PASS={info['force_graph_pass']} FAIL={info['force_graph_fail']} reports={info['force_reports']}"
            if info["force_graph_identity_max"] is not None:
                ok = ok and info["force_graph_identity_max"] <= t["force_graph_identity_max_n"]
                detail += f" identity_max={info['force_graph_identity_max']} N"
            b.gate(f"force_graph[{stem}]", ok, detail, category="force_graph")
    if any_ground:
        frames = sorted(all_ground_frames)
        b.gate("ground_rates", len(frames) >= 3, f"distinct frame counts={frames}",
               category="ground_rates")


# ---------------------------------------------------------------------------
# JSON study / sweep evaluation
# ---------------------------------------------------------------------------

def _looks_like_assist_rows(rows):
    if not rows or not isinstance(rows, list):
        return False
    for row in rows:
        if isinstance(row, dict):
            low = {str(k).lower() for k in row}
            if any(k in low for k in ("assist", "abs_enabled", "tc_level", "esc_level",
                                      "launch_level", "vector_level", "ebd_enabled",
                                      "lockup_frac", "intervention")):
                return True
    return False


def _looks_like_kerb_rows(rows):
    if not rows or not isinstance(rows, list):
        return False
    for row in rows:
        if isinstance(row, dict):
            low = {str(k).lower() for k in row}
            if ("method" in low or "model" in low) and ("kerb_width_cm" in low or "kerb_cm" in low or "detected" in low or "hit" in low):
                return True
    return False


def _count_numbers(data):
    count = 0
    bad = 0
    if isinstance(data, dict):
        for v in data.values():
            c, b = _count_numbers(v)
            count += c
            bad += b
    elif isinstance(data, list):
        for v in data:
            c, b = _count_numbers(v)
            count += c
            bad += b
    elif isinstance(data, bool):
        pass
    elif isinstance(data, (int, float)):
        count += 1
        if not math.isfinite(data):
            bad += 1
    return count, bad


def _collect_keys(data, out, prefix=""):
    if isinstance(data, dict):
        for k, v in data.items():
            key = f"{prefix}.{k}" if prefix else str(k)
            out.append(key)
            _collect_keys(v, out, key)
    elif isinstance(data, list):
        if data and isinstance(data[0], (dict, list)):
            _collect_keys(data[0], out, prefix + "[]")


def evaluate_json(b, artifact):
    t = b.targets
    path = artifact["path"]
    stem = Path(path).name
    data = artifact["data"]
    b.sources.append({"kind": "json", "path": path, "bytes": artifact["bytes"]})
    b.cover("study_json")
    count, bad = _count_numbers(data)
    b.gate(f"json_numeric_finite[{stem}]", bad == 0,
           f"numeric values={count} non_finite={bad}", category="study_json")
    # Explicit assist sweep protocol or assist-like row lists
    rows = None
    protocol = None
    if isinstance(data, list):
        rows = data
    elif isinstance(data, dict):
        protocol = data.get("protocol")
        if isinstance(data.get("rows"), list):
            rows = data["rows"]
    if rows is not None and _looks_like_assist_rows(rows):
        b.cover("assist")
        assist_groups = {}
        row_fail = []
        for idx, row in enumerate(rows):
            if not isinstance(row, dict):
                continue
            low = {str(k).lower(): v for k, v in row.items()}
            assist = str(low.get("assist", low.get("aid", low.get("system", "")))).lower()
            level = low.get("level", low.get("setting", low.get("mode_level")))
            if assist == "":
                if "abs" in low:
                    assist = "abs"
                elif "tc" in low or "tcs" in low:
                    assist = "tc"
                elif "esc" in low:
                    assist = "esc"
                elif "launch" in low:
                    assist = "launch"
                elif "ebd" in low:
                    assist = "ebd"
                elif "vector" in low or "tv" in low:
                    assist = "vector"
            if isinstance(level, (int, float)):
                if assist:
                    assist_groups.setdefault(assist, []).append((float(level), low))
            status = low.get("status", low.get("result", low.get("pass")))
            if status is not None:
                if isinstance(status, str) and status.upper() in ("FAIL", "FALSE", "0", "ERROR"):
                    row_fail.append(idx)
                elif isinstance(status, (int, float)) and status == 0:
                    row_fail.append(idx)
            if low.get("pass") is False:
                row_fail.append(idx)
            # coverage by explicit assist rows
            if assist in ("abs",):
                if low.get("abs_enabled") is False or low.get("mode") in ("off", 0, "0"):
                    b.cover("abs_off")
                else:
                    b.cover("abs_on")
            elif assist in ("tc", "tcs"):
                b.cover("tc")
            elif assist == "esc":
                b.cover("esc")
            elif assist in ("vector", "tv"):
                b.cover("vector")
            elif assist == "launch":
                b.cover("launch")
            elif assist == "ebd":
                b.cover("ebd")
        b.gate(f"assist_sweep_rows[{stem}]", not row_fail,
               f"rows={len(rows)} failing_rows={row_fail[:10]}", category="assist")
        # ordering by level for each assist using explicit intervention or assist metrics
        metric_keys = {
            "tc": ["intervention", "tc_cut_max", "max_cut", "max_cut_frac"],
            "esc": ["intervention", "esc_yaw_max", "yaw_moment_nm", "yaw_nm"],
            "vector": ["intervention", "vector_yaw_max", "tv_brake_max", "tv_yaw_nm"],
            "launch": ["intervention", "launch_intervention", "launch_active_frac"],
            "ebd": ["intervention", "ebd_share_dev"],
        }
        for assist, entries in sorted(assist_groups.items()):
            keys = metric_keys.get(assist, ["intervention"])
            chosen = None
            for key in keys:
                if any(key in low for _, low in entries):
                    chosen = key
                    break
            if chosen is None:
                b.gate(f"assist_sweep_ordering[{stem}:{assist}]", True,
                       f"intervention metric not logged for {assist}", category="mode_order", logged=False)
                continue
            by_level = {}
            for lv, low in entries:
                val = low.get(chosen)
                if isinstance(val, (int, float)) and math.isfinite(val):
                    by_level.setdefault(round(lv, 6), []).append(float(val))
            if len(by_level) >= 2:
                levels = sorted(by_level)
                vals = [max(by_level[lv]) for lv in levels]
                ok = True
                notes = []
                prev = None
                for lv, mv in zip(levels, vals):
                    notes.append(f"{lv:g}:{mv:.4f}")
                    if lv <= 1e-6 and abs(mv) > max(t["level_order_tol"], 0.001):
                        ok = False
                    if prev is not None and mv < prev - t["level_order_tol"]:
                        ok = False
                    prev = mv
                b.gate(f"assist_sweep_ordering[{stem}:{assist}]", ok,
                       f"metric={chosen} " + ", ".join(notes), category="mode_order")
            elif len(by_level) == 1:
                lv = list(by_level)[0]
                if lv <= 1e-6:
                    val = max(by_level[lv])
                    b.gate(f"assist_sweep_ordering[{stem}:{assist}]", abs(val) <= max(t["level_order_tol"], 0.001),
                           f"metric={chosen} level0 value={val:.4f}", category="mode_order")
        # ABS lockup rows rule: disabled rows must show lockup > enabled rows
        abs_rows = [low for row in rows if isinstance(row, dict)
                    for low in [{str(k).lower(): v for k, v in row.items()}]
                    if str(low.get("assist", low.get("aid", low.get("system", "")))).lower() == "abs" or "abs_enabled" in low]
        if abs_rows:
            def lock_val(low):
                for k in ("lockup_frac", "lock_frac", "lockup", "locked_frac", "max_slip"):
                    if isinstance(low.get(k), (int, float)) and math.isfinite(low[k]):
                        return float(low[k])
                return None
            on_vals, off_vals = [], []
            for low in abs_rows:
                lv = lock_val(low)
                if lv is None:
                    continue
                en = low.get("abs_enabled", low.get("enabled"))
                if en is None and "mode" in low:
                    en = str(low["mode"]).lower() not in ("off", "0", "threshold", "disabled")
                if en is False or en == 0 or en == "0":
                    off_vals.append(lv)
                elif en is True or en == 1 or en == "1" or en is not None:
                    on_vals.append(lv)
            if on_vals and off_vals:
                b.gate(f"assist_sweep_abs_lockup[{stem}]",
                       max(off_vals) >= max(on_vals) and max(on_vals) <= t["max_abs_lock_frac"] + 0.02,
                       f"enabled max lockup={max(on_vals):.4f} disabled max lockup={max(off_vals):.4f}",
                       category="abs_off")
                b.cover("abs_on")
    elif rows is not None and _looks_like_kerb_rows(rows):
        # W3 / Step 2 kerb-like sweep coverage summary (candidate methods gated)
        by_method = {}
        for row in rows:
            low = {str(k).lower(): v for k, v in row.items()} if isinstance(row, dict) else {}
            method = str(low.get("method", low.get("model", "unknown")))
            width = low.get("kerb_width_cm", low.get("kerb_cm", low.get("width_cm")))
            if width is None and isinstance(low.get("kerb_width_m"), (int, float)):
                width = low["kerb_width_m"] * 100.0
            speed = low.get("speed_kph", low.get("kph", low.get("speed_kmh")))
            detected = low.get("detected", low.get("hit", low.get("found")))
            if isinstance(detected, str):
                detected = detected.lower() in ("1", "true", "yes")
            if isinstance(detected, (int, float)):
                detected = detected > 0.5
            rec = by_method.setdefault(method, {"total": 0, "misses": 0, "target_total": 0, "target_misses": 0,
                                                "worst_missed_cm": 0.0})
            rec["total"] += 1
            if detected is False:
                rec["misses"] += 1
                if isinstance(width, (int, float)):
                    rec["worst_missed_cm"] = max(rec["worst_missed_cm"], width)
                if isinstance(width, (int, float)) and abs(width - 5.0) < 0.6 and \
                   isinstance(speed, (int, float)) and abs(speed - 300.0) < 1.0:
                    rec["target_total"] += 1
                    rec["target_misses"] += 1
            elif detected is True and isinstance(width, (int, float)) and abs(width - 5.0) < 0.6 and \
                    isinstance(speed, (int, float)) and abs(speed - 300.0) < 1.0:
                rec["target_total"] += 1
        summary = {}
        for method, rec in sorted(by_method.items()):
            summary[method] = {"total": rec["total"], "misses": rec["misses"],
                               "miss_pct": round(100.0 * rec["misses"] / max(1, rec["total"]), 3),
                               "worst_missed_cm": round(rec["worst_missed_cm"], 3)}
            is_baseline = method.lower() in ("single_ray", "single_probe", "midpoint", "legacy", "center_ray", "old")
            if not is_baseline and rec["total"] > 0:
                ok = rec["misses"] == 0
                b.gate(f"kerb_sweep_candidate[{stem}:{method}]", ok,
                       f"total={rec['total']} misses={rec['misses']} worst_missed_cm={rec['worst_missed_cm']:.2f}",
                       category="kerb_sweep")
        b.info_check(f"kerb_sweep_summary[{stem}]", json.dumps(summary, sort_keys=True))
    else:
        keys = []
        _collect_keys(data, keys)
        assist_keys = [k for k in keys if any(word in k.lower() for word in ("assist", "abs", "ebd", "traction", "esc", "vector", "launch", "lockup"))]
        b.info_check(f"json_study_summary[{stem}]",
                     f"numeric={count}; top_keys={sorted(data.keys())[:12] if isinstance(data, dict) else 'list'}; "
                     f"assist_related_keys={len(assist_keys)}")
        if isinstance(data, dict) and "rows" in data or isinstance(data, list):
            b.gate(f"study_rows_present[{stem}]", True,
                   f"rows not recognised as assist/kerb protocol; summarized only",
                   category="study_json")
        if not assist_keys:
            b.gate(f"study_assist_fields[{stem}]", True,
                   "no assist-related fields in JSON (summarized only; not logged)",
                   category="assist", logged=False)
        else:
            b.info_check(f"study_assist_fields[{stem}]", f"assist-related keys={assist_keys[:20]}")
    b.study_summaries.append({"path": path, "rows": len(rows) if rows is not None else None,
                              "protocol": protocol, "numeric_values": count})


# ---------------------------------------------------------------------------
# Orchestration
# ---------------------------------------------------------------------------

def analyse_paths(paths, targets=None, gates_mode="default", strict=False,
                  baseline_override=None):
    b = Bench(targets=targets, gates_mode=gates_mode, strict=strict)
    if baseline_override is not None:
        b.info["baseline_override"] = baseline_override
    paths = [Path(p) for p in paths]
    missing = [str(p) for p in paths if not p.exists()]
    for m in missing:
        b.gate(f"source_exists[{m}]", False, "path does not exist", category="capture")
    if not paths:
        b.gate("sources", False, "no input paths", category="capture")
    captures, logs, jsons = collect_sources([p for p in paths if p.exists()])
    # Parse logs first (config lines can inform capture config resolution).
    log_cache = {}
    log_infos = []
    for lp in logs:
        try:
            info = parse_log_text(lp)
            log_cache[str(lp.resolve())] = info
            log_infos.append(info)
        except Exception as exc:  # noqa: BLE001
            b.gate(f"log_readable[{Path(lp).name}]", False, str(exc), category="capture")
    # Captures
    capture_pairs = []
    primary_summaries = []
    for entry in captures:
        pair = {"dir": entry["dir"]}
        power_cap = None
        telemetry_cap = None
        log_info = None
        if entry.get("log"):
            rp = str(Path(entry["log"]).resolve())
            log_info = log_cache.get(rp)
        log_conf = log_info.get("config", {}) if log_info else {}
        for slot, path_key in (("power", "power"), ("telemetry", "telemetry")):
            file_path = entry.get(path_key)
            if not file_path:
                continue
            try:
                cap = read_capture_csv(file_path)
            except Exception as exc:  # noqa: BLE001
                b.gate(f"capture_readable[{Path(file_path).name}]", False, str(exc), category="capture")
                continue
            cap["kind"] = slot
            cap["role"] = slot if slot == "power" or not entry.get("power") else "telemetry"
            cfg, src = resolve_config(cap, log_conf)
            summary = evaluate_capture(b, cap, cfg, src, log_info)
            summary["dt_s"] = _median_dt(cap)
            if slot == "power":
                power_cap = cap
            else:
                telemetry_cap = cap
            if summary.get("kind") != "telemetry":
                primary_summaries.append(summary)
            pair[slot] = cap
        capture_pairs.append(pair)
    # Cross-capture checks
    evaluate_cross(b, primary_summaries, capture_pairs)
    # Logs
    evaluate_logs(b, log_infos)
    # JSON artifacts
    for jp in jsons:
        try:
            artifact = parse_json_artifact(jp)
        except Exception as exc:  # noqa: BLE001
            b.gate(f"json_readable[{Path(jp).name}]", False, str(exc), category="study_json")
            continue
        data = artifact["data"]
        if isinstance(data, dict) and data.get("schema") == SCHEMA:
            b.info_check(f"prior_bench_report[{Path(jp).name}]", "previous DriverAssistBench JSON ignored")
            b.sources.append({"kind": "json", "path": str(jp), "bytes": artifact["bytes"]})
            continue
        evaluate_json(b, artifact)
    # Strict coverage + evaluable evidence
    if not b.checks or not any(c["status"] in ("PASS", "FAIL") for c in b.checks):
        b.gate("evaluable_evidence", False, "no evaluable capture, log or JSON evidence", category="capture")
    if strict:
        for cat in REQUIRED_STRICT_COVERAGE:
            if not b.coverage.get(cat):
                b.gate(f"strict_coverage:{cat}", False, f"missing evidence category '{cat}'", category=cat)
    return b


def _median_dt(cap):
    _, dt = dt_series(cap, cap["rows"])
    if dt is None:
        return None
    vals = sorted(v for v in dt[1:] if _finite(v) and v > 0)
    if not vals:
        return None
    return vals[len(vals) // 2]


def render_report(b):
    lines = []
    lines.append(f"TOUR ASSIST BENCH v{VERSION}")
    lines.append(f"Sources: {len(b.sources)}")
    for s in b.sources:
        lines.append(f"  {s['kind']:7s} {s['path']}"
                     + (f" rows={s['rows']} cols={s['columns']}" if "rows" in s else "")
                     + (f" bytes={s['bytes']}" if "bytes" in s else ""))
    passes = sum(1 for c in b.checks if c["status"] == "PASS")
    fails = b.failures()
    nlog = b.not_logged()
    napp = sum(1 for c in b.checks if c["status"] == "NOT APPLICABLE")
    ninfo = sum(1 for c in b.checks if c["status"] == "INFO")
    lines.append(f"Checks: {passes} passed, {len(fails)} failed, {len(nlog)} not logged, "
                 f"{napp} not applicable, {ninfo} info")
    for cs in b.capture_summaries:
        ident = cs["file"] + (f" ({cs['kind']})" if cs.get("kind") else "")
        bits = [f"rows={cs['rows']}", f"cols={cs['columns']}"]
        if cs.get("physics_mode") is not None:
            bits.append(f"physics_mode={cs['physics_mode']}")
        cfg = cs.get("config", {})
        if cfg:
            bits.append("cfg=" + ",".join(f"{k}={cfg[k]}" for k in ("abs", "ebd", "tc", "esc", "vector", "launch") if k in cfg))
        st = cs.get("straight")
        if st:
            bits.append(f"0-100={st.get('to100_s')} 400m={st.get('time400_s')} "
                        f"300-100={st.get('brake300_100_m')} 100-0={st.get('brake100_m')}")
        lines.append(f"  capture {ident}: " + " ".join(bits))
    if fails:
        lines.append("Failures:")
        for c in fails:
            lines.append(f"  [FAIL] {c['name']}: {c['detail']}")
    if nlog:
        lines.append("Not logged / not available:")
        for c in nlog:
            lines.append(f"  [NOT LOGGED] {c['name']}: {c['detail']}")
    for c in b.checks:
        if c["status"] == "NOT APPLICABLE":
            lines.append(f"  [NOT APPLICABLE] {c['name']}: {c['detail']}")
    lines.append("TOUR ASSIST BENCH PASS" if b.passed() else "TOUR ASSIST BENCH FAIL")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Synthetic self-test
# ---------------------------------------------------------------------------

def _fmt(v, digits=6):
    if isinstance(v, bool):
        return "1" if v else "0"
    if isinstance(v, int):
        return str(v)
    if not math.isfinite(v):
        return "0"
    return f"{v:.{digits}f}"


def _write_csv(path, header, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(header)
        for row in rows:
            w.writerow([_fmt(row.get(h, 0.0)) for h in header])


def _straight_profile(dt=1.0 / 120.0):
    """Synthetic straight capture trajectory matching the merged-main baseline."""
    c0 = 14.086335853214539
    c1 = 0.0006717988738145569
    knots = [(0.0, 0.0), (2.38202, 27.7777778), (5.865264, 55.5555556),
             (9.25365, 70.23075), (14.01461, 83.3333333)]
    bval = -3.59461202811949

    def accel(t):
        x = 0.0
        for idx, ((ta, va), (tb, vb)) in enumerate(zip(knots, knots[1:])):
            T = tb - ta
            a0 = (vb - va) / T
            bcoef = bval if idx < 3 else 0.0
            if t <= tb or idx == len(knots) - 2:
                s = t - ta
                if s < 0:
                    return va, x
                v = va + a0 * s + bcoef * (s * s / (2.0 * T) - s / 2.0)
                xx = x + va * s + 0.5 * a0 * s * s + bcoef * (s ** 3 / (6.0 * T) - s * s / 4.0)
                return v, xx
            s = T
            x += va * s + 0.5 * a0 * s * s + bcoef * (s ** 3 / (6.0 * T) - s * s / 4.0)
        return knots[-1][1], x

    vterm = 361.836526 / 3.6
    t300 = 14.01461
    tau = 4.0

    def accel2(t):
        if t <= t300:
            return accel(t)
        v0, x0 = accel(t300)
        s = t - t300
        e = math.exp(-s / tau)
        return vterm - (vterm - v0) * e, x0 + vterm * s - (vterm - v0) * tau * (1.0 - e)

    v62, x62 = accel2(62.0)
    vbrake = 301.8 / 3.6
    Tcoast = 10.0

    def x_at(t):
        if t <= 62.0:
            return accel2(t)
        s = t - 62.0
        a = (vbrake - v62) / Tcoast
        return v62 + a * s, x62 + v62 * s + 0.5 * a * s * s

    rows = []
    t = 0.0
    while t < 2.0 - 1e-9:
        rows.append((t, 0.0, 0.0, 0.0, 0.0, "idle"))
        t += dt
    ts = t
    while t < 62.0 - 1e-9:
        v, x = accel2(t - ts)
        rows.append((t, v, x, 1.0, 0.0, "accel"))
        t += dt
    while t < 72.0 - 1e-9:
        v, x = x_at(t)
        rows.append((t, v, x, 0.0, 0.0, "coast"))
        t += dt
    v, x = x_at(72.0)
    rows.append((t, v, x, 0.0, 1.0, "brake"))
    t += dt
    tbrake = t - dt
    while v > 0.05:
        h = dt / 8.0
        for _ in range(8):
            def f(vv):
                return -(c0 + c1 * vv * vv)
            k1 = f(v)
            x += v * h
            v = max(0.0, v + h * f(v + 0.5 * h * k1))
        rows.append((t, v, x, 0.0, 1.0, "brake"))
        t += dt
    return rows, tbrake, c0, c1


def _build_full_straight(path, cols_out=None):
    rows_prof, tbrake, c0, c1 = _straight_profile()
    m = 2435.0
    R = 0.35
    header = (["time_s", "dt_s", "x_m", "y_m", "vx_mps", "yaw_deg", "yaw_rate_dps", "throttle",
               "brake", "front_deg", "body_slip_deg", "drive_N", "brake_N", "regen_N", "rolling_N",
               "drive_kW", "regen_kW", "dc_kW", "physics_mode",
               "aero_drag_N", "aero_front_N", "aero_rear_N",
               "loop_normal_N", "loop_gravity_N", "loop_aero_down_N", "loop_aero_drag_N",
               "loop_tire_fx_N", "loop_tire_fy_N", "loop_clamped", "loop_force_lag_frames",
               "loop_substeps_frame", "loop_reset_epoch",
               "brake_abs_active", "brake_locked", "abs_enabled", "abs_mode",
               "brake_ebd_front_share", "ebd_enabled", "ebd_base_share", "ebd_rear_share",
               "ebd_front_delta_Nm", "ebd_rear_delta_Nm",
               "assist_tc_cut", "assist_drive_cut", "assist_tc_active", "assist_tc_target_slip",
               "assist_tc_level", "assist_esc_yaw_Nm", "assist_esc_active", "assist_esc_level",
               "assist_esc_max_yaw_Nm", "assist_esc_min_speed_mps", "assist_vector_Nm",
               "assist_vector_level", "assist_launch_scale", "assist_launch_active",
               "assist_launch_stage", "assist_launch_aborted", "assist_launch_level",
               "assist_yaw_target_rads", "assist_yaw_error_rads", "assist_sideslip_rad",
               "assist_tc_events", "assist_esc_events", "assist_launch_runs", "assist_launch_aborts",
               "brake_warning",
               "hud_abs_active", "hud_ebd_active", "hud_tc_active", "hud_esc_active",
               "hud_vector_active", "hud_launch_active", "hud_assist_warning", "hud_assist_flags"])
    for w in WHEELS:
        header += [f"{w}_load_N", f"{w}_fx_N", f"{w}_fy_N", f"{w}_grip_N", f"{w}_kappa",
                   f"{w}_brake_torque_Nm", f"{w}_brake_regen_Nm", f"{w}_brake_bar",
                   f"{w}_surface", f"{w}_surface_kerb_frac", f"{w}_surface_grass_frac",
                   f"{w}_surface_wet_frac", f"{w}_surface_mu_scale", f"{w}_mu_scale",
                   f"{w}_wheel_omega_rads", f"{w}_omega_slip_ratio", f"{w}_lockup", f"{w}_wheelspin",
                   f"{w}_assist_tc_cut", f"{w}_assist_drive_cut", f"{w}_assist_esc_brake_Nm",
                   f"{w}_assist_tv_brake_Nm", f"{w}_abs_active", f"{w}_abs_duty", f"{w}_abs_cycles",
                   f"{w}_abs_target_slip", f"{w}_abs_slip", f"{w}_abs_scale",
                   f"{w}_ebd_brake_delta_Nm", f"{w}_drive_torque_Nm"]
    out = []
    launch_stage_state = 0
    first_throttle_seen = False
    launch_runs_state = 0
    ebd_prev = 0.668
    for idx, (t, v, x, thr, brk, phase) in enumerate(rows_prof):
        row = {}
        row["time_s"] = t
        row["dt_s"] = 1.0 / 120.0
        row["x_m"] = x
        row["y_m"] = 0.0
        row["vx_mps"] = v
        row["yaw_deg"] = 0.0
        row["yaw_rate_dps"] = 0.0
        row["throttle"] = thr
        row["brake"] = brk
        row["front_deg"] = 0.0
        row["body_slip_deg"] = 0.0
        row["physics_mode"] = 1
        row["aero_drag_N"] = 0.0
        row["aero_front_N"] = 0.0
        row["aero_rear_N"] = 0.0
        row["abs_enabled"] = 1
        row["abs_mode"] = 1
        row["ebd_enabled"] = 1
        row["ebd_base_share"] = 0.668
        row["assist_tc_level"] = 0.25
        row["assist_esc_level"] = 0.35
        row["assist_vector_level"] = 0.30
        row["assist_launch_level"] = 1.0
        row["assist_tc_target_slip"] = 0.11
        row["assist_esc_max_yaw_Nm"] = 900.0
        row["assist_esc_min_speed_mps"] = 8.0
        row["assist_tc_events"] = 0
        row["assist_esc_events"] = 0
        row["assist_launch_runs"] = launch_runs_state
        row["assist_launch_aborts"] = 0
        row["brake_warning"] = 0
        row["assist_yaw_target_rads"] = 0.0
        row["assist_yaw_error_rads"] = 0.0
        row["assist_sideslip_rad"] = 0.0
        row["assist_vector_Nm"] = 0.0
        row["assist_tc_cut"] = 0.0
        row["assist_drive_cut"] = 0.0
        row["assist_tc_active"] = 0
        row["assist_esc_yaw_Nm"] = 0.0
        row["assist_esc_active"] = 0
        row["assist_launch_scale"] = 1.0
        row["assist_launch_active"] = 0
        row["assist_launch_aborted"] = 0
        # Launch stage progression (neutral scale production GT)
        if thr > 0.9 and brk < 0.05 and v < 1.0 and not first_throttle_seen:
            first_throttle_seen = True
            launch_stage_state = 1
            launch_runs_state = 1
            row["assist_launch_runs"] = 1
        if launch_stage_state == 1:
            row["assist_launch_active"] = 1
            row["assist_launch_stage"] = 1
            launch_stage_state = 2
        elif launch_stage_state == 2:
            if v < 28.0:
                row["assist_launch_active"] = 1
                row["assist_launch_stage"] = 2
            else:
                row["assist_launch_active"] = 0
                row["assist_launch_stage"] = 3
                launch_stage_state = 3
        elif launch_stage_state == 3:
            row["assist_launch_stage"] = 3
            launch_stage_state = 4
        else:
            row["assist_launch_stage"] = 0
        # Forces / energy
        if phase == "brake":
            tot_brake = m * (c0 + c1 * v * v)
            fx_w = -tot_brake / 4.0
            row["drive_N"] = 0.0
            row["brake_N"] = tot_brake
            row["rolling_N"] = 0.0
            row["drive_kW"] = 0.0
            row["regen_kW"] = 100.0
            row["dc_kW"] = 2.0 + row["drive_kW"] / (0.97 * 0.928) - 0.8 * row["regen_kW"]
            kappa = -0.09
            brake_torque = abs(fx_w) * R
            row["brake_abs_active"] = 1
            row["brake_locked"] = 0
            row["brake_ebd_front_share"] = 0.668 + 0.037 * min(1.0, max(0.0, (t - tbrake) / 1.0))
            row["ebd_rear_share"] = 1.0 - row["brake_ebd_front_share"]
            front_delta = 1000.0 * (row["brake_ebd_front_share"] - 0.668)
            row["ebd_front_delta_Nm"] = front_delta
            row["ebd_rear_delta_Nm"] = -front_delta
            for w in WHEELS:
                row[f"{w}_abs_active"] = 1 if v > 2.0 else 0
                row[f"{w}_abs_duty"] = 0.9 if v > 2.0 else 0.0
                row[f"{w}_abs_cycles"] = int(max(0.0, (t - tbrake) * 25.0))
                row[f"{w}_abs_target_slip"] = 0.10
                row[f"{w}_abs_slip"] = 0.09
                row[f"{w}_abs_scale"] = 0.85
                row[f"{w}_ebd_brake_delta_Nm"] = front_delta / 2.0 if w in ("fl", "fr") else -front_delta / 2.0
                row[f"{w}_lockup"] = 0
                row[f"{w}_wheelspin"] = 0
        elif phase == "accel":
            fx_w = 1000.0
            row["drive_N"] = 4.0 * fx_w + 100.0
            row["brake_N"] = 0.0
            row["rolling_N"] = 100.0
            row["drive_kW"] = 200.0
            row["regen_kW"] = 0.0
            row["dc_kW"] = 2.0 + row["drive_kW"] / (0.97 * 0.928) - 0.8 * row["regen_kW"]
            kappa = 0.06
            brake_torque = 0.0
            row["brake_abs_active"] = 0
            row["brake_locked"] = 0
            row["brake_ebd_front_share"] = 0.668
            row["ebd_rear_share"] = 0.332
            row["ebd_front_delta_Nm"] = 0.0
            row["ebd_rear_delta_Nm"] = 0.0
            for w in WHEELS:
                row[f"{w}_abs_active"] = 0
                row[f"{w}_abs_duty"] = 0.0
                row[f"{w}_abs_cycles"] = 0
                row[f"{w}_abs_target_slip"] = 0.10
                row[f"{w}_abs_slip"] = 0.06
                row[f"{w}_abs_scale"] = 1.0
                row[f"{w}_ebd_brake_delta_Nm"] = 0.0
                row[f"{w}_lockup"] = 0
                row[f"{w}_wheelspin"] = 0
        elif phase == "coast":
            fx_w = -25.0
            row["drive_N"] = 0.0
            row["brake_N"] = 0.0
            row["rolling_N"] = 100.0
            row["drive_kW"] = 0.0
            row["regen_kW"] = 0.0
            row["dc_kW"] = 2.0
            kappa = 0.0
            brake_torque = 0.0
            row["brake_abs_active"] = 0
            row["brake_locked"] = 0
            row["brake_ebd_front_share"] = 0.668
            row["ebd_rear_share"] = 0.332
            row["ebd_front_delta_Nm"] = 0.0
            row["ebd_rear_delta_Nm"] = 0.0
            for w in WHEELS:
                row[f"{w}_abs_active"] = 0
                row[f"{w}_abs_duty"] = 0.0
                row[f"{w}_abs_cycles"] = 0
                row[f"{w}_abs_target_slip"] = 0.10
                row[f"{w}_abs_slip"] = 0.0
                row[f"{w}_abs_scale"] = 1.0
                row[f"{w}_ebd_brake_delta_Nm"] = 0.0
                row[f"{w}_lockup"] = 0
                row[f"{w}_wheelspin"] = 0
        else:
            fx_w = 0.0
            row["drive_N"] = 0.0
            row["brake_N"] = 0.0
            row["rolling_N"] = 0.0
            row["drive_kW"] = 0.0
            row["regen_kW"] = 0.0
            row["dc_kW"] = 2.0
            kappa = 0.0
            brake_torque = 0.0
            row["brake_abs_active"] = 0
            row["brake_locked"] = 0
            row["brake_ebd_front_share"] = 0.668
            row["ebd_rear_share"] = 0.332
            row["ebd_front_delta_Nm"] = 0.0
            row["ebd_rear_delta_Nm"] = 0.0
            for w in WHEELS:
                row[f"{w}_abs_active"] = 0
                row[f"{w}_abs_duty"] = 0.0
                row[f"{w}_abs_cycles"] = 0
                row[f"{w}_abs_target_slip"] = 0.10
                row[f"{w}_abs_slip"] = 0.0
                row[f"{w}_abs_scale"] = 1.0
                row[f"{w}_ebd_brake_delta_Nm"] = 0.0
                row[f"{w}_lockup"] = 0
                row[f"{w}_wheelspin"] = 0
        # Common loop ledger
        total_load = 4.0 * 5972.5
        total_fx = 4.0 * fx_w
        row["loop_normal_N"] = total_load
        row["loop_gravity_N"] = m * 9.81
        row["loop_aero_down_N"] = 0.0
        row["loop_aero_drag_N"] = 0.0
        row["loop_tire_fx_N"] = total_fx
        row["loop_tire_fy_N"] = 0.0
        row["loop_clamped"] = 0
        row["loop_force_lag_frames"] = 0
        row["loop_substeps_frame"] = 1
        row["loop_reset_epoch"] = 0
        for w in WHEELS:
            row[f"{w}_load_N"] = 5972.5
            row[f"{w}_fx_N"] = fx_w
            row[f"{w}_fy_N"] = 0.0
            row[f"{w}_grip_N"] = max(8000.0, abs(fx_w) + 1500.0)
            row[f"{w}_kappa"] = kappa
            row[f"{w}_brake_torque_Nm"] = brake_torque
            row[f"{w}_brake_regen_Nm"] = 250.0 if (phase == "brake" and v > 0.05) else 0.0
            row[f"{w}_brake_bar"] = 90.0 if (phase == "brake" and v > 0.05) else 0.0
            row[f"{w}_surface"] = 0
            row[f"{w}_surface_kerb_frac"] = 0.0
            row[f"{w}_surface_grass_frac"] = 0.0
            row[f"{w}_surface_wet_frac"] = 0.0
            row[f"{w}_surface_mu_scale"] = 1.0
            row[f"{w}_mu_scale"] = 1.0
            slip_ratio = kappa
            omega = v / R * (1.0 + slip_ratio) if v > 0.01 else 0.0
            row[f"{w}_wheel_omega_rads"] = omega
            row[f"{w}_omega_slip_ratio"] = slip_ratio
            row[f"{w}_assist_tc_cut"] = 0.0
            row[f"{w}_assist_drive_cut"] = 0.0
            row[f"{w}_assist_esc_brake_Nm"] = 0.0
            row[f"{w}_assist_tv_brake_Nm"] = 0.0
            row[f"{w}_drive_torque_Nm"] = max(0.0, fx_w) * R
        # HUD flags mirror state
        hud_abs = row["brake_abs_active"]
        ebd_active = 1 if (brk > 0.05 and abs(row["brake_ebd_front_share"] - 0.668) > 0.002) else 0
        hud_ebd = ebd_active
        hud_tc = row["assist_tc_active"]
        hud_esc = row["assist_esc_active"]
        hud_vector = 1 if abs(row["assist_vector_Nm"]) > 1.0 else 0
        hud_launch = row["assist_launch_active"]
        hud_warn = row["brake_warning"]
        row["hud_abs_active"] = hud_abs
        row["hud_ebd_active"] = hud_ebd
        row["hud_tc_active"] = hud_tc
        row["hud_esc_active"] = hud_esc
        row["hud_vector_active"] = hud_vector
        row["hud_launch_active"] = hud_launch
        row["hud_assist_warning"] = hud_warn
        row["hud_assist_flags"] = (int(hud_abs) | (int(hud_ebd) << 1) | (int(hud_tc) << 2) |
                                   (int(hud_esc) << 3) | (int(hud_vector) << 4) |
                                   (int(hud_launch) << 5) | (int(hud_warn) << 6))
        out.append(row)
    _write_csv(path, header, out)
    return header, out


def _write_telemetry_like(path, full_header, full_rows, shift=0.0, drop_last=0):
    tcols = ["time_s", "dt_ms", "speed_kph", "throttle", "brake", "front_deg", "yaw_rate_deg_s",
             "body_slip_deg", "physics_mode", "assist_tc_cut", "assist_drive_cut", "assist_tc_active",
             "assist_esc_yaw_Nm", "assist_esc_active", "assist_launch_scale",
             "brake_abs_active", "brake_locked", "brake_ebd_front_share"]
    for w in WHEELS:
        tcols += [f"{w}_abs_active", f"{w}_abs_duty", f"{w}_abs_cycles", f"{w}_relax_kappa",
                  f"{w}_brake_torque_Nm", f"{w}_fx_N", f"{w}_fy_N", f"{w}_grip_N", f"{w}_load_N"]
    rows = full_rows[:-drop_last] if drop_last else full_rows
    out = []
    for r in rows:
        tr = {}
        for c in tcols:
            if c == "time_s":
                tr[c] = r["time_s"] + shift
            elif c == "dt_ms":
                tr[c] = r["dt_s"] * 1000.0
            elif c == "speed_kph":
                tr[c] = r["vx_mps"] * 3.6
            elif c == "yaw_rate_deg_s":
                tr[c] = r["yaw_rate_dps"]
            elif c.endswith("_relax_kappa"):
                tr[c] = r.get(c.replace("_relax_kappa", "_kappa"), 0.0)
            else:
                tr[c] = r.get(c, 0.0)
        out.append(tr)
    _write_csv(path, tcols, out)


def _build_abs_off_capture(path):
    _, tbrake, c0, c1 = _straight_profile()
    m = 2435.0
    R = 0.35
    dt = 1.0 / 120.0
    header = ["time_s", "dt_s", "x_m", "y_m", "vx_mps", "throttle", "brake", "front_deg",
              "yaw_rate_dps", "body_slip_deg", "drive_N", "brake_N", "regen_N", "rolling_N",
              "drive_kW", "regen_kW", "dc_kW", "physics_mode", "abs_enabled", "abs_mode",
              "brake_abs_active", "brake_locked", "abs_target_slip", "assist_tc_level",
              "assist_esc_level", "assist_launch_level", "assist_vector_level",
              "ebd_enabled", "brake_ebd_front_share", "ebd_base_share",
              "assist_launch_scale", "assist_launch_active", "assist_launch_stage",
              "assist_tc_cut", "assist_drive_cut", "assist_esc_yaw_Nm", "assist_vector_Nm",
              "hud_abs_active", "hud_tc_active", "hud_esc_active", "hud_launch_active",
              "hud_ebd_active", "hud_vector_active"]
    for w in WHEELS:
        header += [f"{w}_load_N", f"{w}_fx_N", f"{w}_fy_N", f"{w}_grip_N", f"{w}_kappa",
                   f"{w}_brake_torque_Nm", f"{w}_abs_active", f"{w}_abs_duty", f"{w}_lockup",
                   f"{w}_wheel_omega_rads", f"{w}_surface_kerb_frac", f"{w}_surface_grass_frac",
                   f"{w}_surface_wet_frac", f"{w}_surface_mu_scale"]
    rows = []
    v = 301.8 / 3.6
    x = 0.0
    t = 0.0
    while v > 0.05:
        row = {"time_s": t, "dt_s": dt, "x_m": x, "y_m": 0.0, "vx_mps": v, "throttle": 0.0,
               "brake": 1.0, "front_deg": 0.0, "yaw_rate_dps": 0.0, "body_slip_deg": 0.0,
               "physics_mode": 1, "abs_enabled": 0, "abs_mode": 0, "brake_abs_active": 0,
               "brake_locked": 1 if v > 2.0 else 0, "abs_target_slip": 0.0,
               "assist_tc_level": 0.0, "assist_esc_level": 0.0, "assist_launch_level": 0.0,
               "assist_vector_level": 0.0, "ebd_enabled": 0, "brake_ebd_front_share": 0.668,
               "ebd_base_share": 0.668, "assist_launch_scale": 1.0, "assist_launch_active": 0,
               "assist_launch_stage": 0, "assist_tc_cut": 0.0, "assist_drive_cut": 0.0,
               "assist_esc_yaw_Nm": 0.0, "assist_vector_Nm": 0.0, "hud_abs_active": 0,
               "hud_tc_active": 0, "hud_esc_active": 0, "hud_launch_active": 0,
               "hud_ebd_active": 0, "hud_vector_active": 0}
        tot_brake = m * (c0 + c1 * v * v)
        fx_w = -tot_brake / 4.0
        row.update({"drive_N": 0.0, "brake_N": tot_brake, "regen_N": 0.0, "rolling_N": 0.0,
                    "drive_kW": 0.0, "regen_kW": 0.0, "dc_kW": 2.0})
        kappa = -0.35 if v > 2.0 else -0.05
        for w in WHEELS:
            row[f"{w}_load_N"] = 5972.5
            row[f"{w}_fx_N"] = fx_w
            row[f"{w}_fy_N"] = 0.0
            row[f"{w}_grip_N"] = max(8000.0, abs(fx_w) + 1500.0)
            row[f"{w}_kappa"] = kappa
            row[f"{w}_brake_torque_Nm"] = abs(fx_w) * R
            row[f"{w}_abs_active"] = 0.0
            row[f"{w}_abs_duty"] = 0.0
            row[f"{w}_lockup"] = 1 if v > 2.0 else 0
            row[f"{w}_wheel_omega_rads"] = (v / R * 0.1) if v > 2.0 else 0.0
            row[f"{w}_surface_kerb_frac"] = 0.0
            row[f"{w}_surface_grass_frac"] = 0.0
            row[f"{w}_surface_wet_frac"] = 0.0
            row[f"{w}_surface_mu_scale"] = 1.0
        rows.append(row)
        h = dt / 8.0
        for _ in range(8):
            x += v * h
            v = max(0.0, v + h * (-(c0 + c1 * v * v)))
        t += dt
    _write_csv(path, header, rows)


def _build_tc_capture(path, level, cut_scale=1.0):
    dt = 1.0 / 120.0
    header = ["time_s", "dt_s", "x_m", "y_m", "vx_mps", "throttle", "brake", "front_deg",
              "yaw_rate_dps", "body_slip_deg", "physics_mode", "assist_tc_level",
              "assist_tc_cut", "assist_drive_cut", "assist_tc_active", "assist_tc_target_slip",
              "drive_N", "brake_N", "rolling_N", "dc_kW", "drive_kW", "regen_kW",
              "hud_tc_active"]
    for w in WHEELS:
        header += [f"{w}_load_N", f"{w}_fx_N", f"{w}_fy_N", f"{w}_grip_N", f"{w}_kappa",
                   f"{w}_wheel_omega_rads", f"{w}_omega_slip_ratio", f"{w}_wheelspin",
                   f"{w}_assist_tc_cut", f"{w}_assist_drive_cut", f"{w}_abs_active",
                   f"{w}_lockup"]
    rows = []
    n = 240
    for i in range(n):
        t = i * dt
        v = 18.0 + 2.0 * t
        phase = math.sin(min(1.0, t / 1.2) * math.pi * 0.9)
        slips = {"fl": 0.04, "fr": 0.05, "rl": 0.24 * phase + 0.02, "rr": 0.20 * phase + 0.02}
        if max(slips.values()) < 0.12:
            slips = {"fl": 0.04, "fr": 0.05, "rl": 0.04, "rr": 0.04}
        cuts = {}
        for w in WHEELS:
            excess = max(0.0, (slips[w] - 0.11) / 0.11)
            cut = min(0.60, level * excess * 0.60 * cut_scale) if level > 0 else 0.0
            cuts[w] = cut
        any_cut = max(cuts.values())
        active = 1 if any_cut > 0.001 else 0
        row = {"time_s": t, "dt_s": dt, "x_m": 0.5 * v * t, "y_m": 0.0, "vx_mps": v,
               "throttle": 1.0, "brake": 0.0, "front_deg": 0.0, "yaw_rate_dps": 0.0,
               "body_slip_deg": 0.0, "physics_mode": 1, "assist_tc_level": level,
               "assist_tc_cut": any_cut, "assist_drive_cut": any_cut,
               "assist_tc_active": active, "assist_tc_target_slip": 0.11,
               "hud_tc_active": active, "drive_N": 4100.0, "brake_N": 0.0, "rolling_N": 100.0,
               "dc_kW": 2.0 + 200.0 / (0.97 * 0.928), "drive_kW": 200.0, "regen_kW": 0.0}
        for w in WHEELS:
            kappa = slips[w] if slips[w] > 0.051 else 0.04
            row[f"{w}_load_N"] = 5972.5
            row[f"{w}_fx_N"] = 1000.0
            row[f"{w}_fy_N"] = 0.0
            row[f"{w}_grip_N"] = 8000.0
            row[f"{w}_kappa"] = kappa
            row[f"{w}_wheel_omega_rads"] = v / 0.35 * (1.0 + kappa)
            row[f"{w}_omega_slip_ratio"] = kappa
            row[f"{w}_wheelspin"] = 1 if kappa > 0.18 else 0
            row[f"{w}_assist_tc_cut"] = cuts[w]
            row[f"{w}_assist_drive_cut"] = cuts[w]
            row[f"{w}_abs_active"] = 0
            row[f"{w}_lockup"] = 0
        rows.append(row)
    _write_csv(path, header, rows)


def _build_esc_capture(path, level, flip_sign=False):
    dt = 1.0 / 120.0
    header = ["time_s", "dt_s", "x_m", "y_m", "vx_mps", "throttle", "brake", "front_deg",
              "yaw_deg", "yaw_rate_dps", "body_slip_deg", "physics_mode", "assist_esc_level",
              "assist_esc_yaw_Nm", "assist_esc_active", "assist_esc_max_yaw_Nm",
              "assist_esc_min_speed_mps", "assist_yaw_target_rads", "assist_yaw_error_rads",
              "assist_sideslip_rad", "hud_esc_active"]
    for w in WHEELS:
        header += [f"{w}_assist_esc_brake_Nm", f"{w}_assist_tc_cut", f"{w}_assist_drive_cut"]
    rows = []
    n = 240
    for i in range(n):
        t = i * dt
        v = 25.0
        steer_deg = 5.0 * math.sin(2.0 * math.pi * 0.5 * t)
        steer_rad = math.radians(steer_deg)
        target = v * math.tan(steer_rad) / (3.0 + 0.0022 * v * v)
        yaw_rate = target * 0.45
        error = target - yaw_rate
        moment = level * 900.0 * error / 0.05 if level > 0 else 0.0
        moment = max(-900.0 * level, min(900.0 * level, moment))
        if flip_sign:
            moment = -moment
        active = 1 if abs(moment) > 1.0 else 0
        delta = abs(moment) / 0.85 * 0.35
        front = delta * 0.55
        rear = delta * 0.45
        row = {"time_s": t, "dt_s": dt, "x_m": 10.0 * t, "y_m": 0.0, "vx_mps": v,
               "throttle": 0.5, "brake": 0.0, "front_deg": steer_deg, "yaw_deg": 0.0,
               "yaw_rate_dps": math.degrees(yaw_rate), "body_slip_deg": 1.5,
               "physics_mode": 1, "assist_esc_level": level, "assist_esc_yaw_Nm": moment,
               "assist_esc_active": active, "assist_esc_max_yaw_Nm": 900.0,
               "assist_esc_min_speed_mps": 8.0, "assist_yaw_target_rads": target,
               "assist_yaw_error_rads": error, "assist_sideslip_rad": 0.02,
               "hud_esc_active": active}
        for w in WHEELS:
            row[f"{w}_assist_esc_brake_Nm"] = (front if w in ("fr",) else rear if w == "rr" else 0.0) if moment > 0 else \
                (front if w in ("fl",) else rear if w == "rl" else 0.0) if moment < 0 else 0.0
            row[f"{w}_assist_tc_cut"] = 0.0
            row[f"{w}_assist_drive_cut"] = 0.0
        rows.append(row)
    _write_csv(path, header, rows)


def _build_launch_capture(path, level, mode="complete", bad_scale=False):
    dt = 1.0 / 120.0
    header = ["time_s", "dt_s", "x_m", "y_m", "vx_mps", "throttle", "brake", "front_deg",
              "yaw_rate_dps", "body_slip_deg", "physics_mode", "assist_launch_level",
              "assist_launch_scale", "assist_launch_active", "assist_launch_stage",
              "assist_launch_aborted", "assist_launch_runs", "assist_launch_aborts",
              "hud_launch_active"]
    for w in WHEELS:
        header += [f"{w}_wheelspin", f"{w}_kappa"]
    rows = []
    n = 240
    for i in range(n):
        t = i * dt
        v = 0.0 if i < 2 else min(32.0, (i - 2) * 0.14)
        row = {"time_s": t, "dt_s": dt, "x_m": 0.0, "y_m": 0.0, "vx_mps": v,
               "throttle": 1.0, "brake": 0.0, "front_deg": 0.0, "yaw_rate_dps": 0.0,
               "body_slip_deg": 0.0, "physics_mode": 1, "assist_launch_level": level,
               "assist_launch_scale": 1.0, "assist_launch_active": 0, "assist_launch_stage": 0,
               "assist_launch_aborted": 0, "assist_launch_runs": 0,
               "assist_launch_aborts": 1 if (level > 0 and mode == "abort") else 0,
               "hud_launch_active": 0}
        if level > 0:
            if i < 2:
                stage, active, scale = 1, 1, 0.7
            elif mode == "abort" and i < 40:
                stage, active, scale = 2, 1, min(1.0, 0.7 + (i - 2) * 0.01)
            elif mode == "abort":
                stage, active, scale = 4, 0, 1.0
            elif i < 80:
                stage, active = 2, 1
                scale = min(1.0, 0.7 + (i - 2) / 72.0 * 0.3)
                if bad_scale and 20 <= i < 70:
                    scale = 0.9 - (i - 20) * 0.004
            elif i < 84:
                stage, active, scale = 3, 0, 1.0
            else:
                stage, active, scale = 0, 0, 1.0
            row["assist_launch_stage"] = stage
            row["assist_launch_active"] = active
            row["assist_launch_scale"] = scale
            row["assist_launch_runs"] = 1 if i >= 0 else 0
            row["hud_launch_active"] = active
        rows.append(row)
    _write_csv(path, header, rows)


def _build_compact(path, mutation=None):
    """Small capture used for negative/alias/absent tests."""
    dt = 1.0 / 120.0
    header = ["time_s", "dt_s", "x_m", "y_m", "vx_mps", "throttle", "brake", "front_deg",
              "yaw_rate_dps", "body_slip_deg", "drive_N", "brake_N", "regen_N", "rolling_N",
              "drive_kW", "regen_kW", "dc_kW", "physics_mode"]
    for w in WHEELS:
        header += [f"{w}_load_N", f"{w}_fx_N", f"{w}_fy_N", f"{w}_grip_N", f"{w}_kappa"]
    extra = ["brake_abs_active", "brake_locked", "abs_enabled", "brake_ebd_front_share",
             "ebd_enabled", "assist_tc_cut", "assist_drive_cut", "assist_tc_active",
             "assist_esc_yaw_Nm", "assist_esc_active", "assist_launch_scale",
             "assist_launch_active", "assist_launch_stage", "assist_launch_level",
             "assist_tc_level", "assist_esc_level", "assist_vector_level",
             "hud_abs_active", "hud_tc_active", "hud_esc_active", "hud_launch_active"]
    header += extra
    rows = []
    for i in range(120):
        t = i * dt
        v = max(0.0, 100.0 - 5.0 * t)
        brk = 1.0 if i > 10 else 0.0
        drive_n = 1000.0 if brk == 0 else 0.0
        brake_n = 3000.0 if brk > 0 else 0.0
        rolling_n = 50.0
        sfx = drive_n - brake_n - rolling_n
        fx_w = sfx / 4.0
        kappa = -0.08 if brk > 0 else 0.04
        row = {"time_s": t, "dt_s": dt, "x_m": 0.5 * v * t, "y_m": 0.0, "vx_mps": v,
               "throttle": 0.0 if brk > 0 else 1.0, "brake": brk, "front_deg": 0.0,
               "yaw_rate_dps": 0.0, "body_slip_deg": 0.0, "drive_N": drive_n, "brake_N": brake_n,
               "regen_N": 0.0, "rolling_N": rolling_n, "drive_kW": 50.0 if brk == 0 else 0.0,
               "regen_kW": 0.0, "dc_kW": 2.0 + (50.0 / (0.97 * 0.928) if brk == 0 else 0.0),
               "physics_mode": 1, "brake_abs_active": 1 if brk > 0 else 0, "brake_locked": 0,
               "abs_enabled": 1, "brake_ebd_front_share": 0.668, "ebd_enabled": 1,
               "assist_tc_cut": 0.0, "assist_drive_cut": 0.0, "assist_tc_active": 0,
               "assist_esc_yaw_Nm": 0.0, "assist_esc_active": 0,
               "assist_launch_scale": 1.0, "assist_launch_active": 0, "assist_launch_stage": 0,
               "assist_launch_level": 1.0, "assist_tc_level": 0.25,
               "assist_esc_level": 0.35, "assist_vector_level": 0.30,
               "hud_abs_active": 1 if brk > 0 else 0, "hud_tc_active": 0,
               "hud_esc_active": 0, "hud_launch_active": 0}
        for w in WHEELS:
            row[f"{w}_load_N"] = 5972.5
            row[f"{w}_fx_N"] = fx_w
            row[f"{w}_fy_N"] = 0.0
            row[f"{w}_grip_N"] = max(8000.0, abs(fx_w) + 500.0)
            row[f"{w}_kappa"] = kappa
        if mutation:
            mutation(row, i, t)
        rows.append(row)
    # drop extra columns if requested by mutation marker? keep all by default
    header = _compact_header(header, rows)
    _write_csv(path, header, rows)


def _compact_header(default_header, rows):
    keys = set()
    for r in rows:
        keys.update(r.keys())
    return [h for h in default_header if h in keys] + sorted(k for k in keys if k not in default_header)


def _positive_log_text(include_settings=True):
    tests = list(CHECK_GATE_TESTS) + [
        "UnrealTour.Drive.Assists", "UnrealTour.Drive.BrakeHardware",
        "UnrealTour.Drive.BrakeThermal", "UnrealTour.Drive.BrakeController",
        "UnrealTour.Drive.BrakeDrivetrain", "UnrealTour.Drive.BrakeAero",
        "UnrealTour.Drive.BrakeGrip", "UnrealTour.Drive.BrakeModes",
        "UnrealTour.Drive.BrakeSurface", "UnrealTour.Drive.BrakePlanner",
        "UnrealTour.Drive.BrakeStopSuite", "UnrealTour.Drive.BrakeOverhaul",
        "UnrealTour.Drive.BrakeBench", "UnrealTour.Drive.BrakeIntegration",
        "UnrealTour.Drive.BrakeRobustness", "UnrealTour.Drive.BrakeTelemetry",
        "UnrealTour.Drive.ContactFootprint", "UnrealTour.Drive.PhysicsLoop",
        "UnrealTour.Drive.Aero", "UnrealTour.Drive.Braking",
    ]
    if include_settings:
        tests += ["UnrealTour.Settings.Model", "UnrealTour.Settings.Apply"]
    while len(set(tests)) < 48:
        tests.append(f"UnrealTour.Drive.Synthetic{len(tests)}")
    lines = []
    for p in sorted(set(tests)):
        name = p.split(".")[-1]
        lines.append(f"[2026.12.23-14.53.28:345][601]LogAutomationController: Display: Test Completed. "
                     f"Result={{Success}} Name={{{name}}} Path={{{p}}}")
    lines += [
        "LogTemp: Display: TOUR STRAIGHT PASS 0-100=2.38202 s 400m=9.25365 s/252.831 kph peak=361.837 kph",
        "LogTemp: Display: TOUR BRAKESTOP active_300_100 dist=186.02 m t=3.422 s avg=1.691 g peak=1.918 g at200=68.99 kph surf=273.2 bulk=189.9 pad=184.0 fluid=39.3 fade=0.9982/0.9982 absCyc=19 duty=0.971 regen=1320.39 kJ ebd=0.705 stable=1",
        "LogTemp: Display: TOUR BRAKESTOP active_300_0 dist=212.92 m t=5.406 s avg=1.662 g peak=1.918 g at200=68.99 kph surf=273.2 bulk=189.9 pad=184.0 fluid=39.3 fade=0.9982/0.9982 absCyc=19 duty=0.971 regen=1320.39 kJ ebd=0.705 stable=1",
        "LogTemp: Display: TOUR BRAKESTOP active_200_0 dist=102.09 m t=3.825 s avg=1.516 g peak=1.646 g at200=0.0 kph surf=210.0 bulk=150.0 pad=140.0 fluid=38.0 fade=0.9982/0.9982 absCyc=14 duty=0.960 regen=800.00 kJ ebd=0.700 stable=1",
        "LogTemp: Display: TOUR BRAKESTOP active_100_0 dist=26.90 m t=2.008 s avg=1.462 g peak=1.489 g at200=0.0 kph surf=150.0 bulk=110.0 pad=100.0 fluid=37.0 fade=0.9982/0.9982 absCyc=9 duty=0.950 regen=300.00 kJ ebd=0.690 stable=1",
        "LogTemp: Display: TOUR BRAKESTOP abs_off locked=1 stable=1",
        "LogTemp: Display: TOUR BRAKESTOP rate_spread 300-100=0.431% 100-0=1.485% (min/max 187.38/188.18)",
        "LogTemp: Display: TOUR BRAKESTOP fade100 first=27.65 last=27.65 ratio=1.000 peakPad=163 minFade=0.996",
        "LogTemp: Display: TOUR BRAKESTOP fade300 first=188.07 last=188.84 ratio=1.004 peakPad=714 peakFluid=177 minFade=0.567",
        "LogTemp: Display: TOUR BRAKECTRL keyboard ramp ABS front cycles=19 EBD 0.705 regen 0.95",
        "LogTemp: Display: TOUR BRAKEHW gt3 front disc 7286.6 Nm",
        "LogTemp: Display: TOUR BRAKEINT2 straight 300->100 186.02 m",
        "LogTemp: Display: TOUR ASSISTS modes tc=[0.80 0.55 0.35 0.15 0.00] esc=[0.95 0.80 0.45 0.20 0.00] vec=[0.50 0.42 0.30 0.20 0.00]",
        "LogTemp: Display: TOUR ASSISTS tc cut=0.280 max_step=0.100 events=1 front_cut=0.000",
        "LogTemp: Display: TOUR ASSISTS esc understeer moment=352.0 target=0.0400 err=0.0400 brake=[0.0 50.0 0.0 40.0]",
        "LogTemp: Display: TOUR ASSISTS launch scale=0.7000 repeat=0.00000 unarmed=1.0000 off=1.0000",
        "LogTemp: Display: TOUR ASSIST PASS cases=12",
        "LogTemp: Display: TOUR ASSIST scenario name=abs_on status=PASS lockup_frac=0.0 abs_cycles=19",
        "LogTemp: Display: TOUR ASSIST scenario name=abs_off status=PASS lockup_frac=1.0 max_slip=0.35",
        "LogTemp: Display: TOUR ASSIST scenario name=tc_levels status=PASS cuts=0.0/0.2/0.6",
        "LogTemp: Display: TOUR ASSIST scenario name=esc_sine_lift status=PASS sign_agree=1.0",
        "LogTemp: Display: TOUR ASSIST scenario name=vector_levels status=PASS tv_brake=120.0",
        "LogTemp: Display: TOUR ASSIST scenario name=launch_ramp status=PASS stage=1>2>3",
        "LogTemp: Display: TOUR ASSIST scenario name=ebd_share status=PASS share=0.705",
        "LogTemp: Display: TOUR ASSIST scenario name=wet_surface status=PASS mu=0.92",
        "LogTemp: Display: TOUR ASSIST scenario name=hud_cli_settings status=PASS",
        "LogTemp: Display: TOUR ASSIST config abs=1 ebd=1 tc=0.25 esc=0.35 vector=0.30 launch=1 mode=3 brake_mode=race physics_mode=1",
        "LogTemp: Display: TOUR AI lap=1 time=138.436 s maxKph=271.1 maxError=4.9 m contactLoss=0 RTmax=1.00 LTmax=0.76 steer=-1.00..1.00",
        "LogTemp: Display: TOUR AI lap=2 time=137.917 s maxKph=261.0 maxError=4.9 m contactLoss=0 RTmax=1.00 LTmax=0.76 steer=-1.00..1.00",
        "LogTemp: Display: TOUR AI PASS laps=2 station=0.4 m time=276.353 s",
        "LogTemp: Display: TOUR SMOKE PASS contacts=4 speed=0.00",
        "LogTemp: Display: TOUR PROBE PASS maxKph=156.407 yawDegS=7.274 offsetM=1.696 brakeXM=62.039 contactLoss=0",
        "LogTemp: Display: TOUR LAP PASS time=261.874 s maxError=0.805 m contactLoss=0",
        "LogTemp: Display: TOUR sampling kph=300 hz=30 angle=15 skipped=0/64 impulseErrorPct=0.042 crestErrorCm=0.062 raysPerWheel=22.6 usPerWheel=11.098",
        "LogTemp: Display: TOUR sampling kph=300 hz=60 angle=90 skipped=0/64 impulseErrorPct=0.533 crestErrorCm=0.243 raysPerWheel=9.8 usPerWheel=4.459",
        "LogTemp: Display: TOUR sampling kph=350 hz=120 angle=90 skipped=0/64 impulseErrorPct=0.749 crestErrorCm=0.237 raysPerWheel=7.1 usPerWheel=3.250",
        "LogTemp: Display: TOUR C4 fixed mount cases=3072 misses=0 outsideTolerance=0",
        "LogTemp: Display: TOUR C4 Chaos hz=30 stall=0 steps=108 cases=256 failures=0",
        "LogTemp: Display: TOUR C4 Chaos hz=60 stall=50 steps=108 cases=512 failures=0",
        "LogTemp: Display: TOUR C4 Chaos hz=120 stall=100 steps=108 cases=768 failures=0",
        "LogTemp: Display: TOUR C4 replay PASS cases=3072 failures=0",
        "LogTemp: Display: TOUR C4 reference inertia=X=867.915 Y=4920.729 Z=5611.863",
        "LogTemp: Display: TOUR seams and crossings samples=101610 mismatches=0 wallRejected=1",
        "LogTemp: Display: TOUR contact cost steps=3876 evaluations=32 p99_us=211.298 max_us=315.901 worst8_us=1699.395",
        "LogTemp: Display: TOUR GROUND PASS frames=969 errors=0",
        "LogTemp: Display: TOUR GROUND PASS frames=1938 errors=0",
        "LogTemp: Display: TOUR GROUND PASS frames=3876 errors=0",
        "LogTemp: Display: TOUR FORCE GRAPH PASS",
        "LogTemp: Display: Longitudinal force identity drive-brake-rolling-SumFx max=0.0020 N p99=0.0010 N",
    ]
    return "\n".join(lines) + "\n"


def run_self_test():
    checks = 0
    failures = []

    def ok(cond, label):
        nonlocal checks
        checks += 1
        if not cond:
            failures.append(label)

    def has_check(result, name_contains, status=None, source_contains=None):
        for c in result.checks:
            if name_contains in c["name"]:
                if status is not None and c["status"] != status:
                    continue
                if source_contains is not None and source_contains not in c["name"] and source_contains not in c["detail"]:
                    continue
                return True
        return False

    def get_checks(result, name_contains):
        return [c for c in result.checks if name_contains in c["name"]]

    with tempfile.TemporaryDirectory(prefix="tour_assist_selftest_") as td:
        root = Path(td)
        # 1. Full synthetic straight capture: all positive checks + straight gate.
        full_dir = root / "straight_full"
        full_dir.mkdir()
        full_header, full_rows = _build_full_straight(full_dir / "power.csv")
        (full_dir / "game.log").write_text(
            "LogTemp: Display: TOUR STRAIGHT PASS\n"
            "LogTemp: Display: TOUR brake mode=race\n"
            "LogTemp: Display: TOUR ASSIST config abs=1 ebd=1 tc=0.25 esc=0.35 vector=0.30 launch=1 mode=3 brake_mode=race physics_mode=1\n",
            encoding="utf-8")
        res = analyse_paths([full_dir])
        ok(res.passed(), "full synthetic straight should PASS: " + str([c for c in res.failures()][:3]))
        ok(has_check(res, "straight_baseline:brake300_100_m", "PASS"), "straight 300-100 baseline")
        ok(has_check(res, "straight_baseline:to100_s", "PASS"), "straight 0-100 baseline")
        ok(has_check(res, "straight_baseline:time400_s", "PASS"), "straight 400m baseline")
        ok(has_check(res, "straight_baseline:brake100_m", "PASS"), "straight 100-0 baseline")
        ok(has_check(res, "abs_enabled_active_observed", "PASS"), "ABS active observed")
        ok(has_check(res, "abs_enabled_no_lockup", "PASS"), "ABS no lockup")
        ok(has_check(res, "ebd_share_range", "PASS"), "EBD share range")
        ok(has_check(res, "ebd_delta_sum_zero", "PASS"), "EBD delta sum")
        ok(has_check(res, "ebd_delta_sign", "PASS"), "EBD delta sign")
        ok(has_check(res, "ebd_per_wheel_delta_sum", "PASS"), "EBD per-wheel delta sum")
        ok(has_check(res, "launch_scale_monotonic", "PASS") or has_check(res, "launch_scale_monotonic", "INFO"), "launch monotonic")
        ok(has_check(res, "launch_stage_monotonic", "PASS"), "launch stage monotonic")
        ok(has_check(res, "launch_stage_active_consistency", "PASS"), "launch stage active consistency")
        ok(has_check(res, "launch_activity_observable", "PASS"), "launch activity observable")
        ok(has_check(res, "surface_fraction_range", "PASS"), "surface fraction range")
        ok(has_check(res, "hud_flags_binary", "PASS"), "HUD binary")
        ok(has_check(res, "hud_abs_consistency", "PASS"), "HUD abs consistency")
        ok(has_check(res, "hud_bitmask_matches_flags", "PASS"), "HUD bitmask")
        ok(has_check(res, "force_identity", "PASS"), "force identity")
        ok(has_check(res, "battery_energy_identity", "PASS"), "battery identity")
        ok(has_check(res, "grip_circle", "PASS"), "grip circle")
        ok(has_check(res, "loop_normal_ledger", "PASS"), "loop normal ledger")
        ok(has_check(res, "loop_gravity_ledger", "PASS"), "loop gravity ledger")
        ok(has_check(res, "step3_telemetry_contract", "PASS"), "telemetry contract full")
        ok(has_check(res, "slip_brake_sign", "PASS"), "slip brake sign")
        ok(has_check(res, "slip_drive_sign", "PASS"), "slip drive sign")
        ok(has_check(res, "slip_torque_bounds", "PASS"), "slip torque bounds")
        ok(has_check(res, "straight_stop_monotonic", "PASS"), "stop monotonic")
        ok(has_check(res, "tc_cut_bounds", "PASS"), "TC check evaluated")
        ok(has_check(res, "esc_yaw_bounds", "PASS"), "ESC check evaluated")
        ok(has_check(res, "vector_yaw_bounds", "PASS"), "vector check evaluated")
        ok(res.coverage.get("abs_on"), "abs_on coverage")
        ok(res.coverage.get("tc"), "tc coverage")
        ok(res.coverage.get("esc"), "esc coverage")
        ok(res.coverage.get("vector"), "vector coverage")
        ok(res.coverage.get("launch"), "launch coverage")
        ok(res.coverage.get("ebd"), "ebd coverage")
        ok(res.coverage.get("surface"), "surface coverage")
        ok(res.coverage.get("hud"), "hud coverage")
        ok(res.coverage.get("telemetry_contract"), "telemetry_contract coverage")
        # deterministic JSON payload on repeated analysis
        a1 = analyse_paths([full_dir])
        a2 = analyse_paths([full_dir])
        ok(json.dumps(_payload(a1), sort_keys=True) == json.dumps(_payload(a2), sort_keys=True),
           "deterministic result payload")

        # 1b. Absent optional columns must be reported NOT LOGGED and not fail.
        minimal_dir = root / "minimal"
        minimal_dir.mkdir()
        minimal_header = ["time_s", "dt_s", "x_m", "y_m", "vx_mps", "throttle", "brake", "front_deg",
                          "yaw_rate_dps", "body_slip_deg", "drive_N", "brake_N", "regen_N", "rolling_N",
                          "drive_kW", "regen_kW", "dc_kW", "physics_mode"]
        for w in WHEELS:
            minimal_header += [f"{w}_load_N", f"{w}_fx_N", f"{w}_fy_N", f"{w}_grip_N"]
        minimal_rows = []
        for i in range(20):
            t = i / 120.0
            minimal_rows.append({"time_s": t, "dt_s": 1 / 120.0, "x_m": 0.0, "y_m": 0.0,
                                 "vx_mps": 0.0, "throttle": 0.0, "brake": 0.0, "front_deg": 0.0,
                                 "yaw_rate_dps": 0.0, "body_slip_deg": 0.0, "drive_N": 0.0,
                                 "brake_N": 0.0, "regen_N": 0.0, "rolling_N": 0.0, "drive_kW": 0.0,
                                 "regen_kW": 0.0, "dc_kW": 2.0, "physics_mode": 1,
                                 **{f"{w}_{f}": (5972.5 if f == "load_N" else 0.0)
                                    for w in WHEELS for f in ("load_N", "fx_N", "fy_N", "grip_N")}})
        _write_csv(minimal_dir / "power.csv", minimal_header, minimal_rows)
        res_min = analyse_paths([minimal_dir])
        ok(res_min.passed(), "minimal capture without assist columns should PASS by default")
        ok(has_check(res_min, "abs_behavior", "NOT LOGGED"), "minimal ABS not logged")
        ok(has_check(res_min, "tc_behavior", "NOT LOGGED"), "minimal TC not logged")
        ok(has_check(res_min, "esc_behavior", "NOT LOGGED"), "minimal ESC not logged")
        ok(has_check(res_min, "ebd_share", "NOT LOGGED"), "minimal EBD not logged")
        ok(has_check(res_min, "launch_behavior", "NOT LOGGED"), "minimal launch not logged")
        ok(has_check(res_min, "surface_behavior", "NOT LOGGED"), "minimal surface not logged")
        ok(has_check(res_min, "hud_behavior", "NOT LOGGED"), "minimal HUD not logged")
        res_min_strict = analyse_paths([minimal_dir], strict=True)
        ok(not res_min_strict.passed(), "minimal capture should FAIL strict")
        ok(has_check(res_min_strict, "strict_coverage:straight", "FAIL"), "strict missing straight fails")

        # 2. ABS-off capture: lockup observable via flags/omega/slip; EBD disabled fixed.
        abs_off_dir = root / "abs_off"
        abs_off_dir.mkdir()
        _build_abs_off_capture(abs_off_dir / "power.csv")
        res_off = analyse_paths([abs_off_dir])
        ok(res_off.passed(), "ABS-off synthetic should PASS: " + str([c for c in res_off.failures()][:3]))
        ok(has_check(res_off, "abs_off_lockup_observable", "PASS"), "ABS-off lockup observable")
        ok(has_check(res_off, "abs_off_no_abs_active", "PASS"), "ABS-off no ABS active")
        ok(has_check(res_off, "abs_off_mode_consistency", "PASS"), "ABS-off mode consistency")
        ok(has_check(res_off, "ebd_disabled_fixed_share", "PASS"), "EBD disabled fixed share")
        ok(has_check(res_off, "ebd_disabled_fixed_share", "PASS"), "EBD disabled delta")
        ok(has_check(res_off, "launch_off_inert", "PASS"), "launch off inert")
        ok(has_check(res_off, "tc_off_neutral", "PASS"), "TC off neutral")
        ok(has_check(res_off, "esc_off_neutral", "PASS"), "ESC off neutral")
        ok(res_off.coverage.get("abs_off"), "abs_off coverage")
        res_combo = analyse_paths([full_dir, abs_off_dir])
        ok(res_combo.passed(), "active + ABS-off combined should PASS: " + str([c for c in res_combo.failures()][:3]))
        ok(has_check(res_combo, "abs_on_off_ordering", "PASS"), "ABS on/off ordering PASS")
        # straight rate spread across two captures
        rate_a = root / "rate_a"
        rate_b = root / "rate_b"
        for rd in (rate_a, rate_b):
            rd.mkdir()
            shutil.copyfile(full_dir / "power.csv", rd / "power.csv")
        res_rates = analyse_paths([rate_a, rate_b])
        ok(res_rates.passed(), "rate spread pair should PASS: " + str([c for c in res_rates.failures()][:3]))
        ok(has_check(res_rates, "straight_rate_spread_400m", "PASS"), "straight rate spread PASS")
        # ABS-off with no lockup evidence must FAIL
        bad_off_dir = root / "abs_off_bad"
        bad_off_dir.mkdir()
        _build_abs_off_capture(bad_off_dir / "power.csv")
        # strip lockup evidence: rewrite lockup/omega/slip to non-lock
        txt = (bad_off_dir / "power.csv").read_text().splitlines()
        hdr = txt[0].split(",")
        idx = {h: i for i, h in enumerate(hdr)}
        out_lines = [txt[0]]
        for line in txt[1:]:
            vals = line.split(",")
            for w in WHEELS:
                vals[idx[f"{w}_lockup"]] = "0"
                vals[idx[f"{w}_kappa"]] = "-0.05"
                if f"{w}_wheel_omega_rads" in idx:
                    # make omega match speed
                    v = float(vals[idx["vx_mps"]])
                    vals[idx[f"{w}_wheel_omega_rads"]] = _fmt(v / 0.35)
            vals[idx["brake_locked"]] = "0"
            out_lines.append(",".join(vals))
        (bad_off_dir / "power.csv").write_text("\n".join(out_lines) + "\n")
        res_bad_off = analyse_paths([bad_off_dir])
        ok(not res_bad_off.passed(), "ABS-off without lockup evidence must FAIL")
        ok(has_check(res_bad_off, "abs_off_lockup_observable", "FAIL"), "ABS-off missing lockup FAIL")

        # ABS-on with lockup must FAIL and ABS-on inactive must FAIL
        def abs_on_variant(name, active, lock):
            d = root / name
            d.mkdir()
            _build_abs_off_capture(d / "power.csv")
            lines = (d / "power.csv").read_text().splitlines()
            hdr = lines[0].split(",")
            ix = {h: i for i, h in enumerate(hdr)}
            outl = [lines[0]]
            for k, line in enumerate(lines[1:]):
                vals = line.split(",")
                v = float(vals[ix["vx_mps"]])
                moving = v > 2.0
                vals[ix["abs_enabled"]] = "1"
                vals[ix["abs_mode"]] = "1"
                vals[ix["brake_abs_active"]] = "1" if (moving and active) else "0"
                for w in WHEELS:
                    vals[ix[f"{w}_abs_active"]] = "1" if (moving and active) else "0"
                    vals[ix[f"{w}_abs_duty"]] = "0.9" if (moving and active) else "0.0"
                    if not lock:
                        vals[ix[f"{w}_lockup"]] = "0"
                        vals[ix[f"{w}_kappa"]] = "-0.05"
                        vals[ix[f"{w}_wheel_omega_rads"]] = _fmt(v / 0.35)
                if not lock:
                    vals[ix["brake_locked"]] = "0"
                outl.append(",".join(vals))
            (d / "power.csv").write_text("\n".join(outl) + "\n")
            return analyse_paths([d])

        res_bad_lock = abs_on_variant("abs_bad_lock", active=True, lock=True)
        ok(not res_bad_lock.passed(), "ABS-on with lockup should FAIL")
        ok(has_check(res_bad_lock, "abs_enabled_no_lockup", "FAIL"), "ABS-on lockup FAIL")
        res_bad_inact = abs_on_variant("abs_bad_inactive", active=False, lock=False)
        ok(not res_bad_inact.passed(), "ABS-on inactive should FAIL")
        ok(has_check(res_bad_inact, "abs_enabled_active_observed", "FAIL"), "ABS-on inactive FAIL")

        # 3. TC level ordering and per-wheel distribution.
        tc_dirs = []
        for lvl, tag in ((0.0, "tc0"), (0.25, "tc25"), (0.80, "tc80")):
            d = root / tag
            d.mkdir()
            _build_tc_capture(d / "power.csv", lvl)
            tc_dirs.append(d)
        res_tc = analyse_paths(tc_dirs)
        ok(res_tc.passed(), "TC levels should PASS: " + str([c for c in res_tc.failures()][:3]))
        ok(has_check(res_tc, "level_ordering_tc", "PASS"), "TC level ordering PASS")
        ok(has_check(res_tc, "tc_off_neutral", "PASS"), "TC level 0 neutral")
        ok(has_check(res_tc, "tc_aggregate_matches_wheels", "PASS"), "TC aggregate matches wheels")
        ok(has_check(res_tc, "tc_per_wheel_distribution", "PASS"), "TC per-wheel distribution")
        ok(has_check(res_tc, "tc_cuts_spinning_wheels", "PASS"), "TC cuts spinning wheels")
        ok(has_check(res_tc, "tc_cut_slip_rank", "PASS"), "TC cut slip rank")
        ok(res_tc.coverage.get("mode_order"), "mode_order coverage from TC levels")
        bad_tc_dir = root / "tc80_bad"
        bad_tc_dir.mkdir()
        _build_tc_capture(bad_tc_dir / "power.csv", 0.80, cut_scale=0.05)
        res_tc_bad = analyse_paths([root / "tc0", root / "tc25", bad_tc_dir])
        ok(not res_tc_bad.passed(), "TC ordering violation should FAIL")
        ok(has_check(res_tc_bad, "level_ordering_tc", "FAIL"), "TC ordering FAIL")

        # 4. ESC levels, off neutral, sign and response proxies.
        esc_dirs = []
        for lvl, tag in ((0.0, "esc0"), (0.35, "esc35"), (0.80, "esc80")):
            d = root / tag
            d.mkdir()
            _build_esc_capture(d / "power.csv", lvl)
            esc_dirs.append(d)
        res_esc = analyse_paths(esc_dirs)
        ok(res_esc.passed(), "ESC levels should PASS: " + str([c for c in res_esc.failures()][:3]))
        ok(has_check(res_esc, "level_ordering_esc", "PASS"), "ESC level ordering PASS")
        ok(has_check(res_esc, "esc_off_neutral", "PASS"), "ESC off neutral")
        ok(has_check(res_esc, "esc_yaw_response_proxy", "PASS"), "ESC response proxy")
        ok(has_check(res_esc, "esc_yaw_moment_sign_proxy", "PASS"), "ESC sign proxy")
        ok(has_check(res_esc, "esc_brake_delta_sign", "PASS"), "ESC brake delta sign")
        esc_bad_sign = root / "esc_bad_sign"
        esc_bad_sign.mkdir()
        _build_esc_capture(esc_bad_sign / "power.csv", 0.80, flip_sign=True)
        res_esc_bad = analyse_paths([esc_bad_sign])
        ok(not res_esc_bad.passed(), "ESC sign mismatch should FAIL")
        ok(has_check(res_esc_bad, "esc_yaw_moment_sign_proxy", "FAIL"), "ESC sign mismatch FAIL")
        esc_bad_off = root / "esc_bad_off"
        esc_bad_off.mkdir()
        _build_esc_capture(esc_bad_off / "power.csv", 0.0)
        # mutate active on level 0
        tlines = (esc_bad_off / "power.csv").read_text().splitlines()
        hdr = tlines[0].split(",")
        ix = {h: i for i, h in enumerate(hdr)}
        outl = [tlines[0]]
        for line in tlines[1:]:
            vals = line.split(",")
            vals[ix["assist_esc_yaw_Nm"]] = "50.0"
            vals[ix["assist_esc_active"]] = "1"
            outl.append(",".join(vals))
        (esc_bad_off / "power.csv").write_text("\n".join(outl) + "\n")
        res_esc_offbad = analyse_paths([esc_bad_off])
        ok(not res_esc_offbad.passed(), "ESC off nonzero should FAIL")
        ok(has_check(res_esc_offbad, "esc_off_neutral", "FAIL"), "ESC off neutral FAIL")

        # 5. Launch levels/monotonic/abort/off.
        la1 = root / "launch1"
        la1.mkdir()
        _build_launch_capture(la1 / "power.csv", 1.0, "complete")
        la0 = root / "launch0"
        la0.mkdir()
        _build_launch_capture(la0 / "power.csv", 0.0, "complete")
        res_launch = analyse_paths([la1, la0])
        ok(res_launch.passed(), "launch should PASS: " + str([c for c in res_launch.failures()][:3]))
        ok(has_check(res_launch, "launch_scale_monotonic", "PASS"), "launch scale monotonic")
        ok(has_check(res_launch, "launch_scale_reset", "PASS"), "launch scale reset")
        ok(has_check(res_launch, "launch_stage_monotonic", "PASS"), "launch stage monotonic")
        ok(has_check(res_launch, "launch_stage_active_consistency", "PASS"), "launch stage/active consistency")
        ok(has_check(res_launch, "launch_off_inert", "PASS"), "launch off inert in launch0")
        ok(has_check(res_launch, "level_ordering_launch", "PASS"), "launch level ordering")
        la_abort = root / "launch_abort"
        la_abort.mkdir()
        _build_launch_capture(la_abort / "power.csv", 1.0, "abort")
        res_abort = analyse_paths([la_abort])
        ok(res_abort.passed(), "launch abort should PASS: " + str([c for c in res_abort.failures()][:3]))
        ok(has_check(res_abort, "launch_aborted_stage_consistency", "PASS"), "launch aborted consistency")
        la_bad = root / "launch_bad"
        la_bad.mkdir()
        _build_launch_capture(la_bad / "power.csv", 1.0, "complete", bad_scale=True)
        res_launch_bad = analyse_paths([la_bad])
        ok(not res_launch_bad.passed(), "launch decreasing scale should FAIL")
        ok(has_check(res_launch_bad, "launch_scale_monotonic", "FAIL"), "launch monotonic FAIL")

        # 6. EBD range/slew negatives.
        ebd_bad_dir = root / "ebd_bad_range"
        ebd_bad_dir.mkdir()
        _build_abs_off_capture(ebd_bad_dir / "power.csv")
        el = (ebd_bad_dir / "power.csv").read_text().splitlines()
        hdr = el[0].split(",")
        ix = {h: i for i, h in enumerate(hdr)}
        outl = [el[0]]
        for line in el[1:]:
            vals = line.split(",")
            vals[ix["ebd_enabled"]] = "1"
            vals[ix["brake_ebd_front_share"]] = "0.90"
            outl.append(",".join(vals))
        (ebd_bad_dir / "power.csv").write_text("\n".join(outl) + "\n")
        res_ebd_bad = analyse_paths([ebd_bad_dir])
        ok(not res_ebd_bad.passed(), "EBD share 0.90 should FAIL")
        ok(has_check(res_ebd_bad, "ebd_share_range", "FAIL"), "EBD range FAIL")
        ebd_slew_dir = root / "ebd_bad_slew"
        ebd_slew_dir.mkdir()
        _build_abs_off_capture(ebd_slew_dir / "power.csv")
        sl = (ebd_slew_dir / "power.csv").read_text().splitlines()
        hdr = sl[0].split(",")
        ix = {h: i for i, h in enumerate(hdr)}
        outl = [sl[0]]
        for k, line in enumerate(sl[1:]):
            vals = line.split(",")
            vals[ix["ebd_enabled"]] = "1"
            vals[ix["brake_ebd_front_share"]] = "0.55" if k % 2 == 0 else "0.76"
            outl.append(",".join(vals))
        (ebd_slew_dir / "power.csv").write_text("\n".join(outl) + "\n")
        res_ebd_slew = analyse_paths([ebd_slew_dir])
        ok(has_check(res_ebd_slew, "ebd_share_slew", "FAIL"), "EBD slew FAIL")
        ok(not res_ebd_slew.passed(), "EBD slew violation should FAIL")

        # 7. Surface/HUD negatives and alias names.
        surf_bad = root / "surface_bad"
        surf_bad.mkdir()
        _build_abs_off_capture(surf_bad / "power.csv")
        sb = (surf_bad / "power.csv").read_text().splitlines()
        hdr = sb[0].split(",")
        ix = {h: i for i, h in enumerate(hdr)}
        outl = [sb[0]]
        for line in sb[1:]:
            vals = line.split(",")
            vals[ix["fl_surface_kerb_frac"]] = "0.80"
            vals[ix["fl_surface_grass_frac"]] = "0.50"
            vals[ix["hud_abs_active"]] = "1"
            vals[ix["brake_abs_active"]] = "0"
            outl.append(",".join(vals))
        (surf_bad / "power.csv").write_text("\n".join(outl) + "\n")
        res_surf_bad = analyse_paths([surf_bad])
        ok(not res_surf_bad.passed(), "surface sum/HUD mismatch should FAIL")
        ok(has_check(res_surf_bad, "surface_fraction_range", "FAIL"), "surface sum FAIL")
        ok(has_check(res_surf_bad, "hud_abs_consistency", "FAIL"), "HUD abs mismatch FAIL")
        # surface mu out of range
        mu_bad = root / "mu_bad"
        mu_bad.mkdir()
        _build_abs_off_capture(mu_bad / "power.csv")
        mb = (mu_bad / "power.csv").read_text().splitlines()
        hdr = mb[0].split(",")
        ix = {h: i for i, h in enumerate(hdr)}
        outl = [mb[0]]
        for line in mb[1:]:
            vals = line.split(",")
            vals[ix["fl_surface_mu_scale"]] = "5.0"
            outl.append(",".join(vals))
        (mu_bad / "power.csv").write_text("\n".join(outl) + "\n")
        res_mu_bad = analyse_paths([mu_bad])
        ok(has_check(res_mu_bad, "surface_mu_range", "FAIL"), "surface mu FAIL")

        # Alias / alternate new column names recognized.
        alias_dir = root / "alias"
        alias_dir.mkdir()
        _build_tc_capture(alias_dir / "power.csv", 0.25)
        al = (alias_dir / "power.csv").read_text()
        for w in WHEELS:
            al = al.replace(f"{w}_kappa", f"{w}_slip_ratio")
            al = al.replace(f"{w}_wheel_omega_rads", f"{w}_wheel_omega")
        al_lines = al.splitlines()
        hdr = al_lines[0].split(",")
        # rename aggregate tc_cut -> tcs_cut
        hdr = ["tcs_cut" if h == "assist_tc_cut" else h for h in hdr]
        # insert tcs_cut if not present (it is present)
        (alias_dir / "power.csv").write_text("\n".join([",".join(hdr)] + al_lines[1:]) + "\n")
        res_alias = analyse_paths([alias_dir])
        ok(res_alias.passed(), "alias capture should PASS: " + str([c for c in res_alias.failures()][:3]))
        ok(has_check(res_alias, "tc_cut_bounds", "PASS"), "alias TC recognized")
        ok(has_check(res_alias, "slip_bounds", "PASS"), "alias slip recognized")

        # 8. Identities / telemetry alignment negatives.
        id_bad = root / "identity_bad"
        id_bad.mkdir()
        _build_compact(id_bad / "power.csv")
        il = (id_bad / "power.csv").read_text().splitlines()
        hdr = il[0].split(",")
        ix = {h: i for i, h in enumerate(hdr)}
        outl = [il[0]]
        for k, line in enumerate(il[1:]):
            vals = line.split(",")
            if k == 5:
                vals[ix["drive_N"]] = "9999.0"
                vals[ix["dc_kW"]] = "999.0"
                vals[ix["fl_grip_N"]] = "1.0"
                vals[ix["fl_kappa"]] = "0.20"
            outl.append(",".join(vals))
        (id_bad / "power.csv").write_text("\n".join(outl) + "\n")
        res_id_bad = analyse_paths([id_bad])
        ok(not res_id_bad.passed(), "identity corruption should FAIL")
        ok(has_check(res_id_bad, "force_identity", "FAIL"), "force identity FAIL")
        ok(has_check(res_id_bad, "battery_energy_identity", "FAIL"), "battery identity FAIL")
        ok(has_check(res_id_bad, "grip_circle", "FAIL"), "grip circle FAIL")
        # telemetry alignment positive + negative
        align_dir = root / "align"
        align_dir.mkdir()
        _write_csv(align_dir / "power.csv", full_header, full_rows[:600])
        # build matching telemetry from full rows (only subset rows to keep test small)
        _write_csv(align_dir / "telemetry.csv",
                   ["time_s", "dt_ms", "speed_kph", "throttle", "brake", "physics_mode"],
                   [{"time_s": r["time_s"], "dt_ms": r["dt_s"] * 1000.0,
                     "speed_kph": r["vx_mps"] * 3.6, "throttle": r["throttle"],
                     "brake": r["brake"], "physics_mode": 1} for r in full_rows[:600]])
        res_align = analyse_paths([align_dir])
        ok(has_check(res_align, "telemetry_alignment", "PASS"), "telemetry alignment PASS")
        shift_dir = root / "align_bad"
        shift_dir.mkdir()
        _write_csv(shift_dir / "power.csv", full_header, full_rows[:600])
        _write_csv(shift_dir / "telemetry.csv",
                   ["time_s", "dt_ms", "speed_kph", "throttle", "brake", "physics_mode"],
                   [{"time_s": r["time_s"] + 0.5, "dt_ms": r["dt_s"] * 1000.0,
                     "speed_kph": r["vx_mps"] * 3.6, "throttle": r["throttle"],
                     "brake": r["brake"], "physics_mode": 1} for r in full_rows[:600]])
        res_shift = analyse_paths([shift_dir])
        ok(has_check(res_shift, "telemetry_alignment", "FAIL"), "telemetry alignment FAIL")

        # 9. Logs positive (all categories) and negatives.
        log_dir = root / "logs"
        log_dir.mkdir()
        good_log = log_dir / "Automated.log"
        good_log.write_text(_positive_log_text(), encoding="utf-8")
        force_md = log_dir / "race60-force-report.md"
        force_md.write_text("# Force graph report\n\n**Verdict: `TOUR FORCE GRAPH PASS`**\n\n"
                            "| Longitudinal force identity drive-brake-rolling-SumFx | 17433 | 0.000 | 0.000 | 0.001 | 0.002 | 0.002 | N |\n"
                            "Longitudinal force identity max=0.0020 N\n", encoding="utf-8")
        res_log = analyse_paths([good_log, force_md])
        ok(res_log.passed(), "positive log should PASS: " + str([c for c in res_log.failures()][:3]))
        ok(has_check(res_log, "editor_tests", "PASS"), "editor tests PASS")
        ok(has_check(res_log, "check_cmd_gate_tests", "PASS"), "Check.cmd gate tests")
        ok(has_check(res_log, "autodrive_2lap", "PASS"), "AutoDrive 2-lap PASS")
        ok(has_check(res_log, "abs_off_lockup", "PASS"), "ABS-off log lockup")
        ok(has_check(res_log, "brake_stop:active_300_100", "PASS"), "brake stop active 300-100")
        ok(has_check(res_log, "brake_rate_spread", "PASS"), "brake rate spread")
        ok(has_check(res_log, "brake_fade300", "PASS"), "brake fade300")
        ok(has_check(res_log, "assist_modes_order", "PASS"), "assist modes order")
        ok(has_check(res_log, "assist_scenarios", "PASS"), "assist scenarios")
        ok(has_check(res_log, "assist_markers", "PASS"), "assist markers")
        ok(has_check(res_log, "ground_gates", "PASS"), "ground gates PASS")
        ok(has_check(res_log, "ground_rates", "PASS"), "ground rates PASS")
        ok(has_check(res_log, "sampling_accuracy", "PASS"), "sampling accuracy PASS")
        ok(has_check(res_log, "seams_crossings", "PASS"), "seams PASS")
        ok(has_check(res_log, "contact_cost_budget", "PASS"), "contact cost PASS")
        ok(has_check(res_log, "c4_fixed_mount", "PASS"), "C4 fixed PASS")
        ok(has_check(res_log, "c4_replay", "PASS"), "C4 replay PASS")
        ok(has_check(res_log, "c4_chaos", "PASS"), "C4 chaos PASS")
        ok(has_check(res_log, "force_graph", "PASS"), "force graph PASS")
        ok(has_check(res_log, "check_cmd_extras", "PASS"), "Check.cmd extras PASS")
        for cat in ("check_cmd", "brake", "autodrive", "c4", "ground", "ground_rates",
                    "force_graph", "assist", "mode_order", "abs_off"):
            ok(res_log.coverage.get(cat), f"log coverage {cat}")
        # Negative logs (each mutation should fail)
        def log_variant(name, old, new):
            txt = _positive_log_text()
            if old not in txt:
                return None
            d = log_dir / name
            d.mkdir()
            p = d / "Automated.log"
            p.write_text(txt.replace(old, new), encoding="utf-8")
            return analyse_paths([p])

        r = log_variant("neg_c4", "misses=0 outsideTolerance=0", "misses=1 outsideTolerance=0")
        ok(r is not None and not r.passed() and has_check(r, "c4_fixed_mount", "FAIL"), "C4 miss FAIL")
        r = log_variant("neg_ground", "TOUR GROUND PASS frames=1938 errors=0", "TOUR GROUND FAIL frames=1938 errors=1")
        ok(r is not None and not r.passed() and has_check(r, "ground_gates", "FAIL"), "Ground FAIL")
        r = log_variant("neg_ai", "TOUR AI lap=1 time=138.436 s", "TOUR AI lap=1 time=150.000 s")
        ok(r is not None and not r.passed() and has_check(r, "autodrive_2lap", "FAIL"), "AutoDrive slow FAIL")
        r = log_variant("neg_tests", "Result={Success} Name={Bench} Path={UnrealTour.Audio.Bench}",
                        "Result={Fail} Name={Bench} Path={UnrealTour.Audio.Bench}")
        ok(r is not None and not r.passed() and has_check(r, "editor_tests", "FAIL"), "test failure FAIL")
        r = log_variant("neg_sampling", "impulseErrorPct=0.749", "impulseErrorPct=3.500")
        ok(r is not None and not r.passed() and has_check(r, "sampling_accuracy", "FAIL"), "sampling FAIL")
        r = log_variant("neg_abs_off_log", "TOUR BRAKESTOP abs_off locked=1 stable=1",
                        "TOUR BRAKESTOP abs_off locked=0 stable=1")
        ok(r is not None and not r.passed() and has_check(r, "abs_off_lockup", "FAIL"), "ABS-off log lockup FAIL")
        r = log_variant("neg_modes", "tc=[0.80 0.55 0.35 0.15 0.00]", "tc=[0.00 0.55 0.35 0.15 0.80]")
        ok(r is not None and not r.passed() and has_check(r, "assist_modes_order", "FAIL"), "modes order FAIL")
        r = log_variant("neg_cost", "p99_us=211.298", "p99_us=900.000")
        ok(r is not None and not r.passed() and has_check(r, "contact_cost_budget", "FAIL"), "contact cost FAIL")
        r = log_variant("neg_scenario", "name=abs_on status=PASS", "name=abs_on status=FAIL")
        ok(r is not None and not r.passed() and has_check(r, "assist_scenarios", "FAIL"), "assist scenario FAIL")
        # force graph FAIL markdown
        bad_md = log_dir / "bad-force.md"
        bad_md.write_text("**Verdict: `TOUR FORCE GRAPH FAIL`**\n", encoding="utf-8")
        res_fg_bad = analyse_paths([bad_md])
        ok(has_check(res_fg_bad, "force_graph", "FAIL"), "force graph FAIL")
        # Config parsing from the settings-branch summary line and proposed Step 3 line
        cfg_log = log_dir / "config.log"
        cfg_log.write_text(
            "LogTemp: Display: TOUR settings file=Saved/UserSettings.ini loaded=1 ignored_saved=0 "
            "physics=overhaul brake_mode=race brake_assist=0 grip=1.000 abs=0 ebd=1 tc=0.55 esc=0.45 "
            "vector=0.40 launch=0 corner_advice=1 ai_cap=0 camera=close fov=+0 deg height=+0 cm hud=1 "
            "window=default res=default vsync=0 fps=120 quality=default reflections=1 clouds=1 "
            "audio=1.00/1.00/1.00/1.00 steering=1.00/1.00/0.11 overrides=none\n"
            "LogTemp: Display: TOUR ASSIST config abs=1 ebd=0 tc=0.25 esc=0.35 vector=0.30 launch=1 "
            "mode=3 brake_mode=wet physics_mode=1\n", encoding="utf-8")
        cfg_info = parse_log_text(cfg_log)
        ok(cfg_info["config"].get("abs") is True and cfg_info["config"].get("ebd") is False,
           "TOUR ASSIST config parsed (last config line wins)")
        ok(cfg_info["config"].get("tc") == 0.25 and cfg_info["config"].get("brake_mode") == "wet",
           "TOUR ASSIST config levels parsed")
        cfg_log2 = log_dir / "settings.log"
        cfg_log2.write_text(
            "LogTemp: Display: TOUR settings file=Saved/UserSettings.ini loaded=1 ignored_saved=0 "
            "physics=overhaul brake_mode=race brake_assist=0 grip=1.000 abs=0 ebd=1 tc=0.55 esc=0.45 "
            "vector=0.40 launch=0 overrides=none\n", encoding="utf-8")
        cfg_info2 = parse_log_text(cfg_log2)
        ok(cfg_info2["config"].get("abs") is False and cfg_info2["config"].get("ebd") is True and
           cfg_info2["config"].get("tc") == 0.55 and cfg_info2["config"].get("launch") == 0.0,
           "settings branch summary line parsed")

        # 10. JSON study/sweep artifacts.
        json_dir = root / "json"
        json_dir.mkdir()
        good_sweep = {
            "protocol": "assist_sweep_v1",
            "rows": [
                {"assist": "tc", "level": 0.0, "intervention": 0.0},
                {"assist": "tc", "level": 0.25, "intervention": 0.2},
                {"assist": "tc", "level": 0.8, "intervention": 0.6},
                {"assist": "esc", "level": 0.0, "intervention": 0.0},
                {"assist": "esc", "level": 0.35, "intervention": 0.3},
                {"assist": "esc", "level": 0.8, "intervention": 0.7},
                {"assist": "vector", "level": 0.0, "intervention": 0.0},
                {"assist": "vector", "level": 0.3, "intervention": 0.15},
                {"assist": "vector", "level": 0.8, "intervention": 0.4},
                {"assist": "launch", "level": 0.0, "intervention": 0.0},
                {"assist": "launch", "level": 1.0, "intervention": 0.3},
                {"assist": "abs", "level": 1.0, "abs_enabled": True, "lockup_frac": 0.0, "intervention": 0.9},
                {"assist": "abs", "level": 0.0, "abs_enabled": False, "lockup_frac": 1.0, "intervention": 0.0},
                {"assist": "ebd", "level": 0.0, "intervention": 0.0, "ebd_share_dev": 0.0},
                {"assist": "ebd", "level": 1.0, "intervention": 0.3, "ebd_share_dev": 0.037},
            ],
        }
        gp = json_dir / "assist_sweep.json"
        gp.write_text(json.dumps(good_sweep), encoding="utf-8")
        res_json = analyse_paths([gp])
        ok(res_json.passed(), "JSON assist sweep should PASS: " + str([c for c in res_json.failures()][:3]))
        ok(has_check(res_json, "assist_sweep_ordering", "PASS") or any(
            c["name"].startswith("assist_sweep_ordering") and c["status"] == "PASS" for c in res_json.checks),
           "JSON ordering PASS")
        ok(has_check(res_json, "assist_sweep_abs_lockup", "PASS"), "JSON ABS lockup ordering")
        ok(res_json.coverage.get("assist") and res_json.coverage.get("mode_order"), "JSON coverage")
        bad_sweep = json.loads(json.dumps(good_sweep))
        for row in bad_sweep["rows"]:
            if row["assist"] == "tc" and row["level"] == 0.8:
                row["intervention"] = 0.05
        bp = json_dir / "assist_sweep_bad.json"
        bp.write_text(json.dumps(bad_sweep), encoding="utf-8")
        res_json_bad = analyse_paths([bp])
        ok(not res_json_bad.passed(), "bad JSON ordering should FAIL")
        ok(any(c["name"].startswith("assist_sweep_ordering") and c["status"] == "FAIL"
               for c in res_json_bad.checks), "JSON ordering FAIL")
        kerb_rows = {"protocol": "kerb_sweep_v1", "rows": [
            {"method": "single_ray", "speed_kph": 300, "kerb_width_cm": 5, "phase": p,
             "detected": p % 2 == 0} for p in range(8)
        ] + [
            {"method": "footprint_sweep", "speed_kph": 300, "kerb_width_cm": 5, "phase": p,
             "detected": True} for p in range(8)
        ]}
        kp = json_dir / "kerb_like.json"
        kp.write_text(json.dumps(kerb_rows), encoding="utf-8")
        res_kerb = analyse_paths([kp])
        ok(res_kerb.passed(), "kerb-like JSON summary should PASS: " + str([c for c in res_kerb.failures()][:3]))
        ok(has_check(res_kerb, "kerb_sweep_candidate", "PASS"), "kerb candidate PASS")
        # generic W3-like nested numerics JSON
        generic = {
            "step": 3,
            "assist_numerics": {"abs_stop_m": 26.9, "lockup_slip": 0.32, "tc_max_cut": 0.6,
                                "esc_yaw_max_nm": 900.0, "launch_ramp_s": 0.6, "ebd_share_range": [0.55, 0.76]},
            "sections": [{"name": "sweep", "samples": 64, "max_error_pct": 0.749}],
        }
        npth = json_dir / "Step03-NumericsResults.json"
        npth.write_text(json.dumps(generic), encoding="utf-8")
        res_generic = analyse_paths([npth])
        ok(res_generic.passed(), "generic study JSON should PASS: " + str([c for c in res_generic.failures()][:3]))
        ok(has_check(res_generic, "json_study_summary", "INFO"), "generic study summarized")
        empty = {"note": "no assist fields", "numbers": [1, 2, 3]}
        ep = json_dir / "other.json"
        ep.write_text(json.dumps(empty), encoding="utf-8")
        res_empty = analyse_paths([ep])
        ok(res_empty.passed(), "unrelated JSON should PASS summary")
        ok(has_check(res_empty, "study_assist_fields", "NOT LOGGED"), "unrelated JSON assist not logged")
        # invalid JSON non-finite
        nanp = json_dir / "nan.json"
        nanp.write_text('{"x": NaN}', encoding="utf-8")
        res_nan = analyse_paths([nanp])
        ok(not res_nan.passed() and has_check(res_nan, "json_readable", "FAIL"), "NaN JSON FAIL")

        # 11. Strict run with full synthetic evidence set.
        strict_dir = root / "strict_all"
        strict_dir.mkdir()
        (strict_dir / "Automated.log").write_text(_positive_log_text(), encoding="utf-8")
        (strict_dir / "race60-force-report.md").write_text(
            "**Verdict: `TOUR FORCE GRAPH PASS`**\nLongitudinal force identity max=0.0020 N\n",
            encoding="utf-8")
        sf = strict_dir / "straight"
        sf.mkdir()
        _write_csv(sf / "power.csv", full_header, full_rows)
        (sf / "game.log").write_text("LogTemp: Display: TOUR STRAIGHT PASS\n", encoding="utf-8")
        ao = strict_dir / "abs_off"
        ao.mkdir()
        _build_abs_off_capture(ao / "power.csv")
        # provide TC/ESC/vector/launch level captures & EBD/HUD/surface in full straight
        for lvl, tag in ((0.0, "tc0"), (0.25, "tc25"), (0.80, "tc80")):
            d = strict_dir / tag
            d.mkdir()
            _build_tc_capture(d / "power.csv", lvl)
        for lvl, tag in ((0.0, "esc0"), (0.35, "esc35"), (0.80, "esc80")):
            d = strict_dir / tag
            d.mkdir()
            _build_esc_capture(d / "power.csv", lvl)
        for lvl, tag in ((0.0, "launch0"), (1.0, "launch1")):
            d = strict_dir / tag
            d.mkdir()
            _build_launch_capture(d / "power.csv", lvl)
        vec_dir = strict_dir / "vector"
        vec_dir.mkdir()
        _build_vec_capture(vec_dir / "power.csv", 0.30)
        aligned = strict_dir / "aligned"
        aligned.mkdir()
        _write_csv(aligned / "power.csv", minimal_header, minimal_rows)
        _write_csv(aligned / "telemetry.csv",
                   ["time_s", "dt_ms", "speed_kph", "throttle", "brake", "physics_mode"],
                   [{"time_s": r["time_s"], "dt_ms": 1000.0 / 120.0, "speed_kph": 0.0,
                     "throttle": 0.0, "brake": 0.0, "physics_mode": 1} for r in minimal_rows])
        res_strict = analyse_paths([strict_dir], strict=True)
        ok(res_strict.passed(), "strict full evidence set should PASS: " + str(
            [(c["name"], c["detail"]) for c in res_strict.failures()][:5]))
        # targets override test (auto lap limit)
        res_tight = analyse_paths([strict_dir], targets={"autodrive_lap1_max_s": 100.0})
        ok(not res_tight.passed() and has_check(res_tight, "autodrive_2lap", "FAIL"),
           "target override tightens AutoDrive gate")
        # quiet rendering marker
        b_quiet = analyse_paths([sf])
        ok(render_report(b_quiet).strip().endswith("TOUR ASSIST BENCH PASS"), "report ends with PASS marker")
        b_bad = analyse_paths([nanp])
        ok(render_report(b_bad).strip().endswith("TOUR ASSIST BENCH FAIL"), "report ends with FAIL marker")

    if failures:
        print(f"TOUR ASSIST BENCH SELF-TEST FAIL ({len(failures)} of {checks} checks failed)")
        for f in failures[:30]:
            print(f"  FAIL: {f}")
        return 1
    print(f"TOUR ASSIST BENCH SELF-TEST PASS ({checks} checks)")
    return 0


def _build_vec_capture(path, level):
    dt = 1.0 / 120.0
    header = ["time_s", "dt_s", "vx_mps", "throttle", "brake", "front_deg", "physics_mode",
              "assist_vector_level", "assist_vector_Nm", "hud_vector_active"]
    for w in WHEELS:
        header += [f"{w}_assist_tv_brake_Nm"]
    rows = []
    for i in range(120):
        t = i * dt
        vec = level * 300.0 * math.sin(2.0 * math.pi * 0.5 * t)
        row = {"time_s": t, "dt_s": dt, "vx_mps": 25.0, "throttle": 0.5, "brake": 0.0,
               "front_deg": 3.0 * math.sin(2.0 * math.pi * 0.5 * t), "physics_mode": 1,
               "assist_vector_level": level, "assist_vector_Nm": vec,
               "hud_vector_active": 1 if abs(vec) > 1.0 else 0}
        delta = abs(vec) / 0.85 * 0.35
        for w in WHEELS:
            row[f"{w}_assist_tv_brake_Nm"] = (delta if w in ("fr",) else delta * 0.8 if w == "rr" else 0.0) if vec > 0 else \
                (delta if w in ("fl",) else delta * 0.8 if w == "rl" else 0.0) if vec < 0 else 0.0
        rows.append(row)
    _write_csv(path, header, rows)


def _payload(b):
    return {
        "schema": SCHEMA,
        "tool": "DriverAssistBench.py",
        "version": VERSION,
        "passed": b.passed(),
        "gates_mode": b.gates_mode,
        "strict": b.strict,
        "targets": b.targets,
        "sources": b.sources,
        "capture_summaries": b.capture_summaries,
        "log_summaries": b.log_summaries,
        "study_summaries": b.study_summaries,
        "coverage": sorted(k for k, v in b.coverage.items() if v),
        "checks": b.checks,
        "failed_checks": [c["name"] for c in b.failures()],
        "not_logged_checks": [c["name"] for c in b.not_logged()],
        "summary_marker": "TOUR ASSIST BENCH PASS" if b.passed() else "TOUR ASSIST BENCH FAIL",
    }


def _parse_target_overrides(items):
    overrides = {}
    for item in items or []:
        for piece in str(item).split(","):
            piece = piece.strip()
            if not piece:
                continue
            if "=" not in piece:
                raise ValueError(f"target must be KEY=VALUE, got {piece!r}")
            key, val = piece.split("=", 1)
            key = key.strip().lower()
            val = val.strip()
            num = _parse_num(val)
            if num is not None:
                overrides[key] = int(num) if (key.endswith("_min") or key.endswith("_max") or
                                               key.startswith("min_") or key.endswith("_frames") or
                                               key.endswith("_laps") or key.endswith("_cases") or
                                               key.endswith("_tests") or
                                               key in ("enforce_check_gate_tests",)) and float(num).is_integer() else num
            else:
                overrides[key] = val
    return overrides


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("paths", nargs="*", type=Path, help="capture dirs/files, logs, JSON artifacts")
    parser.add_argument("--self-test", action="store_true", help="run deterministic synthetic self-test")
    parser.add_argument("--json-out", type=Path, default=None, help="write structured JSON result")
    parser.add_argument("--quiet", action="store_true", help="print only the summary marker")
    parser.add_argument("--strict", action="store_true", help="require full Step 3 evidence coverage")
    parser.add_argument("--gates", choices=("default", "none"), default="default",
                        help="straight-line baseline gates (default) or none (identity/assist only)")
    parser.add_argument("--baseline", type=Path, default=None,
                        help="JSON file with active baseline metrics/tolerance (default embedded)")
    parser.add_argument("--vehicle", choices=("auto", "su7", "gt3"), default="auto",
                        help="vehicle profile targets (auto detects GT3 from log/gravity)")
    parser.add_argument("--track", choices=("auto", "silverstone", "spa", "suzuka", "monza"), default="auto",
                        help="circuit lap ceiling mapping (auto detects from log text or defaults to silverstone)")
    parser.add_argument("--target", action="append", default=[], metavar="KEY=VALUE",
                        help="override a target (repeatable or comma separated)")
    args = parser.parse_args(argv)

    if args.self_test:
        if args.paths:
            print("--self-test does not accept input paths", file=sys.stderr)
            return 2
        return run_self_test()
    if not args.paths:
        parser.print_usage(sys.stderr)
        print("error: at least one PATH is required (or use --self-test)", file=sys.stderr)
        return 2
    try:
        overrides = _parse_target_overrides(args.target)
        is_gt3 = (args.vehicle == "gt3")
        track_key = args.track
        if args.vehicle == "auto" or track_key == "auto":
            for p in args.paths:
                logs = [p] if (p.is_file() and p.suffix.lower() == ".log") else (list(p.glob("*.log")) if p.is_dir() else [])
                for lp in logs:
                    try:
                        txt = lp.read_text(encoding="utf-8", errors="ignore")
                        if args.vehicle == "auto" and ("GT3V10RWD" in txt or "mass=1300." in txt):
                            is_gt3 = True
                        if track_key == "auto":
                            low = txt.lower()
                            if "monza-gp" in low or "monzagp" in low:
                                track_key = "monza"
                            elif "suzuka-gp" in low or "suzukagp" in low:
                                track_key = "suzuka"
                            elif "spa-francorchamps" in low or "spafrancorchamps" in low:
                                track_key = "spa"
                    except OSError:
                        pass
        merged = {}
        if is_gt3:
            merged.update(GT3_TARGET_OVERRIDES)
        if track_key in TRACK_LAP_OVERRIDES:
            merged.update(TRACK_LAP_OVERRIDES[track_key]["gt3" if is_gt3 else "su7"])
        merged.update(overrides)
        overrides = merged
        baseline_override = None
        if args.baseline is not None:
            baseline_override = load_json_baseline(args.baseline)
        b = analyse_paths(args.paths, targets=overrides, gates_mode=args.gates,
                          strict=args.strict, baseline_override=baseline_override)
    except Exception as exc:  # noqa: BLE001
        print(f"TOUR ASSIST BENCH ERROR: {exc}", file=sys.stderr)
        return 2
    payload = _payload(b)
    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    if args.quiet:
        print(payload["summary_marker"])
    else:
        print(render_report(b))
    return 0 if payload["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
