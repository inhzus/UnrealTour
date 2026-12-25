#!/usr/bin/env python3
"""UnrealTour Step 3 Workstream S3-W3: driver-assist / wheel-DOF numerical study.

Python 3 standard library only. Standalone reduced-order numerical prototype and
validation study for ABS/EBD/TCS/ESC/torque-vectoring/launch-control, using the
parameters actually present in the merged UnrealTour C++ sources (commit 2dd6429).

Deliverables (created by this worker, no C++ edits):
  * Tools/DriverAssistStudy.py (this file)
  * Docs/PhysicsProgram/Step03-NumericsResults.json
  * Docs/PhysicsProgram/Step03-Numerics-AssistValidation.md

The script prints `TOUR ASSIST STUDY ...` rows and writes the raw JSON results.
All physics is reduced-order SI; it is a numerical proxy for the production
modules, not a replay of the Unreal Engine Chaos solver.

Usage:
  python Tools/DriverAssistStudy.py [--json-out PATH] [--only exp1,exp2,...]
                                    [--validate] [--fast]
"""
import argparse
import json
import math
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_JSON = ROOT / "Docs" / "PhysicsProgram" / "Step03-NumericsResults.json"

# ============================================================================
# 1. Parameters extracted from the merged UnrealTour C++ sources (2dd6429)
# ============================================================================
# Each entry carries a source string used verbatim in the JSON/report.
PARAM_SOURCES = {
    "mass": "TourUltra::FSpec::Mass = 2435 kg (UltraDrive.h:18)",
    "gravity": "TourUltra::FSpec::Gravity = 9.81 m/s^2 (UltraDrive.h:19)",
    "radius": "TourUltra::FSpec::Radius = .350 m (UltraDrive.h:18)",
    "wheel_inertia": "TourTireBrakeSim::FSimConfig::WheelInertiaKgM2 = 1.2 kg m^2 (TourTireBrakeSim.h:40); TourTire::StepWheel fallback 1.2 (TourTire.cpp:506)",
    "layout": "SU7Layout{155.,145.,85.,36.} (TourCarBody.h:20): CG 1.55 m from front axle, rear arm 1.45 m; wheelbase 3.0 m; track 1.70 m",
    "static_loads": "static corner = Mass*g*(I<2?Rear:Front)/(2*Base) (TourContact.h:412, TourTireBrakeSim.cpp:125) = 5772.8 N front / 6170.9 N rear",
    "aero": "FSpec CdA .72, DownArea .48, AirDensity 1.225 (UltraDrive.h:19); base downforce front share .40 (UltraDrive.cpp:171-174)",
    "active_aero": "TourBrakeAero::FActiveAeroSpec::GT3Race: BaseClA .48, BaseCdA .72, BrakeDeltaClA .95, BrakeDeltaCdA .10, BrakeFrontShare .44, PedalThreshold .06, MinSpeed 6, blend 8-28 m/s, AttackTau .12, ReleaseTau .18 (TourBrakeAero.h:18-34, TourBrakeAero.cpp:46-66)",
    "tire_params": "TourTire::FParams defaults: DryMu 1.22, LoadRefN 6000, LoadSlope .08, clamps .72/1.10, PeakSlipRatio .10, PeakSlipAngle .125, SlideGrip .82, SlideWidth .8, SurfaceMu {1.22,.92,1.08,.50,.60}, SurfaceRolling {.013,.016,.015,.045,.060}, SurfaceRelaxScale {1,1.15,.85,1.35,1.5}, RelaxLong .08 -> .03, RelaxLat .40 -> .26, LowSpeedFloor 3.0, SlipSpeedFloor 1.5 (TourTire.h:44-115; UltraDrive.h:160-187)",
    "gt3_compound": "TourBrakeGrip::FCompoundSpec::RaceSlickGT3: DryMu 1.44 (surface table scaled by 1.44/1.22), LoadRefN 6600, LoadSlope .06, clamps .74/1.08, PeakSlipRatio .10, RelaxLong .03, RelaxLat .24 (TourBrakeGrip.cpp:34-56), applied in UltraDrive.h:229-232",
    "launch_envelope": "FLaunchEnvelopeSpec::Default: RoadMu 1.22, RoadLoadRefN 6000, RoadLoadSlope .08, TractionGain 1.02, clamps .72/1.10 (TourBrakeGrip.h:37-48; UltraDrive.cpp:231-248)",
    "motors": "TourUltra::FrontMotor{7.5,21000,500,288000}, RearMotor{9.5,27200,635,425000} (UltraDrive.h:41-42); PowerFalloff .20; motor torque map (UltraDrive.cpp:12-22)",
    "energy": "FSpec RatedW 600 kW, PeakW 1330 kW, AuxW 2000 W, BurstJ (Peak-Rated)*15, UsableJ 90 kWh, InverterMotorEfficiency .928, GearEfficiency .97, RegenEfficiency .80 (UltraDrive.h:20-23); battery AvailableW/Advance (UltraDrive.cpp:24-36)",
    "regen": "TourBrakeDrivetrain::FRegenSpec::Production: PeakRegenW 400 kW, PeakRegenG .6, Handoff 0-1.4 m/s, ChargeTaperSpanSoc .04 (TourBrakeDrivetrain.h:14-50)",
    "gt3_hardware": "TourBrakeHardware::FPackageSpec::GT3RaceSprint (TourBrakeHardware.cpp:257-320): 410 mm/6-piston front (150 bar, mu .60, r .15375), 390 mm/4-piston rear (123 bar, mu .58, r .14625), FrontShare .668, EBD range .55-.76, MaxEscDelta 2500 Nm",
    "legacy_brakes": "TourBrakeHardware::FPackageSpec::CompatLegacy() / TourBrakes::FBrakeSpec::ProductionCompat(): 4500 Nm front / 2500 Nm rear per wheel, linear pedal, no ABS/EBD/ESC (TourBrakes.cpp:28-46; TourBrakeHardware.cpp:169-210)",
    "brake_controller": "TourBrakeController::FControllerConfig::GT3Race (TourBrakeController.cpp:24-75): ABS target .10, low .088, high .135, apply 5/s, release 35/s, FF 1.0, FB 10, min scale .02, min speed 2 m/s, high-speed reduction .008 at 90 m/s, lateral penalty .25, split-mu gain .15, duty smoothing 20/s, cycling true; EBD base .668, range .55-.76, load-transfer gain .55, capacity gain .35, ref .60, slew 8/s; pedal deadzone .04, keyboard attack 9/s release 14/s, analog attack 24/s release 18/s, brake assist .72/.30/5/s; regen max share .65, tau .04",
    "abs_algo": "TourBrakeController::Step ABS feed-forward/feedback/cycling algorithm (TourBrakeController.cpp:304-383), TargetSlipForWheel (TourBrakeController.cpp:155-167), EBD (TourBrakeController.cpp:222-254)",
    "assists": "TourAssists::FConfig::ProductionGT (TourAssists.cpp:36-73): TcLevel .25, TcTargetSlipRatio .11, TcSlewUp 12/s, TcSlewDown 5/s, TcMaxCut .60, TcMinSpeed 2; EscLevel .35, EscYawGain 900 Nm/(rad/s), EscSideslipGain 1800 Nm/rad, EscMaxYawMoment 900 Nm, Tau .04, SideslipThreshold .075 rad, EscMinSpeed 8, YawDeadband .02 rad, BrakeShare .55, BrakeFrontShare .55, MaxDriveCut .35; UndersteerGradient .0022, Wheelbase 3.0, Track 1.70; LaunchLevel 1, InitialScale 1.0, Ramp .5 s, AbortSlip .45, AbortSeconds .15, EndSpeed 28; VectorLevel .30; TC/ESC/launch step (TourAssists.cpp:103-247)",
    "drivetrain_presets": "TourDrivetrain::Preset (TourDrivetrain.cpp:510-594): Off Tc 0/vector 0/launch off; Comfort Tc .75/target .09/vec .50/ramp 1.4s/init .55/abort .32; Sport Tc .45/.10/.40/.8s/.65/.38; Race Tc .20/.12/.30/.5s/.75/.45; Wet Tc .90/.07/.60/2.0s/.35/.28; traction PI (TourDrivetrain.h:217-228) and differential Split (TourDrivetrain.cpp:342-429)",
    "surface_brake": "TourBrakeSurface::SpecAt table (TourBrakeSurface.cpp:20-37): dry mu scale 1.00 rolling .013; wet .7541/.016; standing water .58/.020; kerb .8852/.015; painted .84/.013; gravel .4918/.060; grass .4098/.045; debris .72/.020; wetness/hydroplane (TourBrakeSurface.cpp:63-90)",
    "stepwheel": "TourTire::StepWheel (TourTire.cpp:498-566): backward-Euler tire-slope damping, max substep 1/960 s, brake lock clamp at omega=0; relaxation exact exponential (TourTire.cpp:168-198); friction-ellipse combined slip (TourTire.cpp:93-109); SlipShape (TourTire.cpp:322-339)",
    "ultralogic": "UltraDrive::Step active path (UltraDrive.cpp:82-662): launch envelope 231-248, surface layer 249-282, tire request/capacity + kappa target + relaxation 283-343, brake controller 348-429, tri-motor allocation 469-608, force identity 613-618",
    "assist_wiring": "UltraDrive::Step takes only max per-wheel TC cut as global Demand scaling (UltraDrive.cpp:209-215) and passes ESC brake deltas to controller (UltraDrive.cpp:364); production active path does not consume AssistYawMomentRequestNm for torque vectoring",
}

MASS = 2435.0
G = 9.81
R_WHEEL = 0.350
I_WHEEL = 1.2
WHEELBASE = 3.0
FRONT_ARM = 1.55       # CG from front axle (SU7Layout.Front = 155 cm)
REAR_ARM = 1.45        # CG from rear axle (SU7Layout.Rear = 145 cm)
HALF_TRACK = 0.85
TRACK = 1.70
STATIC_FRONT_CORNER = 0.5 * MASS * G * REAR_ARM / WHEELBASE   # 5772.78 N
STATIC_REAR_CORNER = 0.5 * MASS * G * FRONT_ARM / WHEELBASE   # 6170.90 N
CG_HEIGHT = 0.50       # reduction assumption (Step 1 0.52, Step 2 0.50, TourBrakeGrip default 0.45)
ROLL_SHARE_FRONT = 0.52
ROLL_SHARE_REAR = 0.48
AIR_DENSITY = 1.225
CDA_BASE = 0.72
CLA_BASE = 0.48
FRONT_DOWN_BASE = 0.40
FRONT_DOWN_BRAKE = 0.44
BRAKE_DCLA = 0.95
BRAKE_DCDA = 0.10
AERO_ATTACK_TAU = 0.12
AERO_RELEASE_TAU = 0.18
CRR_DRY = 0.013

# Trip-motor constants (front motor + two rear motors)
MOTORS = [
    # name, wheels, reduction, stall_nm, peak_w, max_rpm, power share
    {"name": "front", "wheels": [0, 1], "ratio": 7.5, "stall": 500.0, "peak_w": 288000.0, "max_rpm": 21000.0, "share": 288000.0 / 1138000.0},
    {"name": "rear_left", "wheels": [2], "ratio": 9.5, "stall": 635.0, "peak_w": 425000.0, "max_rpm": 27200.0, "share": 425000.0 / 1138000.0},
    {"name": "rear_right", "wheels": [3], "ratio": 9.5, "stall": 635.0, "peak_w": 425000.0, "max_rpm": 27200.0, "share": 425000.0 / 1138000.0},
]
POWER_FALLOFF = 0.20
GEAR_EFF = 0.97
INV_EFF = 0.928
REGEN_EFF = 0.80
USABLE_J = 90.0 * 3600000.0
RATED_W = 600000.0
PEAK_W = 1330000.0
AUX_W = 2000.0
BURST_J = (PEAK_W - RATED_W) * 15.0
PEAK_REGEN_W = 400000.0
PEAK_REGEN_G = 0.6


def smooth_step(edge0, edge1, x):
    if edge1 <= edge0:
        return 1.0 if x >= edge1 else 0.0
    t = (x - edge0) / (edge1 - edge0)
    t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
    return t * t * (3.0 - 2.0 * t)


def hypot(a, b):
    return math.hypot(a, b)


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def sign(v):
    return 1.0 if v > 0.0 else (-1.0 if v < 0.0 else 0.0)


# ============================================================================
# 2. Tire parameter sets, surface tables and slip model
# ============================================================================
class TireParams:
    __slots__ = ("name", "surface_mu", "surface_rolling", "surface_relax", "load_ref",
                 "load_slope", "load_clamp_min", "load_clamp_max", "peak_slip_ratio",
                 "peak_slip_angle", "slide_grip", "slide_width", "relax_long",
                 "relax_lat", "low_speed_floor", "slip_speed_floor", "max_slip_ratio",
                 "max_slip_angle")

    def __init__(self, name="fparams"):
        self.name = name
        self.peak_slip_ratio = 0.10
        self.peak_slip_angle = 0.125
        self.slide_grip = 0.82
        self.slide_width = 0.8
        self.low_speed_floor = 3.0
        self.slip_speed_floor = 1.5
        self.max_slip_ratio = 2.0
        self.max_slip_angle = 1.4
        if name == "race_gt3":
            s = 1.44 / 1.22
            self.surface_mu = [1.44, 0.92 * s, 1.08 * s, 0.50 * s, 0.60 * s]
            self.surface_rolling = [0.013, 0.016, 0.015, 0.045, 0.060]
            self.surface_relax = [1.0, 1.15, 0.85, 1.35, 1.5]
            self.load_ref = 6600.0
            self.load_slope = 0.06
            self.load_clamp_min = 0.74
            self.load_clamp_max = 1.08
            self.relax_long = 0.03
            self.relax_lat = 0.24
        else:
            # TourTire::FParams defaults with production Reset relax lengths .03/.26
            self.surface_mu = [1.22, 0.92, 1.08, 0.50, 0.60]
            self.surface_rolling = [0.013, 0.016, 0.015, 0.045, 0.060]
            self.surface_relax = [1.0, 1.15, 0.85, 1.35, 1.5]
            self.load_ref = 6000.0
            self.load_slope = 0.08
            self.load_clamp_min = 0.72
            self.load_clamp_max = 1.10
            self.relax_long = 0.03
            self.relax_lat = 0.26
        if name == "compat":
            self.relax_long = 0.03
            self.relax_lat = 0.26
            self.load_ref = 6000.0
            self.load_slope = 0.08
            self.load_clamp_min = 0.72
            self.load_clamp_max = 1.10
            self.surface_mu = [1.22, 0.92, 1.08, 0.50, 0.60]
        if name == "fparams":
            # Same surface/slip table as base FParams; production Reset relax lengths.
            pass


def slip_shape(r, p):
    if r <= 0.0:
        return 0.0
    if r <= 1.0:
        t = 1.0 - r
        return 1.0 - t * t * t
    z = (r - 1.0) / max(p.slide_width, 1e-5)
    return p.slide_grip + (1.0 - p.slide_grip) / (1.0 + z * z)


def longitudinal_limit(qy, p):
    s = slip_shape(abs(qy), p)
    return math.sqrt(max(0.0, 1.0 - s * s))


def load_sensitivity(load, p):
    if load <= 0.0:
        return 0.0
    return clamp(1.0 - p.load_slope * (load / max(p.load_ref, 1.0) - 1.0),
                 p.load_clamp_min, p.load_clamp_max)


def grip_at_load(load, mu, p):
    if load <= 0.0 or mu <= 0.0:
        return 0.0
    return load * mu * load_sensitivity(load, p)


# TourTire::SurfaceMu (ESurface: 0 Dry, 1 Wet, 2 Kerb, 3 Grass, 4 Gravel)
def tire_surface_mu(surface, wetness, p):
    base = p.surface_mu[surface]
    w = clamp(wetness, 0.0, 1.0)
    if w <= 0.0:
        return base
    if surface == 0:
        return base + (p.surface_mu[1] - base) * w
    if surface == 2:
        return base * (1.0 + (0.94 - 1.0) * w)
    if surface == 3:
        return base * (1.0 + (0.82 - 1.0) * w)
    if surface == 4:
        return base * (1.0 + (0.86 - 1.0) * w)
    return base


def tire_surface_rolling(surface, wetness, p):
    base = p.surface_rolling[surface]
    w = clamp(wetness, 0.0, 1.0)
    if w <= 0.0:
        return base
    if surface == 0:
        return base * (1.0 + 0.18 * w)
    if surface == 2:
        return base * (1.0 + 0.08 * w)
    if surface == 3:
        return base * (1.0 + 0.12 * w)
    if surface == 4:
        return base * (1.0 + 0.10 * w)
    return base


# TourBrakeSurface::SpecAt (index: 0 dry,1 wet,2 standing,3 kerb,4 painted,5 gravel,6 grass,7 debris)
BRAKE_SURFACE_SPECS = [
    (1.00, 0.013, 0.85, 80.0, 0.0, 0.60, 0.0, 1.00, 0.00, 0.00, 0.00),
    (0.92 / 1.22, 0.016, 0.85, 65.0, 0.0, 0.60, 0.0, 1.00, 0.00, 0.00, 0.00),
    (0.58, 0.020, 0.72, 55.0, 0.0, 0.60, 0.0, 1.04, 0.00, 0.00, 0.00),
    (1.08 / 1.22, 0.015, 0.92, 80.0, 380.0, 0.60, 0.0, 0.95, 0.00, 0.00, 0.00),
    (0.84, 0.013, 0.84, 75.0, 0.0, 0.60, 0.0, 1.00, 0.00, 0.00, 0.0),
    (0.60 / 1.22, 0.060, 0.70, 80.0, 0.0, 0.55, 0.55, 0.55, 0.08, 0.10, 0.015),
    (0.50 / 1.22, 0.045, 0.70, 80.0, 0.0, 0.55, 0.50, 0.60, 0.10, 0.08, 0.010),
    (0.72, 0.020, 0.72, 70.0, 0.0, 0.60, 0.02, 0.65, 0.06, 0.00, 0.020),
]
# Map TourTire ESurface -> TourBrakeSurface index used by UltraDrive.cpp:265-278
TIRE_TO_BRAKE_SURFACE = {0: 0, 1: 1, 2: 3, 3: 6, 4: 5}


def brake_surface_eval(surface, wetness, speed):
    """TourBrakeSurface::SurfaceMuFor + rolling for a tire ESurface index."""
    bsurf = TIRE_TO_BRAKE_SURFACE.get(surface, 0)
    mu_scale, rolling, wet_derate, hydro_speed, _, _, _, _, _, _, _ = BRAKE_SURFACE_SPECS[bsurf]
    w = clamp(wetness, 0.0, 1.0)
    v = max(0.0, speed)
    mu = mu_scale
    hydro = False
    if bsurf == 0:
        mu *= 1.0 + (BRAKE_SURFACE_SPECS[1][0] - 1.0) * (w * wet_derate)
    elif bsurf in (1, 2):
        mu *= 1.0 - 0.15 * w
    else:
        mu *= 1.0 + (wet_derate - 1.0) * w
    if bsurf in (1, 2) and w > 0.25:
        onset = max(10.0, hydro_speed) * (0.65 if bsurf == 2 else 0.95)
        if v > onset:
            f = smooth_step(0.0, 1.0, (v - onset) / max(8.0, onset * 0.5))
            loss = (0.55 if bsurf == 2 else 0.30) * w * f
            mu *= 1.0 - loss
            hydro = loss > 0.06
    mu = clamp(mu, 0.05, 1.5)
    rolling = rolling * (1.0 + 0.15 * w)
    return mu, rolling, hydro


# ============================================================================
# 3. Brake hardware, thermal proxy and TourBrakeController port
# ============================================================================
def _piston_area(pistons, diameter):
    return pistons * math.pi * 0.25 * diameter * diameter


def _full_pedal_torque(bar, pistons, diameter, pad_mean_r, pad_mu, eff=0.97):
    clamp_force = bar * 1.0e5 * _piston_area(pistons, diameter) * eff
    return 2.0 * clamp_force * pad_mu * pad_mean_r


# TourBrakeHardware::GT3RaceSprint full-pedal cold references
GT3_FRONT_MAX_TORQUE = _full_pedal_torque(150.0, 6, 0.024, 0.15375, 0.60)
GT3_REAR_FRONT_SHARE_BASE = None
GT3_REAR_MAX_TORQUE_RAW = _full_pedal_torque(150.0 * 0.82, 4, 0.024, 0.14625, 0.58)
GT3_FRONT_SHARE_BASE = GT3_FRONT_MAX_TORQUE / (GT3_FRONT_MAX_TORQUE + GT3_REAR_MAX_TORQUE_RAW)
# EBD target share .668 applied to rear line pressure (EvaluateCorner ratio clamp .45..1.5)
GT3_EBD_TARGET_SHARE = 0.668
_gt3_rear_ratio = ((1.0 - GT3_EBD_TARGET_SHARE) / GT3_EBD_TARGET_SHARE) / (
    (1.0 - GT3_FRONT_SHARE_BASE) / GT3_FRONT_SHARE_BASE)
GT3_REAR_MAX_TORQUE = GT3_REAR_MAX_TORQUE_RAW * clamp(_gt3_rear_ratio, 0.45, 1.5)
GT3_FRONT_SHARE = GT3_FRONT_MAX_TORQUE / (GT3_FRONT_MAX_TORQUE + GT3_REAR_MAX_TORQUE)

# Pad cold/optimal scale at initial 40 C (GT3 Race pad: low 55 C, coldFraction .99)
_pad_40_x = (40.0 - 20.0) / (55.0 - 20.0)
GT3_PAD_COLD_SCALE = 0.99 + (1.0 - 0.99) * smooth_step(0.0, 1.0, _pad_40_x)
GT3_FRONT_EFFECTIVE = GT3_FRONT_MAX_TORQUE * GT3_PAD_COLD_SCALE
GT3_REAR_EFFECTIVE = GT3_REAR_MAX_TORQUE * GT3_PAD_COLD_SCALE


def pedal_pressure_curve(pedal, dead=0.035, exp=0.94):
    p = clamp(pedal, 0.0, 1.0)
    if p <= dead:
        return 0.0
    x = (p - dead) / max(0.05, 1.0 - dead)
    return clamp(x ** exp, 0.0, 1.0)


def map_pedal(raw, deadzone=0.04, exponent=1.0):
    raw = clamp(raw, 0.0, 1.0)
    if raw <= 1e-5:
        return 0.0
    if raw >= 1.0 - 1e-5:
        return 1.0
    dead = clamp(deadzone, 0.0, 0.35)
    if raw <= dead:
        return 0.0
    x = (raw - dead) / max(0.05, 1.0 - dead)
    return clamp(x ** clamp(exponent, 0.4, 3.0), 0.0, 1.0)


class AbsConfig:
    __slots__ = ("enabled", "target_slip", "low_slip", "high_slip", "apply_rate", "release_rate",
                 "ff_gain", "fb_gain", "min_scale", "min_speed", "high_speed_reduction",
                 "high_speed_ref", "lateral_penalty", "split_mu_gain", "duty_smoothing", "cycling",
                 "surface_map")

    def __init__(self):
        self.enabled = True
        self.target_slip = 0.10
        self.low_slip = 0.088
        self.high_slip = 0.135
        self.apply_rate = 5.0
        self.release_rate = 35.0
        self.ff_gain = 1.0
        self.fb_gain = 10.0
        self.min_scale = 0.02
        self.min_speed = 2.0
        self.high_speed_reduction = 0.008
        self.high_speed_ref = 90.0
        self.lateral_penalty = 0.25
        self.split_mu_gain = 0.15
        self.duty_smoothing = 20.0
        self.cycling = True
        self.surface_map = None


class EbdConfig:
    __slots__ = ("enabled", "base_front_share", "min_front_share", "max_front_share",
                 "load_transfer_gain", "capacity_gain", "reference_share", "slew_rate",
                 "per_wheel")

    def __init__(self):
        self.enabled = True
        self.base_front_share = 0.668
        self.min_front_share = 0.55
        self.max_front_share = 0.76
        self.load_transfer_gain = 0.55
        self.capacity_gain = 0.35
        self.reference_share = 0.60
        self.slew_rate = 8.0
        self.per_wheel = False


def target_slip_for_wheel(abs_cfg, speed, lateral_util, split_mu_delta, base_override=None):
    target = abs_cfg.target_slip if base_override is None else base_override
    if speed > 40.0 and abs_cfg.high_speed_ref > 40.0:
        f = clamp((speed - 40.0) / (abs_cfg.high_speed_ref - 40.0), 0.0, 1.0)
        target -= max(0.0, abs_cfg.high_speed_reduction) * f
    target -= max(0.0, abs_cfg.lateral_penalty) * clamp(lateral_util, 0.0, 1.0)
    target += clamp(split_mu_delta, -0.03, 0.03)
    return clamp(target, 0.035, 0.145)


class BrakeControllerState:
    __slots__ = ("raw_pedal", "eff_pedal", "prev_raw", "assist_scale", "assist_active",
                 "eff_initialized", "abs_scale", "abs_target", "abs_est_slip", "abs_dir",
                 "abs_cycles", "abs_duty", "abs_last_torque", "abs_ff", "abs_filtered_slip",
                 "abs_last_flip", "abs_slip_init", "abs_active", "abs_locked", "abs_init",
                 "ebd_share", "ebd_init", "regen_handoff", "regen_blend", "regen_init",
                 "wheel_energy_j", "wheel_temp_c")

    def __init__(self):
        self.raw_pedal = 0.0
        self.eff_pedal = 0.0
        self.prev_raw = 0.0
        self.assist_scale = 1.0
        self.assist_active = False
        self.eff_initialized = False
        self.abs_scale = [1.0, 1.0, 1.0, 1.0]
        self.abs_target = [0.10, 0.10, 0.10, 0.10]
        self.abs_est_slip = [0.0, 0.0, 0.0, 0.0]
        self.abs_dir = [0.0, 0.0, 0.0, 0.0]
        self.abs_cycles = [0, 0, 0, 0]
        self.abs_duty = [0.0, 0.0, 0.0, 0.0]
        self.abs_last_torque = [0.0, 0.0, 0.0, 0.0]
        self.abs_ff = [1.0, 1.0, 1.0, 1.0]
        self.abs_filtered_slip = [0.0, 0.0, 0.0, 0.0]
        self.abs_last_flip = [1.0, 1.0, 1.0, 1.0]
        self.abs_slip_init = [False, False, False, False]
        self.abs_active = [False, False, False, False]
        self.abs_locked = [False, False, False, False]
        self.abs_init = [False, False, False, False]
        self.ebd_share = 0.668
        self.ebd_init = False
        self.regen_handoff = 0.0
        self.regen_blend = 0.0
        self.regen_init = False
        self.wheel_energy_j = [0.0, 0.0, 0.0, 0.0]
        self.wheel_temp_c = [40.0, 40.0, 40.0, 40.0]
        if False:
            pass


class BrakeControllerConfig:
    __slots__ = ("abs", "ebd", "progressive_digital", "brake_assist", "assist_press_threshold",
                 "assist_release_threshold", "assist_press_rate", "assist_target",
                 "deadzone", "exponent", "kb_attack", "kb_release", "an_attack", "an_release",
                 "max_esc_delta", "legacy", "regen_enabled", "regen_max_share", "regen_tau",
                 "thermal_enabled", "pedal_dead")

    def __init__(self):
        self.abs = AbsConfig()
        self.ebd = EbdConfig()
        self.progressive_digital = True
        self.brake_assist = True
        self.assist_press_threshold = 0.72
        self.assist_release_threshold = 0.30
        self.assist_press_rate = 5.0
        self.assist_target = 1.0
        self.deadzone = 0.04
        self.exponent = 1.0
        self.kb_attack = 9.0
        self.kb_release = 14.0
        self.an_attack = 24.0
        self.an_release = 18.0
        self.max_esc_delta = 2500.0
        self.legacy = False
        self.regen_enabled = True
        self.regen_max_share = 0.65
        self.regen_tau = 0.04
        self.thermal_enabled = True
        self.pedal_dead = 0.035


def make_abs_config(kind):
    a = AbsConfig()
    if kind == "weak":
        a.target_slip = 0.12
        a.low_slip = 0.10
        a.high_slip = 0.16
        a.fb_gain = 7.0
        a.apply_rate = 4.0
        a.release_rate = 30.0
        a.high_speed_reduction = 0.005
    elif kind == "strong":
        a.target_slip = 0.09
        a.low_slip = 0.078
        a.high_slip = 0.12
        a.fb_gain = 14.0
        a.apply_rate = 6.0
        a.release_rate = 45.0
        a.high_speed_reduction = 0.012
        a.split_mu_gain = 0.20
    elif kind == "off":
        a.enabled = False
    return a


def regen_available_force(wheel_idx, tread_mps, dt, soc, spec_peak_w=PEAK_REGEN_W,
                          spec_peak_g=PEAK_REGEN_G, thermal_derate=1.0):
    bfront = wheel_idx < 2
    wheels_in_group = 2 if bfront else 1
    tread = max(0.0, tread_mps)
    s = clamp(soc, 0.0, 1.0)
    charge = clamp((1.0 - s) / 0.04, 0.0, 1.0)
    peak_regen = spec_peak_w * charge
    step_dt = max(1e-4, dt)
    energy_limit = max(0.0, 1.0 - s) * USABLE_J / (step_dt * REGEN_EFF)
    regen_limit = min(peak_regen, energy_limit)
    ratio = 7.5 if bfront else 9.5
    rpm = tread * ratio * 30.0 / (math.pi * R_WHEEL)
    mtorque = motor_torque(rpm, 500.0 if bfront else 635.0, 288000.0 if bfront else 425000.0,
                           21000.0 if bfront else 27200.0)
    motor_limit = mtorque * ratio / (R_WHEEL * wheels_in_group)
    share = (288000.0 / 1138000.0) if bfront else (425000.0 / 1138000.0)
    power_limit = share * regen_limit / (wheels_in_group * max(1.0, tread))
    g_limit = share * spec_peak_g * MASS * G / wheels_in_group
    raw = max(0.0, min(motor_limit, power_limit, g_limit))
    return raw * thermal_derate


def motor_torque(rpm, stall, peak_w, max_rpm, falloff=POWER_FALLOFF):
    speed = abs(rpm)
    taper = 1.0 - smooth_step(0.97 * max_rpm, max_rpm, speed)
    omega = speed * math.pi / 30.0
    above_base = max(0.0, omega * stall / max(1.0, peak_w) - 1.0)
    available_w = peak_w / (1.0 + falloff * above_base)
    return taper * min(stall, available_w / max(1.0, omega))


def motor_torque_at_speed(tread_mps, ratio, stall, peak_w, max_rpm):
    rpm = abs(tread_mps) * ratio * 30.0 / (math.pi * R_WHEEL)
    return motor_torque(rpm, stall, peak_w, max_rpm)


class BrakeOutput:
    __slots__ = ("total_torque", "friction_torque", "regen_torque", "esc_torque",
                 "abs_scale", "abs_active", "abs_locked", "abs_duty", "abs_cycles",
                 "abs_target", "est_slip", "pressure_bar", "ebd_share", "effective_pedal",
                 "assist_active", "regen_blend", "disc_temp", "pad_temp", "hyd_torque")

    def __init__(self):
        self.total_torque = [0.0] * 4
        self.friction_torque = [0.0] * 4
        self.regen_torque = [0.0] * 4
        self.esc_torque = [0.0] * 4
        self.abs_scale = [1.0] * 4
        self.abs_active = [False] * 4
        self.abs_locked = [False] * 4
        self.abs_duty = [0.0] * 4
        self.abs_cycles = [0] * 4
        self.abs_target = [0.10] * 4
        self.est_slip = [0.0] * 4
        self.pressure_bar = [0.0] * 4
        self.ebd_share = 0.668
        self.effective_pedal = 0.0
        self.assist_active = False
        self.regen_blend = 0.0
        self.disc_temp = [40.0] * 4
        self.pad_temp = [40.0] * 4
        self.hyd_torque = [0.0] * 4


def brake_controller_step(bcfg, bstate, inp, h, initial_eff_pedal=None):
    """Direct port of TourBrakeController::Step for GT3RaceSprint (plus legacy branch)."""
    out = BrakeOutput()
    if h <= 0.0:
        return out
    if initial_eff_pedal is not None and not bstate.eff_initialized:
        bstate.eff_pedal = initial_eff_pedal
        bstate.raw_pedal = inp["pedal"]
        bstate.prev_raw = inp["pedal"]
        bstate.assist_active = False
        bstate.eff_initialized = True
    if bcfg.legacy:
        # TourBrakes::ProductionCompat: linear pedal, 4500/2500 Nm per wheel,
        # no ABS/EBD/regen/fade/progressive ramp.
        p = clamp(inp["pedal"], 0.0, 1.0)
        out.effective_pedal = p
        for i in range(4):
            tq = p * (4500.0 if i < 2 else 2500.0)
            out.total_torque[i] = tq
            out.friction_torque[i] = tq
            out.hyd_torque[i] = tq
            out.abs_scale[i] = 1.0
            out.est_slip[i] = clamp(-inp["slip"][i], 0.0, 2.0)
            out.ebd_share = 4500.0 / 7000.0
        bstate.ebd_share = 4500.0 / 7000.0
        bstate.eff_initialized = True
        return out

    speed = max(0.0, inp["speed"])
    radius = R_WHEEL
    raw = clamp(inp["pedal"], 0.0, 1.0)
    if not bstate.eff_initialized:
        bstate.eff_pedal = 0.0
        bstate.raw_pedal = 0.0
        bstate.prev_raw = 0.0
        bstate.assist_active = False
        bstate.abs_scale = [1.0] * 4
        bstate.abs_ff = [1.0] * 4
        bstate.abs_init = [True] * 4
        bstate.abs_target = [bcfg.abs.target_slip] * 4
        bstate.ebd_share = bcfg.ebd.base_front_share
        bstate.ebd_init = True
        bstate.eff_initialized = True
    # --- pedal mapping / assist / ramp ---
    b_digital = raw <= 1e-4 or raw >= 1.0 - 1e-4
    target = map_pedal(raw, bcfg.deadzone, bcfg.exponent)
    if b_digital and not bcfg.progressive_digital:
        target = raw
    rise_rate = (raw - bstate.prev_raw) / h if h > 1e-6 else 0.0
    if bcfg.brake_assist:
        if not bstate.assist_active:
            b_fast = (raw - bstate.prev_raw) >= 0.15 or rise_rate >= bcfg.assist_press_rate
            if raw >= bcfg.assist_press_threshold and b_fast:
                bstate.assist_active = True
        elif raw < bcfg.assist_release_threshold:
            bstate.assist_active = False
        if bstate.assist_active:
            target = max(target, clamp(bcfg.assist_target, 0.0, 1.0))
    else:
        bstate.assist_active = False
    attack = bcfg.kb_attack if b_digital else bcfg.an_attack
    release = bcfg.kb_release if b_digital else bcfg.an_release
    delta = target - bstate.eff_pedal
    rate = attack if delta >= 0.0 else release
    max_step = max(0.0, rate) * h
    bstate.eff_pedal = clamp(bstate.eff_pedal + clamp(delta, -max_step, max_step), 0.0, 1.0)
    if abs(target - bstate.eff_pedal) < 1e-7:
        bstate.eff_pedal = target
    bstate.raw_pedal = raw
    bstate.prev_raw = raw
    pedal_eff = bstate.eff_pedal
    out.effective_pedal = pedal_eff
    out.assist_active = bstate.assist_active

    # --- EBD dynamic brake balance ---
    if bcfg.ebd.enabled:
        total_load = sum(max(0.0, v) for v in inp["load"])
        front_load = max(0.0, inp["load"][0]) + max(0.0, inp["load"][1])
        total_cap = sum(max(0.0, v) for v in inp["capacity"])
        front_cap = max(0.0, inp["capacity"][0]) + max(0.0, inp["capacity"][1])
        want = bcfg.ebd.base_front_share
        if total_cap > 1.0:
            want = front_cap / total_cap
        elif total_load > 1.0:
            want = bcfg.ebd.base_front_share + bcfg.ebd.load_transfer_gain * (
                front_load / total_load - bcfg.ebd.reference_share)
        want = clamp(want, bcfg.ebd.min_front_share, bcfg.ebd.max_front_share)
        cur = bstate.ebd_share if bstate.ebd_init else bcfg.ebd.base_front_share
        step = max(0.0, bcfg.ebd.slew_rate) * h
        bstate.ebd_share = clamp(cur + clamp(want - cur, -step, step),
                                 bcfg.ebd.min_front_share, bcfg.ebd.max_front_share)
        bstate.ebd_init = True
    else:
        bstate.ebd_share = clamp(bcfg.ebd.base_front_share, 0.3, 0.85)
        bstate.ebd_init = True
    out.ebd_share = bstate.ebd_share

    # --- regen low-speed handoff ---
    if bcfg.regen_enabled:
        target_h = smooth_step(0.0, 1.4, speed)
        tau = max(0.0, bcfg.regen_tau)
        alpha = 1.0 - math.exp(-h / tau) if tau > 1e-6 else 1.0
        bstate.regen_handoff += (target_h - bstate.regen_handoff) * alpha
        bstate.regen_handoff = clamp(bstate.regen_handoff, 0.0, 1.0)
        bstate.regen_blend = bstate.regen_handoff
    else:
        bstate.regen_handoff = 1.0
        bstate.regen_blend = 1.0
    out.regen_blend = bstate.regen_blend if bcfg.regen_enabled else 0.0

    pressure_curve = pedal_pressure_curve(pedal_eff, bcfg.pedal_dead, 0.94)
    pad_scale = GT3_PAD_COLD_SCALE
    base_share = GT3_FRONT_SHARE_BASE
    target_share = clamp(bstate.ebd_share if bcfg.ebd.enabled else bcfg.ebd.base_front_share,
                         bcfg.ebd.min_front_share, bcfg.ebd.max_front_share)
    rear_ratio = 1.0
    if bcfg.ebd.enabled:
        base_rear_ratio = (1.0 - base_share) / max(1e-4, base_share)
        target_rear_ratio = (1.0 - target_share) / max(1e-4, target_share)
        rear_ratio = clamp(target_rear_ratio / max(1e-4, base_rear_ratio), 0.45, 1.5)
    per_wheel_ebd = bcfg.ebd.enabled and bcfg.ebd.per_wheel
    front_cap_sum = max(1e-9, inp["capacity"][0] + inp["capacity"][1]) if per_wheel_ebd else 1.0
    rear_cap_sum = max(1e-9, inp["capacity"][2] + inp["capacity"][3]) if per_wheel_ebd else 1.0
    front_axle_total = 2.0 * GT3_FRONT_EFFECTIVE * pressure_curve
    rear_axle_total = 2.0 * GT3_REAR_EFFECTIVE * pressure_curve * rear_ratio

    for i in range(4):
        bfront = i < 2
        if per_wheel_ebd:
            if bfront:
                hyd_torque = front_axle_total * max(0.0, inp["capacity"][i]) / front_cap_sum
                hyd_torque = min(hyd_torque, GT3_FRONT_EFFECTIVE * pressure_curve * 1.6)
            else:
                hyd_torque = rear_axle_total * max(0.0, inp["capacity"][i]) / rear_cap_sum
                hyd_torque = min(hyd_torque, GT3_REAR_EFFECTIVE * pressure_curve * rear_ratio * 1.6)
        else:
            if bfront:
                hyd_torque = GT3_FRONT_EFFECTIVE * pressure_curve
            else:
                hyd_torque = GT3_REAR_EFFECTIVE * pressure_curve * rear_ratio
        full = GT3_FRONT_EFFECTIVE if bfront else GT3_REAR_EFFECTIVE
        out.hyd_torque[i] = hyd_torque
        esc_delta = clamp(inp.get("esc_delta", [0.0] * 4)[i], -bcfg.max_esc_delta, bcfg.max_esc_delta)
        request_total = max(0.0, hyd_torque + esc_delta)
        wheel_speed = inp["wheel_speed"][i] if inp["wheel_speed"][i] >= 0.0 else speed
        abs_wheel_speed = abs(wheel_speed)
        cap_n = max(0.0, inp["capacity"][i])
        cap_torque = cap_n * radius if cap_n > 0.0 else 1.0e9
        measured = clamp(-inp["slip"][i], 0.0, 2.0)
        if measured < 0.002 and request_total > 1.0 and cap_torque > 1.0:
            measured = clamp(0.10 * request_total / max(1.0, cap_torque), 0.0, 0.5)
        lateral = clamp(inp["lateral_util"][i], 0.0, 1.0)
        split_delta = bcfg.abs.split_mu_gain * (clamp(inp["surface_mu_scale"][i], 0.2, 1.5) - 1.0)
        base_override = None
        if bcfg.abs.surface_map is not None:
            surf_i = inp.get("surface", [0, 0, 0, 0])[i]
            base_override = bcfg.abs.surface_map.get(surf_i, bcfg.abs.target_slip)
        target_slip = target_slip_for_wheel(bcfg.abs, speed, lateral, split_delta, base_override)
        abs_allowed = (bcfg.abs.enabled and not inp.get("threshold_mode", False)
                       and inp.get("abs_enabled", [True] * 4)[i]
                       and speed >= bcfg.abs.min_speed and pedal_eff > 0.01 and request_total > 1.0)
        scale = 1.0
        active = False
        locked = False
        if abs_allowed:
            old = clamp(bstate.abs_scale[i], bcfg.abs.min_scale, 1.0) if bstate.abs_init[i] else 1.0
            if not bstate.abs_slip_init[i]:
                bstate.abs_filtered_slip[i] = measured
                bstate.abs_slip_init[i] = True
                bstate.abs_last_flip[i] = old
            else:
                alpha_s = 1.0 - math.exp(-h / 0.018)
                bstate.abs_filtered_slip[i] += (measured - bstate.abs_filtered_slip[i]) * alpha_s
            ff = clamp(clamp(cap_torque / max(request_total, 1e-6), bcfg.abs.min_scale, 1.0)
                       * clamp(bcfg.abs.ff_gain, 0.2, 1.5), bcfg.abs.min_scale, 1.0)
            error = bstate.abs_filtered_slip[i] - target_slip
            mod = clamp(1.0 - bcfg.abs.fb_gain * error, 0.55, 1.25)
            candidate = clamp(ff * mod, bcfg.abs.min_scale, 1.0)
            rate_s = bcfg.abs.release_rate if candidate < old else bcfg.abs.apply_rate
            max_delta = max(0.0, rate_s) * h
            new_scale = clamp(old + clamp(candidate - old, -max_delta, max_delta),
                              bcfg.abs.min_scale, 1.0)
            if ff >= 0.9995 and measured < bcfg.abs.low_slip and old > 0.999:
                new_scale = 1.0
            change = new_scale - old
            direction = -1.0 if change < -1e-4 else (1.0 if change > 1e-4 else 0.0)
            if direction != 0.0:
                if (bstate.abs_dir[i] != 0.0 and direction != bstate.abs_dir[i]
                        and abs(new_scale - bstate.abs_last_flip[i]) >= 0.012):
                    bstate.abs_cycles[i] += 1
                    bstate.abs_last_flip[i] = new_scale
                elif bstate.abs_dir[i] == 0.0:
                    bstate.abs_last_flip[i] = old
                bstate.abs_dir[i] = direction
            if ff >= 0.999 and measured < bcfg.abs.low_slip * 0.5:
                bstate.abs_dir[i] = 0.0
                bstate.abs_last_flip[i] = new_scale
            scale = new_scale
            active = (ff < 0.999) or (measured > bcfg.abs.low_slip) or (scale < 0.995)
            locked = (measured > 0.32 and request_total > cap_torque * 1.02)
            alpha_d = clamp(h * bcfg.abs.duty_smoothing, 0.0, 1.0)
            bstate.abs_duty[i] += ((1.0 if active else 0.0) - bstate.abs_duty[i]) * alpha_d
            bstate.abs_ff[i] = ff
            bstate.abs_scale[i] = new_scale
            bstate.abs_target[i] = target_slip
            bstate.abs_est_slip[i] = measured
            bstate.abs_locked[i] = locked
            bstate.abs_active[i] = active
            bstate.abs_init[i] = True
        else:
            scale = 1.0
            active = False
            locked = (measured > 0.32 and request_total > cap_torque * 1.02)
            bstate.abs_scale[i] = 1.0
            bstate.abs_dir[i] = 0.0
            bstate.abs_target[i] = target_slip
            bstate.abs_est_slip[i] = measured
            bstate.abs_ff[i] = 1.0
            bstate.abs_locked[i] = locked
            bstate.abs_active[i] = False
            bstate.abs_init[i] = True
        bstate.abs_last_torque[i] = request_total * scale
        total_after_abs = request_total * scale
        regen = 0.0
        if bcfg.regen_enabled:
            avail = max(0.0, inp.get("regen_torque", [0.0] * 4)[i]) * bstate.regen_handoff
            share_cap = clamp(bcfg.regen_max_share, 0.0, 1.0)
            regen = clamp(min(avail, total_after_abs * share_cap, cap_torque * share_cap),
                          0.0, max(0.0, total_after_abs))
        friction_service = max(0.0, total_after_abs - regen)
        total = friction_service + regen
        # Thermal proxy (lumped disc) from friction power only.
        if bcfg.thermal_enabled:
            power = friction_service * abs_wheel_speed / radius
            cool = (9.0 + 1.35 * speed) * (bstate.wheel_temp_c[i] - 35.0)
            c_heat = 15000.0
            bstate.wheel_temp_c[i] = clamp(bstate.wheel_temp_c[i] + (power - cool) * h / c_heat, -20.0, 1450.0)
        out.disc_temp[i] = bstate.wheel_temp_c[i]
        out.pad_temp[i] = bstate.wheel_temp_c[i] * 0.85 + 6.0  # simple proxy for telemetry only
        out.total_torque[i] = total
        out.friction_torque[i] = friction_service
        out.regen_torque[i] = regen
        out.esc_torque[i] = esc_delta
        out.abs_scale[i] = scale
        out.abs_active[i] = active
        out.abs_locked[i] = locked
        out.abs_duty[i] = bstate.abs_duty[i]
        out.abs_cycles[i] = bstate.abs_cycles[i]
        out.abs_target[i] = target_slip
        out.est_slip[i] = measured
        out.pressure_bar[i] = (hyd_torque / max(1e-9, full)) * 0.0  # telemetry not used
    return out


# ============================================================================
# 4. Assists (TourAssists::ProductionGT port) and vehicle configuration
# ============================================================================
class AssistConfig:
    __slots__ = ("enabled", "tc_level", "tc_target", "tc_slew_up", "tc_slew_down", "tc_max_cut",
                 "tc_min_speed", "esc_level", "esc_yaw_gain", "esc_sideslip_gain",
                 "esc_max_yaw_moment", "esc_filter_tau", "esc_sideslip_threshold",
                 "esc_min_speed", "esc_yaw_deadband", "esc_brake_share", "esc_brake_front_share",
                 "esc_max_drive_cut", "understeer_gradient", "wheelbase", "track",
                 "launch_level", "launch_initial_scale", "launch_ramp", "launch_abort_slip",
                 "launch_abort_seconds", "launch_end_speed", "launch_target_slip",
                 "launch_prestage", "vector_level", "mode")

    def __init__(self, production=True):
        self.enabled = True
        self.mode = 1
        if production:
            self.tc_level = 0.25
            self.tc_target = 0.11
            self.tc_slew_up = 12.0
            self.tc_slew_down = 5.0
            self.tc_max_cut = 0.60
            self.tc_min_speed = 2.0
            self.esc_level = 0.35
            self.esc_yaw_gain = 900.0
            self.esc_sideslip_gain = 1800.0
            self.esc_max_yaw_moment = 900.0
            self.esc_filter_tau = 0.04
            self.esc_sideslip_threshold = 0.075
            self.esc_min_speed = 8.0
            self.esc_yaw_deadband = 0.02
            self.esc_brake_share = 0.55
            self.esc_brake_front_share = 0.55
            self.esc_max_drive_cut = 0.35
            self.understeer_gradient = 0.0022
            self.wheelbase = 3.0
            self.track = 1.70
            self.launch_level = 1.0
            self.launch_initial_scale = 1.0
            self.launch_ramp = 0.5
            self.launch_abort_slip = 0.45
            self.launch_abort_seconds = 0.15
            self.launch_end_speed = 28.0
            self.launch_target_slip = 0.11
            self.launch_prestage = False
            self.vector_level = 0.30
        else:
            self.tc_level = 0.0
            self.tc_target = 0.10
            self.tc_slew_up = 16.0
            self.tc_slew_down = 6.0
            self.tc_max_cut = 0.95
            self.tc_min_speed = 2.0
            self.esc_level = 0.0
            self.esc_yaw_gain = 1200.0
            self.esc_sideslip_gain = 2500.0
            self.esc_max_yaw_moment = 1800.0
            self.esc_filter_tau = 0.03
            self.esc_sideslip_threshold = 0.06
            self.esc_min_speed = 8.0
            self.esc_yaw_deadband = 0.015
            self.esc_brake_share = 0.60
            self.esc_brake_front_share = 0.60
            self.esc_max_drive_cut = 0.50
            self.understeer_gradient = 0.0022
            self.wheelbase = 3.0
            self.track = 1.70
            self.launch_level = 0.0
            self.launch_initial_scale = 0.7
            self.launch_ramp = 0.6
            self.launch_abort_slip = 0.35
            self.launch_abort_seconds = 0.15
            self.launch_end_speed = 28.0
            self.launch_target_slip = 0.10
            self.launch_prestage = False
            self.vector_level = 0.0


class AssistState:
    __slots__ = ("tc_cut", "esc_filtered_yaw", "last_yaw_moment", "launch_timer",
                 "launch_abort_time", "launch_active", "launch_armed", "launch_aborted",
                 "tc_events", "esc_events", "launch_runs", "launch_aborts", "tc_integral",
                 "tc_pi_cut")

    def __init__(self):
        self.tc_cut = [0.0] * 4
        self.esc_filtered_yaw = 0.0
        self.last_yaw_moment = 0.0
        self.launch_timer = 0.0
        self.launch_abort_time = 0.0
        self.launch_active = False
        self.launch_armed = False
        self.launch_aborted = False
        self.tc_events = 0
        self.esc_events = 0
        self.launch_runs = 0
        self.launch_aborts = 0
        self.tc_integral = [0.0, 0.0, 0.0, 0.0]
        self.tc_pi_cut = [0.0, 0.0, 0.0, 0.0]


class AssistOutput:
    __slots__ = ("drive_cut", "tc_cut", "yaw_rate_target", "yaw_rate_error",
                 "yaw_moment_request", "brake_delta", "launch_scale", "launch_active",
                 "launch_aborted", "tc_active", "esc_active")

    def __init__(self):
        self.drive_cut = [0.0] * 4
        self.tc_cut = 0.0
        self.yaw_rate_target = 0.0
        self.yaw_rate_error = 0.0
        self.yaw_moment_request = 0.0
        self.brake_delta = [0.0] * 4
        self.launch_scale = 1.0
        self.launch_active = False
        self.launch_aborted = False
        self.tc_active = False
        self.esc_active = False


def yaw_rate_target(speed, steer, c):
    v = max(0.0, speed)
    s = clamp(steer, -0.6, 0.6)
    wb = max(0.5, c.wheelbase)
    k = clamp(c.understeer_gradient, 0.0, 0.05)
    return v * math.tan(s) / max(0.5, wb + k * v * v)


def assist_step(acfg, astate, inp, surface_targets=None, skip_tc=False):
    """Exact port of TourAssists::Step with configurable target-slip map."""
    out = AssistOutput()
    if not acfg.enabled:
        out.launch_scale = 1.0
        return out
    dt = inp["dt"]
    if dt <= 0.0:
        return out
    speed = max(0.0, inp["speed"])
    throttle = clamp(inp["throttle"], 0.0, 1.0)
    brake = clamp(inp["brake"], 0.0, 1.0)
    steer = inp["steer"]
    yaw_rate = inp["yaw_rate"]
    sideslip = inp["sideslip"]
    out.yaw_rate_target = yaw_rate_target(speed, steer, acfg)

    # --- Traction control ---
    tc_allowed = (not skip_tc) and acfg.tc_level > 1e-6 and brake < 0.05 and speed >= acfg.tc_min_speed
    max_cut = 0.0
    for i in range(4):
        cut = 0.0
        if tc_allowed and inp["driven"][i]:
            slip = inp["wheel_slip"][i]
            target = acfg.tc_target
            if surface_targets is not None and surface_targets[i] is not None:
                target = surface_targets[i]
            target = max(0.01, target)
            excess = (slip - target) / target
            desired = clamp(acfg.tc_level * excess * acfg.tc_max_cut, 0.0, acfg.tc_max_cut) if excess > 0.0 else 0.0
            old = clamp(astate.tc_cut[i], 0.0, acfg.tc_max_cut)
            step_rate = (acfg.tc_slew_up if desired > old else acfg.tc_slew_down) * dt
            cut = old + clamp(desired - old, -step_rate, step_rate)
            cut = clamp(cut, 0.0, acfg.tc_max_cut)
            if cut > 0.02 and old <= 0.02:
                astate.tc_events += 1
        astate.tc_cut[i] = cut
        out.drive_cut[i] = cut
        max_cut = max(max_cut, cut)
    out.tc_cut = max_cut
    out.tc_active = max_cut > 0.001

    # --- Stability control ---
    alpha_f = 1.0 - math.exp(-dt / max(0.01, acfg.esc_filter_tau))
    astate.esc_filtered_yaw += (yaw_rate - astate.esc_filtered_yaw) * alpha_f
    out.yaw_rate_error = out.yaw_rate_target - astate.esc_filtered_yaw
    esc_allowed = acfg.esc_level > 1e-6 and speed >= acfg.esc_min_speed
    if esc_allowed:
        sideslip_excess = max(0.0, abs(sideslip) - acfg.esc_sideslip_threshold)
        yaw_excess = max(0.0, abs(out.yaw_rate_error) - acfg.esc_yaw_deadband)
        if yaw_excess > 0.0 or sideslip_excess > 0.0:
            moment = acfg.esc_level * (
                acfg.esc_yaw_gain * (yaw_excess * sign(out.yaw_rate_error))
                + acfg.esc_sideslip_gain * sideslip * clamp(
                    sideslip_excess / max(0.01, acfg.esc_sideslip_threshold), 0.0, 3.0))
            moment = clamp(moment, -abs(acfg.esc_max_yaw_moment), abs(acfg.esc_max_yaw_moment))
            out.yaw_moment_request = moment
            out.esc_active = abs(moment) > 1.0
            if out.esc_active and abs(astate.last_yaw_moment) <= 1.0:
                astate.esc_events += 1
            force_delta = abs(moment) / max(0.5, acfg.track)
            torque_delta = force_delta * 0.35
            sgn = 1.0 if moment >= 0.0 else -1.0
            front = torque_delta * acfg.esc_brake_front_share
            rear = torque_delta * (1.0 - acfg.esc_brake_front_share)
            out.brake_delta[0] = 0.0 if sgn > 0.0 else -sgn * front
            out.brake_delta[1] = sgn * front if sgn > 0.0 else 0.0
            out.brake_delta[2] = 0.0 if sgn > 0.0 else -sgn * rear
            out.brake_delta[3] = sgn * rear if sgn > 0.0 else 0.0
            lim = acfg.esc_max_yaw_moment * 0.35
            for i in range(4):
                out.brake_delta[i] = clamp(out.brake_delta[i], -lim, lim)
            drive_cut = acfg.esc_level * acfg.esc_max_drive_cut * clamp(
                sideslip_excess / max(0.01, acfg.esc_sideslip_threshold), 0.0, 1.0)
            if drive_cut > 0.0:
                for i in range(4):
                    if inp["driven"][i]:
                        out.drive_cut[i] = max(out.drive_cut[i], drive_cut)
    astate.last_yaw_moment = out.yaw_moment_request

    # --- Launch control ---
    if acfg.launch_level > 1e-6 and acfg.launch_initial_scale is not None:
        arm_now = inp["launch_armed"] and throttle > 0.9 and brake < 0.05 and speed < 1.0
        if acfg.launch_prestage and speed < 1.0 and throttle > 0.9:
            # Staged variant: ramp runs while the brake is held so the car leaves
            # at full launch scale; abort logic still applies.
            if not astate.launch_active and not astate.launch_aborted:
                astate.launch_active = True
                astate.launch_armed = True
                astate.launch_aborted = False
                astate.launch_timer = 0.0
                astate.launch_abort_time = 0.0
                astate.launch_runs += 1
        elif not astate.launch_active and not astate.launch_armed and arm_now:
            astate.launch_active = True
            astate.launch_armed = True
            astate.launch_aborted = False
            astate.launch_timer = 0.0
            astate.launch_abort_time = 0.0
            astate.launch_runs += 1
        if speed < 1.0 and not inp["launch_armed"] and throttle < 0.1:
            astate.launch_armed = False
            astate.launch_aborted = False
        if astate.launch_active:
            slip = max(max(0.0, inp["wheel_slip"][0]), max(0.0, inp["wheel_slip"][1]),
                       max(0.0, inp["wheel_slip"][2]), max(0.0, inp["wheel_slip"][3]))
            astate.launch_timer += dt
            ramp = clamp(astate.launch_timer / acfg.launch_ramp, 0.0, 1.0) if acfg.launch_ramp > 1e-6 else 1.0
            initial = clamp(acfg.launch_initial_scale, 0.05, 1.0)
            out.launch_scale = initial + (1.0 - initial) * smooth_step(0.0, 1.0, ramp)
            target = max(0.01, acfg.tc_target if acfg.tc_target > 0 else 0.11)
            for i in range(4):
                if not inp["driven"][i]:
                    continue
                slip_i = inp["wheel_slip"][i]
                over = (slip_i - target) / target
                if over > 0.0:
                    cut = clamp(over * 0.8, 0.0, acfg.tc_max_cut)
                    out.drive_cut[i] = max(out.drive_cut[i], cut)
            if slip > acfg.launch_abort_slip:
                astate.launch_abort_time += dt
                if astate.launch_abort_time >= acfg.launch_abort_seconds:
                    astate.launch_active = False
                    astate.launch_aborted = True
                    astate.launch_aborts += 1
                    out.launch_aborted = True
                    out.launch_scale = 1.0
            else:
                astate.launch_abort_time = 0.0
            if speed > acfg.launch_end_speed or astate.launch_timer > acfg.launch_ramp + 10.0:
                astate.launch_active = False
    out.launch_active = astate.launch_active
    if not out.launch_active:
        out.launch_scale = 1.0
    for i in range(4):
        out.drive_cut[i] = clamp(out.drive_cut[i], 0.0, 1.0)
    return out


class Config:
    def __init__(self, profile="active"):
        self.profile = profile
        if profile == "active":
            self.tire = TireParams("race_gt3")
            self.legacy_brakes = False
            self.assists_enabled = True
            self.active_aero = True
            self.launch_envelope = True
            self.use_brake_surface = True
            self.combined_mode = "ellipse_blend"
        elif profile == "fparams":
            self.tire = TireParams("fparams")
            self.legacy_brakes = False
            self.assists_enabled = True
            self.active_aero = True
            self.launch_envelope = True
            self.use_brake_surface = True
            self.combined_mode = "ellipse_blend"
        else:
            self.tire = TireParams("compat")
            self.legacy_brakes = True
            self.assists_enabled = False
            self.active_aero = False
            self.launch_envelope = False
            self.use_brake_surface = False
            self.combined_mode = "lateral_priority"
        self.brake = BrakeControllerConfig()
        if self.legacy_brakes:
            self.brake.legacy = True
            self.brake.abs = make_abs_config("off")
            self.brake.ebd.enabled = False
            self.brake.progressive_digital = False
            self.brake.brake_assist = False
            self.brake.regen_enabled = False
            self.brake.thermal_enabled = False
        self.assists = AssistConfig(production=self.assists_enabled)
        if not self.assists_enabled:
            self.assists.enabled = False
            self.assists.launch_level = 0.0
        # Assist implementation variants for Study experiments 2/3.
        self.tc_mode = "global"             # "global" (production max cut) or "perwheel"
        self.tv_mode = "none"               # "none", "rear_bias"
        self.tv_use_controller = True
        self.tv_yaw_gain = 16000.0          # Nm per rad/s (alternative TV study controller)
        self.tv_sideslip_gain = 6000.0      # Nm per rad
        self.tv_slip_gain = 0.0             # Nm per unit right-left slip difference
        self.tv_max_yaw_nm = 1800.0
        self.tc_pi_max_cut = 0.95
        self.tc_pi_slew_up = 16.0
        self.tc_pi_slew_down = 6.0
        self.tc_pi_prop_gain = 2.0
        self.tc_pi_int_gain = 4.0
        self.tc_pi_int_limit = 0.5
        self.tc_pi_min_speed = 0.1
        self.esc_brake_mode = "production"   # or "constrained"
        self.tc_surface_map = None          # optional dict surface-index -> target slip
        self.esc_constrained_max_nm = 2500.0
        self.esc_constrained_max_yaw = 1800.0
        self.esc_constrained_thermal_limit_c = 560.0
        # Surface/weather environment (per-wheel ESurface indices)
        self.surfaces = [0, 0, 0, 0]
        self.wetness = 0.0
        self.grip_scale = [1.0, 1.0, 1.0, 1.0]
        self.surface_override = [None, None, None, None]
        # Reduction assumptions / numerical options
        self.cg_height = CG_HEIGHT
        self.roll_share_front = ROLL_SHARE_FRONT
        self.roll_share_rear = ROLL_SHARE_REAR
        self.ax_prev = 0.0
        self.ay_prev = 0.0
        self.controller_rate_hz = None       # None = inner rate
        self.sensor = None                   # dict for Exp 4
        self.hybrid_beta = 1.0               # 1 = full DOF, 0 = force request cap
        self.hybrid_lock_aware = False       # beta -> 1 when wheel slips past peak / locks
        self.presaturate_pedal = False
        self.tv_extra_yaw_nm = 0.0


def make_config(profile="active", **overrides):
    c = Config(profile)
    for k, v in overrides.items():
        setattr(c, k, v)
    return c


# ============================================================================
# 5. Battery, sensor and unified 4-wheel / 3-DOF vehicle simulator
# ============================================================================
SLIP_REGULARISATION = 9.0  # TourVehicle::SlipRegularisation (TourVehicle.h:28)


def battery_available_w(soc, boost_j, dt):
    peak = (800000.0 + (PEAK_W - 800000.0) * clamp((soc - 0.20) / 0.70, 0.0, 1.0)) * clamp(soc / 0.20, 0.0, 1.0)
    return min(peak, RATED_W + boost_j / max(dt, 1e-9), soc * USABLE_J / max(dt, 1e-9))


def battery_advance(soc, boost_j, dc_w, dt):
    soc = clamp(soc - dc_w * dt / USABLE_J, 0.0, 1.0)
    boost_j = clamp(boost_j + min(50000.0, RATED_W - dc_w) * dt, 0.0, BURST_J)
    return soc, boost_j


def fnv1a_update(h, vals):
    mask = (1 << 64) - 1
    prime = 1099511628211
    for v in vals:
        bits = struct.unpack("<Q", struct.pack("<d", float(v)))[0]
        h ^= bits
        h = (h * prime) & mask
    return h


def _surface_for_wheel(cfg, i, speed):
    tp = cfg.tire
    surf = cfg.surfaces[i]
    wet = cfg.wetness[i] if isinstance(cfg.wetness, (list, tuple)) else cfg.wetness
    grip_scale = cfg.grip_scale[i]
    ov = cfg.surface_override[i] if cfg.surface_override else None
    if cfg.use_brake_surface:
        mu_scale, rolling, hydro = brake_surface_eval(surf, wet, speed)
        relax = tp.surface_relax[surf]
        ctrl_mu = mu_scale
        if ov is not None:
            mu_scale = ov.get("mu_scale", mu_scale)
            rolling = ov.get("rolling", rolling)
            relax = ov.get("relax_scale", relax)
            ctrl_mu = ov.get("controller_mu_scale", mu_scale)
        mu_base = tp.surface_mu[0]
        grip_raw = grip_at_load(1.0, mu_base, tp)  # per-unit load factor
        return mu_scale, rolling, relax, ctrl_mu, grip_scale, grip_raw, hydro, mu_base
    else:
        mu_eff = tire_surface_mu(surf, wet, tp)
        rolling = tire_surface_rolling(surf, wet, tp)
        relax = tp.surface_relax[surf]
        ctrl_mu = 1.0
        if ov is not None:
            mu_eff = ov.get("mu_eff", mu_eff)
            rolling = ov.get("rolling", rolling)
            relax = ov.get("relax_scale", relax)
            ctrl_mu = ov.get("controller_mu_scale", 1.0)
        return mu_eff, rolling, relax, ctrl_mu, grip_scale, None, False, mu_eff


def simulate(cfg, model="dof", controls_fn=None, init_speed=0.0, lateral=False,
             max_time=20.0, h=1.0 / 960.0, stop_fn=None, stop_on_zero=False,
             cross_speeds_kph=None, cross_dist_m=None, digest=False,
             window_start=None, initial_effective_pedal=None, record_trace=None,
             max_ticks=None):
    """Run one deterministic maneuver.

    model:
      'qs'     - production quasi-static request/capacity + relaxation path
      'dof'    - explicit wheel rotational DOF (TourTire::StepWheel-like)
      'hybrid' - physical wheel omega + blended force observer beta=cfg.hybrid_beta
    """
    if controls_fn is None:
        controls_fn = lambda t, tick: (0.0, 0.0, 0.0, False)
    if cross_speeds_kph is None:
        cross_speeds_kph = []
    if cross_dist_m is None:
        cross_dist_m = []
    cross_speed_mps = {round(k / 3.6, 9): k for k in cross_speeds_kph}
    tp = cfg.tire
    acfg = cfg.assists
    bcfg = cfg.brake
    bstate = BrakeControllerState()
    astate = AssistState()
    has_wheel_dof = model in ("dof", "hybrid")
    beta = cfg.hybrid_beta if model == "hybrid" else 1.0

    # --- initial state ---
    vx = float(init_speed)
    vy = 0.0
    r = 0.0
    x = 0.0
    y = 0.0
    yaw = 0.0
    omega = [max(0.0, vx / R_WHEEL)] * 4
    relax_k = [0.0] * 4
    relax_a = [0.0] * 4
    relax_k_qs = [0.0] * 4
    alpha_initialized = [False] * 4
    omega_locked = [False] * 4
    # wheel alpha relaxation initialised to the first raw value (production
    # TS.bInitialized=false -> RelaxAlpha = RawAlpha on first call).
    ax_prev = 0.0
    ay_prev = 0.0
    aero_deploy = 0.0
    soc = 0.96
    boost_j = BURST_J
    controller_accum = 0.0
    controller_dt = h if cfg.controller_rate_hz is None else 1.0 / cfg.controller_rate_hz
    held_brake_out = None
    held_assist_out = None
    lag_torque = [0.0, 0.0, 0.0, 0.0]
    sensor = cfg.sensor or {}
    quant_slip = float(sensor.get("quant_slip", 0.0))
    noise_std = float(sensor.get("noise_std", 0.0))
    latency_ticks = int(sensor.get("latency_ticks", 0))
    pressure_tau = float(sensor.get("pressure_tau", 0.0))
    slip_queues = [[0.0] * (latency_ticks + 1) for _ in range(4)]
    motor_drive_j = [0.0, 0.0, 0.0]
    motor_regen_j = [0.0, 0.0, 0.0]
    motor_dc_j = [0.0, 0.0, 0.0]
    motor_peak_torque = [0.0, 0.0, 0.0]
    motor_drive_w_sum = [0.0, 0.0, 0.0]
    drive_force_sum_motor = [0.0, 0.0, 0.0]
    motor_samples = 0

    # --- metrics ---
    max_slip_brake = 0.0
    max_slip_drive = 0.0
    max_slip_brake_after0p5 = 0.0
    max_slip_drive_after0p5 = 0.0
    max_slip_brake_moving = 0.0
    max_slip_drive_moving = 0.0
    mean_abs_slip_moving_sum = 0.0
    mean_brake_slip_sum = 0.0
    slip_moving_samples = 0
    max_slip_rear_drive = 0.0
    max_wheel_slip_each = [0.0] * 4
    min_omega_ratio = 1.0
    min_omega_ratio_each = [1.0] * 4
    min_omega_abs = 1e9
    locked_time = 0.0
    locked_any = False
    max_abs_duty = 0.0
    abs_active_time = 0.0
    abs_scale_min = 1.0
    abs_est_slip_max = 0.0
    abs_target_min = 1.0
    abs_target_max = 0.0
    tc_cut_max = 0.0
    tc_cut_sum = 0.0
    tc_active_steps = 0
    tc_active_time = 0.0
    tc_final_cut = 0.0
    drive_cut_max = 0.0
    drive_cut_active_steps = 0
    drive_cut_sum = 0.0
    esc_max_moment = 0.0
    esc_max_yaw_err = 0.0
    esc_active_time = 0.0
    tv_yaw_request_max = 0.0
    esc_brake_delta_max = 0.0
    esc_yaw_cmd_max = 0.0
    esc_delta_per_wheel_max = [0.0, 0.0, 0.0, 0.0]
    launch_runs_seen = 0
    launch_abort_any = False
    max_sideslip = 0.0
    max_sideslip_window = 0.0
    max_yaw_rate = 0.0
    max_lateral_offset = 0.0
    max_heading = 0.0
    peak_lat_g = 0.0
    peak_long_g = 0.0
    window_lat_g_sum = 0.0
    window_lat_force_sum = 0.0
    window_count = 0
    window_yaw_sum = 0.0
    window_sideslip_sum = 0.0
    window_yaw_err_sum = 0.0
    window_speed_sum = 0.0
    window_abs_slip_sum = 0.0
    window_tc_sum = 0.0
    window_esc_moment_sum = 0.0
    window_tc_min = 1e9
    window_tc_max = 0.0
    window_abs_scale_min = 1.0
    window_abs_scale_max = 0.0
    ebd_share_min = 1.0
    ebd_share_max = 0.0
    yaw_moment_long_max = 0.0
    drive_yaw_moment_max = 0.0
    drive_yaw_moment_sum = 0.0
    brake_yaw_moment_max = 0.0
    brake_yaw_moment_sum = 0.0
    max_load_front = 0.0
    min_load_rear = 1e12
    max_disc_temp = 40.0
    max_brake_power = 0.0
    regen_mech_j_total = 0.0
    total_dc_j = 0.0
    total_discharge_j = 0.0
    total_recover_j = 0.0
    max_lateral_force = 0.0
    max_long_force = 0.0
    # crossing records
    cross_down = {}
    cross_up = {}
    dist_cross = {}
    stop_time = None
    stop_distance = None
    stop_speed_mps = 0.05
    finite = True
    trace = [] if record_trace is not None else None
    break_reason = "max_time"

    # previous state for crossing interpolation
    prev_t = 0.0
    prev_vx = vx
    prev_vy = vy
    prev_speed = abs(vx)
    prev_x = x
    prev_y = y
    # FNV digest state
    digest_h = 14695981039346656037
    mask64 = (1 << 64) - 1
    max_steps = int(max_time / h) + 1
    if max_ticks is not None:
        max_steps = min(max_steps, int(max_ticks))
    step_idx = 0

    for step_idx in range(max_steps):
        t = step_idx * h
        pedal, brake_in, steer_in, launch_armed_ext = controls_fn(t, step_idx)
        pedal = clamp(pedal, 0.0, 1.0)
        brake_in = clamp(brake_in, 0.0, 1.0)
        steer = clamp(steer_in, -0.6, 0.6)
        speed = math.hypot(vx, vy)
        v_fwd = abs(vx)
        sideslip = math.atan2(vy, max(1.0, abs(vx)))
        gas = 0.0 if brake_in > 0.0 else pedal
        launch_armed = (gas > 0.9 and brake_in < 0.05 and abs(speed) < 1.0) or bool(launch_armed_ext)
        sin_d = math.sin(steer)
        cos_d = math.cos(steer)

        # --- 1. aerodynamic state and loads (using previous acceleration) ---
        if cfg.active_aero:
            if brake_in > 0.06 and speed >= 6.0:
                pedal_f = smooth_step(0.0, 1.0, (brake_in - 0.06) / (1.0 - 0.06))
                speed_f = smooth_step(0.0, 1.0, (speed - 8.0) / (28.0 - 8.0))
                aero_target = clamp(pedal_f * speed_f, 0.0, 1.0)
            else:
                aero_target = 0.0
            tau_a = AERO_ATTACK_TAU if aero_target >= aero_deploy else AERO_RELEASE_TAU
            aero_deploy += (aero_target - aero_deploy) * (1.0 - math.exp(-h / tau_a))
        else:
            aero_target = 0.0
            aero_deploy = 0.0
        q_dyn = 0.5 * AIR_DENSITY * speed * speed
        down_f = q_dyn * (CLA_BASE * FRONT_DOWN_BASE + (BRAKE_DCLA * aero_deploy * FRONT_DOWN_BRAKE if cfg.active_aero else 0.0))
        down_r = q_dyn * (CLA_BASE * (1.0 - FRONT_DOWN_BASE) + (BRAKE_DCLA * aero_deploy * (1.0 - FRONT_DOWN_BRAKE) if cfg.active_aero else 0.0))
        drag_n = q_dyn * (CDA_BASE + (BRAKE_DCDA * aero_deploy if cfg.active_aero else 0.0))
        transfer_long = MASS * ax_prev * cfg.cg_height / WHEELBASE
        front_axle = 2.0 * STATIC_FRONT_CORNER + down_f - transfer_long
        rear_axle = 2.0 * STATIC_REAR_CORNER + down_r + transfer_long
        lat_front_diff = cfg.roll_share_front * MASS * ay_prev * cfg.cg_height / TRACK
        lat_rear_diff = cfg.roll_share_rear * MASS * ay_prev * cfg.cg_height / TRACK
        load = [
            max(0.0, front_axle * 0.5 + lat_front_diff * 0.5),
            max(0.0, front_axle * 0.5 - lat_front_diff * 0.5),
            max(0.0, rear_axle * 0.5 + lat_rear_diff * 0.5),
            max(0.0, rear_axle * 0.5 - lat_rear_diff * 0.5),
        ]
        max_load_front = max(max_load_front, load[0], load[1])
        min_load_rear = min(min_load_rear, load[2], load[3])

        # --- 2. per-wheel kinematics and surface properties ---
        wheel_y = [-HALF_TRACK, HALF_TRACK, -HALF_TRACK, HALF_TRACK]
        wheel_x = [FRONT_ARM, FRONT_ARM, -REAR_ARM, -REAR_ARM]
        vlong = [0.0] * 4
        vlat_wheel = [0.0] * 4
        alpha_raw = [0.0] * 4
        gripN = [0.0] * 4
        rolling_crr = [0.0] * 4
        relax_scale = [1.0] * 4
        ctrl_surf_mu = [1.0] * 4
        drive_grip = [0.0] * 4
        capN = [0.0] * 4
        qy_arr = [0.0] * 4
        alpha_eff = [0.0] * 4
        for i in range(4):
            vxi = vx - r * wheel_y[i]
            vyi = vy + r * wheel_x[i]
            if i < 2:
                vl = vxi * cos_d + vyi * sin_d
                vt = -vxi * sin_d + vyi * cos_d
            else:
                vl = vxi
                vt = vyi
            vlong[i] = vl
            vlat_wheel[i] = vt
            a_raw = math.atan2(vt, max(abs(vl), SLIP_REGULARISATION))
            alpha_raw[i] = a_raw
            mu_scale, crr, rlx, ctrl_mu, gscale, grip_raw, hydro, mu_base = _surface_for_wheel(cfg, i, speed)
            rolling_crr[i] = crr
            relax_scale[i] = rlx
            ctrl_surf_mu[i] = ctrl_mu
            if not alpha_initialized[i]:
                relax_a[i] = a_raw
                alpha_initialized[i] = True
            else:
                tau_a_relax = max(1e-6, tp.relax_lat * rlx / max(speed, tp.low_speed_floor))
                relax_a[i] += (a_raw - relax_a[i]) * (1.0 - math.exp(-h / tau_a_relax))
            alpha_eff[i] = relax_a[i]
            if cfg.use_brake_surface:
                gn = grip_at_load(load[i], mu_base, tp) * mu_scale * gscale
            else:
                gn = grip_at_load(load[i], mu_base, tp) * gscale
            gripN[i] = gn
            qy = -alpha_eff[i] / max(tp.peak_slip_angle, 1e-5)
            qy_arr[i] = qy
            capN[i] = gn * longitudinal_limit(qy, tp)
            if cfg.use_brake_surface:
                road_sens = clamp(1.0 - 0.08 * (load[i] / 6000.0 - 1.0), 0.72, 1.10)
                road_raw = load[i] * 1.22 * road_sens
                new_raw = grip_at_load(load[i], tp.surface_mu[0], tp)
                drive_grip[i] = gn * (road_raw / new_raw) if new_raw > 1e-6 else gn
            else:
                drive_grip[i] = gn

        # --- 3. measured slip state for controller / assist sensing ---
        kappa_meas = [0.0] * 4
        for i in range(4):
            if model == "qs":
                kappa_meas[i] = relax_k[i]  # previous relaxed request slip
            else:
                denom = max(abs(vlong[i]), tp.slip_speed_floor)
                kappa_meas[i] = clamp((omega[i] * R_WHEEL - vlong[i]) / denom,
                                      -tp.max_slip_ratio, tp.max_slip_ratio)
        # sensor model on measured slip (quantisation, noise, latency)
        slip_for_controller = [kappa_meas[i] for i in range(4)]
        if quant_slip > 0.0 or noise_std > 0.0:
            for i in range(4):
                m = kappa_meas[i]
                if quant_slip > 0.0:
                    m = round(m / quant_slip) * quant_slip
                if noise_std > 0.0:
                    u = math.sin((step_idx + 1) * 12.9898 + (i + 1) * 78.233 + 0.37) * 43758.5453
                    u = u - math.floor(u)
                    m += noise_std * math.sqrt(3.0) * (2.0 * u - 1.0)
                slip_for_controller[i] = m
        if latency_ticks > 0:
            for i in range(4):
                q = slip_queues[i]
                q.append(slip_for_controller[i])
                while len(q) > latency_ticks + 1:
                    q.pop(0)
                slip_for_controller[i] = q[0]

        # Controller / CAN update schedule (shared by assists and brake controller).
        do_update = True
        if cfg.controller_rate_hz is not None:
            controller_accum += h
            if step_idx == 0 or controller_accum + 1e-12 >= controller_dt:
                do_update = True
                ctrl_h = controller_accum if controller_accum > 0.0 else h
                controller_accum = 0.0
            else:
                do_update = False
                ctrl_h = h
        else:
            ctrl_h = h

        # --- 4. assists ---
        assist_in = {
            "speed": speed,
            "steer": steer,
            "yaw_rate": r,
            "sideslip": sideslip,
            "throttle": (pedal if acfg.launch_prestage else gas),
            "brake": brake_in,
            "dt": ctrl_h,
            "wheel_slip": [0.0] * 4,
            "driven": [True, True, True, True],
            "launch_armed": launch_armed,
        }
        for i in range(4):
            kappa_pos = max(0.0, slip_for_controller[i])
            alpha_norm = alpha_raw[i] / max(tp.peak_slip_angle, 1e-6)
            assist_in["wheel_slip"][i] = math.sqrt(kappa_pos * kappa_pos + (alpha_norm * tp.peak_slip_ratio) ** 2)
        surface_targets = None
        if cfg.tc_surface_map is not None:
            surface_targets = [cfg.tc_surface_map.get(cfg.surfaces[i], acfg.tc_target) for i in range(4)]
        use_perwheel_tc = (cfg.tc_mode == "perwheel" and cfg.assists_enabled and acfg.tc_level > 1e-6)
        if do_update:
            if cfg.assists_enabled:
                assist_out = assist_step(acfg, astate, assist_in, surface_targets, skip_tc=use_perwheel_tc)
            else:
                assist_out = AssistOutput()
                assist_out.launch_scale = 1.0
            if use_perwheel_tc:
                # Per-wheel / per-motor TC following the TourDrivetrain PI pattern
                # with a surface target-slip map; records per-wheel cuts.
                tc_allowed = brake_in < 0.05 and speed >= cfg.tc_pi_min_speed
                for i in range(4):
                    cut_pi = 0.0
                    if tc_allowed:
                        target = acfg.tc_target
                        if surface_targets is not None and surface_targets[i] is not None:
                            target = surface_targets[i]
                        target = max(0.01, target)
                        raw_slip = max(0.0, slip_for_controller[i])
                        err = (raw_slip - target) / target
                        if err > 0.0:
                            astate.tc_integral[i] = clamp(
                                astate.tc_integral[i] + cfg.tc_pi_int_gain * acfg.tc_level * err * ctrl_h,
                                0.0, cfg.tc_pi_int_limit)
                        else:
                            astate.tc_integral[i] = max(
                                0.0, astate.tc_integral[i] + cfg.tc_pi_int_gain * acfg.tc_level * err * ctrl_h)
                        desired = clamp(cfg.tc_pi_prop_gain * acfg.tc_level * err
                                        + astate.tc_integral[i], 0.0, cfg.tc_pi_max_cut)
                        old = clamp(astate.tc_pi_cut[i], 0.0, cfg.tc_pi_max_cut)
                        rate = cfg.tc_pi_slew_up if desired > old else cfg.tc_pi_slew_down
                        cut_pi = clamp(old + clamp(desired - old, -rate * ctrl_h, rate * ctrl_h),
                                       0.0, cfg.tc_pi_max_cut)
                        if cut_pi > 0.02 and old <= 0.02:
                            astate.tc_events += 1
                    astate.tc_cut[i] = cut_pi
                    astate.tc_pi_cut[i] = cut_pi
                    assist_out.drive_cut[i] = max(assist_out.drive_cut[i], cut_pi)
                assist_out.tc_cut = max(astate.tc_cut)
                assist_out.tc_active = assist_out.tc_cut > 0.001
            held_assist_out = assist_out
        else:
            assist_out = held_assist_out if held_assist_out is not None else AssistOutput()
        if astate.launch_runs > launch_runs_seen:
            launch_runs_seen = astate.launch_runs
        if assist_out.launch_aborted:
            launch_abort_any = True
        if assist_out.tc_active:
            tc_active_steps += 1
            tc_active_time += h
            tc_cut_sum += assist_out.tc_cut
        tc_cut_max = max(tc_cut_max, assist_out.tc_cut)
        tc_final_cut = assist_out.tc_cut
        max_cut_now = max(assist_out.drive_cut)
        drive_cut_max = max(drive_cut_max, max_cut_now)
        if max_cut_now > 0.01:
            drive_cut_active_steps += 1
            drive_cut_sum += max_cut_now
        if assist_out.esc_active:
            esc_active_time += h
        esc_max_moment = max(esc_max_moment, abs(assist_out.yaw_moment_request))
        esc_max_yaw_err = max(esc_max_yaw_err, abs(assist_out.yaw_rate_error))
        for i in range(4):
            esc_delta_per_wheel_max[i] = max(esc_delta_per_wheel_max[i], abs(assist_out.brake_delta[i]))

        # --- 5. ESC brake delta allocation (production or constrained) ---
        esc_brake_delta = list(assist_out.brake_delta)
        if cfg.esc_brake_mode == "constrained" and assist_out.esc_active:
            moment_req = clamp(assist_out.yaw_moment_request,
                               -cfg.esc_constrained_max_yaw, cfg.esc_constrained_max_yaw)
            # Estimate the service hydraulic torque from the current effective
            # pedal before the controller advances (used for headroom only).
            p_est = clamp(bstate.eff_pedal + (brake_in - bstate.eff_pedal) * min(1.0, 9.0 * h), 0.0, 1.0)
            pcurve = pedal_pressure_curve(p_est, bcfg.pedal_dead, 0.94) if not bcfg.legacy else p_est
            base_share_cur = clamp(bstate.ebd_share if bcfg.ebd.enabled else bcfg.ebd.base_front_share,
                                   bcfg.ebd.min_front_share, bcfg.ebd.max_front_share)
            rear_ratio_cur = 1.0
            if bcfg.ebd.enabled:
                rr = ((1.0 - base_share_cur) / max(1e-4, base_share_cur)) / (
                    (1.0 - GT3_FRONT_SHARE_BASE) / max(1e-4, GT3_FRONT_SHARE_BASE))
                rear_ratio_cur = clamp(rr, 0.45, 1.5)
            hyd_est = [
                GT3_FRONT_EFFECTIVE * pcurve, GT3_FRONT_EFFECTIVE * pcurve,
                GT3_REAR_EFFECTIVE * pcurve * rear_ratio_cur, GT3_REAR_EFFECTIVE * pcurve * rear_ratio_cur,
            ]
            if bcfg.legacy:
                hyd_est = [4500.0 * p_est, 4500.0 * p_est, 2500.0 * p_est, 2500.0 * p_est]
            side = [1, 3] if moment_req >= 0.0 else [0, 2]
            headroom = [0.0] * 4
            for i in range(4):
                cap_torque = capN[i] * R_WHEEL
                hardware_max = (GT3_FRONT_EFFECTIVE if i < 2 else GT3_REAR_EFFECTIVE) if not bcfg.legacy else (4500.0 if i < 2 else 2500.0)
                temp = bstate.wheel_temp_c[i]
                if temp > 450.0:
                    therm = clamp((cfg.esc_constrained_thermal_limit_c - temp) /
                                  max(1.0, cfg.esc_constrained_thermal_limit_c - 450.0), 0.0, 1.0)
                else:
                    therm = 1.0
                raw_head = min(cap_torque, hardware_max) - hyd_est[i]
                headroom[i] = max(0.0, min(raw_head, cfg.esc_constrained_max_nm)) * therm
            total_force_needed = abs(moment_req) / HALF_TRACK
            front_share = clamp(acfg.esc_brake_front_share, 0.0, 1.0)
            # desired front/rear brake torque on the chosen side
            want_torque = {
                side[0]: total_force_needed * front_share * R_WHEEL,
                side[1]: total_force_needed * (1.0 - front_share) * R_WHEEL,
            }
            applied = {side[0]: 0.0, side[1]: 0.0}
            leftover_force = 0.0
            for w in side:
                avail = headroom[w]
                give = min(want_torque[w], avail)
                applied[w] = give
                leftover_force += max(0.0, want_torque[w] - give) / R_WHEEL
            # redistribute leftover across the same side
            for w in side:
                if leftover_force > 0.0:
                    spare = headroom[w] - applied[w]
                    add = min(spare, leftover_force * R_WHEEL)
                    applied[w] += add
                    leftover_force = max(0.0, leftover_force - add / R_WHEEL)
            esc_brake_delta = [0.0] * 4
            for w in side:
                esc_brake_delta[w] = applied[w]

        # --- 6. brake controller (at inner rate or held CAN/pump rate) ---
        if do_update:
            regen_torque_in = [0.0] * 4
            for i in range(4):
                if bcfg.regen_enabled:
                    tread_i = abs(vlong[i]) if model == "qs" else abs(omega[i] * R_WHEEL)
                    regen_torque_in[i] = regen_available_force(i, tread_i, ctrl_h, soc) * R_WHEEL
            brake_inp = {
                "pedal": brake_in,
                "speed": speed,
                "wheel_speed": [abs(vlong[i]) for i in range(4)],
                "slip": slip_for_controller,
                "capacity": capN,
                "load": load,
                "lateral_util": [clamp(slip_shape(abs(qy_arr[i]), tp), 0.0, 1.0) for i in range(4)],
                "surface_mu_scale": ctrl_surf_mu,
                "surface": list(cfg.surfaces),
                "esc_delta": esc_brake_delta,
                "regen_torque": regen_torque_in,
                "abs_enabled": [True, True, True, True] if bcfg.abs.enabled else [False] * 4,
                "threshold_mode": not bcfg.abs.enabled,
            }
            if cfg.presaturate_pedal and step_idx == 0 and initial_effective_pedal is None:
                initial_effective_pedal = 1.0
            held_brake_out = brake_controller_step(bcfg, bstate, brake_inp, ctrl_h,
                                                   initial_eff_pedal=initial_effective_pedal)
            initial_effective_pedal = None
        brake_out = held_brake_out
        if brake_out is None:
            brake_out = BrakeOutput()
        # pressure actuator lag
        applied_brake_torque = [0.0] * 4
        applied_friction_torque = [0.0] * 4
        applied_regen_torque = [0.0] * 4
        if pressure_tau > 0.0:
            alpha_p = 1.0 - math.exp(-h / pressure_tau)
            for i in range(4):
                lag_torque[i] += (brake_out.total_torque[i] - lag_torque[i]) * alpha_p
                applied_brake_torque[i] = lag_torque[i]
                target = brake_out.total_torque[i]
                ratio = (lag_torque[i] / target) if target > 1.0 else 1.0
                applied_friction_torque[i] = brake_out.friction_torque[i] * ratio
                applied_regen_torque[i] = brake_out.regen_torque[i] * ratio
        else:
            for i in range(4):
                applied_brake_torque[i] = brake_out.total_torque[i]
                applied_friction_torque[i] = brake_out.friction_torque[i]
                applied_regen_torque[i] = brake_out.regen_torque[i]
                lag_torque[i] = applied_brake_torque[i]
        # metrics from brake controller
        if do_update:
            any_abs_active = False
            for i in range(4):
                abs_est_slip_max = max(abs_est_slip_max, brake_out.est_slip[i])
                abs_target_min = min(abs_target_min, brake_out.abs_target[i])
                abs_target_max = max(abs_target_max, brake_out.abs_target[i])
                abs_scale_min = min(abs_scale_min, brake_out.abs_scale[i])
                max_abs_duty = max(max_abs_duty, brake_out.abs_duty[i])
                if brake_out.abs_active[i]:
                    any_abs_active = True
            if any_abs_active:
                abs_active_time += h
        for i in range(4):
            max_disc_temp = max(max_disc_temp, brake_out.disc_temp[i])
            max_brake_power = max(max_brake_power,
                                  abs(applied_friction_torque[i]) * max(0.0, abs(vlong[i])) / R_WHEEL)
        mz_esc_cmd = HALF_TRACK * ((esc_brake_delta[1] + esc_brake_delta[3])
                                   - (esc_brake_delta[0] + esc_brake_delta[2])) / R_WHEEL
        esc_yaw_cmd_max = max(esc_yaw_cmd_max, abs(mz_esc_cmd))
        for i in range(4):
            esc_brake_delta_max = max(esc_brake_delta_max, abs(esc_brake_delta[i]))

        # --- 7. drive demand, launch envelope and tri-motor allocation ---
        demand = gas * (0.4 + 0.6 * gas) if not cfg.legacy_brakes else gas * (0.4 + 0.6 * gas)
        if cfg.assists_enabled:
            if cfg.tc_mode == "global":
                max_cut = max(assist_out.drive_cut)
                demand *= clamp(1.0 - max_cut, 0.0, 1.0) * clamp(assist_out.launch_scale, 0.0, 1.0)
            else:
                # per-wheel/per-motor TC: launch scale is global, unit cuts are
                # applied per motor below.
                demand *= clamp(assist_out.launch_scale, 0.0, 1.0)
        limit_w = battery_available_w(soc, boost_j, h)
        aux_w = min(AUX_W, limit_w)
        wheel_budget = max(0.0, (limit_w - aux_w) * INV_EFF * GEAR_EFF)
        if cfg.launch_envelope and demand > 1e-9:
            full_drive_force = 0.0
            if speed > 0.01:
                shaft = (7.5 * motor_torque_at_speed(speed, 7.5, 500.0, 288000.0, 21000.0)
                         + 2.0 * 9.5 * motor_torque_at_speed(speed, 9.5, 635.0, 425000.0, 27200.0))
                electrical = max(0.0, limit_w - AUX_W) * INV_EFF
                full_drive_force = GEAR_EFF * min(shaft / R_WHEEL, electrical / max(0.01, speed))
            else:
                shaft = 7.5 * 500.0 + 2.0 * 9.5 * 635.0
                electrical = max(0.0, limit_w - AUX_W) * INV_EFF
                full_drive_force = GEAR_EFF * min(shaft / R_WHEEL, 1.0e9)
            old_traction = 0.0
            for i in range(4):
                road_sens = clamp(1.0 - 0.08 * (load[i] / 6000.0 - 1.0), 0.72, 1.10)
                old_traction += load[i] * 1.22 * road_sens * clamp(cfg.grip_scale[i], 0.0, 1.0)
            if full_drive_force > 1.0 and old_traction > 1.0:
                throttle_blend = smooth_step(0.25, 0.85, gas)
                env_scale = clamp(old_traction * 1.02 / full_drive_force, 0.15, 1.0)
                demand *= 1.0 + (env_scale - 1.0) * throttle_blend
        drive_force = [0.0] * 4
        per_unit_demand = [demand, demand, demand]
        if cfg.tc_mode == "perwheel" and cfg.assists_enabled:
            cuts = assist_out.drive_cut
            per_unit_demand[0] = demand * clamp(1.0 - max(cuts[0], cuts[1]), 0.0, 1.0)
            per_unit_demand[1] = demand * clamp(1.0 - cuts[2], 0.0, 1.0)
            per_unit_demand[2] = demand * clamp(1.0 - cuts[3], 0.0, 1.0)
        vector_mz = 0.0
        if cfg.tv_mode == "rear_bias" and gas > 0.01 and brake_in <= 0.01:
            if cfg.tv_use_controller:
                yaw_target_tv = yaw_rate_target(speed, steer, acfg)
                yaw_err_tv = yaw_target_tv - r
                slip_diff_tv = assist_in["wheel_slip"][3] - assist_in["wheel_slip"][2]
                tv_request = clamp(cfg.tv_yaw_gain * yaw_err_tv
                                   + cfg.tv_sideslip_gain * sideslip
                                   + cfg.tv_slip_gain * slip_diff_tv,
                                   -cfg.tv_max_yaw_nm, cfg.tv_max_yaw_nm)
                tv_yaw_request_max = max(tv_yaw_request_max, abs(tv_request))
                vector_mz = tv_request
            else:
                vector_mz = assist_out.yaw_moment_request * acfg.vector_level
            vector_mz += getattr(cfg, "tv_extra_yaw_nm", 0.0)
        bias_force_rear = vector_mz / (2.0 * HALF_TRACK) if vector_mz != 0.0 else 0.0
        # compliance for motor allocation
        compliance = [0.0] * 4
        for i in range(4):
            compliance[i] = tp.peak_slip_ratio * abs(vlong[i]) / max(1.0, drive_grip[i])
        motor_shaft_torque = [0.0, 0.0, 0.0]
        motor_tread = [0.0, 0.0, 0.0]
        motor_force_total = [0.0, 0.0, 0.0]
        for u, motor in enumerate(MOTORS):
            wheels_u = motor["wheels"]
            n_w = len(wheels_u)
            reduction = motor["ratio"]
            factor = reduction * GEAR_EFF / (R_WHEEL * n_w)
            if model == "qs":
                base_speed = sum(vlong[w] for w in wheels_u) / n_w
                slope = sum(compliance[w] for w in wheels_u) / n_w
            else:
                base_speed = sum(omega[w] * R_WHEEL for w in wheels_u) / n_w
                slope = 0.0
            if n_w == 2:
                cap_bound = min(capN[wheels_u[0]], capN[wheels_u[1]])
            else:
                cap_bound = capN[wheels_u[0]]
            stall_t = motor["stall"]
            bias = 0.0
            if n_w == 1 and bias_force_rear != 0.0:
                w = wheels_u[0]
                bias = -bias_force_rear if (w % 2) == 1 else bias_force_rear
            demand_u = per_unit_demand[u]
            demand_bound = demand_u * stall_t * factor + bias
            high = min(cap_bound, demand_bound)
            if min(vlong[w] for w in wheels_u) < -0.1 or wheel_budget <= 0.0:
                high = 0.0
            high = max(0.0, high)
            low = 0.0
            share_budget = wheel_budget * motor["share"]
            if demand_u > 1e-12 and high > 0.0:
                for _ in range(18):
                    if high - low <= 1e-4:
                        break
                    trial = 0.5 * (low + high)
                    trial_speed = abs(base_speed + slope * trial)
                    rpm = trial_speed * reduction * 30.0 / (math.pi * R_WHEEL)
                    torque_avail = motor_torque(rpm, stall_t, motor["peak_w"], motor["max_rpm"])
                    limit_force = demand_u * torque_avail * factor + bias
                    if limit_force < 0.0:
                        limit_force = 0.0
                    if trial <= limit_force and trial * n_w * trial_speed <= share_budget:
                        low = trial
                    else:
                        high = trial
            for w in wheels_u:
                drive_force[w] = low
            tread_u = abs(base_speed + slope * low)
            motor_tread[u] = tread_u
            motor_force_total[u] = low * n_w
            motor_shaft_torque[u] = low / max(1e-9, factor)
        drive_yaw_moment = HALF_TRACK * ((drive_force[0] + drive_force[2]) - (drive_force[1] + drive_force[3]))
        drive_yaw_moment_max = max(drive_yaw_moment_max, abs(drive_yaw_moment))
        drive_yaw_moment_sum += drive_yaw_moment

        # --- 8. tire forces ---
        fx_wheel = [0.0] * 4
        fy_wheel = [0.0] * 4
        fx_tire = [0.0] * 4
        roll_force = [0.0] * 4
        brake_yaw_moment = 0.0
        kappa_used = [0.0] * 4
        for i in range(4):
            gn = gripN[i]
            qy = qy_arr[i]
            capacity = capN[i]
            direction = clamp(vlong[i] / 0.6, -1.0, 1.0)
            # rolling resistance magnitude
            roll_mag = min(rolling_crr[i] * load[i], max(0.0, capacity)) if capacity > 0.0 else 0.0
            if model == "qs":
                brake_force_mag = direction * min(applied_brake_torque[i] / R_WHEEL, max(0.0, capacity))
                roll_capped = direction * min(rolling_crr[i] * load[i],
                                             max(0.0, capacity - abs(brake_force_mag)))
                # Request = drive - brake - rolling (production uses positive magnitudes)
                request = drive_force[i] - abs(brake_force_mag) * 1.0 - abs(roll_capped) * 1.0
                if vlong[i] < -0.1:
                    # reverse-rolling case not used in this study; keep braking drag sign consistent
                    request = drive_force[i] - brake_force_mag - roll_capped
                y_req = clamp(request / gn, -1.0, 1.0) if gn > 1e-9 else 0.0
                if gn > 1e-9:
                    kappa_target = sign(y_req) * (1.0 if abs(y_req) >= 1.0 else 1.0 - (1.0 - abs(y_req)) ** (1.0 / 3.0)) * tp.peak_slip_ratio
                else:
                    kappa_target = 0.0
                if gas <= 1e-9 and brake_in <= 1e-9:
                    relax_k[i] = kappa_target
                else:
                    tau_k = max(1e-6, tp.relax_long * relax_scale[i] / max(abs(vlong[i]), tp.low_speed_floor))
                    relax_k[i] += (kappa_target - relax_k[i]) * (1.0 - math.exp(-h / tau_k))
                p = tp
                sx = clamp(relax_k[i], -p.max_slip_ratio, p.max_slip_ratio) / max(p.peak_slip_ratio, 1e-5)
                tan_peak = max(math.tan(p.peak_slip_angle), 1e-5)
                sy = -math.tan(clamp(alpha_eff[i], -p.max_slip_angle, p.max_slip_angle)) / tan_peak
                rho = math.hypot(sx, sy)
                shape = slip_shape(rho, p)
                if rho > 1e-12:
                    to_fx = gn * shape * sx / rho
                    to_fy = gn * shape * sy / rho
                else:
                    to_fx = 0.0
                    to_fy = 0.0
                # CombinedForcesRequest (request/capacity, lateral-priority ellipse)
                if abs(qy) < 1e-9:
                    y_req2 = clamp(abs(request) / gn, 0.0, 1.0) if gn > 0.0 else 0.0
                    fx_base = sign(request) * y_req2 * gn if gn > 0.0 else 0.0
                    fy_base = 0.0
                else:
                    s_lat = slip_shape(abs(qy), p)
                    long_cap = gn * math.sqrt(max(0.0, 1.0 - s_lat * s_lat))
                    fx_base = sign(request) * min(abs(request), long_cap) if gn > 0.0 else 0.0
                    fy_base = gn * s_lat * sign(qy)
                if cfg.combined_mode == "ellipse_blend":
                    lat_blend = clamp((abs(qy) - 0.02) / 0.13, 0.0, 1.0)
                    fx = to_fx + (fx_base - to_fx) * lat_blend
                    fy = fy_base + (to_fy - fy_base) * 0.15
                    fy *= 1.016
                    mag = math.hypot(fx, fy)
                    if mag > gn and mag > 1e-9:
                        fx *= gn / mag
                        fy *= gn / mag
                else:
                    fx = fx_base
                    fy = fy_base
                fx_wheel[i] = fx
                fy_wheel[i] = fy
                fx_tire[i] = fx
                kappa_used[i] = relax_k[i]
                # brake yaw moment uses actual longitudinal forces
                brake_yaw_moment += (-wheel_y[i]) * (0.0 if drive_force[i] != 0.0 else fx)
            else:
                # physical wheel DOF / hybrid
                denom = max(abs(vlong[i]), tp.slip_speed_floor)
                kappa_meas_i = clamp((omega[i] * R_WHEEL - vlong[i]) / denom,
                                     -tp.max_slip_ratio, tp.max_slip_ratio)
                tau_k = max(1e-6, tp.relax_long * relax_scale[i] / max(abs(vlong[i]), tp.low_speed_floor))
                relax_k[i] += (kappa_meas_i - relax_k[i]) * (1.0 - math.exp(-h / tau_k))
                p = tp
                sx = clamp(relax_k[i], -p.max_slip_ratio, p.max_slip_ratio) / max(p.peak_slip_ratio, 1e-5)
                tan_peak = max(math.tan(p.peak_slip_angle), 1e-5)
                sy = -math.tan(clamp(alpha_eff[i], -p.max_slip_angle, p.max_slip_angle)) / tan_peak
                rho = math.hypot(sx, sy)
                shape = slip_shape(rho, p)
                if rho > 1e-12:
                    to_fx = gn * shape * sx / rho
                    to_fy = gn * shape * sy / rho
                else:
                    to_fx = 0.0
                    to_fy = 0.0
                # rolling resistance force (signed opposing forward motion)
                fr = -direction * min(rolling_crr[i] * load[i], max(0.0, capacity)) if capacity > 0.0 else 0.0
                roll_force[i] = fr
                fx_phys = to_fx + fr
                # hybrid observer force: production request/capacity path
                if model == "hybrid" and beta < 1.0:
                    brake_force_mag = direction * min(applied_brake_torque[i] / R_WHEEL, max(0.0, capacity))
                    roll_capped = direction * min(rolling_crr[i] * load[i], max(0.0, capacity - abs(brake_force_mag)))
                    request = drive_force[i] - abs(brake_force_mag) - abs(roll_capped)
                    y_req = clamp(request / gn, -1.0, 1.0) if gn > 1e-9 else 0.0
                    if gn > 1e-9:
                        kappa_target = sign(y_req) * (1.0 if abs(y_req) >= 1.0 else (1.0 - (1.0 - abs(y_req)) ** (1.0 / 3.0))) * p.peak_slip_ratio
                    else:
                        kappa_target = 0.0
                    if gas <= 1e-9 and brake_in <= 1e-9:
                        relax_k_qs[i] = kappa_target
                    else:
                        relax_k_qs[i] += (kappa_target - relax_k_qs[i]) * (1.0 - math.exp(-h / tau_k))
                    sxq = clamp(relax_k_qs[i], -p.max_slip_ratio, p.max_slip_ratio) / max(p.peak_slip_ratio, 1e-5)
                    rhoq = math.hypot(sxq, sy)
                    shapeq = slip_shape(rhoq, p)
                    to_fxq = gn * shapeq * sxq / rhoq if rhoq > 1e-12 else 0.0
                    to_fyq = gn * shapeq * sy / rhoq if rhoq > 1e-12 else 0.0
                    if abs(qy) < 1e-9:
                        y_req2 = clamp(abs(request) / gn, 0.0, 1.0) if gn > 0.0 else 0.0
                        fx_base_q = sign(request) * y_req2 * gn if gn > 0.0 else 0.0
                        fy_base_q = 0.0
                    else:
                        s_lat = slip_shape(abs(qy), p)
                        long_cap = gn * math.sqrt(max(0.0, 1.0 - s_lat * s_lat))
                        fx_base_q = sign(request) * min(abs(request), long_cap) if gn > 0.0 else 0.0
                        fy_base_q = gn * s_lat * sign(qy)
                    lat_blend = clamp((abs(qy) - 0.02) / 0.13, 0.0, 1.0)
                    fx_qs = to_fxq + (fx_base_q - to_fxq) * lat_blend
                    fy_qs = (fy_base_q + (to_fyq - fy_base_q) * 0.15) * 1.016
                    beta_eff = beta
                    if cfg.hybrid_lock_aware:
                        slip_over = clamp(
                            (max(abs(relax_k[i]), abs(kappa_meas_i)) - p.peak_slip_ratio * 1.50)
                            / max(1e-5, p.peak_slip_ratio * 1.0), 0.0, 1.0)
                        if omega_locked[i]:
                            slip_over = 1.0
                        beta_eff = beta + (1.0 - beta) * slip_over
                    fx = fx_qs * (1.0 - beta_eff) + fx_phys * beta_eff
                    fy = fy_qs * (1.0 - beta_eff) + to_fy * beta_eff
                else:
                    fx = fx_phys
                    fy = to_fy
                mag = math.hypot(fx, fy)
                if mag > gn and mag > 1e-9:
                    fx *= gn / mag
                    fy *= gn / mag
                fx_wheel[i] = fx
                fy_wheel[i] = fy
                fx_tire[i] = to_fx
                kappa_used[i] = kappa_meas_i
                # wheel dynamics integrator (TourTire::StepWheel structure)
                drive_torque_wheel = drive_force[i] * R_WHEEL
                brake_dir = -1.0 if omega[i] < -1e-6 else 1.0
                rolling_torque = -sign(omega[i]) * abs(fr) * R_WHEEL
                net_torque = drive_torque_wheel - brake_dir * applied_brake_torque[i] - fx_tire[i] * R_WHEEL + rolling_torque
                long_stiff = gn * 3.0 / max(p.peak_slip_ratio, 1e-5)
                slope_damp = 0.0
                if abs(kappa_meas_i) <= p.peak_slip_ratio * 1.05:
                    slope_damp = long_stiff / denom
                damp = max(0.25, 1.0 + (h / I_WHEEL) * R_WHEEL * R_WHEEL * slope_damp)
                candidate = omega[i] + (h / I_WHEEL) * net_torque / damp
                if not math.isfinite(candidate):
                    candidate = 0.0
                if applied_brake_torque[i] > 0.0 and (candidate * brake_dir < 0.0 or omega[i] * candidate < 0.0):
                    candidate = 0.0
                    omega_locked[i] = True
                elif abs(candidate) > 1e-9:
                    omega_locked[i] = False
                omega[i] = candidate
            # slip metrics
            kb = max(0.0, -kappa_used[i])
            kd = max(0.0, kappa_used[i])
            max_slip_brake = max(max_slip_brake, kb)
            max_slip_drive = max(max_slip_drive, kd)
            if t >= 0.5:
                max_slip_brake_after0p5 = max(max_slip_brake_after0p5, kb)
                max_slip_drive_after0p5 = max(max_slip_drive_after0p5, kd)
            max_wheel_slip_each[i] = max(max_wheel_slip_each[i], abs(kappa_used[i]))
            if i >= 2:
                max_slip_rear_drive = max(max_slip_rear_drive, kd)
            if speed > 5.0:
                mean_abs_slip_moving_sum += abs(kappa_used[i])
                mean_brake_slip_sum += kb
                slip_moving_samples += 1
                max_slip_brake_moving = max(max_slip_brake_moving, kb)
                max_slip_drive_moving = max(max_slip_drive_moving, kd)
            if has_wheel_dof and speed > 5.0:
                ratio = abs(omega[i] * R_WHEEL) / max(speed, 1e-6)
                min_omega_ratio = min(min_omega_ratio, ratio)
                min_omega_ratio_each[i] = min(min_omega_ratio_each[i], ratio)
                min_omega_abs = min(min_omega_abs, abs(omega[i]))

        if not has_wheel_dof:
            # report the quasi-static model's effective slip but mark omega n/a
            min_omega_ratio = 1.0
            min_omega_abs = v_fwd / R_WHEEL
        # lock timing (wheel DOF only)
        if has_wheel_dof and speed > 5.0:
            if any(omega_locked) or (omega_locked[0] or omega_locked[1] or omega_locked[2] or omega_locked[3]):
                locked_any = True
                locked_time += h

        # --- 9. body forces and integration ---
        sum_fx = 0.0
        sum_fy = 0.0
        mz = 0.0
        for i in range(4):
            if i < 2:
                bx = fx_wheel[i] * cos_d - fy_wheel[i] * sin_d
                by = fx_wheel[i] * sin_d + fy_wheel[i] * cos_d
            else:
                bx = fx_wheel[i]
                by = fy_wheel[i]
            sum_fx += bx
            sum_fy += by
            mz += wheel_x[i] * by - wheel_y[i] * bx
        # aerodynamic drag opposes forward motion
        drag_dir = -sign(vx) if abs(vx) > 1e-9 else 0.0
        sum_fx += drag_dir * drag_n
        # yaw moment metrics from longitudinal forces (drive/brake asymmetry)
        mz_long = HALF_TRACK * ((fx_wheel[0] + fx_wheel[2]) - (fx_wheel[1] + fx_wheel[3]))
        yaw_moment_long_max = max(yaw_moment_long_max, abs(mz_long))
        # brake-only yaw moment from brake torques (negative forward force)
        brake_force_est = [applied_brake_torque[i] / R_WHEEL * clamp(vlong[i] / 0.6, -1.0, 1.0) for i in range(4)]
        # use actual longitudinal force excluding drive force as brake+yaw proxy only when braking
        mz_brake = HALF_TRACK * ((applied_brake_torque[1] + applied_brake_torque[3])
                                 - (applied_brake_torque[0] + applied_brake_torque[2])) / R_WHEEL
        brake_yaw_moment_max = max(brake_yaw_moment_max, abs(mz_brake))
        brake_yaw_moment_sum += mz_brake
        max_lateral_force = max(max_lateral_force, abs(sum_fy))
        max_long_force = max(max_long_force, abs(sum_fx))

        if lateral:
            ax = sum_fx / MASS + r * vy
            ay = sum_fy / MASS
            dr = mz / 5615.5  # Izz from Step 01 box inertia (UltraDrive FReplayOptions)
            # loads use force-based accelerations
            ax_prev = sum_fx / MASS
            ay_prev = ay
            vx_new = vx + ax * h
            vy_new = vy + (ay - r * vx) * h
            r_new = r + dr * h
            yaw_new = yaw + r_new * h
            # world position update (body x forward, y right, yaw clockwise)
            cy = math.cos(yaw_new)
            sy_ = math.sin(yaw_new)
            wx = vx_new * cy - vy_new * sy_
            wy = vx_new * sy_ + vy_new * cy
            x_new = x + wx * h
            y_new = y + wy * h
            vx, vy, r, yaw, x, y = vx_new, vy_new, r_new, yaw_new, x_new, y_new
        else:
            ax = sum_fx / MASS
            ax_prev = ax
            ay_prev = 0.0
            vx = vx + ax * h
            x = x + vx * h
            vy = 0.0
            r = 0.0
        # prevent reversing slightly below zero in stop tests
        if vx < 0.0 and not lateral and (brake_in > 0.0 or stop_on_zero):
            vx = 0.0
        t_new = (step_idx + 1) * h
        speed = math.hypot(vx, vy)
        # --- 10. energy, SOC and per-motor accounting ---
        regen_mech_j = 0.0
        for i in range(4):
            rr_torque = applied_regen_torque[i]
            tread_i = abs(vlong[i]) if model == "qs" else abs(omega[i] * R_WHEEL)
            regen_mech_j += rr_torque * max(0.0, tread_i) / R_WHEEL * h
        regen_mech_j_total += regen_mech_j
        drive_mech_j = 0.0
        for u, motor in enumerate(MOTORS):
            wheels_u = motor["wheels"]
            n_w = len(wheels_u)
            if model == "qs":
                drive_w = sum(drive_force[w] * abs(vlong[w]) for w in wheels_u)
            else:
                drive_w = sum(drive_force[w] * abs(omega[w] * R_WHEEL) for w in wheels_u)
            # regen split: front motor gets both front wheels, rear each one
            if n_w == 2:
                regen_w = (applied_regen_torque[0] * abs(vlong[0] if model == "qs" else omega[0] * R_WHEEL)
                           + applied_regen_torque[1] * abs(vlong[1] if model == "qs" else omega[1] * R_WHEEL)) / R_WHEEL
            else:
                w = wheels_u[0]
                regen_w = applied_regen_torque[w] * abs(vlong[w] if model == "qs" else omega[w] * R_WHEEL) / R_WHEEL
            motor_tread[u] = drive_w / max(1e-6, abs(motor_force_total[u])) if motor_force_total[u] > 1e-6 else 0.0
            mj_drive = drive_w * h
            mj_regen = regen_w * h
            motor_drive_j[u] += mj_drive
            motor_regen_j[u] += mj_regen
            dc_j = mj_drive / (GEAR_EFF * INV_EFF) - mj_regen * REGEN_EFF
            motor_dc_j[u] += dc_j
            motor_peak_torque[u] = max(motor_peak_torque[u], abs(motor_shaft_torque[u]))
            motor_drive_w_sum[u] += drive_w
            drive_mech_j += mj_drive
        total_aux_j = min(AUX_W, limit_w) * h
        # incremental DC energy this step (motor DC accounting accumulated above)
        step_dc_j = total_aux_j
        for u, motor in enumerate(MOTORS):
            wheels_u = motor["wheels"]
            if model == "qs":
                drive_w = sum(drive_force[w] * abs(vlong[w]) for w in wheels_u)
                if len(wheels_u) == 2:
                    regen_w = (applied_regen_torque[0] * abs(vlong[0]) + applied_regen_torque[1] * abs(vlong[1])) / R_WHEEL
                else:
                    w = wheels_u[0]
                    regen_w = applied_regen_torque[w] * abs(vlong[w]) / R_WHEEL
            else:
                drive_w = sum(drive_force[w] * abs(omega[w] * R_WHEEL) for w in wheels_u)
                if len(wheels_u) == 2:
                    regen_w = (applied_regen_torque[0] * abs(omega[0] * R_WHEEL)
                               + applied_regen_torque[1] * abs(omega[1] * R_WHEEL)) / R_WHEEL
                else:
                    w = wheels_u[0]
                    regen_w = applied_regen_torque[w] * abs(omega[w] * R_WHEEL) / R_WHEEL
            step_dc_j += drive_w * h / (GEAR_EFF * INV_EFF) - regen_w * h * REGEN_EFF
        soc_old = soc
        dc_w_step = step_dc_j / h
        soc, boost_j = battery_advance(soc, boost_j, dc_w_step, h)
        total_dc_j += step_dc_j
        if step_dc_j >= 0.0:
            total_discharge_j += step_dc_j
        else:
            total_recover_j += -step_dc_j

        # --- 11. metrics and crossings ---
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(r)
                and math.isfinite(x) and math.isfinite(y) and all(math.isfinite(o) for o in omega)
                and all(math.isfinite(v) for v in fx_wheel) and all(math.isfinite(v) for v in fy_wheel)):
            finite = False
            break_reason = "non_finite"
            break
        # window stats
        if window_start is not None and t_new >= window_start:
            window_lat_g_sum += (sum_fy / MASS) / G
            window_lat_force_sum += sum_fy
            window_yaw_sum += r
            window_sideslip_sum += sideslip
            window_yaw_err_sum += assist_out.yaw_rate_error
            window_speed_sum += speed
            window_abs_slip_sum += sum(abs(kappa_used[i]) for i in range(4)) * 0.25
            window_tc_sum += assist_out.tc_cut
            window_esc_moment_sum += assist_out.yaw_moment_request
            window_tc_min = min(window_tc_min, assist_out.tc_cut)
            window_tc_max = max(window_tc_max, assist_out.tc_cut)
            window_abs_scale_min = min(window_abs_scale_min, min(brake_out.abs_scale))
            window_abs_scale_max = max(window_abs_scale_max, max(brake_out.abs_scale))
            window_count += 1
        ebd_share_min = min(ebd_share_min, bstate.ebd_share)
        ebd_share_max = max(ebd_share_max, bstate.ebd_share)
        max_sideslip = max(max_sideslip, abs(sideslip))
        if window_start is None or t_new >= window_start:
            max_sideslip_window = max(max_sideslip_window, abs(sideslip))
        max_yaw_rate = max(max_yaw_rate, abs(r))
        max_lateral_offset = max(max_lateral_offset, abs(y))
        max_heading = max(max_heading, abs(yaw))
        peak_lat_g = max(peak_lat_g, abs(sum_fy / MASS / G))
        peak_long_g = max(peak_long_g, abs(sum_fx / MASS / G))
        # crossings
        prev_speed = prev_speed
        if cross_speeds_kph:
            for vth, kph in cross_speed_mps.items():
                if prev_speed > vth and speed <= vth and kph not in cross_down:
                    frac = (prev_speed - vth) / max(prev_speed - speed, 1e-12)
                    frac = clamp(frac, 0.0, 1.0)
                    cross_down[kph] = {"t": prev_t + frac * h, "x": prev_x + frac * (x - prev_x),
                                       "y": prev_y + frac * (y - prev_y),
                                       "yaw": yaw, "vx": vx, "vy": vy}
                if prev_speed < vth and speed >= vth and kph not in cross_up:
                    frac = (vth - prev_speed) / max(speed - prev_speed, 1e-12)
                    frac = clamp(frac, 0.0, 1.0)
                    cross_up[kph] = {"t": prev_t + frac * h, "x": prev_x + frac * (x - prev_x),
                                     "y": prev_y + frac * (y - prev_y),
                                     "yaw": yaw, "vx": vx, "vy": vy}
            for d in cross_dist_m:
                if prev_x < d <= x and d not in dist_cross:
                    frac = (d - prev_x) / max(x - prev_x, 1e-12)
                    dist_cross[d] = {"t": prev_t + frac * h, "speed_mps": prev_vx + frac * (vx - prev_vx),
                                     "vx": prev_vx + frac * (vx - prev_vx)}
        # trace record
        if trace is not None:
            trace.append({
                "t": t_new, "vx": vx, "vy": vy, "r": r, "x": x, "y": y,
                "slip": list(kappa_used), "omega_ratio": abs(omega[0] * R_WHEEL) / max(speed, 1e-6) if has_wheel_dof else 1.0,
                "abs_scale": list(brake_out.abs_scale), "tc_cut": assist_out.tc_cut,
                "brake_torque": list(applied_brake_torque), "drive_force": list(drive_force),
            })
        if digest:
            vals = [t_new, vx, vy, r, x, y, yaw, relax_k[0], relax_k[1], relax_k[2], relax_k[3],
                    omega[0], omega[1], omega[2], omega[3], bstate.eff_pedal, bstate.ebd_share,
                    bstate.abs_scale[0], bstate.abs_scale[1], bstate.abs_scale[2], bstate.abs_scale[3],
                    astate.tc_cut[0], astate.tc_cut[1], astate.tc_cut[2], astate.tc_cut[3],
                    astate.esc_filtered_yaw, astate.launch_timer, astate.launch_scale if hasattr(astate, "launch_scale") else 0.0,
                    soc, boost_j, aero_deploy]
            digest_h = fnv1a_update(digest_h, vals)
        # stop condition
        if stop_on_zero and speed <= stop_speed_mps:
            stop_time = t_new
            stop_distance = x
            break_reason = "stopped"
            # update prev then break
            prev_t, prev_speed, prev_x, prev_y, prev_vx, prev_vy = t_new, speed, x, y, vx, vy
            break
        if stop_fn is not None and stop_fn(t_new, x, y, vx, vy, speed):
            break_reason = "stop_fn"
            prev_t, prev_speed, prev_x, prev_y, prev_vx, prev_vy = t_new, speed, x, y, vx, vy
            break
        prev_t, prev_speed, prev_x, prev_y, prev_vx, prev_vy = t_new, speed, x, y, vx, vy

    final_t = (step_idx + 1) * h
    if finite and not math.isfinite(x):
        finite = False
    res = {
        "model": model,
        "profile": cfg.profile,
        "h": h,
        "steps": step_idx + 1,
        "time_s": final_t,
        "distance_m": x,
        "final_speed_mps": math.hypot(vx, vy),
        "final_vx": vx,
        "final_state": [vx, vy, r, x, y, yaw],
        "final_kph": math.hypot(vx, vy) * 3.6,
        "stop_time_s": stop_time,
        "stop_distance_m": stop_distance,
        "cross_down": cross_down,
        "cross_up": cross_up,
        "dist_cross": {str(k): v for k, v in dist_cross.items()},
        "finite": finite,
        "break_reason": break_reason,
        "has_wheel_dof": has_wheel_dof,
        "max_slip_brake": max_slip_brake,
        "max_slip_drive": max_slip_drive,
        "max_slip_brake_after0p5": max_slip_brake_after0p5,
        "max_slip_drive_after0p5": max_slip_drive_after0p5,
        "max_slip_brake_moving": max_slip_brake_moving,
        "max_slip_drive_moving": max_slip_drive_moving,
        "max_slip_rear_drive": max_slip_rear_drive,
        "mean_abs_slip_moving": mean_abs_slip_moving_sum / slip_moving_samples if slip_moving_samples else 0.0,
        "mean_brake_slip_moving": mean_brake_slip_sum / slip_moving_samples if slip_moving_samples else 0.0,
        "max_wheel_slip_each": max_wheel_slip_each,
        "min_omega_ratio": min_omega_ratio,
        "min_omega_ratio_each": min_omega_ratio_each,
        "min_omega_abs": min_omega_abs if min_omega_abs < 1e8 else None,
        "locked_time_s": locked_time,
        "locked_any": locked_any,
        "locked_final": list(omega_locked),
        "abs_cycles": list(brake_out.abs_cycles),
        "abs_cycles_max": max(brake_out.abs_cycles) if brake_out else 0,
        "abs_duty_avg": sum(brake_out.abs_duty) * 0.25 if brake_out else 0.0,
        "abs_active_time_s": abs_active_time,
        "abs_scale_min": abs_scale_min,
        "abs_est_slip_max": abs_est_slip_max,
        "abs_target_min": abs_target_min,
        "abs_target_max": abs_target_max,
        "max_abs_duty": max_abs_duty,
        "tc_cut_max": tc_cut_max,
        "tc_mean_cut_active": tc_cut_sum / max(1, tc_active_steps),
        "tc_active_time_s": tc_active_time,
        "tc_events": astate.tc_events,
        "tc_final_cut": tc_final_cut,
        "drive_cut_max": drive_cut_max,
        "drive_cut_mean_active": drive_cut_sum / max(1, drive_cut_active_steps),
        "drive_cut_active_time_s": drive_cut_active_steps * h,
        "esc_events": astate.esc_events,
        "esc_max_yaw_moment": esc_max_moment,
        "esc_max_yaw_error": esc_max_yaw_err,
        "esc_active_time_s": esc_active_time,
        "tv_yaw_request_max": tv_yaw_request_max,
        "esc_brake_delta_max_nm": esc_brake_delta_max,
        "esc_yaw_cmd_max_nm": esc_yaw_cmd_max,
        "esc_delta_per_wheel_max_nm": esc_delta_per_wheel_max,
        "launch_runs": astate.launch_runs,
        "launch_aborts": astate.launch_aborts,
        "launch_active_final": astate.launch_active,
        "launch_aborted_any": launch_abort_any,
        "max_sideslip_rad": max_sideslip,
        "max_sideslip_window_rad": max_sideslip_window,
        "max_yaw_rate_rads": max_yaw_rate,
        "max_lateral_offset_m": max_lateral_offset,
        "max_heading_rad": max_heading,
        "peak_lat_g": peak_lat_g,
        "peak_long_g": peak_long_g,
        "window_lat_g_avg": window_lat_g_sum / window_count if window_count else 0.0,
        "window_lat_force_avg": window_lat_force_sum / window_count if window_count else 0.0,
        "window_yaw_rate_avg": window_yaw_sum / window_count if window_count else 0.0,
        "window_sideslip_avg": window_sideslip_sum / window_count if window_count else 0.0,
        "window_yaw_error_avg": window_yaw_err_sum / window_count if window_count else 0.0,
        "window_speed_avg": window_speed_sum / window_count if window_count else 0.0,
        "window_abs_slip_avg": window_abs_slip_sum / window_count if window_count else 0.0,
        "window_tc_cut_avg": window_tc_sum / window_count if window_count else 0.0,
        "window_esc_moment_avg": window_esc_moment_sum / window_count if window_count else 0.0,
        "window_tc_p2p": (window_tc_max - window_tc_min) if window_count else 0.0,
        "window_tc_min": window_tc_min if window_count else 0.0,
        "window_tc_max": window_tc_max if window_count else 0.0,
        "window_abs_scale_p2p": (window_abs_scale_max - window_abs_scale_min) if window_count else 0.0,
        "window_abs_scale_min": window_abs_scale_min if window_count else 1.0,
        "window_abs_scale_max": window_abs_scale_max if window_count else 1.0,
        "yaw_moment_long_max": yaw_moment_long_max,
        "drive_yaw_moment_max": drive_yaw_moment_max,
        "drive_yaw_moment_avg": drive_yaw_moment_sum / max(1, step_idx + 1),
        "brake_yaw_moment_max": brake_yaw_moment_max,
        "brake_yaw_moment_avg": brake_yaw_moment_sum / max(1, step_idx + 1),
        "max_load_front_n": max_load_front,
        "min_load_rear_n": min_load_rear,
        "max_disc_temp_c": max_disc_temp,
        "max_brake_power_w": max_brake_power,
        "max_lateral_force_n": max_lateral_force,
        "max_long_force_n": max_long_force,
        "motor_drive_j": motor_drive_j,
        "motor_regen_j": motor_regen_j,
        "motor_dc_j": motor_dc_j,
        "motor_peak_torque_nm": motor_peak_torque,
        "motor_energy_share": [motor_drive_j[u] / max(1e-9, sum(motor_drive_j)) for u in range(3)],
        "motor_wh_drive": [j / 3600.0 for j in motor_drive_j],
        "soc_final": soc,
        "soc_delta": soc - 0.96,
        "regen_mech_j": regen_mech_j_total,
        "dc_energy_j": total_dc_j,
        "discharge_j": total_discharge_j,
        "recover_j": total_recover_j,
        "final_brake_eff_pedal": bstate.eff_pedal,
        "final_ebd_share": bstate.ebd_share,
        "ebd_share_min": ebd_share_min,
        "ebd_share_max": ebd_share_max,
        "final_abs_scale": list(brake_out.abs_scale),
        "final_abs_cycles": list(brake_out.abs_cycles),
    }
    if digest:
        res["digest"] = "0x%016x" % (digest_h & mask64)
    if trace is not None:
        res["trace"] = trace
    return res


# ============================================================================
# 6. Scenario helpers and validation against production captures
# ============================================================================
def brake_segment(res, v0_kph, v1_kph, init_speed_kph=None):
    """Distance/time between two speed points of one stop (interpolated)."""
    if init_speed_kph is not None and v0_kph >= init_speed_kph - 0.01 and v0_kph not in res["cross_down"]:
        start = {"t": 0.0, "x": 0.0}
    else:
        start = res["cross_down"].get(v0_kph)
        if start is None:
            start = res["cross_up"].get(v0_kph)
    if start is None:
        return None
    if v1_kph <= 0:
        if res["stop_time_s"] is None:
            end = {"t": res["time_s"], "x": res["distance_m"]}
        else:
            end = {"t": res["stop_time_s"], "x": res["stop_distance_m"]}
    else:
        end = res["cross_down"].get(v1_kph)
        if end is None:
            return None
    dist = end["x"] - start["x"]
    dt = end["t"] - start["t"]
    v0 = v0_kph / 3.6
    v1 = max(0.0, v1_kph / 3.6)
    avg_g = (v0 * v0 - v1 * v1) / (2.0 * max(dist, 1e-9)) / G if v1_kph > 0 else (v0 * v0) / (2.0 * max(dist, 1e-9)) / G
    return {"distance_m": dist, "time_s": dt, "avg_g": avg_g}


def run_brake_stop(cfg, model="qs", v0_kph=100.0, v1_kph=0.0, h=1.0 / 960.0,
                   lateral=False, presaturate=True, max_time=15.0, digest=False,
                   window_start=None, stop_at_target=False):
    """Straight full-pedal stop from v0 to v1 (v1=0 stops the car)."""
    init_speed = v0_kph / 3.6
    cfg.presaturate_pedal = presaturate
    speeds = [v0_kph]
    if v1_kph > 0:
        speeds.append(v1_kph)
    if v0_kph >= 300.0:
        speeds.extend([x for x in (300, 250, 200, 150, 100, 50) if x < v0_kph and x > v1_kph])
    stop_fn = None
    stop_on_zero = False
    if v1_kph <= 0:
        stop_on_zero = True
    elif stop_at_target:
        stop_fn = lambda t, x, y, vx, vy, speed: speed <= v1_kph / 3.6 - 1e-6
    res = simulate(cfg, model=model, controls_fn=lambda t, tick: (0.0, 1.0, 0.0, False),
                   init_speed=init_speed, lateral=lateral, max_time=max_time, h=h,
                   stop_fn=stop_fn, stop_on_zero=stop_on_zero,
                   cross_speeds_kph=speeds, digest=digest, window_start=window_start)
    seg = brake_segment(res, v0_kph, v1_kph, init_speed)
    if seg:
        res["distance_m"] = seg["distance_m"]
        res["time_s"] = seg["time_s"]
        res["avg_g"] = seg["avg_g"]
    return res


def run_launch(cfg, model="qs", max_time=12.0, h=1.0 / 960.0, lateral=False,
               pedal=1.0, steer=0.0, surfaces=None, digest=False, window_start=None,
               stop_at_400=True):
    cross_speeds = [100, 200, 300]
    cross_dist = [100.0, 200.0, 400.0]
    if surfaces is not None:
        cfg.surfaces = surfaces
    stop_fn = None
    if stop_at_400:
        stop_fn = lambda t, x, y, vx, vy, speed: x >= 400.0
    return simulate(cfg, model=model,
                    controls_fn=lambda t, tick: (pedal, 0.0, steer, False),
                    init_speed=0.0, lateral=lateral, max_time=max_time, h=h,
                    stop_fn=stop_fn, cross_speeds_kph=cross_speeds,
                    cross_dist_m=cross_dist, digest=digest, window_start=window_start)


def validate_baselines():
    out = {}
    t0 = time.perf_counter()
    # Active production: continuous 300->0 stop with keyboard pedal ramp (9/s)
    cfg = make_config("active")
    res = run_brake_stop(cfg, "qs", 300.0, 0.0, presaturate=False, max_time=8.0)
    out["active_qs_continuous_300_0"] = {
        "300_100": brake_segment(res, 300, 100, 300.0),
        "300_0": brake_segment(res, 300, 0, 300.0),
        "200_0": brake_segment(res, 200, 0, 300.0),
        "100_0": brake_segment(res, 100, 0, 300.0),
        "peak_pedal": res["final_brake_eff_pedal"],
        "abs_cycles": res["abs_cycles"],
    }
    # Active production: independent pre-saturated full-pedal stops
    for v in (100.0, 200.0):
        cfg = make_config("active")
        r = run_brake_stop(cfg, "qs", v, 0.0, presaturate=True, max_time=8.0)
        out[f"active_qs_{int(v)}_0_presat"] = {
            "distance_m": r["distance_m"], "time_s": r["time_s"], "avg_g": r["avg_g"],
            "abs_cycles": r["abs_cycles"], "abs_duty_avg": r["abs_duty_avg"],
        }
    # Active production launch
    cfg = make_config("active")
    r = run_launch(cfg, "qs", max_time=12.0)
    out["active_qs_launch"] = {
        "0_100_s": r["cross_up"].get(100, {}).get("t"),
        "0_200_s": r["cross_up"].get(200, {}).get("t"),
        "0_300_s": r["cross_up"].get(300, {}).get("t"),
        "400m_s": r["dist_cross"].get("400.0", {}).get("t"),
        "400m_kph": r["dist_cross"].get("400.0", {}).get("speed_mps", 0.0) * 3.6,
        "final_kph": r["final_kph"],
        "soc_delta": r["soc_delta"],
    }
    # Compat profile: continuous 300->0, legacy direct pedal
    cfg = make_config("compat")
    res = run_brake_stop(cfg, "qs", 300.0, 0.0, presaturate=False, max_time=9.0)
    out["compat_qs_continuous_300_0"] = {
        "300_100": brake_segment(res, 300, 100, 300.0),
        "300_0": brake_segment(res, 300, 0, 300.0),
        "200_0": brake_segment(res, 200, 0, 300.0),
        "100_0": brake_segment(res, 100, 0, 300.0),
    }
    cfg = make_config("compat")
    r = run_launch(cfg, "qs", max_time=12.0)
    out["compat_qs_launch"] = {
        "0_100_s": r["cross_up"].get(100, {}).get("t"),
        "0_200_s": r["cross_up"].get(200, {}).get("t"),
        "400m_s": r["dist_cross"].get("400.0", {}).get("t"),
        "400m_kph": r["dist_cross"].get("400.0", {}).get("speed_mps", 0.0) * 3.6,
    }
    out["runtime_s"] = time.perf_counter() - t0
    return out


# ============================================================================
# 7. Experiment 1 — wheel rotational DOF vs quasi-static request/capacity
# ============================================================================
CAPTURED_BASELINES = {
    "active": {
        "300_100_m": 186.02, "300_0_m": 212.92, "200_0_m": 102.0943,
        "100_0_m": 26.8965, "to100_s": 2.38202, "to200_s": 5.86526,
        "time400_s": 9.25365, "trap400_kph": 252.8307,
        "source": "Docs/BrakingResults.md 3.1 & Docs/PhysicsBaseline.json (120 Hz straight capture, 2dd6429)",
    },
    "compat": {
        "300_100_m": 236.86, "300_0_m": 269.03, "200_0_m": 125.0819,
        "100_0_m": 32.1676, "to100_s": 2.38834, "to200_s": 5.83877,
        "time400_s": 9.24533, "trap400_kph": 253.046,
        "source": "Docs/BrakingResults.md 3.6 & BrakeAnalysis.py COMPAT_BASELINE",
    },
}


def rel_pct(value, ref):
    if value is None or ref is None or abs(ref) < 1e-12:
        return None
    return (value - ref) / ref * 100.0


def emit(tag, pairs):
    parts = []
    for k, v in pairs:
        if isinstance(v, float):
            parts.append(f"{k}={v:.4g}")
        else:
            parts.append(f"{k}={v}")
    print(f"TOUR ASSIST STUDY {tag} " + " ".join(parts))


def pick(res, keys):
    return {k: res.get(k) for k in keys}


STOP_KEYS = ["distance_m", "time_s", "avg_g", "max_slip_brake_after0p5", "mean_brake_slip_moving",
             "max_slip_brake_moving",
             "min_omega_ratio", "locked_time_s", "locked_final", "abs_cycles", "abs_cycles_max",
             "abs_duty_avg", "abs_active_time_s", "abs_scale_min", "abs_target_min",
             "abs_target_max", "max_wheel_slip_each", "final_brake_eff_pedal", "final_ebd_share",
             "max_disc_temp_c", "finite"]
LAUNCH_KEYS = ["max_slip_drive_after0p5", "max_slip_drive", "max_slip_rear_drive",
               "max_slip_drive_moving",
               "mean_abs_slip_moving", "drive_cut_max", "drive_cut_mean_active",
               "tc_cut_max", "tc_events", "launch_runs", "launch_aborts", "launch_aborted_any",
               "motor_energy_share", "motor_peak_torque_nm", "motor_wh_drive", "soc_delta",
               "final_kph", "max_load_front_n", "min_load_rear_n", "finite"]


def launch_metrics(res):
    d = {
        "to100_s": res["cross_up"].get(100, {}).get("t"),
        "to200_s": res["cross_up"].get(200, {}).get("t"),
        "time400_s": res["dist_cross"].get("400.0", {}).get("t"),
        "trap400_kph": (res["dist_cross"].get("400.0", {}).get("speed_mps") or 0.0) * 3.6,
    }
    d.update(pick(res, LAUNCH_KEYS))
    return d


def stop_metrics(res):
    d = pick(res, STOP_KEYS)
    d["distance_m"] = res.get("distance_m")
    d["time_s"] = res.get("time_s")
    d["avg_g"] = res.get("avg_g")
    return d


def run_brake_300_100(cfg, model):
    return run_brake_stop(cfg, model, 300.0, 100.0, presaturate=True,
                          max_time=5.0, stop_at_target=True)


def tire_combined_debug(tp, load, kappa, alpha, mode):
    """Steady tire force at fixed alpha and slip for QS production vs DOF ellipse."""
    gn = grip_at_load(load, tp.surface_mu[0], tp)
    peak = tp.peak_slip_ratio
    k = clamp(kappa, -tp.max_slip_ratio, tp.max_slip_ratio)
    tan_peak = max(math.tan(tp.peak_slip_angle), 1e-5)
    if mode == "dof":
        sx = k / peak
        sy = -math.tan(alpha) / tan_peak
        rho = math.hypot(sx, sy)
        if rho > 1e-12:
            shape = slip_shape(rho, tp)
            fx = gn * shape * sx / rho
            fy = gn * shape * sy / rho
        else:
            fx = fy = 0.0
        return {"fx": fx, "fy": fy, "kappa_used": k, "rho": rho}
    # QS production active path: request/capacity + relaxation capped at peak
    k_eff = sign(k) * min(abs(k), peak)
    request = sign(k) * gn * slip_shape(abs(k_eff) / peak, tp) if abs(k_eff) > 1e-12 else 0.0
    qy = -alpha / max(tp.peak_slip_angle, 1e-5)
    s_lat = slip_shape(abs(qy), tp)
    long_cap = gn * math.sqrt(max(0.0, 1.0 - s_lat * s_lat))
    fx_base = sign(request) * min(abs(request), long_cap)
    fy_base = gn * s_lat * sign(qy)
    sx = k_eff / peak
    sy = -math.tan(alpha) / tan_peak
    rho = math.hypot(sx, sy)
    if rho > 1e-12:
        shape = slip_shape(rho, tp)
        to_fx = gn * shape * sx / rho
        to_fy = gn * shape * sy / rho
    else:
        to_fx = to_fy = 0.0
    lat_blend = clamp((abs(qy) - 0.02) / 0.13, 0.0, 1.0)
    fx = to_fx + (fx_base - to_fx) * lat_blend
    fy = (fy_base + (to_fy - fy_base) * 0.15) * 1.016
    mag = math.hypot(fx, fy)
    if mag > gn and mag > 1e-9:
        fx *= gn / mag
        fy *= gn / mag
    return {"fx": fx, "fy": fy, "kappa_used": k_eff, "rho": rho}


def exp1(verbose=True):
    t_start = time.perf_counter()
    out = {}
    tp = TireParams("race_gt3")

    # --- 1a. validation of the reduced QS model against production captures ---
    validation = {}
    for profile in ("active", "compat"):
        cap = CAPTURED_BASELINES[profile]
        cfg = make_config(profile)
        res = run_brake_stop(cfg, "qs", 300.0, 0.0, presaturate=False,
                             max_time=8.0 if profile == "active" else 9.0)
        seg = {
            "300_100": brake_segment(res, 300, 100, 300.0),
            "300_0": brake_segment(res, 300, 0, 300.0),
            "200_0": brake_segment(res, 200, 0, 300.0),
            "100_0": brake_segment(res, 100, 0, 300.0),
        }
        cfg = make_config(profile)
        lr = run_launch(cfg, "qs", max_time=12.0)
        lm = launch_metrics(lr)
        val = {
            "captured": cap,
            "calc": {
                "300_100_m": seg["300_100"]["distance_m"],
                "300_0_m": seg["300_0"]["distance_m"],
                "200_0_m": seg["200_0"]["distance_m"],
                "100_0_m": seg["100_0"]["distance_m"],
                "to100_s": lm["to100_s"], "to200_s": lm["to200_s"],
                "time400_s": lm["time400_s"], "trap400_kph": lm["trap400_kph"],
            },
        }
        val["error_pct"] = {k: rel_pct(val["calc"][k], cap[k]) for k in val["calc"]}
        validation[profile] = val
        if verbose:
            emit(f"exp1 validate {profile}",
                 [("300_100_m", val["calc"]["300_100_m"]), ("err_pct", val["error_pct"]["300_100_m"]),
                  ("100_0_m", val["calc"]["100_0_m"]), ("err_pct", val["error_pct"]["100_0_m"]),
                  ("to100_s", val["calc"]["to100_s"]), ("err_pct", val["error_pct"]["to100_s"]),
                  ("time400_s", val["calc"]["time400_s"]), ("err_pct", val["error_pct"]["time400_s"])])
    out["validation"] = validation

    # --- 1b. hybrid beta calibration against the QS baseline ---
    def fresh(beta, lock_aware=False):
        c = make_config("active")
        c.hybrid_beta = beta
        c.hybrid_lock_aware = lock_aware
        return c

    ref = {}
    c = make_config("active")
    r = run_brake_stop(c, "qs", 100.0, 0.0, presaturate=True, max_time=6.0)
    ref["100_0_m"] = r["distance_m"]
    c = make_config("active")
    r = run_brake_stop(c, "qs", 200.0, 0.0, presaturate=True, max_time=7.0)
    ref["200_0_m"] = r["distance_m"]
    c = make_config("active")
    r = run_brake_300_100(c, "qs")
    ref["300_100_m"] = r["distance_m"]
    c = make_config("active")
    r = run_launch(c, "qs", max_time=12.0)
    lm = launch_metrics(r)
    ref["to100_s"] = lm["to100_s"]
    ref["time400_s"] = lm["time400_s"]
    ref["trap400_kph"] = lm["trap400_kph"]
    if verbose:
        emit("exp1 qs_ref", [("100_0_m", ref["100_0_m"]), ("200_0_m", ref["200_0_m"]),
             ("300_100_m", ref["300_100_m"]), ("to100_s", ref["to100_s"]),
             ("time400_s", ref["time400_s"]), ("trap400_kph", ref["trap400_kph"])])

    sweep = []
    betas = [0.0, 0.05, 0.10, 0.15, 0.20, 0.40]
    best = None
    err_keys = ("100_0_m", "200_0_m", "300_100_m", "to100_s", "time400_s")
    for beta in betas:
        row = {"beta": beta}
        c = fresh(beta)
        r = run_brake_stop(c, "hybrid", 100.0, 0.0, presaturate=True, max_time=6.0)
        row["100_0_m"] = r["distance_m"]
        c = fresh(beta)
        r = run_brake_stop(c, "hybrid", 200.0, 0.0, presaturate=True, max_time=7.0)
        row["200_0_m"] = r["distance_m"]
        c = fresh(beta)
        r = run_brake_300_100(c, "hybrid")
        row["300_100_m"] = r["distance_m"]
        c = fresh(beta)
        r = run_launch(c, "hybrid", max_time=12.0)
        lm = launch_metrics(r)
        row["to100_s"] = lm["to100_s"]
        row["time400_s"] = lm["time400_s"]
        row["trap400_kph"] = lm["trap400_kph"]
        row["err_pct"] = {k: rel_pct(row[k], ref[k]) for k in err_keys}
        row["max_brake_err_pct"] = max(abs(row["err_pct"][k]) for k in ("100_0_m", "200_0_m", "300_100_m"))
        row["max_all_err_pct"] = max(abs(row["err_pct"][k]) for k in err_keys)
        sweep.append(row)
        if best is None or row["max_all_err_pct"] < best["max_all_err_pct"]:
            best = row
        if verbose:
            emit(f"exp1 hybrid beta={beta}", [("100_0_m", row["100_0_m"]), ("200_0_m", row["200_0_m"]),
                 ("300_100_m", row["300_100_m"]), ("to100_s", row["to100_s"]),
                 ("time400_s", row["time400_s"]), ("max_err_pct", row["max_all_err_pct"])])
    selected_beta = best["beta"]
    out["hybrid_calibration"] = {
        "reference_qs": ref, "sweep": sweep, "selected_beta": selected_beta,
        "selected_max_all_err_pct": best["max_all_err_pct"],
        "selected_max_brake_err_pct": best["max_brake_err_pct"],
        "objective": "minimise max |relative error| vs QS over 100-0, 200-0, 300-100, 0-100 and 400 m",
    }
    if verbose:
        emit("exp1 hybrid_selected", [("beta", selected_beta), ("max_err_pct", best["max_all_err_pct"])])

    # --- 1c. model comparison scenarios ---
    def model_cfg(model):
        if model == "hybrid":
            return fresh(selected_beta, False)
        if model == "hybrid_lock":
            return fresh(selected_beta, True)
        return make_config("active")

    model_names = ["qs", "dof", "hybrid", "hybrid_lock"]
    model_key = {"qs": "qs", "dof": "dof", "hybrid": "hybrid", "hybrid_lock": "hybrid"}
    scenarios = {}

    def add_stop_scenario(name, v0, v1, stop_at_target=False, max_time=7.0):
        scenarios[name] = {}
        for mname in model_names:
            m = model_key[mname]
            c = model_cfg(mname)
            if stop_at_target:
                r = run_brake_stop(c, m, v0, v1, presaturate=True, max_time=max_time, stop_at_target=True)
            else:
                r = run_brake_stop(c, m, v0, v1, presaturate=True, max_time=max_time)
            scenarios[name][mname] = stop_metrics(r)
            if verbose:
                sm = scenarios[name][mname]
                emit(f"exp1 {name} {mname}", [("dist", sm["distance_m"]), ("t", sm["time_s"]),
                     ("avg_g", sm["avg_g"]), ("slip", sm["max_slip_brake_after0p5"]),
                     ("minratio", sm["min_omega_ratio"]), ("cycles", sm["abs_cycles_max"]),
                     ("duty", sm["abs_duty_avg"]), ("finite", sm["finite"])])

    add_stop_scenario("brake_100_0", 100.0, 0.0)
    add_stop_scenario("brake_200_0", 200.0, 0.0)
    add_stop_scenario("brake_300_100", 300.0, 100.0, stop_at_target=True, max_time=5.0)

    scenarios["abs_off_100_0"] = {}
    for mname in model_names:
        m = model_key[mname]
        c = model_cfg(mname)
        c.brake.abs.enabled = False
        r = run_brake_stop(c, m, 100.0, 0.0, presaturate=True, max_time=8.0)
        d = stop_metrics(r)
        d["locked_final"] = r["locked_final"]
        d["max_slip_brake"] = r["max_slip_brake"]
        d["mean_brake_slip_moving"] = r["mean_brake_slip_moving"]
        scenarios["abs_off_100_0"][mname] = d
        if verbose:
            emit(f"exp1 abs_off_100_0 {mname}", [("dist", d["distance_m"]), ("t", d["time_s"]),
                 ("maxslip", d["max_slip_brake"]), ("locked_t", d["locked_time_s"]),
                 ("minratio", d["min_omega_ratio"]), ("locked_final", d["locked_final"])])

    scenarios["launch"] = {}
    for mname in model_names:
        m = model_key[mname]
        c = model_cfg(mname)
        r = run_launch(c, m, max_time=12.0)
        lm = launch_metrics(r)
        scenarios["launch"][mname] = lm
        if verbose:
            emit(f"exp1 launch {mname}", [("0_100", lm["to100_s"]), ("400m", lm["time400_s"]),
                 ("trap", lm["trap400_kph"]), ("slip05", lm["max_slip_drive_after0p5"]),
                 ("maxslip", lm["max_slip_drive"]), ("dcut", lm["drive_cut_max"]),
                 ("aborts", lm["launch_aborts"]), ("soc_dpct", lm["soc_delta"] * 100.0)])
    out["scenarios"] = scenarios

    # --- 1d. combined-slip analytic table (fixed load/alpha) ---
    load_ref = 7000.0
    alpha_ref = math.radians(2.0)
    comb_rows = []
    base_qs = tire_combined_debug(tp, load_ref, 0.0, alpha_ref, "qs")
    base_dof = tire_combined_debug(tp, load_ref, 0.0, alpha_ref, "dof")
    for mode, slip_list, base in (("qs", [0.0, -0.05, -0.10], base_qs),
                                  ("dof", [0.0, -0.05, -0.10, -0.30, -1.0], base_dof)):
        for kappa in slip_list:
            f = tire_combined_debug(tp, load_ref, kappa, alpha_ref, mode)
            comb_rows.append({
                "model": mode, "slip_ratio": kappa, "fx_n": f["fx"], "fy_n": f["fy"],
                "lat_retention_pct": (f["fy"] / base["fy"] * 100.0) if abs(base["fy"]) > 1e-9 else 0.0,
            })
    out["combined_slip_analytic"] = {
        "load_n": load_ref, "alpha_deg": 2.0,
        "base_fy_qs_n": base_qs["fy"], "base_fy_dof_n": base_dof["fy"],
        "rows": comb_rows,
    }
    if verbose:
        for row in comb_rows:
            emit("exp1 combined", [("model", row["model"]), ("slip", row["slip_ratio"]),
                 ("fx", row["fx_n"]), ("fy", row["fy_n"]), ("ret_pct", row["lat_retention_pct"])])

    # --- 1e. dynamic trail braking / combined-slip cornering ---
    trail = {}
    for mname in model_names:
        m = model_key[mname]
        c = model_cfg(mname)
        rcoast = simulate(c, m, controls_fn=lambda t, tick: (0.22, 0.0, 0.035, False),
                          init_speed=100.0 / 3.6, lateral=True, max_time=1.0,
                          h=1.0 / 960.0, window_start=0.4)
        c2 = model_cfg(mname)
        rtrail = simulate(c2, m, controls_fn=lambda t, tick: (0.0, 0.8, 0.035, False),
                          init_speed=100.0 / 3.6, lateral=True, max_time=1.0,
                          h=1.0 / 960.0, window_start=0.4)
        ret = (rtrail["window_lat_force_avg"] / rcoast["window_lat_force_avg"] * 100.0
               if abs(rcoast["window_lat_force_avg"]) > 1.0 else None)
        trail[mname] = {
            "coast": pick(rcoast, ["final_kph", "window_lat_g_avg", "window_lat_force_avg",
                                   "window_speed_avg", "max_sideslip_rad", "finite"]),
            "trail_brake_0p8": pick(rtrail, ["final_kph", "distance_m", "window_lat_g_avg",
                                              "window_lat_force_avg", "window_speed_avg",
                                              "max_yaw_rate_rads", "max_sideslip_rad",
                                              "max_slip_brake_after0p5", "mean_brake_slip_moving",
                                              "finite"]),
            "lat_force_retention_pct": ret,
        }
        if verbose:
            emit(f"exp1 trail {mname}", [("coast_latg", rcoast["window_lat_g_avg"]),
                 ("trail_latg", rtrail["window_lat_g_avg"]),
                 ("ret_pct", ret if ret is not None else -1.0),
                 ("final_kph", rtrail["final_kph"]), ("slip", rtrail["max_slip_brake_after0p5"]),
                 ("side", rtrail["max_sideslip_rad"])])
    out["trail_braking"] = trail

    # --- 1f. lockup recovery for physical wheel models ---
    recovery = {}
    for mname in ("dof", "hybrid_lock"):
        m = model_key[mname]
        c = model_cfg(mname)
        ctrl = lambda t, tick: (0.0, 1.0 if t < 0.8 else 0.0, 0.0, False)
        r = simulate(c, m, controls_fn=ctrl, init_speed=100.0 / 3.6, lateral=False,
                     max_time=1.8, h=1.0 / 960.0, record_trace=True)
        trace = r["trace"]
        locked_time_pre = 0.0
        min_ratio_pre = 1.0
        omega_ratio_release = 1.0
        recover_time = None
        v_at_release = None
        for rec in trace:
            if rec["t"] < 0.8:
                if rec["omega_ratio"] < 0.05:
                    locked_time_pre += 1.0 / 960.0
                min_ratio_pre = min(min_ratio_pre, rec["omega_ratio"])
            else:
                if v_at_release is None:
                    v_at_release = rec["vx"]
                    omega_ratio_release = rec["omega_ratio"]
                if recover_time is None and rec["omega_ratio"] >= 0.95:
                    recover_time = rec["t"] - 0.8
        recovery[mname] = {
            "locked_time_pre_s": locked_time_pre,
            "min_omega_ratio_pre": min_ratio_pre,
            "speed_at_release_kph": (v_at_release or 0.0) * 3.6,
            "omega_ratio_at_release": omega_ratio_release,
            "recovery_time_to_95pct_s": recover_time,
            "final_speed_kph": r["final_kph"],
            "finite": r["finite"],
        }
        if verbose:
            emit(f"exp1 lockup_recovery {mname}", [("locked_pre_s", locked_time_pre),
                 ("minratio", min_ratio_pre), ("v_rel_kph", (v_at_release or 0.0) * 3.6),
                 ("recover_s", recover_time if recover_time is not None else -1.0)])
    out["lockup_recovery"] = recovery

    # --- 1g. step/rate sensitivity and stability for 100-0 ---
    rate_sens = {}
    for mname in ("qs", "dof", "hybrid_lock"):
        m = model_key[mname]
        rows = {}
        rate_list = (240, 480, 960, 1920) if mname != "hybrid_lock" else (960, 1920)
        for hz in rate_list:
            c = model_cfg(mname)
            r = run_brake_stop(c, m, 100.0, 0.0, presaturate=True, max_time=6.0, h=1.0 / hz)
            rows[str(hz)] = {
                "distance_m": r["distance_m"], "time_s": r["time_s"],
                "max_slip_after0p5": r["max_slip_brake_after0p5"],
                "abs_cycles_max": r["abs_cycles_max"],
                "min_omega_ratio": r["min_omega_ratio"],
                "finite": r["finite"],
            }
        base = rows["1920"]["distance_m"]
        for hz in rate_list:
            rows[str(hz)]["dist_err_vs_1920_pct"] = rel_pct(rows[str(hz)]["distance_m"], base)
        rate_sens[mname] = rows
        if verbose:
            for hz in rate_list:
                rr = rows[str(hz)]
                emit(f"exp1 rate {mname} {hz}Hz", [("dist", rr["distance_m"]),
                     ("err_pct", rr["dist_err_vs_1920_pct"]), ("slip", rr["max_slip_after0p5"]),
                     ("cycles", rr["abs_cycles_max"]), ("finite", rr["finite"])])
    out["rate_sensitivity"] = rate_sens

    # --- 1h. CPU proxy ---
    cpu = {}
    for mname in ("qs", "dof", "hybrid", "hybrid_lock"):
        m = model_key[mname]
        c = model_cfg(mname)
        t0 = time.perf_counter()
        r = run_brake_stop(c, m, 100.0, 0.0, presaturate=True, max_time=6.0)
        dt = time.perf_counter() - t0
        cpu[mname] = {"elapsed_s": dt, "steps": r["steps"],
                      "us_per_step": dt / max(1, r["steps"]) * 1.0e6}
        if verbose:
            emit(f"exp1 cpu {mname}", [("us_per_step", cpu[mname]["us_per_step"]), ("steps", r["steps"])])
    out["cpu_proxy"] = {
        "note": "Python 3 reduced-order loop, relative cost only; not Unreal C++ timing.",
        "models": cpu,
    }
    out["runtime_s"] = time.perf_counter() - t_start
    return out


# ============================================================================
# 8. Experiment 2 — per-wheel TC, tri-motor torque vectoring and ESC allocation
# ============================================================================
def run_launch_100(cfg, model="dof", max_time=5.0, surfaces=None, lateral=False):
    if surfaces is not None:
        cfg.surfaces = surfaces
    return simulate(cfg, model, controls_fn=lambda t, tick: (1.0, 0.0, 0.0, False),
                    init_speed=0.0, lateral=lateral, max_time=max_time,
                    h=1.0 / 960.0, stop_fn=lambda t, x, y, vx, vy, speed: speed >= 100.0 / 3.6 + 0.02,
                    cross_speeds_kph=[100])


def run_tv_corner(cfg, model="dof", steer=0.05, v0=16.0, thr_start=0.3,
                  max_time=2.5, window_start=1.5, grip=None, surfaces=None):
    if grip is not None:
        cfg.grip_scale = grip
    if surfaces is not None:
        cfg.surfaces = surfaces
    def ctrl(t, tick):
        return (1.0 if t >= thr_start else 0.0, 0.0, steer, False)
    return simulate(cfg, model, controls_fn=ctrl, init_speed=v0, lateral=True,
                    max_time=max_time, h=1.0 / 960.0, window_start=window_start)


def exp2(verbose=True):
    t_start = time.perf_counter()
    out = {}
    model = "dof"

    def cfg_mode(mode, tv_gain_yaw=40000.0, tv_gain_sideslip=12000.0, launch_level=0.0):
        c = make_config("active")
        c.tc_mode = "global" if mode == "global" else "perwheel"
        c.tv_mode = "rear_bias" if mode == "perwheel_tv" else "none"
        c.tc_pi_min_speed = 0.0
        c.assists.launch_level = launch_level
        c.assists.tc_level = 0.25
        if mode == "perwheel_tv":
            c.tv_yaw_gain = tv_gain_yaw
            c.tv_sideslip_gain = tv_gain_sideslip
        return c

    # --- 2a. straight launch (TC-only and production launch reference) ---
    dry_launch = {}
    dry_configs = [
        ("production_launch", cfg_mode("global", launch_level=1.0), True),
        ("global_tc_only", cfg_mode("global", launch_level=0.0), False),
        ("perwheel_tc_only", cfg_mode("perwheel", launch_level=0.0), False),
        ("perwheel_tv_tc_only", cfg_mode("perwheel_tv", launch_level=0.0), False),
    ]
    for name, c, _ in dry_configs:
        r = run_launch(c, model, max_time=12.0, lateral=False)
        lm = launch_metrics(r)
        lm["tc_events"] = r["tc_events"]
        lm["max_wheel_slip_each"] = r["max_wheel_slip_each"]
        dry_launch[name] = lm
        if verbose:
            emit(f"exp2 dry {name}", [("0_100", lm["to100_s"]), ("400m", lm["time400_s"]),
                 ("trap", lm["trap400_kph"]), ("slip05", lm["max_slip_drive_after0p5"]),
                 ("mean_slip", lm["mean_abs_slip_moving"]), ("dcut", lm["drive_cut_max"]),
                 ("tc", lm["tc_cut_max"]), ("events", lm["tc_events"]),
                 ("share", [round(x, 3) for x in lm["motor_energy_share"]]),
                 ("soc_dpct", lm["soc_delta"] * 100.0)])
    out["tc_launch_dry"] = dry_launch

    # --- 2b. split-mu launch (left dry / right wet and right kerb) ---
    split_launch = {}
    for surf_name, surfaces in (("wet", [0, 1, 0, 1]), ("kerb", [0, 2, 0, 2])):
        sec = {}
        modes = [("production_launch", cfg_mode("global", launch_level=1.0)),
                 ("global_tc_only", cfg_mode("global", launch_level=0.0)),
                 ("perwheel_tc_only", cfg_mode("perwheel", launch_level=0.0)),
                 ("perwheel_tv_tc_only", cfg_mode("perwheel_tv", launch_level=0.0))]
        if surf_name == "kerb":
            modes = [modes[0], modes[1], modes[2]]
        for name, c in modes:
            c.surfaces = list(surfaces)
            r = simulate(c, model, controls_fn=lambda t, tick: (1.0, 0.0, 0.0, False),
                         init_speed=0.0, lateral=True, max_time=4.0, h=1.0 / 960.0,
                         cross_speeds_kph=[100], window_start=2.0)
            d = {
                "to100_s": r["cross_up"].get(100, {}).get("t"),
                "final_kph_4s": r["final_kph"],
                "max_slip_drive_after0p5": r["max_slip_drive_after0p5"],
                "max_slip_drive_moving": r["max_slip_drive_moving"],
                "max_wheel_slip_each": r["max_wheel_slip_each"],
                "window_abs_slip_avg": r["window_abs_slip_avg"],
                "drive_cut_max": r["drive_cut_max"],
                "drive_cut_mean_active": r["drive_cut_mean_active"],
                "tc_cut_max": r["tc_cut_max"],
                "tc_events": r["tc_events"],
                "max_yaw_rate_rads": r["max_yaw_rate_rads"],
                "max_sideslip_rad": r["max_sideslip_rad"],
                "max_lateral_offset_m": r["max_lateral_offset_m"],
                "max_heading_rad": r["max_heading_rad"],
                "drive_yaw_moment_max": r["drive_yaw_moment_max"],
                "tv_yaw_request_max": r["tv_yaw_request_max"],
                "esc_max_yaw_moment": r["esc_max_yaw_moment"],
                "motor_energy_share": r["motor_energy_share"],
                "motor_wh_drive": r["motor_wh_drive"],
                "soc_delta": r["soc_delta"],
                "finite": r["finite"],
            }
            sec[name] = d
            if verbose:
                emit(f"exp2 split_{surf_name} {name}", [("t100", d["to100_s"] or -1.0),
                     ("v4s", d["final_kph_4s"]), ("slip", d["max_slip_drive_moving"]),
                     ("yaw", d["max_yaw_rate_rads"]), ("lat", d["max_lateral_offset_m"]),
                     ("yawM", d["drive_yaw_moment_max"]), ("tvreq", d["tv_yaw_request_max"]),
                     ("share", [round(x, 3) for x in d["motor_energy_share"]]),
                     ("soc_dpct", d["soc_delta"] * 100.0)])
        split_launch[surf_name] = sec
    out["tc_launch_split_mu"] = split_launch

    # --- 2c. corner exit (dry) ---
    corner_exit = {}
    for name, mode in (("global", "global"), ("perwheel", "perwheel"), ("perwheel_tv", "perwheel_tv")):
        c = cfg_mode(mode)
        r = run_tv_corner(c, model)
        d = pick(r, ["final_kph", "max_sideslip_rad", "max_sideslip_window_rad",
                     "max_yaw_rate_rads", "window_lat_g_avg", "window_yaw_rate_avg",
                     "window_sideslip_avg", "window_yaw_error_avg", "max_slip_drive_moving",
                     "drive_cut_max", "tc_cut_max", "tc_events", "tv_yaw_request_max",
                     "drive_yaw_moment_max", "max_lateral_offset_m", "max_heading_rad",
                     "motor_energy_share", "finite"])
        corner_exit[name] = d
        if verbose:
            emit(f"exp2 corner_exit {name}", [("v", d["final_kph"]), ("latG", d["window_lat_g_avg"]),
                 ("side", d["max_sideslip_rad"]), ("yaw", d["max_yaw_rate_rads"]),
                 ("slip", d["max_slip_drive_moving"]), ("dcut", d["drive_cut_max"]),
                 ("tvreq", d["tv_yaw_request_max"]), ("finite", d["finite"])])
    out["tc_corner_exit"] = corner_exit

    # --- 2d. rear TV authority sweep on corner exit (open-loop yaw request) ---
    tv_sweep = []
    for extra in (-1200.0, 0.0, 1200.0):
        c = cfg_mode("perwheel_tv", launch_level=0.0)
        c.tv_use_controller = False
        c.assists.esc_level = 0.0
        c.tv_extra_yaw_nm = extra
        r = run_tv_corner(c, model)
        row = {
            "requested_extra_yaw_nm": extra,
            "final_kph": r["final_kph"],
            "final_heading_rad": r["max_heading_rad"],
            "max_lateral_offset_m": r["max_lateral_offset_m"],
            "max_yaw_rate_rads": r["max_yaw_rate_rads"],
            "window_yaw_rate_avg": r["window_yaw_rate_avg"],
            "window_sideslip_avg": r["window_sideslip_avg"],
            "drive_yaw_moment_max": r["drive_yaw_moment_max"],
            "drive_yaw_moment_avg": r["drive_yaw_moment_avg"],
            "window_lat_g_avg": r["window_lat_g_avg"],
            "finite": r["finite"],
        }
        tv_sweep.append(row)
        if verbose:
            emit(f"exp2 tv_sweep req={extra}", [("yawM_max", row["drive_yaw_moment_max"]),
                 ("yawM_avg", row["drive_yaw_moment_avg"]), ("yaw", row["window_yaw_rate_avg"]),
                 ("offset", row["max_lateral_offset_m"]), ("heading", row["final_heading_rad"]),
                 ("v", row["final_kph"])])
    out["tv_authority_sweep"] = tv_sweep

    # --- 2e. coast / regen energy distribution ---
    regen = {}
    for name, mode in (("global", "global"), ("perwheel_tv", "perwheel_tv")):
        if name == "perwheel_tv" and "global" in regen:
            regen[name] = dict(regen["global"])
            regen[name]["note"] = "copied: no drive demand, so per-wheel TC/TV modes cannot alter coast/regen"
            continue
        c = cfg_mode(mode, launch_level=0.0)
        c.tv_use_controller = False
        r = simulate(c, model, controls_fn=lambda t, tick: (0.0, 0.0 if t < 0.5 else 0.25, 0.0, False),
                     init_speed=100.0 / 3.6, lateral=False, max_time=3.5, h=1.0 / 960.0)
        mj = r["motor_regen_j"]
        share = [j / max(1e-9, sum(mj)) for j in mj]
        d = {
            "final_kph": r["final_kph"], "distance_m": r["distance_m"],
            "regen_mech_j": r["regen_mech_j"], "recover_j": r["recover_j"],
            "soc_delta": r["soc_delta"], "motor_regen_wh": [j / 3600.0 for j in mj],
            "motor_regen_share": share, "motor_drive_j": r["motor_drive_j"],
            "finite": r["finite"],
        }
        regen[name] = d
        if verbose:
            emit(f"exp2 regen {name}", [("regen_J", r["regen_mech_j"]),
                 ("recover_J", r["recover_j"]), ("soc_dpct", r["soc_delta"] * 100.0),
                 ("wh", [round(j / 3600.0, 2) for j in mj]),
                 ("share", [round(x, 3) for x in share])])
    # regen TV potential from TourBrakeDrivetrain available force
    pot = {}
    for kph in (50.0, 100.0, 200.0):
        v = kph / 3.6
        forces = [regen_available_force(i, v, 1.0 / 120.0, 0.96) for i in range(4)]
        pot[str(int(kph))] = {
            "available_force_n_per_wheel": forces,
            "total_n": sum(forces),
            "max_rear_diff_yaw_moment_nm": HALF_TRACK * max(forces[2], forces[3]),
        }
    regen["regen_tv_potential"] = pot
    out["coast_regen"] = regen

    # --- 2f. ESC brake-delta allocation and drive cut ---
    def esc_cfg(mode):
        c = make_config("active")
        if mode == "off":
            c.assists.esc_level = 0.0
        elif mode == "production":
            pass
        elif mode == "production_on":
            c.assists.esc_level = 0.75
        elif mode == "constrained":
            c.esc_brake_mode = "constrained"
        elif mode == "constrained_on":
            c.esc_brake_mode = "constrained"
            c.assists.esc_level = 0.75
        elif mode == "constrained_strong":
            c.esc_brake_mode = "constrained"
            c.assists.esc_level = 1.0
            c.assists.esc_yaw_gain = 2400.0
            c.assists.esc_sideslip_gain = 4000.0
            c.assists.esc_max_yaw_moment = 1800.0
            c.esc_constrained_max_yaw = 1800.0
        return c

    esc_scenarios = {
        "understeer_power": dict(v0=27.0, steer=0.11, pedal_from=0.2, brake=0.0, grip=None, mt=2.0, win=1.3),
        "oversteer_power": dict(v0=22.0, steer=0.04, pedal_from=0.2, brake=0.0,
                                grip=[1.0, 1.0, 0.76, 0.76], mt=2.0, win=1.3),
        "understeer_brake": dict(v0=27.0, steer=0.07, pedal_from=None, brake=0.9,
                                 grip=None, mt=1.2, win=0.6),
    }
    esc_results = {}
    modes = ["off", "production", "production_on", "constrained", "constrained_on", "constrained_strong"]
    for sc_name, spec in esc_scenarios.items():
        sec = {}
        modes_here = ["off", "production", "constrained", "constrained_strong"] if sc_name == "understeer_brake" else modes
        for mode in modes_here:
            c = esc_cfg(mode)
            if spec["grip"] is not None:
                c.grip_scale = list(spec["grip"])
            def ctrl(t, tick, sp=spec):
                pedal = 1.0 if (sp["pedal_from"] is not None and t >= sp["pedal_from"]) else 0.0
                return (pedal, sp["brake"], sp["steer"], False)
            r = simulate(c, model, controls_fn=ctrl, init_speed=spec["v0"], lateral=True,
                         max_time=spec["mt"], h=1.0 / 960.0, window_start=spec["win"])
            d = pick(r, ["final_kph", "max_sideslip_rad", "max_yaw_rate_rads",
                         "window_sideslip_avg", "window_yaw_error_avg", "window_lat_g_avg",
                         "max_lateral_offset_m", "max_heading_rad", "esc_max_yaw_moment",
                         "esc_yaw_cmd_max_nm", "esc_brake_delta_max_nm",
                         "esc_delta_per_wheel_max_nm", "esc_active_time_s", "esc_events",
                         "drive_cut_max", "tc_cut_max", "max_disc_temp_c", "finite"])
            sec[mode] = d
            if verbose:
                emit(f"exp2 esc {sc_name} {mode}", [("side", d["max_sideslip_rad"]),
                     ("yaw", d["max_yaw_rate_rads"]), ("winYawErr", d["window_yaw_error_avg"]),
                     ("escM", d["esc_max_yaw_moment"]), ("cmdM", d["esc_yaw_cmd_max_nm"]),
                     ("bdelta", d["esc_brake_delta_max_nm"]), ("dcut", d["drive_cut_max"]),
                     ("v", d["final_kph"]), ("finite", d["finite"])])
        esc_results[sc_name] = sec
    out["esc_allocation"] = esc_results
    out["runtime_s"] = time.perf_counter() - t_start
    return out


# ============================================================================
# 9. Experiment 3 — multi-level ABS / TC / ESC / launch / EBD mode maps
# ============================================================================
def exp3(verbose=True):
    t_start = time.perf_counter()
    out = {}
    model = "dof"

    # --- 3a. ABS modes ---
    abs_modes = {}
    abs_results = {}
    for mode in ("off", "weak", "default", "strong"):
        sec = {}
        for surf_name, surfaces in (("dry", [0, 0, 0, 0]), ("wet", [1, 1, 1, 1])):
            c = make_config("active")
            c.surfaces = surfaces
            c.brake.abs = make_abs_config(mode) if mode != "default" else AbsConfig()
            r = run_brake_stop(c, model, 100.0, 0.0, presaturate=True, max_time=7.0)
            d = pick(r, ["distance_m", "time_s", "avg_g", "max_slip_brake_moving",
                         "max_slip_brake_after0p5", "mean_brake_slip_moving", "locked_time_s",
                         "abs_cycles_max", "abs_duty_avg", "abs_scale_min", "abs_target_min",
                         "abs_target_max", "finite"])
            sec[surf_name] = d
            if verbose:
                emit(f"exp3 abs {mode} {surf_name}", [("dist", d["distance_m"]), ("t", d["time_s"]),
                     ("slip", d["max_slip_brake_moving"]), ("locked", d["locked_time_s"]),
                     ("cycles", d["abs_cycles_max"]), ("duty", d["abs_duty_avg"]),
                     ("min_scale", d["abs_scale_min"]), ("finite", d["finite"])])
        abs_modes[mode] = sec
    out["abs_modes"] = abs_modes

    # --- 3b. TC modes (launch control off to isolate TC; wet surface map) ---
    tc_defs = {
        "off": dict(level=0.0, target=0.10, max_cut=0.95, up=16.0, down=6.0, mode="global", map=None),
        "weak": dict(level=0.15, target=0.13, max_cut=0.60, up=10.0, down=4.0, mode="global", map=None),
        "default": dict(level=0.25, target=0.11, max_cut=0.60, up=12.0, down=5.0, mode="global", map=None),
        "strong": dict(level=0.60, target=0.10, max_cut=0.75, up=16.0, down=6.0, mode="global", map=None),
        "wet_map": dict(level=0.50, target=0.11, max_cut=0.75, up=16.0, down=6.0, mode="global",
                        map={0: 0.11, 1: 0.085, 2: 0.075, 3: 0.12, 4: 0.11}),
    }
    tc_modes = {}
    for mode, spec in tc_defs.items():
        def mk_cfg(spec=spec, surfaces=None):
            c = make_config("active")
            c.tc_mode = spec["mode"]
            c.assists.launch_level = 0.0
            c.assists.tc_level = spec["level"]
            c.assists.tc_target = spec["target"]
            c.assists.tc_max_cut = spec["max_cut"]
            c.assists.tc_slew_up = spec["up"]
            c.assists.tc_slew_down = spec["down"]
            c.tc_surface_map = spec["map"]
            if surfaces is not None:
                c.surfaces = list(surfaces)
            return c
        c = mk_cfg()
        if mode in ("off", "default", "strong"):
            r_dry = run_launch(c, model, max_time=12.0, lateral=False)
            lm = launch_metrics(r_dry)
        else:
            r_dry = run_launch_100(c, model, max_time=4.0)
            lm = {"to100_s": r_dry["cross_up"].get(100, {}).get("t"),
                  "time400_s": None, "trap400_kph": None}
        c_wet = mk_cfg(surfaces=[1, 1, 1, 1])
        r_wet = run_launch_100(c_wet, model, max_time=4.0, surfaces=[1, 1, 1, 1])
        d = {
            "dry_to100_s": lm["to100_s"], "dry_time400_s": lm["time400_s"],
            "dry_trap400_kph": lm["trap400_kph"],
            "dry_max_slip_moving": r_dry["max_slip_drive_moving"],
            "dry_mean_slip": r_dry["mean_abs_slip_moving"],
            "dry_tc_cut_max": r_dry["tc_cut_max"], "dry_tc_events": r_dry["tc_events"],
            "wet_to100_s": r_wet["cross_up"].get(100, {}).get("t"),
            "wet_max_slip_moving": r_wet["max_slip_drive_moving"],
            "wet_mean_slip": r_wet["mean_abs_slip_moving"],
            "wet_tc_cut_max": r_wet["tc_cut_max"], "wet_tc_events": r_wet["tc_events"],
            "wet_final_kph": r_wet["final_kph"],
            "finite": r_dry["finite"] and r_wet["finite"],
        }
        tc_modes[mode] = d
        if verbose:
            emit(f"exp3 tc {mode}", [("d0_100", d["dry_to100_s"]), ("d400m", d["dry_time400_s"]),
                 ("w0_100", d["wet_to100_s"]), ("d_slip", d["dry_max_slip_moving"]),
                 ("w_slip", d["wet_max_slip_moving"]), ("d_tc", d["dry_tc_cut_max"]),
                 ("w_tc", d["wet_tc_cut_max"]), ("finite", d["finite"])])
    out["tc_modes"] = tc_modes

    # --- 3c. ESC modes ---
    esc_modes = {}
    for mode, level in (("off", 0.0), ("sport_default", 0.35), ("on", 0.75)):
        c_over = make_config("active")
        c_over.assists.esc_level = level
        c_over.grip_scale = [1.0, 1.0, 0.76, 0.76]
        def ctrl_over(t, tick):
            return (1.0 if t >= 0.2 else 0.0, 0.0, 0.04, False)
        r_over = simulate(c_over, model, controls_fn=ctrl_over, init_speed=22.0, lateral=True,
                          max_time=2.0, h=1.0 / 960.0, window_start=1.3)
        c_under = make_config("active")
        c_under.assists.esc_level = level
        def ctrl_under(t, tick):
            return (1.0 if t >= 0.2 else 0.0, 0.0, 0.11, False)
        r_under = simulate(c_under, model, controls_fn=ctrl_under, init_speed=27.0, lateral=True,
                           max_time=2.0, h=1.0 / 960.0, window_start=1.3)
        d = {
            "oversteer": pick(r_over, ["max_sideslip_rad", "max_sideslip_window_rad",
                                       "max_yaw_rate_rads", "window_yaw_error_avg",
                                       "window_sideslip_avg", "final_kph", "esc_max_yaw_moment",
                                       "esc_yaw_cmd_max_nm", "esc_active_time_s",
                                       "drive_cut_max", "max_disc_temp_c", "finite"]),
            "understeer": pick(r_under, ["max_sideslip_rad", "max_yaw_rate_rads",
                                         "window_yaw_error_avg", "window_sideslip_avg",
                                         "final_kph", "esc_max_yaw_moment",
                                         "esc_yaw_cmd_max_nm", "esc_active_time_s",
                                         "drive_cut_max", "max_disc_temp_c", "finite"]),
        }
        esc_modes[mode] = d
        if verbose:
            emit(f"exp3 esc {mode}", [("over_side", d["oversteer"]["max_sideslip_rad"]),
                 ("over_yaw", d["oversteer"]["max_yaw_rate_rads"]),
                 ("over_escM", d["oversteer"]["esc_max_yaw_moment"]),
                 ("under_yawErr", d["understeer"]["window_yaw_error_avg"]),
                 ("under_escM", d["understeer"]["esc_max_yaw_moment"]),
                 ("finite", d["oversteer"]["finite"] and d["understeer"]["finite"])])
    out["esc_modes"] = esc_modes

    # --- 3d. Launch modes ---
    launch_defs = {
        "off": dict(level=0.0),
        "soft": dict(level=0.5, initial=0.7, ramp=0.8, abort_slip=0.35, abort_s=0.08, target=0.11),
        "default_production_gt": dict(level=1.0, initial=1.0, ramp=0.5, abort_slip=0.45,
                                      abort_s=0.15, target=0.11),
        "aggressive": dict(level=1.0, initial=1.0, ramp=0.2, abort_slip=0.55, abort_s=0.20,
                           target=0.11),
        "wet_tuned": dict(level=0.8, initial=0.5, ramp=0.8, abort_slip=0.28, abort_s=0.08,
                          target=0.10),
    }
    launch_modes = {}
    for mode, spec in launch_defs.items():
        c = make_config("active")
        c.assists.launch_level = spec["level"]
        if spec["level"] > 0.0:
            c.assists.launch_initial_scale = spec["initial"]
            c.assists.launch_ramp = spec["ramp"]
            c.assists.launch_abort_slip = spec["abort_slip"]
            c.assists.launch_abort_seconds = spec["abort_s"]
            c.assists.launch_target_slip = spec["target"]
        r_dry = run_launch(c, model, max_time=12.0, lateral=False)
        lm = launch_metrics(r_dry)
        c_wet = make_config("active")
        c_wet.surfaces = [1, 1, 1, 1]
        c_wet.assists.launch_level = spec["level"]
        if spec["level"] > 0.0:
            c_wet.assists.launch_initial_scale = spec["initial"]
            c_wet.assists.launch_ramp = spec["ramp"]
            c_wet.assists.launch_abort_slip = spec["abort_slip"]
            c_wet.assists.launch_abort_seconds = spec["abort_s"]
            c_wet.assists.launch_target_slip = spec["target"]
        r_wet = run_launch_100(c_wet, model, max_time=5.0, surfaces=[1, 1, 1, 1])
        if mode in ("default_production_gt", "soft", "wet_tuned"):
            c_grass = make_config("active")
            c_grass.surfaces = [3, 3, 3, 3]
            c_grass.assists.launch_level = spec["level"]
            if spec["level"] > 0.0:
                c_grass.assists.launch_initial_scale = spec["initial"]
                c_grass.assists.launch_ramp = spec["ramp"]
                c_grass.assists.launch_abort_slip = spec["abort_slip"]
                c_grass.assists.launch_abort_seconds = spec["abort_s"]
                c_grass.assists.launch_target_slip = spec["target"]
            r_grass = run_launch_100(c_grass, model, max_time=7.0, surfaces=[3, 3, 3, 3])
            grass_fields = {
                "grass_to100_s": r_grass["cross_up"].get(100, {}).get("t"),
                "grass_max_slip_moving": r_grass["max_slip_drive_moving"],
                "grass_launch_aborts": r_grass["launch_aborts"],
                "grass_launch_aborted_any": r_grass["launch_aborted_any"],
                "grass_final_kph": r_grass["final_kph"],
            }
        else:
            grass_fields = {
                "grass_to100_s": None, "grass_max_slip_moving": None,
                "grass_launch_aborts": None, "grass_launch_aborted_any": None,
                "grass_final_kph": None,
            }
        d = {
            "dry_to100_s": lm["to100_s"], "dry_time400_s": lm["time400_s"],
            "dry_trap400_kph": lm["trap400_kph"],
            "dry_max_slip_moving": lm["max_slip_drive_moving"],
            "dry_launch_runs": lm["launch_runs"], "dry_launch_aborts": lm["launch_aborts"],
            "wet_to100_s": r_wet["cross_up"].get(100, {}).get("t"),
            "wet_max_slip_moving": r_wet["max_slip_drive_moving"],
            "wet_launch_runs": r_wet["launch_runs"],
            "wet_launch_aborts": r_wet["launch_aborts"],
            "wet_launch_aborted_any": r_wet["launch_aborted_any"],
            "wet_final_kph": r_wet["final_kph"],
            **grass_fields,
            "finite": r_dry["finite"] and r_wet["finite"],
        }
        launch_modes[mode] = d
        if verbose:
            emit(f"exp3 launch {mode}", [("d0_100", d["dry_to100_s"]), ("d400m", d["dry_time400_s"]),
                 ("w0_100", d["wet_to100_s"]), ("w_aborts", d["wet_launch_aborts"]),
                 ("g_aborts", d["grass_launch_aborts"]), ("g_to100", d["grass_to100_s"] or -1.0),
                 ("d_slip", d["dry_max_slip_moving"]), ("w_slip", d["wet_max_slip_moving"]),
                 ("finite", d["finite"])])

    # Staged launch: pre-stage ramp while brake held for 0.6 s, then release.
    c_staged = make_config("active")
    c_staged.assists.launch_prestage = True
    r_staged = simulate(c_staged, model,
                        controls_fn=lambda t, tick: (1.0, 1.0 if t < 0.6 else 0.0, 0.0, False),
                        init_speed=0.0, lateral=False, max_time=12.0, h=1.0 / 960.0,
                        stop_fn=lambda t, x, y, vx, vy, speed: x >= 400.0,
                        cross_speeds_kph=[100, 200], cross_dist_m=[400.0])
    ls = launch_metrics(r_staged)
    launch_modes["staged_prestage"] = {
        "dry_to100_s": ls["to100_s"], "dry_time400_s": ls["time400_s"],
        "dry_trap400_kph": ls["trap400_kph"],
        "dry_max_slip_moving": ls["max_slip_drive_moving"],
        "dry_launch_runs": ls["launch_runs"], "dry_launch_aborts": ls["launch_aborts"],
        "finite": r_staged["finite"],
        "note": "brake held 0.6 s while pre-staging launch timer, then released",
    }
    if verbose:
        emit("exp3 launch staged_prestage", [("d0_100", ls["to100_s"]), ("d400m", ls["time400_s"]),
             ("d_trap", ls["trap400_kph"]), ("slip", ls["max_slip_drive_moving"])])
    out["launch_modes"] = launch_modes

    # --- 3e. EBD modes ---
    ebd_defs = {
        "off": dict(enabled=False, base=0.668, lo=0.668, hi=0.668, slew=0.0, pw=False),
        "default": dict(enabled=True, base=0.668, lo=0.55, hi=0.76, slew=8.0, pw=False),
        "front_bias": dict(enabled=True, base=0.72, lo=0.62, hi=0.80, slew=8.0, pw=False),
        "rear_bias": dict(enabled=True, base=0.60, lo=0.50, hi=0.68, slew=8.0, pw=False),
        "per_wheel": dict(enabled=True, base=0.668, lo=0.55, hi=0.76, slew=8.0, pw=True),
    }
    ebd_modes = {}
    for mode, spec in ebd_defs.items():
        def ebd_cfg(surfaces, lateral=False, spec=spec):
            c = make_config("active")
            c.surfaces = list(surfaces)
            e = c.brake.ebd
            e.enabled = spec["enabled"]
            e.base_front_share = spec["base"]
            e.min_front_share = spec["lo"]
            e.max_front_share = spec["hi"]
            e.slew_rate = spec["slew"]
            e.per_wheel = spec["pw"]
            return c
        sec = {}
        for sc_name, surfaces, lat in (("dry", [0, 0, 0, 0], False),
                                       ("wet", [1, 1, 1, 1], False),
                                       ("split_wet", [0, 1, 0, 1], True)):
            c = ebd_cfg(surfaces, lat)
            r = run_brake_stop(c, model, 100.0, 0.0, presaturate=True, max_time=7.0, lateral=lat)
            d = pick(r, ["distance_m", "time_s", "avg_g", "max_slip_brake_moving",
                         "abs_cycles_max", "abs_cycles", "abs_duty_avg", "locked_time_s",
                         "final_ebd_share", "ebd_share_min", "ebd_share_max",
                         "max_yaw_rate_rads", "max_lateral_offset_m", "max_sideslip_rad",
                         "max_disc_temp_c", "finite"])
            sec[sc_name] = d
            if verbose:
                emit(f"exp3 ebd {mode} {sc_name}", [("dist", d["distance_m"]),
                     ("cycles", d["abs_cycles_max"]), ("duty", d["abs_duty_avg"]),
                     ("share", d["final_ebd_share"]), ("range", [d["ebd_share_min"], d["ebd_share_max"]]),
                     ("yaw", d["max_yaw_rate_rads"]), ("lat", d["max_lateral_offset_m"]),
                     ("finite", d["finite"])])
        ebd_modes[mode] = sec
    out["ebd_modes"] = ebd_modes

    # --- 3f. compact comparison table rows ---
    rows = []
    for mode, sec in abs_modes.items():
        rows.append({
            "group": "ABS", "mode": mode,
            "dry_100_0_m": sec["dry"]["distance_m"], "wet_100_0_m": sec["wet"]["distance_m"],
            "dry_0_100_s": None, "wet_0_100_s": None,
            "corner_exit_slip": None, "corner_exit_yaw_err": None,
            "abs_cycles_dry": sec["dry"]["abs_cycles_max"],
            "note": "ABS affects braking only (launch/TC unaffected)",
        })
    for mode, d in tc_modes.items():
        rows.append({
            "group": "TC", "mode": mode,
            "dry_100_0_m": None, "wet_100_0_m": None,
            "dry_0_100_s": d["dry_to100_s"], "wet_0_100_s": d["wet_to100_s"],
            "corner_exit_slip": None, "corner_exit_yaw_err": None,
            "dry_400m_s": d["dry_time400_s"],
            "dry_tc_cut": d["dry_tc_cut_max"], "wet_tc_cut": d["wet_tc_cut_max"],
            "note": "launch control off to isolate TC; wet target map applies to surfaces",
        })
    for mode, d in esc_modes.items():
        rows.append({
            "group": "ESC", "mode": mode,
            "dry_100_0_m": None, "wet_100_0_m": None,
            "dry_0_100_s": None, "wet_0_100_s": None,
            "corner_exit_slip": d["oversteer"]["max_sideslip_rad"],
            "corner_exit_yaw_err": d["oversteer"]["window_yaw_error_avg"],
            "esc_moment_max": d["oversteer"]["esc_max_yaw_moment"],
            "note": "oversteer case (rear grip scale 0.76, 22 m/s); understeer also measured",
        })
    for mode, d in launch_modes.items():
        rows.append({
            "group": "Launch", "mode": mode,
            "dry_100_0_m": None, "wet_100_0_m": None,
            "dry_0_100_s": d["dry_to100_s"], "wet_0_100_s": d.get("wet_to100_s"),
            "corner_exit_slip": None, "corner_exit_yaw_err": None,
            "dry_400m_s": d["dry_time400_s"],
            "wet_launch_aborts": d.get("wet_launch_aborts"),
            "grass_launch_aborts": d.get("grass_launch_aborts"),
            "note": "wet launch abort threshold applies on wet surface",
        })
    for mode, sec in ebd_modes.items():
        rows.append({
            "group": "EBD", "mode": mode,
            "dry_100_0_m": sec["dry"]["distance_m"], "wet_100_0_m": sec["wet"]["distance_m"],
            "dry_0_100_s": None, "wet_0_100_s": None,
            "corner_exit_slip": None, "corner_exit_yaw_err": None,
            "split_wet_100_0_m": sec["split_wet"]["distance_m"],
            "split_wet_yaw_rate": sec["split_wet"]["max_yaw_rate_rads"],
            "abs_cycles_dry": sec["dry"]["abs_cycles_max"],
            "note": "split-mu = left dry / right wet, ABS on, lateral 4-wheel model",
        })
    out["comparison_rows"] = rows
    out["runtime_s"] = time.perf_counter() - t_start
    return out


# ============================================================================
# 10. Experiment 4 — surface/weather, mixed-surface blending, sensor/actuator
# ============================================================================
SURFACE_NAMES = ["dry", "wet", "kerb", "grass", "gravel"]


def exp4(verbose=True):
    t_start = time.perf_counter()
    out = {}
    model = "dof"
    tp = TireParams("race_gt3")

    # --- 4a. surface parameter table (TurnTire and TourBrakeSurface) ---
    surf_table = []
    for i, name in enumerate(SURFACE_NAMES):
        mu_tire_dry = tire_surface_mu(i, 0.0, tp)
        mu_tire_wet = tire_surface_mu(i, 1.0, tp)
        bmu0, broll0, hydro0 = brake_surface_eval(i, 0.0, 100.0 / 3.6)
        bmu1, broll1, hydro1 = brake_surface_eval(i, 1.0, 100.0 / 3.6)
        bmu_hi, _, hydro_hi = brake_surface_eval(i, 1.0, 300.0 / 3.6)
        surf_table.append({
            "surface": name,
            "tire_mu_dry": mu_tire_dry, "tire_mu_wet": mu_tire_wet,
            "tire_rolling": tire_surface_rolling(i, 0.0, tp),
            "tire_relax_scale": tp.surface_relax[i],
            "brake_mu_scale_dry": bmu0, "brake_mu_scale_wet": bmu1,
            "brake_mu_scale_wet_300kph": bmu_hi,
            "brake_rolling_dry": broll0, "brake_rolling_wet": broll1,
            "hydroplaning_100kph_wet": hydro1, "hydroplaning_300kph_wet": hydro_hi,
            "equivalent_dry_mu_scale": bmu0,
        })
    if verbose:
        for r in surf_table:
            emit(f"exp4 surface {r['surface']}", [("tire_mu", r["tire_mu_dry"]),
                 ("brake_mu_scale", r["brake_mu_scale_dry"]), ("rolling", r["brake_rolling_dry"]),
                 ("wet_mu_scale", r["brake_mu_scale_wet"])])
    out["surface_table"] = surf_table

    # --- 4b. surface stops 100-0 ---
    surface_stops = {}
    stop_specs = [("dry", [0, 0, 0, 0], 0.0), ("wet", [1, 1, 1, 1], 0.0),
                  ("kerb", [2, 2, 2, 2], 0.0), ("grass", [3, 3, 3, 3], 0.0),
                  ("gravel", [4, 4, 4, 4], 0.0), ("dry_wetness0p5", [0, 0, 0, 0], 0.5)]
    for name, surfaces, wet in stop_specs:
        c = make_config("active")
        c.surfaces = surfaces
        c.wetness = wet
        r = run_brake_stop(c, model, 100.0, 0.0, presaturate=True, max_time=8.0)
        d = pick(r, ["distance_m", "time_s", "avg_g", "max_slip_brake_moving",
                     "mean_brake_slip_moving", "abs_cycles_max", "abs_duty_avg",
                     "abs_scale_min", "locked_time_s", "max_disc_temp_c", "finite"])
        surface_stops[name] = d
        if verbose:
            emit(f"exp4 stop {name}", [("dist", d["distance_m"]), ("t", d["time_s"]),
                 ("avg_g", d["avg_g"]), ("slip", d["max_slip_brake_moving"]),
                 ("cycles", d["abs_cycles_max"]), ("duty", d["abs_duty_avg"]),
                 ("finite", d["finite"])])
    out["surface_stops"] = surface_stops

    # --- 4c. mixed-surface blending vs single-surface (50/50 per wheel) ---
    def mixed_cfg(surf_a, surf_b, frac_a, mode):
        c = make_config("active")
        c.wetness = 0.0
        if mode in ("dominant_a", "dominant_b"):
            surf = surf_a if mode == "dominant_a" else surf_b
            c.surfaces = [surf] * 4
            return c
        # blended: linear area share of mu/rolling/relaxation scales
        ma, ra, xa = brake_surface_eval(surf_a, 0.0, 100.0 / 3.6)
        mb, rb, xb = brake_surface_eval(surf_b, 0.0, 100.0 / 3.6)
        frac_b = 1.0 - frac_a
        mu_eff = frac_a * ma + frac_b * mb
        rolling = frac_a * ra + frac_b * rb
        relax = frac_a * tp.surface_relax[surf_a] + frac_b * tp.surface_relax[surf_b]
        c.surfaces = [surf_a] * 4
        c.surface_override = [{
            "mu_scale": mu_eff, "rolling": rolling, "relax_scale": relax,
            "controller_mu_scale": mu_eff,
        } for _ in range(4)]
        return c

    mixed = {}
    for pair_name, sa, sb, frac_a in (("dry_kerb_50_50", 0, 2, 0.5), ("dry_grass_50_50", 0, 3, 0.5)):
        sec = {}
        for mode in ("blended", "dominant_a", "dominant_b"):
            c = mixed_cfg(sa, sb, frac_a, mode)
            r = run_brake_stop(c, model, 100.0, 0.0, presaturate=True, max_time=8.0)
            d = pick(r, ["distance_m", "time_s", "avg_g", "max_slip_brake_moving",
                         "abs_cycles_max", "abs_duty_avg", "finite"])
            d["single_surface"] = (SURFACE_NAMES[sa] if mode == "dominant_a" else SURFACE_NAMES[sb]) \
                if mode != "blended" else "blend"
            sec[mode] = d
            if verbose:
                emit(f"exp4 mixed {pair_name} {mode}", [("dist", d["distance_m"]),
                     ("t", d["time_s"]), ("cycles", d["abs_cycles_max"]), ("finite", d["finite"])])
        mixed[pair_name] = sec
    out["mixed_surface"] = mixed

    # --- 4d. split-mu braking ---
    split = {}
    split_specs = [
        ("dry_wet_abs_on", [0, 1, 0, 1], "default", True, True),
        ("dry_wet_abs_off", [0, 1, 0, 1], "off", True, True),
        ("dry_wet_ebd_off", [0, 1, 0, 1], "default", False, True),
        ("dry_kerb_abs_on", [0, 2, 0, 2], "default", True, True),
        ("dry_kerb_abs_off", [0, 2, 0, 2], "off", True, True),
        ("dry_grass_abs_on", [0, 3, 0, 3], "default", True, True),
    ]
    for name, surfaces, abs_mode, ebd_on, lat in split_specs:
        c = make_config("active")
        c.surfaces = surfaces
        c.brake.abs = make_abs_config(abs_mode) if abs_mode != "default" else AbsConfig()
        c.brake.ebd.enabled = ebd_on
        r = run_brake_stop(c, model, 100.0, 0.0, presaturate=True, max_time=9.0,
                           lateral=lat)
        d = pick(r, ["distance_m", "time_s", "avg_g", "max_slip_brake_moving",
                     "max_wheel_slip_each", "abs_cycles", "abs_cycles_max", "abs_duty_avg",
                     "locked_time_s", "max_yaw_rate_rads", "max_sideslip_rad",
                     "max_lateral_offset_m", "max_heading_rad", "final_ebd_share",
                     "ebd_share_min", "ebd_share_max", "max_disc_temp_c", "finite"])
        split[name] = d
        if verbose:
            emit(f"exp4 split {name}", [("dist", d["distance_m"]), ("t", d["time_s"]),
                 ("yaw", d["max_yaw_rate_rads"]), ("side", d["max_sideslip_rad"]),
                 ("lat", d["max_lateral_offset_m"]), ("cycles", d["abs_cycles"]),
                 ("locked", d["locked_time_s"]), ("finite", d["finite"])])
    out["split_mu_braking"] = split

    # --- 4e. ABS/TC speed and surface gain schedules ---
    def schedule_cfg(kind):
        c = make_config("active")
        if kind == "baseline":
            return c
        if kind == "surface_scheduled":
            c.brake.abs.surface_map = {0: 0.10, 1: 0.09, 2: 0.085, 3: 0.11, 4: 0.10}
            c.brake.abs.high_speed_reduction = 0.012
            c.assists.tc_level = 0.50
            c.assists.tc_slew_up = 16.0
            c.assists.tc_slew_down = 6.0
            c.assists.tc_max_cut = 0.75
            c.tc_surface_map = {0: 0.11, 1: 0.085, 2: 0.075, 3: 0.12, 4: 0.11}
            return c
        if kind == "no_speed_schedule":
            c.brake.abs.high_speed_reduction = 0.0
            return c
        return c

    schedules = {}
    for kind in ("baseline", "surface_scheduled", "no_speed_schedule"):
        sec = {}
        # 100-0 surface stops
        for surf_name, surfaces in (("dry", [0, 0, 0, 0]), ("wet", [1, 1, 1, 1]),
                                    ("kerb", [2, 2, 2, 2]), ("grass", [3, 3, 3, 3])):
            if kind == "no_speed_schedule" and "baseline" in schedules:
                sec[f"100_0_{surf_name}"] = dict(schedules["baseline"][f"100_0_{surf_name}"])
                continue
            c = schedule_cfg(kind)
            c.surfaces = surfaces
            r = run_brake_stop(c, model, 100.0, 0.0, presaturate=True, max_time=8.0)
            sec[f"100_0_{surf_name}"] = pick(
                r, ["distance_m", "time_s", "avg_g", "max_slip_brake_moving",
                    "abs_cycles_max", "abs_duty_avg", "locked_time_s", "finite"])
        # high-speed 300-100 dry and wet
        for surf_name, surfaces in (("dry", [0, 0, 0, 0]), ("wet", [1, 1, 1, 1])):
            c = schedule_cfg(kind)
            c.surfaces = surfaces
            r = run_brake_stop(c, model, 300.0, 100.0, presaturate=True,
                               max_time=5.0, stop_at_target=True)
            sec[f"300_100_{surf_name}"] = pick(
                r, ["distance_m", "time_s", "avg_g", "max_slip_brake_moving",
                    "abs_cycles_max", "abs_duty_avg", "locked_time_s", "finite"])
        # 0-100 launches dry and wet
        for surf_name, surfaces in (("dry", [0, 0, 0, 0]), ("wet", [1, 1, 1, 1])):
            c = schedule_cfg(kind)
            c.surfaces = surfaces
            r = run_launch_100(c, model, max_time=5.0, surfaces=surfaces)
            sec[f"0_100_{surf_name}"] = {
                "to100_s": r["cross_up"].get(100, {}).get("t"),
                "max_slip_moving": r["max_slip_drive_moving"],
                "mean_slip": r["mean_abs_slip_moving"],
                "tc_cut_max": r["tc_cut_max"],
                "tc_events": r["tc_events"],
                "finite": r["finite"],
            }
        schedules[kind] = sec
        if verbose:
            emit(f"exp4 schedule {kind}", [
                ("dry100", sec["100_0_dry"]["distance_m"]),
                ("wet100", sec["100_0_wet"]["distance_m"]),
                ("kerb100", sec["100_0_kerb"]["distance_m"]),
                ("grass100", sec["100_0_grass"]["distance_m"]),
                ("dry300_100", sec["300_100_dry"]["distance_m"]),
                ("wet300_100", sec["300_100_wet"]["distance_m"]),
                ("dry0_100", sec["0_100_dry"]["to100_s"]),
                ("wet0_100", sec["0_100_wet"]["to100_s"])])
    out["abs_tc_schedules"] = schedules

    # --- 4f. sensor quantisation/noise/latency and actuator rate ---
    sensor_cases = [
        ("baseline", None, None),
        ("can_100hz", None, 100.0),
        ("pump_50hz", None, 50.0),
        ("latency_1tick_1p04ms", {"latency_ticks": 1}, None),
        ("latency_2tick_2p08ms", {"latency_ticks": 2}, None),
        ("latency_5tick_5p21ms", {"latency_ticks": 5}, None),
        ("quant_slip_0p005", {"quant_slip": 0.005}, None),
        ("noise_slip_0p005", {"noise_std": 0.005}, None),
        ("pressure_lag_20ms", {"pressure_tau": 0.02}, None),
        ("combined_100hz_lat1_quant_noise_lag", {
            "latency_ticks": 1, "quant_slip": 0.005, "noise_std": 0.005,
            "pressure_tau": 0.02}, 100.0),
    ]
    sensor_brake = {}
    for name, sensor, rate in sensor_cases:
        c = make_config("active")
        c.sensor = sensor
        c.controller_rate_hz = rate
        r = run_brake_stop(c, model, 100.0, 0.0, presaturate=True, max_time=8.0)
        d = pick(r, ["distance_m", "time_s", "avg_g", "max_slip_brake_moving",
                     "mean_brake_slip_moving", "abs_cycles", "abs_cycles_max",
                     "abs_duty_avg", "abs_scale_min", "locked_time_s", "finite"])
        sensor_brake[name] = d
        if verbose:
            emit(f"exp4 sensor_brake {name}", [("dist", d["distance_m"]), ("t", d["time_s"]),
                 ("slip", d["max_slip_brake_moving"]), ("cycles", d["abs_cycles_max"]),
                 ("duty", d["abs_duty_avg"]), ("locked", d["locked_time_s"]),
                 ("finite", d["finite"])])
    out["sensor_brake_100_0"] = sensor_brake

    sensor_launch_cases = [
        ("baseline", None, None),
        ("can_100hz", None, 100.0),
        ("pump_50hz", None, 50.0),
        ("latency_1tick", {"latency_ticks": 1}, None),
        ("quant_noise", {"quant_slip": 0.005, "noise_std": 0.005}, None),
        ("combined_100hz_lat1_quant_noise_lag", {
            "latency_ticks": 1, "quant_slip": 0.005, "noise_std": 0.005,
            "pressure_tau": 0.02}, 100.0),
    ]
    sensor_launch = {}
    for name, sensor, rate in sensor_launch_cases:
        c = make_config("active")
        c.sensor = sensor
        c.controller_rate_hz = rate
        r = run_launch_100(c, model, max_time=5.0)
        d = {
            "to100_s": r["cross_up"].get(100, {}).get("t"),
            "max_slip_moving": r["max_slip_drive_moving"],
            "mean_slip": r["mean_abs_slip_moving"],
            "drive_cut_max": r["drive_cut_max"],
            "drive_cut_mean_active": r["drive_cut_mean_active"],
            "tc_cut_max": r["tc_cut_max"],
            "tc_events": r["tc_events"],
            "final_kph": r["final_kph"],
            "finite": r["finite"],
        }
        sensor_launch[name] = d
        if verbose:
            emit(f"exp4 sensor_launch {name}", [("to100", d["to100_s"]),
                 ("slip", d["max_slip_moving"]), ("dcut", d["drive_cut_max"]),
                 ("tc", d["tc_cut_max"]), ("events", d["tc_events"]), ("finite", d["finite"])])
    out["sensor_launch_100"] = sensor_launch
    # TC-active wet launch (launch control off) to isolate TC sensor/rate effects
    sensor_tc = {}
    tc_sensor_cases = [
        ("baseline", None, None),
        ("latency_1tick_quant_noise", {"latency_ticks": 1, "quant_slip": 0.005,
                                       "noise_std": 0.005}, None),
        ("pump_50hz", None, 50.0),
        ("combined_100hz_lat1_quant_noise_lag", {
            "latency_ticks": 1, "quant_slip": 0.005, "noise_std": 0.005,
            "pressure_tau": 0.02}, 100.0),
    ]
    for name, sensor, rate in tc_sensor_cases:
        c = make_config("active")
        c.surfaces = [1, 1, 1, 1]
        c.assists.launch_level = 0.0
        c.sensor = sensor
        c.controller_rate_hz = rate
        r = run_launch_100(c, model, max_time=4.0, surfaces=[1, 1, 1, 1])
        d = {
            "to100_s": r["cross_up"].get(100, {}).get("t"),
            "final_kph": r["final_kph"],
            "max_slip_moving": r["max_slip_drive_moving"],
            "mean_slip": r["mean_abs_slip_moving"],
            "tc_cut_max": r["tc_cut_max"],
            "tc_events": r["tc_events"],
            "drive_cut_mean_active": r["drive_cut_mean_active"],
            "finite": r["finite"],
        }
        sensor_tc[name] = d
        if verbose:
            emit(f"exp4 sensor_tc_wet {name}", [("to100", d["to100_s"] or -1.0),
                 ("slip", d["max_slip_moving"]), ("tc", d["tc_cut_max"]),
                 ("events", d["tc_events"]), ("finite", d["finite"])])
    out["sensor_tc_wet_launch"] = sensor_tc
    out["runtime_s"] = time.perf_counter() - t_start
    return out


# ============================================================================
# 11. Experiment 5 — determinism, frame grouping and rate stability
# ============================================================================
def make_outer_groups(kind, total_ticks=1920, h=1.0 / 960.0):
    """Return a list of inner-tick counts per outer frame for one 2 s replay."""
    if kind == "irregular":
        pattern = [1, 7, 23, 4, 31, 2, 11, 50, 3, 19]
        groups = []
        n = 0
        while n < total_ticks:
            g = pattern[len(groups) % len(pattern)]
            g = min(g, total_ticks - n)
            groups.append(g)
            n += g
        return groups
    if isinstance(kind, str) and kind.endswith("hz_acc"):
        fps = float(kind[:-6])
        dt_frame = 1.0 / fps
        acc = 0.0
        groups = []
        total_time = total_ticks * h
        n_frames = int(round(total_time * fps))
        for _ in range(n_frames):
            acc += dt_frame
            n = int(acc / h + 1e-9)
            if n > 0:
                acc -= n * h
                groups.append(n)
        # Fill any residual/reduce to exact total_ticks for a common comparison
        s = sum(groups)
        if s < total_ticks:
            groups.append(total_ticks - s)
        elif s > total_ticks:
            rem = s - total_ticks
            while rem > 0 and groups:
                if groups[-1] <= rem:
                    rem -= groups.pop()
                else:
                    groups[-1] -= rem
                    rem = 0
        return groups
    fps = float(kind)
    tpf = int(round(960.0 / fps))
    return [tpf] * (total_ticks // tpf)


def run_determinism_replay(model, groups, frame_sampled=False, total_ticks=1920,
                           h=1.0 / 960.0, repeat_tag=None):
    """Replay a 2 s launch + brake maneuver with tick-indexed or frame-sampled inputs."""
    total_ticks = sum(groups)
    # map tick -> frame start tick
    frame_start = [0] * (total_ticks + 1)
    t0 = 0
    for g in groups:
        for k in range(t0, min(total_ticks, t0 + g)):
            frame_start[k] = t0
        t0 += g
    switch_tick = 1153  # 1.201 s: intentionally not aligned with 30/60/120/240 Hz frames
    def controls(t, tick):
        te = (frame_start[tick] * h) if frame_sampled else t
        if te >= switch_tick * h:
            return (0.0, 1.0, 0.02, False)
        return (1.0, 0.0, 0.0, False)
    c = make_config("active")
    res = simulate(c, model, controls_fn=controls, init_speed=0.0, lateral=True,
                   max_time=total_ticks * h + 1.0, h=h, max_ticks=total_ticks,
                   digest=True)
    return {
        "model": model, "frames": len(groups), "ticks": res["steps"],
        "frame_sampled": frame_sampled,
        "digest": res["digest"],
        "final_state": res["final_state"],
        "final_vx": res["final_vx"],
        "final_speed_mps": res["final_speed_mps"],
        "distance_m": res["distance_m"],
        "max_slip_brake_moving": res["max_slip_brake_moving"],
        "max_slip_drive_moving": res["max_slip_drive_moving"],
        "abs_cycles": res["abs_cycles"], "tc_events": res["tc_events"],
        "finite": res["finite"],
        "groups": groups,
    }


def exp5(verbose=True):
    t_start = time.perf_counter()
    out = {}

    # --- 5a. inner-rate sensitivity 240/480/960/1920 Hz ---
    rate_sweep = {}
    for model in ("qs", "dof"):
        rate_sweep[model] = {}
        # brake 100-0 ABS on
        rows = {}
        for hz in (240, 480, 960, 1920):
            c = make_config("active")
            r = run_brake_stop(c, model, 100.0, 0.0, presaturate=True, max_time=7.0, h=1.0 / hz)
            rows[str(hz)] = {
                "distance_m": r["distance_m"], "time_s": r["time_s"],
                "max_slip_moving": r["max_slip_brake_moving"],
                "abs_cycles_max": r["abs_cycles_max"], "abs_duty_avg": r["abs_duty_avg"],
                "finite": r["finite"],
            }
        base = rows["1920"]["distance_m"]
        for hz in (240, 480, 960, 1920):
            rows[str(hz)]["dist_err_vs_1920_pct"] = rel_pct(rows[str(hz)]["distance_m"], base)
        rate_sweep[model]["brake_100_0"] = rows
        if verbose:
            for hz in (240, 480, 960, 1920):
                rr = rows[str(hz)]
                emit(f"exp5 rate {model} brake100 {hz}Hz", [("dist", rr["distance_m"]),
                     ("err_pct", rr["dist_err_vs_1920_pct"]), ("slip", rr["max_slip_moving"]),
                     ("cycles", rr["abs_cycles_max"]), ("finite", rr["finite"])])
        # ABS off lockup
        rows = {}
        for hz in (240, 480, 960, 1920):
            c = make_config("active")
            c.brake.abs.enabled = False
            r = run_brake_stop(c, model, 100.0, 0.0, presaturate=True, max_time=8.0, h=1.0 / hz)
            rows[str(hz)] = {
                "distance_m": r["distance_m"], "time_s": r["time_s"],
                "max_slip_moving": r["max_slip_brake_moving"],
                "locked_time_s": r["locked_time_s"], "min_omega_ratio": r["min_omega_ratio"],
                "abs_cycles_max": r["abs_cycles_max"], "finite": r["finite"],
            }
        base = rows["1920"]["distance_m"]
        for hz in (240, 480, 960, 1920):
            rows[str(hz)]["dist_err_vs_1920_pct"] = rel_pct(rows[str(hz)]["distance_m"], base)
        rate_sweep[model]["abs_off_lockup_100_0"] = rows
        if verbose:
            for hz in (240, 480, 960, 1920):
                rr = rows[str(hz)]
                emit(f"exp5 rate {model} lockup {hz}Hz", [("dist", rr["distance_m"]),
                     ("err_pct", rr["dist_err_vs_1920_pct"]), ("locked", rr["locked_time_s"]),
                     ("finite", rr["finite"])])
        # 0-100 launch
        rows = {}
        for hz in (240, 480, 960, 1920):
            c = make_config("active")
            # run_launch_100 uses fixed h=1/960; run directly for rate h
            r = simulate(c, model, controls_fn=lambda t, tick: (1.0, 0.0, 0.0, False),
                         init_speed=0.0, lateral=False, max_time=6.0, h=1.0 / hz,
                         stop_fn=lambda t, x, y, vx, vy, speed: speed >= 100.0 / 3.6 + 0.02,
                         cross_speeds_kph=[100])
            rows[str(hz)] = {
                "to100_s": r["cross_up"].get(100, {}).get("t"),
                "max_slip_moving": r["max_slip_drive_moving"],
                "drive_cut_max": r["drive_cut_max"],
                "tc_events": r["tc_events"], "finite": r["finite"],
            }
        base = rows["1920"]["to100_s"] or 1e9
        for hz in (240, 480, 960, 1920):
            rows[str(hz)]["time_err_vs_1920_pct"] = rel_pct(rows[str(hz)]["to100_s"], base)
        rate_sweep[model]["launch_0_100"] = rows
        if verbose:
            for hz in (240, 480, 960, 1920):
                rr = rows[str(hz)]
                emit(f"exp5 rate {model} launch100 {hz}Hz", [("to100", rr["to100_s"]),
                     ("err_pct", rr["time_err_vs_1920_pct"]), ("slip", rr["max_slip_moving"]),
                     ("finite", rr["finite"])])
        # corner exit
        rows = {}
        for hz in (240, 480, 960, 1920):
            c = make_config("active")
            def ctrl(t, tick):
                return (1.0 if t >= 0.2 else 0.0, 0.0, 0.05, False)
            r = simulate(c, model, controls_fn=ctrl, init_speed=14.0, lateral=True,
                         max_time=1.8, h=1.0 / hz, window_start=1.1)
            rows[str(hz)] = {
                "final_kph": r["final_kph"], "max_sideslip_rad": r["max_sideslip_rad"],
                "max_yaw_rate_rads": r["max_yaw_rate_rads"],
                "window_lat_g_avg": r["window_lat_g_avg"],
                "max_slip_drive_moving": r["max_slip_drive_moving"],
                "finite": r["finite"],
            }
        base = rows["1920"]["final_kph"]
        for hz in (240, 480, 960, 1920):
            rows[str(hz)]["speed_err_vs_1920_pct"] = rel_pct(rows[str(hz)]["final_kph"], base)
        rate_sweep[model]["corner_exit"] = rows
        if verbose:
            for hz in (240, 480, 960, 1920):
                rr = rows[str(hz)]
                emit(f"exp5 rate {model} corner {hz}Hz", [("v", rr["final_kph"]),
                     ("err_pct", rr["speed_err_vs_1920_pct"]), ("latg", rr["window_lat_g_avg"]),
                     ("finite", rr["finite"])])
    out["inner_rate_sweep"] = rate_sweep

    # --- 5b. frame-rate determinism with tick-indexed inputs ---
    det = {"tick_indexed": {}, "frame_sampled": {}}
    base_digest = None
    base_state = None
    for kind in ("30", "60", "120", "240", "irregular", "57hz_acc", "75hz_acc", "144hz_acc"):
        groups = make_outer_groups(kind)
        r = run_determinism_replay("dof", groups, frame_sampled=False)
        det["tick_indexed"][kind] = r
        if base_digest is None:
            base_digest = r["digest"]
            base_state = r["final_state"]
        max_diff = max(abs(a - b) for a, b in zip(r["final_state"], base_state))
        r["max_final_state_diff_vs_30hz"] = max_diff
        r["digest_match"] = (r["digest"] == base_digest)
        if verbose:
            emit(f"exp5 determinism tick {kind}", [("ticks", r["ticks"]), ("frames", r["frames"]),
                 ("digest", r["digest"]), ("match", r["digest_match"]),
                 ("max_state_diff", max_diff), ("finite", r["finite"])])
    # repeat run and one-tick-short replay
    groups = make_outer_groups("120")
    rep = run_determinism_replay("dof", groups, frame_sampled=False)
    rep["matches_base"] = rep["digest"] == base_digest
    det["repeat_120hz"] = rep
    short_groups = list(groups)
    if sum(short_groups) > 1:
        short_groups[-1] -= 1
    short = run_determinism_replay("dof", short_groups, frame_sampled=False)
    short["digest_differs"] = short["digest"] != base_digest
    det["minus_one_tick"] = short
    if verbose:
        emit("exp5 determinism repeat", [("digest", rep["digest"]), ("match", rep["matches_base"]),
             ("minus_one_digest", short["digest"]), ("differs", short["digest_differs"])])
    # frame-sampled inputs (controls sampled at outer frame start) should differ
    prev_digest = None
    for kind in ("30", "60", "120", "240"):
        groups = make_outer_groups(kind)
        r = run_determinism_replay("dof", groups, frame_sampled=True)
        det["frame_sampled"][kind] = r
        if prev_digest is None:
            prev_digest = r["digest"]
        r["matches_tick_indexed"] = (r["digest"] == base_digest)
        if verbose:
            emit(f"exp5 determinism frame_sampled {kind}", [("digest", r["digest"]),
                 ("matches_tick_indexed", r["matches_tick_indexed"]),
                 ("final_vx", r["final_vx"]), ("distance", r["distance_m"])])
    out["frame_determinism"] = det

    # --- 5c. controller rate stability (controllers updated at 30..960 Hz) ---
    ctrl_rates = {}
    for hz in (30, 60, 120, 240, 960):
        rate = float(hz)
        sec = {}
        # launch
        c = make_config("active")
        c.controller_rate_hz = rate
        r = simulate(c, "dof", controls_fn=lambda t, tick: (1.0, 0.0, 0.0, False),
                     init_speed=0.0, lateral=False, max_time=3.0, h=1.0 / 960.0,
                     window_start=2.0)
        sec["launch"] = {
            "final_kph": r["final_kph"], "max_slip_drive_moving": r["max_slip_drive_moving"],
            "drive_cut_max": r["drive_cut_max"], "tc_cut_max": r["tc_cut_max"],
            "window_tc_p2p": r["window_tc_p2p"], "tc_events": r["tc_events"],
            "finite": r["finite"],
        }
        # brake 100-0
        c = make_config("active")
        c.controller_rate_hz = rate
        r = run_brake_stop(c, "dof", 100.0, 0.0, presaturate=True, max_time=8.0, window_start=0.5)
        sec["brake_100_0"] = {
            "distance_m": r["distance_m"], "time_s": r["time_s"],
            "max_slip_brake_moving": r["max_slip_brake_moving"],
            "abs_cycles_max": r["abs_cycles_max"], "abs_duty_avg": r["abs_duty_avg"],
            "abs_scale_min": r["abs_scale_min"],
            "window_abs_scale_p2p": r["window_abs_scale_p2p"],
            "locked_time_s": r["locked_time_s"], "finite": r["finite"],
        }
        # split-mu launch
        c = make_config("active")
        c.controller_rate_hz = rate
        c.surfaces = [0, 1, 0, 1]
        r = simulate(c, "dof", controls_fn=lambda t, tick: (1.0, 0.0, 0.0, False),
                     init_speed=0.0, lateral=True, max_time=2.5, h=1.0 / 960.0,
                     window_start=1.5)
        sec["split_launch"] = {
            "final_kph": r["final_kph"], "max_yaw_rate_rads": r["max_yaw_rate_rads"],
            "max_sideslip_rad": r["max_sideslip_rad"],
            "max_slip_drive_moving": r["max_slip_drive_moving"],
            "drive_cut_max": r["drive_cut_max"], "window_tc_p2p": r["window_tc_p2p"],
            "max_lateral_offset_m": r["max_lateral_offset_m"], "finite": r["finite"],
        }
        # corner exit
        c = make_config("active")
        c.controller_rate_hz = rate
        def ctrl(t, tick):
            return (1.0 if t >= 0.3 else 0.0, 0.0, 0.05, False)
        r = simulate(c, "dof", controls_fn=ctrl, init_speed=16.0, lateral=True,
                     max_time=2.2, h=1.0 / 960.0, window_start=1.2)
        sec["corner_exit"] = {
            "final_kph": r["final_kph"], "max_sideslip_rad": r["max_sideslip_rad"],
            "max_yaw_rate_rads": r["max_yaw_rate_rads"],
            "window_lat_g_avg": r["window_lat_g_avg"],
            "window_abs_slip_avg": r["window_abs_slip_avg"],
            "window_tc_p2p": r["window_tc_p2p"], "finite": r["finite"],
        }
        ctrl_rates[str(hz)] = sec
        # TC-active wet launch to check TC cut rate stability / chatter
        c = make_config("active")
        c.controller_rate_hz = rate
        c.surfaces = [1, 1, 1, 1]
        c.assists.launch_level = 0.0
        r = simulate(c, "dof", controls_fn=lambda t, tick: (1.0, 0.0, 0.0, False),
                     init_speed=0.0, lateral=False, max_time=2.5, h=1.0 / 960.0,
                     window_start=1.5)
        sec["tc_wet_launch"] = {
            "final_kph": r["final_kph"],
            "max_slip_drive_moving": r["max_slip_drive_moving"],
            "tc_cut_max": r["tc_cut_max"], "tc_events": r["tc_events"],
            "window_tc_p2p": r["window_tc_p2p"],
            "window_tc_min": r["window_tc_min"], "window_tc_max": r["window_tc_max"],
            "finite": r["finite"],
        }
        if verbose:
            emit(f"exp5 ctrl_rate {hz}Hz", [
                ("launch_final_kph", sec["launch"]["final_kph"]),
                ("launch_slip", sec["launch"]["max_slip_drive_moving"]),
                ("launch_tc_p2p", sec["launch"]["window_tc_p2p"]),
                ("brake_dist", sec["brake_100_0"]["distance_m"]),
                ("brake_cycles", sec["brake_100_0"]["abs_cycles_max"]),
                ("brake_slip", sec["brake_100_0"]["max_slip_brake_moving"]),
                ("brake_scale_p2p", sec["brake_100_0"]["window_abs_scale_p2p"]),
                ("tc_wet_final_kph", sec["tc_wet_launch"]["final_kph"]),
                ("tc_wet_p2p", sec["tc_wet_launch"]["window_tc_p2p"]),
                ("tc_wet_max", sec["tc_wet_launch"]["tc_cut_max"]),
                ("split_yaw", sec["split_launch"]["max_yaw_rate_rads"]),
                ("corner_side", sec["corner_exit"]["max_sideslip_rad"]),
                ("finite", all(sec[k]["finite"] for k in sec))])
    out["controller_rate_stability"] = ctrl_rates
    out["runtime_s"] = time.perf_counter() - t_start
    return out


def parameters_snapshot():
    tp_base = TireParams("fparams")
    tp_race = TireParams("race_gt3")
    snap = {
        "sources": PARAM_SOURCES,
        "vehicle": {
            "mass_kg": MASS, "gravity_mps2": G, "wheel_radius_m": R_WHEEL,
            "wheel_inertia_kg_m2": I_WHEEL,
            "wheelbase_m": WHEELBASE, "cg_from_front_axle_m": FRONT_ARM,
            "cg_from_rear_axle_m": REAR_ARM, "track_m": TRACK, "half_track_m": HALF_TRACK,
            "static_front_corner_n": STATIC_FRONT_CORNER,
            "static_rear_corner_n": STATIC_REAR_CORNER,
            "cg_height_m_assumed": CG_HEIGHT,
            "cg_height_note": "Step 1 used 0.52 m, Step 2 0.50 m, TourBrakeGrip default 0.45 m; 0.50 m used throughout",
            "roll_share_front": ROLL_SHARE_FRONT, "roll_share_rear": ROLL_SHARE_REAR,
            "aero": {"CdA": CDA_BASE, "ClA": CLA_BASE, "front_share_base": FRONT_DOWN_BASE,
                     "front_share_brake": FRONT_DOWN_BRAKE, "BrakeDeltaClA": BRAKE_DCLA,
                     "BrakeDeltaCdA": BRAKE_DCDA, "attack_tau_s": AERO_ATTACK_TAU,
                     "release_tau_s": AERO_RELEASE_TAU},
            "drivetrain": {"front_ratio": 7.5, "front_stall_nm": 500.0,
                            "front_peak_w": 288000.0, "front_max_rpm": 21000.0,
                            "rear_ratio": 9.5, "rear_stall_nm": 635.0,
                            "rear_peak_w": 425000.0, "rear_max_rpm": 27200.0,
                            "power_falloff": POWER_FALLOFF, "gear_eff": GEAR_EFF,
                            "inverter_eff": INV_EFF, "regen_eff": REGEN_EFF,
                            "battery_usable_j": USABLE_J, "rated_w": RATED_W,
                            "peak_w": PEAK_W, "aux_w": AUX_W, "burst_j": BURST_J,
                            "peak_regen_w": PEAK_REGEN_W, "peak_regen_g": PEAK_REGEN_G},
            "brakes": {
                "gt3_front_full_pedal_nm": GT3_FRONT_MAX_TORQUE,
                "gt3_rear_full_pedal_raw_nm": GT3_REAR_MAX_TORQUE_RAW,
                "gt3_rear_full_pedal_ebd_nm": GT3_REAR_MAX_TORQUE,
                "gt3_front_share_ebd_target": GT3_EBD_TARGET_SHARE,
                "gt3_front_share_effective": GT3_FRONT_SHARE,
                "gt3_front_share_base": GT3_FRONT_SHARE_BASE,
                "gt3_pad_cold_scale_40c": GT3_PAD_COLD_SCALE,
                "gt3_front_effective_nm": GT3_FRONT_EFFECTIVE,
                "gt3_rear_effective_nm": GT3_REAR_EFFECTIVE,
                "legacy_front_nm": 4500.0, "legacy_rear_nm": 2500.0,
            },
        },
        "tire_fparams": {
            "dry_mu": tp_base.surface_mu[0], "surface_mu": tp_base.surface_mu,
            "surface_rolling": tp_base.surface_rolling, "surface_relax": tp_base.surface_relax,
            "load_ref_n": tp_base.load_ref, "load_slope": tp_base.load_slope,
            "load_clamp_min": tp_base.load_clamp_min, "load_clamp_max": tp_base.load_clamp_max,
            "peak_slip_ratio": tp_base.peak_slip_ratio, "peak_slip_angle": tp_base.peak_slip_angle,
            "slide_grip": tp_base.slide_grip, "slide_width": tp_base.slide_width,
            "relax_long_m": tp_base.relax_long, "relax_lat_m": tp_base.relax_lat,
            "low_speed_floor_mps": tp_base.low_speed_floor,
            "slip_speed_floor_mps": tp_base.slip_speed_floor,
            "max_slip_ratio": tp_base.max_slip_ratio,
        },
        "tire_active_race_gt3": {
            "dry_mu": tp_race.surface_mu[0], "surface_mu": tp_race.surface_mu,
            "load_ref_n": tp_race.load_ref, "load_slope": tp_race.load_slope,
            "load_clamp_min": tp_race.load_clamp_min, "load_clamp_max": tp_race.load_clamp_max,
            "relax_long_m": tp_race.relax_long, "relax_lat_m": tp_race.relax_lat,
        },
        "assists_production_gt": {
            "tc_level": 0.25, "tc_target_slip": 0.11, "tc_slew_up_per_s": 12.0,
            "tc_slew_down_per_s": 5.0, "tc_max_cut": 0.60, "tc_min_speed_mps": 2.0,
            "esc_level": 0.35, "esc_yaw_gain_nm_per_rads": 900.0,
            "esc_sideslip_gain_nm_per_rad": 1800.0, "esc_max_yaw_moment_nm": 900.0,
            "esc_filter_tau_s": 0.04, "esc_sideslip_threshold_rad": 0.075,
            "esc_min_speed_mps": 8.0, "esc_yaw_deadband_rad": 0.02,
            "esc_brake_share": 0.55, "esc_brake_front_share": 0.55,
            "esc_max_drive_cut": 0.35, "understeer_gradient": 0.0022,
            "wheelbase_m": 3.0, "track_m": 1.70,
            "launch_level": 1.0, "launch_initial_scale": 1.0,
            "launch_ramp_s": 0.5, "launch_abort_slip_ratio": 0.45,
            "launch_abort_seconds": 0.15, "launch_end_speed_mps": 28.0,
            "vector_level": 0.30,
        },
        "abs_controller_gt3race": {
            "target_slip": 0.10, "low_slip": 0.088, "high_slip": 0.135,
            "apply_rate_per_s": 5.0, "release_rate_per_s": 35.0, "ff_gain": 1.0,
            "fb_gain": 10.0, "min_scale": 0.02, "min_speed_mps": 2.0,
            "high_speed_slip_reduction": 0.008, "high_speed_ref_mps": 90.0,
            "lateral_slip_penalty": 0.25, "split_mu_gain": 0.15,
            "duty_smoothing_per_s": 20.0, "cycling": True,
        },
        "ebd_controller_gt3race": {
            "base_front_share": 0.668, "min_front_share": 0.55, "max_front_share": 0.76,
            "load_transfer_gain": 0.55, "capacity_gain": 0.35, "reference_share": 0.60,
            "slew_rate_per_s": 8.0,
        },
        "drivetrain_presets": {
            "Off": {"tc": 0.0, "target": 0.10, "vector": 0.0, "launch": False},
            "Comfort": {"tc": 0.75, "target": 0.09, "vector": 0.50, "launch": True,
                        "ramp": 1.4, "initial": 0.55, "abort": 0.32},
            "Sport": {"tc": 0.45, "target": 0.10, "vector": 0.40, "launch": True,
                      "ramp": 0.8, "initial": 0.65, "abort": 0.38},
            "Race": {"tc": 0.20, "target": 0.12, "vector": 0.30, "launch": True,
                     "ramp": 0.5, "initial": 0.75, "abort": 0.45},
            "Wet": {"tc": 0.90, "target": 0.07, "vector": 0.60, "launch": False,
                    "ramp": 2.0, "initial": 0.35, "abort": 0.28},
        },
        "surface_brake_table": [
            {"name": n, "mu_scale_dry": brake_surface_eval(i, 0.0, 27.78)[0],
             "rolling_dry": brake_surface_eval(i, 0.0, 27.78)[1],
             "mu_scale_wet_100kph": brake_surface_eval(i, 1.0, 27.78)[0],
             "mu_scale_wet_300kph": brake_surface_eval(i, 1.0, 83.33)[0]}
            for i, n in enumerate(SURFACE_NAMES)
        ],
    }
    return snap


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path, default=DEFAULT_JSON)
    parser.add_argument("--only", default="", help="comma list: exp1,exp2,exp3,exp4,exp5")
    parser.add_argument("--validate", action="store_true")
    parser.add_argument("--fast", action="store_true")
    args = parser.parse_args(argv)
    if args.validate:
        out = validate_baselines()
        print(json.dumps(out, indent=2))
        return 0
    selected = [s.strip() for s in args.only.split(",") if s.strip()] if args.only else ["exp1", "exp2", "exp3", "exp4", "exp5"]
    results = {"meta": {"command": "Tools/DriverAssistStudy.py", "model": "deepseek-flash",
                        "platform": sys.platform, "python": sys.version.split()[0],
                        "base_commit": "2dd6429", "branch": "orca/assist-numerics"}}
    results["parameters"] = parameters_snapshot()
    t_all = time.perf_counter()
    if "exp1" in selected:
        results["exp1_wheel_dof"] = exp1()
    if "exp2" in selected:
        results["exp2_tc_tv"] = exp2()
    if "exp3" in selected:
        results["exp3_modes"] = exp3()
    if "exp4" in selected:
        results["exp4_surface_sensor"] = exp4()
    if "exp5" in selected:
        results["exp5_determinism_rate"] = exp5()
    results["meta"]["runtime_s"] = time.perf_counter() - t_all
    results["meta"]["json_out"] = str(args.json_out)
    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json.dumps(results, indent=2, sort_keys=False), encoding="utf-8")
    emit("SUMMARY", [
        ("json", str(args.json_out).replace("\\", "/")),
        ("runtime_s", results["meta"]["runtime_s"]),
        ("experiments", ",".join(k for k in ("exp1_wheel_dof", "exp2_tc_tv", "exp3_modes",
                                             "exp4_surface_sensor", "exp5_determinism_rate") if k in results)),
    ])
    return 0


if __name__ == "__main__":
    sys.exit(main())
