# Step 8 — GT3 Roll Stiffness, Auto-Gearbox Shift Smoothness & Stationary Rest Fix (Code-First)

## Root Causes Diagnosed
1. **Soft suspension feel & post-turn roll inertia**:
   - `TourMode.cpp` stacked `TourChaseCamera`'s fake `-1.25°/g` `BodyLean` on top of the real Chaos suspension roll (`1.84°` real + `1.75°` fake ≈ `3.6°` apparent roll).
   - `TourVehicle::Gt3Susp` had a `0.10 m/s` damper blow-off knee (below steering-release roll velocity) and softer `76/84 kN/m` (`2.66/2.38 Hz`) springs + `20/15.5 kN/m` ARBs (`1.03°/g`, `ζ = 0.77`, `postYaw = 2.83°/s`).
2. **Auto-gearbox shift jerk (顿挫感)**:
   - Upshifts cut torque with the clutch open and zero crank synchronization (`+1,814 RPM` mismatch at lockup), slamming flywheel inertia into the rear axle (`30.6 g/s` jerk).
   - Downshifts used a 35 ms open-loop blip (`501 RPM` error at engagement).
   - Auto-shift lacked mid-corner lateral-G upshift inhibit (`midCornerShifts = 1`) and had a step jump in brake downshift threshold.
3. **Stationary 0 km/h vertical bounce/jitter**:
   - When settled below `~1 cm/s`, Chaos auto-slept `ATourDriver::Chassis` (`vz` snapped to `0.00000`), skipping gravity on the wake tick while `TourContactSim::Commit` still applied the upward `+Mg·dt` suspension impulse — launching the car `+0.035 m/s` upward (`2.65 mm` GT3 / `4.91 mm` SU7 bounce, `467–650 N` load jitter) in an infinite sleep/wake loop.

## Fixes Implemented
- **Suspension & visual roll (`TourVehicle.h`, `TourMode.cpp`)**:
  - Upgraded `Gt3Susp` to `92/96 kN/m` track springs (`2.92/2.54 Hz`), `24/16 kN/m` balanced race ARBs (`52%` front roll share — tight `0.90°/g` roll gradient without unloading the inside front wheel), and `7.2/9.6 kNs/m` Öhlins low-speed dampers with `0.18 m/s` knee (`ζ_roll = 0.84`, `0.00°` overshoot).
  - Removed stacked fake `Chase.BodyLean` on active physical suspension in `TourMode.cpp` (`TourChaseCamera` unit tests untouched).
- **GT3 sequential gearbox & auto-shift ECU (`UltraDrive.cpp`)**:
  - Added active upshift crank synchronization (`UpSyncGainNmPerRadS = 14.0`) during unloaded `36 ms` pneumatic cut, plus smoothstep `62 ms` engagement torque restoration with combustion-torque clutch cap.
  - Replaced open-loop blip with a closed-loop proportional rev-match controller (`72 ms` window, `10 ms` blip actuator, early engagement within `±140 RPM`).
  - Added smooth load-sensitive upshift (`5,600 → 8,350 RPM`), brake-proportional downshift (`4,400 → 5,600 RPM`), `8.5 m/s²` (`0.87 g`) mid-corner lateral-G upshift inhibit (with `180 RPM` redline bypass), and `0.30 s` anti-hunting hold (`0.14 s` for manual/redline).
- **Stationary rest (`TourMode.cpp`)**:
  - Disabled Chaos auto-sleep on `ATourDriver::Chassis` (`SleepFamily = ESleepFamily::Custom`, `CustomSleepThresholdMultiplier = 0.f`).

## Before / After Metrics
| Metric | Before (`fd6afcc`) | After (Step 8) |
|---|---:|---:|
| GT3 ride natural frequency (F / R) | `2.66 / 2.38 Hz` | **`2.92 / 2.54 Hz`** |
| GT3 roll gradient & peak roll (~1.75 g) | `1.03°/g` (`1.84°` + `1.75°` fake) | **`0.90°/g` (`1.57°` real, `0°` fake)** |
| GT3 roll damping `ζ` / overshoot | `0.77` / `0.00°` | **`0.84` / `0.00°`** |
| GT3 upshift jerk / engagement RPM error | `30.6 g/s` / `1,814 RPM` | **`20.7 g/s` / `126 RPM`** |
| GT3 downshift rev-match RPM error | `501 RPM` | **`124 RPM`** |
| Mid-corner (`>0.87 g`) unwanted auto-upshifts | `1` | **`0`** |
| Stationary 0 km/h GT3 live `z` p2p / `fl_load` p2p (`t ≥ 4 s`) | `2.647 mm` / `467.0 N` | **`0.003 mm` / `0.07 N`** |
| Stationary 0 km/h SU7 live `z` p2p (`t ≥ 4.4 s` settled) | `4.906 mm` (`+0.039 m/s` loop) | **`0.009 mm` (zero bounce loop)** |

## Parameter Provenance & Matching Tests
| Parameter | Value & Unit | Source / Rationale | Matching Test |
|---|---|---|---|
| `Gt3Susp::Front/RearWheelRateNPerM` | `92,000 / 96,000 N/m` | Real: `2.92/2.54 Hz` FIA GT3 aero-supporting track springs | `GT3RollAndShiftQuality`, `GT3Step7SuspStintLsd` |
| `Gt3Susp::AntiRollFront/RearNPerM` | `24,000 / 16,000 N/m` | Real/Est: `52%` front roll share (`0.90°/g`, zero inside-front lift) | `GT3RollAndShiftQuality`, `ForceGraphReport` |
| `Gt3Susp::LowSpeedBump/ReboundNsPerM` / `Knee` | `7,200 / 9,600 Ns/m`, `0.18 m/s` | Real: Öhlins TTX36 `ζ=0.84` roll control + kerb blow-off | `GT3RollAndShiftQuality`, `GT3Step7SuspStintLsd` |
| `ShiftCutDurationS` / `ShiftEngageDurationS` | `0.036 s` / `0.062 s` | Real/Est: pneumatic dog-box cut + smooth torque ramp | `GT3RollAndShiftQuality`, `GT3GearboxAndStep4` |
| `UpSyncGainNmPerRadS` | `14.0 N·m/(rad/s)` | Est: ECU ignition-retard crank sync during upshift cut | `GT3RollAndShiftQuality` (`upRpmErr < 250`) |
| `ShiftBlipDurationS` / `BlipPropBandRpm` / `BlipMatchTolRpm` | `0.072 s`, `900 RPM`, `140 RPM` | Real/Est: closed-loop V10 auto-blip rev-match | `GT3RollAndShiftQuality`, `GT3GearboxAndStep4` |
| `AutoUpMinRpm` / `AutoDownBase/BrakeRpm` | `5600`, `4400`, `5600 RPM` | Tuned: smooth load/brake auto-shift schedule | `GT3RollAndShiftQuality` |
| `AutoShiftLatGInhibitMps2` / `RedlineBypassRpm` / `AutoShiftCooldownS` | `8.5 m/s²`, `180 RPM`, `0.30 s` | Real/Tuned: `0.87 g` mid-corner hold + anti-hunting | `GT3RollAndShiftQuality`, `SteeringHandlingAcceptance` |
| `CustomSleepThresholdMultiplier` | `0.0` (disabled) | Physics: active 960 Hz Chaos SimCallback must not auto-sleep | `GT3RollAndShiftQuality` (stationary_rest) |
