# Step 5 — GT3 Limit Handling, Chassis Transients, and Real-GT3 Telemetry Comparison

Status: **complete on `orca/physics-overhaul`** (based on `47f925f`). Code-first concise summary separating **cited real-world GT3 data** from **simulated game runs** and **engineering estimates**.

## 1. Cited Real-World GT3 Reference Data (Lamborghini Huracán GT3 EVO2 / Silverstone GP)

| Metric | Cited Real-World / Pro GT3 Range | Conditions & Source |
|---|---|---|
| Silverstone GP dry lap time | `1:56.7 – 1:58.4` (`116.7 – 118.4 s`) | British GT / GT World Challenge Europe & ACC pro esports dry BoP ([oversteer48.com](https://oversteer48.com), GT3 Silverstone benchmarks) |
| Peak lateral acceleration | `1.8 – 2.5 g` (medium–high speed) | Pirelli P Zero DH/DHE GT3 slicks + fixed-wing GT3 downforce |
| Straight braking `200 → 0 km/h` | `100 – 115 m` (`3.2 – 3.8 s`, `1.5 – 2.0 g`) | Warm Pirelli slicks + carbon-ceramic/race brakes + GT3 ABS |
| Slick peak slip angle & dropoff | `5° – 9°` peak; sharp progressive drop past `10°–12°` | Stiff-construction Pirelli GT3 motorsport slicks ([racecar-engineering.com](https://racecar-engineering.com)) |
| Silverstone Abbey (T1) | 5th gear (`~180–210 km/h`), slight lift / brush brake | FIA Silverstone GP full-width sweeping T1 (`R ≈ 160–180 m`) ([coachdaveacademy.com](https://coachdaveacademy.com), [tracktitan.io](https://tracktitan.io)) |
| Silverstone Stowe (T15) | Heavy braking `6th → 2nd/3rd`, apex `~90–100 km/h`, trail-brake entry | End of Hangar Straight ([thetenths.com](https://thetenths.com)) |

### Identified Gaps (Real-World vs Simulated Game)
- **Track mesh geometry gap (Abbey T1)**: The imported SketchFab Silverstone 2024 layout (`Silverstone.inl`) has a tighter geometric Abbey centerline (`R_ctr = 61.3 m`, racing-line `R_act = 96.9 m`, track width `14.9 m`) than real FIA Silverstone Abbey (`R ≈ 160–180 m`). Consequently, simulated GT3 Abbey speeds (`124.5 km/h` AutoDrive, `113.3 km/h` cue) are physically bounded by the mesh radius rather than matching real FIA `~185 km/h`.
- **Braking distance delta (`88.56 m` sim vs `100–115 m` real `200→0`)**: Simulated GT3 runs optimal warm slicks (`DryMu = 1.44`, `LoadClampMax = 1.08`, zero fade, `ClA = 2.40 m²`) on uniform flat asphalt; real track stops include bump/surface variance, brake pressure build, and thermal/wear variance.
- **AutoDrive lap pace (`140.7 s` sim vs `116.7–118.4 s` real)**: `TourRacingDriver` intentionally caps lateral utilization (`MaxLatG = 1.26–1.50 g` vs the car's `1.8–2.4 g` peak capability) for deterministic zero-contact-loss regression reliability.

## 2. C++ Physics Upgrades & Before/After Simulated Telemetry (`UnrealTour.Drive.GT3LimitAndTransients`)

### 2.1 Changes Implemented
- **GT3 Slick Breakaway & Combined-Slip Coupling** (`UltraDrive.h`, `UltraDrive.cpp`):
  - Added named GT3 slick constants in `ApplyProfile`: `Gt3SlickSlideGrip = 0.76`, `Gt3SlickSlideWidth = 0.65`, `Gt3CombinedLateralYield = 0.55` (SU7 keeps `0.82 / 0.80 / 0.15` untouched).
  - When GT3 TC is OFF (`TcLevel < 0.05`), rear drive torque is no longer pre-clamped to `LongitudinalLimit(Qy)`, letting excess RWD throttle consume the friction ellipse and drive emergent corner-exit wheelspin and oversteer breakaway.
- **Abbey / Racing-Line Corner Braking Cue** (`TourManual.h`, `TourManual.cpp`):
  - Added circular-arc outside-inside-outside widening `ΔR = min(R * MaxRacingLineRadiusGain, RacingLineHalfWidthM / (1 - cos(θ/2)))` (`4.2 m` half-width, `0.55` max gain). Raises GT3 T1 Abbey cue from `104.8` → **`113.3 km/h`** (`91%` of GT3 AutoDrive's `124.5 km/h` apex; braking point within ~10 m of AutoDrive's `94.5 m` entry brake).

### 2.2 Before (`47f925f`) vs After (Simulated Game Runs — Separate from Real Data)

| Test Scenario (GT3 Huracán, 60 Hz / 960 Hz inner) | Before (`47f925f`) | After (Step 5) |
|---|---|---|
| Tire `Fy` vs slip (`3500 N`): peak / `14°` / `20°` | `7.0°` / `5182 N` / `0.892` / `0.847` | `7.0°` / `5182 N` / **`0.833`** / **`0.785`** |
| Breakaway (130 km/h, RWD throttle stab) **Assists ON** | `peakYaw 33.2 dps`, `peakSlip 2.87°`, `κ 0.056`, `recover 0.08 s` | `peakYaw 33.6 dps`, `peakSlip 2.79°`, `κ 0.055`, `recover 0.08 s` |
| Breakaway (130 km/h, RWD throttle stab) **Assists OFF** | `peakYaw 33.9 dps`, `peakSlip 10.56°`, `κ 1.834`, `recover 0.83 s` | **`peakYaw 36.3 dps`**, **`peakSlip 13.83°`**, `κ 1.831`, **`recover 0.83 s`** |
| Trail braking (160 km/h, `0 → 0.45` brake) | `pitch -0.05 → -0.91°`, `FL 6245→7077 N`, `RL 6974→5790 N` | `pitch +0.02 → -1.14°`, **`frontShare 0.463 → 0.574`** |
| Mid-corner lift (150 km/h, `0.85 → 0.0` thr) | `pitch +0.03 → -0.16°`, `frontShare 0.475 → 0.485` | `pitch +0.08 → -0.12°`, **`frontShare 0.455 → 0.477`** |
| Corner-exit power-on (120 km/h, `0.15 → 1.0` thr) | `pitch -0.11 → +0.32°`, `FL 6055→5291 N`, `RL 6495→6858 N` | `pitch -0.10 → +0.39°`, **`frontShare 0.473 → 0.425`** |
| Straight braking `100 → 0` / `200 → 0 km/h` | `25.28 m` (`1.68 g`) / `88.56 m` (`2.22 g`) | `25.28 m` (`1.68 g`) / `88.56 m` (`2.22 g`) |
| T1 Abbey cue (`234 km/h`, `65 m` before entry) | `104.8 km/h` (`margin -44.0 m`) | **`113.3 km/h`** (`margin -39.3 m`, `91%` of `124.5 km/h` apex) |

## 3. Parameter Provenance & Matching Tests

| Named Constant | Value / Units | Category | Source / Rationale | Matching Test |
|---|---|---|---|---|
| `Gt3SlickSlideGrip` | `0.76` (dimensionless) | Estimated/Real | Pirelli GT3 slick sharper post-peak sliding drop (~24% vs 18% road/track) | `GT3LimitAndTransients` (`Fy20 < 0.82 * PeakFy`) |
| `Gt3SlickSlideWidth` | `0.65` (dimensionless) | Estimated | Narrower post-peak falloff width past `7.16°` peak | `GT3LimitAndTransients` (`Fy14 < 0.90 * PeakFy`) |
| `Gt3CombinedLateralYield` | `0.55` (dimensionless) | Estimated/Tuned | Stronger FrictionEllipse combined-slip coupling for GT3 trail-brake & RWD exit | `GT3LimitAndTransients` (breakaway & transients) |
| `RacingLineHalfWidthM` | `4.2 m` | Real/Derived | Usable half-width on ~15 m Silverstone track minus car half-width & kerb margin | `GT3LimitAndTransients` (Abbey cue `113.3 vs 104.8 km/h`) |
| `MaxRacingLineRadiusGain` | `0.55` (dimensionless) | Derived | Geometric cap on `ΔR / R_center` matching measured Abbey (`96.9/61.3`) & Loop (`27.3/21.2`) | `GT3LimitAndTransients` (`CueLine` vs `CueCenter`) |
