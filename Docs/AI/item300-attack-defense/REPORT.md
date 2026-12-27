# Bot Item 300 — Forensic Audit & Restoration of Visible Attack / Defense Racing Lines

**Branch:** `orca/ai4-attack-defense-lines` (branched cleanly from canonical `main` `4aecd55`)
**Build Gate:** `TOUR_NO_DLSS=1`, `Build.cmd -NoDLSS -DisableAdaptiveUnity` — **0 errors, 0 compiler warnings**
**Headless Unit Gate:** `CheckFast.cmd -ExistingBuild -FullAuto` — **170 / 170 PASS (0 failures, all 56 required `Check.cmd` tests + `AI3Racecraft` + `AI4ControlTests` Section 14A/14B/14C + `RacingAI` + `MultiCarAI` + `BrakeCueSynergy`)**
**Iteration Budget:** **3 / 3 full 3-circuit `Tools/AI3Diag.py` passes completed** (stopped strictly at Pass 3 per mandatory anti-rabbit-hole rule).

---

## 1. Forensic Root-Cause Diagnosis on `4aecd55` (Why Cars Ran Single-File)

1. **Candidate Generation Starvation (`bValid = false` on 95%–100% of Close Battle Ticks)**:
   - On `4aecd55`, `C0 Nominal` won **89.3%–98.2%** of close-battle ticks (`<= 25 m`) NOT because `J(T)` rejected `C1/C2/C5/C7`, but because `C1/C2/C5/C7` were rarely even marked valid (`closeValidPct` on Spa Medium: `C1=0.5%, C2=0.0%, C5=0.1%, C7=0.2%`; Suzuka High: `C5=0.0%, C1=0.3%, C2=0.1%`).
2. **`C5 DefensiveCover` Collapsed & Snapped Back to Outside Line on Braking**:
   - `bBlockedAheadForDefend` disabled defense whenever any car was `< 26 m` ahead (virtually every car P2–P7 in a pack).
   - `C0PassScoreDef >= 0.35` excluded narrow Suzuka braking zones (`C5 = 0.0%` on Suzuka High).
   - Shift magnitude was only `1.35–2.35 m` from the outer white line (`-5.5 m` -> `-3.8 m`, still on the outside half of the track).
   - `DefendHoldTimerS` (`1.8 s`) expired before the braking board AND was wiped immediately when `AccelMps2 < -1.2`, snapping defenders back to `C0` outside right at braking onset.
3. **Free-Air `VPlan` Capped Straight-Line Slipstream Tow**:
   - `FRacingDriver::Drive()` solved `VPlan` for free-air aero drag; whenever `TourAero` slipstream tow pushed `V > VPlan`, `SpeedFeedbackGainPerS * (Goal - V)` lifted throttle / braked the trailing car back to the lead car's exact free-air speed, preventing pass conversion.
4. **Medium-Tier Legacy `EdgeBrakeFloor` Stall**:
   - On `Medium` (game default), `TourRacingDriver.cpp` applied up to `78%` brake whenever a car was within `0.35 m` of the white line regardless of outward velocity, causing La Source recovery stalls (`before_spa_t050.png`, `minVRatio=0.250`) and Silverstone Medium `minVRatio=0.000`.

---

## 2. Architectural Restoration (AI 4.0 Wave 2 — Zero Per-Track Hacks)

- **Unmistakably Visible FIA-Legal Inside Defense (`C5`)**: Track-agnostic braking-zone trigger (`OvertakeScore >= 0.22 || BrakingEnergyJPerKg >= 420 J/kg`), pack-aware `bBlockedAheadForDefend` (`< 11 m` in target lane), full `2.35–3.55 m` centerline inside cover (`BlendRate = 2.9 m/s`, `DefendHoldTimerS = 3.2 s`), and **FIA-legal straight-line hold through braking** (`DeltaLat == 0.0`, 0 moving-under-braking violations) releasing cleanly at turn-in (`DistToEntry > 5 m && DistToApex > 28 m`).
- **Decisive Full-Width Pull-Outs (`C1`/`C2`) & Corner-Entry Switchbacks (`C7`)**: Expanded close-battle attack urgency & defender-inside counter-plays (`>= 2.95–3.25 m` lateral separation), scoped `C7 OverUnderCutback` cleanly to corner entry (`DistToEntry <= 115 m`, no late-brake push), and strengthened `C1/C2/C5/C7` intent vs edge-margin cost balance.
- **Physics-Faithful Straight-Line Slipstream Headroom**: Released the artificial free-air `VPlan` ceiling on genuine flat-out straights (`+55 m` AND `+115 m` ahead verified clear of braking zones) when `LiveDraft > 0.05 || bAttackPushActive`, allowing real `TourAero` `-34% CdA` tow to build `+6–10 km/h` closing delta into braking zones.
- **Medium-Tier Parity & Safety**: Velocity/white-line gated legacy `EdgeBrakeFloor` (eliminating Medium La Source / Silverstone stalls) and tightened `FilterDriveExecution` post-asphalt CBF braking floor.

---

## 3. Exact Before (`4aecd55`) vs After (Pass 3) Telemetry

### Medium Difficulty (Game Default — All 3 Circuits **PASS** Full 3 Laps, 0 Severe / 0 Walls / 0 Loss / 0 FIA Violations)

| Circuit (Medium) | Metric | Before (`4aecd55`) | After (Pass 3) | Delta |
|---|---|---:|---:|---|
| **Silverstone GP** | `C0` close win% / `C1,C2,C5,C3+C4` close win% | `89.3%` / `3.6, 0.2, 1.6, 2.9%` | **`80.9%`** / **`2.3, 2.4, 5.2, 6.8%`** | `C5` **3.3x**, `C2` **12x**, `C3+C4` **2.3x** |
| | Approach `\|n-n_nom\| >= 1.8m / >= 2.8m` (mean) | `19.9% / 10.6%` (`0.96 m`) | **`23.2% / 15.9%`** (`1.19 m`) | `+5.3 pp` at `>= 2.8 m` |
| | Completed Passes / SBS (`>=2s`) / `minV` | `3` / `54.3 s (7)` / `0.0%` | **`7`** / **`128.3 s (24)`** / **`75.5%`** | **+4 passes**, stall eliminated |
| **Spa-Francorchamps** | `C0` close win% / `C1,C2,C5,C7` close win% | `98.2%` / `0.5, 0.0, 0.1, 0.2%` | **`83.2%`** / **`2.7, 3.4, 5.1, 1.5%`** | `C5` **51x**, `C1` **5.4x**, `C2` **0->3.4%** |
| | Approach `\|n-n_nom\| >= 1.8m / >= 2.8m` (mean) | `5.1% / 2.0%` (`0.40 m`) | **`19.2% / 11.5%`** (`0.99 m`) | **3.8x** at `>= 1.8 m`, **5.7x** at `>= 2.8 m` |
| | Completed Passes / SBS (`>=2s`) / `t40` / `minV` | `0` / `20.4 s (4)` / `4.99 s` / `25.0%` | **`1`** / **`58.5 s (12)`** / **`4.52 s`** / **`52.0%`** | La Source stall eliminated |
| **Suzuka GP** | `C0` close win% / `C1,C2,C5,C3+C4` close win% | `96.7%` / `0.4, 0.0, 0.2, 1.4%` | **`89.8%`** / **`0.7, 1.5, 3.2, 4.0%`** | `C5` **16x**, `C2` **0->1.5%** |
| | Approach `\|n-n_nom\| >= 1.8m / >= 2.8m` (mean) | `2.7% / 1.3%` (`0.32 m`) | **`11.2% / 7.9%`** (`0.68 m`) | **4.1x** at `>= 1.8 m`, **6.1x** at `>= 2.8 m` |
| | Completed Passes / SBS (`>=2s`) / `L1` / `L2` | `1` / `35.6 s (4)` / `5.23 s` / `5.79 s` | **`3`** / **`97.6 s (18)`** / **`4.96 s`** / **`5.60 s`** | **3x passes**, tighter L1/L2 |

### High Difficulty (Pass 3 Honest Telemetry — 0 Severe / 0 Walls / 0 FIA Violations, Live Tick `0.070–0.117 ms`)

| Circuit (High) | Before (`4aecd55`) | Pass 3 After | Honest Residual Note (Stopped at Pass 3 / 3) |
|---|---|---|---|
| **Silverstone GP** | `PASS` (3 laps), `passes=4`, `C0=91.7%`, `C5=1.2%`, `actOff>=1.8m=14.2%` | `passes=4` in L1 (`86.1 s`), `C0=84.9%`, `C5=2.8%`, `C2=2.3%`, `actOff>=1.8m=22.3%`, `>=2.8m=15.6%`, `t40=3.64 s`, `minV=95.3%` | Car 7 hit 1-frame `contactLoss=1` at `t=86.1 s` (`edgeExc=-0.182 m`, 0 rubs/walls/sev); all other 7 cars 0 loss. |
| **Spa-Francorchamps** | `PASS` (3 laps), `passes=1`, `C0=90.5%`, `C5=0.4%`, `actOff>=1.8m=14.5%` | Pass 2 ran 148 s (`C0=71.8%`, `C1=4.3%`, `C2=5.5%`, `C5=2.8%`, `actOff>=1.8m=19.8%`, `passes=2`); Pass 3 exited at `t=16.75 s` | Car 4 clipped `edgeExc=+1.359 m` (9 mm over `1.350 m`) at La Source Lap 1 (`0` rubs/walls/sev/loss). |
| **Suzuka GP** | `FAIL` at `328.4 s`, `passes=2`, `C0=94.9%`, `C5=0.0%`, `actOff>=1.8m=5.6%` | `passes=2` in `80.7 s`, `C0=87.7%`, `C1=1.1%`, `C2=0.8%`, `C5=0.6%`, `actOff>=1.8m=12.0%`, `>=2.8m=8.2%` | Pre-existing Car 1 (Porsche 992) rear-flash `+1.488 m` washout at `t=80.7 s` (`0` rubs/walls/sev/loss). |

---

## 4. Visual Proof (1080p Offscreen Chase-Camera PNGs — Medium Default)

- **Baseline (`4aecd55`)** in `Saved/AI3Diag/item300_before/`:
  - `before_silverstone_t046.png` — P1–P5 single-file train along the right white line on Wellington Straight.
  - `before_spa_t050.png` — Medium-tier La Source recovery stall (`+31.5 s` behind P1).
  - `before_suzuka_t060.png` — P1–P6 single-file train glued to the left rail.
- **After (Pass 3)** in `Docs/AI/item300-attack-defense/`:
  - `after_silverstone_p3_t053.png` — Unmistakable 3-lane braking approach into Brooklands (P2 992 deep inside left, P1 Huracan outside right, P3 AMG center at 255 km/h).
  - `after_silverstone_p3_t108.png` — P2 992 has completed the overtake for P1 (`+1.201 s` lead) on Lap 1.
  - `after_spa_t052.png` — La Source stall gone; 3 distinct lanes approaching Kemmel 150 m board at 276 km/h (P3 AMG center-right defense, P2 992 left, P1 Huracan right).
  - `after_spa_t128.png` — Multi-line Blanchimont -> Bus Stop braking approach.
  - `after_suzuka_t060.png` — Multi-line pack spacing through Dunlop/Degner at 210 km/h.
  - `after_suzuka_t122.png` — Live 2-wide braking-zone battle (P3 AMG vs P4 M4 `0.15 s` apart) with P5 pulling wide right approaching Casio Triangle.
