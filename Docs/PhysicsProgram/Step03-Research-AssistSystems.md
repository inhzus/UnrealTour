# Step 03 Research: Modern racing-game driver-assist systems (ABS, EBD, TCS, ESC, torque vectoring, launch, brake assist)

Status: pure cited research for the UnrealTour physics program lead (workstream S3-W1). No C++, tool, config or
existing-doc changes. Branch `orca/assist-research`, base `main` @ `2dd6429` (Step 1 physics loop, GT3 braking
overhaul `6477b1b` and Step 2 footprint contact/surface physics `2dd6429` present). Evidence gathered 2026-12-24.
Evidence grades: **[P]** primary/fetched official page or publisher patch note; **[S]** official text that was
JS-rendered, Cloudflare-blocked, PDF-only or timed out, verified from indexed excerpts or verbatim reposts; **[C]**
community/third-party guide or estimate; **[U]** undisclosed/unverified; **[E]** estimate/derivation from quoted
inputs. Source access limits are listed in §11.

## 0. Decision-useful summary

1. **GT3 electronics are per-car maps, not global toggles.** iRacing GT3 formulas differ: Aston Martin Vantage
   GT3 EVO ABS/TC 0-11 (0 off, 3 ABS baseline, 1-6 dry/7-11 wet), Porsche 911 GT3 R ABS 0-11 (10=11, baseline 4),
   Mercedes-AMG GT3 Evo TC 1 highest→11 least, 12 off, baseline 8 [I1][I2][I4]. ACC exposes per-car TC1 (+TC2 on
   some cars), ABS, ECU map and brake bias [C1][A2]; LMU splits TC into slip/power-cut/slip-angle and remapped
   LMGT3 ABS to front/rear behaviour bands [L1][L2][L4]; rFactor 2 uses HDV onboard maps with configurable levels
   and in-car/garage access [R1][R2]. UnrealTour has one global `TourAssists::FConfig` mode preset [U2].
2. **Each level trades intervention against pace/distance.** iRacing higher ABS reduces lock-ups but may lengthen
   braking; higher TC cuts spin/wear but can hinder exit [I1][I2]; GT7 higher TCS cuts wheelspin but hurts
   corner-exit speed [G1]; ACC ABS level "can greatly influence your braking distances depending on weather and
   track conditions" [A1].
3. **GT7 makes ABS steering-grip allocation explicit.** Default controls all four brakes and allocates part of
   tyre grip to turning; Weak removes the restriction; Off disables ABS [G1]. Official ABS options are
   Default/Weak/Off; "Strong" is Countersteering Assistance [G1][G2].
4. **Reference-game ESC is individual-wheel brake vectoring.** GT7 ASM brakes inside-rear on understeer and
   outside-front on oversteer [G2]; Forza STM brakes individual wheels on oversteer with On/Sport/Off tiers
   [F1]; rF2 four-channel ABS releases individual wheels with per-wheel lock lights [R2][R3]. UnrealTour ESC
   emits per-wheel brake deltas/drive cuts but has no ABS arbitration, lateral-g/steer-rate input or tiers [U2].
5. **Production sensor sets are wider than UnrealTour's.** Bosch VDC/ESP derives desired motion from steering,
   accelerator and brake pressure, actual motion from yaw rate and lateral acceleration, and regulates engine
   torque plus individual wheel pressures [T10][T11]. ACC TC adds yaw-acceleration sensor logic and two-step
   ignition-timing→cut [A2]; rF2 marks wheel sensors unreliable at low speed and exposes ABS sample rate/pressure
   multipliers [R2]. UnrealTour feeds TC/ESC an estimated combined-slip proxy from `RelaxKappa`, yaw rate,
   steering and sideslip only [U2].
6. **Actuation physics belongs in the assist model.** rF2 models 4-channel/4-sensor ABS, per-axle pressure
   release/reapply, sample rate (default physics 400 Hz, recommended 40), smoothing and 9-LED dash clusters
   [R2]; BeamNG ABS targets slip ratio (default 0.18) at 100 Hz pulse frequency [B1][B2]; literature models
   caliper pressure from inlet/outlet valves and motor pump [T5] and pump/valve limits [T6]. UnrealTour ABS has
   slip-target feedback and rates but no pressure/valve state; ABS-off cannot sustain lock-up because the force
   path caps brake force at tyre capacity [U1 BrakingResults §7].
7. **Launch control differs sharply.** ACC: manual-clutch rev-hold ~5000 rpm [A6]; Forza official assist list has
   no launch-control item [F1]; GT7 manual lists TCS/ABS/ASM/countersteer only [G1]; F1 25 exposes start/clutch
   assist (community) and Pit/Pit-Release/ERS/DRS assists [F1-25b][C3]; RaceRoom NXT Gen Cup has car-specific
   launch mode plus launch binding [RR4][C5]; AMS2 F1 launch is held-button + TC [M5]. UnrealTour `ProductionGT()`
   launch starts at scale 1.0, so active launch is neutral until slip exceeds TC target [U2].
8. **Wet/surface adaptation is a calibration axis.** GT7 patched ABS slip/cornering-brake and TCS repeatedly
   (1.31/1.49/1.55/1.71) [G3][G4]; ACC ties ABS to weather/track, wet kerbs and rubbered wet line "VERY slippery",
   combined grip dynamic with surface/wetness [A1][A4]; rF2 lowers TC slip-angle target in rain (1-2° vs 6-10°
   optimum) [R2]; iRacing wet bands 7-11 [I1]; BeamNG per-node friction and wet materials [B2].
9. **Torque vectoring is constrained allocation and not active in UnrealTour.** Multi-motor EV studies allocate
   wheel torques under motor/friction limits, trading handling vs energy [T9][T13][T14][T15]. `TourDrivetrain`
   implements TC feed-forward+PI, launch, differentials and yaw vectoring (`VectorLevel`, `YawMomentRequestNm`)
   [U2], but production `TourUltra::Step` does not call `TourDrivetrain::Step`: it applies ESC brake deltas and
   one global drive-cut multiplier, and logs `AssistEscYawMomentNm` only [U2].
10. **UX/evidence is part of the design.** Games expose in-car level adjustment (iRacing F8/hotkeys [I5], ACC
    MFD/buttons [C1], LMU electronics menu [L1], AMS2 onboard bindings [M2]), per-wheel/dash cues (iRacing dash
    [I1][I3], rF2 LED strips [R2], LMU ABS haptics [L6]) and tiers. UnrealTour HUD shows `ABS`/`ASSIST` flags and
    logs cut/yaw/launch scalars, but has no level/mode display, per-wheel dash cue or assist-level/wet/split-μ/
    repeatability test matrix [U1][U2].

## 1. Gran Turismo 7

Official sources: Online Manual "Assistance Settings" [G1], "Beyond the Apex" driving-assistance pages [G2], and
update notices 1.31/1.49/1.55/1.71 [G3][G4]. The manual page is JS-rendered, so exact wording is cited from its
indexed official excerpt [S].

- **Menu/presets:** Quick Menu → Settings → Assistance Settings; Beginner/Intermediate/Expert presets are groups
  of individual settings, and update 1.31 changed Intermediate Countersteering Strong→Weak and TC 5→3, Expert
  Countersteering Strong→Off; users with old presets get "Custom" [G1][G3].
- **ABS (Default / Weak / Off):** prevents lock-up when braking. Default controls braking force on all four wheels
  and allocates part of tyre grip to turning force; Weak deactivates that restriction (for skilled drivers); Off
  deactivates ABS entirely [G1]. This is the clearest vendor statement found that ABS reserves lateral grip in its
  default mode.
- **TCS:** adjusts how much engine power is used to prevent wheelspin; higher = less spin, but corner exit speed is
  adversely affected; adjustable from the MFD while driving [G1]. Community sources give the range as 0 (off) to
  5 (maximum) [C2]. Update 1.31 also adjusted TCS controls; 1.49/1.55 "optimised" TCS intervention; 1.71 adjusted
  TCS intervention behaviour and ABS slip-ratio control/cornering-brake behaviour [G3][G4].
- **ASM (Active Stability Management):** On/Off, intended to prevent spin-out and "sacrifice[s] speed for an easier
  driving experience" [G1]. Beyond the Apex describes the mechanism: if the car understeers, ASM brakes the
  inside rear wheel to pull the car inwards; if it oversteers, ASM brakes the outside front wheel to push the car
  outwards [G2]. This is single-wheel brake yaw control, not torque cut.
- **Countersteering Assistance:** automatically right the car when oversteered; Weak permits a certain amount of
  oversteer, Strong activates with even minimal oversteer [G1]. No separate "Brake Assist" or "Steering Assist"
  slider was found in the official manual section; community guides sometimes conflate countersteer/steering
  assist and ABS/brake assist [C2], so those labels should not be treated as verified GT7 settings.
- **Implication for UnrealTour:** GT7's assist set is small and orthogonal (ABS grip allocation, TCS power cut,
  ASM brake-vectoring, countersteer shaping) with TCS numeric and ABS/ASM/countersteer discrete; the ASM
  inside-rear/outside-front rule is a direct template for a simple, transparent brake-based ESC.

## 2. iRacing GT3

Per-car official manuals are PDFs; the exact text is verified from the PDFs' indexed pages and from BrakingLab /
RaceData summaries that quote them [I1][I2][I3][S], cross-checked against a third-party guide for the Mercedes
[I4][C].

| Car | ABS positions | TC positions | Notes |
|---|---|---|---|
| Aston Martin Vantage GT3 EVO | 0 off; 1 least, 11 most; baseline 3; 1-6 dry, 7-11 wet | 0 off; 1 least, 11 most; 1-6 dry, 7-11 wet | Higher ABS reduces lock-ups but may increase braking distance; higher TC reduces wheelspin/tyre wear but can hinder corner-exit acceleration [I1] |
| Porsche 911 GT3 R | 0 off; 1 least, 10 most (10 = 11); baseline 4 | per-manual maps | More intervention reduces possibility/duration of lock-up but can lengthen braking if overly aggressive for available grip [I2] |
| Mercedes-AMG GT3 Evo | 12 positions, lower = less assistance, higher = more; 12 off (guide) | 12 positions; guide reports 1 = highest → 11 = least, 12 off, baseline 8 | Direction/baseline differs from Aston/Porsche; confirms car-specific map semantics [I4][C] |
| Ferrari 296 GT3 | onboard map | 12 positions: 1 off, 2 least, 12 most; TC1/TC2 controls on dash (TC3 inoperable) | Manual recommends mapping brake bias, TC and ABS controls; brake lock-up lights on dash [I3] |

- **How it behaves:** "Higher intervention reduces lock-ups but may increase braking distances" is the explicit
  official trade for ABS [I1]; for TC, "more intervention reduces wheelspin and tire wear, but can hinder corner
  exit acceleration" [I1]. The Porsche manual adds that overly aggressive ABS for the available grip lengthens
  braking [I2]. The dry/wet split (1-6 vs 7-11) is an operational baseline, not an automatic mode switch.
- **Dash and controls:** the Aston dash shows gear, TC Slip, Red rotary (turbo anti-lag), wiper, PAS and ABS, with
  pressure backgrounds colour-coded red/orange/green; brake bias, TC and ABS are adjusted in-car via the F8
  adjustments black box or bound hotkeys/buttons [I1][I5]. The Ferrari manual links TC1/TC2/TC3 dash readouts and
  brake lock-up lights to onboard TC [I3].
- **Implication:** the user-facing model should be a per-car level table (direction, baseline, dry/wet bands,
  off position) with logged intervention, not one global gain. UnrealTour's single `TcLevel`/`EscLevel`/mode
  preset cannot reproduce car-specific conventions [U2].

## 3. Assetto Corsa Competizione (and AC-family electronics)

- **Setup/session controls:** ACC's Electronics setup page contains TC1 (and TC2 on some cars), ABS, engine map and
  telemetry, with brake bias on the Mechanical Grip tab; TC, ABS, engine map and brake bias can be changed in
   session via the in-car MFD or wheel/controller buttons [C1]. TC1 is generally the slip threshold and TC2 the
  cut strength on cars that have it, but the exact strategy is per-car [C1][C6].
- **Official simulation of TC (v1.0.7, 9 Aug 2019):** "New Traction Control operation. TC now simulates a
  two-step operation, acting on the engine ignition timing (lowering power) and if that is not enough, cutting
  ignition altogether as before. This permits the TC to have a smoother operation at the start of a slide… New
  Traction Control logic. TC now takes into account the yaw acceleration, simulating gyroscope sensors as the real
  cars. As a result, even if the slide or slip of the tyres is not enough, a sudden yaw acceleration (a fast
  rotation of the car) will activate the TC… It also works intelligently so that it can check if the yaw rotation
  is under control by the driver, allowing him to use the power at will" [A2]. This is vendor evidence for combining
  wheel-slip and yaw-acceleration/sideslip-intent logic in TC, and for two-stage torque reduction.
- **ABS and weather/track dependence:** v1.0.0 official changelog: "New ABS logic update for all cars. ABS level
  can greatly influence your braking distances depending on weather and track conditions"; "Kerb grip updates.
  Kerbs are now VERY slippery when wet"; "Rubbered wet line update. Rubbered wet line can be VERY slippery until
  cleaned by heavy rain"; improved wet grip and wet rolling-resistance simulation [A1].
- **Tyre/surface model coupling:** the official v1.8 dev blog states that combined grip is "completely dynamic and
  greatly influenced by the type of surface they are rolling on, the wetness or lack of there of of the surface",
  with improved trail-braking and "more traction even without Traction Control electronics" and improved wet
  surface simulation [A4]. v1.9.0 official notes list "Improved electronics logic (TC1, TC2, ABS)", improved tyre
  model/flex/footprint, wider slick pressure (26-27 psi) and temperature (70-100°C) ranges [A5]. Step 1/2 research
  records ACC at 400 Hz component/physics tick and 17 cm detection spacing at 250 km/h from the v1.8 blog [U1].
- **Launch control:** ACC v0.5.0 official changelog added "New launch control for all cars. Now with manual clutch,
  just engage 1st gear, put the clutch and accelerator to the floor and the engine will stabilize around 5000rpm.
  Release the clutch gradually while keeping the accelerator fully open to avoid stalling" [A6]. It is a clutch /
  rev-hold launch feature, not a closed-loop torque staging or slip controller; TC remains a separate system.
- **Telemetry:** v1.0.7 exposed TC, TC Cut, ABS, engine map and other electronics channels to shared memory [A2],
  matching the "levels + cut + intervention state" telemetry shape UnrealTour should log.
- **Implication:** ACC separates (a) per-car electronics maps, (b) a physical two-stage TC using slip + yaw
  acceleration, and (c) weather/surface-dependent ABS/tyre behaviour. UnrealTour's assist layer lacks the
  per-car map table, yaw-acceleration/slip-angle TC input and surface-dependent gain scheduling.

## 4. Forza Motorsport (2023)

The official support article returned HTTP 403 (Cloudflare); its launch list is reproduced verbatim by GamingBolt
and indexed excerpts confirm the same items on the current page [F1][S].

- **Braking tiers:** Fully Assisted (automatically brakes for corners and to avoid rear-ending cars), Partially
  Assisted (automatically brakes for corners), ABS ON (pulses brakes to prevent lock-up), ABS OFF (driver has full
  control; excessive force locks up; faster for skilled drivers) [F1].
- **Traction Control:** On — applies corrective braking to the spinning wheel and cuts power when it detects
  extreme wheel spin; Sport — allows slightly more slip before corrective braking; Off — disables all TC [F1].
  This is a hybrid brake + power-cut TC, with two intervention tiers plus off.
- **Stability Control (STM):** On — onset of oversteer triggers braking force to individual wheels; Sport — allows
  slightly more slip before corrective braking to individual wheels; Off — disable all stability control [F1].
- **Steering/other tiers:** Fully Assisted, Partially Assisted (no effect with FFB wheel), Normal (damps certain
  physical effects), Simulation (no damping or steering-speed assistance, quicker countersteer) [F1]. Throttle
  Assisted/Unassisted, shifting Automatic/Manual/Manual with Clutch, Suggested Line Full/Braking-Only/Off, and
  Pit Entry Assist/Reset to Track; no launch-control item appears in this assist list [F1].
- **Physics foundation:** Turn 10's official physics article states previous titles had one tyre contact point at
  ~60 Hz; Forza Motorsport has 8 contact points per tyre at 360 Hz so tyres find grip on kerbs/uneven surfaces,
  with Street/Performance/Race (Soft/Medium/Hard)/Drag/Wet compounds and a smoother grip fall-off at extreme tyre
  temperatures [F2].
- **Implication:** Forza's assists are global difficulty/accessibility aids layered on a high-rate multi-point
  tyre model, not per-car GT3 electronics. Its TCS combines brake intervention with power cut and its STM is
  wheel-selective braking — useful reference behaviours for UnrealTour's ESC/TCS, but its tier names should not be
  copied as a per-car electronics model.

## 5. F1 25 / Codemasters style

- **Official EA guidance (2026 Season Edition guide, 18 Sep 2026):** a solid beginner baseline is TC Medium + ABS
  On; removal order is Braking Assist and Cornering Assist first, then Dynamic Racing Line to Corners Only/Off,
  then TC Full→Medium→Off; "Medium TC offers a great balance, and many drivers remain blisteringly fast even on
  Full TC" [F1-25a]. Brake bias: forward 56-58% for heavy straight braking, rearward 52-54% for trail-braking
  rotation and rear-lock risk; move bias slightly forward as rear tyres degrade [F1-25a].
- **Official assist structure (EA Accessibility Resources):** Steering Assist turns on Braking Assist, Anti-Lock
  Brakes and Traction Control; "The higher each setting, the more assistance will be provided"; Braking Assist
  helps with braking when required; ABS ensures brakes do not lock; TC reduces traction loss on acceleration;
  simplified controls include Gearbox, Pit Assist, Pit Release Assist, ERS Assist and DRS Assist; not all assists
  are available at every difficulty [F1-25b]. Cornering Assist (2026 Season Pack) is named in EA's removal order
  [F1-25a].
- **Launch/start:** community telemetry schema and guides report TC Off/Medium/Full, ABS Off/On, and an assisted
  start/clutch assistance path where start reaction time is zero when assisted; the exact official label "Launch
  Assist" was not verified on EA's fetched pages [C3][U].
- **Relevance vs realism:** F1 assists are accessibility/difficulty aids on a spec-series car; modern F1 cars do
  not use ABS/TC as road/GT electronics, so these tiers are not authenticity models. The useful transferable
  elements are the tiered TC/ABS intervention, the braking/cornering aids removal ordering, brake-bias guidance,
  and the pit/ERS/DRS assist separation.

## 6. BeamNG.drive, rFactor 2, Automobilista 2, RaceRoom and Le Mans Ultimate

### 6.1 BeamNG.drive
- **Wheel/brake hardware:** pressure wheel is a real-time nodes/beams/triangles tyre with per-node normal force,
  friction and load sensitivity, wet/gravel/grass/ice/rumble materials, and 2000 Hz fixed 0.5 ms steps [B2][U1].
  Per-wheel brake args include an ABS-enabled flag, target slip ratio (default **0.18**), ABS pulse/vibration
  frequency (default **100 Hz**) and `brakeInputSplit`/`brakeSplitCoef`; Jbeam snippets use `enableABS`,
  `absSlipRatioTarget` (commonly ~0.2) and `absFrequency`; gameplay has Arcade/Realistic/No ABS [B1][B5][C].
- **TCS/ESC/launch:** independent `tractionControl`/`yawControl` supervisors and `absActive`/`tcsActive`/`escActive`
  flags [B5][C]. v0.19 dev blog: ESC uses yaw speed **and vehicle slip angle** without intervening in shallow
  drifts, TC models wheel slip including high-power AWD, electronic diff lock brakes a wheel, drive modes include
  ESC/TC-off and more-slip ESC settings [B3]; v0.39 notes TC ignores brake-induced slip even if misconfigured and
  improves throttle control on steep/low-grip hills [B4]. Two-Step/launch control via Powertrain radial menu with
  target RPM and brake+throttle engagement [B5][C]; closed-loop slip launch not verified [U].

### 6.2 rFactor 2 (official developer docs + Studio 397 release notes)
- **Onboard vs global aids:** separate car-fitted TC/ABS (HDV maps, per-car level count, in-car or garage,
  possibly non-disableable) from session aids; onboard maps combine with global aid levels, while global aids
  otherwise apply to all cars [R1][R4].
- **TC model (2022-2):** type 0 grip-fraction / type 1 slip-based; slip ratio or wheel spin; throttle/fuel cut;
  min RPM, min/max speed (default 5 km/h for unreliable low-speed sensing), power-cut time, gear-based cut
  multiplier; power-cut map (0-1) and slip-angle target map (optimum 6-10°, range >10° to <6°, 1-2° in rain)
  [R2]. Jan 2023 RC added three onboard maps: Onboard TC (longitudinal slip), Power Cut TC (higher = more cut),
  Slip-Angle TC (higher = less lateral slip); not all cars have all maps [R3].
- **ABS model:** single-pulse, 4-wheel and four-channel/four-sensor types; sample rate default physics (400 Hz),
  recommended 40; per-axle release/reapply pressure multipliers, min speed ~5 km/h, hold-before-release, rear
  brake map, pressure smoothing; ABS/TC LED strips up to 9 per side flash/partial on ABS/lock/slip [R2]. Jan 2023
  RC ABS "releases the brakes on an individual wheel basis" using the onboard map [R3]. 400 Hz physics / 2400 Hz
  tyres [R5][U1]; launch control not found in docs consulted [U].

### 6.3 Automobilista 2
- **Aids:** Off / Authentic / On modes; Authentic gives only real-car aids (GT ABS/TC, modern F1 none) [M7][C].
  Reiza staff: global Low/High TC binding works on all vehicles, while "Onboard XXX" bindings control only
  factory TC/ABS (same for ABS/auto-shift) [M2]. Factory TC: setup/ICM % sets slip threshold (lower = earlier,
  e.g. wet), Low/High sets cut strength [M3][M4][C]; community dry TC Low 9-12%, very low % intervenes constantly
  [M3].
- **Changelog/physics/launch:** v0.9.0.1 set default TC 10% when enabled, added Authentic TC/ABS to specific cars
  per real-life, removed redundant setup ranges [M1]; F1-season launch control holds the assigned button and
  floors the accelerator, releasing launches, TC suppresses spin and the gearbox upshifts until first brake [M5][S];
  V1.6.9/V1.7 notes revise tyre friction/elasticity/hysteresis/thermodynamics [M6].

### 6.4 RaceRoom
- **Assists:** historical manual Novice / Amateur (ABS+TC) / Get Real (none) [RR1]; current settings (community,
  matching server filters) Braking assist Off/ABS/Factory ABS/Assisted, custom 6-step ABS/TC, Stability
  Off/Low/Medium/High, server enforcement Free Choice/Forced Off/Forced Factory Default/Forced On [RR2][RR5][C];
  patch-dependent TC numbering ("6 lowest, 1 highest") [RR5].
- **Patches/features:** 24 Mar 2026 patch improved ABS behaviour/signaling, reduced Hypercar TC influence, added
  cluster ABS/TC activity [RR3][S]; NXT Gen Cup has official-rulebook Push-to-Pass + launch mode via wheel button
  [RR4][S]; launch control and next/prev TC/ABS bindings [C5]; manual rolling starts [RR4][S]; 400 Hz fixed
  physics/polygon contact/FFB [U1].

### 6.5 Le Mans Ultimate
- **TC:** onboard, not a driver aid; official guide lists Traction Control (slip before cut), Power Cut (amount
  cut) and Slip Angle (lateral slip target), adjustable in garage and on-track electronics menu [L1]. Community
  values 0-8, higher = more/earlier intervention [L6][C].
- **ABS:** June 2025 official refinement moved from monotonic 1 (least) to 10 (most) to behaviour maps "to dial
  out particular behaviours", with a per-setting diagram [L2][S]; secondary groups 1-3 vs 7-9 by front/rear
  activation balance, trading rear-lock/oversteer vs front-lock/understeer [L4][C]; known-issues warns ABS changed
  and highest in-car TC can significantly affect top speed [L3].
- **Brake bias/migration, surface, launch:** Hypercars add Brake Migration (moves bias with pedal travel, 0-2.5 in
  0.5 steps; 54:46 + 2.0F → 56:44 at full travel) [L5][C/S]; LMGT3 ABS haptics on wheel [L6][C]; Real Road rubber,
  road/ambient temperature, no tyre warmers except Le Mans [L3]; LMGT3 starts use rolling/pit limiter, no
  dedicated launch-control assist found [L7][U]; pMotor/400 Hz physics from rF2 [U1].

## 7. Physics and control literature

- **Wheel dynamics and slip.** `I_w dω/dt = T_drive − T_brake − F_x R` with independent wheel angular speed ω,
  slip ratio `κ = (ωR − v_x)/max(|v_x|, ε)` (braking/driving sign convention) and slip angle for the lateral
  channel [T1][T2]. Controllers need per-wheel ω, longitudinal/lateral slip and load, not only vehicle-level force.
- **ABS slip control.** MathWorks defines slip 0 at free rolling, 1 at lock, uses an empirical μ-slip curve and
  notes a desirable slip of ~0.2 near the μ peak [T3]. The optimum is tyre/surface-dependent; the IEEE Access
  survey reviews slip-control design strategies [T4], and observer-based sliding mode with extremum seeking
  adapts slip targets on split-μ [T17]. A fixed target (e.g. UnrealTour's 0.10) is a calibration choice.
- **Hydraulic valve/pump actuation.** Caliper pressure dynamics under inlet/outlet digital valves and motor pump
  include fluid bulk-modulus variation and second-order valve gains, validated on HIL [T5]. A 2024 study notes
  hydraulic ABS pump-valve limits slip-ratio regulation (pump back-pressure jitter, poor valve controllability),
  motivating distributed electrohydraulic brake-by-wire with finite-time prescribed-performance control [T6].
- **EBD.** The original EBD paper describes an ABS sub-function controlling rear-wheel adhesion utilisation to
  approximate ideal brake-force distribution in partial braking, using ABS components and reducing hydraulic
  proportioning-valve load while optimising adhesion, stability, wear, thermal stress and pedal force [T7].
  UnrealTour EBD similarly follows front tyre capacity share within 0.55-0.76 [U1][U2].
- **Traction control.** F1 TC research uses an adaptive feed-forward torque limit driven by the feedback
  controller's torque-reduction behaviour to restrict demand before slip, combined with feedback [T8]. The EV
  survey covers wheel-slip TC/ABS with individually controlled motors and estimators [T9]; rFactor 2 exposes
  slip target, power-cut map, gear multiplier, min/max speed and slip-angle target [R2][R3]. This matches
  UnrealTour's `TourDrivetrain` reference (feed-forward + PI + per-wheel cut) more than `TourAssists` TC [U2].
- **ESC and yaw stability.** Bosch VDC/ESP derives desired motion from steering, accelerator and brake pressure,
  actual motion from yaw rate and lateral acceleration, and regulates engine torque plus individual wheel brake
  pressures using traction-control components [T10][T11]. ESP experience identifies vehicle slip angle as crucial
  to manoeuvrability, with the yaw moment generated by individual-wheel slip control [T10]; Rajamani &
  Piyabongkarn integrate yaw stability with rollover prevention [T12]. This supports lateral-g, slip-angle and
  steer-rate terms plus ABS-aware wheel selection in UnrealTour ESC.
- **Torque vectoring / multi-motor EVs.** The EV survey covers individual-motor slip/yaw architectures [T9];
  recent work covers coordinated TV + direct yaw control via Kalman-filter allocation for a four-in-wheel-motor
  EV [T13], rule-based front-rear TV with multiple motors and disconnect clutches [T14], and energy-efficient
  straight-line TV optimisation [T15]. Allocation must respect motor torque/speed, tyre friction and energy, and
  yaw-moment requests should share one budget with ESC/ABS rather than adding on the same wheels.
- **Launch control.** Formula Student EV launch-control modelling covers staged launch [T16]; sims vary from
  clutch/rev-hold (ACC [A6]) and held-button launch (AMS2 [M5]) to slip-target TC at launch (UnrealTour fallback).
  A race-usable launch controller needs a target slip/stage, abort criteria and repeatability, not only a scalar.
- **Mixed-surface μ and split-μ.** Vehicle/road-condition estimation reviews cover friction estimation [T18];
  split-μ ABS/TC is active research [T17]. Step 2 per-wheel surface fractions can feed μ scale and EBD/ABS/ESC
  targets directly.
- **Sensors, latency and noise.** ABS wheel-speed signals are noisy and require filtering for angular
  acceleration and reference speed, with time-varying noise characteristics [T19]; adaptive line-enhancer
  filtering improves wheel-speed sensor response [T20]. UnrealTour should model or filter wheel speeds/slip
  (low-pass tau, min-speed validity, quantisation/LSB, latency) rather than assuming perfect instantaneous slip.
- **Handbooks:** Bosch Automotive Handbook covers ABS/TCS/ESP fundamentals [T21]; Rajamani and Pacejka provide
  the standard vehicle/tyre dynamics framework [T1][T2].

## 8. Comparison tables

### 8.1 Levels/modes and per-wheel vs global control

| Platform | ABS | TCS | ESC/STM | TV / EBD / diff | Launch | Control granularity |
|---|---|---|---|---|---|---|
| **GT7** | Default (grip reserved for steering) / Weak / Off [G1] | 0-5 (off-5, community [C2]); higher = less spin, slower exit [G1] | ASM On/Off; brakes inside-rear (understeer) / outside-front (oversteer) [G2] | Not detailed publicly [U] | No launch setting found [G1][U] | Global assists; ASM uses single-wheel brake [G2] |
| **iRacing GT3** | Per-car map; Aston 0-11 (baseline 3, 1-6 dry, 7-11 wet); Porsche 0-11 (10=11, baseline 4) [I1][I2] | Per-car map; Aston 0-11 dry/wet bands; Ferrari 1 off, 2-12 increasing [I1][I3] | Not a driver aid on GT3 [U] | Diff preload/friction faces; EBD not driver-facing [I1][U] | Not a driver aid in GT3 [U] | Per-car onboard maps; in-car F8/hotkeys [I5] |
| **ACC** | Per-car ABS levels; level interacts with weather/track [A1][C1] | TC1 (+TC2 on some cars); two-step ignition retard→cut; yaw-acceleration logic [A2] | Not exposed as a driver aid (GT3 TC/ABS focus) [U] | EBD/brake bias; TC2 cut strength; per-car ECU map [C1] | Clutch rev-hold ~5000 rpm, release gradually [A6] | Per-car electronics; MFD/buttons in-car [C1] |
| **Forza Motorsport** | ABS ON (pulsing) / ABS OFF; plus Assisted braking tiers [F1] | On / Sport / Off; corrective braking to spinning wheel + power cut [F1] | On / Sport / Off; individual-wheel braking on oversteer [F1] | Diff/EBD tuning not in official assist list [U] | Not in official assist list [F1] | Global assist tiers (accessibility/difficulty) [F1] |
| **F1 25** | ABS On/Off; Steering Assist turns ABS/TC/Braking Assist on [F1-25b] | Off / Medium / Full; Medium baseline, Full→Medium→Off progression [F1-25a][C3] | No driver-facing ESC tier found (F1 car) [U] | Brake bias 56-58% front / 52-54% rear guidance; ERS/DRS assists [F1-25a][F1-25b] | Start/clutch assist reported (community) [C3][U] | Global difficulty/accessibility assists; pit/ERS/DRS assists [F1-25b] |
| **BeamNG** | Per-wheel ABS flag, target slip 0.18, 100 Hz pulse; Arcade/Realistic/None modes [B1][B5] | Supervisor `tractionControl`; ignores brake-induced slip [B4][B5] | Yaw + slip-angle ESC; drive modes allow more slip/off [B3] | Electronic diff lock by braking a wheel; drive-mode ESC/TC off [B3] | Two-step/launch control via radial menu, RPM target [B5][C] | Vehicle-level or per-wheel abs/TC/ESC supervisors [B5] |
| **rFactor 2** | 4-channel/4-sensor, per-axle pressure multipliers, sample rate, min speed, hold-before-release; onboard maps or global aid [R1][R2][R3] | Slip-ratio/spin or grip-fraction; throttle/fuel cut; power-cut and slip-angle maps; min/max speed [R2][R3] | Global stability-control aid (session level) [R4][C4] | Brake bias; per-axle ABS rear map; diff/TC2 not single map [R1][R2] | Not found in docs consulted [U] | Per-car onboard maps + global aids; cockpit TCMap/ABSMap [R1][R2] |
| **AMS2** | Off/Auth/On modes; onboard ABS bindings; Low/High/Off global aid [M2][M7] | Setup/ICM % = slip threshold; Low/High = cut strength; onboard TC bindings [M2][M3] | Global Stability Control aid (Off/Low/High per community) [M7][M3] | Not detailed in fetched sources [U] | Held launch button + TC on cars fitted [M5] | Global aids + per-car onboard bindings; setup % [M2][M3] |
| **RaceRoom** | Off/ABS/Factory ABS/Assisted; custom 6 levels; server enforcement [RR2][RR5] | Off/On/Factory TC; custom 6 levels; server enforcement [RR2][RR5] | Off/Low/Medium/High; server enforcement [RR2][RR5] | Launch mode on NXT Gen Cup; diff/EBD not detailed [RR4][U] | Launch control binding; car-specific launch mode [RR4][C5] | Global assists with factory override; per-car electronics [RR2][RR5] |
| **LMU** | LMGT3 ABS map (June 2025 non-monotonic refinement; front/rear behaviour bands) [L2][L4] | Onboard TC + Power Cut + Slip Angle (three controls) [L1][L6] | Not a driver-facing aid; TC includes lateral slip-angle target [L1] | Hypercar Brake Migration 0-2.5; brake bias; diff/ARB [L5] | Rolling start/pit limiter; no launch-control assist found [L7][U] | Per-car onboard electronics menu + garage [L1] |
| **UnrealTour (current)** | Slip-target ABS 0.10, high-speed reduction, apply/release rates, EBD front share 0.55-0.76; ABS-off cannot sustain lock-up [U1][U2] | Proportional-only per-wheel cut → collapsed to global `MaxCut`; target 0.11, max 0.60, no PI/feed-forward [U2] | Yaw-rate + sideslip feedback; fixed front/rear brake delta split; drive cut ≤35%; deadbands [U2] | `TourDrivetrain` has TV/LSD/TC+PI/launch but production `TourUltra::Step` does not call it; yaw request logged only [U2] | Neutral ramp (initial scale 1.0) + slip cut; abort >0.45 for 0.15 s [U2] | One global `FConfig` mode preset; assists opt-in only via `bAssists` [U2] |

### 8.2 Physics/DOF, wet/surface, HUD/feedback, tuning

| Platform | Physical wheel/tyre DOF and sensors | Wet/surface adaptation | HUD/FFB feedback | Tuning/telemetry exposure |
|---|---|---|---|---|
| **GT7** | Not disclosed; contact/assists not public [U]; ABS updates target slip-ratio control [G4] | ABS/TCS retuned in updates; no public surface table [G1][G4] | In-game HUD gauge clusters; no per-assist level HUD detail verified [U] | Assist presets + TCS MFD; no telemetry APIs found |
| **iRacing GT3** | iRacing tyre model 360 Hz force eval, physical carcass patch; assists not detailed [U1] | Dry/wet ranges 1-6 / 7-11 for ABS/TC [I1] | Dash TC Slip/ABS/pressure colour; brake lock-up lights; F8 black box [I1][I3][I5] | Per-car maps; in-car adjustments; telemetry via SDK |
| **ACC** | 400 Hz component/physics; 17 cm contact detection at 250 km/h [A4][U1]; TC uses yaw acceleration [A2] | ABS level affects distance by weather/track; wet kerbs/rubbered line very slippery; dynamic combined grip [A1][A4] | MFD/dash electronics channels in shared memory [A2]; FFB wheel detail [U] | TC1/TC2/ABS/ECU map/brake bias in setup + in-car [C1]; shared-memory electronics channels [A2] |
| **Forza Motorsport** | 8 contact points/tyre at 360 Hz; compounds include Wet [F2]; assist internals undisclosed [U] | Wet compound, tyre heat falloff; assist wet-specific calibration not documented [F2][U] | Game HUD/telemetry; TCS/STM visibility not detailed [U] | Global assist tiers only; no per-car levels [F1] |
| **F1 25** | No public wheel-spin/ABS physics detail [U] | Wet tyres/weather [U]; assist tiers independent | HUD assists; TC/ABS telemetry packets [C3] | Assists + setups; brake bias, ERS/DRS/pit assists [F1-25a][F1-25b] |
| **BeamNG** | Pressure wheel nodes/beams/triangles; 2000 Hz fixed steps [B2][U1]; per-wheel slip/flags [B5] | Per-node static/sliding friction, load sensitivity, wet asphalt [B2]; ESC/TC drive modes [B3] | Dashboard/electrics flags; community hint dots [B5][C] | Vehicle config + Lua/Electrics; tyre/brake tuning per wheel [B1] |
| **rFactor 2** | 400 Hz physics / 2400 Hz tyres [R5]; four-channel four-sensor ABS; sample rate/smoothing/min speed [R2] | TC slip-angle map range lowers target in rain (1-2° vs 6-10°) [R2] | ABS/TC LED strips (9 per side) flash/partial on slip/lock [R2][R3] | HDV onboard maps, cockpit TCMap/ABSMap, session aids [R1][R2] |
| **AMS2** | 720 Hz physics/controller [U1]; tyre thermal/mechanical updates V1.6.9/V1.7 [M6] | Tyre/weather model updates; TC setup % used as wet/dry threshold [M3][M6] | HUD messages for aid changes (community) [C4] | Global aids + per-car onboard TC/ABS bindings; setup %/ICM [M2][M3] |
| **RaceRoom** | 400 Hz fixed physics; polygon contact [U1]; assist actuation not detailed [U] | Wet/tyre effects in physics; ABS/TC patches ongoing [RR3] | Instrument cluster ABS/TC activity [RR3] | Gameplay assists + server filters + per-car electronics (factory) [RR2][RR5] |
| **LMU** | pMotor/400 Hz from rF2 [U1]; ABS haptic on wheel [L6] | Real Road rubber, road/ambient temp, no tyre warmers except Le Mans [L3] | ABS haptic FFB; in-car electronics display [L6][L1] | TC three controls, ABS map, brake bias/migration, ARB [L1][L5] |
| **UnrealTour (current)** | Force-request tyre with estimated `RelaxKappa`; no production wheel-spin DOF/lock-up sustained; EBD/ABS feed-forward [U1][U2]; Step 2 footprint/surface fractions available | Wet/gravel/grass/kerb surface modules exist; active path mixed-surface blending deferred; ABS has speed/lateral slip adaptation but no wet-specific level mode [U1][U2] | `TourDisplay` draws `ABS`/`ASSIST` flags; telemetry logs cut/yaw/launch and brake ABS/EBD channels [U2] | One `FConfig` mode preset + factory calibration; no in-race level switching or per-car map UI [U2] |

## 9. UnrealTour current assist/braking implementation (verified from source and program docs)

- **Wiring/inputs:** `TourUltra::Step` calls `TourAssists::Step` when `VS.bAssists`, feeding speed, steer, yaw
  rate, sideslip, throttle, brake, `Dt`, and a per-wheel slip proxy `sqrt(RelaxKappa² + (α/α_peak · κ_peak)²)`
  plus `LoadN·1.2` grip and `bDrivenWheel=true` for all four wheels [U2]. `Step` does not use `WheelGripN`; the
  proxy is estimated combined slip, not measured wheel-slip ratio.
- **Production TC:** proportional cut `clamp(TcLevel·Excess·TcMaxCut, 0, TcMaxCut)` with slew; ProductionGT uses
  level 0.25, target slip 0.11, slew 12/5 per s, max cut 0.60 [U2]. `DriveCut[4]` is collapsed to `MaxCut` and
  applied as one multiplier on the single drive demand, so no wheel-selective torque cut reaches the wheels.
- **Production ESC:** first-order yaw filter (tau 0.04 s), bicycle-model yaw target `V·tanδ/(L + K·V²)` with
  K=0.0022, wheelbase 3.0 m, track 1.70 m; moment = EscLevel × (900 Nm/(rad/s)·yaw excess sign + 1800 Nm/rad·
  sideslip·clamped excess), bounded ±900 Nm; yaw deadband 0.02 rad/s, sideslip threshold 0.075 rad (~4.3°), min
  speed 8 m/s; fixed front/rear brake split 55/45, per-wheel delta bound `EscMaxYawMomentNm·0.35`; oversteer
  trims drive torque up to 35% [U2]. No lateral-g, steer-rate, ABS interaction or wheel-selection optimisation.
- **Production launch:** ProductionGT `LaunchInitialScale=1.0`, ramp 0.5 s, abort slip 0.45 for 0.15 s, end speed
  28 m/s; arming needs throttle >0.9, brake <0.05 and speed <1 m/s [U2]. With initial scale 1.0, only the TC slip
  cut above target 0.11 acts; there is no staged torque reduction.
- **Braking stack:** `TourBrakeController` has pedal shaping, emergency brake assist (raw pedal ≥0.72 with rapid
  rise), per-wheel slip-target ABS (target 0.10, speed reduction 0.008 by 90 m/s, low/high slip 0.088/0.135, min
  speed 2 m/s, apply/release rates, duty/cycles, ABS-off threshold mode), EBD front share following front tyre
  capacity clamped 0.55-0.76, ESC delta input, handbrake and regen blend [U1][U2]. Known limit: the active
  force-request path caps brake force at tyre capacity, so ABS-off cannot sustain lock-up; ABS uses estimated
  `RelaxKappa` [U1].
- **Drivetrain/TV:** `TourDrivetrain` has feed-forward + PI + per-wheel-cut TC, repeatable launch with abort,
  differential modes and yaw-moment vectoring (`YawMomentRequestNm × VectorLevel`) plus `FAssistHandshake`, but
  production `TourUltra::Step` does not call `TourDrivetrain::Step`; `AssistEscYawMomentNm` is telemetry-only
  (ESC brake deltas route, drive cut is global) [U2]. Motor TV is not active in the produced force path [U1].
- **HUD/telemetry:** logs include assist TC/drive cut, ESC yaw moment, launch scale and active flags, plus brake
  ABS/EBD/regen/ESC channels; `TourDisplay` draws `ABS` and `ASSIST` [U2]. Missing: level/mode readout, per-wheel
  ABS/TC/ESC state, dash LED severity and quick in-race switching.

## 10. Gap-priority recommendation for UnrealTour Step 3 (mapped to owner gap list)

Owner gap list: **A** physics/architecture, **B** control/calibration, **C** UX/tuning, **D** testing/evidence.
Dependencies from the program queue: mixed-surface blending is Step 3; wheel-spin/regen/ABS ordering is Step 4;
full drivetrain/diff/TC/launch production integration is Step 7 [U1 ProgramPlan §3]. Ordering below respects those
dependencies and separates what can be fixed now from what must wait.

| Priority | Gap | Recommendation | Cat. | Evidence / dependency |
|---|---|---|---|---|
| **P0-1** | Slip semantics are not physical | Split inputs into measured/estimated `WheelOmega`, longitudinal slip ratio, slip angle, load, lateral utilisation and per-wheel surface μ scale; stop using one combined-slip proxy for both ABS and TC. Keep the proxy only as fallback. Add an explicit sensor model (low-pass tau, min-speed validity, latency/quantisation, optional noise) so controller tests can reproduce real signal quality. | A/B | §5, §6, §7; rF2 sensor limits/sample rate [R2], ABS filter literature [T19][T20]; depends on Step 4 wheel DOF for true ω, but interface + filter can be added now |
| **P0-2** | TC cut not delivered per wheel; proportional only | Replace proportional `TourAssists` TC with the existing `TourDrivetrain`-style feed-forward + PI + per-wheel cut (slip target, slip-angle target, power-cut ceiling, min speed, gear/axle awareness, slew); deliver per-wheel `DriveCut[4]` through the active drive allocation instead of collapsing to `MaxCut`. Add per-mode/per-car levels (see P1-1). | A/B/C | §2, §6.2, §7 [T8][T9], rF2 maps [R2][R3], ACC two-stage/yaw logic [A2]; `TourDrivetrain.cpp` already has reference logic [U2] |
| **P0-3** | Brake arbitration not explicit | Define and test a documented priority/budget for per-wheel brake torque: ABS release > EBD share > ESC/TV brake delta > handbrake > regen blend, with per-wheel tyre capacity and surface μ; verify no double-counting or hidden clamping when ABS+EBD+ESC+regen act together. Add ABS-off lock-up capability only with Step 4 wheel DOF (document current cap now). | A/B/D | §3, §6.2, §7 [T7], BrakingResults limits [U1]; test matrix |
| **P0-4** | Torque vectoring is paper-only in active path | Wire `YawMomentRequestNm` into the production drive allocation (or explicitly zero/document it): allocate yaw moment across left/right motors respecting motor torque/speed and tyre friction ellipse; share a single yaw-moment budget between drive TV and brake ESC so they do not fight. Reuse `TourDrivetrain` allocation or port the bias logic into `UltraDrive`; log per-wheel drive-TV torque. | A/B/D | §6.3/§7 [T9][T13][T14][T15]; `TourDrivetrain.cpp` vs `UltraDrive.cpp` [U2] |
| **P1-1** | One global mode preset | Add per-car/per-package level tables with explicit direction, off position, baseline and dry/wet bands (e.g. GT3 ABS/TC 0-11 analog, race/road/wet presets); allow `Off` to return exactly unassisted outputs. Keep wet levels conservative. | B/C | iRacing per-car maps [I1][I2][I4], ACC per-car electronics [C1], LMU three TC controls [L1], GT7/Forza tier patterns [G1][F1] |
| **P1-2** | ABS lacks actuation/surface dynamics | Add first-order hydraulic pressure/lag state and per-axle release/reapply, ABS sample-rate behavior and hold-before-release as controller parameters (mirroring rF2), plus slip target scheduling by speed, lateral use and surface μ (and gentle high-speed reduction). Add wet/low-μ targets and test locked-wheel prevention vs stopping distance trade. | A/B | rF2 ABS model [R2], caliper pressure model [T5], slip-control survey [T4], split-μ adaptive target [T17], ACC weather/ABS interaction [A1] |
| **P1-3** | ESC sensor/control set is narrow | Extend ESC inputs with lateral acceleration, steer rate/intent and (when available) per-wheel slip/ABS state; add a simple wheel-selection rule (brake inside rear on understeer, outside front on oversteer as in GT7 ASM [G2]; individual-wheel braking as in Forza STM [F1]) and mode tiers. Keep deadbands/anti-windup, add lateral-g/steer-rate terms and ABS priority so ESC never fights ABS release. | B/D | §7 Bosch VDC/ESP [T10][T11], GT7 ASM [G2], Forza STM [F1]; current ESC [U2] |
| **P1-4** | Launch control is effectively neutral | Implement staged launch (initial torque scale, ramp, slip target, abort timer/slip threshold, end speed, repeatability); make `ProductionGT` launch meaningful or explicitly document it as off; add wet/low-μ abort tuning and telemetry. | B/C/D | ACC launch [A6], AMS2 launch [M5], RaceRoom launch mode [RR4], launch literature [T16]; current neutral ramp [U2] |
| **P1-5** | Wet/surface gain scheduling missing | Map Step 2 per-wheel surface fractions/wetness into ABS/TC/ESC targets and EBD/ESC thresholds; expose dry/wet calibration tables rather than only a wet preset; verify under 100-0/200-0, AutoDrive and split-μ. | A/B/D | §0.8, §3, §6; Step 2 surface fractions [U1]; rF2 rain slip-angle [R2], ACC wet kerb/rubbered line [A1] |
| **P2-1** | HUD/telemetry UX gaps | Add HUD/dash assist state: level/mode, per-wheel ABS/TC/ESC active+duty, slip vs target, intervention cause; ABS/TC LED-style severity and audio/FFB cues (ABS pulse, TC cut, ESC brake) following rF2/BeamNG/LMU; quick level switching and documented off-state. | C | §0.10, §2, §6; current `TourDisplay`/telemetry [U2] |
| **P2-2** | Tuning discoverability | Expose level tables/presets in settings/calibration guide with safe ranges, per-car/package defaults, rollback flags and a clear "Off = unassisted" contract; add assist telemetry columns to current captures and update owner acceptance protocol. | C/D | `ForMode` presets [U2], iRacing/ACC/LMU in-car controls [I5][C1][L1] |
| **P3-1** | Evidence matrix missing | Add automated tests: per-assist level sweep; 100-0/200-0/300-100 stop distance and wheel lock; split-μ (1.2/0.45 swapped sides); wet/low-μ; launch 0-100 repeatability; steer-under-braking residual yaw; ESC sideslip/double-lane-change; ABS-off lock-up (after Step 4); 30-240 Hz and determinism digests; exact Off-mode equality; regen/force identities. Capture per-level telemetry and owner feel results. | D | §7; existing tests/telemetry conventions [U1][U2] |
| **Defer** | Full wheel-spin DOF/thermal/μ-observer; multi-motor TV optimisation; per-car fidelity for every GT3 | Define interfaces now (slip source, pressure state, μ scale, sensor latency); defer full wheel/brake/thermal to Step 4/6, full TV allocation to Step 7, and per-car tables to one GT3 reference + road/wet presets until core gates pass. | A/B/C | ProgramPlan Steps 4/6/7 [U1]; TV literature [T13][T14][T15]; iRacing per-car divergence [I1][I2][I4] |

**Recommended first slice:** P0-1 (slip/sensor interface), P0-2 (feed-forward + PI + per-wheel TC cut via active
allocation), P0-3 (brake arbitration contract + tests), P0-4 (make TV real or explicitly zero) and P1-4 (make
launch meaningful or explicitly off), then P1-1/P1-2/P1-3/P1-5. This does **not** rewrite the tyre/contact solver;
it makes existing assist signals physical, routes per-wheel interventions and builds the test matrix for levels.

## 11. Source access limits and open questions

- **Blocked/JS/PDF sources:** Forza support (403; indexed excerpts + GamingBolt verbatim 2023 list) [F1]; GT7
  manual/Apex/updates (JS; indexed official excerpts) [G1-G4]; iRacing car PDFs (indexed + BrakingLab/RaceData
  quotes) [I1-I3]; BeamNG docs/dev blog (timeout; indexed excerpts + Step 2 fetched docs) [B1-B4]; LMU help
  centre (403; indexed official excerpts + community guides) [L1-L7]; ACC v1.8 blog (500; indexed excerpt + Steam
  changelog) [A4][A5]; rFactor 2 developer docs fetched directly [R1-R3].
- **Undisclosed:** GT7 contact/assist algorithms/surface maps; Forza assist internals and EBD/diff mapping; F1 25
  exact launch/start assist naming/internals; RaceRoom and iRacing internal assist controllers; AMS2 EBD/TV
  details; LMU dedicated launch control (none found) [U].
- **Community-only claims:** GT7 TCS 0-5/MFD; Mercedes TC inverted numbering; ACC TC1=threshold/TC2=cut; BeamNG
  ABS gameplay modes/two-step launch; LMU ABS 1-3/7-9 interpretation; RaceRoom 6-level/stability descriptions;
  AMS2 TC %/Low-High semantics [C].
- **Open questions for the design step:** (1) per-car level tables now or after wheel DOF; (2) slip-target
  schedule for peak κ = 0.10 and surface μ; (3) whether production `TourUltra::Step` calls `TourDrivetrain::Step`
  in Step 3 or Step 7 (double-allocation risk); (4) minimal pressure state for credible ABS at 960 Hz; (5) how
  ESC/ABS/TV share one moment/torque budget; (6) where assist level switching lives (`TourAssistConfig`/UI/flags).

## 12. References

### Games and official documentation
- [G1] Polyphony Digital, "Gran Turismo 7 Online Manual — Assistance Settings", https://www.gran-turismo.com/ie/gt7/manual/drivingoption/03 (indexed official excerpt; JS page) [S] — ABS Default/Weak/Off + steering grip allocation; TCS; ASM On/Off; Countersteering Weak/Strong.
- [G2] Polyphony Digital, "Beyond the Apex — Using Driving Assistance Settings 1/2", https://eu.gran-turismo.com/us/gt7/apex/how_to_get_started/using_driver_assistance/01 and https://www.gran-turismo.com/nz/gt7/apex/how_to_get_started/using_driver_assistance/02 [S indexed] — ASM inside-rear/outside-front brake mechanism.
- [G3] Polyphony Digital, "Car Physics Simulation Model and Assist Settings Changes Notice (Update 1.31)", https://www.gran-turismo.com/nz/gt7/news/00_1462138.html [S indexed] — preset defaults, TCS/ABS control adjustments. [G4] GT7 Update Notices 1.49 https://www.gran-turismo.com/nz/gt7/news/00_3114934.html, 1.55 https://eu.gran-turismo.com/nz/gt7/news/00_3399040.html, 1.71 https://www.gran-turismo.com/au/gt7/news/00_3638095.html [S indexed] — TCS intervention optimised, ABS slip-ratio/cornering-brake adjustments.
- [C2] Shiftpointguide / Gaming Pedia / community GT7 guides [C] — TCS 0-5 range, MFD adjustment, assist guidance.
- [I1] iRacing official PDF "Aston Martin Vantage GT3 EVO" (Jan 2026), https://s100.iracing.com/wp-content/uploads/2026/01/Aston-Martin-GT3-Evo-V1.pdf, via https://www.brakinglab.com/en/iracing-planner/cars/iracing-car-206 and https://www.racedata.ai/blogposts/do-gt3-cars-have-abs-traction-control [S] — ABS/TC 0-11, dry/wet bands (1-6/7-11), baseline 3, distance/exit trade-offs, dash layout.
- [I2] iRacing official PDF "Porsche 911 GT3 R — Advanced Setup Options", http://s100.iracing.com/wp-content/uploads/2023/10/UM-Porsche-911-GT3-R.pdf [S] — ABS 1 least/10 most (10=11)/0 off, baseline 4, lock-up vs distance trade.
- [I3] iRacing official PDF "Ferrari 296 GT3", http://s100.iracing.com/wp-content/uploads/2024/06/Ferrari-296-GT3-V4.pdf [S] — 12 TC positions (1 off, 2 least, 12 most), TC1/TC2 dash controls (TC3 inoperable), brake lock-up lights, map brake-bias/TC/ABS controls.
- [I4] Brook Raceworks, "Mercedes-AMG GT3 Evo iRacing Setup Guide", https://brookraceworks.com/mercedes-amg-gt3-evo-iracing-setup-guide-complete-tuning-guide-for-gt3-racing/ [C] — 12 TC positions, 1 highest→11 least, 12 off, baseline 8.
- [I5] iRacing Support, "Black Box Screen Information and Controls", https://support.iracing.com/support/solutions/articles/31000167257 and "Customizing Sim Hot-Key Combinations", https://iracing.freshdesk.com/support/solutions/articles/31000133517 [P] — F8 in-car adjustments, hotkeys.
- [A1] Kunos/505 Games, "Assetto Corsa Competizione Launches Today On Steam — v1.0.0 Changelog", 29 May 2019, https://store.steampowered.com/news/posts/?appids=805550&enddate=1562936764 [P] — ABS logic/weather/track, wet kerbs/rubbered line, wet grip.
- [A2] Kunos/505 Games, "Assetto Corsa Competizione v1.0.7 update OUT NOW!", 9 Aug 2019, https://store.steampowered.com/news/posts/?feed=steam_community_announcements&appids=805550&enddate=1568729478 [P] — two-step ignition timing→cut TC, yaw-acceleration gyroscope logic, electronics telemetry channels.
- [A3] Kunos/505 Games, "Assetto Corsa Competizione v1.0.8 update OUT NOW!", 16 Sep 2019, same Steam news list [P] — wet water-film aero, brake bias continuous MFD, 650S TC fix.
- [A4] Aristotelis (Kunos), "ACC Blog — Assetto Corsa Competizione v1.8 dev blog", 24 Nov 2021, https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/ [S indexed; direct fetch 500] — dynamic combined grip vs surface/wetness, wet surface sim, 400 Hz/17 cm via Step 2 citation.
- [A5] Kunos/505 Games, "Assetto Corsa Competizione v1.9.0 update and 2023 GTWC DLC are OUT NOW!", 19 Apr 2023, https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-9-0-update-and-2023-gtwc-dlc-are-out-now.72754/ (also Steam news app 805550, enddate 1682413272) [S/P indexed official] — improved electronics logic (TC1, TC2, ABS); tyre model/flex/footprint; pressure/temperature ranges.
- [A6] Kunos, ACC v0.5.0 Changelog (Steam), https://store.steampowered.com/news/posts?appids=805550&enddate=1547729971 [P/S indexed] — launch control all cars, manual clutch ~5000 rpm rev-hold.
- [C1] PitLaneCoach ACC Setup Doctor, https://pitlanecoach.com/en/setup and community setup guides [C] — TC1/TC2/ABS/ECU map/brake bias locations and adjustment.
- [C6] Community ACC TC1/TC2 explanations (Superchicane/RaceData/Steam discussions) [C] — TC1 threshold / TC2 cut-strength simplification; per-car differences.
- [F1] Forza Support, "Forza Motorsport Accessibility Support", https://support.forza.net/hc/en-us/articles/46524064744851-Forza-Motorsport-Accessibility-Support (HTTP 403; indexed excerpts + verbatim 2023 launch list at https://gamingbolt.com/forza-motorsports-accessibility-features-have-been-revealed) [S] — Braking tiers, TCS On/Sport/Off, STM On/Sport/Off, Steering tiers, Pit/Restart assists; no launch-control item.
- [F2] Chris Esaki (Turn 10), "Forza Motorsport's New AI and Physics Make Every Race Competitive", 17 Jul 2023, https://forza.net/news/forza-motorsport-drivatars-tire-physics [P] — 8 contact points/tyre at 360 Hz, compounds incl. Wet, tyre heat fall-off.
- [F1-25a] EA, "F1 25: 2026 Season Edition Master Setup, Assists & Track Guide", 18 Sep 2026, https://www.ea.com/games/f1/f1-25/news/f1-25-2026-season-edition-tips-and-tricks [P] — TC Medium + ABS On baseline, removal order, brake bias guidance.
- [F1-25b] EA, "F1 25 Accessibility Resources", https://www.ea.com/able/resources/f1-25 [P] — Steering Assist enables Braking Assist/ABS/TC, Braking Assist, ABS, TC, simplified controls (Gearbox/Pit/Pit Release/ERS/DRS).
- [C3] F1 25 telemetry schema / community guides [C] — TC 0/1/2, ABS 0/1, assisted-start reaction time zero, start/clutch assist naming.
- [B1] BeamNG Documentation, "Rotators — Brakes arguments", https://www.docs.beamng.com/modding/vehicle/sections/rotators/ [S indexed; fetch timeout] — ABS-enabled flag, target slip default 0.18, ABS vibration frequency default 100 Hz, `brakeInputSplit`/`brakeSplitCoef`; community Jbeam uses `enableABS`/`absSlipRatioTarget`/`absFrequency` [B5].
- [B2] BeamNG Documentation, "Pressure Wheels", https://www.docs.beamng.com/modding/vehicle/sections/wheels/ [S indexed; Step 2 [B1] fetched] — nodes/beams/triangles physical tyre, per-node normal/friction/load sensitivity, ground materials.
- [B3] BeamNG, "La Vie à Toute Vitesse — BeamNG.drive v0.19" dev blog, https://www.beamng.com/game/news/patch/beamng-drive-v0-19/ [S indexed; timeout] — driving dynamics, ESC yaw+slip angle, TC wheel slip, electronic diff lock, drive modes.
- [B4] BeamNG, "BeamNG.drive v0.39 Release Notes", https://www.beamng.com/game/news/patch/beamng-drive-v0-39/ [S indexed] — TC ignores brake-induced wheel slip; low-grip/steep-hill TC throttle control.
- [B5] BeamNG community discussions and telemetry readers (ABS modes, electrics flags, Two-Step launch) [C] — Arcade/Realistic/No ABS, `absActive`/`tcsActive`/`escActive`, Two-Step radial menu.
- [R1] Studio 397, "Using the new TC and ABS options", https://docs.studio-397.com/display/DG/Using+the+new+TC+and+ABS+options [P] — onboard vs aids, HDV TC/ABS maps, TCMap/ABSMap.
- [R2] Studio 397, "Using the new Traction Control and Anti-Lock Brake system" (2022-2), https://docs.studio-397.com/pages/viewpage.action?pageId=86638599 [P] — TC slip/spin, cut method, min/max speed, power-cut/slip-angle maps, four-channel four-sensor ABS, sample rate, pressure multipliers, smoothing, LED strips.
- [R3] Studio 397, "October Release Candidate Now Available" (17 Oct 2022) https://www.studio-397.com/2022/10/october-release-candidate-now-available/ and "January 2023 Release Candidate" (20 Jan 2023) https://www.studio-397.com/2023/01/january-2023-release-candidate-now-available/ [P] — three onboard TC maps, individual-wheel ABS release, dash ABS/TC lights.
- [R4] Studio 397, "Introducing the Endurance Pack!" (2018), https://www.studio-397.com/2018/06/endurance-pack/ [P] — global aids vs onboard TC combination.
- [R5] Studio 397, "Roadmap Update July 2019", https://www.studio-397.com/2019/07/roadmap-update-july-2019/ [P] — 400 Hz physics / 2400 Hz tyres.
- [C4] rFactor 2 community controller/settings notes (driving-aids list incl. stability control) [C].
- [M1] Reiza Studios, Automobilista 2 v0.9.0.1 changelog (Steam news), https://store.steampowered.com/news/posts?enddate=1589571362&feed=steam_community_announcements [P indexed] — TC default 10%, Authentic TC/ABS for specific cars, redundant ranges removed.
- [M2] Reiza forum staff post (Dave Stephenson), "McLaren Traction Control question", https://forum.reizastudios.com/threads/mclaren-traction-control-question.35035/ [P forum staff] — global TC aid vs Onboard XXX bindings for TC/ABS/auto-shift.
- [M3] Reiza forum, "Traction Control Gameplay settings", https://forum.reizastudios.com/threads/traction-control-gameplay-settings.9655/ [C] — TC % slip threshold, Low/High cut strength, dry 9-12%.
- [M4] Reiza forum, "How does one get the TC/ABS to work?", https://forum.reizastudios.com/threads/how-does-one-get-the-tc-abs-to-work.13698/ [C] — Authentic mode, TC %/Low-High.
- [M5] Overtake, "Automobilista 2: The Ultimate Formula 1 Season Guide (2026)", https://www.overtake.gg/news/automobilista-2-the-ultimate-formula-1-season-guide-fully-revamped-for-2026.567/ [S] — held launch button, TC/auto-upshift behaviour.
- [M6] Reiza Studios, Automobilista 2 V1.6.9/V1.7 notes (Steam news), https://store.steampowered.com/oldnews/?appids=1066890 [S indexed] — tyre friction/elasticity/hysteresis/thermodynamics and V1.7 physics revisions.
- [M7] Unisimracing, "ABS e TC servono o sono da buttare su Automobilista 2?", https://unisimracing.com/abs-e-tc-servono-o-sono-da-buttare-su-automobilista-2/ [C] — Off/Authentic/On Driving Assists Allowed modes.
- [RR1] RaceRoom / ADAC GT Masters Experience user manual (2015), http://www.raceroom.com/wp-content/uploads/2015/05/ADAC_GTM_Experience_2014_User_Manual_STEAM.pdf [S] — Novice/Amateur/Get Real assist levels.
- [RR2] RaceRoom server driver-assist settings (Steam news, 2020), https://store.steampowered.com/news/posts/?feed=steam_community_announcements&appids=211500&enddate=1589530678 [P/S indexed] — Driver Assist entries (Transmission/Steer/TC/Autopit/ESP/Brake/Raceline).
- [RR3] RaceRoom patch notes 24 Mar 2026, https://steamdb.info/patchnotes/22478067/ [S Steam mirror] — improved ABS behaviour/signaling, Hypercar TC influence reduced, cluster ABS/TC activity.
- [RR4] RaceRoom Steam news (NXT Gen Cup launch mode, manual rolling starts), https://store.steampowered.com/news/posts/?feed=steam_community_announcements&appids=211500&enddate=1774433384 and enddate=1793617250 [S indexed] — car-specific launch mode; driver-controlled rolling starts.
- [RR5] RaceRoom community settings/rule notes (Steam discussions, Overtake thread, Chinese guide summary) [C] — Braking assist Off/ABS/Factory ABS/Assisted, 6 levels ABS/TC, Stability Off/Low/Medium/High, reversed TC numbering.
- [C5] RaceRoom key-binding/community notes [C] — Launch Control, Next/Previous TC/ABS level bindings.
- [L1] Le Mans Ultimate Guide, "How do I configure my traction control in Le Mans Ultimate?", https://guide.lemansultimate.com/hc/en-gb/articles/13182869047311 [S indexed] — TC onboard, three controls (TC/Power Cut/Slip Angle), garage/in-track electronics menu.
- [L2] Le Mans Ultimate Guide, "ABS (Anti-Lock Braking System) for LMGT3 Cars", https://guide.lemansultimate.com/hc/en-gb/articles/13211078435983 [S indexed] — June 2025 non-monotonic ABS refinement/behaviour maps.
- [L3] Le Mans Ultimate Guide, "Known Issues and Advice", https://guide.lemansultimate.com/hc/en-gb/articles/13240843908623 [S indexed] — ABS changes, high TC affects top speed, Real Road rubber, road temps, no tyre warmers except Le Mans.
- [L4] Overtake, "How to Perfect LMGT3 ABS in Le Mans Ultimate", https://www.overtake.gg/news/guide-to-le-mans-ultimate-abs-in-lmgt3.3535/ [C] — 1-3 vs 7-9 front/rear balance trade-offs.
- [L5] Traxion, "Le Mans Ultimate: How to master Hypercar braking", https://traxion.gg/le-mans-ultimate-how-to-master-hypercar-braking/ [C/S] — brake migration 0-2.5 in 0.5 steps, 54:46 +2.0F → 56:44 at full travel.
- [L6] Le Mans Ultimate community forum threads on TC maps / LMGT3 ABS haptics (e.g. http://community.lemansultimate.com/index.php?threads/bunch-of-small-questions.10944/) [C] — TC/Power Cut/Slip Angle value semantics; wheel ABS feedback.
- [L7] Le Mans Ultimate Guide, "On Track" index, https://guide.lemansultimate.com/hc/en-gb/sections/13152333627151-On-Track [S indexed] — race starts, electronics, tyre notes.

### Vehicle/control literature
- [T1] R. Rajamani, *Vehicle Dynamics and Control*, Springer, 2006, DOI 10.1007/0-387-28823-6 [S bibliographic].
- [T2] H. B. Pacejka, *Tire and Vehicle Dynamics*, Elsevier, 2005/2006, DOI 10.1016/B978-0-7506-6918-4.X5000-X (3rd ed. DOI 10.1016/C2010-0-68548-8) [S bibliographic].
- [T3] MathWorks, "Model an Anti-Lock Braking System", https://www.mathworks.com/help/simulink/slref/modeling-an-anti-lock-braking-system.html [P] — slip definition, desirable slip ~0.2, μ-slip curve.
- [T4] P. Pretagostini, L. Ferranti, G. Berardo, V. Ivanov, B. Shyrokau, "Survey on wheel slip control design strategies, evaluation and application to antilock braking systems", IEEE Access 8:10951-10970, 2020, DOI 10.1109/ACCESS.2020.2965644 [S metadata].
- [T5] A. Tota, E. Galvagno, M. Velardocchia, A. Vigliani, "Passenger car active braking system: Model and experimental validation (Part I)", Proc. IMechE Part C 232(4):585-594, 2018, DOI 10.1177/0954406216686388 [P Crossref].
- [T6] Y. Ji, J. Zhang, J. Zhang, C. He, X. Hou, J. Han, "Constraint performance slip ratio control for vehicles with distributed electrohydraulic brake-by-wire system", Proc. IMechE Part D 238(7):1861-1879, 2024, DOI 10.1177/09544070231157154 [P Crossref].
- [T7] G. Buschmann, H.-T. Ebner, W. Kuhn, "Electronic Brake Force Distribution Control — A Sophisticated Addition to ABS", SAE 920646, 1992, DOI 10.4271/920646 [P Crossref].
- [T8] Y. Yasui, I. Kawasumi, S. Nakano, T. Mizuno, Y. Iwaki, "A new concept traction control for F-1 racing car", Int. J. Modelling, Identification and Control 17(2):151, 2012, DOI 10.1504/IJMIC.2012.048922 [P Crossref].
- [T9] V. Ivanov, D. Savitski, B. Shyrokau, "A Survey of Traction Control and Antilock Braking Systems of Full Electric Vehicles With Individually Controlled Electric Motors", IEEE Trans. Veh. Technol. 64(9):3878-3896, 2015, DOI 10.1109/TVT.2014.2361860 [P Crossref].
- [T10] A. T. van Zanten, "Bosch ESP Systems: 5 Years of Experience", SAE 2000-01-1633, 2000, DOI 10.4271/2000-01-1633 [S/P metadata].
- [T11] A. T. van Zanten et al., "VDC, The Vehicle Dynamics Control System of Bosch", SAE 950759, 1995, DOI 10.4271/950759 [S metadata].
- [T12] R. Rajamani, D. Piyabongkarn, "New Paradigms for the Integration of Yaw Stability and Rollover Prevention Functions in Vehicle Stability Control", IEEE Trans. Intell. Transp. Syst., 2013, DOI 10.1109/TITS.2012.2215856 [S metadata].
- [T13] W. Sayssouk, R. Orjuela, C. Roos, M. Basset, "Coordinated torque vectoring and direct yaw control based on Kalman filter control allocation for a four in-wheel electric vehicle", Trans. Inst. Meas. Control, 2024, DOI 10.1177/01423312241277248 [S metadata].
- [T14] B. Škugor, J. Deur, W. Chen, Y. Zhang, E. Dai, "A parameter-optimised rule-based control strategy for front-rear torque vectoring in electric vehicles with multiple motors and disconnect clutches", Vehicle System Dynamics 64(2):275-301, 2026, DOI 10.1080/00423114.2024.2430581 [P Crossref].
- [T15] Y. Zhang et al., "Optimization of straight-line driving torque vectoring for energy-efficient operation of electric vehicles with multiple motors and disconnect clutches", Optimization and Engineering 26(2):753-780, 2024, DOI 10.1007/s11081-024-09902-7 [S metadata].
- [T16] A. Biswas, R. Yadav, "Modeling and Simulation of Launch Control System for Formula Student Electric Vehicle", IEEE ITEC-India, 2021, DOI 10.1109/ITEC-India53713.2021.9932532 [P Crossref].
- [T17] J. El-bakkouri, H. Ouadi, A. El Aoumari, F. Giri, M. Khafallah, "Adaptive wheel slip control for hard braking on split-μ roads using observer-based integral sliding mode control and extremum seeking optimization", Nonlinear Dynamics 113(10):11523-11543, 2025, DOI 10.1007/s11071-024-10642-7 [P Crossref].
- [T18] Z. Chen, Y. Duan, J. Wu, Y. Zhang, "A Comprehensive Review of Vehicle and Road Condition Estimation Techniques", SAE Int. J. Veh. Dyn., Stab., NVH 9(2):253-283, 2025, DOI 10.4271/10-09-02-0014 [S metadata].
- [T19] G. Liu, Q. Zhang, Y. Wang, T. Zhou, "An investigation of digital filter technology on ABS wheel speed signal", IEEE ICIA 2004, DOI 10.1109/ICIA.2004.1373340 [S metadata].
- [T20] W. Hernández, "Improving the response of a wheel speed sensor using an adaptive line enhancer", Measurement, 2003, DOI 10.1016/S0263-2241(02)00077-5 [S metadata].
- [T21] R. Bosch GmbH, *Bosch Automotive Handbook* (ABS, TCS, ESP sections), ISBN 0-7680-0511-6 / 0-7680-0669-4 [S bibliographic].

### UnrealTour program/source references (internal)
- [U1] Repo docs: `Docs/PhysicsProgram/ProgramPlan.md` (step queue/dependencies), `Docs/PhysicsProgram/Step01-NumericsStudy.md` (ABS rate sensitivity: 22.4% stopping error at 120 Hz, 4.60% at 240 Hz), `Docs/PhysicsProgram/Step02-Research-ContactMethods.md` (BeamNG/ACC/Forza rates and contact evidence), `Docs/BrakingResults.md` and `Docs/BrakingCalibrationGuide.md` (ABS/EBD/controller/limits), `Docs/PhysicsOverhaulResults.md` (assist activation/limits) [P repo].
- [U2] Repo source: `Source/UnrealTour/Vehicle/Physics/TourAssists.h/.cpp` (config, modes, ProductionGT, TC/ESC/launch logic), `TourBrakeController.h/.cpp` (ABS/EBD/brake assist), `UltraDrive.cpp` (active force path wiring and per-wheel cut collapse), `TourDrivetrain.h/.cpp` (feed-forward+PI TC/launch/diff/TV reference), `TourDisplay.cpp`/`TourPowerLog.cpp`/`TourRecording.cpp` (HUD/telemetry), `TourMode.cpp` (assist telemetry inputs/flags) [P repo].
