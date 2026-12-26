# UnrealTour / In-race HUD · 166

**Design review only · local main 59167a1 · owner approval pending.** No runtime changes. Open [the offline mockup](hud-full-mockup.html), press **F** for fullscreen and **H** to hide or restore the demo controls. Review the complete composition first, then use 1–8 to compare states. Space freezes the sample animation. F3 cycles the diagnostic display. The demo keys belong to this page only.

## Decision for review

Read the race from the edges. Position and gaps stay left, lap and circuit stay right, the start and immediate exceptions own the center above the road. Keep V3’s familiar scan across four tires, gear and speed, then acceleration and inputs. One quiet lower surface. No permanent corner controls. Remove both launch and stability annunciators entirely. Preserve actual brake faults.

The left wing answers two different questions. **How hot is the contact surface?** Read the number. **Which corner is carrying the car?** Watch the white bar cross its midpoint. The slim colored tread strips reveal a sustained shoulder imbalance even as the faster number falls. Pressure has no race-screen slot.

## Frame contract

Coordinates below are physical **x, y, width, height** from the top left, half-open bounds. Use a centered 1920 × 1080 canvas scaled uniformly by min(viewport width / 1920, viewport height / 1080). The existing 1600 × 900 Slate root takes design values × 5/6 before ScaleToFit. Apply the same transform and viewport offset to pointer regions. Snap shared edges once, derive dimensions by subtraction. Never scale twice.

| Region | 1920 × 1080 | 2560 × 1440 | 3840 × 2160 |
|---|---|---|---|
| Order including header, max eight shown | 36 36 258 324 | 48 48 344 432 | 72 72 516 648 |
| Auto / Spectate footer, full tower | 36 366 258 42 | 48 488 344 56 | 72 732 516 84 |
| F3 compact, full tower, driving | 36 366 258 36 | 48 488 344 48 | 72 732 516 72 |
| F3 detailed, same anchor | 36 366 258 96 | 48 488 344 128 | 72 732 516 192 |
| F3 after footer, largest | 36 414 258 96 | 48 552 344 128 | 72 828 516 192 |
| F3 alone, largest | 36 36 258 96 | 48 48 344 128 | 72 72 516 192 |
| Timing | 1536 36 348 114 | 2048 48 464 152 | 3072 72 696 228 |
| Circuit including markers | 1596 162 288 198 | 2128 216 384 264 | 3192 324 576 396 |
| Start sequence | 750 36 420 96 | 1000 48 560 128 | 1500 72 840 192 |
| Single alert | 816 144 288 42 | 1088 192 384 56 | 1632 288 576 84 |
| Bottom glass, parent | 576 927 768 126 | 768 1236 1024 168 | 1152 1854 1536 252 |
| Tires | 576 927 200 126 | 768 1236 267 168 | 1152 1854 400 252 |
| Instruments | 776 927 368 126 | 1035 1236 490 168 | 1552 1854 736 252 |
| Cue or secondary line inside instruments | 795 953 330 24 | 1060 1271 440 32 | 1590 1906 660 48 |
| G and inputs | 1144 927 200 126 | 1525 1236 267 168 | 2288 1854 400 252 |

The 2 px increase over V3 (928, 124 high) centers the strip on the same y=990 and gives integral outer edges at all three sizes. Left rail starts at 36. For N displayed cars, header height 36, row i starts at 72 + 36i, height 36. If no multi-car table, omit header too. Append each visible footer or diagnostic panel 6 below its predecessor, starting at 36 if alone. Compact and detailed are alternatives. The footer and driving-only F3 positions in the table are mutually exclusive. For more than eight entries, scroll the eight-row window around focus and retain true ranks.

**Clearance proof.** At design size the left rail ends by x=294 and y=510. Upper center spans x=750–1170 and ends at y=186. Right rail begins at x=1536 and ends at y=360. Gantry to alert and timer to map each have 12 px clearance. The entire y=510–927 band stays clear. The strip children tile their parent, with inward dividers. Clip each panel, include strokes and marker radii in bounds, and never let changing strings expand containers. These inequalities survive the three scale factors. Demo controls sit outside the race layout and disappear with H.

## Shared visual language

| Role | sRGB / opacity | Meaning |
|---|---|---|
| Smoke | #080E16 at 86% | Flat square glass, no blur or cast shadow |
| Edge / rule | white at 25% / 16% | Single top edge, internal rules and empty gauges |
| Paper / secondary | #F5F8FB / #B1BDC9 | Values / units and armed aids |
| Focus | #CAFF45 | Current rank, gear, map focus, G point |
| Ice | #5CD7FF | Sector, other cars, EV output |
| Positive | #52E4AE | Faster split, throttle, regeneration |
| Caution | #FFB44B | Slower split, intervention, invalidity |
| Critical | #FF494E / #A8202E | Brake input and danger / white BRAKE backing |
| Signal red | #FF242F | Illuminated start lenses only |

Use the existing Slate sans Regular and Bold faces with fixed digit advances (measure widest digit and align each glyph if needed). HTML uses Arial with tabular figures. Sizes in design pixels, regular 400–500 and bold 700. Gear 66, speed 54, clock 40, delta 26, temperature 23, alerts 20, rank/code 17–19, readouts 15–17, secondary 12–14. Right-align gaps and times in their slots. Keep decimal precision stable. Use a 6 px grid, 12–18 px insets, 1 design px rules snapped to at least one device pixel, 3 px focus rail. No corner radii, bevels, halos, gradients on panels, personality tags, slogans or permanent help. Circles are reserved for actual lamps, chart rings and markers. Signed numbers, lengths and text carry meaning independently of hue.

## Left rail and interactions

- **Order.** Use Car.GetStandings(), Rank, Identity.ShortCode (PLY for the human), CarIndex against GetFocusCarIndex(), LapsBehind and GapToLeaderS. Header P4 / 8 and GAP. Rank centered x60, code x87, gap right x279. Leader dash, +4.705 seconds or +1L. Use a 3 px lime rail and 9.5% lime wash for focus. No duplicate position in timing. Solo leaves the rail free.
- **Drive.** Delete the entire DriveBar. Preserve M menu, V view, RMB look, manual F1 / controller Start settings, B cue toggle and F3 diagnostics in their existing contexts. No new driving key. Interactive AI keeps a small EXIT AI footer bound to ExitAutoDrive.
- **Spectate.** Replace the floating SpectateBar with a flush footer. Previous, exit and next occupy x=36–84, 84–246, 246–294 across the full 42 px height. Show chevrons and EXIT. Preserve PrevCar, NextCar and ExitAutoDrive, honoring the existing auto-drive gate for exit. Entire displayed rows target SpectateCar{CarIndex}. Update Menu/TourSlate.cpp hit registration and hover with the drawing geometry together. Remove every old invisible region. Preserve Tab / ] / RB next, [ / LB previous, number keys 1–9 bounded by RaceCars.Num() for direct **car index**, independent of sorted rank. Focus changes reset display history. No duplicate name, position or key legend beneath the car.
- **F3.** Preserve Off → Compact → Detailed → Off and the non-editor input gate. Compact shows FPS, 1% low and frame ms. Detailed adds CPU / RT / RHI / GPU ms, GPU utilization, VRAM and mode tag. Keep real versus generated FPS distinction when supplied, unavailable values as dashes. Use 12 px detail, columns with bounded widths, shorten mode tag last. Remove the embedded F3 label. HUD-off perf-only starts at the top. Respect menu, settings, inspect and route gates in DrawHUD.

## Right rail and center events

**Timing.** Combine Lap.Count + 1, Instruments.Sector, three thin active-sector ticks, Lap.Elapsed, optional Delta and Lap.Best. No invented total laps. Put lap and sector on y65, clock and signed split on y109/106, best on y137. Use m:ss.fff and ±s.sss. Delta is UpdateSplit’s sector-relative reference, reset at configured boundaries. Keep a dash before a reference, while invalid or at grid. Reserve 194 px for the clock and 118 for delta, reduce to 30/20 px for long values. Invalid elapsed time remains amber until valid again.

**Map.** Move the live DrawMinimap from lower left to below timing. Extend to spectator focus, suppress on bStraight, absent route or insufficient points. Reuse TourMenu::DiagramPoints(ActiveTrackId()), fit uniformly inside 258 × 174 centered in its box. Closed 3 px paper line over 8 px ink casing. Project each Lap.Previous / Route.Length onto the loop. Other cars radius 4.5 ice, focus radius 7 lime, 2 px ink outlines, focus last. Allow coincident cars to occlude in true track order without shifting their positions. No plate, legend, headings, sector rainbow or labels. Keep the separate menu circuit card intact.

**Gantry.** Read the existing TourStart sequence. Staging shows five dark sockets. RedLights uses LitRedLights clamped 0–5 left to right. AllRedHold keeps all five on. Centers x804 + 78i at y84, radius 30 with 25 px lens. GoBanner extinguishes all five immediately and displays only GO in the same footprint. Active clears it. No separate countdown, throttle instruction or repeated light count. Preserve current phase timing and outer visibility gates. Broadcast calls start lights in its HUD-off branch only if the Slate root is actually presented.

**Alert slot.** Highest active condition wins, without queuing stale events. WRONG WAY while bWrongWay, then BRAKE FADE for GT3 BrakeFadeMin < 0.95, BRAKE TEMP for bBrakeWarning, LOCK for bWheelLocked (150 ms exit hold), RECOVERY while bRecovering, LAP INVALID on rising !Lap.bValid with elapsed > 0 for 2.5 s. Keep invalid clock and suppress delta even after the strip clears. Critical edge red, other edges amber. No sector PB claim from a negative live delta. A verified completed-sector best event would be needed for that future message. No new PB feed requested.

## Bottom cluster

**Tire cells.** FL, FR above RL, RR. Origins x590/682 and y938/994. Each 78 × 42 cell has 19 × 26 thermal area at y+2, integer temperature right-aligned x+60 on baseline y+24 and °C at x+62. Keep 3 digits, shrink for negative extremes. White load rail at y+35, 78 × 4 with midpoint notch. No wheel captions or pressure units.

| Signal | Actual source and proposed presentation |
|---|---|
| GT3 number | TourTireMF62.h thermal state FlashC[3] → MeanFlashC() → TourUltra::FWheel.TireFlashTempC in UltraDrive.cpp. Add a read-only mean flash scalar and validity to FTourTelemetry::FTireDisplaySnapshot during ATourDriver::UpdateCarInstruments after approval. This scalar is **absent** from today’s snapshot. Never sample mutable physics state during Slate paint. |
| GT3 strips | W.TireTempInnerC/MidC/OuterC come from TreadC[0..2], already copied into TireDisplay[I].TempInnerC/MidC/OuterC. Three 5 px ribs separated by 2 px. Across the screen left wheels read O/M/I and right wheels I/M/O, inner shoulders facing the car center. These are bulk tread readings, independent of mean flash. |
| SU7 or one-zone fallback | When bThreeZone is false and thermal data valid, W.TempC is copied to all three fields. Read TempMidC once, one full 19 px block. No fictitious three-zone data. |
| Load | Instruments.Tires[I].Load from Patch.LoadN / Static in both drive and race paths. FTire::Update clamps 0–2 and smooths with 1 − exp(−14 dt). Fill width = 39 × Load, midpoint = static load, full = 2×. No second filter. This is normal force relative to static, never a grip percentage. FTire.Heat is a scrub proxy, unsuitable for degrees. |

Interpolate continuously per sRGB channel through 55°C #629EFF, 75 ice, 90 positive, 105 lime, 120 caution, 140 critical. Clamp color only. Use snapshot OptimalLowC and OptimalHighC in place of 75 and 105 and their midpoint for 90 if tuned. These are display reference colors, not a new flash-grip model. A 143°C skin can coexist with much cooler tread. Sample on each valid physics update, smooth skin with 45 ms attack and 120 ms release, refresh rounded text at 10 Hz. Bars follow rendering cadence. No synthetic fluctuations in game. Seed on first valid sample and reset on focus or session change.

Gate with bUltra and TireState.bThermal. Three-zone path additionally requires GT3, bUseTireMF62 and !bPhysicsCompat. Decouple thermal validity from the existing pressure-dependent bValid during the approved implementation. Missing flash with valid tread falls back to mean tread with a small T marker. Missing thermal data shows a dash and unlit ribs, retaining independently valid loads. For IsStale() (no sample or age > 0.25 s), clear dynamic fills, aids, cue and G point, show dashes for vehicle values. Never substitute default 85°C.

**Center.** Thirty 9 × 7 segments on 11 px pitch from (796,939). GT3 uses Rpm / RedlineRpm, first 22 lime, next five amber, final three red. Keep UpshiftRpm, ShiftFlashTimerS and limiter indication in the rail. Over-rev protection can replace mode with PROTECT. Suppress shift flash during braking. EV uses signed DCKW with FSpec peak power or PeakRegenW × RegenEfficiency, cyan drive and green regen. Display signed kW and BatterySocPct instead of RPM and mode. Show D or R using the existing −0.8 km/h threshold. GT3 shows R/N/1–6 and M/A. Speed uses absolute SignedSpeedKph. Aids center x846, gear x920, speed x1042. ABS and TCS retain AbsState/TcState Off hidden, Armed secondary, Active amber with existing 120 ms hold. No other assist tags.

**Cue.** Use EvaluateBrakeCuePhase with bShowCue, correct direction, manual local focus and fresh data. Idle shows secondary information. Advisory shows turn and speed, Prepare adds signed MarginM and a suggested gear when valid. BrakeUrgent and BrakeResponding replace that same line with BRAKE on deep red, turn, signed margin and TargetKph. Urgent uses a red edge until BrakeInput ≥ 0.20 or ABS responds. ComputeSuggestedTargetGear uses actual wheel radius, final drive, ratios and 90% redline. Only show positive lower GT3 gear results in Prepare or braking. EV never gets a gear target or empty arrow. Keep signed regen kW above ABS when cueing. No extra floating warnings or repeated TARGET caption.

**Right wing.** One 2D G chart centered (1202,981), 19 px/G, rings 1 and 2 G. Use HudLatG right and HudLongG up, fallback to LateralG / LongitudinalG before initialization. Clamp only point radius at 2 G, retain full combined magnitude below. Remove trail, peak and dual numerical captions from this view. BrakeInput and ThrottleInput clamped 0–1 fill 15 × 54 tracks upward from y996 at x1262 and 1304. SteerDeg drives the signed degree readout and a centered 74 px rail, clamp marker offset to ±35 px.

## Source audit and deletion checklist

Paths relative to Source/UnrealTour at the reviewed revision. TourDisplay.h and HUD/TourDisplayInternal.h own layout and paint declarations. ATourDriver is in TourMode.h. There are no separate TourDisplayCommon.h, TourDisplayStandings.cpp or TourDisplayAlerts.cpp units here.

- [x] HUD/TourDisplayBroadcast.cpp and Menu/TourSlate.cpp — keep focused-view dispatch, scaling, visibility and menu routing. Replace hard-coded hits. TourDisplay.cpp still routes named actions.
- [x] HUD/TourDisplayRaceOrder.cpp — remove DRIVE/LIVE/AUTO capsules, PLAYER expansion, personality text, LEADER, row cards, duplicated lap header, hotkey sheets, separate exit pill and oversized spectate controls.
- [x] HUD/TourDisplayInstruments.cpp — consolidate timer, alerts and bottom glass. Delete WarningsBox including LAUNCH and ESC, pressure/BAR, wear placeholders, decorative drivetrain text, BLIP/CUT/HOLD narration, duplicate LED ladder, chart clutter. Preserve brake hazards in the alert slot.
- [x] HUD/TourDisplayTelemetry.cpp — reuse split, assist, cue, shift, freshness and load logic. No pressure formatting in race paint. Preserve underlying physics and telemetry for other consumers.
- [x] HUD/TourDisplayMinimap.cpp, TourDisplayPerfOverlay.cpp and TourDisplayStartLights.cpp — remove map card chrome, diagnostic key caption and verbose start banners. Keep data and sequence logic.
- [x] HUD/TourSlateMenu.cpp and TourSlateSettings.cpp — separate menu/settings surfaces, outside race paint. No redesign. PerfOverlayTests, StartLightsTests and V3Tests are test units. After approval replace obsolete geometry assertions, retain behavioral coverage.

## Review and validation

| Key | Inspect |
|---|---|
| 1 | Eight cars, clear straight, no cue or corner boxes |
| 2 | Front load and skin surge, ABS, BRAKE and lower gear |
| 3 | Right turn, loaded left side, red front-left and live G point |
| 4 | Five reds, cold grid, no timing reference |
| 5 | Detailed F3 and invalid lap together, no delta |
| 6 / 7 | SU7 single-zone output and regen with gearless cue |
| 8 | Click rows or chevrons, use brackets, toggle F3 under footer |

The page reuses two cropped, compressed Silverstone gameplay frames from Docs/HUD/v3-live-captures (silverstone-gt3-cruise-4k and su7-ev-cruise-1080p). The circuit is a downsampled Track/Silverstone.inl projection, attribution in the HTML and [credits](../../CREDITS.md). These are illustrative telemetry fixtures on fixed photos. The scenarios do not replay synchronized camera, lap, traffic or thermal traces. Spectate demonstrates selection and layout only. The corner temperatures are stress examples, not measured peaks.

**Approval gate.** Confirm the full-screen arrangement, deletion list and thermal/load contract before any C++ or asset work. Afterwards validate all resolutions in-engine, including solo and eight-car sessions, HUD-off perf, stale and thermal-disabled states, focus changes, pointer alignment, long gaps, wrong-way priority, start sequence and mirrored shoulder orientation. Verify flash range against recorded per-wheel samples before tuning the palette.
