# GT machine driving-sound refinement

Branch: `orca/upgrade-sound`, worktree
`C:\Users\suun\orca\workspaces\UnrealTour\upgrade-sound`, based on local `main`
(`ded2c4a`). Win64 Development Editor, UE 5.9, 48 kHz stereo.

## What was wrong with the earlier voice

The pre-change synth (`TourSound.cpp` before this pass) produced a single
even-fire six-cylinder pulse train through two fixed exhaust resonators
(112 Hz and 305 Hz), one induction resonator (730 Hz), a valve resonator
(3250 Hz) and a 4.7 ms comb reflection. Measured baseline evidence from the
exact same 48 kHz renders (`Baseline/`) showed:

- **Dark, buzzy spectrum.** On the 16 s full-throttle sweep, 1-4 kHz sat at
  -26.1 dBFS, 4-10 kHz at -42.2 dBFS and 10 kHz+ at -52.2 dBFS against a
  -15.8 dBFS total RMS. About 92% of the program energy was below 1 kHz. The idle
  had almost no 1-4 kHz content (-45.0 dBFS).
- **Static timbre.** In the steady-RPM test (2000/4000/6200/8000 rpm full
  load), the old voice was actually *quietest* at 8000 rpm (-17.50 dBFS RMS,
  below 2000 rpm at -17.39 and 6200 rpm at -14.60). Raising rpm did not build
  level or aggression, and periodicity at the firing period collapsed
  (autocorrelation 0.877 at 2k, **-0.745** at 4k, 0.789 at 6.2k, 0.568 at 8k).
- **Mono engine in a stereo mix.** The engine and road were identical in L/R
  (L/R correlation 1.000, side/mid below -65 dB on the engine stems; -22.7 dB
  on the UE probe). Only the wind noise was stereo.
- **DC offset from the bus.** The unipolar exhaust pulses and asymmetric
  limiter produced sample means of -0.0054 on the sweep, -0.0033 on the full
  mix, -0.0029 on the overrun stem and -0.0012 on the UE probe.
- **Missing GT-machine layers.** No true shift clunk or re-engagement bang,
  no audible overrun backfire design beyond a tiny decaying scalar, no
  rev-limiter ignition-cut cycle, no rpm-dependent brightness/formant tilt,
  no gear-mesh whine, no turbo spool/blow-off, no open-track reflections or
  stereo width on the engine, no stereo road/tyre hiss or dual-mode squeal
  body.

## What changed

Only sound/audio and its QA/docs were touched. `TourMode.cpp`,
`TourAudioComponent.*`, `TourDisplay.cpp`, physics, AI, controls, track,
vehicle and rendering are unchanged. The public `TourSound::FFrame` interface
and the four console trims (`tour.Audio.Master/Engine/Tires/Wind`) are kept.

### Engine / exhaust / induction (primary car sound)

Implemented in `Source/UnrealTour/Audio/TourSound.h/.cpp` as a fixed-state,
allocation-free 48 kHz stereo voice:

1. **Two detuned three-into-one exhaust banks.** The even-fire six fires on two
   asynchronous bank phases (`Rpm/40` bank cycle), each with its own cylinder
   sequence, per-cylinder balance table, firing-to-firing gain/width jitter and
   idle lumpiness. Bank A/B use different resonator frequencies (86/99 Hz,
   172/194 Hz, 330/372 Hz, 610/695 Hz, 1150/1310 Hz, 2150/2430 Hz,
   3900/4400 Hz) and are partially panned left/right, with a shared sub band
   (58 Hz) and centre fill so the mix stays mono compatible.
2. **Combustion pulse shaping and saturation.** Phase-domain pulses with
   sharpening attack as rpm rises (roughly 0.011-0.006 of bank cycle) and
   load-dependent decay width are pushed through an asymmetric rational-tanh
   waveshaper before the resonator bank. This produces the pulse-harmonic
   ladder up to ~8-10 kHz rather than a narrow looped tone.
3. **RPM-dependent timbre tilt.** Low resonator weights, mid weights and upper
   resonator weights scale with rpm (`1.06→0.80`, `0.94→1.12`, `0.90→1.70` from
   idle to redline) so low rpm is throaty/warm and high rpm becomes leaner and
   much brighter. Firing-order direct tone reinforces fundamental, half-order
   (bank growl), second and upper order locking.
4. **Induction layer.** Five intake resonators (240/470/880/1550/2600 Hz) plus
   two intake-air bands open up with load and rpm; hood view boosts induction
   and reduces rear exhaust/reflections.
5. **Mechanical and drivetrain layers.** Valve-event tick envelope plus two
   noise bands and variable valve frequencies (1200/2700 Hz) give idle/part
   throttle mechanical character; straight-cut gear-mesh whine tracks
   `rpm/60 * gear teeth` (26-40 teeth) with a second harmonic; a turbo spool
   tone and spool noise ride load/rpm, with a flutter-AM blow-off burst on
   lift-off and high-throttle shifts.
6. **Gear shift and drivetrain transient.** Upshift/downshift trigger a
   135 ms torque cut (77 ms full cut), 480 rpm downshift rev-match blip, a
   two-stage shift clunk (low damped thump 124-158 Hz plus 1.8/4.2 kHz
   metallic click), and an exhaust afterfire pop when the cut releases. A
   blow-off adds on high-throttle shifts.
7. **Overrun, anti-lag crackle and rev limiter.** Lifting from >50% throttle
   seeds blow-off, lift flag and pop envelopes. Overrun pops are randomized
   per firing (rate rises with overrun and just after lift) through low/mid/
   high pop resonators (120/620/2600 Hz) plus snap click. Above 8080 rpm at
   >55% throttle, an 15-23 Hz ignition-cut limiter pulses `GetLimiterCut()`
   and fires edge backfires (tested, and active at the 361 km/h top end).
8. **Space and stereo.** Short low-passed open-track early reflections (six
   taps 13-51 ms per side, wet scaled by distance/hood) give depth without
   losing transients or mono compatibility. Close chase favors exhaust, far
   chase attenuates and adds wet/roll-off, hood favors induction.
9. **Mix conditioning.** Stereo engine bus first removes sub-22 Hz DC before a
   smooth `x/sqrt(1+x²)` bus limiter and 0.405 post-limiter gain, then removes
   limiter-generated DC and rounds only peaks above 0.40 full scale toward a
   0.47 ceiling. Master is applied linearly after the limiter, preserving the
   half-gain and mute behaviour.

### Road, tyres, kerb, brake and wind

- Road now has independent low rumble (110 Hz), shared tread roar (420 Hz),
  stereo left/right tread bands (690/760 Hz), stereo hiss (1900/2200 Hz)
  scaled with speed, grass rustle/drumming, gravel and stone scatter, and a
  subtle brake disc texture (1450 Hz band + 3400 Hz hiss) driven by a new
  aggregated `BrakeLoad` from `FRoad::AddWheel`.
- Tyre squeal uses two wandering tonal modes (720-... and 1010-... Hz) plus
  friction noise (`Rubber` 1200 Hz, `Rubber2` 880 Hz, broadband noise).
- Kerb ribs keep the half-metre rib envelope and now drive low thump (95 Hz),
  mid knock (620 Hz) and high rattle (2.3 kHz) layers.
- Wind now has per-side low rush (205/225 Hz), mid rush (620/680 Hz), hiss
  (2050/2300 Hz) and high air (5100/5500 Hz) with gust modulation and the
  existing speed/hood scaling. `FRoad::Scrub` semantics and zero-load silence
  are unchanged for existing tests.

## Before / after measurements

All numbers are from `Tools/Audio/Measure-Audio.ps1` on matched 48 kHz 16-bit
stereo renders. Full tables are in `Baseline/Metrics.md` and
`Refined/Metrics.md`.

### UE main-mix probe (actual AudioMixer path, 8.77 s scripted drive)

| Metric | Baseline | Refined | Change |
|---|---:|---:|---:|
| Integrated loudness | -18.5 LUFS | -17.9 LUFS | +0.6 LU |
| True peak | -11.3 dBTP | -10.6 dBTP | +0.7 dB (still 10.6 dB headroom) |
| Sample RMS | -21.11 dBFS | -20.91 dBFS | +0.20 dB |
| DC offset | -0.001221 | -0.000019 | 64x lower |
| L/R correlation | 0.989 | 0.849 | wider stereo |
| Side/Mid | -22.68 dB | -10.88 dB | +11.8 dB width |
| 1-4 kHz band | -33.59 dBFS | -29.38 dBFS | +4.21 dB |
| 4-10 kHz band | -44.01 dBFS | -35.92 dBFS | +8.09 dB |
| 10 kHz+ band | -51.21 dBFS | -42.19 dBFS | +9.02 dB |
| Octave 1.6-3.2k (rel) | -17.4 dB | -11.9 dB | +5.5 dB |
| Octave 3.2-6.4k (rel) | -22.1 dB | -14.7 dB | +7.4 dB |
| Octave 6.4-12.8k (rel) | -26.5 dB | -18.0 dB | +8.5 dB |

### Engine stems and full-mix demo (deterministic `UnrealTour.Audio.Bench`)

| Render | Metric | Baseline | Refined | Change |
|---|---|---:|---:|---:|
| FullThrottleSweep 16 s | LUFS / dBTP | -13.4 / -8.1 | -11.9 / -7.5 | +1.5 LU / +0.6 dB |
| | RMS dBFS / peak dBFS | -15.82 / -8.13 | -14.89 / -7.53 | +0.93 / +0.60 dB |
| | DC offset | -0.005425 | -0.000005 | ~1000x lower |
| | L/R corr / Side-Mid | 1.000 / -82.25 dB | 0.910 / -13.28 dB | stereo engine |
| | 1-4k / 4-10k / 10k+ dBFS | -26.10 / -42.24 / -52.18 | -23.41 / -29.50 / -35.82 | +2.7 / +12.7 / +16.4 dB |
| | 3.2-6.4k rel | -24.5 dB | -14.3 dB | +10.2 dB |
| Gearshifts 10.5 s | LUFS / dBTP | -15.3 / -8.7 | -12.9 / -7.5 | +2.4 LU / +1.2 dB |
| | 1-4k / 4-10k / 10k+ dBFS | -31.64 / -44.51 / -54.56 | -24.33 / -30.65 / -37.05 | +7.3 / +13.9 / +17.5 dB |
| | DC / corr | -0.001952 / 1.000 | -0.000007 / 0.907 | fixed / stereo |
| Idle + blips 6 s | LUFS / dBTP | -24.8 / -10.6 | -26.4 / -10.3 | richer idle timbre |
| | 1-4k / 4-10k / 10k+ dBFS | -45.02 / -53.00 / -62.93 | -42.83 / -49.07 / -54.75 | +2.2 / +3.9 / +8.2 dB |
| | DC / corr | -0.000928 / 1.000 | +0.000028 / 0.784 | fixed / stereo |
| PartThrottle 6 s | LUFS / dBTP | -17.8 / -11.8 | -17.0 / -8.6 | +0.8 LU / +3.2 dB |
| | 1-4k / 4-10k / 10k+ dBFS | -33.80 / -45.27 / -55.78 | -27.33 / -36.19 / -44.00 | +6.5 / +9.1 / +11.8 dB |
| Overrun 7.5 s | LUFS / dBTP | -17.4 / -8.6 | -15.4 / -7.6 | +2.0 LU / +1.0 dB |
| | 1-4k / 4-10k / 10k+ dBFS | -32.01 / -44.91 / -55.43 | -25.87 / -33.71 / -40.69 | +6.1 / +11.2 / +14.7 dB |
| | coast 1-3 s RMS/peak | 0.093 (0.187) | 0.094 (0.375) | +6 dB pop/bang peaks |
| Mix_GT_Demo 24 s | LUFS / dBTP | -13.1 / -7.1 | -11.5 / -7.1 | +1.6 LU; peak unchanged |
| | RMS / peak dBFS | -16.33 / -7.14 | -15.21 / -7.35 | +1.12 dB / -0.21 dB |
| | DC / corr / Side-Mid | -0.003343 / 0.801 / -9.57 | -0.000003 / 0.748 / -8.42 | fixed / wider |
| | 4-10k / 10k+ dBFS | -30.18 / -36.21 | -26.45 / -31.10 | +3.7 / +5.1 dB |
| Manual playback 8 s (UE mix) | LUFS / dBTP | -18.1 / -10.5 | -16.8 / -10.5 | +1.3 LU; peak unchanged |
| | 4-10k / 10k+ dBFS | -40.34 / -47.23 | -34.94 / -40.93 | +5.4 / +6.3 dB |
| | DC / corr | -0.001107 / 0.960 | -0.000007 / 0.874 | fixed / wider |
| AutoDrive playback 8 s (UE mix) | LUFS / dBTP | -18.4 / -10.7 | -16.6 / -10.5 | +1.8 LU / +0.2 dB |
| | 4-10k / 10k+ dBFS | -37.42 / -43.86 | -33.15 / -38.71 | +4.3 / +5.2 dB |
| | DC / corr | -0.001858 / 0.891 | -0.000003 / 0.827 | fixed / wider |

### RPM build and spectral tilt (`Engine_SteadyRpm.wav`, four 2 s steps)

| Steady full load | Baseline RMS | Refined RMS | Baseline 3.2-6.4k rel | Refined 3.2-6.4k rel | Baseline 6.4-12.8k rel | Refined 6.4-12.8k rel |
|---|---:|---:|---:|---:|---:|---:|
| 2000 rpm | -17.39 dBFS | -20.51 dBFS | -29.5 dB | -16.9 dB | -34.7 dB | -19.7 dB |
| 4000 rpm | -15.90 dBFS | -16.98 dBFS | -28.0 dB | -16.1 dB | -34.1 dB | -19.4 dB |
| 6200 rpm | -14.60 dBFS | -15.16 dBFS | -28.0 dB | -15.4 dB | -34.1 dB | -18.6 dB |
| 8000 rpm | **-17.50 dBFS** | **-14.43 dBFS** | -22.2 dB | -13.9 dB | -28.8 dB | -17.4 dB |

The refined voice builds **+6.08 dB** from 2000 to 8000 rpm (baseline fell
0.11 dB from 2000 and dropped 2.9 dB from 6200). Firing-period periodicity is
stable across the range (refined autocorrelation 0.926/0.908/0.908/0.906 at
2k/4k/6.2k/8k vs baseline 0.877/-0.745/0.789/0.568). See the two spectrogram
images in this folder for the broadened harmonic ladder.

## Validation performed on this branch

- `Build.cmd`: **Succeeded** (UnrealTourEditor Win64 Development).
- `UnrealTour.Audio.Drive` (in `Automation RunTests UnrealTour.Audio.`):
  **Success**. Existing checks all still pass (idle variation/audibility, six
  shift cuts through 350 km/h, HUD alignment, seventh hysteresis, perspective
  gain, half-gain linearity, reset, road layer ordering, zero-load silence,
  wind growth, mute, finite samples, peak < 0.50). New assertions cover:
  smooth 0.47 ceiling, <0.5 ms/512 frame CPU budget, RPM level/brightness
  tilt, presence energy, stereo width/mono compatibility, no DC, audible
  overrun lighter than full load, limiter ignition cut/backfire, and finite
  steady output. Latest numbers: close/far/hood engine RMS 0.1520/0.1171/
  0.1677; idle 0.0350, 350 km/h 0.2176, stress 0.2250; roll 0.0309, brake
  0.0445, skid 0.0896, kerb 0.1131, turf 0.0414, loose 0.0600; wind
  110/300/350 = 0.0314/0.1224/0.1494; peak 0.4265; mean **0.142 ms per 512
  stereo frames** over 3121 blocks (budget 0.5 ms; baseline 0.046 ms).
  Layered steady check: 2k RMS 0.0943 high/low 0.438; 7.8k RMS 0.1992 high
  0.0648 low 0.1225 high/mid 0.331 side/mid 0.195 peak 0.4112; coast RMS
  0.0882; limiter cut 0.95.
- `UnrealTour.Audio.Bench`: **Success**. Regenerated seven deterministic
  48 kHz renders into `Saved/AudioEvidence/Latest/` and is now required by
  `Check.cmd`.
- `UnrealTour.Audio.Playback` (manual and `-TourAI` AutoDrive offscreen
  deterministic): both **Success**, capture and validate the real UE main mix
  into `SU7-Manual.wav`/`SU7-AutoDrive.wav`.
- Deterministic legacy probe (`-TourLegacy -TourProbe -TourAudioPreview
  -DeterministicAudio -UseFixedTimeStep -FPS=30`): **TOUR PROBE PASS**
  ticks=271 maxKph=91.726 contactLoss=0 finalKph=0.000; log shows
  `Using Audio Hardware Device Non-realtime Renderer`.
- `Check.cmd -ExistingBuild`: exit **0**; all 11 editor tests Success
  (including `Audio.Bench` and `Audio.Drive`), `TOUR SMOKE PASS`,
  `TOUR PROBE PASS`, `TOUR LAP PASS` (261.245 s, maxError 0.913 m,
  contactLoss=0), `TOUR AI PASS laps=2` (145.045 s, 144.811 s, maxKph 276.1,
  contactLoss=0). No game or build processes were left running.

## Evidence files and auditioning

Committed in this folder:

- `Baseline/SU7-Probe.wav`, `Refined/SU7-Probe.wav` — actual UE main-mix probe.
- `Refined/SU7-Manual.wav`, `Refined/SU7-AutoDrive.wav` — actual UE main-mix
  playback captures (V camera changes, W/S driving, R reset / AI drive).
- `Baseline/` and `Refined/`: `Engine_Idle.wav`, `Engine_PartThrottle.wav`,
  `Engine_Gearshifts.wav`, `Engine_FullThrottleSweep.wav`, `Engine_Overrun.wav`
  (engine-only stems), plus refined `Engine_SteadyRpm.wav` and
  `Mix_GT_Demo.wav` (24 s full scripted lap excerpt with tyres, kerb, overrun,
  hood/far perspectives and idle).
- `Baseline/Metrics.md`, `Refined/Metrics.md` — full loudness/peak/DC/stereo/
  band tables from `Tools/Audio/Measure-Audio.ps1`.
- `Engine_FullThrottleSweep-Baseline.png`,
  `Engine_FullThrottleSweep-Refined.png` — spectrogram comparison.

**Audition in game:** double-click `Play.cmd` or `DriveAI.cmd` (no extra
flags needed; no sample assets). **V** cycles close/far/hood sound
perspective, **R** resets in manual driving. Console trims
`tour.Audio.Master`, `tour.Audio.Engine`, `tour.Audio.Tires`,
`tour.Audio.Wind` (0-1) remain. `-NoTourAudio` silences the synth. To
regenerate renders or measure them, see `Tools/Audio/README.md`.

## Remaining limitations and owner-listening items

- **Subjective listening is still required.** This pass was verified by
  measurement, spectrograms, deterministic renders and automation; no
  physical speaker/headphone audition was possible in the worker environment.
  The owner should judge whether the high-rpm brightness/pops/turbo/gear-whine
  balance is the preferred GT character and tune the exposed relative gains
  (all constants are in `TourSound.cpp`).
- **Still a petrol-style racing six**, per the project's established direction
  and the SU7's seven-stage virtual tach, not an EV motor whine. The physical
  powertrain remains the tri-motor EV model.
- **Virtual tach, not physical motor rpm.** Pitch, shifts, limiter and blips
  follow `FTourTelemetry::UpdateGear`; the limiter threshold (8080 rpm) only
  becomes audible near the 361 km/h top end because the dash shifts at each
  gear's redline.
- **No collision/impact one-shots and no venue crowd/paddock beds.** The audio
  tap has no impact telemetry and was kept inside the audio lane to avoid
  touching `TourMode.cpp` and conflicting with physics/track workers; surface
  classification still uses distance beyond road edge rather than material
  IDs. Reverb is short early reflections, not a full venue impulse response.
- **CPU** was measured in the offline automation test (0.14-0.24 ms per 512
  stereo frames, budget 0.5 ms), not under sustained real-device underruns in
  Audio Insights; physical device playback and underruns should be spot-checked
  on the owner's machine.
- **Test suite coverage** is deterministic and offline; the owner should still
  listen in live `Play.cmd`/`DriveAI.cmd` with the real audio device, especially
  reset transitions, pause/focus behavior and repeated laps.

## Merge guidance

- Expected merge conflicts: none in gameplay code — `TourMode.cpp`,
  `TourAudioComponent.*`, `TourDisplay.*`, vehicle, track, physics, AI and
  rendering files are untouched. Changes are confined to
  `Source/UnrealTour/Audio/TourSound.h/.cpp`, `TourSoundTests.cpp`, new
  `TourAudioBenchTests.cpp`, `Tools/Audio/*`, `Docs/AudioEvidence/*`,
  `Docs/VehicleAudio.md`, `README.md` sound/tests notes and a one-line
  `Check.cmd` test list addition (`Audio.Bench`).
- If other workers change the HUD tach/gear model or `FFrame` publication,
  keep the `FFrame` fields and `UTourAudioComponent::Publish` hook; audio tests
  compare voice gear/rpm to `FTourTelemetry::UpdateGear`.
- If a merge conflicts in `Check.cmd`, keep `Audio.Bench` and `Audio.Drive` in
  the `findstr` list.
