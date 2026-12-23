# SU7 driving sound

## Design

The driving sound is a petrol-style, high-revving racing six built to feel like
a modern GT race-car machine rather than a looped tone or toy buzz. It stays
coherent with the established SU7 presentation (seven virtual gears through
350 km/h, HUD tach shared with the audio, unmodified EV force model and wheel
poses) while replacing the earlier thin two-resonator voice with a layered
mechanical mix. See the [refinement report and measurements](AudioEvidence/Report.md).

1. **Engine and exhaust core.** An even-fire six fires two asynchronous
   three-into-one exhaust banks. Each bank has per-cylinder balance, firing
   jitter and idle lumpiness, a sharpening combustion pulse that widens with
   load, and asymmetric saturation before a seven-mode resonator bank per bank
   (86-4400 Hz, detuned between banks) plus a shared 58 Hz sub band. Low, mid
   and upper mode weights tilt with RPM so low rpm is throaty and high rpm is
   lean, brighter and more aggressive. Firing-order tones (fundamental,
   half-order bank growl and second order) lock the note to RPM, and a slow
   pitch wander gives the idle a natural lope.
2. **Induction, mechanicals and turbo.** Five intake resonators
   (240-2600 Hz) plus intake air are load/RPM dependent and open up in hood
   view. Valve-event ticks and two valve-noise bands provide mechanical
   character; straight-cut gear-mesh whine tracks RPM and gear; a spool tone,
   spool noise and lift/shift-triggered flutter blow-off add modern turbo
   character.
3. **Shifts, overrun and limiter.** Gear changes apply a 135 ms torque cut
   with a 480 rpm downshift blip, a two-stage low thump plus metallic click
   shift clunk, a high-throttle blow-off and an afterfire pop on cut release.
   Lifting seeds blow-off and overrun pops; randomized per-firing pops and
   snap clicks run through low/mid/high pop resonators (120/620/2600 Hz)
   while the engine is unloaded. At 8080 rpm and >55% throttle an ignition-cut
   limiter pulses at 15-23 Hz with edge backfires. The limiter is mostly heard
   near the 361 km/h top end because the dash shifts at each gear's redline.
4. **Road, tyres and wind.** Only loaded wheel hits contribute. Lateral slip,
   modeled longitudinal slip / brake demand and load drive stereo tread roar
   and hiss, low rumble, dual-mode squeal plus friction noise, a subtle brake
   texture, kerb low/mid/high rib thump-rattle, turf rustle and loose stone
   scatter. No extra traces are added. Wind uses four filtered stereo bands
   (low rush, mid rush, hiss, high air) with gust modulation.
5. **Space, mix and dynamics.** The engine has partially panned detuned banks
   and low-passed short open-track early reflections that widen it while
   remaining mono compatible. Close chase favors exhaust, far chase attenuates
   and adds wet/roll-off, hood favors induction. A 22 Hz DC blocker precedes a
   smooth bus limiter (0.405 post-limiter gain); a second DC blocker removes
   limiter-generated offset and a soft ceiling rounds only peaks above 0.40
   to a 0.47 full-scale ceiling. Master is applied linearly after the bus so
   half-gain and mute stay exact. A single UE AudioMixer stereo synth renders
   fixed-size state with no allocation or locking in the audio callback.
6. **Integration contract.** Publish snapshots to the single voice; keep
   render state on the audio side; smooth controls, perspective, contact and
   reset transitions; respect pause and `-NoTourAudio`; expose independent
   gain trims. Exercise the DSP offline and in unattended game captures.

## Playing and auditioning this pass

Double-click **Play.cmd** (manual) or **DriveAI.cmd** (AutoDrive). No samples
or external sound assets are required. **V** cycles close chase, far chase and
hood views (and the sound perspective); **R** resets the car, battery and
sound in manual driving. Console trims `tour.Audio.Master`,
`tour.Audio.Engine`, `tour.Audio.Tires` and `tour.Audio.Wind` accept 0-1
linear gain and default to 1. `-NoTourAudio` silences the driving synth.
Photo mode skips it. The synth stops with its owner; reset fades out, clears
resonance and gear state, then fades up.

Ready-to-play evidence is in [AudioEvidence](AudioEvidence/Report.md):
matching baseline/refined renders of idle, part throttle, full-throttle
through all gears, gearshifts, overrun, steady-RPM tilt steps, a 24 s full-mix
GT demo and actual UE main-mix captures for the scripted probe, manual and
AutoDrive drives. `Tools/Audio/README.md` describes how to regenerate and
measure them.

The only module addition is AudioMixer. Keep the following hooks when merging
other driver work in `TourMode`:

- Create the transient component in BeginPlay and advance its reset counter on
  ReturnToGrid. After the dash update, publish the frame once per tick. The
  audio generator reads a triple buffer without referencing the pawn and can
  skip obsolete frames. The current game has one player car.
- Add wheel data only for physical hits, with load normalized by static wheel
  load, lateral slip in radians, normalized brake, distance **beyond** road
  half-width in cm, and a 0-1 kerb envelope. Reuse the camera's per-patch
  result. A missing hit or zero load contributes zero. Release smoothing is
  about 7 ms. If wheel telemetry changes, use actual loaded contacts,
  including individual kerb weights. Keep this tap out of the force path.
- The integrated sweep samples visible collision surfaces but exposes no
  per-triangle material ID. The painted band and apron are treated as hard up
  to 207 cm past the edge. Grass fades in by 260 cm. A granular layer grows
  from 320 to 650 cm. This can misclassify paved runoff. Ultra passes each
  tire's modeled longitudinal slip ratio; Legacy uses brake demand above 68%
  as a proxy for longitudinal scrub. Air rush uses speed magnitude as an
  airspeed proxy.
- `FTourTelemetry::UpdateGear` owns all seven virtual gears and the
  950-8200 rpm tach. Seventh engages at 275 km/h, holds to 245 km/h and reaches
  about 7863 rpm at 350 km/h (about 8124 rpm at 361 km/h on the runway). The
  HUD uses signed longitudinal speed. Sound reads that same gear and RPM after
  the tick's tach update. The voice smooths revs and adds a downshift blip.
  Speed magnitude drives wind and tire noise up to 350 km/h, so sideways
  motion cannot independently trigger a shift. No ratio or power calculation
  is sent to the drivetrain.

## Verification on Win64 Development, UE 5.9

Run from the repository root in PowerShell. The deterministic audio flags are
development-only. Use 30 Hz for offline captures; a 120 Hz simulation
previously produced a four-times-long recording.

```powershell
.\Build.cmd
$root = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$cmd = "$root\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$project = "$PWD\UnrealTour.uproject"

# All editor tests, including Audio.Drive and Audio.Bench (writes WAVs)
& $cmd $project -nullrhi -nosound -unattended -NoLiveCoding -nosplash -nop4 -stdout `
  '-ExecCmds=Automation RunTests UnrealTour.;Quit' '-TestExit=Automation Test Queue Empty'

# Deterministic scripted UE main-mix probe
& $cmd $project -game -nullrhi -unattended -NoLiveCoding -nosplash -nop4 -stdout `
  -TourLegacy -TourProbe -TourAudioPreview -DeterministicAudio -UseFixedTimeStep -FPS=30

# Measure any rendered WAVs (needs ffmpeg on PATH)
.\Tools\Audio\Measure-Audio.ps1 -Path Saved\AudioEvidence\Latest\*.wav `
  -OutFile Saved\AudioEvidence\Latest\metrics.md
```

Latest results on this branch (full tables and before/after deltas in
`Docs/AudioEvidence/Report.md`):

- `Build.cmd` succeeded; `Check.cmd -ExistingBuild` exited 0 with all 11
  editor tests passing (including `Audio.Bench` and `Audio.Drive`), plus
  `TOUR SMOKE PASS`, `TOUR PROBE PASS`, `TOUR LAP PASS` and `TOUR AI PASS
  laps=2`.
- `Audio.Drive` keeps every earlier assertion and adds checks for the 0.47
  ceiling, 0.5 ms/512 frame CPU budget, RPM level/brightness tilt, presence
  energy, stereo width/mono compatibility, no DC, overrun, and the limiter.
  Measured mean DSP cost was 0.142 ms per 512 stereo frames at 48 kHz over
  3121 blocks (budget 0.5 ms; earlier simple voice 0.046 ms). Stress peak was
  0.4265 full scale with full throttle, skid and kerb at 350 km/h.
- Deterministic engine stems (`Saved/AudioEvidence/Latest/`): full-throttle
  sweep -11.9 LUFS / -7.5 dBTP / RMS -14.89 dBFS, DC -0.000005, stereo
  correlation 0.910; idle -26.4 LUFS with 1-4 kHz up 2.2 dB and 10 kHz+ up
  8.2 dB over baseline; overrun pop peaks +6 dB over baseline. Steady-RPM
  full-load level builds +6.08 dB from 2000 to 8000 rpm (baseline fell
  0.11 dB); firing-period autocorrelation is 0.906-0.926 across the range.
- The scripted UE probe measured -17.9 LUFS / -10.6 dBTP with 1-4 kHz up
  4.2 dB, 4-10 kHz up 8.1 dB and 10 kHz+ up 9.0 dB over baseline, DC 64x
  lower and side/mid width 11.8 dB wider. Deterministic manual and AutoDrive
  playbacks measured -16.8 and -16.6 LUFS at -10.5 dBTP.

## Standalone launcher checks

Double-click `Play.cmd` or `DriveAI.cmd` for normal output. Neither launcher
passes `-nosound`. Default UE focus, pause and device mute behavior still
apply. Photo mode and `-NoTourAudio` skip the driving synth. Check, Measure and
the bounded PowerShell benchmark explicitly pass `-nosound`.

In PowerShell, run the following one at a time and let each game close before
starting the next. The test drives the manual car with W, brakes with S and
resets with R. Both modes cycle through far, hood and close views at 2, 4 and
6 seconds. Add `-DeterministicAudio -UseFixedTimeStep -FPS=30` to render
off-device without a visible window; the test records the game main mix into
`Saved/BouncedWavFiles/SU7-Manual.wav` or `SU7-AutoDrive.wav`. Repeated tests
replace the corresponding recording.

~~~powershell
.\Play.cmd '-ExecCmds="Automation RunTests UnrealTour.Audio.Playback;Quit"' '-TestExit="Automation Test Queue Empty"'
.\DriveAI.cmd '-ExecCmds="Automation RunTests UnrealTour.Audio.Playback;Quit"' '-TestExit="Automation Test Queue Empty"'
~~~

With `-NoTourAudio` or `-nosound`, the same test checks that no driving synth
exists and skips recording. UE 5.9 disables its audio device under
`-benchmark`, even when `-DeterministicAudio` is also present; keep that flag
for the usual silent performance baseline. For a rendered lap with the synth
running, use the following command with a fresh output directory and check
the log for `Using Audio Hardware Device Non-realtime Renderer`:

~~~powershell
$out = "$PWD\Saved\AudioLap-$(Get-Date -Format yyyyMMdd-HHmmss)"
& "$root\Engine\Binaries\Win64\UnrealEditor.exe" $project -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -NoLiveCoding -nosplash -nop4 -TourDisplayInfo -TourAILaps=1 -TourCap=173 "-TourOutput=$out" -FixedSeed -NOINI -UseFixedTimeStep -FPS=60 -DeterministicAudio '-ExecCmds="Scalability 3,sg.ShadowQuality,r.ScreenPercentage"'
~~~

Physical speaker output on the owner's desktop still needs a live audition;
this worker validated the game mix, loudness, peaks, DC, stereo width,
spectral balance and CPU offline. Leave Windows volume, mute and the normal
launcher focus behavior unchanged.

## Rechecking the integrated build

- On future contact changes, confirm that only supporting contacts contribute,
  including split surfaces, kerbs, airborne intervals, landings and resets.
  Compare each tire's measured slip, load and surface with its audible
  contribution. Replace distance-based estimates when material IDs are
  available. Preserve the steering, contact and suspension code paths.
- On powertrain changes, repeat acceleration, lift-off, braking, reverse and
  the 275/245 km/h transitions through the actual top speed. Compare the dash
  and voice during high lateral slip. Verify that reset clears the shift
  envelope, then remeasure stereo peaks, loudness, callback time, wheel
  contact and lap performance. Treat any new speed or power telemetry as
  read-only inputs.
- The seven virtual gear ratios and shift points are presentation constants;
  if other drivers change `UpdateGear`, update the audio tests' expected
  shift count/alignment and the steady-RPM bench ranges with it.

## Following passes

- Audition with headphones and speakers in close, far and hood views, then at
  the actual top speed. Test pause, loss of focus, map travel and repeated
  resets in PIE and packaged builds. Tune relative layer gains in
  `TourSound.cpp` if the owner prefers more/less brightness, crackle, turbo
  or gear whine.
- Add collision/landing one-shots and distant crowd/paddock beds keyed to
  station once the audio tap has authoritative impact and material events
  without crossing into physics/AI owners' files. Long reflections or venue
  convolution can extend the current short early-reflection taps if the
  summed true peak leaves headroom.
- Scale by keeping one detailed local car, dropping ambience/reflections first
  and using distance-culled mono voices for future opponents. Verify mixer
  callback costs and underruns with Audio Insights before increasing voice
  count.
