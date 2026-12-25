# Audio QA tools

The driving sound is rendered by a sample-driven, multi-profile DSP engine in
`Source/UnrealTour/Audio/TourSound.*` and played through one `AudioMixer`
stereo synth (`UTourAudioComponent`). Processed 48 kHz stereo PCM samples live
in `Content/Audio/Samples/` and are built/validated by:

```powershell
mise exec -- python Tools/Audio/BuildAudioBank.py
```

Vehicle profiles:
- **Huracán GT3 EVO2 (`GT3_V10`)**: 5-band on-throttle + 3-band off-throttle
  seamless V10 loops (derived from CC BY 3.0 Huracán 5.2L V10 recordings, see
  `CREDITS.md`), straight-cut sequential gearbox whine, crisp upshift
  ignition-cut bark, downshift auto-blip, and overrun exhaust pops.
- **Xiaomi SU7 Ultra (`EV_SU7Ultra`)**: multi-harmonic 800V SiC inverter hum,
  high-speed tri-motor rotor whine, electromagnetic torque surge, and
  regenerative braking pitch/timbre shift.
- **Shared track & chassis layers**: asphalt tire roll, progressive tire scrub,
  high-slip tire squeal, speed-locked serrated kerb rumble, off-track
  grass/gravel, aerodynamic wind rush, and race brake disc bite.

## Regenerate deterministic renders

`UnrealTour.Audio.Bench` drives the production voice at 48 kHz and writes 16-bit
stereo WAVs to `Saved/AudioEvidence/Latest/` (also run by `Check.cmd`):

- `Engine_Idle.wav`: four seconds of idle plus two neutral rev blips.
- `Engine_PartThrottle.wav`: part-load sweep through gears.
- `Engine_FullThrottleSweep.wav`: launch through all seven gears to 355 km/h.
- `Engine_Gearshifts.wav`: six upshifts and six downshifts with blips.
- `Engine_Overrun.wav`: high-RPM lift-off, overrun crackle and a downshift.
- `Engine_SteadyRpm.wav`: 2000/4000/6200/8000 rpm full-load steps for timbre.
- `Mix_GT_Demo.wav`: 24 s scripted lap excerpt with tyres, kerb, reverb,
  hood/far perspectives, overrun, braking and idle.
- `EV_SU7_Sweep.wav`: 12 s Xiaomi SU7 Ultra tri-motor acceleration sweep and
  regenerative braking deceleration.

The engine-only stems mute wind, tyres and road; `Mix_GT_Demo` keeps the full
mix. Run from the repository root after `Build.cmd`:

```powershell
$root = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$cmd = "$root\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$project = "$PWD\UnrealTour.uproject"
& $cmd $project -nullrhi -nosound -unattended -NoLiveCoding -nosplash -nop4 -stdout `
  '-ExecCmds=Automation RunTests UnrealTour.Audio.Bench;Quit' `
  '-TestExit=Automation Test Queue Empty'
```

To capture the real UE mixer with the driving synth and game world, use the
deterministic playback tests (they write `Saved/BouncedWavFiles/SU7-Manual.wav`,
`SU7-AutoDrive.wav` and `SU7-Probe.wav`):

```powershell
& $cmd $project -game -nullrhi -unattended -NoLiveCoding -nosplash -nop4 `
  -DeterministicAudio -UseFixedTimeStep -FPS=30 `
  '-ExecCmds=Automation RunTests UnrealTour.Audio.Playback;Quit' `
  '-TestExit=Automation Test Queue Empty'
& $cmd $project -game -nullrhi -unattended -NoLiveCoding -nosplash -nop4 `
  -TourAI -TourCap=173 -DeterministicAudio -UseFixedTimeStep -FPS=30 `
  '-ExecCmds=Automation RunTests UnrealTour.Audio.Playback;Quit' `
  '-TestExit=Automation Test Queue Empty'
& $cmd $project -game -nullrhi -unattended -NoLiveCoding -nosplash -nop4 -stdout `
  -TourLegacy -TourProbe -TourAudioPreview -DeterministicAudio `
  -UseFixedTimeStep -FPS=30
```

## Measure renders

`Measure-Audio.ps1` needs `ffmpeg` on `PATH`. It reports EBU R128 integrated
loudness and true peak, sample peak/RMS/DC, L/R correlation, side/mid level,
maximum adjacent-sample delta and six-band plus octave-band RMS:

```powershell
.\Tools\Audio\Measure-Audio.ps1 -Path Saved\AudioEvidence\Latest\*.wav `
  -OutFile Saved\AudioEvidence\Latest\metrics.md
```

## Audition in game

Run `Play.cmd` (manual) or `DriveAI.cmd` (AI). **V** cycles close chase, far
chase and hood perspectives; **R** resets the car and voice. Console trims
`tour.Audio.Master`, `tour.Audio.Engine`, `tour.Audio.Tires` and
`tour.Audio.Wind` accept 0-1. `-NoTourAudio` silences the driving synth.

Committed reference renders and the full before/after report are in
`Docs/AudioEvidence/`.
