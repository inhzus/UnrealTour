# SU7 driving sound plan

## First playable pass

1. Share the read-only presentation tach and shift schedule through sixth. Extend it with a sound-only seventh through 350 km/h. Apply inertia, a torque cut, rev matching, idle variation and lift-off burble in the voice. Keep the EV force model, wheel poses and HUD unchanged.
2. Synthesize an original even-fire sports six with two three-cylinder collectors. Vary each firing, excite exhaust and induction resonances, add valve noise and give wind its own stereo image. Avoid samples, playback-rate tricks and asset loads.
3. Aggregate only loaded wheel hits. Use lateral slip, brake demand and load to drive tread noise and squeal. Pick up the existing painted kerb envelope. Keep the apron hard, blend into turf and add loose stone scatter further out. No extra traces.
4. Publish snapshots to a single UE AudioMixer stereo synth for the player. Keep render state on the audio side. Smooth controls, perspective, contact and reset transitions. Respect game pause and no-sound runs. Expose independent gain trims.
5. Exercise the actual mixer in an unattended off-device driving probe. Stress the same DSP with synthetic shifts, slip, unloaded wheels, 350 km/h, braking and resets. Budget one voice, under 0.5 ms per 512 stereo frames at 48 kHz on the development PC, no callback heap work and at least 6 dB of sample headroom before UE effects.

## Playing and integrating this pass

[Listen to the 8.77 s gameplay probe](SU7-Probe.wav). The game launches under full power, shifts once, lifts into a lane change at 4 s, brakes from 6 s and returns to idle. This is the UE main mix from a scripted drive on the original EV physics, rendered off-device at 48 kHz stereo. No samples or external sound assets are required.

Build and play as usual. Audio starts on driver creation when a device exists, including AI drives. Photo mode skips it. Use `-NoTourAudio` for a silent comparison or rollback. Runtime console trims `tour.Audio.Master`, `tour.Audio.Engine`, `tour.Audio.Tires` and `tour.Audio.Wind` accept 0–1 linear gain and default to 1. To hear the EV with only air and road noise, set `tour.Audio.Engine 0`. The hood emphasizes induction, far and inspection reduce engine level, and close favors exhaust. The synth uses UE game pause behavior and stops with its owner. Reset fades out, clears resonance and gear state, then fades up.

The only module addition is AudioMixer. Keep the following hooks when merging other driver work in `TourMode`.

- Create the transient component in BeginPlay and advance its reset counter on ReturnToGrid. After the dash update, publish the frame once per tick. The audio generator reads a triple buffer without referencing the pawn. It can skip obsolete frames. The current game has one player car.
- Add wheel data only for physical hits, with load normalized by static wheel load, lateral slip in radians, normalized brake, distance **beyond** road half-width in cm, and a 0–1 kerb envelope. Reuse the camera's per-patch result. A missing hit or zero load contributes zero. Release smoothing is about 7 ms. If wheel telemetry changes, use actual loaded contacts, including individual kerb weights. Keep this tap out of the force path.
- The flat plane has no material ID. The painted band and apron are treated as hard up to 207 cm past the edge. Grass fades in by 260 cm. An extra granular layer grows from 320 to 650 cm. This can misclassify paved runoff. Brake above 68% adds limited scrub because longitudinal slip is unavailable. Air rush uses speed magnitude as an airspeed proxy.
- Six virtual gears and 950–8200 rpm come from `FTourTelemetry`, with filtered longitudinal acceleration as a load proxy alongside throttle. A seventh engages at 275 km/h and drops below 245 km/h. It reaches about 7863 rpm at 350 km/h. The current HUD remains in sixth at redline above 275. Reconcile seventh if the display schedule changes. Wind and tire speed curves saturate at 350 km/h. No ratio or power calculation is sent to the drivetrain.

## Verification on Win64 Development, UE 5.9

Run from the repository root in PowerShell. The probe recording flag is development-only and requires the deterministic renderer and probe together. Use 30 Hz here because this build initializes the offline renderer with a 1/30 s tick. A 120 Hz simulation produced a four-times-long recording.

```powershell
.\Build.cmd
$root = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$cmd = "$root\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$project = "$PWD\UnrealTour.uproject"
& $cmd $project -nullrhi -nosound -unattended -NoLiveCoding -nosplash -nop4 -stdout '-ExecCmds=Automation RunTests UnrealTour.;Quit' '-TestExit=Automation Test Queue Empty'
& $cmd $project -game -nullrhi -unattended -NoLiveCoding -nosplash -nop4 -stdout -TourProbe -TourAudioPreview -DeterministicAudio -UseFixedTimeStep -FPS=30
ffmpeg -i Saved/BouncedWavFiles/SU7-Probe.wav -af ebur128=peak=true -f null -
```

All seven editor tests passed. The 30 Hz gameplay probe passed at 91.59 km/h peak with zero contact losses. The captured mix measured −18.5 LUFS integrated and −11.3 dBTP. `UnrealTour.Audio.Drive` runs the actual voice on synthetic inputs. It checked evolving idle blocks, six upshift cuts, seventh-gear hysteresis, braking, skid, kerb, turf, loose stones, unloaded silence, increasing wind, mute, reset and finite samples. Over 3021 blocks the mean DSP time was 0.044 ms per 512 stereo frames at 48 kHz. This excludes UE scheduling, mixing and device overhead. Sample peak was 0.450 full scale even with simultaneous full throttle, skid and kerb at 350 km/h. The smooth output curve bounds each channel at 0.49 before UE processing. Verify hardware performance and sustained loudness again with the incoming faster car.

## Following passes

- Validate with headphones and speakers in close, far and hood views, then at the new vehicle's actual top speed. Test pause, loss of focus, map travel and repeated resets in PIE and packaged builds.
- Replace roughness estimates with authoritative contact materials and individual longitudinal slip when available. Drive independent wheel placement from the same data. Gate suspension knocks on filtered compression velocity and load spikes, landings on sustained contact loss followed by loaded contact weighted by vertical speed. Suppress both after a teleport. Debounce chassis impacts by normal impulse and material when manual play exposes collision events. Separate sustained scraping from transients.
- Add original distant crowd, paddock and open-field beds keyed to station. Send engine and impact stems to short bridge and pit-wall reflections with dry open track, then audition reverb tails and check summed true peaks. Reserve the headroom for those buses and UI. Add persisted mix settings before release.
- Scale by keeping one detailed local car, dropping ambience/reflections first and using distance-culled mono voices for future opponents. Verify mixer callback costs and underruns with Audio Insights before increasing voice count.
