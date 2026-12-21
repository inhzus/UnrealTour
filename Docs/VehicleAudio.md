# SU7 driving sound

## Design

1. Use the HUD's read-only tach and seven virtual gears through 350 km/h. Apply inertia, a simulated shift cut, rev matching, idle variation and lift-off burble in the voice. Keep the EV force model and wheel poses unchanged.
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
- The integrated sweep samples visible collision surfaces but exposes no per-triangle material ID. The painted band and apron are treated as hard up to 207 cm past the edge. Grass fades in by 260 cm. An extra granular layer grows from 320 to 650 cm. This can misclassify paved runoff. Ultra uses each tire's modeled longitudinal slip ratio and measured lateral slip angle. Legacy uses brake demand above 68% as a proxy for longitudinal scrub. Air rush uses speed magnitude as an airspeed proxy.
- `FTourTelemetry::UpdateGear` owns all seven virtual gears and the 950–8200 rpm tach. Seventh engages at 275 km/h, holds to 245 km/h and reaches about 7863 rpm at 350 km/h. The HUD uses signed longitudinal speed. Sound reads that same gear and RPM after the tick's tach update. The voice smooths revs and adds a downshift blip. Speed magnitude drives wind and tire noise up to 350 km/h, so sideways motion cannot independently trigger a shift. No ratio or power calculation is sent to the drivetrain.

## Verification on Win64 Development, UE 5.9

Run from the repository root in PowerShell. The probe recording flag is development-only and requires the deterministic renderer and probe together. Use 30 Hz here because this build initializes the offline renderer with a 1/30 s tick. A 120 Hz simulation produced a four-times-long recording.

```powershell
.\Build.cmd
$root = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$cmd = "$root\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$project = "$PWD\UnrealTour.uproject"
& $cmd $project -nullrhi -nosound -unattended -NoLiveCoding -nosplash -nop4 -stdout '-ExecCmds=Automation RunTests UnrealTour.;Quit' '-TestExit=Automation Test Queue Empty'
& $cmd $project -game -nullrhi -unattended -NoLiveCoding -nosplash -nop4 -stdout -TourLegacy -TourProbe -TourAudioPreview -DeterministicAudio -UseFixedTimeStep -FPS=30
ffmpeg -i Saved/BouncedWavFiles/SU7-Probe.wav -af ebur128=peak=true -f null -
```

All seven editor tests passed. The 30 Hz gameplay probe passed at 91.59 km/h peak with zero contact losses. The captured mix measured −18.5 LUFS integrated and −11.3 dBTP. `UnrealTour.Audio.Drive` runs the actual voice on synthetic inputs. It checked evolving idle blocks, six upshift cuts, HUD agreement every 0.25 km/h through 350 km/h, seventh-gear hysteresis, braking, skid, kerb, turf, loose stones, unloaded silence, increasing wind, half gain, mute, reset and finite samples. With identical engine input, RMS was 0.1468 in close chase, 0.1161 in far chase and 0.1233 on the hood.

Over 3121 blocks the mean DSP time was 0.057 ms per 512 stereo frames at 48 kHz. This excludes UE scheduling, mixing and device overhead. Sample peak was 0.4494 full scale even with simultaneous full throttle, skid and kerb at 350 km/h. The smooth output curve bounds each channel at 0.49 before UE processing. Verify hardware performance and sustained loudness again with the incoming faster car.

## Standalone launcher checks

Double-click `Play.cmd` or `DriveAI.cmd` for normal output. Neither launcher passes `-nosound`. Default UE focus, pause and device mute behavior still apply. Photo mode and `-NoTourAudio` skip the driving synth. Check, Measure and the bounded PowerShell benchmark explicitly pass `-nosound`.

In PowerShell, run the following one at a time and let each game close before starting the next. The test drives the manual car with W, brakes with S and resets with R. Both modes cycle through far, hood and close views at 2, 4 and 6 seconds. The test records **only the game mix** into `Saved/BouncedWavFiles/SU7-Manual.wav` or `SU7-AutoDrive.wav`. Repeated tests replace the corresponding recording. Verify the recording as well as the test result, since starting a synth cannot guarantee audible output.

~~~powershell
.\Play.cmd '-ExecCmds="Automation RunTests UnrealTour.Audio.Playback;Quit"' '-TestExit="Automation Test Queue Empty"'
.\DriveAI.cmd '-ExecCmds="Automation RunTests UnrealTour.Audio.Playback;Quit"' '-TestExit="Automation Test Queue Empty"'
~~~

Add `-DeterministicAudio -UseFixedTimeStep -FPS=30` to either test to render off-device. With `-NoTourAudio` or `-nosound`, the same test checks that no driving synth exists and skips recording.

UE 5.9 disables its audio device under `-benchmark`, even when `-DeterministicAudio` is also present. Keep that flag for the usual silent performance baseline. For a rendered lap with the synth running, use the following command with a fresh output directory. Check the log for `Using Audio Hardware Device Non-realtime Renderer`. The 60 Hz comparison exercises the offline mixer at twice the simulation rate, so use the 30 Hz probe or real-time launcher recordings to evaluate sound timing.

~~~powershell
$out = "$PWD\Saved\AudioLap-$(Get-Date -Format yyyyMMdd-HHmmss)"
& "$root\Engine\Binaries\Win64\UnrealEditor.exe" $project -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -NoLiveCoding -nosplash -nop4 -TourDisplayInfo -TourAILaps=1 -TourCap=173 "-TourOutput=$out" -FixedSeed -NOINI -UseFixedTimeStep -FPS=60 -DeterministicAudio '-ExecCmds="Scalability 3,sg.ShadowQuality,r.ScreenPercentage"'
~~~

Both launchers opened the Realtek output at native 3840×2160. On an isolated Windows desktop, UE muted the unfocused game by default. A second test used `-ini:Engine:[Audio]:UnfocusedVolumeMultiplier=1.0` for that process alone to simulate foreground gain. The Windows game session meter showed left and right peaks of 0.278 and 0.280 for manual driving, 0.280 and 0.280 for AutoDrive. The corresponding 48 kHz stereo main mixes measured −19.2 and −19.4 LUFS, both at −11.1 dBTP. These measurements confirm signal to the Windows audio session. Physical speaker output and listening quality still need an audition. Leave Windows volume, mute and the normal launcher focus behavior unchanged.

## Rechecking the integrated build

The seven-test measurements above describe the audio merge before Ultra. See [combined checks](IntegratedSU7.md) for the current nine-test build. Add `-TourStraight -DeterministicAudio -UseFixedTimeStep -FPS=30` to the manual Playback command for the 36-second Ultra run to seventh gear, braking and reset. It records `SU7-Ultra.wav`. The on-screen motor RPM is independent of the virtual tach and can exceed 8200.

- On future contact changes, confirm that only supporting contacts contribute, including split surfaces, kerbs, airborne intervals, landings and resets. Compare each tire's measured slip, load and surface with its audible contribution. Replace distance-based estimates when material IDs are available. Preserve the steering, contact and suspension code paths.
- On powertrain changes, repeat acceleration, lift-off, braking, reverse and the 275/245 km/h transitions through the actual top speed. Compare the dash and voice during high lateral slip. Verify that reset clears the shift envelope, then remeasure stereo peaks, loudness, callback time, wheel contact and lap performance. Treat any new speed or power telemetry as read-only inputs.

## Following passes

- Validate with headphones and speakers in close, far and hood views, then at the new vehicle's actual top speed. Test pause, loss of focus, map travel and repeated resets in PIE and packaged builds.
- Replace roughness estimates with authoritative contact materials once available. Retain individual longitudinal slip and use the same wheel placement as the renderer. Gate suspension knocks on filtered compression velocity and load spikes, landings on sustained contact loss followed by loaded contact weighted by vertical speed. Suppress both after a teleport. Debounce chassis impacts by normal impulse and material when manual play exposes collision events. Separate sustained scraping from transients.
- Add original distant crowd, paddock and open-field beds keyed to station. Send engine and impact stems to short bridge and pit-wall reflections with dry open track, then audition reverb tails and check summed true peaks. Reserve the headroom for those buses and UI. Add persisted mix settings before release.
- Scale by keeping one detailed local car, dropping ambience/reflections first and using distance-culled mono voices for future opponents. Verify mixer callback costs and underruns with Audio Insights before increasing voice count.
