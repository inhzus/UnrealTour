# SU7 Ultra at Silverstone

This is the pre-substep baseline. See [the combined contact and cornering report](ContactAndCornering.md) for the follow-up C4 results and manual controls.

Win64 Development Editor, UE 5.9, 21 December 2026. These measurements use the revised [shaft map](UltraCalibration.md) at `d3a8e29` and combined code at `88b6644`. Local captures, WAVs, logs and telemetry are linked from `Saved/UltraFinal/index.html`. The earlier audio-only and pre-calibration runs are in `Saved/AudioIntegration` and `Saved/UltraIntegration`.

## Driving and sound

Open `Play.cmd` for manual driving or `DriveAI.cmd` for the racing driver. Hold the right mouse button and drag to orbit either chase view. Release to recenter. **V** cycles close, far and hood. Hood has a fixed view. **R** resets manual driving, charge and sound. **Esc** exits. Try `Play.cmd -TourStraight` for the 10 km runway.

Both launchers rendered a 3840 × 2160 scene at 3840 × 2160. Automated controller and Slate events in standalone game windows on an isolated desktop exercised the camera, including over 438° of chase rotation in each direction, release and cursor restoration in AutoDrive. The tests used injected input. The racing lap check now compares displacement with the elapsed physics step across screenshot hitches.

The [audio tests](VehicleAudio.md) covered gain, mute, shifts and reset. D7 starts at 275 km/h and holds down to 245. The virtual tach also drives the synthesized voice. MOTOR reports the faster rear motor. The runway recording reached D7 at 361.6 km/h and returned to neutral on reset. Only loaded tires contribute road sound. Slip uses lateral angle and modeled longitudinal slip. Surface type still relies on distance from the track edge and can misclassify paved runoff.

| Real-time 48 kHz stereo | Integrated LUFS | True peak dBTP | Windows session L / R peak |
|---|---:|---:|---:|
| Manual | −18.2 | −10.7 | 0.291 / 0.291 |
| AutoDrive | −18.7 | −10.9 | 0.283 / 0.284 |

UE mutes unfocused windows by default. These eight-second recordings used a process-only unfocused multiplier of 1 to reproduce foreground gain. The Windows Realtek session received stereo signal. System volume and mute were unchanged. A physical listening test remains open. The longer runway WAV uses the offline mixer.

## Final gameplay measurements

`Build.cmd`, `Check.cmd -ExistingBuild` (nine automation tests, smoke, lane change and LapTest), Camera.LookInput, ManualStartup and both exit tests passed. Follow the [runway](UltraRuntime.md) and [racing](UltraRacing.md) commands with fresh output folders. Their earlier timings predate this revision.

`TestUltra.py --reference` passed at 30, 60, 120 and 240 Hz. Peak speeds ranged from 361.770 to 361.772 km/h. At 120 Hz from rest with 96% charge and zero rollout, the car reached 100, 200, 300 and 350 km/h in 2.389, 5.839, 13.992 and 23.214 s. It held over 300 for 46 s across 4,530 m.

| 120 Hz | Earlier map | Revised |
|---|---:|---:|
| 400 m elapsed, s | 8.972 | 9.248 |
| At 400 m, km/h | 272.324 | 253.072 |
| Final 66 ft average, km/h | 270.144 | 251.277 |
| Coast 350–320 km/h, s | 4.885 | 4.885 |
| Brake 200–0 / 100–0, m | 125.198 / 32.226 | 125.198 / 32.225 |

Ten seconds of coasting covered 916.89 m and ended at 301.76 km/h. Both brake distances come from the same continuous stop. The comparison with 9.13 s and 253.25 km/h remains provisional. The external timing trigger, speed window and initial charge are unknown. No measured motor dynamometer map or thermal trace was available.

`TestRacingDriver.py` passed 22 headless laps across nine scenarios including the original capped benchmark, reduced grip and offset starts. The uncapped 60 Hz laps took 157.212, 155.479, 156.165 and 156.129 s. Against the earlier map the standing lap slowed by 0.763 s, peak fell from 281.77 to 267.49 km/h and flying spread increased from 0.114 to 0.686 s as charge declined.

| Sequential rendered laps, 1600 × 900 at 100% | Wall FPS | p99 frame | Lap | Hits / contact losses / recoveries |
|---|---:|---:|---:|---:|
| Epic | 123.005 | 9.71 ms | 157.212 s | 0 / 0 / 0 |
| High | 141.343 | 9.79 ms | 157.212 s | 0 / 0 / 0 |

These runs used `-TourAI -TourAILaps=1 -UseFixedTimeStep -FPS=60 -FixedSeed -NOINI -DeterministicAudio` with the offscreen renderer. Wall FPS excludes the initial zero sample. The offline mixer advances at 30 Hz per update. These figures measure rendering throughput. Native 4K frame rate and real-time sound sync require separate measurement. UE disables audio in `-benchmark` mode.

## Wheel contact and C4 limits

Run `.\Tools\Vehicle\CheckGround.ps1 -Shots -C4`. The 25 game-world scenarios at 30/60/120 Hz showed no penetration. All 101,610 seam and crossing samples matched on each run. Non-drop hub gaps above visible triangles were 0.143–0.146 mm. Free droop reached 12 cm and support returned after 0.350–0.367 s. The high-speed crossings use injected motion.

**C4 fidelity remains below the [proposed thresholds](VehiclePhysicsPlan.md).** Each repetition tested 3,072 combinations of 300/350 km/h, 15°/90°, two directions, 32 phases, three rates and four stall durations. Mirrored 90° runs share geometry. Both tests detected every crossing.

| Cases outside tolerance per 768 | Clean | 50 ms | 100 ms | 200 ms |
|---|---:|---:|---:|---:|
| UE fixed mount, three identical repetitions | 0 | 0 | 36 | 180 |
| Synthetic suspension, two identical repetitions | 256 | 296 | 768 | 768 |

The UE test compares the production sampler against a 5 mm mesh reference. Peak travel error reached 16.80 mm. Ground PASS covers support and geometry separately. For the synthetic audit run `python Tools/TestKerbSweep.py Saved/Ultra/straight120/power.csv Saved/Ultra/C4 --repeat 2` with NumPy and the 120 Hz runway log. Exit 1 flags numerical or budget failures. The heave, pitch and roll approximation showed impulse errors, up to 17.53 mm travel error and 17.23% load error. In 2,944 cases the total exceeded 32 rays per tick. The sampler predicts constant velocity with up to 40 samples per wheel. Full coupled Chaos substeps with evolving wheel loads and a measured query budget remain unverified.
