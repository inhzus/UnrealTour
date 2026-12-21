# SU7 wheel contact and manual cornering

Tested in UE 5.9 Win64 Development Editor. The suspension change is `0aa1f50`. Merge `e151bd8` combines it with manual controls through `b700ce8`. Commit `58a027b` adds standalone input checks. Local evidence is in `Saved/CorneringFinal/index.html`. The [previous integration](IntegratedSU7.md) and [manual comparison](ManualCornering.html) cover earlier builds.

## Driving

Run `Play.cmd` for manual driving, or `DriveAI.cmd` for interactive AutoDrive. Use W/S for power and braking, A/D to steer, V for views, right-drag to orbit in chase views and Esc to exit. R resets manual driving. Keyboard B toggles the braking cue. Controller B still opens inspection. The cue estimates distance to the braking point, direction and target entry speed. The driver must apply the brakes.

The original owner session log confirms the build and normal exit. Its lack of manual telemetry prevents an attribution of those specific impacts. New circuit sessions sample controls, forces, clearance and speed at up to 10 Hz. Armco contacts and resets flush immediately. Repeated callbacks within 250 ms count as one scrape. `Saved/Manual/drive.csv` rotates on launch or at about 4 MiB with one previous file. The merge retains the pre-step pose and waits for actual solver output before logging an edge sample.

### What changed at the same speed?

The 60 Hz dry pulse used identical throttle, brake and direction commands, starting at 104.41 and 104.42 km/h respectively. The baseline is the instrumented previous response at `895637c`. The combined build includes both steering and solver changes.

| 60 Hz scripted pulse | Baseline | Combined |
|---|---:|---:|
| Lock after 100 ms | 52.5% | 40.8% |
| First opposite steering sample on reversal | 100 ms | 50 ms |
| Peak yaw rate | 25.08°/s | 22.56°/s |
| Peak slip | 3.94° | 3.34° |
| Minimum signed chassis margin | −0.607 m | +2.356 m |

The progressive response reached over 99% lock on a one-second hold in the unit check. The same raw 20% controller input produced 5.75% demand with one 11% steering dead zone in a standalone game.

Across two laps per input, dry at 30/60/120 Hz and 75% grip at 60 Hz, all 16 manual-path laps covered all 18 turns with four supports and no impacts, cuts or mid-lap resets. These tests use a scripted feedback policy. To compare like speeds, pair the same turn, lap, grip and rate only when measured entry speeds differ by at most 0.5 km/h.

| Matched entries | Count | Mean peak slip | Mean peak absolute offset | Mean minimum edge gap |
|---|---:|---:|---:|---:|
| Keys, 14 turns represented | 42/144 | 4.91° → 4.10° | 0.948 → 0.973 m | 5.399 → 5.341 m |
| Stick, 18 turns represented | 143/144 | 1.90° → 1.87° | 0.229 → 0.234 m | 6.087 → 6.093 m |

The smaller key response reduced slip. Average line accuracy did not improve in this subset. Entry speeds and subsequent corrections remain policy dependent.

### What changed with earlier braking?

Both 60 Hz late-braking runs entered Abbey at 196.8 km/h and hit Armco. The combined scripted cue response saw the warning at 80.19 m, braked at 104.99 m instead of 210.58 m and entered at 73.94 km/h without an impact. Each late run and deliberate straight-ahead crash emitted one independent manual wall event. No wall event appeared during paced laps. The cue depends on the surveyed radius, estimated grip and reaction time. Changing lines and off-track travel can reduce its accuracy.

The private 3840 × 2160 game window showed the countdown, hidden state and red warning. With W still held the warning appeared at 149.03 km/h with zero braking. S then produced braking. The game viewport had focus inside the isolated desktop. Windows application focus was false. Controller events were injected. No physical device or human driving result is implied.

## Contact timing

The original sampler used one constant mount velocity per render frame and at most 40 rays per wheel. At 350 km/h over 200 ms this gave 49 cm spacing. The old eight-substep Chaos ceiling also advanced at most 66.7 ms during that frame. The synthetic audit used a full elapsed hitch with constant average force, and its original reference used interval-start heights and retained the coarser result at convergence. Applying the corrected reference to the old model changes only two failure classifications.

The Ultra circuit now schedules edge crossings, fast vertical motion and long frames on the physics thread. A read-only spatial grid of the driveable triangles occupies about 25 MB. The substep callback starts from the current Chaos body, predicts eight common intervals with evolving heave, pitch, roll, velocity and tire forces, and sums the linear and angular impulses at the moving contact points. It commits each sum once. The game-thread force path is skipped there. Presentation reads completed state. The final visible hub still traces at the post-physics transform with 12 cm finite droop.

The solver limit is 24 steps of at most 1/120 s, covering 200 ms. A longer request can lose time and invalidate a timed lap. Each active step uses 32 wheel evaluations, up to 768 over the full catch-up. The active callback measured 0.0352 ms worst p99 and 0.310 ms worst eight-step sum across the three ground trials. These times include contact and powertrain work and exclude general engine scheduling, collision solving and presentation.

### Original C4 thresholds

Each row covers 3,072 cases per repetition. Counts are failing cases, with each case counted once. The 90° mirrors repeat equivalent geometry. The matrix covers 300/350 km/h, 15°/90°, both approaches, 32 translations of 1/3840 s, 30/60/120 Hz and 0/50/100/200 ms. The old results are from the saved baseline.

| Method | Clean | 50 ms | 100 ms | 200 ms | Worst positive / negative impulse error, N·s | Crest error |
|---|---:|---:|---:|---:|---:|---:|
| Fixed mount, previous | 0 | 0 | 36 | 180 | 1.693 / — | 16.796 mm |
| Fixed mount, revised | 0 | 0 | 0 | 0 | 0.058 / — | 2.115 mm |
| Synthetic, previous | 256 | 296 | 768 | 768 | 89.139 / 90.463 | 17.528 mm |
| Previous synthetic with corrected reference | 256 | 298 | 768 | 768 | 89.213 / 90.538 | 17.504 mm |
| Synthetic, revised | 0 | 0 | 0 | 0 | 2.460 / 1.953 | 2.345 mm |
| Moving Chaos chassis, revised | 0 | 0 | 0 | 0 | 2.333 / 1.957 | 2.388 mm |

The fixed rig uses real circuit collision against a 5 mm mesh scan. The NumPy test couples vertical motion at prescribed forward speed. The moving replay instead restores 100 ms of powered approach from a 120 Hz runway recording into paired dynamic boxes with the production mass, inertia, drivetrain, steering and suspension. One crosses the tessellated 1.03 m profile and its control has the same grip transition with zero height. Box collisions are disabled to isolate wheel response. Synthetic world deltas exercise real Chaos substeps. Every packet schedule advanced the same 108 solver steps. These are controlled fixtures, not wall-clock stalls during a human lap.

Each fine simulation doubles from 3,840 Hz until both signs of excess impulse and peak travel change by under 1%. All moving cases converged at 7,680 Hz, with maximum change 0.606%. The comparison uses the finer result. Each wheel crossed once. Maximum load error was 1.591%, maximum body vertical-speed difference 0.00183 m/s, and entry and exit brackets differed by at most 0.030 ms. The unchanged limits are 5% or 5 N·s, 5 mm, 10% load, 0.10 m/s and one outer step for event timing. Neither model showed a flight event on this kerb.

The separate grass drop had no tire force in free flight. Support returned at 0.3401 s versus 0.3440 s at 15,360 Hz. First-50-ms impulses were 1,123.1 vs 1,149.0 N·s front and 1,162.5 vs 1,188.6 rear, within 2.3% of reference. Across 25 ground scenarios per rate, non-drop wheel gaps were +0.143 to +0.146 mm, with no penetration or seam mismatch. Wet and worn kerbs, dynamic surfaces, tire deformation, packaged performance and independent real-car validation remain open.

## Combined regressions

Build and Check passed, including ten editor tests, smoke, probe and LapTest. Standalone LookInput, ManualStartup, ExitButton, ExitEsc and both offline stereo playback tests passed. The 4K test recorded 100 ms between ordinary log samples and separate resets. File rotation on startup was observed. The size limit was reviewed in code.

The 30/60/120/240 Hz runway runs passed the Ultra reference bands. Terminal speeds ranged from 361.770 to 361.774 km/h. At 120 Hz the 400 m result was 9.246 s at 253.05 km/h, averaging 251.28 km/h over the final 66 ft. Braking from 200 took 125.08 m. The revised substep interval rounds up to cover a nominal 120 Hz float tick in one step. The small timing differences from the [previous calibration measurements](IntegratedSU7.md) fall inside the existing gates.

Ten headless racing laps passed. The 60 Hz series was 157.221, 155.493, 156.184 and 156.141 s. Two sequential 1600 × 900 renders at 100% each completed in 157.221 s, with no chassis hits, support losses or recoveries. Epic averaged 122.43 FPS with 9.41 ms p99 frame time. High averaged 142.92 FPS with 8.25 ms p99. The prior build measured 123.01 and 141.34 FPS respectively. These are individual fixed-step runs with the deterministic mixer. They measure throughput at 900p. The separate 4K run verified display, controls and cue visibility.

## Reproduce

Run `Build.cmd` and `Check.cmd -ExistingBuild`. Use the [runway commands](UltraRuntime.md) to create fresh power logs, then run the following from the project root with Python, NumPy and PowerShell. Use a fresh batch number for later runs. `--old-model` and `--legacy` exercise the expected failures in the previous numerical model.

~~~powershell
python Tools/TestUltra.py --reference Saved/Ultra/straight30 Saved/Ultra/straight60 Saved/Ultra/straight120 Saved/Ultra/straight240
.\Tools\Vehicle\CheckGround.ps1 -C4 -Shots -OutputRoot Saved/ContactQA -ReplayLog Saved/Ultra/straight120/power.csv
python Tools/TestKerbSweep.py Saved/Ultra/straight120/power.csv Saved/SyntheticQA --repeat 2
.\Tools\ManualTrials.ps1 -Batch 8
python Tools/TestManual.py 8
~~~

The standalone client tests are `UnrealTour.Contact.ManualTurn` with and without `-TourTurnLeft`, and `UnrealTour.Contact.AdviceInput` with `-TourLookShots`. Use a 60 Hz fixed game step, `-game` and `Automation RunTests`. Run the advisory check in a separate test window because it sends simulated control input to that game.
