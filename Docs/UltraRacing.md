# Silverstone racing driver with Ultra physics

> Historical baseline before the motor-map revision. See [the 400 m calibration and regression report](UltraCalibration.md) for current results.

**At the same 173 km/h cap**, median flying time fell from 224.167 to 162.287 s (27.6%). With no requested racing cap, the median was 156.040 s. These results include both line choice and changes in how the controller brakes and accelerates.

## Integration sequence

Apply the independent powertrain commit `3241286` first. The subsequent integration incorporates `e0e956a` from `orca/racing-driver`, so omit a second cherry-pick of that source commit. Retain the common controls and physics loop and the `TourPowerLog.cpp` module. The only racing commands are throttle, brake and steering. Driver selection does not change the mechanical model or add grip.

`FVehicleEnvelope::UseUltra` reads the same mass, motor map, gearing, rolling radius, friction reference, drag and rolling terms as the car. The planner estimates slip for the power ceiling, uses the lower coupled motor redline, and converts force fraction back through the progressive pedal curve. The driver samples available DC power each tick. The periodic speed plan is a prediction made at startup. It does not replan the whole lap as battery conditions change. Tire loads, downforce and lateral demand bound the actual result in the common pawn. The planner's brake capacity assumes the same front and rear wheel-torque limits as the powertrain. The original Legacy estimates remain available.

`-TourAI` selects the racing driver. Add `-TourAILaps=N` to record and exit. `-TourAILaps=N` alone retains the original benchmark driver and 100–173 km/h cap logic. `-TourCap=120` explicitly caps either driver. `-TourGripScale=0.8` reduces tire capacity **in gameplay and planning** for Ultra. Its range is 0.6–1.0 and its default is 1. This scalar is a test of lower grip, not a validated wet-surface map. `-TourAIGridOffsetM=-4` or `4` changes the initial grid slot for bounded runs. No repositioning between laps. The interactive driver inherits the racing branch's recovery flag and no automatic teleport. Long runs consume charge and can slow as SOC falls.

## Gameplay measurements

Win64 Development Editor, UE 5.9, NullRHI, no sound, fixed game dt. Dry Ultra default, 96% SOC, 2435 kg, same Silverstone geometry as `bae93c6`. A standing lap is followed by consecutive flying laps. The baseline used the original driver with `-TourAI -TourAILaps=4` on `3241286`, before driver selection changed. The integrated benchmark with `-TourAILaps=2 -TourCap=173` repeated the first two baseline times to a millisecond. No evidence here establishes real Ultra lap pace.

| Driver and condition | Standing s | Flying s | Peak km/h, all laps | Min estimated edge gap m |
|---|---|---|---|---|
| Original 173, 60 Hz | 226.228 | 224.167 / 224.167 / 224.168 | 172.52 | 4.774 |
| Racing 173, 60 Hz | 164.455 | 162.289 / 162.287 / 162.250 | 172.03 | 0.778 |
| Racing 120, 60 Hz | 194.984 | 193.488 | 118.56 | 0.781 |
| Racing uncapped, 30 Hz | 156.490 | 156.050 / 156.013 | 281.96 | 0.793 |
| Racing uncapped, 60 Hz | 156.449 | 156.083 / 156.040 / 155.969 | 281.77 | 0.776 |
| Racing uncapped, 120 Hz | 156.453 | 156.097 / 156.062 | 281.65 | 0.768 |
| Racing −4 m, 60 Hz | 156.848 | 156.079 | 281.81 | 0.783 |
| Racing +4 m, 60 Hz | 156.626 | 156.074 | 281.69 | 0.783 |
| Racing 80% grip, 60 Hz | 198.519 | 195.266 / 195.266 | 236.86 | 0.992 |

`Tools/TestRacingDriver.py` checks every recorded frame for four contact hits, lap validity, no chassis hits or recovery requests, complete sectors, positive clearance of a 5 × 2 m footprint against the road survey and game PASS. Clearance is a geometric estimate using car yaw and a nearest-segment width. Each 60 Hz representative lap below is the first flying lap. Sectors are interpolated at the existing HUD split bins. Brake time counts input above 3% and includes partial braking.

| Mode | Sectors s | Braking s | Peak brake | Flying peak km/h |
|---|---|---|---|---|
| Original 173 | 70.691 / 90.356 / 63.120 | 38.13 | 0.371 | 172.52 |
| Racing 173 | 49.186 / 65.771 / 47.331 | 62.07 | 0.457 | 172.00 |
| Racing uncapped | 47.432 / 64.038 / 44.613 | 75.95 | 0.444 | 243.25 |
| Racing 80% grip | 59.622 / 80.867 / 54.777 | 98.03 | 0.251 | 236.85 |

The first uncapped lap peaks at 281.77 km/h near 4470 m. The three flying peaks are 243.25, 243.31 and 243.26 km/h. The provisional burst allowance is at zero for about 16% of each flying lap versus 2.3% of the standing lap. Ending SOC is 56.41% versus 75.15% for the original driver over four laps. These estimates depend on the provisional battery and tire models. A 300 km/h lap peak is not a target. See [the independent straight report](UltraRuntime.md) for the 363.70 km/h measurement, force and power balances and the 400 m calibration miss.

## Regression results

The integrated Development Editor build and `Check.cmd -ExistingBuild` succeeded. All eight UnrealTour editor tests reported Success, including RacingPlan and ProductionUltra. Smoke passed. Probe reached 161.086 km/h, braked in 78.807 m and ended at zero. LapTest took 261.245 s with 0.925 m maximum error and zero contact loss. The earlier Legacy probe at 120 Hz retained its original 9 s schedule and passed. The check logs contain unrelated startup errors including a busy local MCP listener on port 8000. No interactive test or controller hardware was exercised.

## Reproduce and merge

Use the following PowerShell in this project after building. Choose a fresh output directory. To test the original benchmark after integration omit `-TourAI`. Adjust FPS, lap count, explicit cap, offset and grip as in the tables.

```powershell
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$out = "$PWD\Saved\Ultra\rerun60"
New-Item -ItemType Directory -Path $out -ErrorAction Stop
& $ue "$PWD\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep -FPS=60 -TourAI -TourAILaps=4 "-TourOutput=$out" "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
python Tools/TestRacingDriver.py $out
```

The raw evidence is local to `physics-plan/Saved/Ultra`. Use `baseline60`, `default60`, `matched60`, `cap60`, `race30`, `race60`, `race120`, `left60`, `right60` and `less60`. Each has `game.log`, `telemetry.csv` and `power.csv`. `straight30/60/120/240` are separate folders by rate. The integrated `confirm120/power.csv` matched `straight120/power.csv` byte for byte.

For the playable build resolve `TourMode.h/.cpp` includes, BeginPlay, raw commands, tire sampling and force application as one pipeline. Preserve the wheel branch's actual surface lookup and final world-space wheel poses, then pass the per-wheel loads, slip, surface and grip scale into the Ultra step. Retain the visual and audio consumers, and use the new powertrain state as their source. Preserve the runway's constructor and early mesh branch in `Track/TourTrack.cpp`. Rebuild, rerun both Python checkers and the editor suite, including the calibrated lane-change timing. Run the full C4 matrix only after the merged contact system can sample the merged kerbs. No collision, kerb, off-road or frame-hitch validation is inferred from these flat-branch laps.
