# Production Ultra drivetrain · measured gameplay

> Historical baseline before the motor-map revision. See [the 400 m calibration and regression report](UltraCalibration.md) for current results.

The SU7 now defaults to the Ultra envelope on the existing simulated Chaos box. The Max-derived visual mesh, axles and static radius are unchanged. `-TourLegacy` restores the old 1300 kg force model and display, as does Kestrel. Manual, probe, AI and the runway share `TourUltra::Step`. No change to benchmark cap validation. A calibrated game approximation cannot certify real-car performance.

## Reproduce on UE 5.9 Win64

Build with `Build.cmd` in a worktree whose module is free. Open `Play.cmd` for normal driving or run the editor executable with `-game -TourStraight` for a 10 km strip from the grid. For unattended evidence use fresh output folders and check the PASS text as well as process exit codes.

```powershell
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
foreach ($hz in 30,60,120,240) {
    $out = "$PWD\Saved\Ultra\straight$hz"
    New-Item -ItemType Directory -Path $out -ErrorAction Stop
    & $ue "$PWD\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep "-FPS=$hz" -TourStraight -TourStraightTest "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
    if ($LASTEXITCODE) { throw "UE failed at $hz" }
}
python Tools/TestUltra.py Saved/Ultra/straight30 Saved/Ultra/straight60 Saved/Ultra/straight120 Saved/Ultra/straight240
.\Check.cmd -ExistingBuild
```

`-TourPowerLog=<absolute.csv>` also works on Silverstone. Parent directory must exist. It records pre-step pose and velocity, inputs and forces applied for that frame, then the resulting modeled battery state. Regen is a subset of braking, positive DC power drains the pack. Road-wheel power includes modeled slip. The test uses actual longitudinal chassis velocity along +X and independently checks every consecutive world X displacement. Controller input is zero through 2 s, then full throttle for 60 s, coast for 10 s and full brake to <0.05 m/s. The fixture changes the surface and supplies input only. Level asphalt, no wind, 96% initial SOC, no pit speed logic or artificial velocity. No keyboard injection or rendered frames in these measurements.

## Evidence and calibration

One fixed-game-rate run per row with UE's normal substepping enabled. Times in seconds start at full pedal. Braking distances are interpolated from crossings during one continuous stop after coast, excluding reaction time. Peak and terminal (mean of last 5 s under full throttle) agreed within 0.01 km/h at all rates.

| Hz | 0–100 | 0–200 | 0–300 | 0–350 | Peak km/h | >300 s | >300 m | 100→0 m | 200→0 m |
|---|---|---|---|---|---|---|---|---|---|
| 30 | 2.390 | 5.375 | 10.804 | 15.156 | 363.702 | 49.133 | 4914.92 | 32.18 | 125.09 |
| 60 | 2.389 | 5.379 | 10.812 | 15.168 | 363.701 | 49.167 | 4917.78 | 32.20 | 125.15 |
| 120 | 2.389 | 5.380 | 10.816 | 15.174 | 363.700 | 49.175 | 4918.49 | 32.23 | 125.20 |
| 240 | 2.389 | 5.381 | 10.818 | 15.176 | 363.700 | 49.175 | 4918.51 | 32.23 | 125.20 |

Maximum lateral drift <1 mm, peak absolute yaw rate <0.01°/s and four hits throughout each run. This checks symmetry on a smooth surface only. At 120 Hz the car coasted 921.42 m from 363.70 to 303.14 km/h in 10 s without regen. Peak DC draw was 1228.29 kW, peak regen absorption 400 kW, ending SOC 83.33%. The model did not exhaust its excess-energy allowance on this run. The editor test `UnrealTour.Drive.ProductionUltra` checks sustained derating separately.

| 120 Hz point | Traction N | Air drag N | Rolling N | Driven wheel kW | Battery kW |
|---|---|---|---|---|---|
| 300 km/h rising | 12685 | 3063 | 337 | 1103.85 | 1228.28 |
| 350 km/h rising | 10942 | 4168 | 346 | 1103.85 | 1228.28 |
| Final plateau | 4842 | 4501 | 349 | 499.04 | 556.39 |

Traction minus scalar resistance at the plateau differs by about 8 N. Downforce follows body pitch while drag is horizontal. Useful tractive power at that point is about 489 kW before losses to road load. Motor RPM taper and slip set the plateau. The 600 kW continuous DC assumption would support this modeled requirement.

[Production announcement](https://www.mi.com/uk/discover/article/?id=4361) gives 1548 PS peak, 350 km/h design, 5.86 s to 200 and 30.8 m from 100. [Later production wording](https://www.mi.com/ke/discover/article/?id=5205) subtracts a foot for the 1.98 s to 100 claim. At 120 Hz the simulation takes 2.159 s after one foot. [Autohome's production test](https://www.autohome.com.cn/drive/202503/1304491.html) gives 2.36/5.82 s to 100/200. Lowering assumed dry grip from 1.30 to 1.22 moved the simulated 0–100 from about 2.25 to 2.39 s. **Still optimistic at higher speeds.** The simulation reaches 200 about 0.44 s early. The held-out 400 m result is 8.972 s and 272.32 km/h versus 9.13 s and 253.25 km/h, missing the planned trap window by 11.07 km/h beyond tolerance. Keep this miss visible pending dynamometer, loss and distance data. Their 33.98 m stop and the OEM claim bracket the simulation. Test surfaces, timing protocols, loads and weather differ.

## Parameters and integration

- [2025 standard car data](https://ai.autohome.com.cn/series/7915/params) supplies 2360 kg curb plus an assumed 75 kg driver, 288 kW/500 N·m front and 850 kW/1270 N·m split equally at rear, nominal 93.7 kWh. See [the design ledger](VehiclePhysicsPlan.md) for provenance and ranges. V8s maximum 27,200 rpm, provisional 21,000 rpm V6s family value. Ratios 7.5/9.5, 0.35 m rolling radius, full power until the last 3% of RPM, 0.928 motor/inverter, 0.97 gears and 0.80 recovery are estimates.
- The 1330 kW peak and 800 kW at 20% SOC are published maxima. Assume 90 kWh usable, 2 kW auxiliaries, 15 s at peak above 600 kW sustained with up to 50 kW recovery of the overload allowance. This is an energy proxy without a temperature model. Brakes use assumed 4500/2500 N·m per front/rear wheel and blend regen up to 0.6 g and 400 kW when accepted.
- Rolling coefficient 0.013, CdA 0.72 m², downforce area 0.48 m² at 40% front share and density 1.225 kg/m³ are provisional. Spring, damper and bump load bound scale with mass. Patch forces induce load transfer in Chaos. The static box and the original contact geometry limit fidelity.
- Load-sensitive friction circle with lateral priority and estimated longitudinal slip up to 10%, open front differential, individual rear drives and 0.50 off-asphalt grip. Ideal traction and brake limiting stand in for dynamic TC and ABS. No rotating inertia, independent wheel lock, motor thermal model, reverse gear or wet tire data. State updates at pre-physics game ticks. Fixed-rate checks do not prove hitch independence.
- Merge the wheel worker's support queries, load diagnostics and final hub poses into `TourMode.cpp` while retaining both collection and application passes. Preserve `-TourStraight` in `Track/TourTrack.cpp` ahead of venue construction. Merge HUD RPM/direction into `TourDisplay.cpp` and expose `Powertrain` and `Battery` to audio. Never add the older drag or tire force a second time. The original lane probe inputs remain intact. Ultra needs 10.5 s for the higher approach speed with an added >140 km/h and <95 m braking gate. Legacy retains 9 s.
- **Pending on merged surfaces:** all 3072 C4 cases from the plan. Cross a 1.03 m raised kerb at 300/350 km/h, 15°/90°, both sides, 32 phases, 30/60/120 Hz, clean and 50/100/200 ms stalls. Require zero missed intersections, compare impulse, travel and genuine lift to fine reference steps. This branch's flat support cannot certify those results.
