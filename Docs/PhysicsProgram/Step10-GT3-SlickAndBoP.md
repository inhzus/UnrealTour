# Step 10 | Huracán GT3 EVO2 slick and restricted V10

The GT3 now uses a separate DHE-style slick. Peak dry μ rises from 1.44 to 1.58 with load slope 0.104 and light-load cap 1.04. The 72–102 °C window, combined-slip law and staggered load references remain in place. The original 25.5/14.5 kN/m bar split retains rear stability. The 112 bar master and 7.1% ABS target provide braking headroom below the 10% peak slip. SU7 retains its original compound and powertrain.

The restricted curve falls from 554 N·m at 5,750 rpm to 520 N·m at 7,800 rpm, giving 424.74 kW (577.5 PS) peak versus 470.7 kW. The model uses crank torque and the existing drivetrain and aero equations throughout.

## Evidence and limits

[Pirelli’s 2022 technical announcement](https://press.pirelli.com/2022-pirelli-motorsport-season-presentation/) identifies DHE as the outgoing GT3 slick. [British GT](https://www.britishgt.com/news/1128/pirelli-presents-the-p-zero-dhg-for-gt-racing) documents the later DHF and DHG generations. The [EVO2 technical profile](https://api.lemans.racing/en/cars/lamborghini-huracan-gt3) places restricted power near 550 hp. No public DHE force curve, Silverstone EVO2 dyno sheet or matching corner-G telemetry was verified. These are simulation estimates fitted to the requested 1.58–1.62 μ, 1.8–2.3 g and 415–435 kW bands. The combination spans different tire eras.

## Silverstone GP

Lap 2 of two fixed 60 Hz AI laps. Step 9 predates the new racing planner on fa5b164, so the comparison includes driver changes. Flying time 140.883 → 132.800 s, peak lateral 1.37 → 1.64 g, braking 2.00 → 1.75 g, contact-loss frames 0 → 0. The driver does not reach the controlled sweeper limit.

| Corner | Step 9 entry / minimum / exit (km/h) | Step 10 entry / minimum / exit (km/h) |
|---|---:|---:|
| Abbey | 147.4 / 124.9 / 145.6 | 162.8 / 131.1 / 155.9 |
| Farm | 171.0 / 161.4 / 175.9 | 178.5 / 175.3 / 190.1 |
| Village | 94.6 / 67.8 / 99.8 | 103.0 / 69.1 / 114.9 |
| The Loop | 89.4 / 59.4 / 96.6 | 96.1 / 61.8 / 114.4 |
| Aintree | 130.2 / 119.5 / 145.4 | 148.4 / 128.2 / 158.6 |
| Brooklands | 135.0 / 90.6 / 122.6 | 148.2 / 93.2 / 135.2 |
| Luffield | 109.1 / 83.9 / 138.9 | 116.9 / 86.8 / 152.0 |
| Woodcote | 141.8 / 141.8 / 204.6 | 154.7 / 154.7 / 218.4 |
| Copse | 181.1 / 125.3 / 158.0 | 205.9 / 132.8 / 165.3 |
| Maggotts | 220.2 / 119.3 / 141.9 | 231.8 / 127.0 / 150.9 |
| Becketts | 154.8 / 101.0 / 129.8 | 162.5 / 104.8 / 139.2 |
| Chapel | 139.9 / 139.9 / 184.1 | 148.5 / 148.5 / 190.9 |
| Stowe | 171.3 / 115.0 / 148.2 | 192.9 / 120.9 / 158.7 |
| Vale | 91.6 / 66.5 / 85.0 | 99.0 / 67.1 / 96.5 |
| Club | 89.5 / 68.7 / 160.1 | 102.1 / 69.3 / 170.3 |

| Straight | Step 9 peak (km/h) | Step 10 peak (km/h) | Target (km/h) |
|---|---:|---:|---:|
| Hamilton Straight | 231.4 | 234.0 | 232.0–246.0 |
| Wellington Straight | 247.7 | 247.4 | 245.0–258.0 |
| Hangar Straight | 264.1 | 262.7 | 255.0–265.0 |

## Repeatable checks

Run `Check.cmd` and the Step 9 capture commands with a fresh output directory per vehicle. Use `-TourCar=GT3` or `-TourCar=SU7` and the corresponding report profile. Run `python Tools/SilverstoneCornerBench.py --self-test` before comparing the lap-2 reports.

- `GT3Step10SlickGrip` measured 1.66, 1.83 and 1.98 g at nominal 180, 220 and 250 km/h. The lateral force peak stayed at 7°, with 73.4% retained under combined slip. Flying-lap left-front tread went from 75.5 to 74.6 °C.
- `GT3Step10BoPPower` measured 263.93 km/h from 195 km/h over 562 m and 253.26 km/h from 165 km/h over 520 m. These controlled full-throttle tests complement the AI lap.
- `GT3Step9FeelStabilityBraking` measured warm 100→0 and 200→0 stops of 28.13 and 98.89 m. From 250 km/h, front travel reached 3.14 cm and visual drop 3.04 cm against 3.70 cm of SM_GT3_Shell clearance, leaving 5.6 mm minimum margin.
- ForceGraphReport passed all ten gates on both cars. DriverAssistBench passed 130 GT3 checks and 133 SU7 checks on the pre-rebase SU7 control. On fa5b164, Medium SU7 retained the physics checks but took 139.576/139.089 s against 138.936/138.417 s limits. High missed ABS and TC gates. No thresholds or SU7 parameters changed.
