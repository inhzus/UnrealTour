# Huracan GT3 | studio and driving review

![Iron Dames number 83 on a graphite sweep](renders/front34.jpg)

The original Iron Dames pink, black graphics and green number boards remain
intact. A darker backdrop, controlled edge reflections and light across the
wheel faces separate the panels without adding another accent colour.

| View | Introduction at ba6ac69 | Current |
|---|---|---|
| Front quarter | ![Original front](before/front34.jpg) | ![Current front](renders/front34.jpg) |
| Front wheel | ![Original wheel](before/wheel_front.jpg) | ![Current wheel](renders/wheel_front.jpg) |
| Silverstone | ![Original track](before/01_front34_low.jpg) | ![Current track](ingame/01_front34_low.jpg) |

## What changed

- The original dark wheel shots obscured the caliper and centre lock. A low
  side panel and wider lenses show the hardware and tire shoulders. A circular
  sweep removes the abrupt floor boundary. A narrow roof panel and separate
  wing, splitter and diffuser lights shape reflections. The final 16 views use
  Cycles at 1600 by 900, 48 samples, AgX and a denoised output.
- The masked body retains its cutouts, normal map and packed roughness and
  metallic data under a coat of weight 0.38 and roughness 0.19. Single-UV
  surfaces have a roughness floor of 0.16, raised to 0.54 for rubber. Glass
  uses 0.91 times source alpha and 1.05 emissive strength. The brake slot
  keeps the separate 2.4 to 9.0 response.
- The studio uses source maps and an approximation of the coat. Inspect
  [left profile](ingame/03_left_profile.jpg), [rear](ingame/05_rear.jpg)
  and [moving chase](ingame/10_autodrive_1800m_hud.jpg) for actual Unreal
  shading. The first two cold captures showed shader fallback and were
  replaced after warm-up. There are 11 track frames including three stations.
- [Rear comparison](comparisons/rear34_vs_reference.jpg) and
  [front comparison](comparisons/front34_vs_reference.jpg) now use crops
  that include the car. Five sheets can be regenerated from tracked photos.
  Perspective, year and trim differences limit dimensional comparisons.

## Mesh and cost

Full-detail geometry remains at 818,327 triangles across nine meshes. The
studio views showed no clear reason to alter the silhouette, panel seams,
wing supports or hub positions. The revised exporter packs UVs into float
buffers. A second full export matched the manifest from the unpacked export.
All 19 regenerated PNGs matched their prior SHA-256 hashes. The new balanced
export has 507,470 triangles, about 38% fewer. It was neither imported nor
timed in Unreal. Its distant-view benefit and transition quality remain open.

Only the four master materials and seven instances changed in LFS. The GT3
asset directory grew from 74,209,917 to 74,213,292 bytes, **+3,375 bytes**
net. The eleven new LFS objects total 79,738 bytes. JPEG review images are
ordinary Git files. See [pipeline](Pipeline.md) for the regeneration procedure.

## Runtime integration

Local main through 73e332d supplies the braking fixes and Step 2 footprint
solver. Each catalogue entry carries a physics profile. Layout conversion,
aliases, names, dimensions, asset paths, finish and camera offsets live in
the registry. Driver and HUD follow the entry actually loaded by the body.
The planner reads the current compound and drivetrain. Its original 42%
corner-exit allowance remains deliberately conservative relative to the
58% static rear load. The SU7 keeps its 35 cm loaded radius and 36 cm visual
hub height. The fixed-wing evaluator takes drag, downforce and balance from
the profile. Both active cars share brake and tire initialization. The GT3
disables regeneration and EV launch control and supplies its own brake bias.

The sound frame carries the selected redline. Ignition cut starts at 8,480 rpm
on GT3 and 8,080 rpm on SU7. The shared racing-six voice remains. The
[menu contract](MenuIntegration.md) covers selection, credits and preview
assembly. Menu code belongs to the separate integration branch.

## Validation on Windows and UE 5.9

| Check | Result |
|---|---|
| Build.cmd and Check.cmd | Exit 0, 52 automation successes including ActiveDefaults, ContactFootprint, Vehicle.GT3 and Drive.GT3Profile |
| SU7 smoke / probe / lap | Four contacts, 156.407 km/h probe peak, 261.874 s lap, 0.805 m maximum error, no contact loss |
| SU7 racing driver | 138.431 and 137.911 s, 271.1 km/h peak, no contact loss |
| GT3 smoke / racing driver | Four contacts, 142.857 and 139.762 s, 268.7 km/h peak, 5.084 m maximum error, no contact loss |
| GT3 capped AutoDrive | One lap at 60 Hz, 173 km/h cap, 228.983 s simulation time, no contact loss |
| GT3 rendered AutoDrive | Passed with captures at 150, 800 and 1,800 m |

Additional tests check catalogue aliases, wheel asset naming, SU7 motor power
and effective radius, active GT3 footprint contact and limiter behaviour.
Raw logs remain under Saved (buildB, checkB, smokeB, aiB, benchB and shotsA).
The track photos preceded the final audio, SU7 radius and body lookup cleanup.
The GT3 smoke, two racing laps and capped benchmark were repeated afterwards.

## Frame rate

RTX 5070 Ti, UE 5.9, offscreen, Scalability 3, fixed 60 Hz simulation.
Each sample measures 300 rendered frames. [MeasureGT3.ps1](../../Tools/Vehicle/MeasureGT3.ps1)
alternated cars and sampled competing editor, Blender and compiler processes
every 1.5 seconds. The GT3 warm-up at each resolution and any overlapping
samples were excluded. Logs and runs.csv are in Saved/GT3Vehicle/fps-final.

| Pixels | SU7 runs | GT3 runs | SU7 / GT3 | GT3 gap | Original SU7 / GT3 |
|---|---|---|---|---|---|
| 1600 x 900 median | 108.74, 107.60, 109.27 | 105.86, 106.39, 105.70 | 108.74 / 105.86 | -2.65% | 103.44 / 101.50 |
| 3840 x 2160 mean | 44.75, 44.79 | 44.50, 44.67 | 44.77 / 44.59 | -0.41% | 44.32 / 43.77 |

Both cars share the merged physics changes. These small samples measure
whole-game throughput. Differences between sessions cannot be attributed
to the new materials alone.

## Limits and attribution

Source resolution limits small sponsor lettering. The rear fascia remains
dark in track shade, and overlapping glass and lens surfaces can sort
differently in Unreal. No new carbon weave, mesh replacements, paint variants
or independent disc shaders were added. Gear ratios, aero and CG calibration
are estimates. Launch and differential action remain simplified and there
is no reverse gear. See [vehicle details](Vehicle.md) for the calibration.

[Lamborghini Huracan GT3](https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110)
by [toddeppe](https://sketchfab.com/toddeppe), adapted under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Changes include
normalization, split running gear, remapped PBR materials and studio lighting.
[Photo credits and crop details](References.md) apply separately.
