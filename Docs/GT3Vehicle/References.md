# GT3 references and sources

## Sketchfab model

- **Lamborghini Huracan GT3** by **toddeppe** (https://sketchfab.com/toddeppe)
- Model page: https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110
- UID: `96b91c8d81ba4152bb4c7e3c0e59a110`
- Licence: [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)
  (metadata: `"license": "CC-BY-4.0"`, embedded in `scene.gltf` extras)
- Download: glTF archive 72.7 MiB, package 93.3 MiB, 6 PBR materials,
  19 textures, 818,329 glTF triangles (Sketchfab metadata: 818,334 faces).
- Local copy and attribution record (git-ignored): `Saved/GT3Vehicle/source/`
  with `ATTRIBUTION.txt` / `ATTRIBUTION.json`.

## Real car: Lamborghini Huracan GT3 EVO2

| Parameter | Value used / reference | Source |
|---|---|---|
| Engine | 5,204 cc naturally aspirated V10, mid-rear | 51GT3 database, Lamborghini Squadra Corse |
| Power | 470 kW (640 PS) at 8,250 rpm | [51GT3 Huracan GT3 EVO spec](https://51gt3.com/th/cardb/details/lamborghini-huracan-gt3-evo-gt3), [HeadLight Magazine](https://www.headlightmag.com/2022-05-04-new-cars-worldwide-lamborghini-huracan-gt3-evo2/) |
| Torque | 570 Nm at 6,500 rpm | [51GT3](https://51gt3.com/th/cardb/details/lamborghini-huracan-gt3-evo-gt3) |
| Gearbox | 6-speed sequential (Hör), 3-plate clutch, mechanical locking differential, RWD | HeadLight Magazine, [Lamborghini Super Trofeo 2022 brochure](https://www.lamborghini.com/sites/it-en/files/DAM/lamborghini/Squadra%20Corse/super%20trofeo/europa/pdf/2022/Brochure_SuperTrofeo_2022_EU_low.pdf) |
| Weight | 1,250 kg base; SRO BoP min 1,250 + 80 kg ballast = 1,330 kg without driver | [SRO BoP Chang 2024](https://www.gt-world-challenge-asia.com/documents/notice/665/SRO+Balance+of+Performance+FIA+GT3+cars+2024+CHANG++11052024.pdf), [ADAC BoP Lausitzring](https://media.adac-motorsport.de/dl.php?dID=2,14&fID=95512) |
| Dimensions | 4,555 x 2,050 x 1,103 mm (JLOC SUPER GT sheet); model: 4,660 x 2,050 body / 2,192 with mirrors x 1,170 roof (1,569 with antenna) | [JLOC / SUPER GT machine sheet](https://supergt.net/en/team_detail/2026-jloc) |
| Wheelbase | 2,648 mm (JLOC); model measured 2,650 mm | JLOC, model manifest |
| Track | 1,680 mm front / 1,640 mm rear (JLOC); model hubs 1,598 mm | JLOC, model manifest |
| Weight distribution | ~42 / 58 front/rear | [Project Motor Racing: 2022 Huracan GT3 Evo2](https://projectmotorracing.com/newsArticle.php?articleCode=ODVhN2Q1ZjU0), [fr.wikipedia Lamborghini Huracan GT3](https://fr.wikipedia.org/wiki/Lamborghini_Hurac%C3%A1n_GT3) |
| Front aero | Carbon floor with Zylon, new diffuser and STO-inspired aluminum rear-wing pillars; more downforce than GT3 EVO | [Lamborghini Squadra Corse press release](https://media.lamborghini.com/english/motorsport/lamborghini-gt3/lamborghini-squadra-corse-presents-the-new-hurac-n-gt3-evo2--the-racing-version-of-hurac-n-sto/s/95859c45-d6d3-4813-9072-8e4e290f5e67) |
| 2024 LMGT3 context | GT3 cars balanced by BoP; Huracan LMGT3 EVO2 entry | [European Le Mans Series: Comparing the 2024 LMGT3 contenders](https://www.europeanlemansseries.com/en/news/comparing-the-2024-lmgt3-contenders-65d606a73ee2c517ecf9f615/11565) |

### Modelling notes and where estimates were used

- The model's measured wheelbase (2.64999 m), tire radii, track and overall
  length agree with the published car to within a few centimetres. The game
  layout uses the model-measured values (2,650 mm wheelbase, 42/58 split,
  1,598 mm track, 340 mm normalized rolling radius).
- Power/torque/gearbox ratios: peak power 470.7 kW and peak torque 570 Nm are
  from the published data; the torque curve shape (plateau 4.2-7.0k rpm,
  tapering to 545 Nm at 8,250 rpm and soft-cut at 8,600 rpm), the six gear
  ratios and the 4.37 final drive are engineering estimates chosen to match
  the published 640 PS / 570 Nm envelope, a ~290 km/h redline top speed and a
  3.3 s 0-100 km/h launch on slicks. Real GT3 ratios are team/BoP-specific and
  not public.
- Aero map: fixed-wing ClA = 2.40, CdA = 0.95, 44% front balance, 2.65 m
  wheelbase and 1.537 m CG-from-front-axle are estimates for a GT3-class
  mid-engine car (no public ClA/CdA curve is available); they sit between the
  SU7 road-car map (ClA 0.48, CdA 0.72) and typical GT3 downforce levels.
- CG height is not modelled directly; the active physics uses the same
  roll/pitch inertias as the SU7 chassis box scaled to the GT3 mass and
  230 x 100 x 30 cm collision box.

## Reference photos (comparison only, not part of the game build)

Downloaded from Wikimedia Commons for side-by-side shape/livery comparison.
They remain under their own licences (CC BY-SA); no photo pixels are included
in the game assets.

| Local file | Commons title | Author | Licence |
|---|---|---|---|
| `references/ref_01_wgi23_02.jpg` | [Iron Dames Lambo WGI23 02.jpg](https://commons.wikimedia.org/wiki/File:Iron_Dames_Lambo_WGI23_02.jpg) | SmackJam | CC BY-SA 4.0 |
| `references/ref_05_wgi24_01.jpg` | [Iron Dames WGI24 01.jpg](https://commons.wikimedia.org/wiki/File:Iron_Dames_WGI24_01.jpg) | SmackJam | CC BY-SA 4.0 |
| `references/ref_06_wgi24_02.jpg` | [Iron Dames WGI24 02.jpg](https://commons.wikimedia.org/wiki/File:Iron_Dames_WGI24_02.jpg) | SmackJam | CC BY-SA 4.0 |
| `references/ref_07_wgi24_03.jpg` | [Iron Dames WGI24 03.jpg](https://commons.wikimedia.org/wiki/File:Iron_Dames_WGI24_03.jpg) | SmackJam | CC BY-SA 4.0 |
| `references/ref_04_wgi23_07.jpg` | [Iron Dames Lambo WGI23 07.jpg](https://commons.wikimedia.org/wiki/File:Iron_Dames_Lambo_WGI23_07.jpg) | SmackJam | CC BY-SA 4.0 |
| `references/ref_03_wgi23_05.jpg` | [Iron Dames Lambo WGI23 05.jpg](https://commons.wikimedia.org/wiki/File:Iron_Dames_Lambo_WGI23_05.jpg) | SmackJam | CC BY-SA 4.0 |
| `references/ref_08_spa24_85.jpg` | [2024 6 Hours of Spa-Francorchamps Iron Dames Lamborghini Huracán GT3 Evo2 No.85 (DSC02627).jpg](https://commons.wikimedia.org/wiki/File:2024_6_Hours_of_Spa-Francorchamps_Iron_Dames_Lamborghini_Hurac%C3%A1n_GT3_Evo2_No.85_(DSC02627).jpg) | MarcelX42 | CC BY-SA 4.0 |
| `references/ref_09_spa24_85.jpg` | [Iron Dames - Lamborghini Huracan LMGT3 Evo2 -85 (53814566497).jpg](https://commons.wikimedia.org/wiki/File:Iron_Dames_-_Lamborghini_Huracan_LMGT3_Evo2_-85_(53814566497).jpg) | Kevin Decherf | CC BY-SA 2.0 |

Note: the real 2023/2024 IMSA/WEC Iron Dames cars ran #83/#85 with the same
pink/black/green "Race to Inspire" livery family; the Sketchfab model carries
the #83 livery with Michelin tire markings.

## Project references

- Su7 Ultra model pipeline and quality bar: `Tools/Vehicle/SU7.md`,
  `Docs/SU7Ultra/VehicleUpgrade.md`, `Docs/SU7Ultra/SketchfabEvaluation.md`.
- Active physics, braking overhaul and drivetrain-aero documentation:
  `Docs/PhysicsUpgrade.md`, `Docs/BrakingResults.md`,
  `Docs/DrivetrainAeroModel.md`, `Docs/UltraRuntime.md`.
- Sketchfab tooling and policy: `Tools/Sketchfab/README.md`.

## Comparison sheets

The profile sheets use ref_01 (mirrored for the left view), the front
three-quarter sheet uses ref_03 and both rear sheets use ref_04. The latter
shows a rear quarter. The cropped SmackJam photographs retain
[CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/).
Use them to compare stance, wing placement and livery, allowing for the
different perspective and focal length. The upper panels are Blender views
of toddeppe's model under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
