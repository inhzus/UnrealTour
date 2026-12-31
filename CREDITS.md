# UnrealTour asset credits

## Silverstone

[Silverstone Circuit 2024 layout](https://sketchfab.com/3d-models/silverstone-circuit-2024-layout-bbaf4b12d5244c76998fd44f771fc0b3)
by [Dave Love SketchFab (@Tyler_Dave)](https://sketchfab.com/Tyler_Dave)
is licensed under [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
The supplied archive contained a Blender-exported GLB and textures. The
[model listing metadata](https://api.sketchfab.com/v3/models/bbaf4b12d5244c76998fd44f771fc0b3)
identifies the author and license version.

UnrealTour extracted and resampled the GP centreline and road widths, set
the circuit length to 5.891 km, aligned the timing line and flattened the
venue to a common driving plane. We selected, converted and recoloured
venue meshes and textures, rebuilt the driving surface, kerbs, timing
marks, collision and vegetation, and added new materials and lighting.
The original archive and reference photographs are excluded from the repository.

The timing split locations follow the [FIA Silverstone circuit map](https://www.fia.com/system/files/decision-document/2025_silverstone_event_-_circuit_map_-_silverstone_2025_0.pdf).
No endorsement by the model author, circuit or racing series is implied.

## English parkland trees

Three trees downloaded through Sketchfab's downloadable-model API are placed
as Nanite instanced trees around the circuit. All are licensed under
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/);
the original downloads and `ATTRIBUTION.txt`/`ATTRIBUTION.json` records stay in
the git-ignored `Saved/Sketchfab/` tree and small attribution copies are kept in
`Docs/TrackUpgrade/sketchfab/`.

- [Beech tree](https://sketchfab.com/3d-models/beech-tree-0983d8933531491f9be71c669e8a907b)
  by [evolveduk](https://sketchfab.com/evolveduk) — CC Attribution 4.0.
- [Realistic Tree Pack — Oak, Birch, Pine & Willow](https://sketchfab.com/3d-models/realistic-tree-pack-oak-birch-pine-willow-57b29f264f6b49fa8e15f59d56986d7c)
  by [sattorov-murodjon](https://sketchfab.com/sattorov-murodjon) — CC Attribution 4.0
  (the spreading English oak from the pack is used).
- [Oak tree](https://sketchfab.com/3d-models/oak-tree-3dc59560f2d24345bdbe65c44636453b)
  by [massive-graphisme (@greg-l)](https://sketchfab.com/greg-l) — CC Attribution 4.0.

`Tools/Track/BuildParklandTrees.py` joins each model into a two-slot mesh
(bark/leaves), re-centres it on the trunk base, scales it to 10 m tall and
resizes textures to at most 1024 px. `Tools/Track/ImportParklandTrees.py`
rebuilds the masked leaf/bark materials and imports the Nanite static meshes.
The original geometry and textures were modified for scale, atlas size and
material response; no endorsement by the authors is implied.

## Wave 2A botanical trees & woodland shrubs (Silverstone, Spa & Suzuka)

Six further botanical species downloaded through Sketchfab's downloadable-model
API (`Tools/Sketchfab/sketchfab.ps1`) on 2026-12-27 replace procedural prism
trees and blobby fir/shrubs across Silverstone GP, Spa-Francorchamps and Suzuka
GP. All six are licensed under
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/);
raw downloads and `ATTRIBUTION.txt`/`ATTRIBUTION.json` records remain in
git-ignored `Saved/Sketchfab/`, with attribution copies stored in
`Docs/TrackUpgrade/sketchfab/`:

- [Spruce](https://sketchfab.com/3d-models/spruce-a50a5df3164246a5af97992cec33a143)
  by [evolveduk](https://sketchfab.com/evolveduk) — CC Attribution 4.0
  (UID `a50a5df3164246a5af97992cec33a143`, `SM_BotanicalSpruce`).
- [Pine Tree](https://sketchfab.com/3d-models/pine-tree-d45218a3fab349e5b1de040f29e7b6f9)
  by [evolveduk](https://sketchfab.com/evolveduk) — CC Attribution 4.0
  (UID `d45218a3fab349e5b1de040f29e7b6f9`, `SM_BotanicalScotsPine`).
- [Birch tree](https://sketchfab.com/3d-models/birch-tree-aa842dffd9654d33b8b91170ce83c172)
  by [evolveduk](https://sketchfab.com/evolveduk) — CC Attribution 4.0
  (UID `aa842dffd9654d33b8b91170ce83c172`, `SM_BotanicalSilverBirch`).
- [Fir tree](https://sketchfab.com/3d-models/fir-tree-3f39aa5485e94477a36b435f7a1a8b54)
  by [evolveduk](https://sketchfab.com/evolveduk) — CC Attribution 4.0
  (UID `3f39aa5485e94477a36b435f7a1a8b54`, `SM_BotanicalSugiCedar`).
- [Maple tree](https://sketchfab.com/3d-models/maple-tree-82383f9fe3eb477b96721adf573a5fcd)
  by [MozzarellaARC (@mozzarellaARC)](https://sketchfab.com/mozzarellaARC) — CC Attribution 4.0
  (UID `82383f9fe3eb477b96721adf573a5fcd`, `SM_BotanicalAutumnMaple`).
- [Juniper](https://sketchfab.com/3d-models/juniper-e74c7156984542c2a4cdf6ce8a0c8e96)
  by [evolveduk](https://sketchfab.com/evolveduk) — CC Attribution 4.0
  (UID `e74c7156984542c2a4cdf6ce8a0c8e96`, `SM_BotanicalShrub`).

`Tools/Track/BuildParklandTrees.py` normalizes each model to two slots (Bark +
Leaves), re-centres it on the trunk base, scales trees to 10 m and shrubs to
2.6 m, and caps textures at 1024 px. `Tools/Track/ImportParklandTrees.py`
applies spherical bent canopy normals, Two-Sided Foliage SSS, mip-alpha
coverage preservation, desaturated biome palettes, and Nanite `PreserveArea`.
No endorsement by the authors is implied.

## Wave 2C dense conifers, spreading woodland bushes & masked hedgerows (Silverstone, Spa & Suzuka)

Three further CC-BY 4.0 botanical assets downloaded through Sketchfab's
downloadable-model API (`Tools/Sketchfab/sketchfab.ps1`) on 2026-12-27 upgrade
the Ardennes Norway Spruce, Japanese Sugi Cedar, spreading woodland understory
bush (`SM_BotanicalShrub`), Silverstone masked hawthorn hedgerows
(`SM_HedgerowStrip`), and 4-tree fused outer-hillside woodland canopy clusters
(`SM_BotanicalConiferCluster_Ardennes`, `SM_BotanicalConiferCluster_Mie`). All
three are licensed under
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/);
raw downloads and `ATTRIBUTION.txt`/`ATTRIBUTION.json` records remain in
git-ignored `Saved/Sketchfab/`, with attribution copies stored in
`Docs/TrackUpgrade/sketchfab/`:

- [Realistic HD Norway spruce (17/43)](https://sketchfab.com/3d-models/realistic-hd-norway-spruce-1743-652321a0e80c4bb3a36dbe6c9542e3cb)
  by [PlantCatalog](https://sketchfab.com/PlantCatalog) — CC Attribution 4.0
  (UID `652321a0e80c4bb3a36dbe6c9542e3cb`, `SM_BotanicalSpruce` & `SM_BotanicalConiferCluster_Ardennes`).
- [Sugi (Japanese cedar) (B&B Sengoku)](https://sketchfab.com/3d-models/sugi-japanese-cedar-bb-sengoku-91b5bbde09f244d5a90495eb541f523f)
  by [LoneFennec](https://sketchfab.com/LoneFennec) — CC Attribution 4.0
  (UID `91b5bbde09f244d5a90495eb541f523f`, `SM_BotanicalSugiCedar` & `SM_BotanicalConiferCluster_Mie`).
- [Bush models pack (gameready, LODs)](https://sketchfab.com/3d-models/bush-models-pack-gameready-lods-f2d9ffd3e6a94cf0b9464ccd66a4c2f8)
  by [LOLIPOP (@lolipop_1707)](https://sketchfab.com/lolipop_1707) — CC Attribution 4.0
  (UID `f2d9ffd3e6a94cf0b9464ccd66a4c2f8`, `SM_BotanicalShrub` & `SM_HedgerowStrip`).

`Tools/Track/BuildParklandTrees.py` packs multi-band needle atlases, splits
Bark/Leaves slots, applies RGB edge bleed + controlled alpha dilation, fuses
multi-bush spreading shrubs and 4-tree canopy clusters, and exports Nanite FBX
meshes. `Tools/Track/ImportParklandTrees.py` applies darkened root-grounded
bark, desaturated biome palettes, mip-alpha coverage preservation (`0.58`), and
Nanite `PreserveArea`. No endorsement by the authors is implied.

## Dual-Layer Hybrid Nanite foliage (All 4 Circuits — Monza, Silverstone, Spa & Suzuka)

Three CC-BY 4.0 broadleaf tree packs downloaded via `Tools/Sketchfab/sketchfab.ps1`
plus the three previously credited conifer packs (`652321a0` Norway Spruce,
`d45218a3` Scots Pine, `91b5bbde` Japanese Sugi Cedar) supply the branching
trunks and PBR leaf/needle atlases processed by `Tools/Track/BuildHybridFoliageTrees.py`
and `Tools/Track/ImportHybridFoliageTrees.py` into Dual-Layer Hybrid Nanite hero
trees (`SM_Hybrid*`), leaf-textured opaque 4-tree far groves (`SM_HybridGrove_*`),
and jagged opaque broadleaf/conifer skyline ribbons (`SM_HybridSkyline_*`):

- [Oak trees pack (17var, LODs, seasons, gameready)](https://sketchfab.com/3d-models/oak-trees-pack-17var-lods-seasons-gameready-a5e4e64f9f1d4089bdcc6170a9333393)
  by [LOLIPOP (@lolipop_1707)](https://sketchfab.com/lolipop_1707) — CC Attribution 4.0
  (UID `a5e4e64f9f1d4089bdcc6170a9333393`).
- [Maple trees pack (lowpoly, game ready, LODs)](https://sketchfab.com/3d-models/maple-trees-pack-lowpoly-game-ready-lods-b5d2833c258f4054a01ee2b4ef85adf0)
  by [LOLIPOP (@lolipop_1707)](https://sketchfab.com/lolipop_1707) — CC Attribution 4.0
  (UID `b5d2833c258f4054a01ee2b4ef85adf0`).
- [Five Birch trees pack (lowpoly, LODs)](https://sketchfab.com/3d-models/five-birch-trees-pack-lowpoly-lods-08fe5117138e4fdaa7ca440ef1201e07)
  by [LOLIPOP (@lolipop_1707)](https://sketchfab.com/lolipop_1707) — CC Attribution 4.0
  (UID `08fe5117138e4fdaa7ca440ef1201e07`; attribution copies in `Docs/TrackUpgrade/sketchfab/birch-08fe5117-ATTRIBUTION.*`).

No endorsement by the authors is implied.

## Trackside props

Four further Sketchfab models (all
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/),
raw downloads kept out of git in `Saved/Sketchfab/props/`, attribution copies
in `Docs/TrackUpgrade/sketchfab/`) supply the new tyre walls, marshal caches
and hay bales:

- [Old, dirty, stacked tires, PBR textures [free]](https://sketchfab.com/3d-models/old-dirty-stacked-tires-pbr-textures-free-f9d64bd1fdde49fe8571f83f59114663)
  by [ZiemniaQ](https://sketchfab.com/ZiemniaQ) — CC Attribution 4.0.
- [Road Barrier Collection](https://sketchfab.com/3d-models/road-barrier-collection-bbc824137db540cabcccb0091fcd3222)
  by [Miguel Teixeira (@miguelteixeira.11)](https://sketchfab.com/miguelteixeira.11)
  — CC Attribution 4.0 (only the traffic-cone mesh is used).
- [Fire Extinguisher](https://sketchfab.com/3d-models/fire-extinguisher-5676b179b3b744c0aaae53a3dcea2300)
  by [Loïc (@loichuet1)](https://sketchfab.com/loichuet1) — CC Attribution 4.0.
- [Hay Bales](https://sketchfab.com/3d-models/hay-bales-6b775049e57e4d9da87977905493ebfb)
  by [FrodoUndead](https://sketchfab.com/FrodoUndead) — CC Attribution 4.0.

`Tools/Track/BuildTrackProps.py` decimates the tyre stack, rescales each prop
to its real size and resizes textures to at most 1024 px;
`Tools/Track/ImportTrackProps.py` rebuilds the material instances and imports
the static meshes. Full records are in
[`Docs/TrackUpgrade/SketchfabAssets.md`](Docs/TrackUpgrade/SketchfabAssets.md).
No endorsement by the authors is implied.

## Wave 2B trackside operational, recovery & paddock hero props (Silverstone, Spa & Suzuka)

Eight curated operational, recovery, marshal and paddock hero props downloaded
through Sketchfab's downloadable-model API (`Tools/Sketchfab/sketchfab.ps1`) on
2026-12-27 replace legacy blocky vehicles/huts/tents/transporters and populate
FIA-authentic recovery bays, marshal posts, pit-wall stands and paddocks across
Silverstone GP, Spa-Francorchamps and Suzuka GP. All eight are licensed under
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/);
raw downloads and `ATTRIBUTION.txt`/`ATTRIBUTION.json` records remain in
git-ignored `Saved/Sketchfab/wave2b/`, with attribution copies stored in
`Docs/TrackUpgrade/sketchfab/`:

- [Telehandler (Telescopic Forklift)](https://sketchfab.com/3d-models/telehandler-telescopic-forklift-bf47ad2e581d4850ba73b45aa0f88040)
  by [doty_aecom](https://sketchfab.com/doty_aecom) — CC Attribution 4.0
  (UID `bf47ad2e581d4850ba73b45aa0f88040`, `SM_RecoveryTelehandler`).
- [2012 Mercedes-Benz Sprinter Tow](https://sketchfab.com/3d-models/2012-mercedes-benz-sprinter-tow-ca8895c45272400d96388278900d388a)
  by [tonielpro520](https://sketchfab.com/tonielpro520) — CC Attribution 4.0
  (UID `ca8895c45272400d96388278900d388a`, `SM_RecoveryFlatbed`).
- [2019 Mercedes-Benz Sprinter](https://sketchfab.com/3d-models/2019-mercedes-benz-sprinter-5788a290ddb5483fbbd5831aeef829a1)
  by [tonielpro520](https://sketchfab.com/tonielpro520) — CC Attribution 4.0
  (UID `5788a290ddb5483fbbd5831aeef829a1`, `SM_MedicalVan`).
- [Security/Parking Booth - Game Asset](https://sketchfab.com/3d-models/securityparking-booth-game-asset-4f557163e6ad4a63ad12c9182ceba0be)
  by [AspectStudios (@AspectStudio)](https://sketchfab.com/AspectStudio) — CC Attribution 4.0
  (UID `4f557163e6ad4a63ad12c9182ceba0be`, `SM_MarshalHut`, `SM_MarshalPost`, `SM_SuzukaMarshalHut`).
- [10ft x 10ft Casita Canopy Tent - One Choice](https://sketchfab.com/3d-models/10ft-x-10ft-casita-canopy-tent-one-choice-ae30d77f5f9049b19a4dbbdc74497b84)
  by [xyzDisplays (@xyzdisplayscloud)](https://sketchfab.com/xyzdisplayscloud) — CC Attribution 4.0
  (UID `ae30d77f5f9049b19a4dbbdc74497b84`, `SM_HospitalityTent`).
- [Semi Truck](https://sketchfab.com/3d-models/semi-truck-51797d86753e4192a66eb4dabf23ff40)
  by [vividvision0274](https://sketchfab.com/vividvision0274) — CC Attribution 4.0
  (UID `51797d86753e4192a66eb4dabf23ff40`, `SM_RaceTransporter`).
- [Tire rack - Free 3D Model](https://sketchfab.com/3d-models/tire-rack-free-3d-model-4e0b5d0b53824096878a96a0be0bf74c)
  by [Horrd (@horrd)](https://sketchfab.com/horrd) — CC Attribution 4.0
  (UID `4e0b5d0b53824096878a96a0be0bf74c`, `SM_TyreRack`).
- [Dell P2314H 23" LED Monitor](https://sketchfab.com/3d-models/dell-p2314h-23-led-monitor-bb9d6552c2604ef19fa3d879ca6642e7)
  by [dub (@dub12)](https://sketchfab.com/dub12) — CC Attribution 4.0
  (UID `bb9d6552c2604ef19fa3d879ca6642e7`, mounted in `SM_PitWallTelemetryStand`, `SM_PitWallStand`, `SM_SpaPitWallStand`, `SM_SuzukaPitWallStand`).

`Tools/Track/BuildWave2BProps.py` de-brands, rescales to real-world metre
dimensions, decimates to <= 75k triangles, caps textures at 1024 px, adds
hillside concrete plinths / FIA lightbars / pit-wall gantry assemblies where
needed, and exports Nanite-ready FBX meshes. `Tools/Track/ImportWave2BProps.py`
binds unified weathered PBR & glass materials and cooks Nanite static meshes.
No endorsement by the authors or manufacturers is implied.

## Xiaomi SU7

The inferred source is [Xiaomi SU7](https://sketchfab.com/3d-models/xiaomi-su7-ca2cda599f5341068c992c9f44551bf9)
by [Mona x Supercars](https://sketchfab.com/Car2022). The
[Sketchfab listing](https://api.sketchfab.com/v3/models/ca2cda599f5341068c992c9f44551bf9)
specifies [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
Neither the supplied ZIP nor its nested ZIP included a license or readme.
We inferred the attribution and license from the matching filename, archive
size (17,491,975 bytes) and triangle count (92,410). The OBJ header names
Roblox Studio as the exporter. See the [conversion notes](Tools/Vehicle/SU7.md)
for the archive checksum and rebuild steps.

We simplified hidden cabin geometry, replaced texture maps with project
materials and adapted the wheel pivots and steering for UnrealTour. The
SU7 Max bumpers and wheels remain. We added an Ultra-inspired carbon wing,
calipers, yellow paint, twin stripes, revised badging and a show plate.
Keep both credits with distributed builds that include these models.

## Lamborghini Huracan GT3

[Lamborghini Huracan GT3](https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110)
by [toddeppe](https://sketchfab.com/toddeppe) is licensed under
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
The [model listing metadata](https://api.sketchfab.com/v3/models/96b91c8d81ba4152bb4c7e3c0e59a110)
and the glTF `asset.extras` identify the author, licence and source.
Downloaded from Sketchfab through the Tools/Sketchfab workflow on 2026-12-24
(UID `96b91c8d81ba4152bb4c7e3c0e59a110`); the raw package and
`ATTRIBUTION.txt`/`ATTRIBUTION.json` remain in the git-ignored
`Saved/GT3Vehicle/source/`.

The source carries the Iron Dames #83 livery. UnrealTour normalised the
model to a 2.65 m wheelbase and 42/58 layout, split it into a body shell,
four centre-lock wheels (tire, rim, hub, rotor and nut) and four calipers,
resized the secondary PBR maps to 1K, created Unreal coachwork/glass
materials with a dedicated brake-light slot, added a masked clear coat,
adjusted rubber roughness and glazing opacity, relit the studio views,
and added the GT3 physics and
HUD profile. See [Docs/GT3Vehicle/Vehicle.md](Docs/GT3Vehicle/Vehicle.md)
for the processing notes, and [Docs/GT3Vehicle/SketchfabEvaluation.md](Docs/GT3Vehicle/SketchfabEvaluation.md)
for the candidate comparison. The Iron Dames livery, team names and sponsor
marks belong to their respective owners; no endorsement is implied.
Keep this credit with distributed builds that include the model.

## Porsche 911 GT3 R (992)

[Porsche 992 GT3R (Rexy)](https://sketchfab.com/3d-models/porsche-992-gt3r-rexy-858bfc7639cd44d2bc0f9c1963d00161)
by [toddeppe](https://sketchfab.com/toddeppe) (base model credited to
[MattDoesBlender](https://sketchfab.com/MattDoesBlender)) is licensed under
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
Downloaded from Sketchfab through the Tools/Sketchfab workflow on 2026-12-26
(UID `858bfc7639cd44d2bc0f9c1963d00161`); the raw package and
`ATTRIBUTION.txt`/`ATTRIBUTION.json` remain in the git-ignored
`Saved/Porsche992GT3R/source/`.

The source carries the AO Racing #80 "Rexy" IMSA GTD Pro livery. UnrealTour
oriented the model to +X forward, placed the chassis origin at the 39/61
rear-engine CG (2,519 mm wheelbase, 1,630 mm track) and 58.0 mm static FIA GT3
front splitter clearance, normalized all four wheels to 34.0 cm rolling radius
and FIA GT3 staggered slick widths (318 mm front / 358 mm rear) with exact
hub-centered pivots, fixed the RF valve-stem material and left/right brake
caliper pitch symmetry, aligned rear brake rotors to caliper pad slots, split
front 4-point LED DRLs from rear brake/lightbar/rain-light LEDs, recessed inner
wheel-well liners for >= 40 mm full-lock clearance, stripped unused UV layers,
synthesized dedicated headlight/brake-light emissive maps, built UE 5.9
clear-coat/masked/translucent materials (`output_translucent_velocity=True`),
and generated precision 4-LOD shell and 3-LOD wheel/brake chains. See
[Docs/Vehicles/Porsche992GT3R/Model-Spec.md](Docs/Vehicles/Porsche992GT3R/Model-Spec.md).
The AO Racing "Rexy" livery, Porsche marks, and sponsor logos belong to their
respective owners; no endorsement is implied. Keep this credit with distributed
builds that include the model.

## Mercedes-AMG GT3 Evo

[Mercedes Benz AMG GT3 Red Bull](https://sketchfab.com/3d-models/mercedes-benz-amg-gt3-red-bull-83c34fe5c0d64d838bc3c5e0f2d7f56a)
by [toddeppe](https://sketchfab.com/toddeppe) is licensed under
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
Downloaded from Sketchfab through the Tools/Sketchfab workflow on 2026-12-27
(UID `83c34fe5c0d64d838bc3c5e0f2d7f56a`); the raw package remains in git-ignored
`Saved/MercedesAmgGT3Evo/source/` and an attribution record is stored in
[`Docs/Vehicles/MercedesAmgGT3Evo/ATTRIBUTION.json`](Docs/Vehicles/MercedesAmgGT3Evo/ATTRIBUTION.json).

The source carries the Red Bull #3 DTM livery. UnrealTour oriented the model
to `+X` forward, scaled it to the exact 2,625 mm FIA GT3 wheelbase and 51/49
front-mid CG layout (1,640 mm track), subdivided all four tires from 576 to
2,304 smooth triangles per tire, normalized all four wheels to 34.0 cm rolling
radius (315 mm front / 335 mm rear slicks) with exact hub-centered pivots,
enforced left/right brake caliper & duct symmetry, recessed inner wheel-well
liners for >= 40 mm full-lock clearance, isolated rear taillight blades, brake
clusters, outer covers, and a flush FIA center rain light into the dedicated
`BRAKELIGHT` slot with an ACES-safe 3-channel crimson emissive shader
(`MetallicScale = 0.0`, `output_translucent_velocity = True`), and generated
precision 4-LOD shell and 3-LOD wheel/brake chains. See
[`Docs/Vehicles/MercedesAmgGT3Evo/Model-Spec.md`](Docs/Vehicles/MercedesAmgGT3Evo/Model-Spec.md).
The Red Bull #3 livery, Mercedes-AMG marks, and sponsor logos belong to their
respective owners; no endorsement is implied. Keep this credit with distributed
builds that include the model.

## BMW M4 GT3

[BMW M4 GT3](https://sketchfab.com/3d-models/bmw-m4-gt3-cbf6fd3ea47f41b3aad3f385ee0ee853)
by [toddeppe](https://sketchfab.com/toddeppe) is licensed under
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
Downloaded from Sketchfab through the Tools/Sketchfab workflow on 2026-12-27
(UID `cbf6fd3ea47f41b3aad3f385ee0ee853`); the raw package remains in git-ignored
`Saved/BmwM4GT3/source/` and an attribution record is stored in
[`Docs/Vehicles/BmwM4GT3/ATTRIBUTION.json`](Docs/Vehicles/BmwM4GT3/ATTRIBUTION.json).

The source carries the Team WRT #46 Valentino Rossi livery. UnrealTour cleanly
un-subdivided the 2.56M-triangle studio mesh to ~494k hero LOD0 triangles,
scaled it to the exact 2,917 mm FIA GT3 long wheelbase and 50/50 front-engine
CG layout (1,630 mm track), normalized all four wheels to 34.0 cm rolling radius
(315 mm front / 335 mm rear slicks) with exact hub-centered pivots, enforced
left/right brake caliper symmetry, recessed inner wheel-well liners for >= 39 mm
full-lock clearance, preserved motorsport-yellow front DRLs, isolated rear OLED
L-blades, inner brake clusters, outer covers, and a flush FIA center rain light
into the dedicated `BRAKELIGHT` slot with an ACES-safe 3-channel crimson
emissive shader (`MetallicScale = 0.0`, `output_translucent_velocity = True`),
and generated precision 4-LOD shell and 3-LOD wheel/brake chains. See
[`Docs/Vehicles/BmwM4GT3/Model-Spec.md`](Docs/Vehicles/BmwM4GT3/Model-Spec.md).
The Team WRT #46 livery, BMW Motorsport marks, and sponsor logos belong to their
respective owners; no endorsement is implied. Keep this credit with distributed
builds that include the model.

## McLaren 720S GT3

[McLaren 720s GT3 (Inception)](https://sketchfab.com/3d-models/mclaren-720s-gt3-inception-3291b17466264d06bbb7f21881254116)
by [toddeppe](https://sketchfab.com/toddeppe) (base model credited to
[MattDoesBlender](https://sketchfab.com/MattDoesBlender)) is licensed under
[Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
Downloaded from Sketchfab through the Tools/Sketchfab workflow on 2026-12-27
(UID `3291b17466264d06bbb7f21881254116`); the raw package remains in git-ignored
`Saved/McLaren720SGT3/source/` and an attribution record is stored in
[`Docs/Vehicles/McLaren720SGT3/ATTRIBUTION.json`](Docs/Vehicles/McLaren720SGT3/ATTRIBUTION.json).

The source carries the Inception Racing #70 Papaya Orange livery. UnrealTour
oriented the model to `+X` forward, scaled it to the exact 2,670 mm FIA GT3
wheelbase and 42/58 mid-engine CG layout (1,650 mm track), normalized all four
wheels to 34.0 cm rolling radius (305 mm front / 335 mm rear slicks) with exact
hub-centered pivots, enforced left/right brake caliper symmetry, recessed inner
wheel-well liners for clean full-lock clearance, isolated the curved LED tail
blades, outer brake clusters, covers, and built-in center FIA rain light into
the dedicated `BRAKELIGHT` slot with an ACES-safe 3-channel crimson emissive
shader (`MetallicScale = 0.0`, `output_translucent_velocity = True`), and
generated precision 4-LOD shell and 3-LOD wheel/brake chains. See
[`Docs/Vehicles/McLaren720SGT3/Model-Spec.md`](Docs/Vehicles/McLaren720SGT3/Model-Spec.md).
The Inception Racing #70 livery, McLaren marks, and sponsor logos belong to
their respective owners; no endorsement is implied. Keep this credit with
distributed builds that include the model.


## Audio (GT3 Fleet Real Recordings — Wave 2)

The multi-RPM on-throttle loops, off-throttle overrun loops, dedicated
throttle-coupled intake stems, and 3-variant shift/overrun/wastegate transients
across all five ICE GT3 cars (`Content/Audio/Samples/gt3_*.wav`) are derived
from verified [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/)
recordings hosted on Wikimedia Commons (raw `.opus`/`.wav` downloads kept out
of git in `Saved/AudioSources/`):

### Lamborghini Huracán GT3 EVO2 (5.2L NA V10)
- [Lamborghini Huracan Performante with modified exhaust - engine and exhaust sound (YouTube 2kZ3XTsrgbA)](https://commons.wikimedia.org/wiki/File:Lamborghini_Huracan_Performante_with_modified_exhaust_-_engine_and_exhaust_sound_(YouTube_2kZ3XTsrgbA).opus)
  by Auto-chippen.nl (chiptuning) (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).
- [Lamborghini Huracan Performante - engine and exhaust sound (YouTube mgrAYKhz5gM)](https://commons.wikimedia.org/wiki/File:Lamborghini_Huracan_Performante_-_engine_and_exhaust_sound_(YouTube_mgrAYKhz5gM).opus)
  by FiExhaust (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).

### Porsche 911 GT3 R (992) (4.2L NA Flat-6)
- [Porsche 911 GT3 (992) with Fi Exhaust - engine and exhaust sound (YouTube -ZK8A1PT-4k)](https://commons.wikimedia.org/wiki/File:Porsche_911_GT3_(992)_with_Fi_Exhaust_-_engine_and_exhaust_sound_(YouTube_-ZK8A1PT-4k).opus)
  by CARSMANIA (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).
- [Porsche 911 GT3 RS (991) - engine and exhaust sound (YouTube otznJ2rBoks)](https://commons.wikimedia.org/wiki/File:Porsche_911_GT3_RS_(991)_-_engine_and_exhaust_sound_(YouTube_otznJ2rBoks).opus)
  by Automotion Media (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).

### Mercedes-AMG GT3 Evo (6.2L NA Cross-Plane V8)
- [Mercedes-Benz Black Series - engine and exhaust sound (YouTube xvpyuxUe71A)](https://commons.wikimedia.org/wiki/File:Mercedes-Benz_Black_Series_-_engine_and_exhaust_sound_(YouTube_xvpyuxUe71A).opus)
  by Alfisti J (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).
- [Mercedes-Benz AMG GT with Fi Exhaust - engine and exhaust sound (YouTube 7gjJqa xtV0)](https://commons.wikimedia.org/wiki/File:Mercedes-Benz_AMG_GT_with_Fi_Exhaust_-_engine_and_exhaust_sound_(YouTube_7gjJqa_xtV0).opus)
  by FiExhaust (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).
- [Mercedes-Benz E 63 AMG (W212) with Fi Exhaust system - engine and exhaust sound (YouTube pk3EPrMkGRQ)](https://commons.wikimedia.org/wiki/File:Mercedes-Benz_E_63_AMG_(W212)_with_Fi_Exhaust_system_-_engine_and_exhaust_sound_(YouTube_pk3EPrMkGRQ).opus)
  by FiExhaust (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).

### BMW M4 GT3 (3.0L Twin-Turbo Inline-6)
- [BMW M4 GTS with Fi Exhaust - engine and exhaust sound (YouTube bigVKnaP69Q)](https://commons.wikimedia.org/wiki/File:BMW_M4_GTS_with_Fi_Exhaust_-_engine_and_exhaust_sound_(YouTube_bigVKnaP69Q).opus)
  by FiExhaust (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).
- [BMW M3 (G80) Competition with Fi Exhaust - engine and exhaust sound (YouTube qv a5bJeFPg)](https://commons.wikimedia.org/wiki/File:BMW_M3_(G80)_Competition_with_Fi_Exhaust_-_engine_and_exhaust_sound_(YouTube_qv_a5bJeFPg).opus)
  by FiExhaust (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).

### McLaren 720S GT3 (4.0L Flat-Plane Twin-Turbo V8)
- [McLaren 720S with Fi Exhaust - engine and exhaust sound (YouTube ijLY6Tl8ex0)](https://commons.wikimedia.org/wiki/File:McLaren_720S_with_Fi_Exhaust_-_engine_and_exhaust_sound_(YouTube_ijLY6Tl8ex0).opus)
  by FiExhaust (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).
- [McLaren 720S with Novitec exhaust - engine and exhaust sound (YouTube XfgP-gX7KNg)](https://commons.wikimedia.org/wiki/File:McLaren_720S_with_Novitec_exhaust_-_engine_and_exhaust_sound_(YouTube_XfgP-gX7KNg).opus)
  by Supercars67 (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).

### Wave 2 DSP Processing & Original Assets
`Tools/Audio/BuildAudioBank.py`, `Tools/Audio/BuildPorsche992Bank.py`,
`Tools/Audio/BuildGt3Wave1CBank.py`, and `Tools/Audio/Wave2OrganicDsp.py`
decode the CC BY 3.0 source recordings to 48 kHz stereo PCM, extract sustained
RPM windows and acoustic transient skeletons, build long (1.8–2.4 s) windowed
cycle-aligned organic OLA seamless loops with strictly capped harmonic
reinforcement (`harm_mix <= 0.18`), carve dedicated 3-band throttle-coupled
intake stems and 3-variant shift/overrun/wastegate transients, and master DC
offset and peak headroom while keeping cavity coloration dry/neutral offline
for runtime stationary formant filtering. The straight-cut gearbox whines,
twin-turbo compressor spool loops, Xiaomi SU7 Ultra tri-motor EV powertrain
bank, and shared tire/kerb/gravel/wind/brake/impact/scrape layers are original
project DSP assets generated by the same scripts. No endorsement by the
recording authors or vehicle manufacturers is implied. Keep these attributions
with distributed builds that include the audio bank.
