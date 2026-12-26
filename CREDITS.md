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


## Audio (Huracán GT3 EVO2 5.2L NA V10)

The multi-RPM V10 engine loops and shift/overrun transients for the
Lamborghini Huracán GT3 EVO2 (`Content/Audio/Samples/gt3_v10_*.wav`,
`gt3_upshift_bark.wav`, `gt3_downshift_blip.wav`) are derived from two
Creative Commons Attribution 3.0 recordings hosted on Wikimedia Commons
(raw downloads kept out of git in `Saved/AudioSources/`):

- [Lamborghini Huracan Performante with modified exhaust - engine and exhaust sound (YouTube 2kZ3XTsrgbA)](https://commons.wikimedia.org/wiki/File:Lamborghini_Huracan_Performante_with_modified_exhaust_-_engine_and_exhaust_sound_(YouTube_2kZ3XTsrgbA).opus)
  by Auto-chippen.nl (chiptuning) (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).
- [Lamborghini Huracan Performante - engine and exhaust sound (YouTube mgrAYKhz5gM)](https://commons.wikimedia.org/wiki/File:Lamborghini_Huracan_Performante_-_engine_and_exhaust_sound_(YouTube_mgrAYKhz5gM).opus)
  by FiExhaust (YouTube) —
  [Creative Commons Attribution 3.0 Unported](https://creativecommons.org/licenses/by/3.0/).

`Tools/Audio/BuildAudioBank.py` decodes the source recordings to 48 kHz stereo
PCM, extracts clean sustained V10 RPM windows, pitch-stabilizes and
phase-aligns them into seamless multi-RPM on-throttle and off-throttle loops,
and masters EQ, DC offset and peak headroom. The straight-cut gearbox whine,
Xiaomi SU7 Ultra tri-motor EV powertrain bank, and shared tire/kerb/gravel/wind/brake
layers are original project DSP assets generated by the same script.
No endorsement by the recording authors or vehicle manufacturers is implied.
