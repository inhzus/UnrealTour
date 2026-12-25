# Sketchfab GT3 candidate evaluation

Date: 2026-12-24. Tooling: `Tools/Sketchfab/sketchfab.ps1` from main
(`9af9741`, unchanged). The Sketchfab API token was read from the machine's
configured token storage by the tool, never printed, and never written to a
repo file. Preview thumbnails and candidate packages were kept under
git-ignored `Saved/GT3Vehicle/`.

## Method

1. `search` across CC0, CC-BY and CC-BY-SA, downloadable only, 60k-650k faces,
   over 25 queries: `GT3`, `GT3 race car`, `FIA GT3`, `Porsche 911 GT3 R`,
   `Porsche 992 GT3`, `Ferrari 296 GT3`, `BMW M4 GT3`, `Mercedes AMG GT3`,
   `Audi R8 LMS`, `Lamborghini Huracan GT3`, `McLaren 720S GT3`, `McLaren GT3`,
   `Aston Martin Vantage GT3`, `Corvette Z06 GT3`, `Ford Mustang GT3`,
   `Honda NSX GT3`, `Bentley Continental GT3`, `Porsche 911 GT3 Cup`,
   `Porsche 911 GT3 RS`, `GT3 car`, `endurance race car`, `GT race car`,
   `race car GT3`, `Nurburgring 24h`, `GT World Challenge` (222 unique
   downloadable models collected in `Saved/GT3Vehicle/search2/`).
2. Metadata inspection (`inspect --json`) of the most promising 20+ models,
   plus preview-thumbnail review and creator-profile checks (`/v3/users`).
3. Duplicate/provenance checks: searched the exact model name and face count
   for every shortlisted candidate and compared upload dates, licences and
   uploader biographies. Re-uploads of identical geometry under different
   authors and licences (including NonCommercial licences) were treated as
   unclear provenance and rejected, matching the earlier SU7 Ultra evaluation
   policy (`Docs/SU7Ultra/SketchfabEvaluation.md`).
4. Full package download + Blender inspection of the three best
   provenance-clean candidates (saved under `Saved/GT3Vehicle/candidates/`).

## Candidates inspected

| UID | Title / author | Licence | Geometry | Provenance check | Decision |
|---|---|---|---:|---|---|
| `96b91c8d81ba4152bb4c7e3c0e59a110` | **Lamborghini Huracan GT3** (Iron Dames #83) by **toddeppe** | CC-BY 4.0 | 818,334 faces (818,329 glTF tris), 6 materials, 31 textures | Original build by an established 30-model author (since 2022); his derivative models explicitly credit MattDoesBlender/Vecarz/ddiaz-design, this one has no third-party credit. No identical geometry found under another uploader. Description: "Iron Dames Lamborghini Huracan GT3". | **Adopted.** Downloaded (72.7 MiB glTF archive), processed and shipped as the selectable GT3 car. |
| `7243b4952d4341ff96d2c5a9ff431238` | Race Car 01 (generic LMGT3) by toddeppe | CC-BY 4.0 | 609,896 faces, 6 materials, 29 textures | Same author, own generic design, no duplicates found. Good fallback, but a generic prototype rather than a real GT3 car and only one preview angle. | Backup candidate; not adopted. |
| `d2a1be8146854f7786a59f58bdba0f1a` | Lamborghini Huracan GT3 \| High Quality by takeover (@takeoverteam) | CC-BY 4.0 | 174,926 faces, 46 materials, 35 textures | Small team (8 models), likely original; 1024 px body maps and simpler interior/engine bay, no drivetrain detail. | Downloaded and inspected; rejected on fidelity (below the SU7/GT3 bar). |
| `b76c9b2ae2d548c3869426eac4ab8a19` | 2024 Porsche 992 GT3 R by Dave Love SketchFab (@Tyler_Dave) | CC-BY 4.0 | 489,304 faces, 89 materials, 34 textures | Tags include `assettocorsa` / `assettocorsamods`; identical 489,30x geometry under `race3D` (2023-10), MattDoesBlender (489,305), heynic and VTX_car; uploader bio says "i usually use others models and repaint". | Rejected: repaint/re-upload with unclear original authorship/licence chain. |
| `b2dcbf78f04a4e108321f7cdfc2a5c44` | 2025 Ferrari 296 GT3 Verstappen Racing by Tyler_Dave | CC-BY 4.0 | 464,053 faces, 61 materials, 59 textures | Same 464,053-face geometry as MattDoesBlender (464,057, CC-BY-NC-SA), heynic (no licence / CC-BY-NC) and VTX_car (CC-BY-NC-SA). | Rejected: identical geometry re-uploaded under conflicting licences. |
| `f8a58f112f544a4f96f2281e0f26eccd` | 2023 Lamborghini Huracan GT3 EVO2 by Tyler_Dave | CC-BY 4.0 | 321,202 faces, 61 materials, 53 textures | Near-identical face count to `sohyalebret` (321,227, 2024-12, older) and MattDoesBlender (321,227); AC-mod tag pattern. | Rejected: duplicate geometry, unclear original. |
| `c8edbe3eaf304ee492621ba82f95b32b` | 2023 Lamborghini Huracan GT3 EVO2 by kevin (@sohyalebret) | CC-BY 4.0 | 321,227 faces, 61 materials, 25 textures | Same 321,227-face model re-uploaded later by MattDoesBlender; account also hosts Gran Turismo Vision cars; plain livery, lower texture count. | Rejected: uncertain origin. |
| `d634485e0b2a4b07b66150b525009a6f` | 2023 Porsche 911 GT3 R by DisneyCars (@supercarmodels) | CC-BY 4.0 | 525,871 faces, 36 materials, 47 textures | Empty description and tags, mass-upload account (412 models, "Real Life Cars Or Disney/Pixar Cars?"); sibling uploads duplicated by heynic. | Rejected: no provenance information. |
| `146766480dc348dbb95ec03c1bf33d0d` | 2020 Mercedes-AMG GT3 Evo (C190) by supercarmodels | CC-BY 4.0 | 496,613 faces, 34 materials, 41 textures | Empty metadata; identical 496,613 geometry under heynic (`39e77243...`) whose description credits "Gin Kern Creative Cloud". | Rejected: re-upload chain, no licence clarity. |
| `abb8e1f61ffc439487e43408a4960145` | 2023 BMW M4 GT3 (G82) by supercarmodels | CC-BY-SA 4.0 | 494,847 faces, 37 materials, 43 textures | Empty metadata; share-alike licence, mass-upload account. | Rejected. |
| `952ca5fa14634ed4964d052ed732c809` | 2020 Audi R8 LMS Evo II (Type 4S) by supercarmodels | CC-BY 4.0 | 559,185 faces, 38 materials, 43 textures | Empty metadata. | Rejected. |
| `fbd3494e950c40ecb536f1335296345d` | Aston Martin Vantage GT3 by Design Studio Poland | CC-BY 4.0 | 447,552 faces, 33 materials, 41 textures | Tags include `ac`, `ingame`, `Assetto`; empty description. | Rejected: likely game-mod conversion without clear rights. |
| `e6760847bb2d4b579d43cf916f348526` | Ferrari 296 GT3 by MattDoesBlender | CC-BY 4.0 | 411,804 faces, 35 materials, 42 textures | Empty description; account has 1,831 uploads in 8 months and its bio redirects to Tyler_Dave/tangwang920; its models are re-uploaded across accounts. | Rejected: aggregator/re-uploader, unclear original. |
| `2fc189e4e2594af89d7f8d5e1c290513`, `c368cc22dcb8480e9e942e57fb63c635` | 2020 Audi R8 LMS Evo / 2020 McLaren 720S GT3 by Tyler_Dave | CC-BY 4.0 | 336,193 / 473,493 faces | Same repaint/AC-mod upload pattern as the Porsche above. | Rejected. |
| `d2b7823f48f147e99e857ee825d089cc` | 2024 Ford Mustang GT3 by sohyalebret | CC-BY 4.0 | 334,418 faces, 62 materials, 0 textures | Untextured/malformed preview. | Rejected on quality. |
| `78d5c47ab2554c2592b7e499179a0792` | Porsche 911 GT3 (2021) by ChevroletSS | CC-BY 4.0 | 239,145 faces, 0 textures | Road car, not a GT3 race car; material-only. | Rejected: wrong class. |
| `39e77243109f4e5cb7134b6f31c8f619` | Mercedes AMG GT3 Evo 2020 by heynic (www.vecarz.com) | CC-BY 4.0 | 496,613 faces, 34 materials, 41 textures | Explicit re-upload of another creator's model. | Rejected. |
| `ddiaz-design` models (e.g. `fd16600b1e594ceea5cec2470ab560c4` McLaren 720S GT3X, `20d1b38d0cf0441597c40b62d10d6b98` by Car2022) | CC-BY / CC-BY-NC-SA | 253k-261k faces | Tags include `csr2`; account bio states its models are video-game references and "not for commercial use". | Rejected: game-derived references, not usable. |

No downloadable CC0 GT3-class car with at least 60k faces was found in the
searches (all usable candidates were CC-BY or CC-BY-SA).

## Why the Huracan GT3 by toddeppe was selected

- **Licence/provenance:** CC-BY 4.0 with a clear, original author (`toddeppe`,
  Sketchfab profile since 2022, 30 models). Unlike the shortlisted cars above,
  no identical geometry is published by another account and the author does not
  credit any third-party base model for this asset (he does explicitly credit
  other creators on his derivative uploads, which makes the omission meaningful).
  The glTF itself embeds attribution extras: `author: toddeppe`, `license:
  CC-BY-4.0`, source URL and title.
- **Fidelity:** measured against the SU7 Ultra bar (45 sections / ~112.9k tris,
  procedural flat finishes, no texture maps), the Huracan has **818,329
  triangles** (729,713 shell + 75,208 wheels + 13,408 brakes) across 109 source
  parts, **19 PBR textures** (base colour, ORM/metallic-roughness, normal maps
  for BODY/CHASSIS/INTERIOR/TIRE/WHEEL, plus GLASS base colour/emissive/normal/
  ORM), a full 2K livery atlas (Iron Dames #83 with sponsor decals), carbon
  splitter/skirts/diffuser/wing, detailed 10-spoke centre-lock wheels with
  drilled rotors and Brembo calipers, suspension arms, exhausts, roll cage,
  window net, seat and steering wheel, headlights/DRLs/tail lights and a brake
  light with its own emissive slot. It is a richer, race-car-detailed asset.
- **Scale and realism:** the glTF measures 4.6598 m long, 2.192 m over mirrors
  (2.05 m body), 2.650 m wheelbase and 1.17 m roof height (1.569 m including
  the roof antenna), matching the real Huracan GT3 EVO2 (4,555 mm length,
  2,050 mm width, 2,648 mm wheelbase, 1,103-1,170 mm height) and its Iron Dames
  IMSA/WEC livery (see `References.md` for photo comparisons).
- **Measured model details:** front axle X +1.1925 m, rear axle X -1.4575 m,
  hub half track 0.799 m, tire radii 0.334 m front / 0.344 m rear, normalized
  to a shared 0.340 m rolling radius in game.

## Chosen asset download record

- Tool command: `Tools/Sketchfab/sketchfab.ps1 download 96b91c8d81ba4152bb4c7e3c0e59a110 --out Saved/GT3Vehicle/source --force`
- Attribution files: `Saved/GT3Vehicle/source/ATTRIBUTION.txt` / `.json`
- Package: 22 model files, 93.3 MiB extracted; glTF archive 72.7 MiB
  (scene.gltf + scene.bin + 19 textures), validation OK: 109 meshes, 6 materials,
  19 textures, 818,329 triangles, 0 animations, no extensions required.
- Full credit line: "Lamborghini Huracan GT3" by toddeppe
  (https://sketchfab.com/toddeppe), licensed under CC BY 4.0
  (https://creativecommons.org/licenses/by/4.0/), source
  https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110.

## Rejected alternative if a different car is ever required

`Race Car 01` by toddeppe (`7243b4952d4341ff96d2c5a9ff431238`, CC-BY 4.0,
609,896 faces, 29 textures) is the only other clearly original, high-detail
GT3-class candidate found. It is a generic LMGT3 prototype, not a real
production car, so it was kept as a fallback only. If the owner specifically
wants a Porsche/Ferrari/Mercedes model, the realistic options are to
commission an original model or obtain written provenance/licence confirmation
from the original modeller before using one of the duplicated uploads above.

## Follow-up inspection

The second pass retained the same credited source and Iron Dames #83 graphics.
Both full and balanced exports preserved the measured outer bounds. The
[studio and track comparison](RefactorAndAestheticPass.md) documents the
material treatment and detail-level decision. The rear comparison now uses
the unobstructed rear-quarter photograph ref_04.
