# Sketchfab download and Blender import workflow

Reusable, install-free tooling for finding Sketchfab models, checking their
license, downloading a glTF package with attribution files, and importing it
into a fresh `.blend` with headless Blender 5.3. It is meant for the vehicle
and track workers, and works from any worktree.

Everything uses only the Python standard library and runs with Blender 5.3's
bundled Python (`C:\Program Files\Blender Foundation\Blender 5.3\5.3\python\bin\python.exe`).
No pip packages, no global install, no build step.

## Files

| File | Purpose |
| --- | --- |
| `sketchfab.py` | Main CLI: `search`, `inspect`, `download`, `import`, `doctor` |
| `sketchfab.ps1` | PowerShell wrapper that finds Blender's Python and forwards all arguments |
| `blender_import.py` | Headless Blender script (glTF/GLB import, stats, `.blend` save, optional GLB/FBX/OBJ export) |
| `selftest.py` | Offline self-tests (license mapping, archive safety, glTF/GLB validation, no network) |
| `e2e_test.py` | End-to-end test with a real Sketchfab model (search -> inspect -> download -> Blender import) |
| `.gitignore` | Ignores `__pycache__/` and `*.pyc` from direct Python runs |

Test output goes under the repository's git-ignored `Saved/` directory
(`Saved/Sketchfab/...` or `Saved/SketchfabTest/...`), so third-party assets are
never picked up by `git status`.

## Quick start

Run from the root of any worktree (PowerShell 7 or Windows PowerShell 5.1):

```powershell
# 1. Check token, network and Blender availability
& Tools/Sketchfab/sketchfab.ps1 doctor

# 2. Search downloadable CC0 / CC-BY models
& Tools/Sketchfab/sketchfab.ps1 search --query "racing kart" --license cc0 --license by --count 10

# 3. Inspect a model and print its attribution summary
& Tools/Sketchfab/sketchfab.ps1 inspect <uid>

# 4. Download the glTF archive and write ATTRIBUTION.txt / ATTRIBUTION.json
& Tools/Sketchfab/sketchfab.ps1 download <uid> --out Saved/Sketchfab/<uid>

# 5. Import headlessly into a fresh .blend (and optionally export GLB/FBX/OBJ)
& Tools/Sketchfab/sketchfab.ps1 import Saved/Sketchfab/<uid> --blend Saved/Sketchfab/<uid>/model.blend --glb Saved/Sketchfab/<uid>/model.glb
```

The same commands can call the Python CLI directly (useful from cmd.exe, CI,
or if PowerShell script execution is blocked):

```powershell
$py = 'C:\Program Files\Blender Foundation\Blender 5.3\5.3\python\bin\python.exe'
& $py Tools/Sketchfab/sketchfab.py search --query "racing kart" --license cc0 --license by --count 10
& $py Tools/Sketchfab/sketchfab.py inspect <uid>
& $py Tools/Sketchfab/sketchfab.py download <uid> --out Saved/Sketchfab/<uid>
& $py Tools/Sketchfab/sketchfab.py import Saved/Sketchfab/<uid>
```

> PowerShell note: an unquoted `--license cc0,by` is split into two arguments
> by PowerShell. Write `--license "cc0,by"` or repeat the flag
> (`--license cc0 --license by`).

## Commands

### `doctor`

Checks the token (calls `GET /v3/me` with the API token), verifies that no
secret is printed, and runs `blender --version`. Prints `Token: OK - zunish (@zunish)`,
`Blender: OK - Blender 5.3.1 ...`, `Doctor: OK`; exits non-zero if any check fails.

### `search`

Queries `GET /v3/search?type=models&downloadable=true` and prints either a
readable table or JSON.

```powershell
& Tools/Sketchfab/sketchfab.ps1 search --query "traffic cone" --license "cc0,by" --count 10 --sort likes --max-faces 20000
$r = & Tools/Sketchfab/sketchfab.ps1 search --query "kart" --license cc0 --count 5 --json | ConvertFrom-Json
$r.results | ForEach-Object { "$($_.uid) | $($_.title) | $($_.author) | $($_.license) | $($_.faces)" }
```

| Option | Meaning |
| --- | --- |
| `--query`, `-q` | Search text |
| `--license`, `-l` | `cc0`, `by`, `by-sa`, `by-nd`, `by-nc`, `by-nc-sa`, `by-nc-nd`; aliases `cc-by`, `cc-by-sa`, ...; repeatable or comma-separated (quote in PowerShell); `any` for no filter |
| `--sort` | `relevance` (default), `likes`, `views`, `recent`, `faces`, `vertices` |
| `--count`, `-n` | Results per license, 1-24 (default 12) |
| `--cursor` | Next-page cursor printed by a previous search (single license filter only) |
| `--animated yes\|no`, `--rigged`, `--tags` | Sketchfab server-side filters |
| `--include-non-downloadable` | Do not restrict to models with downloads enabled |
| `--min-faces`, `--max-faces`, `--max-vertices` | Client-side filters on the fetched page |
| `--json` | Machine-readable JSON output |

Table columns: `UID`, `TITLE`, `AUTHOR`, `LICENSE`, `FACES`, `VERTS`,
`ANIM`, `VIEWER URL`. JSON results contain `uid`, `title`, `author`,
`author_display_name`, `author_url`, `license`, `license_label`,
`license_url`, `license_requirements`, `faces`, `vertices`, `animations`,
`downloadable`, `viewer_url`, `thumbnail`, `description`, `tags`, etc., plus
`next_cursor`. Search needs no token.

Example (real output):

```text
UID                               TITLE                   AUTHOR      LICENSE             FACES   VERTS  ANIM  VIEWER URL
--------------------------------  ----------------------  ----------  -----------------  ------  ------  ----  ---------------------------------------------------------------------
ab040bc61609476ab6bd64dbb848be80  Sci-Fi Hover Kart       noobozkurt  CC0 Public Domain  29,756  14,559     0  https://sketchfab.com/3d-models/none-ab040bc61609476ab6bd64dbb848be80
...
5 model(s) | query='kart' | license=cc0 | downloadable only | sort=relevance
Next page: --cursor 5
```

### `inspect <uid>`

Fetches `GET /v3/models/{uid}?include=user` (no token needed) and prints
title, author/profile, viewer URL, license label/slug/URL/requirements,
policy level, downloadable flag, geometry counts, thumbnail, tags,
description, and ready-to-copy attribution text + markdown credit line.
`--json` returns the normalized model, `policy`, `attribution_text`,
`credits_markdown`, and all thumbnail URLs.

```powershell
& Tools/Sketchfab/sketchfab.ps1 inspect b812aaf53fe1494684a9640779f6d811
```

Example (real output, abridged):

```text
Sketchfab model
  Title:        Kart Nobara Racing
  UID:          b812aaf53fe1494684a9640779f6d811
  Author:       Stuffin3D.com (@noobozkurt)
  Profile:      https://sketchfab.com/noobozkurt
  Viewer:       https://sketchfab.com/3d-models/kart-nobara-racing-b812aaf53fe1494684a9640779f6d811
  License:      CC0 Public Domain [cc0]
  License URL:  http://creativecommons.org/publicdomain/zero/1.0/
  Requirements: Credit is not mandatory. Commercial use is allowed.
  Policy:       PREFERRED - Public domain dedication. Commercial use and modification allowed; attribution is not required but credit is good practice.
  Downloadable: yes
  Geometry:     29,960 faces / 14,825 vertices / 0 animations (materials=1, likes=0, published=2026-12-09T10:22:44.242649)
  Attribution:
    "Kart Nobara Racing" by Stuffin3D.com (@noobozkurt) (https://sketchfab.com/...) is licensed under CC0 Public Domain (http://creativecommons.org/publicdomain/zero/1.0/). Source: Sketchfab.
```

### `download <uid>`

1. Reads the token (environment variable first, then token file).
2. Fetches model metadata; refuses models with `isDownloadable=false` (exit 3).
3. Enforces the license gate (default allowed: `cc0,by`; exit 3 otherwise).
4. Calls `GET /v3/models/{uid}/download` with `Authorization: Token <token>`.
5. Downloads the `gltf` archive (or `glb` with `--format glb`) to a hidden
   staging folder next to the target.
6. Extracts ZIPs safely (rejects absolute paths, `..`, drive letters, symlinks,
   encrypted entries and oversized archives), or copies a single `.glb`/`.gltf`.
7. Validates the glTF package: `asset.version` 2.x, buffers exist and are at
   least `byteLength` bytes, images referenced by `uri` exist, accessor /
   bufferView / node / material / texture indices are in range, and GLB
   header/chunk structure is intact. Reports meshes, triangles, vertices,
   materials, textures, images, animations, skins and extensions.
8. Writes `ATTRIBUTION.txt` and `ATTRIBUTION.json` next to the model, then
   swaps the staging folder into place.

```powershell
& Tools/Sketchfab/sketchfab.ps1 download b812aaf53fe1494684a9640779f6d811 --out Saved/SketchfabTest/b812aaf53fe1494684a9640779f6d811 --force
& Tools/Sketchfab/sketchfab.ps1 download b812aaf53fe1494684a9640779f6d811 --format glb --out Saved/SketchfabTest/glb-pkg --force
```

| Option | Meaning |
| --- | --- |
| `--out`, `-o` | Target directory (default: `<repo>/Saved/Sketchfab/<uid>`) |
| `--format gltf\|glb` | Download format, default `gltf` archive; `glb` is a single-file fallback |
| `--force` | Replace an existing non-empty target directory |
| `--keep-archive` | Keep the raw ZIP as `download-<fmt>.zip` inside the target |
| `--allowed-licenses` | Comma-separated licenses allowed by the gate (default `cc0,by`) |
| `--accept-any-license` | Bypass the license gate (you are then responsible for compliance) |
| `--token-file` | Explicit token file (overrides default file discovery; env var still wins) |
| `--json` | Machine-readable JSON output (summary, validation, attribution) |

The target defaults to a git-ignored location. The download refuses to replace
an existing non-empty directory unless `--force` is given, refuses unsafe
targets (filesystem root, home directory, repo root, current directory) and
never leaves partial output on failure.

Package layout for the tested model:

```text
Saved/SketchfabTest/e2e/package/
  ATTRIBUTION.txt
  ATTRIBUTION.json
  license.txt                       (included in the Sketchfab archive)
  scene.gltf
  scene.bin
  textures/material_0_baseColor.png
  textures/material_0_metallicRoughness.png
  textures/material_0_normal.png
```

Example (real output):

```text
Downloaded 'Kart Nobara Racing' by Stuffin3D.com (@noobozkurt)
  UID:         b812aaf53fe1494684a9640779f6d811
  License:     CC0 Public Domain [cc0] - PREFERRED
  Model URL:   https://sketchfab.com/3d-models/kart-nobara-racing-b812aaf53fe1494684a9640779f6d811
  Archive:     gltf, 8.8 MiB
  Target:      C:\Users\suun\orca\workspaces\UnrealTour\sketchfab-tools\Saved\SketchfabTest\b812aaf53fe1494684a9640779f6d811
  Model file:  ...\scene.gltf
  Files:       6 model file(s), 9.4 MiB, plus ATTRIBUTION.txt/json
  glTF check:  OK - 1 mesh(es), 1 material(s), 3 texture(s), 29,960 triangles, 24,741 vertices, 0 animation(s)
  Attribution: ...\ATTRIBUTION.txt
```

`ATTRIBUTION.txt` / `ATTRIBUTION.json` record title, author (display name,
username, profile URL), model URL, UID, license (slug, label, URL,
requirements, policy), download date (UTC), format, package file list and
sizes, glTF validation stats, a plain attribution sentence, and a markdown
credit line for `CREDITS.md`.

### `import <dir-or-file>`

Runs `blender.exe --background --factory-startup --python-exit-code 1 --python Tools/Sketchfab/blender_import.py -- ...`:

1. Starts from an empty factory scene (`read_factory_settings(use_empty=True)`).
2. Imports the `.gltf`/`.glb` (from `ATTRIBUTION.json`'s `model_file`, or the
   shallowest model file in the directory, or the given file).
3. Collects object counts, mesh vertices/triangles/polygons, materials,
   images/texture nodes (packed/missing), actions/armatures/bones, and the
   world-space bounding box in metres (Blender Z-up).
4. Saves a fresh `.blend` (no `.blend1` backups are created).
5. Optionally exports `.glb`, `.fbx`, `.obj` and/or packs textures (`--pack`).
6. Writes a JSON report and prints the stats + bounds.

```powershell
& Tools/Sketchfab/sketchfab.ps1 import Saved/SketchfabTest/b812aaf53fe1494684a9640779f6d811 `
    --blend Saved/SketchfabTest/blender/kart.blend `
    --glb Saved/SketchfabTest/blender/kart.glb `
    --fbx Saved/SketchfabTest/blender/kart.fbx `
    --obj Saved/SketchfabTest/blender/kart.obj `
    --pack --force
```

| Option | Meaning |
| --- | --- |
| `--input <file>` | Explicit model file inside the directory |
| `--blend <path>` | Output `.blend` (default: `<dir>/model.blend` for a directory, `<stem>.blend` for a file) |
| `--glb`, `--fbx`, `--obj` | Optional export paths |
| `--pack` | Pack external textures into the `.blend` (the glTF importer already packs imported textures in 5.3) |
| `--blender <path>` | Blender executable; default `SKETCHFAB_BLENDER`, then `BLENDER`, then `C:\Program Files\Blender Foundation\Blender 5.3\blender.exe`, then the newest `Blender*` install found |
| `--report <path>` | JSON report output (default: `<blend>.import-report.json`) |
| `--force` | Overwrite existing blend/report/export files (otherwise the import refuses with exit 2) |
| `--json` | Print the JSON report instead of the summary |
| `--verbose` | Also print the full Blender console output on success |

Example (real output for the tested model):

```text
Blender 5.3.1 headless glTF import: OK
  Input:        ...\package\scene.gltf
  Blend:        ...\blender\kart.blend (13.2 MiB)
  Objects:      5 total (1 mesh, 4 empty, 0 armature, 0 light, 0 camera)
  Geometry:     29,960 triangles, 24,741 vertices, 29,960 polygons, 1 mesh object(s)
  Materials:    1 used (material_0)
  Textures:     3 image(s), 4 image texture node(s), 0 missing, 3 packed
  Animations:   0 action(s), 0 armature(s), 0 bone(s)
  Bounds (m):   X=0.574  Y=1.004  Z=0.321  (Blender Z-up; Unreal is cm: 57.4 x 100.4 x 32.1 cm)
  Bounds min:   [-0.287, -0.502, -0.158]
  Bounds max:   [0.287, 0.502, 0.162]
  Export GLB   ...\blender\kart.glb (8.9 MiB)
  Report:       ...\blender\kart.import-report.json
```

FBX and OBJ exports were also verified with Blender 5.3.1 (`kart.fbx` 7.1 MiB,
`kart.obj` 3.2 MiB + `kart.mtl`; `--pack` works). FBX export uses
`apply_scale_options='FBX_SCALE_ALL'`, `axis_forward='-Z'`, `axis_up='Y'` and
embedded textures; check Unreal's import settings for your use case.

Direct Blender use (without the CLI) also works:

```powershell
& 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe' --background --factory-startup --python-exit-code 1 `
    --python Tools/Sketchfab/blender_import.py -- `
    --input Saved/SketchfabTest/b812aaf53fe1494684a9640779f6d811/scene.gltf `
    --blend Saved/SketchfabTest/direct.blend --report Saved/SketchfabTest/direct.report.json
```

## End-to-end test and validation

Reproduce the full workflow with a real model:

```powershell
$py = 'C:\Program Files\Blender Foundation\Blender 5.3\5.3\python\bin\python.exe'
& $py Tools/Sketchfab/selftest.py      # offline unit/self-tests, no network or token needed
& $py Tools/Sketchfab/e2e_test.py      # real Sketchfab model -> download -> Blender import
```

`e2e_test.py` writes only to the git-ignored `Saved/SketchfabTest/e2e/`
directory (it checks with `git check-ignore` and refuses to write third-party
assets into a tracked folder). It runs `search`, `inspect`, `download` and
`import` as child processes, verifies:

- search rows have the required fields and only CC0/CC-BY licenses,
- the model is downloadable and passes the preferred-license policy,
- the downloaded glTF package validates and every listed file exists with the
  right size; `ATTRIBUTION.txt/json` match the metadata,
- Blender 5.3.1 imports the model: triangle count matches the glTF
  (29,960), vertices > 0, bounds > 0 on all axes, materials >= 1, all
  referenced textures present, no missing images,
- the exported GLB is itself a valid glTF 2.0 package with the same triangle count,
- the API token does not appear in command output, attribution files, the
  report, or the evidence JSON.

Evidence from the run committed with this tooling:

| Field | Value |
| --- | --- |
| Model | `Kart Nobara Racing` |
| UID | `b812aaf53fe1494684a9640779f6d811` |
| Author | Stuffin3D.com (`@noobozkurt`), https://sketchfab.com/noobozkurt |
| Model URL | https://sketchfab.com/3d-models/kart-nobara-racing-b812aaf53fe1494684a9640779f6d811 |
| License | CC0 Public Domain (`cc0`), http://creativecommons.org/publicdomain/zero/1.0/ |
| Downloaded | glTF archive, 9,182,747 bytes; package 6 files, 9,807,633 bytes |
| glTF contents | `scene.gltf` + `scene.bin` + 3 PNG textures (baseColor, metallicRoughness, normal) + Sketchfab `license.txt` |
| glTF validation | OK: 1 mesh, 1 material, 3 textures/images, 29,960 triangles, 24,741 vertices, 0 animations |
| Blender 5.3.1 import | 5 objects (1 mesh, 4 empties), 29,960 triangles, 24,741 vertices, 1 material, 3 images (3 packed, 0 missing), 4 image texture nodes, 0 actions |
| Bounding box | min `[-0.287, -0.502, -0.158]`, max `[0.287, 0.502, 0.162]` m; dimensions `0.574 x 1.004 x 0.321` m (Blender Z-up) |
| Outputs | `kart.blend` 13.8 MB, exported GLB 9.3 MB (validated, 29,960 triangles), report JSON |
| Token leak check | passed (token absent from all outputs and generated files) |

The evidence JSON (`e2e-evidence.json`, including every command, exit code and
JSON output) is kept in `Saved/SketchfabTest/e2e/` and is not committed
(`Saved/` is git-ignored). Tested error paths:

| Scenario | Result |
| --- | --- |
| `inspect` unknown but valid UID | exit 5, "Not found (HTTP 404) ... check the model UID" |
| `inspect not-a-uid` | exit 2, "Invalid model UID ... Expected 32 hexadecimal characters" |
| `download` with an invalid token (env var) | exit 4, "Authentication failed (HTTP 401) ... token is missing, invalid or expired" |
| `download` a CC-BY-NC model with default gate | exit 3, license gate message with policy note; nothing downloaded |
| `download` a non-downloadable model (`isDownloadable=false`) | exit 3, clear message; target directory not created |
| `download --format glb` for the test model | exit 0, `model.glb` 5,814,936 bytes, validation OK, ATTRIBUTION files written |
| `import` existing blend without `--force` | exit 2, "Refusing to overwrite existing file(s)" |
| `blender_import.py` with missing input (direct) | Blender exits 1, report has `ok: false` and the error |

## License and attribution policy

Only download and use models whose license permits the intended use. The
default download gate allows only **CC0** and **CC-BY**; anything else is
refused unless a worker explicitly overrides it.

| Sketchfab slug | Meaning | Policy |
| --- | --- | --- |
| `cc0` | CC0 Public Domain | **PREFERRED** - commercial use and modification allowed; credit good practice, not required |
| `by` | CC Attribution 4.0 | **PREFERRED** - credit required; commercial use and modification allowed |
| `by-sa` | CC Attribution-ShareAlike | **CAUTION** - derivatives must use the same license; ask the owner before shipping; blocked by default |
| `by-nc`, `by-nc-sa`, `by-nc-nd` | NonCommercial variants | **NOT ALLOWED FOR COMMERCIAL USE** - do not ship; do not use as a base for project assets |
| `by-nd`, `by-nc-nd` | NoDerivatives variants | **NOT RECOMMENDED** - we convert, optimise and re-material assets, which is not permitted |
| unknown / none | No recognised license | **UNKNOWN** - verify on the model page before any use |

Rules for workers:

1. Prefer CC0 and CC-BY. Check `inspect` (or the table's `LICENSE` column) before
   downloading. The license shown by the API is declared by the uploader;
   confirm it on the Sketchfab model page if the asset will ship.
2. Do not download ripped or copyrighted game assets (cars, tracks, branded
   props) even if someone uploaded them; a permissive tag does not make
   infringing content safe to use. When in doubt, ask the project owner.
3. Keep `ATTRIBUTION.txt` and `ATTRIBUTION.json` next to every copy,
   conversion or derivative of the model (including files kept under
   `Saved/`). The tool writes them automatically; do not delete them.
4. When a model is adopted into the game, add its credit to the top-level
   `CREDITS.md` using the generated markdown, e.g.:

   ```markdown
   [Kart Nobara Racing](https://sketchfab.com/3d-models/kart-nobara-racing-b812aaf53fe1494684a9640779f6d811)
   by [Stuffin3D.com (@noobozkurt)](https://sketchfab.com/noobozkurt)
   is licensed under [CC0 Public Domain](http://creativecommons.org/publicdomain/zero/1.0/).
   Downloaded from Sketchfab on 2026-12-22 (model UID b812aaf53fe1494684a9640779f6d811).
   Modifications: simplified, re-materialed, converted to Unreal units.
   ```

   Record the download date, model UID and what was changed (scaled,
   decimated, re-materialed, etc.). For CC-BY, the credit is mandatory.
   No endorsement by the author is implied.
5. Do not commit raw third-party models and textures to the repository unless
   they are small and clearly attributed (and the owner agrees). Large
   downloads stay under git-ignored `Saved/` or outside the repo entirely;
   commit only processed game assets through the normal LFS workflow.
6. Keep licence texts and attribution files with any distributed build that
   includes the asset.

## Token handling

- The CLI reads the token from the **`SKETCHFAB_API_TOKEN` environment
  variable first**, and falls back to the single-line file
  `C:\Users\suun\.sketchfab-token` (override with `--token-file` or
  `SKETCHFAB_TOKEN_FILE`). On this machine the file is already provisioned
  for the owner's account (`zunish`); `doctor` verifies it against
  `GET https://api.sketchfab.com/v3/me` with header `Authorization: Token <token>`.
- The token is never printed, logged, written to attribution/evidence files
  or committed. Error messages are scrubbed defensively. The environment
  variable wins over the file, so a stale process-level variable can cause
  401s; clear it or update it if `doctor` fails.
- The API token header is sent only to `api.sketchfab.com`. Archive downloads
  use pre-signed S3 URLs, which must not receive the `Authorization` header
  (S3 rejects two auth mechanisms); cross-host redirects drop the header.
- Do not paste the token into repo files, docs, issues, chat, or notes. To set
  it in a shell without typing the value:

  ```powershell
  $env:SKETCHFAB_API_TOKEN = (Get-Content "$env:USERPROFILE\.sketchfab-token" -Raw).Trim()
  ```

  Removing/rotating it is done on Sketchfab; update the file or the user
  environment variable accordingly.

## How vehicle and track workers should use this

1. **Find candidates** with a face budget and preferred licenses:

   ```powershell
   & Tools/Sketchfab/sketchfab.ps1 search --query "wheel" --license "cc0,by" --max-faces 50000 --sort likes --count 12
   & Tools/Sketchfab/sketchfab.ps1 search --query "trackside" --license cc0 --license by --max-faces 120000 --animated no --json
   ```

2. **Inspect** the chosen UID: confirm license/policy, downloadable flag,
   face count, animation flag and attribution. Pick CC0/CC-BY.
3. **Download** into `Saved/Sketchfab/<short-name>/` (or `--out` a scratch
   folder outside the repo). The package and `ATTRIBUTION.*` stay git-ignored.
4. **Import headlessly** and read the report (`--json` or the printed stats):
   triangle/vertex counts, material and texture counts, missing images, and
   the bounding box in metres. The glTF pipeline converts Y-up to Blender
   Z-up; Unreal is Z-up in centimetres, so multiply metres by 100
   (e.g. the test kart is `57.4 x 100.4 x 32.1 cm`). Check that the scale is
   what you expect for the prop - Sketchfab uploads are often not to real
   scale and pivots may be off-centre (`bounds.center` is in the report).
   Use `--blend`/`--glb`/`--fbx`/`--obj` outputs as the hand-off.
5. **Optimise for the game**: 30k-triangle props are fine for hero vehicles
   and close-up scenery but expensive when instanced dozens of times on a
   track. Decimate or retopo, build LODs, atlas/compress textures (the test
   model ships 2K PNGs), and replace materials with project materials where
   appropriate. Do this in your own working copy, keeping the original
   download and ATTRIBUTION files intact.
6. **For vehicles**: import into Blender, check wheelbase/track width against
   `Tools/Vehicle/` conventions, separate wheels/pivots if the model is a
   single mesh, and export FBX/GLB for Unreal or re-use the project's existing
   conversion scripts. Keep the `.blend` source under `Saved/`.
7. **For tracks**: check footprint, orientation and material slots; merge
   static pieces into environment meshes and consider Nanite/LOD strategy as
   with existing `Tools/Track/` assets.
8. **Credit before merging**: append the `credits_markdown` line from
   `ATTRIBUTION.json` to `CREDITS.md` (or the relevant doc) once a model is
   adopted, with download date, UID and modifications. Do not merge third-party
   assets into game content casually; keep this tooling PR limited to
   `Tools/Sketchfab/`.

## Runtime and portability

- Verified on Windows with PowerShell 7.6.11 and Blender 5.3.1
  (`C:\Program Files\Blender Foundation\Blender 5.3`), using Blender's
  bundled Python 3.13.13. Only the standard library is used.
- `sketchfab.ps1` resolves Python in this order: `SKETCHFAB_PYTHON`, then the
  bundled Python under `SKETCHFAB_BLENDER` or the default Blender 5.3 install
  (`<blender-dir>\<version>\python\bin\python.exe`), then `python.exe` on PATH.
  It sets `PYTHONUTF8=1` and `PYTHONIOENCODING=utf-8` for clean Unicode output.
- Blender resolution order: `--blender`, `SKETCHFAB_BLENDER`, `BLENDER`,
  `C:\Program Files\Blender Foundation\Blender 5.3\blender.exe`, then the
  newest `Blender*` folder under `C:\Program Files\Blender Foundation`.
- Scripts locate the repo root from their own path, so `Saved/Sketchfab/...`
  defaults work from any worktree. Relative `--out` paths resolve from the
  current directory.
- Staging directories are created next to the target (hidden
  `.<name>.staging-<pid>-<id>` folders, removed automatically on success and
  failure) instead of the system temp folder.
- Windows PowerShell 5.1 should also work (the wrapper is ASCII-only); if
  script execution is blocked, run `sketchfab.py` directly with Blender's
  Python as shown above.

## Troubleshooting

| Symptom | Likely cause / fix |
| --- | --- |
| Exit 4, `Authentication failed (HTTP 401)` | Token missing, invalid, expired, or a stale `SKETCHFAB_API_TOKEN` env var overrides the file. Run `doctor`; check with `Remove-Item Env:SKETCHFAB_API_TOKEN` or refresh it; verify the token file has a single line. |
| Exit 3, `Access denied (HTTP 403)` | The token's account may lack permission for the model, it may be private/restricted, or the author requires accepting terms/claiming the model on Sketchfab. |
| Exit 3, license gate message | License is outside `--allowed-licenses` (default `cc0,by`). Use a preferred model, or if approved pass `--allowed-licenses "cc0,by,by-sa"` or `--accept-any-license`. |
| Exit 3, `not downloadable on Sketchfab (isDownloadable=false)` | Author disabled downloads. Pick another model. |
| Exit 5, `Not found (HTTP 404)` | UID typo or removed model. UIDs are the 32-hex string at the end of a Sketchfab model URL. |
| `Sketchfab did not return a 'gltf' download ... Available formats: glb, source` | Model only offers other formats. Re-run with `--format glb` (the importer accepts GLB). `source`/`usdz`/`fbx`/`obj` archives are not handled. |
| Exit 2, `Invalid model UID` | UID must be 32 hex characters; pass only the UID, not the full URL. |
| `No Python interpreter found` from the wrapper | Set `SKETCHFAB_PYTHON` or `SKETCHFAB_BLENDER`, install Blender 5.3, or call `sketchfab.py` with Blender's Python directly. |
| `Blender executable not found` / `Blender import failed` | Pass `--blender <path>`, set `SKETCHFAB_BLENDER`, or check `doctor`. Blender failures print the tail of Blender's output; the report JSON contains `error` and `traceback`. |
| `Refusing to overwrite existing file(s)` or `Target directory ... already exists` | Add `--force` or choose different `--blend`/`--out` paths. |
| Search table/warnings look odd with non-ASCII titles | Use `--json` for scripts; the wrapper forces UTF-8. Titles are truncated only in the table, never in JSON. |
| Bounding box looks huge/tiny | Sketchfab models use arbitrary scale. Compare `bounds.dimensions` (metres) with reality, scale in Blender, keep the original download. |
| Texture counts missing | Check `images_missing` in the import report; glTF exts such as KTX2/Draco may need Blender support. `-W` warnings in the validation show required extensions. |
| Archive errors during download | Network/proxy interruption or Sketchfab S3 error; retry. Nothing is left in the target on failure. |

## Limitations and notes

- **Formats**: only Sketchfab's `gltf` archive and `glb` file are downloaded
  and validated. `source` (often `.blend`/FBX), `usdz`, `fbx` and `obj`
  download endpoints are not implemented; the error lists what the model offers.
- **Materials/textures**: Sketchfab's auto-converted glTF may merge materials
  and provide a baseColor + metallicRoughness + normal set (the tested kart has
  1 material, 3 images, 4 texture nodes). The original DCC material graph is
  only in the `source` archive. Texture resolution can be large (2K PNGs);
  re-encode/compress for the game. Blender's glTF importer packs imported
  images into the `.blend` automatically in 5.3; external files are listed in
  the report if any are missing.
- **Vertex counts**: Sketchfab metadata counts vertices before glTF splits
  them by UV/normal seams. Test model: metadata 14,825 vertices vs 24,741 glTF
  POSITION entries; triangles match (29,960).
- **Animations/rigs**: imported armatures, bones, actions and shape keys are
  counted, but no retargeting, animation compression or Unreal compatibility
  validation is done.
- **Validation depth**: structure and referenced files are checked (glTF 2.x,
  buffers, images, index ranges, GLB header/chunks). It is not a full Khronos
  validator; compressed-mesh extensions (Draco, meshopt, KTX2) are reported as
  warnings and rely on Blender's support.
- **Pagination**: Sketchfab returns at most 24 results per request. Multiple
  `--license` filters are queried and merged without pagination; `--min-faces`,
  `--max-faces` and `--max-vertices` filter only the fetched page.
- **License data**: policy levels are rule-of-thumb guidance based on the
  Sketchfab license slug the uploader selected; they are not legal advice.
  AI-generated models are sometimes tagged as such; check the description.
- **Unreal import** is not automated here: use the Blender outputs or your
  existing `Tools/Vehicle` / `Tools/Track` pipelines. FBX export options target
  common Unreal settings but should be verified in-editor.
- **Disk/time**: downloads are full archives with no resume; Blender import
  of large models can take a while (`--timeout` default 900 s). Clean old
  `Saved/SketchfabTest` directories manually if disk space matters.
- **Blender versions**: tested with Blender 5.3.1 only. Operator keyword
  filtering lets the import script tolerate small API changes in other
  versions, but they are unverified.
- **Exit codes**: `0` success, `1` error/validation/network, `2` usage/config,
  `3` not downloadable/forbidden/license gate, `4` authentication (HTTP 401),
  `5` not found (HTTP 404).
