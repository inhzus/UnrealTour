# Vehicle Side-Profile QA & Refined Sable Reproduction

Self-contained offline tooling for measuring Blender vehicle silhouettes against a real reference side photo and regenerating the refined `Sable` alternative with fixed wheels/tires and a raised carbon fixed rear wing.

## Tracked Files (`Tools/Vehicle/`)
- `SableOrigSnapshot.blend` (Git LFS) — read-only baseline snapshot of the original `Sable.blend` (no external linked libraries or images).
- `SableRefined.blend` (Git LFS) — editable refined Blender source generated from `SableOrigSnapshot.blend` (no external linked libraries or images; relative render path `//../../Saved/SableRefinedHero.png`).
- `RefineSableProfile.py` — repeatable offline Blender script that leaves `04 Wheel *`, `05 Brake *`, `Studio`, and materials untouched while rebuilding body, glazing, optics, cabin, trim, and the twin-pylon fixed rear wing, with optional `.glb`/`.fbx`/Hero preview exports.
- `ProfileCheck.py` — non-destructive Blender background QA checker that renders both true orthographic side views (`Left +Y`, `Right -Y`), measures 3D silhouette/wheel/arch/glazing/wing geometry, overlays a wheelbase-and-ground-normalized reference photo, and optionally renders a compact multi-angle 3D QA sheet (`--multi-angle`).

## Offline Reproduction (Blender 5.3+)

### 1. Regenerate `SableRefined.blend` and Preview Exports (Fully Offline)
```powershell
& "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" -b "Tools/Vehicle/SableOrigSnapshot.blend" `
  --python "Tools/Vehicle/RefineSableProfile.py" -- `
  --out "Tools/Vehicle/SableRefined.blend" `
  --export-glb "Saved/ProfileCheck/Sable_refined.glb" `
  --export-fbx "Saved/ProfileCheck/Sable_refined.fbx" `
  --render-hero "Saved/ProfileCheck/Sable_refined_hero.png"
```

### 2. Run Non-Destructive Side-Profile & Multi-Angle QA (Optional Local Reference Photos)
Third-party reference photos are intentionally excluded from git. Supply local paths via `--ref` (pure side photo) and optional `--ref2` (rear 3/4 reference):
```powershell
# Baseline original snapshot
& "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" -b "Tools/Vehicle/SableOrigSnapshot.blend" `
  --python "Tools/Vehicle/ProfileCheck.py" -- `
  --ref "<local-path-to-su7-ultra-side.jpg>" `
  --outdir "Saved/ProfileCheck/orig" --label "Sable (Original)"

# Refined source + before/after sheet + multi-angle 3D QA sheet
& "C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" -b "Tools/Vehicle/SableRefined.blend" `
  --python "Tools/Vehicle/ProfileCheck.py" -- `
  --ref "<local-path-to-su7-ultra-side.jpg>" `
  --ref2 "<local-path-to-su7-ultra-rear34.jpg>" `
  --outdir "Saved/ProfileCheck/refined" --label "Sable (Refined)" `
  --before-json "Saved/ProfileCheck/orig/metrics.json" `
  --before-left "Saved/ProfileCheck/orig/side_left_labeled.png" `
  --multi-angle
```

## Current body

The refined shell uses a tapered rear loft, a slimmer window surround, recessed fender vents, lower side channels and an electric rear diffuser. It keeps the wheel and brake pivots and the seven-piece fixed wing. To check the imported result in the game, use the README photo command with `-TourSide -TourDetails`. Review both profiles, the straight rear shot and the low view of the reflected tail.

## Historical export checks before the tapered rear and inset vents
- **GLB / FBX preview exports:** Verified via clean factory-startup re-import in Blender 5.3 to preserve all 979 objects, all 8 pivots (`Wheel FL/FR/RL/RR | Pivot` with 177 children each, `Brake FL/FR/RL/RR | Pivot` with 3 children each), all 7 wing meshes (`Carbon`/`Smoked`), and multi-material paint/glazing groups (`Fastback | canopy and shoulders` with `Paint`, `Smoked`, `Glass`).
- **`ExportHardware.py` (`feature/vehicle`):** That legacy Kestrel baker reads collection `'06  Race hardware'`, whereas `Sable` follows `BuildSable.py` and uses `'06  Detail'`. All meshes in `'06  Detail'` (13,666 verts / 26,008 tris total; 3,620 verts / 6,920 tris for the 7 wing parts) fit inside `ExportHardware.py`'s `int16` cmx100 bounds, `65,535` vertex index limit, and valid `TourCoachwork` finish names if pointed at `'06  Detail'`.
