# BMW M4 GT3 (#46 Team WRT Rossi) — Vehicle Model & Handoff Specification

**Vehicle ID:** `BmwM4GT3` (`ETourVehicleId::BmwM4Gt3`)
**Display Name:** BMW M4 GT3
**Livery:** Team WRT #46 Valentino Rossi (WEC LMGT3)
**Asset Root:** `/Game/Vehicle/BmwM4GT3` (`Content/Vehicle/BmwM4GT3/`, 44 `.uasset` files, **43.33 MiB** via Git LFS)
**Owner Team:** `vehicle` (Wave 1A, Bot Item 287)

## 1. Source & Attribution
- **Title:** BMW M4 GT3
- **Author:** `toddeppe` (https://sketchfab.com/toddeppe)
- **Model URL:** https://sketchfab.com/3d-models/bmw-m4-gt3-cbf6fd3ea47f41b3aad3f385ee0ee853
- **Sketchfab UID:** `cbf6fd3ea47f41b3aad3f385ee0ee853`
- **License:** CC BY 4.0 (https://creativecommons.org/licenses/by/4.0/)
- **Attribution Record:** `Docs/Vehicles/BmwM4GT3/ATTRIBUTION.json` + `CREDITS.md`

## 2. UE-Verified Geometry & Wheel Layout Contract
- **Mesh Optimization:** UV-aware seam-welded across Sketchfab 64k glTF chunks and cleanly un-subdivided from `2,560,887` subdiv-2 studio triangles down to **`536,402` crisp hero LOD0 triangles** with preserved UV0 seams and zero-artifact smooth normals.
- **Wheelbase:** `291.70 cm` (`2.917 m`, Front `+145.85 cm` / Rear `-145.85 cm`, **50/50** front-engine static split)
- **Track / Half-Track:** `163.00 cm` / `81.50 cm`
- **Rolling Radius & Slick Widths:** `34.00 cm` (`680 mm` dia) × `31.50 cm` front / `33.50 cm` rear (quad-unsubdivided `~1,934 tris/tire`, exact `(0.00, 0.00, 0.00)` cm hub pivot!)
- **Shell UE Bounds (cm):** `min=(-266.93, -104.12, -42.43)`, `max=(+237.03, +103.91, +95.49)`, size `503.96 × 208.03 × 137.92 cm` (body `X=[-254.12, +233.37] cm`)
- **Front Nose Ahead of CG:** `FrontNoseAheadCm = 237.03`, `BodyCentreCm = -14.95`, `StaticShellLiftM = 0.0` (88.0 mm static splitter baked)
- **Chaos Collision Box (cm):** `Extent=(245.58, 101.56, 32.0)`, `CenterOffset=(-8.55, 0.0, 0.0)`
- **Fender & Liner Clearances (`±25°` full lock):** FL/FR vertical arch `+39.38–53.24 mm`, RL/RR `+153.99 mm` (943 inner liner verts recessed)
- **LOD Chain:** Shell 4 LODs (`296k -> 90.7k -> 34.6k -> 14.1k` verts), Wheels 3 LODs, Brakes 3 LODs

## 3. Materials & ACES-Safe 3-Channel Taillights
- 8 slots: `BODY` (clear-coat + Matte Black base repaint), `CHASSIS` (from `FLOOR`), `GLASS` (motorsport-yellow front DRLs, `output_translucent_velocity = True`), `BRAKELIGHT`, `INTERIOR`, `INSIDE`, `TIRE`, `WHEEL` (`SpinSpeed` exposed).
- `MI_BmwM4GT3_BrakeLight`: `UseDualChannelBrake = 1.0`, `MetallicScale = 0.0`, `BaseColorScale = 0.22`, `IdleEmissiveRef = 0.56`, `PeakEmissiveRef = 3.80`, `RainLightIdle = 0.68`, `RainLightPeak = 2.80`, ACES-safe crimson `float3(1.0, 0.002, 0.016)`.
- Disjoint 3-channel mask (`T_BmwM4GT3_BRAKELIGHT_Emissive`): `R = Outer G82 OLED DRL (9,153 px)`, `G = Inner Trunk Brake Clusters (44,349 px)`, `B = Center Diffuser FIA RainLight (2,601 px)`. All outer rear lens covers routed into `BRAKELIGHT` for non-occluding distant tier (`> 35 m`).
