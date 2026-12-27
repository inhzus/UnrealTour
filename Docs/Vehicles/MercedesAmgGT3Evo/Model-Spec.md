# Mercedes-AMG GT3 Evo (#3 Red Bull) — Vehicle Model & Handoff Specification

**Vehicle ID:** `MercedesAmgGT3Evo` (`ETourVehicleId::MercedesAmgGt3Evo`)
**Display Name:** Mercedes-AMG GT3 Evo
**Livery:** Red Bull #3 (DTM)
**Asset Root:** `/Game/Vehicle/MercedesAmgGT3Evo` (`Content/Vehicle/MercedesAmgGT3Evo/`, 40 `.uasset` files, **23.90 MiB** via Git LFS)
**Owner Team:** `vehicle` (Wave 1A, Bot Item 287)

## 1. Source & Attribution
- **Title:** Mercedes Benz AMG GT3 Red Bull
- **Author:** `toddeppe` (https://sketchfab.com/toddeppe)
- **Model URL:** https://sketchfab.com/3d-models/mercedes-benz-amg-gt3-red-bull-83c34fe5c0d64d838bc3c5e0f2d7f56a
- **Sketchfab UID:** `83c34fe5c0d64d838bc3c5e0f2d7f56a`
- **License:** CC BY 4.0 (https://creativecommons.org/licenses/by/4.0/)
- **Attribution Record:** `Docs/Vehicles/MercedesAmgGT3Evo/ATTRIBUTION.json` + `CREDITS.md`

## 2. UE-Verified Geometry & Wheel Layout Contract
- **Wheelbase:** `262.50 cm` (`2.625 m`, Front `+128.625 cm` / Rear `-133.875 cm`, **51/49** front-mid static split)
- **Track / Half-Track:** `164.00 cm` / `82.00 cm`
- **Rolling Radius & Slick Widths:** `34.00 cm` (`680 mm` dia) × `31.50 cm` front / `33.50 cm` rear (all 4 tires smoothly subdivided `576 -> 2,304 tris/tire`, exact `(0.00, 0.00, 0.00)` cm hub pivot!)
- **Shell UE Bounds (cm):** `min=(-237.37, -102.35, -42.40)`, `max=(+225.71, +102.42, +76.35)`, size `463.09 × 204.77 × 118.75 cm`
- **Front Nose Ahead of CG:** `FrontNoseAheadCm = 225.71`, `BodyCentreCm = -5.83`, `StaticShellLiftM = 0.0` (76.0 mm static splitter baked)
- **Chaos Collision Box (cm):** `Extent=(231.54, 102.39, 32.0)`, `CenterOffset=(-5.83, 0.0, 0.0)`
- **Fender & Liner Clearances (`±25°` full lock):** FL/FR vertical arch `+42.0–53.88 mm`, RL/RR `+139.74 mm` (582 inner liner verts recessed)
- **LOD Chain:** Shell 4 LODs (`292k -> 93.7k -> 35.1k -> 14.0k` verts), Wheels 3 LODs, Brakes 3 LODs (`427,379` LOD0 total tris)

## 3. Materials & ACES-Safe 3-Channel Taillights
- 7 consolidated slots: `BODY` (clear-coat + Red Bull Navy chroma repaint), `CHASSIS`, `GLASS` (`output_translucent_velocity = True`), `BRAKELIGHT`, `INTERIOR`, `TIRE`, `WHEEL` (`SpinSpeed` exposed).
- `MI_MercedesAmgGT3Evo_BrakeLight`: `UseDualChannelBrake = 1.0`, `MetallicScale = 0.0`, `BaseColorScale = 0.22`, `IdleEmissiveRef = 0.56`, `PeakEmissiveRef = 3.80`, `RainLightIdle = 0.68`, `RainLightPeak = 2.80`, ACES-safe crimson `float3(1.0, 0.002, 0.016)`.
- Disjoint 3-channel mask (`T_MercedesAmgGT3Evo_BRAKELIGHT_Emissive`): `R = DRL (22,604 px)`, `G = Brake (19,472 px)`, `B = Center High-Mount + Diffuser FIA RainLight (9,954 px)`. Rear covers (`Glass-TailLightCover` rear half) routed into `BRAKELIGHT` so distant opaque `GLASS` swap (`> 35 m`) never occludes taillights.
