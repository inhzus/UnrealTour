# McLaren 720S GT3 (#70 Inception Racing) — Vehicle Model & Handoff Specification

**Vehicle ID:** `McLaren720SGT3` (`ETourVehicleId::McLaren720SGt3`)
**Display Name:** McLaren 720S GT3
**Livery:** Inception Racing #70 Papaya Orange (WEC LMGT3)
**Asset Root:** `/Game/Vehicle/McLaren720SGT3` (`Content/Vehicle/McLaren720SGT3/`, 40 `.uasset` files, **26.43 MiB** via Git LFS)
**Owner Team:** `vehicle` (Wave 1A, Bot Item 287)

## 1. Source & Attribution
- **Title:** McLaren 720s GT3 (Inception)
- **Author:** `toddeppe` (https://sketchfab.com/toddeppe), base model credited to `MattDoesBlender`
- **Model URL:** https://sketchfab.com/3d-models/mclaren-720s-gt3-inception-3291b17466264d06bbb7f21881254116
- **Sketchfab UID:** `3291b17466264d06bbb7f21881254116`
- **License:** CC BY 4.0 (https://creativecommons.org/licenses/by/4.0/)
- **Attribution Record:** `Docs/Vehicles/McLaren720SGT3/ATTRIBUTION.json` + `CREDITS.md`

## 2. UE-Verified Geometry & Wheel Layout Contract
- **Wheelbase:** `267.00 cm` (`2.670 m`, Front `+154.86 cm` / Rear `-112.14 cm`, **42/58** mid-engine static split)
- **Track / Half-Track:** `165.00 cm` / `82.50 cm`
- **Rolling Radius & Slick Widths:** `34.00 cm` (`680 mm` dia) × `30.50 cm` front / `33.50 cm` rear (1,440 F / 1,600 R smooth staggered tires, `<= 0.05 cm` hub pivot accuracy!)
- **Shell UE Bounds (cm):** `min=(-202.14, -104.77, -42.77)`, `max=(+269.17, +104.77, +67.63)`, size `471.30 × 209.55 × 110.41 cm` (body `X=[-189.86, +259.85] cm`)
- **Front Nose Ahead of CG:** `FrontNoseAheadCm = 269.17`, `BodyCentreCm = 33.52`, `StaticShellLiftM = 0.0`
- **Chaos Collision Box (cm):** `Extent=(229.52, 104.78, 32.0)`, `CenterOffset=(39.66, 0.0, 0.0)`
- **Fender & Liner Clearances (`±25°` full lock):** FL/FR vertical arch `+14.08–33.85 mm` (`VisualArchBumpMaxFrontM = 0.020 m`), RL/RR positive clearance (1,335 inner liner verts recessed)
- **LOD Chain:** Shell 4 LODs (`251k -> 81.0k -> 31.6k -> 12.6k` verts), Wheels 3 LODs, Brakes 3 LODs (`407,190` LOD0 total tris)

## 3. Materials & ACES-Safe 3-Channel Taillights
- 7 consolidated slots: `BODY` (clear-coat + Papaya Orange chroma repaint), `CHASSIS`, `GLASS` (`output_translucent_velocity = True`), `BRAKELIGHT`, `INTERIOR`, `TIRE` (mapped from `Tyre`), `WHEEL` (`SpinSpeed` exposed).
- `MI_McLaren720SGT3_BrakeLight`: `UseDualChannelBrake = 1.0`, `MetallicScale = 0.0`, `BaseColorScale = 0.22`, `IdleEmissiveRef = 0.56`, `PeakEmissiveRef = 3.80`, `RainLightIdle = 0.68`, `RainLightPeak = 2.80`, ACES-safe crimson `float3(1.0, 0.002, 0.016)`.
- Disjoint 3-channel mask (`T_McLaren720SGT3_BRAKELIGHT_Emissive`): `R = Upper Curved Red LED Eyebrow DRL (62,800 px)`, `G = Lower Brake Clusters (23,650 px)`, `B = Built-In Center 15-LED Lifeline FIA RainLight (3,182 px, aperture-cleared)`. Outer rear lens glass routed into `BRAKELIGHT` for non-occluding distant tier (`> 35 m`).
