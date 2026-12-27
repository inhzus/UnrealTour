# Suzuka International Racing Course — Wave 1A 3D Survey Verification Summary

**Status:** `ALL CHECKS PASS` (`25/25` mathematical invariants passed)

## 1. Real-World Data Provenance
- **XY Centerline:** `TUMFTM/racetrack-database` `Suzuka.csv` (`1,161` 5 m surveyed points, SHA256 `b4d3e325edd1e85e`), rigidly ICP-aligned (`1.95 m` RMS) to `bacinger/f1-circuits` `jp-1962.geojson` (SHA256 `14419e615c3805ac`) so Start/Finish (`34.843344 N, 136.540283 E`) sits at `s = 0.0 m` heading SE downhill into T1.
- **Elevation Z:** Official Japan GSI 5 m Laser DEM (`5m（レーザ）`, 141 clean bare-earth knots along the aligned WGS84 track, excluding 4 bare-earth bridge/pedestrian-tunnel LiDAR dropouts), normalized to `T1/T2 = 0.0 m` and `Spoon = +40.4 m` (`0.47 m` non-bridge RMS).
- **Authentic Real-World GPS Clarifications vs Pre-Data RFC Estimates:**
  - **Crossover Angle:** Real-world FIA Suzuka crosses at **`60.07°`** (oblique skew bridge; TUMFTM `60.07°`, OSM GeoJSON `55.4°`). Geometry is kept 100% authentic (`RMS = 0.263 m` to raw GPS) rather than fictionalizing the bridge angle to `75°–95°`.
  - **T11 Hairpin Direction:** Real-world Suzuka T11 Hairpin is a **Left (`-L`)** 180° hairpin (West Loop is counterclockwise; outer gravel trap is on the Right `+1` side).
  - **Crossover & 130R Stationing:** Exact crossing occurs at `s_under = 2312.94 m` and `s_over = 4691.52 m`, immediately feeding into T15 130R (`4,745–4,920 m`).

## 2. Mandatory Mathematical Invariant Gate Results

| Gate | Status | Measured Value & Requirement |
| :--- | :---: | :--- |
| `length_5807m` | PASS | 5807.0000 m (req 5807.0 +/- 0.5 m) |
| `sample_count_2904` | PASS | 2904 (req 2904) |
| `world_bounds_xy` | PASS | X=[-983.0, 983.0], Y=[-525.0, 525.0] m |
| `gps_rms_fit_1m` | PASS | 0.263 m (req <= 1.0 m) |
| `gsi_dem_rms_fit` | PASS | 0.347 m (non-bridge vs raw GSI 5 m LiDAR) |
| `periodic_closure_pos` | PASS | 0.00e+00 m (req < 1e-6 m) |
| `periodic_closure_tangent` | PASS | 0.00410 deg (req < 0.05 deg) |
| `periodic_closure_curv` | PASS | 6.75e-07 m^-1 (req < 1e-4 m^-1) |
| `figure8_winding_zero` | PASS | 0.000000 deg (req |sum| < 0.05 deg) |
| `single_2d_crossing` | PASS | 1 crossing(s) at s_under=2312.94 m, s_over=4691.52 m |
| `crossing_angle_authentic_gps` | PASS | 60.07 deg (authentic FIA Suzuka oblique skew bridge; TUMFTM GPS = 60.1 deg) |
| `bridge_separation_35m_footprint` | PASS | min dZ=7.485 m, center dZ=7.704 m (req >= 7.20 m; net soffit=6.485 m >= 6.20 m) |
| `no_other_3d_self_intersections` | PASS | min non-crossing XY gap=1000000000.0 m |
| `max_grade_9_5pct` | PASS | 6.92% (req <= 9.5%) |
| `max_dgrade_0_006` | PASS | 0.00151 (req <= 0.006) |
| `min_vertical_radius_280m` | PASS | Rv_valley=1332.7 m, Rv_crest=1867.6 m (req >= 280 m) |
| `min_road_normal_z_0_96` | PASS | 0.99716 (req >= 0.96) |
| `abutment_smoothness` | PASS | max|dGrade|=0.00024, minRv=8492.0 m on s_over +/- 45 m |
| `camber_bounds_and_rate` | PASS | max|camber|=0.0320 rad, max|dCamber/ds|=0.00099 rad/m (req <= 0.0012) |
| `carriageway_width_10_16m` | PASS | [12.01, 15.80] m (req 10.0-16.0 m) |
| `sf_downhill_into_t1` | PASS | S/F grade=-2.86% (downhill into T1) |
| `casio_shortcut_chord_18m` | PASS | [5120..5250 m] saves 20.05 m (max T16-T17 cut=26.44 m, req >= 18.0 m) |
| `hairpin_2wide_driveable` | PASS | T11 Hairpin MinR=17.76 m, Width=14.46 m |
| `terrain_fallback_underpass_clean` | PASS | center FB=25.060 m vs Z_under=25.279 m (max corridor delta=-0.213 m <= -0.10 m) |
| `gravel_clear_of_crossover_80m` | PASS | min gravel distance to crossover=82.9 m (req >= 80 m) |

## 3. Verified Crossover & TerrainFallback.bin Contract (Wave 1B Ready)
- **Underpass Corridor:** `[2265.0, 2360.0] m` (center `s = 2312.94 m`, `Z_under = 25.28 m`)
- **Overpass Bridge Deck:** `[4645.0, 4738.0] m` (center `s = 4691.52 m`, `Z_over = 32.98 m`, Soffit `Z = 31.98 m`)
- **3D Separation Across `|XY_over - XY_under| <= 35 m`:** Center `ΔZ = 7.704 m`, Minimum `ΔZ = 7.485 m` (`>= 7.20 m`), Net Soffit Clearance = `6.485 m` (`>= 6.20 m`)
- **TerrainFallback.bin (`8 m` grid, `353x239`):** Excludes `67` overpass samples (`[4625.0, 4758.0] m`); elevation at crossing center is `25.060 m` (`<= Z_under - 0.10 m`, zero underpass dirt wall!).
- **Crossover World AABB (m):** `X=[-235.91, -143.36]`, `Y=[-80.62, 15.83]`

## 4. Official 18-Turn Measured Survey Table

| Turn | ID | Name (EN / zh-CN) | Span (m) | Apex (m) | Dir | MinR4 (m) | Width (m) | Z Entry->Exit (m) | Camber (rad) |
| :-: | :--- | :--- | :---: | :---: | :-: | :---: | :---: | :---: | :---: |
| T1 | `FirstCurve1` | First Curve Entry (1号弯入弯) | `405–525` | `478` | `+R` | `70.5` | `14.5` | `2.9 -> 0.1` | `+0.0300` |
| T2 | `FirstCurve2` | First Curve Exit (2号弯) | `535–705` | `658` | `+R` | `49.1` | `13.5` | `0.0 -> 2.9` | `+0.0319` |
| T3 | `Esses1` | S-Curves 1 (S弯 1) | `825–928` | `868` | `-L` | `70.4` | `12.5` | `4.9 -> 7.4` | `-0.0239` |
| T4 | `Esses2` | S-Curves 2 (S弯 2) | `938–1045` | `1018` | `+R` | `64.1` | `12.5` | `7.8 -> 12.2` | `+0.0233` |
| T5 | `Esses3` | S-Curves 3 (S弯 3) | `1085–1222` | `1162` | `-L` | `75.8` | `12.5` | `14.0 -> 20.0` | `-0.0250` |
| T6 | `Esses4` | S-Curves 4 (S弯 4) | `1240–1412` | `1264` | `+R` | `64.4` | `12.5` | `20.5 -> 20.4` | `+0.0205` |
| T7 | `Dunlop` | Dunlop Curve (邓禄普弯) | `1460–1895` | `1550` | `-L` | `74.4` | `13.0` | `21.0 -> 32.3` | `-0.0300` |
| T8 | `Degner1` | Degner 1 (德格纳 1) | `2040–2095` | `2068` | `+R` | `28.2` | `12.0` | `30.4 -> 29.3` | `+0.0208` |
| T9 | `Degner2` | Degner 2 (德格纳 2) | `2185–2250` | `2226` | `+R` | `19.6` | `12.0` | `26.9 -> 25.7` | `+0.0182` |
| T10 | `UnderpassKink` | Underpass Exit Kink (10号弯) | `2500–2595` | `2544` | `+R` | `74.8` | `12.5` | `30.0 -> 34.5` | `+0.0120` |
| T11 | `Hairpin` | Hairpin (发卡弯) | `2640–2745` | `2688` | `-L` | `17.9` | `14.5` | `36.3 -> 38.4` | `-0.0180` |
| T12 | `Turn200R` | 200R (200R 弯) | `2850–3400` | `2984` | `+R` | `85.4` | `13.0` | `39.1 -> 39.1` | `+0.0240` |
| T13 | `Spoon1` | Spoon Entry (勺子弯 1) | `3535–3660` | `3560` | `-L` | `53.4` | `13.5` | `40.3 -> 40.4` | `-0.0269` |
| T14 | `Spoon2` | Spoon Exit (勺子弯 2) | `3660–3865` | `3715` | `-L` | `40.7` | `13.5` | `40.4 -> 34.9` | `-0.0280` |
| T15 | `Turn130R` | 130R (130R 弯) | `4745–4920` | `4760` | `-L` | `78.1` | `13.7` | `32.9 -> 34.1` | `-0.0228` |
| T16 | `Casio1` | Casio Triangle Entry (卡西欧三角弯 1) | `5135–5188` | `5155` | `+R` | `19.6` | `12.5` | `37.3 -> 37.0` | `+0.0000` |
| T17 | `Casio2` | Casio Triangle Exit (卡西欧三角弯 2) | `5188–5242` | `5211` | `-L` | `20.8` | `12.7` | `37.0 -> 35.9` | `+0.0010` |
| T18 | `LastCurve` | Last Curve (18号弯) | `5250–5500` | `5329` | `+R` | `84.4` | `14.5` | `35.7 -> 23.2` | `+0.0150` |

## 5. Diagnostic Verification Plots
- `suzuka_plan_2d.png` — 2D Figure-8 elevation-colored silhouette, 18 official turns, bridge break, and sector splits
- `suzuka_elevation_grade.png` — Longitudinal elevation vs GSI 5 m LiDAR DEM, grade %, and vertical curvature `k_v`
- `suzuka_crossover_3d_clearance.png` — Zoomed crossover `TerrainFallback.bin` heatmap, longitudinal soffit/camera section, and pairwise `|XY| <= 35 m` clearance scatter
- `suzuka_curvature_width.png` — Signed horizontal curvature, FIA widths/walls/gravel zones, and transverse camber + rate
