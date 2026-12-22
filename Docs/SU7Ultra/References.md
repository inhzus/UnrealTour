# Xiaomi SU7 Ultra reference sheet

Collected for the vehicle model/material upgrade (branch `orca/upgrade-vehicle`).
Raw reference downloads and crops live in `Saved/SU7Ultra/refs/` (gitignored);
the curated crops used in the comparison sheets are copied to
`Docs/SU7Ultra/references/`. All reference photos are Xiaomi official press
imagery from [xiaomiev.com/ultra](https://www.xiaomiev.com/ultra) (fetched via
the official site's public image assets); they are used here only as visual
comparison references and are not redistributed as game assets.

## Dimensions and specs

| Item | Real SU7 Ultra | Model (UE / Blender) | Source |
|---|---:|---:|---|
| Length | 5115 mm (fixed-wing body; 5070 mm active-wing body) | 5112.2 mm (splitter to diffuser) | [Xiaomi car config](https://www.xiaomiev.com/car-config?active=500010402#1), [mi.com](https://www.mi.com/au/discover/article/?id=4047), [Sohu](https://m.sohu.com/a/865159265_115239/) |
| Width (body / with mirrors) | 1970 mm / ~2230 mm | 1970 mm / 2241 mm | same |
| Height | 1465 mm | 1466.7 mm (roof) | same |
| Wheelbase | 3000 mm | 3000 mm (axles at X +1550 / -1450 mm, unmodified) | same |
| Wheel / tire rolling radius | 21" wheel, ~360 mm tire radius | 360 mm (unmodified) | [d1ev](https://m.d1ev.com/newsflash/264457) |
| Carbon-ceramic brakes | 430 × 40 mm front, 410 × 32 mm rear | 416 mm outer friction ring (r 104–208 mm), drilled | [d1ev](https://d1ev.com/newsflash/263740) |
| Turning radius | 5.85 m | unchanged physics | [Xiaomi car config](https://www.xiaomiev.com/car-config?active=500010402#1) |

## Official design features used for this pass

From the [official SU7 Ultra page](https://www.xiaomiev.com/ultra) and the
official feature sheets (`refs/7.jpg`, `refs/7-1-1.jpeg`, `refs/10.jpg`):

- **Fixed carbon rear wing** on the yellow Classic-livery press car (the
  standard car has an active retractable spoiler; the track/Classic car shows
  the fixed carbon blade with two triangular open-frame struts per side and
  body-coloured outer endplates with a carbon top cap).
- **Classic livery**: twin anthracite stripes on the hood, a satin anthracite
  side band with a raked leading edge that tapers to a point on the rear door
  ahead of the rear arch, and a cut-out style italic "Ultra" script near the
  front of the band.
- **Carbon-fibre dual-duct hood**: raised body-colour nostrils with dark mesh
  openings flanking the stripe; 24K-gold carbon MI badge on the nose.
- **Carbon-fibre roof** (1.7 m², 1462 × 1254 mm) and **carbon-fibre mirror caps**
  with black stalks.
- **21" U-spoke forged wheels**, yellow rim-lip pinstripe, yellow Akebono-style
  calipers, dark drilled carbon-ceramic rotors.
- **Carbon aero kit**: front splitter, side skirts with rear fins and a slim
  brushed-alloy insert strip, rear diffuser with strakes.
- **Lighting**: teardrop headlights with a horizontal LED blade and three lens
  pods; full-width ruby taillight loop with a central red bar.

## Local reference images

| File (`Saved/SU7Ultra/refs/...`) | View / purpose |
|---|---|
| `crops/side_yellow.png` | Left side profile of yellow Classic press car: roof arc, DLO, haunches, livery band taper, wing endplate, skirts, wheels. Primary side-profile check. |
| `crops/front_silver.png` | Front 3/4 of silver press car: bumper intakes, splitter, headlight signature, hood creases, mirrors. |
| `crops/front34_silver.png` | Wider front 3/4: stance, side skirt trim, wheel arches. |
| `crops/rear34_yellow.png` | Rear 3/4 of yellow Classic car: fixed wing, diffuser, taillight, badges, rear haunch. |
| `crops/wing_zoom.png` | Rear close-up: fixed wing blade, struts, endplates, taillight loop, "xiaomi" lettering. |
| `crops/hood_hoodvet.png` | Official dual-duct hood and Classic stripes with gold MI badge. |
| `crops/lights_detail.png` | Front fender/headlight and side fender vent detail. |
| `crops/wheel_silver_zoom.png` | Wheel, rotor, yellow caliper and rim-lip detail. |
| `crops/wheel_yellow_side.png` | Side skirt alloy trim and livery script reference. |
| `refs/7.jpg`, `refs/7-1-1.jpeg` | Official feature sheet: 1.7 m² carbon roof, carbon mirror caps, dual-duct hood, Classic livery. |
| `refs/10.jpg` | Official feature sheet: 24K-gold carbon badge, 21" U-spoke forged wheels, active spoiler (standard car). |
| `refs/8-1.jpg`, `refs/8-2.jpg`, `refs/9-1.jpg`, `refs/9-2.jpg` | Official silver, green, white and black paint studio photos. |
| `refs/1.jpg`, `refs/4.jpg`, `refs/5.jpg`, `refs/11.jpg` | Official yellow/silver road and lineup shots. |
| `refs/side_yellow_mirror.png` | Horizontally mirrored left-side crop used as the right-side reference check. |

## Web sources

- [Xiaomi SU7 Ultra official page](https://www.xiaomiev.com/ultra) — aero kit,
  carbon options, design features.
- [Xiaomi SU7 configurator / specifications](https://www.xiaomiev.com/car-config?active=500010402#1)
  — 5115 × 1970 × 1465 mm, 3000 mm wheelbase.
- [Xiaomi Australia: SU7 Ultra unveiled](https://www.mi.com/au/discover/article/?id=4047)
  — 5115 × 1970 × 1465 mm, 3000 mm wheelbase.
- [Sohu: SU7 Ultra launch](https://m.sohu.com/a/865159265_115239/) — same dimensions.
- [d1ev: SU7 Ultra launch / carbon-ceramic brakes](https://d1ev.com/newsflash/263740)
  — 430 × 40 mm front / 410 × 32 mm rear carbon-ceramic discs, 21" U-spoke forged wheels.
- [d1ev: wheel and brake Q&A](https://m.d1ev.com/newsflash/264457) — 21" U-spoke
  forged wheel, 6-series aluminium.
- [Carwow SU7 Ultra review](https://www.carwow.co.uk/news/9741/xiaomi-su7-ultra-review-mat-watson)
  — production Ultra photos and fixed-wing/Classic livery context.
- [Source model: Xiaomi SU7 by Mona x Supercars (Sketchfab, CC BY 4.0)](https://sketchfab.com/3d-models/xiaomi-su7-ca2cda599f5341068c992c9f44551bf9)
  — base SU7 Max mesh retained under its CC BY 4.0 credit (see `Tools/Vehicle/SU7.md`).
