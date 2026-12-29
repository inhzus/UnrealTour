"""Generate the unified Track 1.0 2K Architectural PBR Trim Sheet
(T_PBR_ArchTrimSheet_{Base,Normal,ORM}.png) matching TRIM_BANDS in ArchMeshBuilder.py.

8 standardized horizontal PBR strips (2048x2048):
  1. concrete_formwork   (0.000..0.160): poured concrete panels + vertical expansion joints + tie holes
  2. corrugated_cladding (0.160..0.320): sinusoidal ribbed architectural metal cladding
  3. ventilation_louvre  (0.320..0.440): angled industrial HVAC louvre slats
  4. galvanized_splice   (0.440..0.560): bolted galvanized steel gusset/splice plate
  5. roller_shutter      (0.560..0.700): horizontal ribbed pit-garage roller shutter slats
  6. stair_nosing_hazard (0.700..0.800): yellow-black anti-slip grandstand stair nosing strip
  7. brushed_fascia      (0.800..0.900): brushed anodized aluminum architectural fascia
  8. weathering_gasket   (0.900..1.000): dark rubber weather-strip / grime drip band

Run via:
    python Tools/Track/Kit/TrimSheetGenerator.py
"""

from __future__ import annotations

from pathlib import Path
import numpy as np
from PIL import Image

from ArchMeshBuilder import TRIM_BANDS

ROOT = Path(__file__).resolve().parents[3]
OUT_DIR = ROOT / "Saved" / "TrackArchKit"
RES = 2048


def _height_to_normal(height: np.ndarray, strength: float = 3.2) -> np.ndarray:
    gx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5 * strength
    gy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * 0.5 * strength
    nx = -gx
    ny = -gy
    nz = np.ones_like(height)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    rgb = np.stack(((nx * inv) * 0.5 + 0.5, (ny * inv) * 0.5 + 0.5, (nz * inv) * 0.5 + 0.5), axis=-1)
    return np.clip(rgb * 255.0, 0, 255).astype(np.uint8)


def generate_trim_sheet(out_dir: Path = OUT_DIR, res: int = RES) -> dict[str, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(469)

    base = np.full((res, res, 3), 0.45, dtype=np.float32)
    height = np.full((res, res), 0.50, dtype=np.float32)
    ao = np.full((res, res), 0.92, dtype=np.float32)
    rough = np.full((res, res), 0.72, dtype=np.float32)

    u = np.linspace(0.0, 1.0, res, endpoint=False, dtype=np.float32)[None, :]
    noise = rng.normal(0.0, 0.03, size=(res, res)).astype(np.float32)

    def band_slice(name: str) -> tuple[int, int, np.ndarray]:
        v0, v1 = TRIM_BANDS[name]
        y0, y1 = int(round(v0 * res)), int(round(v1 * res))
        lv = np.linspace(0.0, 1.0, max(1, y1 - y0), dtype=np.float32)[:, None]
        return y0, y1, lv

    # 1. Concrete Formwork
    y0, y1, lv = band_slice("concrete_formwork")
    seam_u = (np.abs((u * 4.0) % 1.0 - 0.5) > 0.492).astype(np.float32)
    tie_u = ((u * 8.0 + 0.5) % 1.0) - 0.5
    tie_v = lv - 0.5
    tie_hole = (np.hypot(tie_u * 8.0, tie_v * 3.0) < 0.08).astype(np.float32)
    h1 = 0.56 - 0.28 * seam_u - 0.35 * tie_hole + noise[y0:y1] * 0.9
    base[y0:y1] = np.array([0.46, 0.45, 0.43], dtype=np.float32) * (1.0 - 0.35 * seam_u[:, :, None] - 0.45 * tie_hole[:, :, None])
    height[y0:y1] = h1
    ao[y0:y1] = 0.94 - 0.42 * seam_u - 0.50 * tie_hole
    rough[y0:y1] = 0.84 + 0.06 * seam_u

    # 2. Corrugated Cladding
    y0, y1, lv = band_slice("corrugated_cladding")
    rib = 0.5 + 0.5 * np.sin(u * 2.0 * np.pi * 24.0)
    height[y0:y1] = 0.25 + 0.55 * rib + noise[y0:y1] * 0.25
    base[y0:y1] = np.array([0.38, 0.40, 0.42], dtype=np.float32) * (0.86 + 0.24 * rib[:, :, None])
    ao[y0:y1] = 0.72 + 0.26 * rib
    rough[y0:y1] = 0.48 - 0.06 * rib

    # 3. Ventilation Louvres
    y0, y1, lv = band_slice("ventilation_louvre")
    slat = (lv * 14.0) % 1.0
    height[y0:y1] = 0.15 + 0.75 * slat
    base[y0:y1] = np.array([0.24, 0.26, 0.28], dtype=np.float32) * (0.55 + 0.65 * slat[:, :, None])
    ao[y0:y1] = 0.45 + 0.52 * slat
    rough[y0:y1] = 0.54

    # 4. Galvanized Bolted Splice Plate
    y0, y1, lv = band_slice("galvanized_splice")
    bu = ((u * 16.0) % 1.0) - 0.5
    bv = ((lv * 2.0) % 1.0) - 0.5
    bolt = (np.hypot(bu, bv) < 0.16).astype(np.float32)
    height[y0:y1] = 0.48 + 0.36 * bolt + noise[y0:y1] * 0.35
    base[y0:y1] = np.array([0.44, 0.46, 0.48], dtype=np.float32) * (0.94 + 0.16 * bolt[:, :, None])
    ao[y0:y1] = 0.92 - 0.18 * bolt
    rough[y0:y1] = 0.40

    # 5. Roller Shutter Slats
    y0, y1, lv = band_slice("roller_shutter")
    sh = 0.5 + 0.5 * np.sin(lv * 2.0 * np.pi * 16.0)
    height[y0:y1] = 0.30 + 0.45 * sh
    base[y0:y1] = np.array([0.32, 0.34, 0.36], dtype=np.float32) * (0.85 + 0.22 * sh[:, :, None])
    ao[y0:y1] = 0.76 + 0.22 * sh
    rough[y0:y1] = 0.52

    # 6. Yellow-Black Stair Nosing Hazard Strip
    y0, y1, lv = band_slice("stair_nosing_hazard")
    diag = (((u * 12.0 + lv * 0.85) % 1.0) < 0.5).astype(np.float32)
    c_yel = np.array([0.62, 0.46, 0.03], dtype=np.float32)
    c_blk = np.array([0.04, 0.04, 0.045], dtype=np.float32)
    base[y0:y1] = diag[:, :, None] * c_yel + (1.0 - diag[:, :, None]) * c_blk
    height[y0:y1] = 0.52 + 0.12 * np.sin(lv * 2.0 * np.pi * 6.0)
    ao[y0:y1] = 0.90
    rough[y0:y1] = 0.64

    # 7. Brushed Aluminum Fascia
    y0, y1, lv = band_slice("brushed_fascia")
    streak = rng.normal(0.0, 0.018, size=(y1 - y0, 1)).astype(np.float32)
    base[y0:y1] = np.clip(0.50 + streak[:, :, None], 0.42, 0.58)
    height[y0:y1] = 0.50 + streak
    ao[y0:y1] = 0.95
    rough[y0:y1] = 0.34

    # 8. Weathering Gasket / Grime Band
    y0, y1, lv = band_slice("weathering_gasket")
    base[y0:y1] = np.array([0.07, 0.07, 0.075], dtype=np.float32) * (0.88 + 0.24 * lv[:, :, None])
    height[y0:y1] = 0.42 + noise[y0:y1] * 0.5
    ao[y0:y1] = 0.72 + 0.18 * lv
    rough[y0:y1] = 0.86

    # Save Base (sRGB), Normal (tangent-space), ORM (R=AO, G=Roughness, B=Height)
    base_srgb = np.clip(np.power(np.clip(base, 0.0, 1.0), 1.0 / 2.2) * 255.0, 0, 255).astype(np.uint8)
    norm_rgb = _height_to_normal(height, strength=3.4)
    orm_rgb = np.clip(np.stack((ao, rough, height), axis=-1) * 255.0, 0, 255).astype(np.uint8)

    paths = {
        "Base": out_dir / "T_PBR_ArchTrimSheet_Base.png",
        "Normal": out_dir / "T_PBR_ArchTrimSheet_Normal.png",
        "ORM": out_dir / "T_PBR_ArchTrimSheet_ORM.png",
    }
    Image.fromarray(base_srgb, "RGB").save(paths["Base"])
    Image.fromarray(norm_rgb, "RGB").save(paths["Normal"])
    Image.fromarray(orm_rgb, "RGB").save(paths["ORM"])
    return paths


if __name__ == "__main__":
    out = generate_trim_sheet()
    for k, p in out.items():
        print(f"Generated {k}: {p} ({p.stat().st_size // 1024} KB)")
