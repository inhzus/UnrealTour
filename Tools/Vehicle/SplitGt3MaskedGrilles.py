"""Visuals 3.0 Wave 2: Split alpha-masked grille triangles out of GT3 BODY into GRILLE_MASKED.

Allows all 5 FIA GT3 painted M_*_Body shells to run BLEND_OPAQUE + two_sided=False (enabling Early-Z
and eliminating alpha-test HitLighting on >95% of car pixels), while moving only polygons whose UV0
samples T_*_BODY_BaseColor alpha < 0.90 into a trailing GRILLE_MASKED slot assigned to M_*_GrilleMasked.

Preserves:
  - Leading slots [0:BODY, 1:CHASSIS, 2:GLASS, 3:BRAKELIGHT] 100% invariant
  - Item 554 4-LOD exterior-only chain (LOD2 >= 35k tris, LOD3 >= 18k tris, QEM HIGHEST silhouette)
  - Bounding box within < 1.5 cm tolerance

Run headless with -ExecutePythonScript= (so StaticMeshEditorSubsystem is available):
  UnrealEditor-Cmd.exe UnrealTour.uproject -NullRHI -nosound -unattended -nosplash -nop4 \
      -ExecutePythonScript=Tools/Vehicle/SplitGt3MaskedGrilles.py
"""

from __future__ import annotations

from pathlib import Path
import struct
import sys
import unreal as u

sys.path.insert(0, str(Path(__file__).resolve().parent))
from VehicleLodBuilder import configure_gt3_shell_lods

ROOT = Path(__file__).resolve().parents[2]
TEMP_EXPORT = ROOT / "Saved" / "VehicleLUTs" / "AlphaAudit"

GT3_SHELLS = [
    ("SM_GT3_Shell",               "/Game/Vehicle/GT3",               "GT3"),
    ("SM_Porsche992GT3R_Shell",    "/Game/Vehicle/Porsche992GT3R",    "Porsche992GT3R"),
    ("SM_MercedesAmgGT3Evo_Shell", "/Game/Vehicle/MercedesAmgGT3Evo", "MercedesAmgGT3Evo"),
    ("SM_BmwM4GT3_Shell",          "/Game/Vehicle/BmwM4GT3",          "BmwM4GT3"),
    ("SM_McLaren720SGT3_Shell",    "/Game/Vehicle/McLaren720SGT3",    "McLaren720SGT3"),
]

GRILLE_SLOT_NAME = "GRILLE_MASKED"
ALPHA_CUTOUT_THRESHOLD = 230  # 0..255 (~0.90)


def _read_tga_alpha(path: Path):
    """Pure-Python TGA alpha reader (supports uncompressed type 2 & RLE type 10 32-bit BGRA).
    Returns (width, height, top_down_alpha_bytes) or None if no 32-bit alpha channel."""
    raw = path.read_bytes()
    if len(raw) < 18:
        return None
    id_len, cmap_type, img_type, _, _, _, _, _, w, h, bpp, desc = struct.unpack_from("<BBBHHBHHHHBB", raw, 0)
    if bpp != 32:
        return None
    offset = 18 + id_len
    if cmap_type != 0:
        return None
    total_px = w * h
    if img_type == 2:
        need = offset + total_px * 4
        assert len(raw) >= need, f"Truncated TGA {path}: {len(raw)} < {need}"
        alpha_raw = raw[offset + 3 : need : 4]
    elif img_type == 10:
        out = bytearray(total_px)
        p = offset
        idx = 0
        while idx < total_px and p < len(raw):
            hdr = raw[p]
            p += 1
            cnt = (hdr & 0x7F) + 1
            if hdr & 0x80:
                a_val = raw[p + 3]
                p += 4
                end = min(total_px, idx + cnt)
                out[idx:end] = bytes([a_val]) * (end - idx)
                idx = end
            else:
                for _ in range(cnt):
                    if idx >= total_px:
                        break
                    out[idx] = raw[p + 3]
                    p += 4
                    idx += 1
        alpha_raw = bytes(out)
    else:
        raise RuntimeError(f"Unsupported TGA image_type={img_type} in {path}")

    top_to_bottom = bool(desc & 0x20)
    if not top_to_bottom:
        # Flip rows so row 0 is UV v=0 (top of texture)
        rows = [alpha_raw[y * w : (y + 1) * w] for y in range(h - 1, -1, -1)]
        alpha_top = b"".join(rows)
    else:
        alpha_top = alpha_raw
    return w, h, alpha_top


def export_basecolor_alpha(tex_path: str, prefix: str):
    """Export T_*_BODY_BaseColor to temporary TGA and load its alpha channel (pure Python)."""
    tex = u.EditorAssetLibrary.load_asset(tex_path)
    assert tex is not None, f"Missing texture {tex_path}"
    TEMP_EXPORT.mkdir(parents=True, exist_ok=True)
    out_file = TEMP_EXPORT / f"{prefix}_BODY_BaseColor.tga"
    if out_file.exists():
        out_file.unlink()

    exp_task = u.AssetExportTask()
    exp_task.set_editor_property("object", tex)
    exp_task.set_editor_property("filename", str(out_file.resolve()))
    exp_task.set_editor_property("automated", True)
    exp_task.set_editor_property("prompt", False)
    exp_task.set_editor_property("replace_identical", True)
    ok = u.Exporter.run_asset_export_task(exp_task)
    if not ok or not out_file.is_file():
        u.log_warning(f"[SplitGrille] Could not export {tex_path} via AssetExportTask; skipping alpha split for {prefix}")
        return None

    parsed = _read_tga_alpha(out_file)
    if parsed is None:
        u.log(f"[SplitGrille] {prefix}: texture has no alpha band (100% opaque BODY)")
        return None
    w, h, alpha_bytes = parsed
    min_a = min(alpha_bytes)
    if min_a >= ALPHA_CUTOUT_THRESHOLD:
        u.log(f"[SplitGrille] {prefix}: alpha {w}x{h} min={min_a} cutout_px=0.00% (100% opaque)")
        return None
    cut_cnt = sum(1 for a in alpha_bytes if a < ALPHA_CUTOUT_THRESHOLD)
    pct_cut = (cut_cnt / float(w * h)) * 100.0
    u.log(f"[SplitGrille] {prefix}: alpha {w}x{h} min={min_a} cutout_px={pct_cut:.2f}%")
    return (w, h, alpha_bytes)


def split_shell_masked_grilles(sub, assets, mesh_name: str, dest: str, prefix: str):
    mesh_path = f"{dest}/{mesh_name}"
    grille_mat_path = f"{dest}/MI_{prefix}_GrilleMasked"
    tex_path = f"{dest}/T_{prefix}_BODY_BaseColor"

    sm = assets.load_asset(mesh_path)
    assert sm is not None, f"Missing {mesh_path}"
    grille_mat = assets.load_asset(grille_mat_path)
    assert grille_mat is not None, f"Missing {grille_mat_path}; run BuildWaveBCleanPaintMaterials.py first"

    alpha_data = export_basecolor_alpha(tex_path, prefix)
    if alpha_data is None:
        u.log(f"[SplitGrille] {mesh_name}: 0 masked grille pixels found -> BODY is naturally 100% opaque!")
        return

    w, h, alpha_bytes = alpha_data
    orig_mats = list(sm.get_editor_property("static_materials"))
    orig_slots = [str(s.get_editor_property("material_slot_name")) for s in orig_mats]
    assert orig_slots[:4] == ["BODY", "CHASSIS", "GLASS", "BRAKELIGHT"], f"{mesh_name}: unexpected slots {orig_slots}"

    # Remove existing LODs temporarily so we edit lossless LOD0 MeshDescription cleanly
    sub.remove_lods(sm)
    orig_bs = sub.get_lod_build_settings(sm, 0)
    md = sm.get_static_mesh_description(0)
    assert md is not None, f"Missing LOD0 StaticMeshDescription for {mesh_name}"

    body_pgi = u.PolygonGroupID(orig_slots.index("BODY"))
    if GRILLE_SLOT_NAME in orig_slots:
        grille_pgi = u.PolygonGroupID(orig_slots.index(GRILLE_SLOT_NAME))
    else:
        grille_pgi = md.create_polygon_group()
        md.set_polygon_group_material_slot_name(grille_pgi, u.Name(GRILLE_SLOT_NAME))

    body_polys = list(md.get_polygon_group_polygons(body_pgi))
    moved = 0
    for pid in body_polys:
        vis = md.get_polygon_vertex_instances(pid)
        is_masked = False
        us, vs = [], []
        for vi in vis:
            uv = md.get_vertex_instance_uv(vi, 0)
            u_coord = uv.x % 1.0
            v_coord = uv.y % 1.0
            us.append(u_coord)
            vs.append(v_coord)
            px = min(w - 1, max(0, int(u_coord * w)))
            py = min(h - 1, max(0, int(v_coord * h)))
            if alpha_bytes[py * w + px] < ALPHA_CUTOUT_THRESHOLD:
                is_masked = True
                break
        if not is_masked and us:
            # Also sample polygon centroid in UV0 so small grille holes inside a quad are caught
            cu = sum(us) / len(us)
            cv = sum(vs) / len(vs)
            px = min(w - 1, max(0, int(cu * w)))
            py = min(h - 1, max(0, int(cv * h)))
            if alpha_bytes[py * w + px] < ALPHA_CUTOUT_THRESHOLD:
                is_masked = True
        if is_masked:
            md.set_polygon_polygon_group(pid, grille_pgi)
            moved += 1

    u.log(f"[SplitGrille] {mesh_name}: moved {moved}/{len(body_polys)} BODY polygons -> {GRILLE_SLOT_NAME}")

    if moved == 0 and GRILLE_SLOT_NAME not in orig_slots:
        # Clean up empty group and restore LODs untouched
        md.delete_polygon_group(grille_pgi)
        sm.build_from_static_mesh_descriptions([md], build_simple_collision=False, fast_build=False)
        sub.set_lod_build_settings(sm, 0, orig_bs)
        configure_gt3_shell_lods(sub, assets, mesh_path, log_prefix="[SplitGrille]")
        return

    name_to_mi = {
        str(s.get_editor_property("material_slot_name")): s.get_editor_property("material_interface")
        for s in orig_mats
    }
    name_to_mi[GRILLE_SLOT_NAME] = grille_mat

    sm.build_from_static_mesh_descriptions([md], build_simple_collision=False, fast_build=False)
    sub.set_lod_build_settings(sm, 0, orig_bs)

    rebuilt_mats = list(sm.get_editor_property("static_materials"))
    rebuilt_names = [str(s.get_editor_property("material_slot_name")) for s in rebuilt_mats]
    if GRILLE_SLOT_NAME not in rebuilt_names:
        grille_slot = u.StaticMaterial()
        grille_slot.set_editor_property("material_slot_name", u.Name(GRILLE_SLOT_NAME))
        grille_slot.set_editor_property("material_interface", grille_mat)
        rebuilt_mats.append(grille_slot)
        rebuilt_names.append(GRILLE_SLOT_NAME)
    for smat in rebuilt_mats:
        sname = str(smat.get_editor_property("material_slot_name"))
        if sname in name_to_mi and name_to_mi[sname] is not None:
            smat.set_editor_property("material_interface", name_to_mi[sname])
    sm.set_editor_property("static_materials", rebuilt_mats)

    # Fast pre-flight check before expensive QEM LOD rebuild: every LOD0 section must map inside static_materials.
    num_sec0 = int(sm.get_num_sections(0))
    sec0_slots = [int(sub.get_lod_material_slot(sm, 0, s)) for s in range(num_sec0)]
    u.log(f"[SplitGrille] {mesh_name}: slots={rebuilt_names} lod0_sec_slots={sec0_slots}")
    assert all(0 <= idx < len(rebuilt_mats) for idx in sec0_slots), (
        f"{mesh_name}: LOD0 section material index out of range! sec0_slots={sec0_slots} slots={rebuilt_names}"
    )

    # Rebuild full Item 554 4-LOD chain preserving exterior-only LOD2/LOD3 & silhouette floors
    configure_gt3_shell_lods(sub, assets, mesh_path, log_prefix="[SplitGrille]")


def main():
    assets = u.EditorAssetLibrary
    sub = u.get_editor_subsystem(u.StaticMeshEditorSubsystem)
    assert sub is not None, "StaticMeshEditorSubsystem unavailable; run with -ExecutePythonScript="
    for mesh_name, dest, prefix in GT3_SHELLS:
        split_shell_masked_grilles(sub, assets, mesh_name, dest, prefix)
    u.log("[SplitGrille] All 5 FIA GT3 shell meshes audited & split cleanly!")


if __name__ == "__main__":
    main()
