#!/usr/bin/env python3
"""End-to-end test for Tools/Sketchfab: search -> inspect -> download -> Blender import.

Downloads a small real Sketchfab model with a permissive license into the
git-ignored Saved/SketchfabTest/e2e directory, validates the glTF package,
imports it headlessly into Blender 5.3, checks the import stats and exports a
GLB. The API token is only read to verify it is never leaked into outputs,
attribution files or the evidence file.

Run with Blender's bundled Python (or any Python 3.10+):
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\5.3\\python\\bin\\python.exe' Tools/Sketchfab/e2e_test.py
Optional:
    --uid <32-hex>       model to test (default: Kart Nobara Racing, CC0)
    --query <text>       search query for the search step (default: Nobara)
    --out <dir>          output directory (default: <repo>/Saved/SketchfabTest/e2e)
    --cleanup            remove downloaded/extracted model files after the test (keeps evidence JSON)
"""
from __future__ import annotations

import argparse
import datetime
import json
import shutil
import subprocess
import sys
from pathlib import Path

TOOL_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOL_DIR))
import sketchfab as sf  # noqa: E402

REPO_ROOT = TOOL_DIR.parents[1]
CLI = TOOL_DIR / "sketchfab.py"
DEFAULT_UID = "b812aaf53fe1494684a9640779f6d811"  # Kart Nobara Racing by Stuffin3D.com (@noobozkurt), CC0
DEFAULT_QUERY = "Nobara"


def utc_now() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


class E2EFail(Exception):
    pass


def check(cond: bool, message: str) -> None:
    if not cond:
        raise E2EFail(message)


def run_cli(args: list[str], timeout: float, evidence: list[dict]) -> subprocess.CompletedProcess:
    cmd = [sys.executable, str(CLI), *args]
    display = "sketchfab " + " ".join(f'"{a}"' if (" " in a or a == "") else a for a in args)
    print(f"$ {display}")
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=timeout)
    except subprocess.TimeoutExpired:
        raise E2EFail(f"command timed out after {timeout}s: {display}")
    evidence.append({
        "command": display,
        "exit_code": proc.returncode,
        "stdout": proc.stdout.strip(),
        "stderr": proc.stderr.strip(),
    })
    if proc.returncode != 0:
        raise E2EFail(
            f"command failed with exit code {proc.returncode}: {display}\n"
            f"--- stdout ---\n{proc.stdout.strip()}\n--- stderr ---\n{proc.stderr.strip()}"
        )
    return proc


def parse_json_stdout(proc: subprocess.CompletedProcess, step: str) -> dict:
    text = (proc.stdout or "").strip()
    try:
        data = json.loads(text)
    except Exception as exc:
        raise E2EFail(f"{step}: --json output is not valid JSON: {exc}\n--- stdout ---\n{text[:2000]}")
    check(isinstance(data, dict) and data.get("ok") is True, f"{step}: JSON output missing ok=true")
    return data


def main() -> int:
    parser = argparse.ArgumentParser(description="UnrealTour Sketchfab end-to-end test")
    parser.add_argument("--uid", default=DEFAULT_UID)
    parser.add_argument("--query", default=DEFAULT_QUERY)
    parser.add_argument("--out", default=str(REPO_ROOT / "Saved" / "SketchfabTest" / "e2e"))
    parser.add_argument("--cleanup", action="store_true",
                        help="Remove the downloaded package and Blender outputs after the test (keeps e2e-evidence.json)")
    parser.add_argument("--timeout", type=float, default=600.0)
    args = parser.parse_args()

    uid = sf.validate_uid(args.uid)
    out_dir = Path(args.out).expanduser().resolve()
    evidence: list[dict] = []
    started = utc_now()
    evidence_path = out_dir / "e2e-evidence.json"

    try:
        # Refuse to write third-party assets into a tracked (non-ignored) directory.
        try:
            rel_out = out_dir.relative_to(REPO_ROOT.resolve())
            probe = subprocess.run(["git", "-C", str(REPO_ROOT), "check-ignore", "-q", rel_out.as_posix()],
                                   capture_output=True, text=True, timeout=30)
            check(probe.returncode == 0,
                  f"output directory {out_dir} is inside the repository but is NOT git-ignored; refusing to write there")
            print(f"Output directory is git-ignored: {rel_out.as_posix()}")
        except ValueError:
            print(f"Output directory is outside the repository: {out_dir}")

        token, _source = sf.load_token(None)
        if out_dir.exists():
            shutil.rmtree(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        pkg_dir = out_dir / "package"
        blender_dir = out_dir / "blender"
        blend_path = blender_dir / f"{uid}.blend"
        glb_path = blender_dir / f"{uid}.glb"
        report_path = blender_dir / f"{uid}.import-report.json"

        # 1. Search (two licenses merged, JSON for scripts)
        proc = run_cli(["search", "--query", args.query, "--license", "cc0", "--license", "by",
                        "--count", "5", "--json"], 90, evidence)
        search = parse_json_stdout(proc, "search")
        results = search.get("results") or []
        check(len(results) > 0, "search returned no results")
        required = {"uid", "title", "author", "license", "license_label", "faces", "vertices",
                    "animations", "downloadable", "viewer_url"}
        for row in results:
            missing = required - set(row.keys())
            check(not missing, f"search row missing fields {sorted(missing)}: {row.get('uid')}")
            check(row["license"] in ("cc0", "by"), f"search row has unexpected license {row['license']!r}")
            check(row["downloadable"] is True, f"search row is not downloadable: {row['uid']}")
        search_hit = any(r["uid"] == uid for r in results)
        if uid == DEFAULT_UID:
            check(search_hit, f"expected test model {uid} in search results for query {args.query!r}")
        print(f"  search: {len(results)} result(s), target in results: {search_hit}")

        # 2. Inspect
        proc = run_cli(["inspect", uid, "--json"], 90, evidence)
        inspect = parse_json_stdout(proc, "inspect")
        model = inspect["model"]
        check(model["uid"] == uid, "inspect returned a different UID")
        check(bool(model.get("title")) and bool(model.get("author")), "inspect missing title/author")
        check(bool(model.get("license")), "inspect missing license slug")
        check(inspect["policy"]["level"] == "PREFERRED",
              f"model license policy is {inspect['policy']['level']}, expected PREFERRED for the e2e test")
        check(bool(model.get("viewer_url")) and "sketchfab.com" in model["viewer_url"], "inspect missing viewer URL")
        check(bool(model.get("thumbnail")), "inspect missing thumbnail URL")
        print(f"  inspect: {model['title']} by {model.get('author_display_name')} (@{model.get('author')}), "
              f"license={model.get('license_label')} [{model.get('license')}]")

        # 3. Download glTF archive + attribution
        proc = run_cli(["download", uid, "--out", str(pkg_dir), "--force", "--json"], args.timeout, evidence)
        download = parse_json_stdout(proc, "download")
        validation = download["validation"]
        check(validation["ok"] is True, f"download validation failed: {validation.get('errors')}")
        check(validation["format"] == "gltf", f"expected gltf format, got {validation['format']}")
        model_path = Path(download["model_path"])
        check(model_path.is_file(), f"model file missing: {model_path}")
        attr_txt = Path(download["attribution_txt"])
        attr_json_path = Path(download["attribution_json"])
        check(attr_txt.is_file() and attr_json_path.is_file(), "ATTRIBUTION.txt/json were not written")
        attr = json.loads(attr_json_path.read_text(encoding="utf-8"))
        check(attr["uid"] == uid and attr["title"] == model["title"], "attribution title/uid mismatch")
        check(attr["author"]["username"] == model["author"], "attribution author mismatch")
        check(attr["license"]["slug"] == model["license"], "attribution license mismatch")
        check(attr["model_file"] == validation["model_file"], "attribution model_file mismatch")
        check(bool(attr.get("downloaded_at")) and "Sketchfab" in attr.get("source", ""), "attribution missing date/source")
        check(attr["attribution_text"] in attr_txt.read_text(encoding="utf-8"), "ATTRIBUTION.txt missing attribution text")
        for f in validation["files"]:
            fp = pkg_dir / f["path"]
            check(fp.is_file() and fp.stat().st_size == f["bytes"], f"package file missing or size mismatch: {f['path']}")
        check(validation["total_bytes"] == sum(f["bytes"] for f in validation["files"]), "package byte total mismatch")
        print(f"  download: {len(validation['files'])} files, {validation['total_bytes']:,} bytes, "
              f"gltf stats: {validation['stats']['triangles']:,} triangles, {validation['stats']['vertices']:,} vertices, "
              f"{validation['stats']['materials']} materials, {validation['stats']['images']} images")

        # 4. Headless Blender import into a fresh .blend + GLB export
        proc = run_cli(["import", str(pkg_dir), "--blend", str(blend_path), "--glb", str(glb_path),
                        "--report", str(report_path), "--force", "--json"], args.timeout, evidence)
        report = parse_json_stdout(proc, "import")
        stats = report["stats"]
        bounds = report["bounds"]
        check(report.get("blender", {}).get("version", "").startswith("5.3"),
              f"unexpected Blender version: {report.get('blender')}")
        check(blend_path.is_file() and blend_path.stat().st_size > 0, "blend file was not saved")
        check(glb_path.is_file() and glb_path.stat().st_size > 0, "GLB export was not written")
        check(stats["mesh_objects"] >= 1, "import produced no mesh objects")
        check(stats["triangles"] == validation["stats"]["triangles"],
              f"triangle count mismatch: Blender {stats['triangles']} vs glTF {validation['stats']['triangles']}")
        check(stats["vertices"] > 0 and stats["triangles"] > 0, "import produced empty geometry")
        check(stats["materials"] >= 1, "import produced no materials")
        if validation["stats"]["images"] > 0:
            check(stats["images"] >= 1, "glTF references images but Blender imported none")
            check(stats["images_missing"] == 0, f"{stats['images_missing']} imported image(s) are missing on disk")
        dims = bounds["dimensions"]
        check(all(isinstance(d, (int, float)) and d > 0 for d in dims), f"invalid bounding box: {bounds}")
        glb_check = sf.validate_gltf_package(glb_path.parent, model_path=glb_path)
        check(glb_check["ok"], f"exported GLB failed validation: {glb_check['errors']}")
        check(glb_check["stats"]["triangles"] == validation["stats"]["triangles"], "exported GLB triangle count changed")
        print(f"  import: {stats['objects_total']} objects, {stats['mesh_objects']} mesh, {stats['triangles']:,} triangles, "
              f"{stats['vertices']:,} vertices, {stats['materials']} material(s), {stats['images']} image(s), "
              f"{stats['images_missing']} missing; bounds {dims[0]:.3f} x {dims[1]:.3f} x {dims[2]:.3f} m")

        # 5. Token must never appear in outputs, attribution files or evidence.
        all_outputs = "\n".join(e["stdout"] + "\n" + e["stderr"] for e in evidence)
        check(token not in all_outputs, "API token leaked into command output")
        for path in (attr_txt, attr_json_path, report_path):
            check(token not in path.read_text(encoding="utf-8"), f"API token leaked into {path}")
        print("  token leak check: API token absent from all outputs and generated files")

        result = {
            "ok": True,
            "test": "Tools/Sketchfab end-to-end",
            "started_at": started,
            "finished_at": utc_now(),
            "python": sys.version.split()[0],
            "model": {
                "uid": uid,
                "title": model["title"],
                "author": model.get("author_display_name"),
                "author_username": model.get("author"),
                "license": model.get("license_label"),
                "license_slug": model.get("license"),
                "license_url": model.get("license_url"),
                "viewer_url": model.get("viewer_url"),
                "faces_metadata": model.get("faces"),
            },
            "search": {"query": args.query, "count": len(results), "target_found": search_hit,
                       "top_results": [{"uid": r["uid"], "title": r["title"], "author": r["author"],
                                        "license": r["license"], "faces": r["faces"]} for r in results]},
            "download": {
                "target": download["target"],
                "model_file": validation["model_file"],
                "files": validation["files"],
                "total_bytes": validation["total_bytes"],
                "gltf_stats": validation["stats"],
                "attribution_text": download["attribution_text"],
                "credits_markdown": download["credits_markdown"],
            },
            "import": {
                "blend": str(blend_path),
                "blend_bytes": blend_path.stat().st_size,
                "glb": str(glb_path),
                "glb_bytes": glb_path.stat().st_size,
                "glb_validation": {"ok": glb_check["ok"], "triangles": glb_check["stats"]["triangles"]},
                "report": str(report_path),
                "blender": report.get("blender"),
                "stats": {k: v for k, v in stats.items() if k != "textures"},
                "bounds": bounds,
            },
            "token_leak_check": "passed",
            "commands": evidence,
            "output_directory": str(out_dir),
        }
        evidence_path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        check(token not in evidence_path.read_text(encoding="utf-8"), "API token leaked into evidence file")

        if args.cleanup:
            shutil.rmtree(pkg_dir, ignore_errors=True)
            shutil.rmtree(blender_dir, ignore_errors=True)
            print(f"Cleaned model/blend outputs; kept evidence: {evidence_path}")
        else:
            print(f"Evidence: {evidence_path}")

        print("E2E PASS")
        print(f"  Model: {model['title']} by {model.get('author_display_name')} (@{model.get('author')})")
        print(f"  UID: {uid} | License: {model.get('license_label')} [{model.get('license')}]")
        print(f"  Attribution: {download['attribution_text']}")
        print(f"  Blend: {blend_path} ({blend_path.stat().st_size:,} bytes)")
        print(f"  Bounds (m, Blender Z-up): X={dims[0]:.3f} Y={dims[1]:.3f} Z={dims[2]:.3f}")
        return 0
    except Exception as exc:
        print(f"E2E FAIL: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
