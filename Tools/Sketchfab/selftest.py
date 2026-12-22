#!/usr/bin/env python3
"""Offline self-tests for Tools/Sketchfab/sketchfab.py (no network, no token needed).

Run with Blender's bundled Python or any Python 3.10+:
    python Tools/Sketchfab/selftest.py
"""
from __future__ import annotations

import json
import shutil
import stat
import struct
import sys
import traceback
import uuid
import zipfile
from pathlib import Path

TOOL_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOL_DIR))

import sketchfab as sf  # noqa: E402

REPO_ROOT = TOOL_DIR.parents[1]
TEST_BASE = REPO_ROOT / "Saved" / "SketchfabTest"


def _vertex_buffer() -> bytes:
    return struct.pack("<9f", 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0) + struct.pack("<3H", 0, 1, 2)


def _gltf_doc(buffer_uri: str | None = "scene.bin", byte_length: int = 42) -> dict:
    buf = {"byteLength": byte_length}
    if buffer_uri is not None:
        buf["uri"] = buffer_uri
    return {
        "asset": {"version": "2.0", "generator": "selftest"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": "Tri"}],
        "meshes": [{"name": "Tri", "primitives": [{"attributes": {"POSITION": 0}, "indices": 1, "material": 0, "mode": 4}]}],
        "materials": [{"name": "TestMat", "pbrMetallicRoughness": {"baseColorTexture": {"index": 0}}}],
        "textures": [{"source": 0}],
        "images": [{"uri": "tex.png"}],
        "accessors": [
            {"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3", "min": [0, 0, 0], "max": [1, 1, 0]},
            {"bufferView": 1, "componentType": 5123, "count": 3, "type": "SCALAR"},
        ],
        "bufferViews": [
            {"buffer": 0, "byteOffset": 0, "byteLength": 36, "target": 34962},
            {"buffer": 0, "byteOffset": 36, "byteLength": 6, "target": 34963},
        ],
        "buffers": [buf],
    }


def _write_valid_package(root: Path) -> Path:
    root.mkdir(parents=True, exist_ok=True)
    (root / "scene.bin").write_bytes(_vertex_buffer())
    (root / "tex.png").write_bytes(b"\x89PNG\r\n\x1a\nselftest")
    (root / "scene.gltf").write_text(json.dumps(_gltf_doc(), indent=2), encoding="utf-8")
    return root


def _write_glb(path: Path, doc: dict, binary: bytes, magic: bytes = b"glTF", version: int = 2) -> None:
    json_bytes = json.dumps(doc).encode("utf-8")
    json_pad = (4 - len(json_bytes) % 4) % 4
    json_bytes += b" " * json_pad
    bin_pad = (4 - len(binary) % 4) % 4
    bin_bytes = binary + b"\x00" * bin_pad
    total = 12 + 8 + len(json_bytes) + 8 + len(bin_bytes)
    with open(path, "wb") as fh:
        fh.write(struct.pack("<4sII", magic, version, total))
        fh.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        fh.write(json_bytes)
        fh.write(struct.pack("<II", len(bin_bytes), 0x004E4942))
        fh.write(bin_bytes)


def _write_zip(path: Path, entries: list[tuple[str, bytes, int]]) -> None:
    with zipfile.ZipFile(path, "w") as zf:
        for name, data, mode in entries:
            info = zipfile.ZipInfo(name)
            info.external_attr = (mode & 0xFFFF) << 16
            info.compress_type = zipfile.ZIP_DEFLATED
            zf.writestr(info, data)


def test_license_mapping():
    assert sf.combine_license_filters(["cc0,by", "cc-by-sa", "by-nc"]) == ["cc0", "by", "by-sa", "by-nc"]
    assert sf.combine_license_filters(["CC-BY"]) == ["by"]
    assert sf.combine_license_filters(["any"]) == []
    assert sf.combine_license_filters(None) == []
    assert sf.normalize_licenses("cc0,cc-by") == ["cc0", "by"]
    for bad in ("nonsense", "cc0,bogus"):
        try:
            sf.combine_license_filters([bad])
        except sf.CliError as exc:
            assert exc.exit_code == sf.EXIT_CONFIG
        else:
            raise AssertionError(f"expected CliError for {bad!r}")
    assert sf.license_policy("cc0")["level"] == "PREFERRED"
    assert sf.license_policy("by")["level"] == "PREFERRED"
    assert sf.license_policy("by-sa")["level"] == "CAUTION"
    assert sf.license_policy("by-nc")["level"] == "NOT ALLOWED FOR COMMERCIAL USE"
    assert sf.license_policy("by-nd")["level"] == "NOT RECOMMENDED"
    assert sf.license_policy(None)["level"] == "UNKNOWN"


def test_search_shaped_normalization():
    raw = {
        "uid": "b812aaf53fe1494684a9640779f6d811",
        "name": "Kart Nobara Racing",
        "description": "desc",
        "faceCount": 29960,
        "vertexCount": 14825,
        "animationCount": 0,
        "isDownloadable": True,
        "viewerUrl": "https://sketchfab.com/3d-models/kart-b812aaf53fe1494684a9640779f6d811",
        "user": {"username": "noobozkurt", "displayName": "Stuffin3D.com", "profileUrl": "https://sketchfab.com/noobozkurt"},
        # Search results only carry the license uid and label (no slug/url/requirements).
        "license": {"uid": "7c23a1ba438d4306920229c12afcb5f9", "label": "CC0 Public Domain"},
        "thumbnails": {"images": [{"width": 64, "height": 64, "url": "https://example.invalid/small.jpg"},
                                  {"width": 720, "height": 720, "url": "https://example.invalid/big.jpg"}]},
        "tags": [{"name": "kart"}],
    }
    model = sf.normalize_model(raw)
    assert model["uid"] == raw["uid"]
    assert model["title"] == "Kart Nobara Racing"
    assert model["author"] == "noobozkurt"
    assert model["author_display_name"] == "Stuffin3D.com"
    assert model["license"] == "cc0"
    assert model["license_label"] == "CC0 Public Domain"
    assert model["license_url"].startswith("http://creativecommons.org/publicdomain/zero/")
    assert model["license_requirements"]
    assert model["thumbnail"] == "https://example.invalid/big.jpg"
    by_raw = dict(raw, license={"uid": "322a749bcfa841b29dff1e8a1bb74b0b", "label": "CC Attribution"})
    assert sf.normalize_model(by_raw)["license"] == "by"
    assert sf.validate_uid("B812AAF53FE1494684A9640779F6D811") == "b812aaf53fe1494684a9640779f6d811"
    try:
        sf.validate_uid("../not-a-uid")
    except sf.CliError as exc:
        assert exc.exit_code == sf.EXIT_CONFIG
    else:
        raise AssertionError("validate_uid accepted a bad UID")


def test_attribution_and_redaction():
    model = {
        "uid": "b812aaf53fe1494684a9640779f6d811",
        "title": "Kart Nobara Racing",
        "author": "noobozkurt",
        "author_display_name": "Stuffin3D.com",
        "author_url": "https://sketchfab.com/noobozkurt",
        "license": "cc0",
        "license_label": "CC0 Public Domain",
        "license_url": "http://creativecommons.org/publicdomain/zero/1.0/",
        "license_requirements": "Credit is not mandatory. Commercial use is allowed.",
        "viewer_url": "https://sketchfab.com/3d-models/kart-b812aaf53fe1494684a9640779f6d811",
    }
    text = sf.build_attribution_text(model)
    assert "Kart Nobara Racing" in text and "Stuffin3D.com (@noobozkurt)" in text and "CC0 Public Domain" in text
    md = sf.build_credits_markdown(model)
    assert md.startswith("[Kart Nobara Racing](https://sketchfab.com/3d-models/kart-b812aaf53fe1494684a9640779f6d811) by [Stuffin3D.com (@noobozkurt)]")
    assert "licensed under [CC0 Public Domain](http://creativecommons.org/publicdomain/zero/1.0/)" in md
    sf._register_secret("sekret-token-123")
    assert sf.redact("token=sekret-token-123 end") == "token=*** end"
    err = sf._http_error(403, "/models/x/download", "forbidden detail", "download this model")
    assert err.status == 403 and err.exit_code == sf.EXIT_NOT_ALLOWED and "HTTP 403" in str(err)
    err401 = sf._http_error(401, "/models/x/download", "", "download this model")
    assert err401.exit_code == sf.EXIT_AUTH
    err404 = sf._http_error(404, "/models/x", "", "access this resource")
    assert err404.exit_code == sf.EXIT_NOT_FOUND


def test_gltf_validation(test_root: Path):
    pkg = _write_valid_package(test_root / "valid")
    result = sf.validate_gltf_package(pkg)
    assert result["ok"], result["errors"]
    assert result["format"] == "gltf"
    assert result["model_file"] == "scene.gltf"
    assert result["stats"]["triangles"] == 1
    assert result["stats"]["vertices"] == 3
    assert result["stats"]["materials"] == 1
    assert result["stats"]["textures"] == 1
    assert result["stats"]["images"] == 1
    assert len(result["files"]) == 3

    missing = _write_valid_package(test_root / "missing-buffer")
    (missing / "scene.bin").unlink()
    result = sf.validate_gltf_package(missing)
    assert not result["ok"]
    assert any("missing buffer" in e for e in result["errors"]), result["errors"]

    truncated = _write_valid_package(test_root / "truncated-buffer")
    (truncated / "scene.bin").write_bytes(_vertex_buffer()[:10])
    result = sf.validate_gltf_package(truncated)
    assert not result["ok"]
    assert any("byteLength" in e for e in result["errors"]), result["errors"]

    bad_json = test_root / "bad-json"
    bad_json.mkdir(parents=True, exist_ok=True)
    (bad_json / "scene.gltf").write_text("{not json", encoding="utf-8")
    result = sf.validate_gltf_package(bad_json)
    assert not result["ok"] and any("Invalid glTF JSON" in e for e in result["errors"])

    missing_images = _write_valid_package(test_root / "missing-image")
    (missing_images / "tex.png").unlink()
    result = sf.validate_gltf_package(missing_images)
    assert not result["ok"] and any("missing image" in e for e in result["errors"]), result["errors"]

    traversal = _write_valid_package(test_root / "traversal")
    doc = _gltf_doc(buffer_uri="../outside.bin")
    (traversal / "scene.gltf").write_text(json.dumps(doc), encoding="utf-8")
    result = sf.validate_gltf_package(traversal)
    assert not result["ok"] and any("escapes the package" in e for e in result["errors"]), result["errors"]

    # A plain .glb next to the .gltf must not confuse model selection.
    _write_valid_package(test_root / "prefer-gltf")
    _write_glb(test_root / "prefer-gltf" / "export.glb", _gltf_doc(buffer_uri=None), _vertex_buffer())
    picked = sf.pick_model_file(test_root / "prefer-gltf")
    assert picked.name == "scene.gltf", picked

    # ATTRIBUTION.json model_file wins over directory scanning.
    attr_pkg = _write_valid_package(test_root / "attr-pick" / "nested")
    other = _write_valid_package(test_root / "attr-pick" / "other")
    (attr_pkg.parent / "ATTRIBUTION.json").write_text(json.dumps({"model_file": "nested/scene.gltf"}), encoding="utf-8")
    assert sf.find_package_model_file(test_root / "attr-pick") == (attr_pkg / "scene.gltf").resolve()
    assert other.exists()


def test_glb_validation(test_root: Path):
    pkg = test_root / "glb-valid"
    pkg.mkdir(parents=True, exist_ok=True)
    doc = _gltf_doc(buffer_uri=None)
    doc["images"] = [{"uri": "data:image/png;base64,iVBORw0KGgo="}]
    glb = pkg / "model.glb"
    _write_glb(glb, doc, _vertex_buffer())
    result = sf.validate_gltf_package(pkg)
    assert result["ok"], result["errors"]
    assert result["format"] == "glb" and result["stats"]["triangles"] == 1 and result["stats"]["vertices"] == 3
    assert result["model_file"] == "model.glb"

    bad_magic = test_root / "glb-bad-magic" / "model.glb"
    bad_magic.parent.mkdir(parents=True, exist_ok=True)
    _write_glb(bad_magic, doc, _vertex_buffer(), magic=b"glTX")
    result = sf.validate_gltf_package(bad_magic.parent)
    assert not result["ok"] and any("magic" in e for e in result["errors"]), result["errors"]

    bad_version = test_root / "glb-bad-version" / "model.glb"
    bad_version.parent.mkdir(parents=True, exist_ok=True)
    _write_glb(bad_version, doc, _vertex_buffer(), version=1)
    result = sf.validate_gltf_package(bad_version.parent)
    assert not result["ok"] and any("version" in e for e in result["errors"]), result["errors"]

    truncated = test_root / "glb-truncated" / "model.glb"
    truncated.parent.mkdir(parents=True, exist_ok=True)
    _write_glb(truncated, doc, _vertex_buffer())
    data = truncated.read_bytes()
    truncated.write_bytes(data[:20])
    result = sf.validate_gltf_package(truncated.parent)
    assert not result["ok"], result

    no_bin = test_root / "glb-no-bin" / "model.glb"
    no_bin.parent.mkdir(parents=True, exist_ok=True)
    json_bytes = json.dumps(doc).encode("utf-8")
    json_bytes += b" " * ((4 - len(json_bytes) % 4) % 4)
    total = 12 + 8 + len(json_bytes)
    with open(no_bin, "wb") as fh:
        fh.write(struct.pack("<4sII", b"glTF", 2, total))
        fh.write(struct.pack("<II", len(json_bytes), 0x4E4F534A))
        fh.write(json_bytes)
    result = sf.validate_gltf_package(no_bin.parent)
    assert not result["ok"] and any("BIN chunk" in e for e in result["errors"]), result["errors"]


def test_zip_safety(test_root: Path):
    good = test_root / "good.zip"
    _write_zip(good, [("scene.gltf", b"{}", stat.S_IFREG | 0o644),
                      ("textures/a.png", b"png", stat.S_IFREG | 0o644)])
    dest = test_root / "extract-good"
    extracted = sf.safe_extract_zip(good, dest)
    assert sorted(extracted) == ["scene.gltf", "textures/a.png"]
    assert (dest / "textures" / "a.png").read_bytes() == b"png"

    cases = {
        "dotdot": [("../evil.txt", b"x", stat.S_IFREG | 0o644)],
        "nested-dotdot": [("textures/../../evil.txt", b"x", stat.S_IFREG | 0o644)],
        "backslash-dotdot": [("..\\evil.txt", b"x", stat.S_IFREG | 0o644)],
        "absolute": [("/abs.txt", b"x", stat.S_IFREG | 0o644)],
        "drive": [("C:/evil.txt", b"x", stat.S_IFREG | 0o644)],
        "symlink": [("link", b"target", stat.S_IFLNK | 0o777)],
    }
    for name, entries in cases.items():
        zp = test_root / f"bad-{name}.zip"
        _write_zip(zp, entries)
        dest = test_root / f"extract-{name}"
        try:
            sf.safe_extract_zip(zp, dest)
        except sf.PackageError:
            pass
        else:
            raise AssertionError(f"unsafe archive entry was accepted for case {name!r}")
        assert not (test_root / "evil.txt").exists() and not (test_root / "abs.txt").exists()
        assert not (dest / "evil.txt").exists()


def test_safe_target(test_root: Path):
    for bad in (Path.home(), REPO_ROOT, Path(test_root.anchor)):
        try:
            sf._check_safe_target(bad)
        except sf.CliError as exc:
            assert exc.exit_code == sf.EXIT_CONFIG
        else:
            raise AssertionError(f"unsafe target was accepted: {bad}")
    ok = sf._check_safe_target(test_root / "safe-target")
    assert ok == (test_root / "safe-target").resolve()


def main() -> int:
    run_id = uuid.uuid4().hex[:8]
    test_root = TEST_BASE / "selftest"
    if test_root.exists():
        shutil.rmtree(test_root, ignore_errors=True)
    work = test_root / f"run-{run_id}"
    work.mkdir(parents=True, exist_ok=True)
    tests = [
        ("license_mapping", lambda: test_license_mapping()),
        ("search_normalization", lambda: test_search_shaped_normalization()),
        ("attribution_redaction", lambda: test_attribution_and_redaction()),
        ("gltf_validation", lambda: test_gltf_validation(work)),
        ("glb_validation", lambda: test_glb_validation(work)),
        ("zip_safety", lambda: test_zip_safety(work)),
        ("safe_target", lambda: test_safe_target(work)),
    ]
    failed = 0
    try:
        for name, fn in tests:
            try:
                fn()
                print(f"PASS {name}")
            except Exception as exc:
                failed += 1
                print(f"FAIL {name}: {type(exc).__name__}: {exc}")
                traceback.print_exc()
    finally:
        shutil.rmtree(test_root, ignore_errors=True)
        try:
            if TEST_BASE.is_dir() and not any(TEST_BASE.iterdir()):
                TEST_BASE.rmdir()
        except OSError:
            pass
    print(f"\n{len(tests) - failed}/{len(tests)} offline self-tests passed.")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
