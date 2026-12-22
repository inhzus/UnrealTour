#!/usr/bin/env python3
"""UnrealTour Sketchfab tool: search, inspect, download and Blender-import models.

Standard library only. Runs with Blender 5.3's bundled Python or any
Python 3.10+. The Sketchfab API token is read from the SKETCHFAB_API_TOKEN
environment variable first, then from C:\\Users\\suun\\.sketchfab-token (or
--token-file / SKETCHFAB_TOKEN_FILE). The token is never written to disk,
logged, or included in output; redirects to other hosts drop the
Authorization header.
"""
from __future__ import annotations

import argparse
import base64
import datetime as _dt
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import urllib.error
import urllib.parse
import urllib.request
import uuid
import zipfile
from pathlib import Path

TOOL_NAME = "UnrealTour Tools/Sketchfab"
TOOL_VERSION = "1.0.0"
API_BASE = "https://api.sketchfab.com/v3"
USER_AGENT = "UnrealTour-SketchfabTools/1.0 (+https://sketchfab.com)"
DEFAULT_BLENDER = Path(r"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe")
DEFAULT_TOKEN_FILE = Path(r"C:\Users\suun\.sketchfab-token")
TOOL_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOL_DIR.parents[1]
BLENDER_IMPORT_SCRIPT = TOOL_DIR / "blender_import.py"

EXIT_OK = 0
EXIT_ERROR = 1
EXIT_CONFIG = 2
EXIT_NOT_ALLOWED = 3
EXIT_AUTH = 4
EXIT_NOT_FOUND = 5

MAX_ARCHIVE_ENTRIES = 20000
MAX_EXTRACT_BYTES = 4 * 1024 * 1024 * 1024  # 4 GiB safety cap for extracted files
DEFAULT_ALLOWED_LICENSES = "cc0,by"

_SECRETS: list[str] = []


class CliError(Exception):
    """Expected, user-facing failure with a process exit code."""

    def __init__(self, message: str, exit_code: int = EXIT_ERROR):
        super().__init__(message)
        self.exit_code = exit_code


class HttpError(CliError):
    def __init__(self, status: int, message: str, exit_code: int = EXIT_ERROR, detail: str | None = None):
        super().__init__(message, exit_code)
        self.status = status
        self.detail = detail


class PackageError(CliError):
    pass


# ---------------------------------------------------------------------------
# Secret handling
# ---------------------------------------------------------------------------

def _register_secret(value: str) -> None:
    if value and len(value) >= 4 and value not in _SECRETS:
        _SECRETS.append(value)


def redact(text: str) -> str:
    """Remove any known secret (API token) from text before it is shown."""
    out = "" if text is None else str(text)
    for secret in _SECRETS:
        if secret in out:
            out = out.replace(secret, "***")
    return out


# ---------------------------------------------------------------------------
# Token loading
# ---------------------------------------------------------------------------

def _token_file_candidates(explicit_file: str | None):
    if explicit_file:
        yield Path(explicit_file).expanduser()
        return
    env_file = os.environ.get("SKETCHFAB_TOKEN_FILE", "").strip()
    if env_file:
        yield Path(env_file).expanduser()
    yield DEFAULT_TOKEN_FILE
    home_file = Path.home() / ".sketchfab-token"
    if home_file != DEFAULT_TOKEN_FILE:
        yield home_file


def load_token(explicit_file: str | None = None) -> tuple[str, str]:
    """Return (token, human-readable source). Never include the token in the source."""
    env_value = os.environ.get("SKETCHFAB_API_TOKEN", "")
    token = env_value.strip().strip('"').strip("'").strip()
    if token:
        _register_secret(token)
        return token, "environment variable SKETCHFAB_API_TOKEN"

    for path in _token_file_candidates(explicit_file):
        if path.is_file():
            try:
                raw = path.read_text(encoding="utf-8-sig")
            except OSError as exc:
                raise CliError(f"Cannot read token file {path}: {exc}", EXIT_CONFIG)
            lines = [line.strip() for line in raw.splitlines() if line.strip()]
            if not lines:
                raise CliError(f"Token file {path} is empty.", EXIT_CONFIG)
            if len(lines) > 1:
                raise CliError(
                    f"Token file {path} must contain a single token line (found {len(lines)} non-empty lines).",
                    EXIT_CONFIG,
                )
            token = lines[0].strip('"').strip("'").strip()
            if not token:
                raise CliError(f"Token file {path} does not contain a usable token.", EXIT_CONFIG)
            _register_secret(token)
            return token, f"token file {path}"
        if explicit_file:
            raise CliError(f"Token file not found: {path}", EXIT_CONFIG)

    raise CliError(
        "No Sketchfab API token found. Set the SKETCHFAB_API_TOKEN environment variable, "
        f"or place the single-line token in {DEFAULT_TOKEN_FILE} (or pass --token-file).",
        EXIT_CONFIG,
    )


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------

class _SafeRedirectHandler(urllib.request.HTTPRedirectHandler):
    """Follow redirects, but never forward the API token to another host."""

    def redirect_request(self, req, fp, code, msg, headers, newurl):
        new_req = super().redirect_request(req, fp, code, msg, headers, newurl)
        if new_req is None:
            return None
        old_host = urllib.parse.urlsplit(req.full_url).netloc.lower()
        new_host = urllib.parse.urlsplit(newurl).netloc.lower()
        if old_host != new_host:
            new_req.remove_header("Authorization")
            for key in list(new_req.unredirected_hdrs):
                if key.lower() == "authorization":
                    del new_req.unredirected_hdrs[key]
        return new_req


_OPENER = urllib.request.build_opener(_SafeRedirectHandler())


def _extract_error_detail(raw: bytes) -> str:
    text = raw.decode("utf-8", "replace").strip()
    if not text:
        return ""
    try:
        obj = json.loads(text)
    except Exception:
        return redact(" ".join(text.split())[:300])
    if isinstance(obj, dict):
        for key in ("detail", "error", "message", "errorMessage"):
            val = obj.get(key)
            if isinstance(val, str) and val.strip():
                return redact(val.strip()[:500])
            if isinstance(val, (list, dict)):
                return redact(json.dumps(val)[:500])
    return redact(" ".join(text.split())[:300])


def _http_error(status: int, label: str, detail: str, context: str) -> HttpError:
    suffix = f" Sketchfab said: {detail}" if detail else ""
    if status == 401:
        return HttpError(
            401,
            f"Authentication failed (HTTP 401) for {label}: the Sketchfab API token is missing, invalid or expired."
            f"{suffix} Check the token in SKETCHFAB_API_TOKEN or {DEFAULT_TOKEN_FILE} (run the 'doctor' command).",
            EXIT_AUTH, detail,
        )
    if status == 403:
        return HttpError(
            403,
            f"Access denied (HTTP 403) for {label}: this token/account is not allowed to {context}. "
            f"The model may be private, download-disabled, restricted, or require accepting terms on Sketchfab.{suffix}",
            EXIT_NOT_ALLOWED, detail,
        )
    if status == 404:
        return HttpError(
            404,
            f"Not found (HTTP 404) for {label}: check the model UID (32 hex characters).{suffix}",
            EXIT_NOT_FOUND, detail,
        )
    if status == 429:
        return HttpError(429, f"Sketchfab rate limit reached (HTTP 429) for {label}. Wait and retry.{suffix}")
    return HttpError(status, f"Sketchfab request failed (HTTP {status}) for {label}.{suffix}")


def api_get_json(path_or_url: str, token: str | None = None, params: dict | None = None,
                 timeout: float = 30.0, what: str | None = None) -> dict:
    url = path_or_url
    if not re.match(r"^https?://", url, re.I):
        url = API_BASE + ("" if url.startswith("/") else "/") + url
    if params:
        clean = {k: v for k, v in params.items() if v is not None}
        if clean:
            url += ("&" if "?" in url else "?") + urllib.parse.urlencode(clean)
    label = what or urllib.parse.urlsplit(url).path
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT, "Accept": "application/json"})
    if token:
        req.add_header("Authorization", "Token " + token)
    try:
        with _OPENER.open(req, timeout=timeout) as resp:
            body = resp.read()
    except urllib.error.HTTPError as exc:
        try:
            raw = exc.read()
        except Exception:
            raw = b""
        detail = _extract_error_detail(raw)
        raise _http_error(exc.code, label, detail, "access this resource") from None
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        reason = getattr(exc, "reason", exc)
        raise CliError(
            f"Network error while contacting Sketchfab for {label}: {redact(str(reason))}. "
            "Check connectivity, proxy settings or VPN and retry.", EXIT_ERROR,
        ) from None
    try:
        return json.loads(body.decode("utf-8"))
    except Exception as exc:
        raise CliError(f"Sketchfab returned a non-JSON response for {label}: {exc}", EXIT_ERROR)


def download_url_to_file(url: str, token: str | None, dest_path: Path, timeout: float = 180.0,
                         what: str = "model archive") -> int:
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT, "Accept": "*/*"})
    host = urllib.parse.urlsplit(url).netloc.lower()
    api_host = urllib.parse.urlsplit(API_BASE).netloc.lower()
    # Sketchfab hands out pre-signed S3 URLs for archives; those must NOT get
    # the API Authorization header (S3 rejects two auth mechanisms). Only send
    # the token when the archive URL is on the Sketchfab API host itself.
    if token and host == api_host:
        req.add_header("Authorization", "Token " + token)
    try:
        with _OPENER.open(req, timeout=timeout) as resp, open(dest_path, "wb") as fh:
            total = 0
            while True:
                chunk = resp.read(1024 * 1024)
                if not chunk:
                    break
                fh.write(chunk)
                total += len(chunk)
            return total
    except urllib.error.HTTPError as exc:
        try:
            raw = exc.read()
        except Exception:
            raw = b""
        detail = _extract_error_detail(raw)
        err = _http_error(exc.code, f"{what} ({host})", detail, "download this model")
        raise err from None
    except (urllib.error.URLError, TimeoutError, OSError) as exc:
        reason = getattr(exc, "reason", exc)
        raise CliError(
            f"Network or file error while downloading {what} from {host}: {redact(str(reason))}.", EXIT_ERROR,
        ) from None


# ---------------------------------------------------------------------------
# Licenses and model normalisation
# ---------------------------------------------------------------------------

LICENSE_ALIASES = {
    "cc0": "cc0",
    "by": "by", "cc-by": "by",
    "by-sa": "by-sa", "cc-by-sa": "by-sa",
    "by-nd": "by-nd", "cc-by-nd": "by-nd",
    "by-nc": "by-nc", "cc-by-nc": "by-nc",
    "by-nc-sa": "by-nc-sa", "cc-by-nc-sa": "by-nc-sa",
    "by-nc-nd": "by-nc-nd", "cc-by-nc-nd": "by-nc-nd",
}
LICENSE_VALID_TEXT = "cc0, by, by-sa, by-nd, by-nc, by-nc-sa, by-nc-nd (aliases: cc-by, cc-by-sa, cc-by-nd, cc-by-nc, cc-by-nc-sa, cc-by-nc-nd)"

# Search results only include the license uid and label; model detail includes
# the slug, URL and requirements. This catalog fills the gaps for search rows.
LICENSE_CATALOG = {
    "cc0": {
        "uid": "7c23a1ba438d4306920229c12afcb5f9",
        "label": "CC0 Public Domain",
        "url": "http://creativecommons.org/publicdomain/zero/1.0/",
        "requirements": "Credit is not mandatory. Commercial use is allowed.",
    },
    "by": {
        "uid": "322a749bcfa841b29dff1e8a1bb74b0b",
        "label": "CC Attribution",
        "url": "http://creativecommons.org/licenses/by/4.0/",
        "requirements": "Author must be credited. Commercial use is allowed.",
    },
    "by-sa": {
        "uid": "b9ddc40b93e34cdca1fc152f39b9f375",
        "label": "CC Attribution-ShareAlike",
        "url": "http://creativecommons.org/licenses/by-sa/4.0/",
        "requirements": "Author must be credited. Modified versions must have the same license. Commercial use is allowed.",
    },
    "by-nd": {
        "uid": "72360ff1740d419791934298b8b6d270",
        "label": "CC Attribution-NoDerivs",
        "url": "http://creativecommons.org/licenses/by-nd/4.0/",
        "requirements": "Author must be credited. Modified versions can not be distributed. Commercial use is allowed.",
    },
    "by-nc": {
        "uid": "bbfe3f7dbcdd4122b966b85b9786a989",
        "label": "CC Attribution-NonCommercial",
        "url": "http://creativecommons.org/licenses/by-nc/4.0/",
        "requirements": "Author must be credited. No commercial use.",
    },
    "by-nc-sa": {
        "uid": "2628dbe5140a4e9592126c8df566c0b7",
        "label": "CC Attribution-NonCommercial-ShareAlike",
        "url": "http://creativecommons.org/licenses/by-nc-sa/4.0/",
        "requirements": "Author must be credited. No commercial use. Modified versions must have the same license.",
    },
    "by-nc-nd": {
        "uid": "34b725081a6a4184957efaec2cb84ed3",
        "label": "CC Attribution-NonCommercial-NoDerivs",
        "url": "http://creativecommons.org/licenses/by-nc-nd/4.0/",
        "requirements": "Author must be credited. No commercial use. Modified versions can not be distributed.",
    },
}
_LICENSE_BY_UID = {info["uid"]: slug for slug, info in LICENSE_CATALOG.items()}
_LICENSE_BY_LABEL = {info["label"].lower(): slug for slug, info in LICENSE_CATALOG.items()}


def normalize_licenses(value: str | None) -> list[str]:
    """Return canonical Sketchfab license slugs; [] means 'any license'."""
    if not value:
        return []
    if value.strip().lower() in ("any", "all", "*"):
        return []
    out: list[str] = []
    for part in re.split(r"[,\s]+", value.strip()):
        if not part:
            continue
        key = part.strip().lower()
        if key not in LICENSE_ALIASES:
            raise CliError(f"Unknown license filter '{part}'. Valid values: {LICENSE_VALID_TEXT}.", EXIT_CONFIG)
        canon = LICENSE_ALIASES[key]
        if canon not in out:
            out.append(canon)
    return out


def license_policy(slug: str | None) -> dict:
    slug = (slug or "").lower()
    if slug == "cc0":
        return {"level": "PREFERRED", "usable": True,
                "note": "Public domain dedication. Commercial use and modification allowed; attribution is not required but credit is good practice."}
    if slug == "by":
        return {"level": "PREFERRED", "usable": True,
                "note": "Attribution required. Commercial use and modification allowed. Keep ATTRIBUTION files and add the credit to CREDITS.md."}
    if slug == "by-sa":
        return {"level": "CAUTION", "usable": False,
                "note": "Attribution + ShareAlike. Derivatives must be shared under the same license; confirm with the project owner before shipping."}
    if slug in ("by-nc", "by-nc-sa", "by-nc-nd"):
        return {"level": "NOT ALLOWED FOR COMMERCIAL USE", "usable": False,
                "note": "NonCommercial license. Do not ship in a commercial game; do not use as a base for project assets."}
    if slug in ("by-nd", "by-nc-nd"):
        return {"level": "NOT RECOMMENDED", "usable": False,
                "note": "NoDerivatives license. We convert, optimise and re-material assets, which is not permitted."}
    return {"level": "UNKNOWN", "usable": False,
            "note": "No recognised Sketchfab license slug. Verify the license on the model page before use."}


def combine_license_filters(values: list[str] | None) -> list[str]:
    """Flatten repeated/comma-separated --license values into canonical slugs."""
    if not values:
        return []
    tokens: list[str] = []
    for value in values:
        for part in re.split(r"[,\s]+", (value or "").strip()):
            if part:
                tokens.append(part)
    if not tokens:
        return []
    if any(t.lower() in ("any", "all", "*") for t in tokens):
        if len(tokens) == 1:
            return []
        raise CliError("--license any cannot be combined with specific license filters.", EXIT_CONFIG)
    out: list[str] = []
    for token in tokens:
        key = token.lower()
        if key not in LICENSE_ALIASES:
            raise CliError(f"Unknown license filter '{token}'. Valid values: {LICENSE_VALID_TEXT}.", EXIT_CONFIG)
        canon = LICENSE_ALIASES[key]
        if canon not in out:
            out.append(canon)
    return out


def normalize_model(raw: dict) -> dict:
    lic = raw.get("license") or {}
    if isinstance(lic, list):
        lic = lic[0] if lic else {}
    if not isinstance(lic, dict):
        lic = {}
    user = raw.get("user") or {}
    if not isinstance(user, dict):
        user = {}
    thumbs = ((raw.get("thumbnails") or {}).get("images") or [])
    best_thumb = None
    if thumbs:
        def _area(img):
            try:
                return int(img.get("width") or 0) * int(img.get("height") or 0)
            except Exception:
                return 0
        best_thumb = max(thumbs, key=_area).get("url")
    slug = (lic.get("slug") or "").strip().lower() or None
    if not slug:
        lic_uid = lic.get("uid")
        if not lic_uid and isinstance(lic.get("uri"), str):
            lic_uid = lic["uri"].rstrip("/").split("/")[-1]
        slug = _LICENSE_BY_UID.get(lic_uid) or _LICENSE_BY_LABEL.get((lic.get("label") or "").strip().lower())
    catalog = LICENSE_CATALOG.get(slug or "", {})
    label = lic.get("label") or lic.get("fullName") or catalog.get("label")
    lic_url = lic.get("url") or catalog.get("url")
    requirements = lic.get("requirements") or catalog.get("requirements")
    uid = raw.get("uid")
    return {
        "uid": uid,
        "title": raw.get("name"),
        "author": user.get("username"),
        "author_display_name": user.get("displayName"),
        "author_url": user.get("profileUrl"),
        "license": slug,
        "license_label": label,
        "license_url": lic_url,
        "license_requirements": requirements,
        "faces": raw.get("faceCount"),
        "vertices": raw.get("vertexCount"),
        "animations": raw.get("animationCount"),
        "downloadable": raw.get("isDownloadable"),
        "viewer_url": raw.get("viewerUrl") or (f"https://sketchfab.com/3d-models/{uid}" if uid else None),
        "thumbnail": best_thumb,
        "description": raw.get("description"),
        "tags": [t.get("name") for t in (raw.get("tags") or []) if isinstance(t, dict) and t.get("name")],
        "published_at": raw.get("publishedAt"),
        "created_at": raw.get("createdAt"),
        "likes": raw.get("likeCount"),
        "views": raw.get("viewCount"),
        "downloads": raw.get("downloadCount"),
        "materials": raw.get("materialCount"),
        "textures": raw.get("textureCount"),
        "is_age_restricted": raw.get("isAgeRestricted"),
    }


def _author_label(model: dict) -> str:
    user = model.get("author")
    disp = model.get("author_display_name")
    if user and disp and disp != user:
        return f"{disp} (@{user})"
    return disp or user or "Unknown author"


def build_attribution_text(model: dict) -> str:
    title = model.get("title") or "Untitled"
    viewer = model.get("viewer_url") or ""
    label = model.get("license_label") or model.get("license") or "Unknown license"
    lic_url = model.get("license_url") or ""
    text = f'"{title}" by {_author_label(model)}'
    if viewer:
        text += f" ({viewer})"
    text += f" is licensed under {label}"
    if lic_url:
        text += f" ({lic_url})"
    return text + ". Source: Sketchfab."


def build_credits_markdown(model: dict) -> str:
    title = model.get("title") or "Untitled"
    viewer = model.get("viewer_url") or ""
    user = model.get("author") or ""
    disp = model.get("author_display_name") or user or "Unknown author"
    author_url = model.get("author_url") or (f"https://sketchfab.com/{user}" if user else "")
    label = model.get("license_label") or model.get("license") or "Unknown license"
    lic_url = model.get("license_url") or ""
    author = f"{disp} (@{user})" if user and disp != user else disp
    md = f"[{title}]({viewer}) by [{author}]({author_url})"
    md += f" is licensed under [{label}]({lic_url})." if lic_url else f" is licensed under {label}."
    return md


def validate_uid(uid: str) -> str:
    uid = (uid or "").strip()
    if not re.fullmatch(r"[0-9a-fA-F]{32}", uid):
        raise CliError(
            f"Invalid model UID {uid!r}. Expected 32 hexadecimal characters (the last part of a Sketchfab model URL).",
            EXIT_CONFIG,
        )
    return uid.lower()


# ---------------------------------------------------------------------------
# Small formatting helpers
# ---------------------------------------------------------------------------

def _fmt_int(value) -> str:
    if isinstance(value, bool) or value is None:
        return "-"
    if isinstance(value, int):
        return f"{value:,}"
    return str(value)


def _fmt_bytes(n: int) -> str:
    if n is None:
        return "-"
    size = float(n)
    for unit in ("B", "KiB", "MiB", "GiB"):
        if size < 1024 or unit == "GiB":
            return f"{size:.1f} {unit}" if unit != "B" else f"{int(size)} B"
        size /= 1024
    return f"{n} B"


def _truncate(text, width: int) -> str:
    text = "" if text is None else " ".join(str(text).split())
    if len(text) <= width:
        return text
    return text[: max(1, width - 3)].rstrip() + "..."


def _wrap(text: str, width: int = 100, indent: str = "    ") -> str:
    text = (text or "").strip()
    if not text:
        return indent + "(no description)"
    lines: list[str] = []
    for raw_line in text.splitlines():
        raw_line = raw_line.rstrip()
        if not raw_line:
            lines.append("")
            continue
        words = raw_line.split()
        cur = ""
        for w in words:
            if cur and len(cur) + 1 + len(w) > width:
                lines.append(cur)
                cur = w
            else:
                cur = (cur + " " + w).strip()
        if cur:
            lines.append(cur)
    return "\n".join((indent + line) if line else "" for line in lines)


def _print_table(headers: list[str], rows: list[list[str]], right_align: set[int] | None = None) -> None:
    right_align = right_align or set()
    widths = [len(h) for h in headers]
    for row in rows:
        for i, cell in enumerate(row):
            widths[i] = max(widths[i], len(str(cell)))
    fmt = []
    for i in range(len(headers)):
        if i in right_align:
            fmt.append(f"{{:>{widths[i]}}}")
        else:
            fmt.append(f"{{:<{widths[i]}}}")
    line_fmt = "  ".join(fmt)
    print(line_fmt.format(*headers))
    print("  ".join("-" * w for w in widths))
    for row in rows:
        print(line_fmt.format(*row))


def _utc_now() -> str:
    return _dt.datetime.now(_dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


# ---------------------------------------------------------------------------
# Archive extraction and glTF validation
# ---------------------------------------------------------------------------

def safe_extract_zip(zip_path: Path, dest_dir: Path, max_entries: int = MAX_ARCHIVE_ENTRIES,
                     max_total_bytes: int = MAX_EXTRACT_BYTES) -> list[str]:
    """Extract a ZIP into dest_dir, rejecting absolute paths, '..', symlinks and oversized archives."""
    dest_root = Path(dest_dir).resolve()
    dest_root.mkdir(parents=True, exist_ok=True)
    extracted: list[str] = []
    try:
        with zipfile.ZipFile(zip_path) as zf:
            infos = zf.infolist()
            if len(infos) > max_entries:
                raise PackageError(f"Archive has {len(infos)} entries, more than the {max_entries} entry safety limit.")
            declared = 0
            for info in infos:
                declared += max(0, info.file_size)
                if declared > max_total_bytes:
                    raise PackageError(f"Archive expands to more than the {max_total_bytes} byte safety limit.")
            written = 0
            for info in infos:
                raw_name = info.filename
                name = raw_name.replace("\\", "/")
                if name.startswith("/") or name.startswith("//") or re.match(r"^[A-Za-z]:", name):
                    raise PackageError(f"Unsafe archive entry (absolute path): {raw_name!r}")
                parts = [p for p in name.split("/") if p not in ("", ".")]
                if any(p == ".." for p in parts):
                    raise PackageError(f"Unsafe archive entry (path traversal): {raw_name!r}")
                if not parts:
                    continue
                mode = (info.external_attr >> 16) & 0o170000
                if mode == 0o120000:
                    raise PackageError(f"Unsafe archive entry (symbolic link): {raw_name!r}")
                if info.flag_bits & 0x1:
                    raise PackageError(f"Encrypted archive entries are not supported: {raw_name!r}")
                target = dest_root.joinpath(*parts)
                try:
                    target.resolve().relative_to(dest_root)
                except ValueError:
                    raise PackageError(f"Unsafe archive entry escapes the target directory: {raw_name!r}")
                if info.is_dir() or name.endswith("/"):
                    target.mkdir(parents=True, exist_ok=True)
                    continue
                target.parent.mkdir(parents=True, exist_ok=True)
                with zf.open(info) as src, open(target, "wb") as dst:
                    while True:
                        chunk = src.read(1024 * 1024)
                        if not chunk:
                            break
                        written += len(chunk)
                        if written > max_total_bytes:
                            raise PackageError(f"Archive expands beyond the {max_total_bytes} byte safety limit.")
                        dst.write(chunk)
                extracted.append("/".join(parts))
    except zipfile.BadZipFile as exc:
        raise PackageError(f"Downloaded file is not a valid ZIP archive: {exc}")
    return extracted


def _is_data_uri(uri) -> bool:
    return isinstance(uri, str) and uri.startswith("data:")


def _data_uri_length(uri: str) -> int | None:
    try:
        header, sep, payload = uri.partition(",")
        if not sep:
            return None
        if ";base64" in header.lower():
            return len(base64.b64decode(payload, validate=False))
        return len(urllib.parse.unquote_to_bytes(payload))
    except Exception:
        return None


def _safe_relative_file(root: Path, uri: str) -> tuple[Path | None, str | None]:
    decoded = urllib.parse.unquote(uri)
    if decoded.startswith("/") or decoded.startswith("\\") or re.match(r"^[A-Za-z]:", decoded):
        return None, f"absolute URI is not allowed: {uri!r}"
    p = (root / decoded.replace("\\", "/")).resolve()
    try:
        p.relative_to(root.resolve())
    except ValueError:
        return None, f"path escapes the package directory: {uri!r}"
    return p, None


def _summarize_gltf(doc: dict, root: Path | None = None) -> tuple[dict, list[str], list[str]]:
    errors: list[str] = []
    warnings: list[str] = []
    asset = doc.get("asset") or {}
    version = str(asset.get("version") or "")
    if not version.startswith("2."):
        errors.append(f"Unsupported glTF asset.version {version!r} (expected 2.x).")
    buffers = doc.get("buffers") or []
    buffer_views = doc.get("bufferViews") or []
    accessors = doc.get("accessors") or []
    meshes = doc.get("meshes") or []
    nodes = doc.get("nodes") or []
    materials = doc.get("materials") or []
    textures = doc.get("textures") or []
    images = doc.get("images") or []
    animations = doc.get("animations") or []
    skins = doc.get("skins") or []
    scenes = doc.get("scenes") or []

    def _in_range(idx, seq) -> bool:
        return isinstance(idx, int) and not isinstance(idx, bool) and 0 <= idx < len(seq)

    for i, bv in enumerate(buffer_views):
        if not isinstance(bv, dict):
            errors.append(f"bufferView[{i}] is not an object.")
            continue
        bi = bv.get("buffer")
        if not _in_range(bi, buffers):
            errors.append(f"bufferView[{i}] references missing buffer {bi!r}.")
            continue
        off = bv.get("byteOffset", 0) or 0
        ln = bv.get("byteLength", 0) or 0
        if not isinstance(off, int) or not isinstance(ln, int) or off < 0 or ln < 0:
            errors.append(f"bufferView[{i}] has an invalid byteOffset/byteLength.")
            continue
        buf = buffers[bi] if isinstance(buffers[bi], dict) else {}
        blen = buf.get("byteLength")
        if isinstance(blen, int) and not isinstance(blen, bool) and off + ln > blen:
            errors.append(f"bufferView[{i}] exceeds buffer[{bi}] byteLength ({off + ln} > {blen}).")

    for i, acc in enumerate(accessors):
        if not isinstance(acc, dict):
            errors.append(f"accessor[{i}] is not an object.")
            continue
        bvi = acc.get("bufferView")
        if bvi is not None and not _in_range(bvi, buffer_views):
            errors.append(f"accessor[{i}] references missing bufferView {bvi!r}.")
        count = acc.get("count")
        if not isinstance(count, int) or isinstance(count, bool) or count < 0:
            errors.append(f"accessor[{i}] has an invalid count {count!r}.")

    for i, img in enumerate(images):
        if not isinstance(img, dict):
            errors.append(f"images[{i}] is not an object.")
            continue
        if "bufferView" in img:
            if not _in_range(img.get("bufferView"), buffer_views):
                errors.append(f"images[{i}] references missing bufferView {img.get('bufferView')!r}.")
        elif "uri" in img:
            uri = img.get("uri")
            if not isinstance(uri, str) or not uri:
                errors.append(f"images[{i}] has an invalid uri.")
            elif not _is_data_uri(uri) and root is not None:
                p, err = _safe_relative_file(root, uri)
                if err:
                    errors.append(f"images[{i}]: {err}")
                elif not p.is_file():
                    errors.append(f"images[{i}] references missing image file {uri!r}.")
        else:
            warnings.append(f"images[{i}] has neither uri nor bufferView (resolved by GLB BIN chunk or missing).")

    for i, tex in enumerate(textures):
        if isinstance(tex, dict) and "source" in tex:
            if not _in_range(tex.get("source"), images):
                errors.append(f"textures[{i}] references missing image {tex.get('source')!r}.")

    for i, mesh in enumerate(meshes):
        if not isinstance(mesh, dict):
            errors.append(f"meshes[{i}] is not an object.")
            continue
        prims = mesh.get("primitives") or []
        if not prims:
            warnings.append(f"meshes[{i}] has no primitives.")
        for j, prim in enumerate(prims):
            if not isinstance(prim, dict):
                errors.append(f"meshes[{i}].primitives[{j}] is not an object.")
                continue
            attrs = prim.get("attributes") or {}
            for semantic, ai in attrs.items():
                if not _in_range(ai, accessors):
                    errors.append(f"meshes[{i}].primitives[{j}] attribute {semantic} references missing accessor {ai!r}.")
            if prim.get("indices") is not None and not _in_range(prim.get("indices"), accessors):
                errors.append(f"meshes[{i}].primitives[{j}] indices reference missing accessor {prim.get('indices')!r}.")
            if prim.get("material") is not None and not _in_range(prim.get("material"), materials):
                errors.append(f"meshes[{i}].primitives[{j}] references missing material {prim.get('material')!r}.")

    triangles = 0
    vertices = 0
    for mesh in meshes:
        if not isinstance(mesh, dict):
            continue
        for prim in mesh.get("primitives") or []:
            if not isinstance(prim, dict):
                continue
            attrs = prim.get("attributes") or {}
            pos_i = attrs.get("POSITION")
            pos_count = None
            if _in_range(pos_i, accessors) and isinstance(accessors[pos_i], dict):
                c = accessors[pos_i].get("count")
                if isinstance(c, int) and not isinstance(c, bool) and c > 0:
                    vertices += c
                    pos_count = c
            ii = prim.get("indices")
            idx_count = None
            if _in_range(ii, accessors) and isinstance(accessors[ii], dict):
                c = accessors[ii].get("count")
                if isinstance(c, int) and not isinstance(c, bool):
                    idx_count = c
            n = idx_count if idx_count is not None else (pos_count or 0)
            mode = prim.get("mode", 4)
            if mode == 4:
                triangles += n // 3
            elif mode in (5, 6):
                triangles += max(0, n - 2)

    scene_index = doc.get("scene")
    if scenes:
        if scene_index is None:
            warnings.append("glTF has scenes but no default scene index.")
        elif not _in_range(scene_index, scenes):
            errors.append(f"scene index {scene_index!r} is out of range.")

    for i, node in enumerate(nodes):
        if not isinstance(node, dict):
            continue
        if node.get("mesh") is not None and not _in_range(node.get("mesh"), meshes):
            errors.append(f"nodes[{i}] references missing mesh {node.get('mesh')!r}.")
        if node.get("skin") is not None and not _in_range(node.get("skin"), skins):
            errors.append(f"nodes[{i}] references missing skin {node.get('skin')!r}.")
        for ci in node.get("children") or []:
            if not _in_range(ci, nodes):
                errors.append(f"nodes[{i}] references missing child node {ci!r}.")

    stats = {
        "generator": asset.get("generator"),
        "gltf_version": version,
        "meshes": len(meshes),
        "nodes": len(nodes),
        "materials": len(materials),
        "textures": len(textures),
        "images": len(images),
        "animations": len(animations),
        "skins": len(skins),
        "buffers": len(buffers),
        "triangles": triangles,
        "vertices": vertices,
        "extensions_used": list(doc.get("extensionsUsed") or []),
        "extensions_required": list(doc.get("extensionsRequired") or []),
    }
    if stats["extensions_required"]:
        warnings.append(
            "Requires glTF extensions: " + ", ".join(str(x) for x in stats["extensions_required"])
            + " (verify Blender/Unreal support)."
        )
    return stats, errors, warnings


def _validate_gltf_doc(doc: dict, root: Path | None, fmt: str, bin_len: int | None,
                       errors: list[str], warnings: list[str]) -> dict:
    stats, st_errors, st_warnings = _summarize_gltf(doc, root)
    errors.extend(st_errors)
    warnings.extend(st_warnings)

    buffers = doc.get("buffers") or []
    for i, buf in enumerate(buffers):
        if not isinstance(buf, dict):
            errors.append(f"buffers[{i}] is not an object.")
            continue
        blen = buf.get("byteLength")
        if not isinstance(blen, int) or isinstance(blen, bool) or blen < 0:
            errors.append(f"buffers[{i}] has an invalid byteLength {blen!r}.")
            blen = None
        uri = buf.get("uri")
        if uri is None:
            if fmt == "glb":
                if bin_len is None:
                    errors.append(f"buffers[{i}] has no uri but the GLB has no BIN chunk.")
                elif blen is not None and bin_len < blen:
                    errors.append(f"buffers[{i}] byteLength {blen} exceeds the GLB BIN chunk length {bin_len}.")
            else:
                errors.append(f"buffers[{i}] has no uri in a .gltf file.")
        elif _is_data_uri(uri):
            size = _data_uri_length(uri)
            if size is None:
                errors.append(f"buffers[{i}] has an invalid data URI.")
            elif blen is not None and size < blen:
                errors.append(f"buffers[{i}] data URI holds {size} bytes but byteLength is {blen}.")
        elif isinstance(uri, str):
            if root is None:
                errors.append(f"buffers[{i}] references external file {uri!r} but no package directory is available.")
            else:
                p, err = _safe_relative_file(root, uri)
                if err:
                    errors.append(f"buffers[{i}]: {err}")
                elif not p.is_file():
                    errors.append(f"buffers[{i}] references missing buffer file {uri!r}.")
                else:
                    if fmt == "glb":
                        warnings.append(f"GLB buffers[{i}] references external file {uri!r}; the GLB is not self-contained.")
                    actual = p.stat().st_size
                    if blen is not None and actual < blen:
                        errors.append(f"buffers[{i}] file {uri!r} is {actual} bytes but byteLength is {blen}.")
        else:
            errors.append(f"buffers[{i}] has an invalid uri.")
    return stats

def _read_glb(path: Path) -> tuple[dict | None, list[str], list[str], int | None]:
    errors: list[str] = []
    warnings: list[str] = []
    doc = None
    bin_len = None
    try:
        size = path.stat().st_size
        with open(path, "rb") as fh:
            header = fh.read(12)
            if len(header) < 12:
                return None, [f"GLB header is truncated ({len(header)} bytes; expected 12)."], warnings, None
            magic, version, length = struct.unpack("<4sII", header)
            if magic != b"glTF":
                errors.append(f"Bad GLB magic {magic!r} (expected b'glTF').")
            if version != 2:
                errors.append(f"Unsupported GLB container version {version} (expected 2).")
            if length != size:
                errors.append(f"GLB header length {length} does not match file size {size}.")
            chunk_hdr = fh.read(8)
            if len(chunk_hdr) < 8:
                errors.append("GLB is missing its JSON chunk.")
                return None, errors, warnings, None
            json_len, json_type = struct.unpack("<II", chunk_hdr)
            if json_type != 0x4E4F534A:
                errors.append(f"First GLB chunk is not JSON (type 0x{json_type:08X}).")
            json_bytes = fh.read(json_len)
            if len(json_bytes) < json_len:
                errors.append("GLB JSON chunk is truncated.")
            try:
                doc = json.loads(json_bytes.decode("utf-8-sig").rstrip("\x00 \t\r\n"))
                if not isinstance(doc, dict):
                    errors.append("GLB JSON chunk root is not an object.")
                    doc = None
            except Exception as exc:
                errors.append(f"GLB JSON chunk is not valid JSON: {exc}")
            rest_hdr = fh.read(8)
            if len(rest_hdr) == 8:
                b_len, b_type = struct.unpack("<II", rest_hdr)
                if b_type == 0x004E4942:
                    bin_len = b_len
                    available = size - fh.tell()
                    if b_len > available:
                        errors.append(f"GLB BIN chunk length {b_len} exceeds the remaining file size {available}.")
                else:
                    warnings.append(f"Unexpected GLB chunk type 0x{b_type:08X}.")
            elif len(rest_hdr) != 0:
                errors.append("GLB has a truncated chunk header after the JSON chunk.")
    except OSError as exc:
        return None, [f"Cannot read GLB: {exc}"], warnings, None
    return doc, errors, warnings, bin_len


def _iter_model_files(root: Path, exclude_names=()) -> tuple[list[Path], list[Path]]:
    root = Path(root).resolve()
    excluded = {n.lower() for n in exclude_names}
    gltfs: list[Path] = []
    glbs: list[Path] = []
    for p in sorted(root.rglob("*")):
        try:
            if not p.is_file():
                continue
            rel = p.relative_to(root)
        except (OSError, ValueError):
            continue
        if any(part.startswith(".") for part in rel.parts):
            continue
        if p.name.lower() in excluded:
            continue
        suffix = p.suffix.lower()
        if suffix == ".gltf":
            gltfs.append(p)
        elif suffix == ".glb":
            glbs.append(p)
    key = lambda p: (len(p.relative_to(root).parts), p.name.lower())
    gltfs.sort(key=key)
    glbs.sort(key=key)
    return gltfs, glbs


def pick_model_file(root: Path, exclude_names=("ATTRIBUTION.txt", "ATTRIBUTION.json", "sketchfab_manifest.json")) -> Path | None:
    gltfs, glbs = _iter_model_files(root, exclude_names)
    group = gltfs or glbs
    if not group:
        return None
    first = group[0]
    depth = len(first.relative_to(root.resolve()).parts)
    same_depth = [p for p in group if len(p.relative_to(root.resolve()).parts) == depth]
    if len(same_depth) > 1:
        names = ", ".join(str(p.relative_to(root.resolve())) for p in same_depth)
        raise CliError(
            f"Multiple candidate model files found at the same level: {names}. Pass --input <file> to choose one.",
            EXIT_CONFIG,
        )
    return first


def find_package_model_file(package_dir: Path) -> Path | None:
    """Prefer the model file recorded in ATTRIBUTION.json, then scan for .gltf/.glb."""
    package_dir = Path(package_dir).resolve()
    attr_path = package_dir / "ATTRIBUTION.json"
    if attr_path.is_file():
        try:
            attr = json.loads(attr_path.read_text(encoding="utf-8-sig"))
            rel = attr.get("model_file") if isinstance(attr, dict) else None
            if isinstance(rel, str) and rel:
                candidate = (package_dir / rel).resolve()
                try:
                    candidate.relative_to(package_dir)
                except ValueError:
                    candidate = None
                if candidate is not None and candidate.is_file() and candidate.suffix.lower() in (".gltf", ".glb"):
                    return candidate
        except Exception:
            pass
    return pick_model_file(package_dir)


def _list_files(root: Path, exclude_names=()) -> list[dict]:
    root = Path(root).resolve()
    excluded = {n.lower() for n in exclude_names}
    out = []
    for p in sorted(root.rglob("*")):
        if not p.is_file():
            continue
        try:
            rel = p.relative_to(root)
        except ValueError:
            continue
        if p.name.lower() in excluded:
            continue
        out.append({"path": rel.as_posix(), "bytes": p.stat().st_size})
    return out


def validate_gltf_package(package_dir: Path, model_path: Path | None = None,
                          exclude_names=("ATTRIBUTION.txt", "ATTRIBUTION.json", "sketchfab_manifest.json")) -> dict:
    """Validate a downloaded glTF/GLB package. Returns a JSON-serialisable result dict."""
    package_dir = Path(package_dir).resolve()
    errors: list[str] = []
    warnings: list[str] = []
    if model_path is None:
        try:
            model_path = pick_model_file(package_dir, exclude_names)
        except CliError as exc:
            model_path = None
            errors.append(str(exc))
        if model_path is None:
            if not errors:
                errors.append(f"No .gltf or .glb model file found in {package_dir}.")
            return {
                "ok": False, "format": None, "model_file": None, "stats": None,
                "errors": errors, "warnings": warnings,
                "files": _list_files(package_dir, exclude_names),
                "total_bytes": sum(f["bytes"] for f in _list_files(package_dir, exclude_names)),
            }
    model_path = Path(model_path).resolve()
    if not model_path.is_file():
        errors.append(f"Model file not found: {model_path}")
        files = _list_files(package_dir, exclude_names) if package_dir.is_dir() else []
        return {"ok": False, "format": None, "model_file": None, "stats": None,
                "errors": errors, "warnings": warnings, "files": files,
                "total_bytes": sum(f["bytes"] for f in files)}

    root = model_path.parent
    suffix = model_path.suffix.lower()
    doc = None
    bin_len = None
    fmt = None
    if suffix == ".gltf":
        fmt = "gltf"
        try:
            doc = json.loads(model_path.read_text(encoding="utf-8-sig"))
            if not isinstance(doc, dict):
                errors.append("glTF root is not a JSON object.")
                doc = None
        except Exception as exc:
            errors.append(f"Invalid glTF JSON in {model_path.name}: {exc}")
    elif suffix == ".glb":
        fmt = "glb"
        doc, glb_errors, glb_warnings, bin_len = _read_glb(model_path)
        errors.extend(glb_errors)
        warnings.extend(glb_warnings)
    else:
        errors.append(f"Unsupported model file extension {model_path.suffix!r} (expected .gltf or .glb).")

    stats = None
    if doc is not None:
        stats = _validate_gltf_doc(doc, root, fmt, bin_len, errors, warnings)

    try:
        rel_model = model_path.relative_to(package_dir).as_posix()
    except ValueError:
        rel_model = str(model_path)
    files = _list_files(root, exclude_names)
    return {
        "ok": len(errors) == 0,
        "format": fmt,
        "model_file": rel_model,
        "stats": stats,
        "errors": errors,
        "warnings": warnings,
        "files": files,
        "total_bytes": sum(f["bytes"] for f in files),
    }


# ---------------------------------------------------------------------------
# Command: search
# ---------------------------------------------------------------------------

SORT_MAP = {
    "relevance": "relevance",
    "likes": "-likeCount",
    "views": "-viewCount",
    "recent": "-publishedAt",
    "faces": "-faceCount",
    "vertices": "-vertexCount",
}


def cmd_search(args) -> int:
    licenses = combine_license_filters(args.license)
    sort_by = SORT_MAP[args.sort]
    count = max(1, min(int(args.count), 24))
    if len(licenses) > 1 and args.cursor:
        raise CliError("--cursor can only be combined with a single --license filter (or none).", EXIT_CONFIG)

    def fetch(license_slug: str | None):
        params = {
            "type": "models",
            "downloadable": None if args.include_non_downloadable else "true",
            "count": count,
            "sort_by": sort_by,
        }
        if args.query:
            params["q"] = args.query
        if license_slug:
            params["license"] = license_slug
        if args.cursor:
            params["cursor"] = args.cursor
        if args.animated:
            params["animated"] = "true" if args.animated == "yes" else "false"
        if args.rigged:
            params["rigged"] = "true"
        if args.tags:
            params["tags"] = args.tags
        return api_get_json("/search", params=params, timeout=args.timeout, what="/search")

    raws: list[dict] = []
    next_url = None
    if licenses:
        for slug in licenses:
            data = fetch(slug)
            raws.extend(data.get("results") or [])
            if len(licenses) == 1:
                next_url = data.get("next")
    else:
        data = fetch(None)
        raws = data.get("results") or []
        next_url = data.get("next")

    models: list[dict] = []
    seen: set[str] = set()
    for raw in raws:
        if not isinstance(raw, dict):
            continue
        uid = raw.get("uid")
        if not uid or uid in seen:
            continue
        seen.add(uid)
        models.append(normalize_model(raw))

    if args.min_faces is not None:
        models = [m for m in models if isinstance(m.get("faces"), int) and m["faces"] >= args.min_faces]
    if args.max_faces is not None:
        models = [m for m in models if isinstance(m.get("faces"), int) and m["faces"] <= args.max_faces]
    if args.max_vertices is not None:
        models = [m for m in models if isinstance(m.get("vertices"), int) and m["vertices"] <= args.max_vertices]

    next_cursor = None
    if next_url:
        qs = urllib.parse.parse_qs(urllib.parse.urlsplit(next_url).query)
        next_cursor = (qs.get("cursor") or [None])[0]

    payload = {
        "ok": True,
        "command": "search",
        "query": args.query,
        "licenses": licenses or ["any"],
        "sort_by": sort_by,
        "downloadable_only": not args.include_non_downloadable,
        "count": len(models),
        "next_cursor": next_cursor,
        "next_url": next_url if next_cursor else None,
        "results": models,
    }
    if args.json:
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return EXIT_OK

    if not models:
        print("No models matched the search filters.")
    else:
        headers = ["UID", "TITLE", "AUTHOR", "LICENSE", "FACES", "VERTS", "ANIM", "VIEWER URL"]
        rows = []
        for m in models:
            rows.append([
                m.get("uid") or "-",
                _truncate(m.get("title"), 38),
                _truncate(m.get("author"), 18),
                _truncate(m.get("license_label") or m.get("license"), 24),
                _fmt_int(m.get("faces")),
                _fmt_int(m.get("vertices")),
                _fmt_int(m.get("animations")),
                m.get("viewer_url") or "-",
            ])
        _print_table(headers, rows, right_align={4, 5, 6})

    filters = [f"query={args.query!r}" if args.query else "query=<none>",
               f"license={','.join(licenses) if licenses else 'any'}",
               "downloadable only" if not args.include_non_downloadable else "including non-downloadable"]
    print()
    print(f"{len(models)} model(s) | " + " | ".join(filters) + f" | sort={args.sort}")
    if args.json is False and len(licenses) > 1:
        print("Note: multiple licenses were queried separately and merged; pagination is only available with one license filter.")
    if next_cursor:
        print(f"Next page: --cursor {next_cursor}")
    return EXIT_OK


# ---------------------------------------------------------------------------
# Command: inspect
# ---------------------------------------------------------------------------

def cmd_inspect(args) -> int:
    uid = validate_uid(args.uid)
    data = api_get_json(f"/models/{uid}", params={"include": "user"}, timeout=args.timeout, what=f"/models/{uid}")
    if not isinstance(data, dict):
        raise CliError(f"Unexpected metadata response for model {uid}.", EXIT_ERROR)
    model = normalize_model(data)
    images = ((data.get("thumbnails") or {}).get("images") or [])
    model["thumbnails"] = [img.get("url") for img in images if isinstance(img, dict) and img.get("url")]
    policy = license_policy(model.get("license"))
    attribution_text = build_attribution_text(model)
    credits_md = build_credits_markdown(model)

    payload = {
        "ok": True,
        "command": "inspect",
        "model": model,
        "policy": policy,
        "attribution_text": attribution_text,
        "credits_markdown": credits_md,
    }
    if args.json:
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return EXIT_OK

    print("Sketchfab model")
    print(f"  Title:        {model.get('title') or '-'}")
    print(f"  UID:          {model.get('uid')}")
    print(f"  Author:       {_author_label(model)}")
    print(f"  Profile:      {model.get('author_url') or '-'}")
    print(f"  Viewer:       {model.get('viewer_url') or '-'}")
    print(f"  License:      {model.get('license_label') or 'Unknown'} [{model.get('license') or '?'}]")
    print(f"  License URL:  {model.get('license_url') or '-'}")
    print(f"  Requirements: {model.get('license_requirements') or '-'}")
    print(f"  Policy:       {policy['level']} - {policy['note']}")
    print(f"  Downloadable: {'yes' if model.get('downloadable') else 'no'}")
    if model.get("downloadable") is False:
        print("  WARNING: the author has not enabled downloads for this model; 'download' will refuse it.")
    extra = []
    if model.get("materials") is not None:
        extra.append(f"materials={model.get('materials')}")
    if model.get("textures") is not None:
        extra.append(f"textures={model.get('textures')}")
    if model.get("likes") is not None:
        extra.append(f"likes={model.get('likes'):,}")
    if model.get("published_at"):
        extra.append(f"published={model.get('published_at')}")
    print(f"  Geometry:     {_fmt_int(model.get('faces'))} faces / {_fmt_int(model.get('vertices'))} vertices / "
          f"{_fmt_int(model.get('animations'))} animations" + (f" ({', '.join(extra)})" if extra else ""))
    print(f"  Thumbnail:    {model.get('thumbnail') or '-'}")
    others = [u for u in model.get("thumbnails", []) if u != model.get("thumbnail")]
    if others:
        print(f"  More thumbs:  {len(others)} more thumbnail URL(s) in --json output")
    if model.get("tags"):
        print(f"  Tags:         {', '.join(model['tags'][:20])}")
    print("  Description:")
    desc = (model.get("description") or "").strip()
    if len(desc) > 3000:
        desc = desc[:3000] + "\n... (truncated; full text in --json output)"
    print(_wrap(desc, 100, "    "))
    print("  Attribution:")
    print(f"    {attribution_text}")
    print("  Credits markdown:")
    print(f"    {credits_md}")
    print()
    print(f"Next: sketchfab.ps1 download {uid} --out Saved/Sketchfab/{uid}")
    return EXIT_OK


# ---------------------------------------------------------------------------
# Command: download
# ---------------------------------------------------------------------------

def _check_safe_target(target: Path) -> Path:
    resolved = target.resolve()
    anchors = {Path(resolved.anchor), Path.home().resolve(), REPO_ROOT.resolve()}
    try:
        anchors.add(Path.cwd().resolve())
    except Exception:
        pass
    if resolved in anchors or len(resolved.parts) < 3:
        raise CliError(f"Refusing to use unsafe target directory: {resolved}", EXIT_CONFIG)
    return resolved


def _guess_archive_kind(archive_path: Path, fmt: str) -> str:
    with open(archive_path, "rb") as fh:
        magic = fh.read(8)
    if magic.startswith(b"PK\x03\x04") or magic.startswith(b"PK\x05\x06"):
        return "zip"
    if magic[:4] == b"glTF":
        return "glb"
    return "gltf"


def _make_staging_dir(parent: Path, name: str) -> Path:
    """Create a staging directory with normal permissions (not tempfile.mkdtemp's restricted ACL)."""
    parent.mkdir(parents=True, exist_ok=True)
    for _ in range(16):
        candidate = parent / f".{name}.staging-{os.getpid()}-{uuid.uuid4().hex[:8]}"
        try:
            candidate.mkdir()
            return candidate
        except FileExistsError:
            continue
    raise CliError(f"Could not create a staging directory next to {parent}.", EXIT_ERROR)


def render_attribution_txt(attr: dict) -> str:
    lic = attr.get("license") or {}
    author = attr.get("author") or {}
    gltf = attr.get("gltf") or {}
    stats = gltf.get("stats") or {}
    package = attr.get("package") or {}
    policy = lic.get("policy") or {}
    lines = [
        "ATTRIBUTION - Sketchfab model",
        "=============================",
        f"Title:          {attr.get('title')}",
        f"Author:         {author.get('display_name') or author.get('username') or 'Unknown'}"
        + (f" (@{author.get('username')})" if author.get("username") else ""),
        f"Author profile: {author.get('profile_url') or '-'}",
        f"Model URL:      {attr.get('model_url') or '-'}",
        f"Model UID:      {attr.get('uid')}",
        f"License:        {lic.get('label') or 'Unknown'} (slug: {lic.get('slug') or 'unknown'})",
        f"License URL:    {lic.get('url') or '-'}",
        f"Requirements:   {lic.get('requirements') or '-'}",
        f"Policy:         {policy.get('level') or 'UNKNOWN'} - {policy.get('note') or ''}",
        f"Downloaded:     {attr.get('downloaded_at')} (UTC) from Sketchfab",
        f"Format:         {attr.get('download_format')} (archive {_fmt_bytes(attr.get('archive_bytes'))})",
        f"Model file:     {attr.get('model_file')}",
        f"Package:        {len(package.get('files') or [])} file(s), {_fmt_bytes(package.get('total_bytes'))} (plus ATTRIBUTION.txt/ATTRIBUTION.json)",
    ]
    if stats:
        lines += [
            "glTF check:     OK",
            f"  generator:    {stats.get('generator') or '-'}",
            f"  meshes:       {stats.get('meshes')}  triangles: {_fmt_int(stats.get('triangles'))}  vertices: {_fmt_int(stats.get('vertices'))}",
            f"  materials:    {stats.get('materials')}  textures: {stats.get('textures')}  images: {stats.get('images')}",
            f"  animations:   {stats.get('animations')}  skins: {stats.get('skins')}",
        ]
    lines += [
        "",
        "Attribution text",
        "----------------",
        attr.get("attribution_text") or "",
        "",
        "Credits markdown (for CREDITS.md when this model is adopted)",
        "-----------------------------------------------------------",
        attr.get("credits_markdown") or "",
        "",
        "Keep this file with any copy, conversion or derivative of the model.",
        "Generated automatically by Tools/Sketchfab/sketchfab.py.",
        "",
    ]
    return "\n".join(lines)


def cmd_download(args) -> int:
    uid = validate_uid(args.uid)
    fmt = args.format
    token, token_source = load_token(args.token_file)
    allowed = None if args.accept_any_license else set(normalize_licenses(args.allowed_licenses))
    if not args.accept_any_license and not allowed:
        raise CliError("--allowed-licenses resolved to 'any', which would bypass the license gate. Use --accept-any-license explicitly.", EXIT_CONFIG)

    model_raw = api_get_json(f"/models/{uid}", token=token, params={"include": "user"},
                             timeout=args.timeout, what=f"/models/{uid}")
    if not isinstance(model_raw, dict):
        raise CliError(f"Unexpected metadata response for model {uid}.", EXIT_ERROR)
    model = normalize_model(model_raw)
    slug = model.get("license") or ""
    policy = license_policy(slug)

    if model.get("downloadable") is False:
        raise CliError(
            f"Model '{model.get('title')}' ({uid}) is not downloadable on Sketchfab (isDownloadable=false). "
            f"The author has not enabled downloads; choose a different model. Model page: {model.get('viewer_url')}",
            EXIT_NOT_ALLOWED,
        )
    if allowed is not None and slug not in allowed:
        raise CliError(
            f"License gate: '{model.get('title')}' ({uid}) uses {model.get('license_label') or 'an unknown license'} "
            f"[{slug or 'unknown'}], which is not in the allowed list [{', '.join(sorted(allowed))}]. "
            f"Policy: {policy['level']} - {policy['note']} "
            "If this use is approved, pass --allowed-licenses with the extra slug or --accept-any-license.",
            EXIT_NOT_ALLOWED,
        )

    target = Path(args.out).expanduser() if args.out else (REPO_ROOT / "Saved" / "Sketchfab" / uid)
    target = _check_safe_target(target)
    if target.exists():
        if target.is_file():
            if not args.force:
                raise CliError(f"Target {target} exists and is a file. Pass --force to replace it.", EXIT_CONFIG)
        elif any(target.iterdir()) and not args.force:
            raise CliError(
                f"Target directory {target} already exists and is not empty. Pass --force to replace it.", EXIT_CONFIG,
            )
    try:
        target.parent.mkdir(parents=True, exist_ok=True)
    except OSError as exc:
        raise CliError(f"Cannot create target parent directory {target.parent}: {exc}", EXIT_ERROR)

    download_info = api_get_json(f"/models/{uid}/download", token=token, timeout=args.timeout,
                                 what=f"/models/{uid}/download")
    if not isinstance(download_info, dict):
        raise CliError(f"Unexpected download response for model {uid}.", EXIT_ERROR)
    entry = download_info.get(fmt)
    if not isinstance(entry, dict) or not entry.get("url"):
        available = sorted(k for k, v in download_info.items() if isinstance(v, dict) and v.get("url"))
        hint = f" Available formats for this model: {', '.join(available)}." if available else " No formats were returned."
        if fmt == "gltf" and "glb" in available:
            hint += " Re-run with --format glb to download the GLB instead (the Blender importer accepts it)."
        raise CliError(f"Sketchfab did not return a '{fmt}' download for model {uid}.{hint}", EXIT_ERROR)
    archive_url = entry["url"]
    expected_size = entry.get("size") if isinstance(entry.get("size"), int) else None

    if not args.json:
        print(f"Token:      loaded from {token_source}")
        print(f"Model:      {model.get('title')} ({uid})")
        print(f"Author:     {_author_label(model)}")
        print(f"License:    {model.get('license_label')} [{slug}] - policy {policy['level']}")
        print(f"Download:   '{fmt}' format" + (f" (~{_fmt_bytes(expected_size)})" if expected_size else ""))

    stage: Path | None = None
    try:
        # Keep temporary data next to the target (inside the worktree) so it
        # stays in the workspace sandbox and is removed on any failure.
        stage = _make_staging_dir(target.parent, target.name)
        archive_path = stage / ".sketchfab-download.bin"
        nbytes = download_url_to_file(archive_url, token, archive_path, timeout=args.download_timeout,
                                      what=f"'{fmt}' archive for model {uid}")
        if nbytes == 0:
            raise CliError(f"Downloaded archive for model {uid} is empty.", EXIT_ERROR)
        if expected_size and nbytes != expected_size:
            print(f"Warning: downloaded {nbytes} bytes but Sketchfab reported {expected_size}.", file=sys.stderr)

        kind = _guess_archive_kind(archive_path, fmt)
        kept_archive = None
        if kind == "zip":
            safe_extract_zip(archive_path, stage)
            if args.keep_archive:
                kept_archive = stage / f"download-{fmt}.zip"
                shutil.copyfile(archive_path, kept_archive)
        elif kind == "glb":
            shutil.copyfile(archive_path, stage / "model.glb")
        else:
            shutil.copyfile(archive_path, stage / (f"model.{fmt}" if fmt in ("gltf", "glb") else "model.bin"))
        archive_path.unlink()

        validation = validate_gltf_package(stage)
        if not validation["ok"]:
            raise PackageError(
                "Downloaded package failed glTF validation:\n  - " + "\n  - ".join(validation["errors"])
            )

        downloaded_at = _utc_now()
        attribution_text = build_attribution_text(model)
        credits_md = build_credits_markdown(model)
        attr = {
            "schema": "unrealtour.sketchfab.attribution/1",
            "tool": TOOL_NAME,
            "tool_version": TOOL_VERSION,
            "uid": uid,
            "title": model.get("title"),
            "author": {
                "username": model.get("author"),
                "display_name": model.get("author_display_name"),
                "profile_url": model.get("author_url"),
            },
            "model_url": model.get("viewer_url"),
            "license": {
                "slug": slug or None,
                "label": model.get("license_label"),
                "url": model.get("license_url"),
                "requirements": model.get("license_requirements"),
                "policy": policy,
            },
            "downloaded_at": downloaded_at,
            "source": "Sketchfab",
            "source_api": f"{API_BASE}/models/{uid}",
            "download_format": fmt,
            "archive_bytes": nbytes,
            "archive_kept_as": kept_archive.name if kept_archive else None,
            "model_file": validation["model_file"],
            "gltf": {
                "format": validation["format"],
                "stats": validation["stats"],
                "warnings": validation["warnings"],
            },
            "package": {
                "files": validation["files"],
                "total_bytes": validation["total_bytes"],
                "attribution_files": ["ATTRIBUTION.txt", "ATTRIBUTION.json"],
            },
            "attribution_text": attribution_text,
            "credits_markdown": credits_md,
        }
        (stage / "ATTRIBUTION.json").write_text(
            json.dumps(attr, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        (stage / "ATTRIBUTION.txt").write_text(render_attribution_txt(attr), encoding="utf-8")

        if target.exists():
            if target.is_dir():
                shutil.rmtree(target)
            else:
                target.unlink()
        os.replace(stage, target)
        stage = None
    finally:
        if stage is not None and stage.exists():
            shutil.rmtree(stage, ignore_errors=True)

    stats = validation["stats"] or {}
    summary = {
        "ok": True,
        "command": "download",
        "target": str(target),
        "model_file": validation["model_file"],
        "model_path": str(target / validation["model_file"]),
        "attribution_txt": str(target / "ATTRIBUTION.txt"),
        "attribution_json": str(target / "ATTRIBUTION.json"),
        "model": model,
        "license_policy": policy,
        "archive": {"format": fmt, "bytes": nbytes, "kept": bool(args.keep_archive)},
        "validation": validation,
        "attribution_text": attribution_text,
        "credits_markdown": credits_md,
    }
    if args.json:
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return EXIT_OK

    print()
    print(f"Downloaded '{model.get('title')}' by {_author_label(model)}")
    print(f"  UID:         {uid}")
    print(f"  License:     {model.get('license_label')} [{slug}] - {policy['level']}")
    print(f"  Model URL:   {model.get('viewer_url')}")
    print(f"  Archive:     {fmt}, {_fmt_bytes(nbytes)}")
    print(f"  Target:      {target}")
    print(f"  Model file:  {target / validation['model_file']}")
    print(f"  Files:       {len(validation['files'])} model file(s), {_fmt_bytes(validation['total_bytes'])}, plus ATTRIBUTION.txt/json")
    print(f"  glTF check:  OK - {stats.get('meshes', 0)} mesh(es), {stats.get('materials', 0)} material(s), "
          f"{stats.get('textures', 0)} texture(s), {_fmt_int(stats.get('triangles'))} triangles, "
          f"{_fmt_int(stats.get('vertices'))} vertices, {stats.get('animations', 0)} animation(s)")
    if validation["warnings"]:
        for warning in validation["warnings"]:
            print(f"  Warning:     {warning}")
    print(f"  Attribution: {target / 'ATTRIBUTION.txt'}")
    print(f"  Credit:      {attribution_text}")
    print()
    print("Next (import into a fresh .blend with headless Blender 5.3):")
    print(f'  Tools/Sketchfab/sketchfab.ps1 import "{target}"')
    return EXIT_OK


# ---------------------------------------------------------------------------
# Command: import (headless Blender)
# ---------------------------------------------------------------------------

def resolve_blender(explicit: str | None = None) -> Path:
    if explicit:
        p = Path(explicit).expanduser()
        if p.is_file():
            return p.resolve()
        raise CliError(f"Blender executable not found at --blender path: {explicit}", EXIT_CONFIG)
    for env_name in ("SKETCHFAB_BLENDER", "BLENDER"):
        env_value = os.environ.get(env_name, "").strip()
        if env_value:
            p = Path(env_value).expanduser()
            if p.is_file():
                return p.resolve()
            raise CliError(f"Blender executable from {env_name} not found: {env_value}", EXIT_CONFIG)
    if DEFAULT_BLENDER.is_file():
        return DEFAULT_BLENDER.resolve()
    base = Path(r"C:\Program Files\Blender Foundation")
    found = sorted(base.glob("Blender*/blender.exe"), key=lambda p: p.parent.name) if base.is_dir() else []
    if found:
        return found[-1].resolve()
    raise CliError(
        "Blender executable not found. Pass --blender <path>, set SKETCHFAB_BLENDER, or install Blender 5.3 at "
        f"{DEFAULT_BLENDER}.",
        EXIT_CONFIG,
    )


def _format_import_summary(report: dict) -> str:
    stats = report.get("stats") or {}
    bounds = report.get("bounds") or {}
    blender = report.get("blender") or {}
    lines = []
    lines.append(f"Blender {blender.get('version') or '?'} headless glTF import: OK")
    lines.append(f"  Input:        {report.get('input')}")
    blend = report.get("blend") or {}
    lines.append(f"  Blend:        {blend.get('path')} ({_fmt_bytes(blend.get('bytes'))})")
    lines.append(
        f"  Objects:      {stats.get('objects_total', 0)} total ({stats.get('mesh_objects', 0)} mesh, "
        f"{stats.get('empty_objects', 0)} empty, {stats.get('armature_objects', 0)} armature, "
        f"{stats.get('light_objects', 0)} light, {stats.get('camera_objects', 0)} camera)"
    )
    lines.append(
        f"  Geometry:     {_fmt_int(stats.get('triangles'))} triangles, {_fmt_int(stats.get('vertices'))} vertices, "
        f"{_fmt_int(stats.get('polygons'))} polygons, {stats.get('mesh_objects', 0)} mesh object(s)"
    )
    lines.append(
        f"  Materials:    {stats.get('materials', 0)} used ({', '.join(stats.get('material_names') or []) or '-'})"
    )
    lines.append(
        f"  Textures:     {stats.get('images', 0)} image(s), {stats.get('image_texture_nodes', 0)} image texture node(s), "
        f"{stats.get('images_missing', 0)} missing, {stats.get('images_packed', 0)} packed"
    )
    lines.append(
        f"  Animations:   {stats.get('actions', 0)} action(s), {stats.get('armatures', 0)} armature(s), "
        f"{stats.get('bones', 0)} bone(s)"
    )
    dims = bounds.get("dimensions") or [0, 0, 0]
    lines.append(
        f"  Bounds (m):   X={dims[0]:.3f}  Y={dims[1]:.3f}  Z={dims[2]:.3f}  (Blender Z-up; Unreal is cm: "
        f"{dims[0] * 100:.1f} x {dims[1] * 100:.1f} x {dims[2] * 100:.1f} cm)"
    )
    lines.append(f"  Bounds min:   [{bounds.get('min', [0, 0, 0])[0]:.3f}, {bounds.get('min', [0, 0, 0])[1]:.3f}, {bounds.get('min', [0, 0, 0])[2]:.3f}]")
    lines.append(f"  Bounds max:   [{bounds.get('max', [0, 0, 0])[0]:.3f}, {bounds.get('max', [0, 0, 0])[1]:.3f}, {bounds.get('max', [0, 0, 0])[2]:.3f}]")
    exports = report.get("exports") or {}
    if exports:
        for fmt_name in ("glb", "fbx", "obj"):
            if fmt_name in exports and exports[fmt_name]:
                e = exports[fmt_name]
                lines.append(f"  Export {fmt_name.upper():<5} {e.get('path')} ({_fmt_bytes(e.get('bytes'))})")
    for warning in report.get("warnings") or []:
        lines.append(f"  Warning:      {warning}")
    lines.append(f"  Report:       {report.get('report_path')}")
    return "\n".join(lines)


def cmd_import(args) -> int:
    target = Path(args.target).expanduser().resolve()
    if not target.exists():
        raise CliError(f"Import target not found: {target}", EXIT_CONFIG)
    if target.is_dir():
        package_dir = target
        try:
            model_path = find_package_model_file(package_dir)
        except CliError as exc:
            raise CliError(str(exc), EXIT_CONFIG)
        if model_path is None:
            raise CliError(
                f"No .gltf or .glb model file found in {package_dir}. Run the download command first or pass a model file.",
                EXIT_CONFIG,
            )
        blend_default = package_dir / "model.blend"
    else:
        model_path = target
        package_dir = target.parent
        blend_default = package_dir / (target.stem + ".blend")

    if args.input:
        mp = Path(args.input).expanduser()
        if not mp.is_absolute():
            mp = package_dir / mp
        mp = mp.resolve()
        if not mp.is_file():
            raise CliError(f"Model file from --input not found: {mp}", EXIT_CONFIG)
        model_path = mp
    if model_path.suffix.lower() not in (".gltf", ".glb"):
        raise CliError(f"Unsupported model file {model_path} (expected .gltf or .glb).", EXIT_CONFIG)

    blender = resolve_blender(args.blender)
    if not BLENDER_IMPORT_SCRIPT.is_file():
        raise CliError(f"Blender import script is missing: {BLENDER_IMPORT_SCRIPT}", EXIT_ERROR)

    blend_path = Path(args.blend).expanduser().resolve() if args.blend else blend_default.resolve()
    report_path = Path(args.report).expanduser().resolve() if args.report else blend_path.with_suffix(".import-report.json")
    export_paths: dict[str, Path] = {}
    for fmt_name in ("glb", "fbx", "obj"):
        val = getattr(args, fmt_name)
        if val:
            p = Path(val).expanduser().resolve()
            if p == model_path:
                raise CliError(f"--{fmt_name} path is the same as the input model file: {p}", EXIT_CONFIG)
            export_paths[fmt_name] = p

    existing = [p for p in [blend_path, report_path, *export_paths.values()] if p.exists()]
    if existing and not args.force:
        raise CliError(
            "Refusing to overwrite existing file(s): " + ", ".join(str(p) for p in existing)
            + ". Pass --force or choose different output paths.", EXIT_CONFIG,
        )
    for p in [blend_path, report_path, *export_paths.values()]:
        try:
            p.parent.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            raise CliError(f"Cannot create output directory {p.parent}: {exc}", EXIT_ERROR)
    if report_path.exists():
        try:
            report_path.unlink()
        except OSError as exc:
            raise CliError(f"Cannot remove stale report {report_path}: {exc}", EXIT_ERROR)

    cmd = [
        str(blender), "--background", "--factory-startup", "--python-exit-code", "1",
        "--python", str(BLENDER_IMPORT_SCRIPT), "--",
        "--input", str(model_path), "--blend", str(blend_path), "--report", str(report_path),
    ]
    if args.pack:
        cmd.append("--pack")
    for fmt_name, p in export_paths.items():
        cmd += [f"--{fmt_name}", str(p)]

    if not args.json:
        print(f"Running Blender: {blender}")
        print(f"  Input:  {model_path}")
        print(f"  Blend:  {blend_path}")
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace",
                              timeout=args.timeout)
    except subprocess.TimeoutExpired:
        raise CliError(f"Blender import timed out after {args.timeout} seconds. No process was left running by this tool.", EXIT_ERROR)
    except OSError as exc:
        raise CliError(f"Failed to launch Blender ({blender}): {exc}", EXIT_ERROR)

    report = None
    if report_path.is_file():
        try:
            report = json.loads(report_path.read_text(encoding="utf-8"))
        except Exception as exc:
            report = None
            blender_error = f"Blender wrote an unreadable report: {exc}"
    else:
        blender_error = "Blender did not write a report file."

    if proc.returncode != 0 or not isinstance(report, dict) or not report.get("ok"):
        if report is None:
            message = f"Blender import failed (exit code {proc.returncode}): {blender_error}"
        else:
            message = f"Blender import failed (exit code {proc.returncode}): {report.get('error') or 'unknown error'}"
        output = "\n".join(x for x in [(proc.stdout or "").strip(), (proc.stderr or "").strip()] if x)
        if output:
            tail = "\n".join(output.splitlines()[-60:])
            print("--- Blender output (tail) ---", file=sys.stderr)
            print(tail, file=sys.stderr)
            print("--- end Blender output ---", file=sys.stderr)
        raise CliError(message, EXIT_ERROR)

    report["command"] = "import"
    report["report_path"] = str(report_path)
    if args.json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
        return EXIT_OK
    if args.verbose:
        output = "\n".join(x for x in [(proc.stdout or "").strip(), (proc.stderr or "").strip()] if x)
        if output:
            print(output)
    print(_format_import_summary(report))
    return EXIT_OK


# ---------------------------------------------------------------------------
# Command: doctor
# ---------------------------------------------------------------------------

def cmd_doctor(args) -> int:
    info: dict = {
        "command": "doctor",
        "tool": f"{TOOL_NAME} {TOOL_VERSION}",
        "python": sys.version.split()[0],
        "python_executable": sys.executable,
    }
    try:
        token, source = load_token(None)
        token_info: dict = {"present": True, "source": source, "valid": False}
        try:
            me = api_get_json("/me", token=token, timeout=args.timeout, what="/me")
            token_info["valid"] = True
            token_info["username"] = me.get("username")
            token_info["display_name"] = me.get("displayName")
        except CliError as exc:
            token_info["error"] = redact(str(exc))
        info["token"] = token_info
    except CliError as exc:
        info["token"] = {"present": False, "valid": False, "error": str(exc)}

    try:
        blender = resolve_blender(args.blender)
        proc = subprocess.run([str(blender), "--version"], capture_output=True, text=True,
                              encoding="utf-8", errors="replace", timeout=60)
        first_line = (proc.stdout or "").strip().splitlines()[0] if (proc.stdout or "").strip() else ""
        info["blender"] = {"ok": proc.returncode == 0, "path": str(blender), "version": first_line}
    except Exception as exc:
        info["blender"] = {"ok": False, "error": str(exc)}

    info["ok"] = bool(info["token"].get("valid")) and bool(info["blender"].get("ok"))
    if args.json:
        print(json.dumps(info, indent=2, ensure_ascii=False))
    else:
        tok = info["token"]
        if tok.get("valid"):
            print(f"Token:   OK - {tok.get('display_name') or tok.get('username')} (@{tok.get('username')}), source: {tok.get('source')}")
        elif tok.get("present"):
            print(f"Token:   INVALID - {tok.get('error')}")
        else:
            print(f"Token:   MISSING - {tok.get('error')}")
        bl = info["blender"]
        if bl.get("ok"):
            print(f"Blender: OK - {bl.get('version')} at {bl.get('path')}")
        else:
            print(f"Blender: FAIL - {bl.get('error')}")
        print(f"Python:  {info['python']} ({info['python_executable']})")
        print("Doctor:  " + ("OK" if info["ok"] else "PROBLEMS FOUND"))
    return EXIT_OK if info["ok"] else EXIT_ERROR


# ---------------------------------------------------------------------------
# Argument parser and entry point
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="sketchfab",
        description="Search, inspect, download and Blender-import Sketchfab models for UnrealTour.",
        epilog="Exit codes: 0 ok, 1 error/validation, 2 usage/config, 3 not downloadable/forbidden/license gate, "
               "4 authentication (HTTP 401), 5 not found (HTTP 404).",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {TOOL_VERSION}")
    sub = parser.add_subparsers(dest="command", required=True)

    s = sub.add_parser("search", help="Search downloadable Sketchfab models")
    s.add_argument("--query", "-q", help="Search text, e.g. 'racing kart'")
    s.add_argument("--license", "-l", action="append",
                   help="License filter: cc0, by, by-sa, by-nc, ... (aliases cc-by, cc-by-sa, ...), "
                        "repeatable or comma-separated for several, or 'any'")
    s.add_argument("--sort", choices=list(SORT_MAP.keys()), default="relevance")
    s.add_argument("--count", "-n", type=int, default=12, help="Results per license (1-24, default 12)")
    s.add_argument("--cursor", help="Pagination cursor printed by a previous search")
    s.add_argument("--animated", choices=["yes", "no"], help="Only animated or only static models")
    s.add_argument("--rigged", action="store_true", help="Only rigged models")
    s.add_argument("--tags", help="Comma-separated tags to require")
    s.add_argument("--include-non-downloadable", action="store_true", help="Include models that cannot be downloaded")
    s.add_argument("--min-faces", type=int, help="Client-side filter: minimum face count")
    s.add_argument("--max-faces", type=int, help="Client-side filter: maximum face count")
    s.add_argument("--max-vertices", type=int, help="Client-side filter: maximum vertex count")
    s.add_argument("--json", action="store_true", help="Machine-readable JSON output")
    s.add_argument("--timeout", type=float, default=30.0, help="API timeout in seconds (default 30)")
    s.set_defaults(func=cmd_search)

    s = sub.add_parser("inspect", help="Show metadata and attribution for a model UID")
    s.add_argument("uid", help="Sketchfab model UID (32 hex characters)")
    s.add_argument("--json", action="store_true", help="Machine-readable JSON output")
    s.add_argument("--timeout", type=float, default=30.0)
    s.set_defaults(func=cmd_inspect)

    s = sub.add_parser("download", help="Download a model's glTF/GLB archive with attribution files")
    s.add_argument("uid", help="Sketchfab model UID (32 hex characters)")
    s.add_argument("--out", "-o", help="Target directory (default: <repo>/Saved/Sketchfab/<uid>)")
    s.add_argument("--format", choices=["gltf", "glb"], default="gltf",
                   help="Download format (default gltf archive; glb is a fallback)")
    s.add_argument("--force", action="store_true", help="Replace an existing non-empty target directory")
    s.add_argument("--keep-archive", action="store_true", help="Keep the downloaded ZIP as download-<fmt>.zip")
    s.add_argument("--allowed-licenses", default=DEFAULT_ALLOWED_LICENSES,
                   help=f"Comma-separated licenses permitted to download (default: {DEFAULT_ALLOWED_LICENSES})")
    s.add_argument("--accept-any-license", action="store_true",
                   help="Bypass the license gate (you are responsible for license compliance)")
    s.add_argument("--token-file", help="Token file path (default: SKETCHFAB_API_TOKEN env, then "
                                        f"{DEFAULT_TOKEN_FILE})")
    s.add_argument("--json", action="store_true", help="Machine-readable JSON output")
    s.add_argument("--timeout", type=float, default=30.0, help="API timeout in seconds")
    s.add_argument("--download-timeout", type=float, default=180.0, help="Archive download timeout in seconds")
    s.set_defaults(func=cmd_download)

    s = sub.add_parser("import", help="Import a downloaded glTF/GLB into a fresh .blend with headless Blender")
    s.add_argument("target", help="Download directory or a .gltf/.glb file")
    s.add_argument("--input", help="Explicit model file inside the download directory")
    s.add_argument("--blend", help="Output .blend path (default: <dir>/model.blend)")
    s.add_argument("--glb", help="Also export a .glb to this path")
    s.add_argument("--fbx", help="Also export an .fbx to this path")
    s.add_argument("--obj", help="Also export an .obj to this path")
    s.add_argument("--pack", action="store_true", help="Pack textures into the .blend")
    s.add_argument("--blender", help=f"Blender executable (default: SKETCHFAB_BLENDER or {DEFAULT_BLENDER})")
    s.add_argument("--report", help="JSON report path (default: <blend>.import-report.json)")
    s.add_argument("--force", action="store_true", help="Overwrite existing blend/report/export files")
    s.add_argument("--json", action="store_true", help="Machine-readable JSON output")
    s.add_argument("--verbose", action="store_true", help="Print full Blender output on success")
    s.add_argument("--timeout", type=float, default=900.0, help="Blender process timeout in seconds (default 900)")
    s.set_defaults(func=cmd_import)

    s = sub.add_parser("doctor", help="Check token, network and Blender availability")
    s.add_argument("--blender", help="Blender executable")
    s.add_argument("--json", action="store_true")
    s.add_argument("--timeout", type=float, default=30.0)
    s.set_defaults(func=cmd_doctor)
    return parser


def _configure_stdio() -> None:
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass


def main(argv: list[str] | None = None) -> int:
    _configure_stdio()
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    parser = build_parser()
    args = parser.parse_args(raw_argv)
    try:
        return int(args.func(args) or EXIT_OK)
    except CliError as exc:
        msg = redact(str(exc))
        print(f"error: {msg}", file=sys.stderr)
        if "--json" in raw_argv:
            print(json.dumps({"ok": False, "command": getattr(args, "command", None), "error": msg,
                              "exit_code": exc.exit_code}, ensure_ascii=False))
        return exc.exit_code
    except KeyboardInterrupt:
        print("error: interrupted", file=sys.stderr)
        return 130
    except Exception as exc:  # pragma: no cover - defensive
        msg = redact(f"{type(exc).__name__}: {exc}")
        print(f"error: unexpected failure: {msg}", file=sys.stderr)
        if os.environ.get("SKETCHFAB_DEBUG"):
            import traceback
            traceback.print_exc()
        if "--json" in raw_argv:
            print(json.dumps({"ok": False, "command": getattr(args, "command", None), "error": msg,
                              "exit_code": EXIT_ERROR}, ensure_ascii=False))
        return EXIT_ERROR


if __name__ == "__main__":
    sys.exit(main())
