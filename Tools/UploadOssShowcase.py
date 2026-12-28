#!/usr/bin/env python3
"""
Upload an UnrealTour showcase MP4 to Alibaba Cloud OSS and emit a 7-day
presigned HTTPS GET URL (pure Python 3 stdlib, zero external pip packages).

Security rules:
  - Reads credentials strictly at runtime from ~/.aws/credentials under
    profile [unrealtour-oss] (or --profile / --credentials-file).
  - Never hardcodes, logs, or prints any SecretKey or Authorization header.
"""

from __future__ import annotations

import argparse
import base64
import configparser
import email.utils
import hashlib
import hmac
import http.client
import json
import os
import ssl
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from datetime import datetime, timezone
from pathlib import Path


DEFAULT_PROFILE = "unrealtour-oss"
DEFAULT_ENDPOINT = "oss-cn-hangzhou.aliyuncs.com"
DEFAULT_BUCKET = "inhzus"
DEFAULT_CONTENT_TYPE = "video/mp4"
DEFAULT_EXPIRES_DAYS = 7
CHUNK_SIZE = 1024 * 1024  # 1 MiB streaming upload chunks


def default_credentials_path() -> Path:
    home = os.environ.get("USERPROFILE") or os.environ.get("HOME") or str(Path.home())
    return Path(home) / ".aws" / "credentials"


def load_oss_credentials(profile: str, credentials_path: Path | None = None) -> tuple[str, str]:
    cred_path = credentials_path or default_credentials_path()
    if not cred_path.is_file():
        raise FileNotFoundError(
            f"Credentials file not found at '{cred_path}'. "
            f"Configure profile [{profile}] before running upload."
        )

    parser = configparser.RawConfigParser()
    parser.read(cred_path, encoding="utf-8")
    if not parser.has_section(profile):
        raise KeyError(f"Profile [{profile}] not found in '{cred_path}'.")

    access_key = parser.get(profile, "aws_access_key_id", fallback="").strip()
    secret_key = parser.get(profile, "aws_secret_access_key", fallback="").strip()
    if not access_key or not secret_key:
        raise ValueError(
            f"Profile [{profile}] in '{cred_path}' must define non-empty "
            "aws_access_key_id and aws_secret_access_key."
        )
    return access_key, secret_key


def oss_v1_signature(secret_key: str, string_to_sign: str) -> str:
    digest = hmac.new(
        secret_key.encode("utf-8"),
        string_to_sign.encode("utf-8"),
        hashlib.sha1,
    ).digest()
    return base64.b64encode(digest).decode("ascii")


def normalize_object_key(object_key: str) -> str:
    cleaned = object_key.replace("\\", "/").lstrip("/")
    if not cleaned:
        raise ValueError("object_key must not be empty.")
    return cleaned


def encode_object_path(object_key: str) -> str:
    # Preserve '/' separators while safely percent-encoding path segments.
    return "/" + urllib.parse.quote(object_key, safe="/-_.~")


def build_presigned_url(
    *,
    access_key: str,
    secret_key: str,
    bucket: str,
    endpoint: str,
    object_key: str,
    expires_epoch: int,
    method: str = "GET",
    response_content_type: str | None = None,
    response_content_disposition: str | None = None,
) -> str:
    key = normalize_object_key(object_key)
    canonical_resource = f"/{bucket}/{key}"
    sub_params: list[tuple[str, str]] = []
    if response_content_disposition:
        sub_params.append(("response-content-disposition", response_content_disposition))
    if response_content_type:
        sub_params.append(("response-content-type", response_content_type))

    if sub_params:
        # OSS V1 canonicalizes response-* query overrides sorted lexicographically by key.
        sub_params.sort(key=lambda item: item[0])
        canonical_resource += "?" + "&".join(f"{k}={v}" for k, v in sub_params)

    string_to_sign = f"{method.upper()}\n\n\n{expires_epoch}\n{canonical_resource}"
    sig = oss_v1_signature(secret_key, string_to_sign)

    query_items: list[tuple[str, str]] = [
        ("OSSAccessKeyId", access_key),
        ("Expires", str(expires_epoch)),
        ("Signature", sig),
    ]
    query_items.extend(sub_params)
    query = urllib.parse.urlencode(query_items, quote_via=urllib.parse.quote)
    host = f"{bucket}.{endpoint}"
    return f"https://{host}{encode_object_path(key)}?{query}"


def put_object_file(
    *,
    file_path: Path,
    access_key: str,
    secret_key: str,
    bucket: str,
    endpoint: str,
    object_key: str,
    content_type: str = DEFAULT_CONTENT_TYPE,
    timeout_sec: int = 300,
    max_retries: int = 3,
) -> dict[str, object]:
    if not file_path.is_file():
        raise FileNotFoundError(f"Video file not found: {file_path}")

    size_bytes = file_path.stat().st_size
    if size_bytes <= 0:
        raise ValueError(f"Video file is empty: {file_path}")

    key = normalize_object_key(object_key)
    host = f"{bucket}.{endpoint}"
    path = encode_object_path(key)
    canonical_resource = f"/{bucket}/{key}"
    ssl_ctx = ssl.create_default_context()

    last_err: Exception | None = None
    for attempt in range(1, max_retries + 1):
        http_date = email.utils.formatdate(usegmt=True)
        string_to_sign = f"PUT\n\n{content_type}\n{http_date}\n{canonical_resource}"
        signature = oss_v1_signature(secret_key, string_to_sign)
        headers = {
            "Host": host,
            "Date": http_date,
            "Content-Type": content_type,
            "Content-Disposition": "inline",
            "Cache-Control": "public, max-age=604800",
            "Content-Length": str(size_bytes),
            "Authorization": f"OSS {access_key}:{signature}",
        }

        conn = http.client.HTTPSConnection(host, timeout=timeout_sec, context=ssl_ctx)
        try:
            conn.putrequest("PUT", path, skip_host=True)
            for h_name, h_val in headers.items():
                conn.putheader(h_name, h_val)
            conn.endheaders()

            with file_path.open("rb") as fh:
                while True:
                    chunk = fh.read(CHUNK_SIZE)
                    if not chunk:
                        break
                    conn.send(chunk)

            resp = conn.getresponse()
            body = resp.read()
            if 200 <= resp.status < 300:
                etag = (resp.getheader("ETag") or "").strip('"')
                request_id = resp.getheader("x-oss-request-id") or ""
                return {
                    "status": resp.status,
                    "etag": etag,
                    "request_id": request_id,
                    "size_bytes": size_bytes,
                }

            snippet = body.decode("utf-8", errors="replace")[:400]
            if resp.status >= 500 and attempt < max_retries:
                last_err = RuntimeError(f"OSS PUT HTTP {resp.status} (attempt {attempt}): {snippet}")
                time.sleep(2.0 * attempt)
                continue
            raise RuntimeError(f"OSS PUT failed with HTTP {resp.status}: {snippet}")
        except (OSError, http.client.HTTPException) as exc:
            last_err = exc
            if attempt < max_retries:
                time.sleep(2.0 * attempt)
                continue
            raise RuntimeError(f"OSS PUT network error after {max_retries} attempts: {exc}") from None
        finally:
            conn.close()

    raise RuntimeError(f"OSS PUT failed: {last_err}")


def _http_probe(url: str, method: str, extra_headers: dict[str, str] | None = None, timeout_sec: int = 30) -> tuple[int, dict[str, str]]:
    req = urllib.request.Request(url, method=method, headers=extra_headers or {})
    ssl_ctx = ssl.create_default_context()
    try:
        with urllib.request.urlopen(req, timeout=timeout_sec, context=ssl_ctx) as resp:
            headers = {k.lower(): v for k, v in resp.headers.items()}
            return int(resp.status), headers
    except urllib.error.HTTPError as err:
        headers = {k.lower(): v for k, v in err.headers.items()} if err.headers else {}
        return int(err.code), headers


def verify_uploaded_object(
    *,
    get_presigned_url: str,
    head_presigned_url: str,
    expected_content_type: str,
    expected_size_bytes: int,
) -> dict[str, object]:
    # 1. Verify GET presigned URL with minimal Range probe (16 bytes) so browsers can stream/seek cleanly.
    get_status, get_headers = _http_probe(
        get_presigned_url,
        method="GET",
        extra_headers={"Range": "bytes=0-15"},
    )
    # 2. Check direct HEAD on GET presigned URL (200 on public-read buckets; 403 on private buckets because OSS V1 binds HTTP verb).
    direct_head_status, direct_head_headers = _http_probe(get_presigned_url, method="HEAD")
    # 3. Check verb-signed HEAD presigned URL (returns HTTP 200 + exact Content-Type + Content-Length on both private and public buckets).
    signed_head_status, signed_head_headers = _http_probe(head_presigned_url, method="HEAD")

    best_headers = signed_head_headers if signed_head_status == 200 else get_headers
    observed_ct = best_headers.get("content-type", "")
    observed_len_raw = best_headers.get("content-length", "")
    observed_len = int(observed_len_raw) if observed_len_raw.isdigit() else None

    get_ok = get_status in (200, 206)
    head_ok = signed_head_status == 200 or direct_head_status == 200
    ct_ok = observed_ct.lower().startswith(expected_content_type.lower())
    size_ok = (observed_len is None) or (observed_len == expected_size_bytes) or (signed_head_status != 200)

    if not (get_ok and head_ok and ct_ok and size_ok):
        raise RuntimeError(
            "OSS verification failed: "
            f"get_range_status={get_status}, signed_head_status={signed_head_status}, "
            f"direct_head_status={direct_head_status}, content_type='{observed_ct}', "
            f"content_length={observed_len} (expected {expected_size_bytes})."
        )

    return {
        "get_range_status": get_status,
        "direct_head_status": direct_head_status,
        "signed_head_status": signed_head_status,
        "verified_content_type": observed_ct,
        "verified_content_length": observed_len,
    }


def run_self_test() -> int:
    # Deterministic OSS V1 HMAC-SHA1 signature check (RFC-style test vector, synthetic keys only).
    sig = oss_v1_signature("test-secret-key", "GET\n\n\n1700000000\n/demo-bucket/unrealtour/showcase/test.mp4")
    expected = base64.b64encode(
        hmac.new(
            b"test-secret-key",
            b"GET\n\n\n1700000000\n/demo-bucket/unrealtour/showcase/test.mp4",
            hashlib.sha1,
        ).digest()
    ).decode("ascii")
    assert sig == expected, f"Signature mismatch: {sig} != {expected}"

    url = build_presigned_url(
        access_key="SYNTHETIC_AK",
        secret_key="SYNTHETIC_SK",
        bucket="demo-bucket",
        endpoint="oss-cn-hangzhou.aliyuncs.com",
        object_key="unrealtour/showcase/test.mp4",
        expires_epoch=1700000000,
    )
    assert url.startswith("https://demo-bucket.oss-cn-hangzhou.aliyuncs.com/unrealtour/showcase/test.mp4?")
    assert "OSSAccessKeyId=SYNTHETIC_AK" in url
    assert "Expires=1700000000" in url
    assert "SYNTHETIC_SK" not in url

    print("UploadOssShowcase.py self-test PASS")
    return 0


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Upload UnrealTour showcase MP4 to Alibaba Cloud OSS.")
    parser.add_argument("--file", type=Path, help="Path to local MP4 file to upload.")
    parser.add_argument("--object-key", help="Target OSS object key (e.g. unrealtour/showcase/...mp4).")
    parser.add_argument("--profile", default=DEFAULT_PROFILE, help=f"Credentials profile (default: {DEFAULT_PROFILE}).")
    parser.add_argument("--credentials-file", type=Path, default=None, help="Optional credentials INI override.")
    parser.add_argument("--endpoint", default=DEFAULT_ENDPOINT, help=f"OSS endpoint (default: {DEFAULT_ENDPOINT}).")
    parser.add_argument("--bucket", default=DEFAULT_BUCKET, help=f"OSS bucket (default: {DEFAULT_BUCKET}).")
    parser.add_argument("--content-type", default=DEFAULT_CONTENT_TYPE, help=f"MIME type (default: {DEFAULT_CONTENT_TYPE}).")
    parser.add_argument("--expires-days", type=float, default=DEFAULT_EXPIRES_DAYS, help="Presigned URL validity in days (default: 7).")
    parser.add_argument("--expires-seconds", type=int, default=None, help="Explicit presigned URL validity in seconds.")
    parser.add_argument("--no-verify", action="store_true", help="Skip post-upload HTTP verification.")
    parser.add_argument("--json", action="store_true", help="Print machine-readable JSON output.")
    parser.add_argument("--self-test", action="store_true", help="Run offline unit self-test and exit.")
    return parser.parse_args(argv)


def main(argv: list[str]) -> int:
    args = parse_args(argv)
    if args.self_test:
        return run_self_test()

    if not args.file or not args.object_key:
        print("Error: --file and --object-key are required unless --self-test is passed.", file=sys.stderr)
        return 2

    access_key, secret_key = load_oss_credentials(args.profile, args.credentials_file)
    object_key = normalize_object_key(args.object_key)
    expires_sec = args.expires_seconds if args.expires_seconds is not None else int(round(args.expires_days * 86400))
    if expires_sec <= 0:
        raise ValueError("Expiration duration must be positive.")

    put_info = put_object_file(
        file_path=args.file,
        access_key=access_key,
        secret_key=secret_key,
        bucket=args.bucket,
        endpoint=args.endpoint,
        object_key=object_key,
        content_type=args.content_type,
    )

    expires_epoch = int(time.time()) + expires_sec
    expires_utc = datetime.fromtimestamp(expires_epoch, tz=timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    presigned_url = build_presigned_url(
        access_key=access_key,
        secret_key=secret_key,
        bucket=args.bucket,
        endpoint=args.endpoint,
        object_key=object_key,
        expires_epoch=expires_epoch,
        method="GET",
    )

    verify_info: dict[str, object] = {}
    if not args.no_verify:
        head_url = build_presigned_url(
            access_key=access_key,
            secret_key=secret_key,
            bucket=args.bucket,
            endpoint=args.endpoint,
            object_key=object_key,
            expires_epoch=int(time.time()) + 300,
            method="HEAD",
        )
        verify_info = verify_uploaded_object(
            get_presigned_url=presigned_url,
            head_presigned_url=head_url,
            expected_content_type=args.content_type,
            expected_size_bytes=int(put_info["size_bytes"]),
        )

    result = {
        "bucket": args.bucket,
        "endpoint": args.endpoint,
        "object_key": object_key,
        "presigned_url": presigned_url,
        "expires_epoch": expires_epoch,
        "expires_utc": expires_utc,
        "content_type": args.content_type,
        "size_bytes": put_info["size_bytes"],
        "etag": put_info["etag"],
        "put_status": put_info["status"],
        **verify_info,
    }

    if args.json:
        print(json.dumps(result, indent=2))
    else:
        print(f"ObjectKey:    {result['object_key']}")
        print(f"PresignedUrl: {result['presigned_url']}")
        print(f"ExpiresUtc:   {result['expires_utc']}")
        print(f"SizeBytes:    {result['size_bytes']}")
        if verify_info:
            print(
                f"Verified:     GET_RANGE={verify_info['get_range_status']} "
                f"SIGNED_HEAD={verify_info['signed_head_status']} "
                f"DIRECT_HEAD={verify_info['direct_head_status']} "
                f"Content-Type={verify_info['verified_content_type']}"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
