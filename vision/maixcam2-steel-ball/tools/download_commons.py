"""Download license-traceable steel-ball reference photos from Wikimedia Commons."""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import time
from pathlib import Path

import requests


API = "https://commons.wikimedia.org/w/api.php"
PROJECT = Path(__file__).resolve().parents[1]
USER_AGENT = "MaixCAM2-SteelBall-Research/1.0 (educational dataset)"
KEYWORDS = (
    "bearing ball",
    "ball bearings plus",
    "ball bearings with plane",
    "high speed ball bearing",
    "ballbearing",
    "steel ball",
    "kugellagerkugel",
)


def plain(value: dict | None) -> str:
    if not value:
        return ""
    text = str(value.get("value", ""))
    return re.sub(r"<[^>]+>", "", text).strip()


def safe_name(title: str, index: int) -> str:
    stem = title.removeprefix("File:")
    stem = re.sub(r"[^0-9A-Za-z._-]+", "_", stem).strip("_.")
    suffix = Path(stem).suffix.lower()
    if suffix not in {".jpg", ".jpeg", ".png", ".webp"}:
        suffix = ".jpg"
    return f"commons_{index:03d}_{Path(stem).stem[:90]}{suffix}"


def category_files(session: requests.Session) -> list[dict]:
    items: list[dict] = []
    continuation: dict[str, str] = {}
    while True:
        params = {
            "action": "query",
            "format": "json",
            "formatversion": "2",
            "generator": "categorymembers",
            "gcmtitle": "Category:Ball bearings",
            "gcmnamespace": "6",
            "gcmtype": "file",
            "gcmlimit": "100",
            "prop": "imageinfo",
            "iiprop": "url|extmetadata|mime|size",
            "iiurlwidth": "1280",
            **continuation,
        }
        payload = session.get(API, params=params, timeout=30).json()
        items.extend(payload.get("query", {}).get("pages", []))
        if "continue" not in payload:
            break
        continuation = payload["continue"]
    return items


def useful(title: str) -> bool:
    name = title.lower()
    return any(word in name for word in KEYWORDS)


def download(session: requests.Session, url: str) -> bytes | None:
    for attempt in range(4):
        response = session.get(url, timeout=60)
        if response.status_code == 200:
            time.sleep(1.0)
            return response.content
        if response.status_code == 429:
            time.sleep(float(response.headers.get("Retry-After", 4 + attempt * 3)))
            continue
        response.raise_for_status()
    print(f"skip after rate limit: {url}")
    return None


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path,
                        default=PROJECT / "datasets" / "web_sources")
    parser.add_argument("--limit", type=int, default=30)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    session = requests.Session()
    session.headers["User-Agent"] = USER_AGENT
    pages = [page for page in category_files(session)
             if useful(page.get("title", ""))]
    records: list[dict] = []
    seen: set[str] = set()
    for page in pages:
        if len(records) >= args.limit:
            break
        infos = page.get("imageinfo") or []
        if not infos:
            continue
        info = infos[0]
        mime = info.get("mime", "")
        if not mime.startswith("image/") or mime.endswith("svg+xml"):
            continue
        download_url = info.get("thumburl") or info.get("url")
        if not download_url:
            continue
        name = safe_name(page["title"], len(records))
        output_path = args.output / name
        if output_path.exists():
            content = output_path.read_bytes()
        else:
            content = download(session, download_url)
            if content is None:
                continue
        digest = hashlib.sha256(content).hexdigest()
        if digest in seen:
            continue
        seen.add(digest)
        output_path.write_bytes(content)
        meta = info.get("extmetadata") or {}
        records.append({
            "file": name,
            "sha256": digest,
            "title": page["title"],
            "description_url": info.get("descriptionurl", ""),
            "original_url": info.get("url", ""),
            "download_url": download_url,
            "license": plain(meta.get("LicenseShortName")),
            "license_url": plain(meta.get("LicenseUrl")),
            "artist": plain(meta.get("Artist")),
            "credit": plain(meta.get("Credit")),
            "usage_terms": plain(meta.get("UsageTerms")),
            "width": info.get("width"),
            "height": info.get("height"),
        })
        print(f"{len(records):02d}/{min(args.limit, len(pages))}: {page['title']}")

    (args.output / "sources.json").write_text(
        json.dumps(records, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"downloaded={len(records)} output={args.output}")


if __name__ == "__main__":
    main()
