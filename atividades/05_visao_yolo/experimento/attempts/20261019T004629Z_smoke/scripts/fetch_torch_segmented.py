#!/usr/bin/env python3
"""Download fixed official cu128 wheels in verified 1 MiB ranges; never install.

The wheel SHA-256 comes from the official PyTorch package index. Incomplete files
retain a timestamped .part suffix; the wheel filename appears only after its full
SHA-256 has matched. Logs and original attempts are preserved.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import datetime as dt
import hashlib
from html.parser import HTMLParser
import json
import os
from pathlib import Path
import re
import shutil
import time
import urllib.parse
import urllib.request


ROOT = Path(__file__).resolve().parents[1]
CACHE = ROOT.parent / "runtime_downloads_2026-10-18" / "segmented"
BLOCK = 1024 * 1024
PACKAGES = {
    "torch": "torch-2.9.1+cu128-cp312-cp312-manylinux_2_28_x86_64.whl",
    "torchvision": "torchvision-0.24.1+cu128-cp312-cp312-manylinux_2_28_x86_64.whl",
}


class Links(HTMLParser):
    def __init__(self):
        super().__init__()
        self.links = []

    def handle_starttag(self, tag, attrs):
        if tag == "a":
            href = dict(attrs).get("href")
            if href:
                self.links.append(href)


def sha_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(BLOCK), b""):
            digest.update(block)
    return digest.hexdigest()


def metadata(package, record, evidence_path):
    index = f"https://download.pytorch.org/whl/cu128/{package}/"
    with urllib.request.urlopen(index, timeout=20) as response:
        if urllib.parse.urlsplit(response.geturl()).hostname != "download.pytorch.org":
            raise ValueError("Unexpected package-index redirect")
        page = response.read(2 * 1024 * 1024 + 1)
    if len(page) > 2 * 1024 * 1024:
        raise ValueError("Unexpectedly large package index")
    evidence_path.write_bytes(page)
    parser = Links()
    parser.feed(page.decode("utf-8"))
    candidates = []
    for href in parser.links:
        url = urllib.parse.urljoin(index, href)
        parsed = urllib.parse.urlsplit(url)
        if urllib.parse.unquote(parsed.path.rsplit("/", 1)[-1]) != PACKAGES[package]:
            continue
        if parsed.scheme != "https" or parsed.hostname not in {"download-r2.pytorch.org", "download.pytorch.org"}:
            raise ValueError("Wheel link is not an approved official PyTorch HTTPS host")
        expected = urllib.parse.parse_qs(parsed.fragment).get("sha256", [])
        if len(expected) != 1 or re.fullmatch(r"[0-9a-fA-F]{64}", expected[0]) is None:
            raise ValueError("Official index does not provide one valid SHA-256")
        candidates.append((urllib.parse.urldefrag(url)[0], expected[0].lower(), url))
    candidates = list(dict.fromkeys(candidates))
    if len(candidates) != 1:
        raise ValueError(f"Expected one exact official wheel link; found {len(candidates)}")
    url, expected, link = candidates[0]
    record.update(index_url=index, index_sha256=hashlib.sha256(page).hexdigest(), index_evidence_path=str(evidence_path),
                  official_index_link=link, url=url, expected_sha256=expected)
    return url, expected


def fetch(url, offset, size=None):
    end = offset + BLOCK - 1 if size is None else min(offset + BLOCK, size) - 1
    start = time.monotonic()
    errors = []
    for retry in range(5):
        try:
            request = urllib.request.Request(url, headers={"Range": f"bytes={offset}-{end}", "Accept-Encoding": "identity"})
            with urllib.request.urlopen(request, timeout=30) as response:
                final = urllib.parse.urlsplit(response.geturl())
                if final.scheme != "https" or final.hostname not in {"download-r2.pytorch.org", "download.pytorch.org"}:
                    raise ValueError("Unexpected wheel redirect")
                content_range = response.headers.get("Content-Range", "")
                match = re.fullmatch(r"bytes (\d+)-(\d+)/(\d+)", content_range)
                if response.status != 206 or match is None:
                    raise ValueError(f"Range not honored: HTTP {response.status}, Content-Range {content_range!r}")
                received_start, received_end, total = map(int, match.groups())
                if (received_start, received_end) != (offset, end) or (size is not None and total != size) or total <= end:
                    raise ValueError("Unexpected range boundaries or total size")
                data = response.read(end - offset + 2)
            if len(data) != end - offset + 1:
                raise ValueError("Unexpected response length")
            return offset, data, {"start": offset, "end": end, "total_size": total,
                                  "content_range": content_range, "http_status": 206,
                                  "bytes": len(data), "sha256": hashlib.sha256(data).hexdigest(),
                                  "elapsed_s": time.monotonic() - start, "retry": retry, "prior_errors": errors}
        except (TimeoutError, OSError) as exc:
            errors.append(repr(exc))
            if retry == 4:
                raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", choices=PACKAGES, default="torch")
    parser.add_argument("--connections", type=int, default=8, choices=range(1, 9))
    parser.add_argument("--resume-log", type=Path, help="Preserved failed log under this experiment's resultados/setup")
    args = parser.parse_args()
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    CACHE.mkdir(parents=True, exist_ok=True)
    setup = ROOT / "resultados" / "setup"
    setup.mkdir(parents=True, exist_ok=True)
    target = CACHE / PACKAGES[args.package]
    partial = CACHE / (PACKAGES[args.package] + "." + stamp + ".part")
    log = setup / (args.package + "_official_segmented_" + stamp + ".json")
    evidence = setup / (args.package + "_official_index_" + stamp + ".html")
    started = time.monotonic()
    record = {"package": args.package, "filename": PACKAGES[args.package], "started_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
              "pid": os.getpid(), "connections": args.connections, "block_bytes": BLOCK, "path": str(target),
              "partial_path": str(partial), "log_path": str(log), "ranges": [], "bytes_received": 0,
              "verified": False, "resumed_bytes": 0, "prior_attempts_preserved": True, "changes_to_venv": False, "status": "metadata"}

    def save():
        record["elapsed_s"] = time.monotonic() - started
        record["mean_bytes_per_s"] = (record["bytes_received"] - record["resumed_bytes"]) / record["elapsed_s"] if record["elapsed_s"] else None
        log.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf-8")

    try:
        save()
        url, expected = metadata(args.package, record, evidence)
        save()
        print(json.dumps({key: record[key] for key in ("package", "url", "expected_sha256", "path", "log_path")}), flush=True)
        if target.exists():
            digest = sha_file(target)
            if digest != expected:
                raise FileExistsError("Existing final file has another hash; preserved without overwriting")
            record.update(status="complete", verified=True, sha256=digest, size_bytes=target.stat().st_size,
                          already_present=True, finished_utc=dt.datetime.now(dt.timezone.utc).isoformat())
            save()
            print(json.dumps({key: value for key, value in record.items() if key != "ranges"}), flush=True)
            return
        initial_data = None
        if args.resume_log:
            resume_path = args.resume_log.resolve(strict=True)
            if resume_path.parent != setup.resolve():
                raise ValueError("Resume log must be inside this experiment's setup directory")
            previous = json.loads(resume_path.read_text(encoding="utf-8"))
            if previous["status"] != "failed" or previous["verified"] or previous["package"] != args.package:
                raise ValueError("Resume requires a failed unverified attempt for the same package")
            if previous["url"] != url or previous["expected_sha256"] != expected:
                raise ValueError("Resume metadata differs from the fresh official index")
            source = Path(previous["partial_path"]).resolve(strict=True)
            if source.parent != CACHE.resolve():
                raise ValueError("Resume partial must be inside the owned download cache")
            size = previous["size_bytes"]
            seen = set()
            before = source.stat()
            with source.open("rb") as stream:
                for detail in sorted(previous["ranges"], key=lambda row: row["start"]):
                    offset = detail["start"]
                    end = min(offset + BLOCK, size) - 1
                    if offset in seen or offset % BLOCK or not 0 <= offset < size or detail["end"] != end:
                        raise ValueError("Invalid or duplicate recorded resume range")
                    if detail["content_range"] != f"bytes {offset}-{end}/{size}" or detail["bytes"] != end - offset + 1:
                        raise ValueError("Invalid recorded Content-Range or byte count")
                    stream.seek(offset)
                    chunk = stream.read(end - offset + 1)
                    if len(chunk) != end - offset + 1 or hashlib.sha256(chunk).hexdigest() != detail["sha256"]:
                        raise ValueError("A previously recorded range changed; partial preserved")
                    seen.add(offset)
            after = source.stat()
            if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
                raise ValueError("Resume source changed during validation")
            # Preserve the failed attempt file; write missing ranges only in a new copy.
            shutil.copyfile(source, partial)
            record["ranges"] = previous["ranges"]
            record["bytes_received"] = sum(row["bytes"] for row in previous["ranges"])
            record["resumed_bytes"] = record["bytes_received"]
            record["resumed_from_log"] = str(resume_path)
            record["resumed_from_partial"] = str(source)
            offsets = [offset for offset in range(0, size, BLOCK) if offset not in seen]
        else:
            _, initial_data, first_detail = fetch(url, 0)
            size = first_detail["total_size"]
            record["ranges"].append(first_detail)
            record["bytes_received"] += len(initial_data)
            offsets = list(range(BLOCK, size, BLOCK))
        record.update(size_bytes=size, expected_range_count=(size + BLOCK - 1) // BLOCK, status="downloading")
        last_print = time.monotonic()
        with partial.open("r+b" if args.resume_log else "xb") as output:
            if initial_data is not None:
                output.write(initial_data)
                output.flush()
            save()
            print(json.dumps({"package": args.package, "size_bytes": size, "bytes_received": record["bytes_received"],
                              "ranges_confirmed": len(record["ranges"]), "ranges_remaining": len(offsets), "resumed_bytes": record["resumed_bytes"]}), flush=True)
            with ThreadPoolExecutor(max_workers=args.connections) as pool:
                futures = [pool.submit(fetch, url, offset, size) for offset in offsets]
                try:
                    for future in as_completed(futures):
                        offset, data, detail = future.result()
                        output.seek(offset)
                        output.write(data)
                        record["ranges"].append(detail)
                        record["bytes_received"] += len(data)
                        if len(record["ranges"]) % 8 == 0 or record["bytes_received"] == size:
                            output.flush()
                            save()
                        if time.monotonic() - last_print >= 15:
                            print(json.dumps({"package": args.package, "bytes_received": record["bytes_received"], "size_bytes": size,
                                              "percent": 100 * record["bytes_received"] / size, "elapsed_s": time.monotonic() - started}), flush=True)
                            last_print = time.monotonic()
                except BaseException:
                    for future in futures:
                        future.cancel()
                    raise
        record["status"] = "verifying"
        save()
        digest = sha_file(partial)
        record["sha256"] = digest
        ranges = sorted(record["ranges"], key=lambda row: row["start"])
        if digest != expected or partial.stat().st_size != size or record["bytes_received"] != size:
            raise ValueError("Final wheel integrity mismatch; partial file preserved")
        if [row["start"] for row in ranges] != list(range(0, size, BLOCK)):
            raise ValueError("Missing or repeated range offsets; partial file preserved")
        # Both known absolute targets remain inside the owned cache before rename.
        cache_resolved = CACHE.resolve()
        if partial.resolve().parent != cache_resolved or target.resolve().parent != cache_resolved or target.exists():
            raise ValueError("Unsafe final path or concurrently created final file; partial preserved")
        partial.rename(target)
        record.update(status="complete", verified=True, ranges=ranges, finished_utc=dt.datetime.now(dt.timezone.utc).isoformat())
        save()
        print(json.dumps({key: value for key, value in record.items() if key != "ranges"}), flush=True)
    except BaseException as exc:
        record.update(status="failed", error=repr(exc))
        save()
        raise


if __name__ == "__main__":
    main()
