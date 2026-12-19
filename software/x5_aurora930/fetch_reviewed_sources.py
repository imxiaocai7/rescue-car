"""Download only the pinned, hash-reviewed Model Zoo files needed by preparation."""

import hashlib
import json
from pathlib import Path
import urllib.request


def fetch():
    root = Path(__file__).resolve().parents[2]
    manifest = json.loads(Path(__file__).with_name("vendor_sources.json").read_text(encoding="utf-8"))
    revision = manifest["commit"]
    destination = root / "local_backups/x5_model_prep" / revision
    prefix = f"https://raw.githubusercontent.com/D-Robotics/rdk_model_zoo/{revision}/"
    items = manifest["downloaded"] + [manifest["runtime_review"]]
    for item in items:
        relative = Path(item["path"])
        if relative.is_absolute() or ".." in relative.parts or not item["url"].startswith(prefix):
            raise ValueError("unexpected vendor path or URL")
        output = destination / relative
        if output.exists():
            data = output.read_bytes()
        else:
            request = urllib.request.Request(item["url"], headers={"User-Agent": "rescue-x5-preparation"})
            with urllib.request.urlopen(request, timeout=30) as response:
                if not response.url.startswith(prefix):
                    raise ValueError("unexpected download redirect")
                data = response.read()
        if hashlib.sha256(data).hexdigest() != item["sha256"]:
            raise ValueError(f"vendor hash mismatch: {relative}; leave existing files untouched")
        if not output.exists():
            output.parent.mkdir(parents=True, exist_ok=True)
            with output.open("xb") as stream:
                stream.write(data)
        print(f"verified: {relative}")


if __name__ == "__main__":
    fetch()
