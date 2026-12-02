"""Create and verify a portable, write-once source and firmware release."""
import argparse
import hashlib
import os
from pathlib import Path
import re
import tempfile
import zipfile


ROOT = Path(__file__).resolve().parents[1]
SKIP = {"versions", "experiments", "__pycache__", ".git", "DebugConfig",
        "Listings", "Listings10", "Objects", "Objects10", "build"}
IMAGE = {".hex", ".axf", ".out"}


def release_files():
    for path in sorted(ROOT.rglob("*")):
        if not path.is_file():
            continue
        parts = path.relative_to(ROOT).parts
        if any(p in ("versions", "experiments", "__pycache__", ".git") for p in parts):
            continue
        if any(p in SKIP for p in parts) and path.suffix.lower() not in IMAGE:
            continue
        if path.suffix.lower() in {".exe", ".o", ".obj", ".pyc", ".uvoptx",
                                  ".scvd", ".bak"} or ".uvguix." in path.name:
            continue
        yield path


def verify(path):
    with zipfile.ZipFile(str(path)) as archive:
        manifest = archive.read("SHA256SUMS").decode("utf-8").splitlines()
        expected = {}
        for row in manifest:
            digest, name = row.split("  ", 1)
            if name in expected:
                raise ValueError("Duplicate release entry: " + name)
            expected[name] = digest
        names = archive.namelist()
        if len(set(names)) != len(names) or set(names) != set(expected) | {"SHA256SUMS"}:
            raise ValueError("Archive contents differ from manifest")
        for name, digest in expected.items():
            if hashlib.sha256(archive.read(name)).hexdigest() != digest:
                raise ValueError("Checksum mismatch: " + name)
    return len(expected)


def candidate_files():
    for path in sorted((ROOT / "experiments").rglob("*")):
        if (path.is_file() and "__pycache__" not in path.parts and
                path.suffix.lower() in {".c", ".h", ".csv", ".json", ".txt", ".md", ".py", ".zip"}):
            yield path


def snapshot(name, candidates=False):
    if not re.fullmatch(r"V\d{3}(?:-[A-Za-z0-9_-]+)?", name):
        raise ValueError("Use a version such as V001-baseline")
    out = ROOT / ("results" if candidates else "versions")
    out.mkdir(exist_ok=True)
    dest = out / (name + ("-candidates.zip" if candidates else ".zip"))
    if dest.exists():
        raise FileExistsError(dest)
    fd, tmp = tempfile.mkstemp(dir=str(out), suffix=".tmp")
    os.close(fd)
    try:
        rows = []
        with zipfile.ZipFile(tmp, "w", zipfile.ZIP_DEFLATED) as archive:
            for source in (candidate_files() if candidates else release_files()):
                entry = source.relative_to(ROOT).as_posix()
                data = source.read_bytes()
                archive.writestr(entry, data)
                rows.append(hashlib.sha256(data).hexdigest() + "  " + entry)
            archive.writestr("SHA256SUMS", "\n".join(rows) + "\n")
        count = verify(tmp)
        # A competing writer cannot overwrite a published version.
        os.link(tmp, str(dest))
        return dest, count
    finally:
        os.unlink(tmp)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--save")
    action.add_argument("--save-candidates", help="Archive all candidate overlays and trial records")
    action.add_argument("--verify", type=Path)
    args = parser.parse_args()
    if args.save or args.save_candidates:
        path, n = snapshot(args.save or args.save_candidates, bool(args.save_candidates))
        print(path.name, n, "files verified")
    else:
        print(verify(args.verify), "files verified")
