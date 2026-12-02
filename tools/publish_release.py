"""Copy a verified release into an existing project; preserve local edits and archives."""
import argparse
import hashlib
import os
from pathlib import Path, PurePosixPath
import tempfile
import zipfile

from snapshot import ROOT, verify


def sha(data):
    return hashlib.sha256(data).hexdigest()


def inventory(archive):
    return {name: value for value, name in
            (line.split("  ", 1) for line in archive.read("SHA256SUMS").decode().splitlines())}


def destination_file(folder, name):
    parts = PurePosixPath(name).parts
    if not parts or any(p in ("", ".", "..") or ":" in p or "\\" in p for p in parts):
        raise ValueError("Invalid archive path: " + name)
    dest = folder.joinpath(*parts)
    dest.resolve().relative_to(folder)
    return dest


def write_file(path, data, previous):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, scratch = tempfile.mkstemp(dir=str(path.parent))
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        if previous is None:
            os.link(scratch, path)
        elif sha(path.read_bytes()) == previous:
            os.replace(scratch, path)
        else:
            raise RuntimeError("File changed during publication: " + str(path))
    finally:
        if os.path.exists(scratch):
            os.unlink(scratch)


def publish(base, release, folder):
    folder = folder.resolve(strict=True)
    for project in ("STM32F103/LineCar.uvprojx", "MSPM0G3507/LineCarG3507.projectspec"):
        if not (folder / project).is_file():
            raise ValueError("Expected an existing two-platform project at " + str(folder))
    if folder == ROOT:
        raise ValueError("Choose the destination checkout, separate from the working source")
    verify(base)
    verify(release)
    with zipfile.ZipFile(str(base)) as old_zip, zipfile.ZipFile(str(release)) as new_zip:
        old, new = inventory(old_zip), inventory(new_zip)
        files = {name: None for name in new}
        extras = [release] + sorted(p for p in (ROOT / "experiments").rglob("*")
                                    if p.is_file() and "__pycache__" not in p.parts and
                                    (p.suffix.lower() in {".h", ".c", ".csv", ".json", ".txt", ".md", ".py", ".zip"}))
        for extra in extras:
            name = extra.relative_to(ROOT).as_posix()
            new[name] = sha(extra.read_bytes())
            files[name] = extra
        pending, conflicts = [], []
        for name in files:
            dest = destination_file(folder, name)
            existing = sha(dest.read_bytes()) if dest.exists() else None
            if existing == new[name]:
                continue
            if existing is not None and existing != old.get(name):
                conflicts.append(name)
            else:
                pending.append((name, dest, existing))
        if conflicts:
            raise ValueError("Destination was edited; all changes preserved: " + ", ".join(conflicts))
        for name, dest, previous in pending:
            source = files[name]
            data = source.read_bytes() if source else new_zip.read(name)
            if sha(data) != new[name]:
                raise IOError("Source changed: " + name)
            write_file(dest, data, previous)
        for name, checksum in new.items():
            if sha(destination_file(folder, name).read_bytes()) != checksum:
                raise IOError("Destination mismatch: " + name)
        print(release.name, "verified at destination:", len(new), "files;", len(pending), "updated")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", required=True, type=Path)
    parser.add_argument("--release", required=True, type=Path)
    parser.add_argument("--destination", required=True, type=Path)
    options = parser.parse_args()
    publish(options.base.resolve(), options.release.resolve(), options.destination)
