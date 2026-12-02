"""Build the optional calibrated, wheel-only sprint profile in an isolated project copy."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import zipfile

from verify_firmware import ROOT, SPRINT, check


def build(board):
    config = ROOT / "profiles" / "HallSprint"
    selection = json.loads((config / "selection.json").read_text(encoding="utf-8"))
    overlay = config / "overlay.zip"
    if hashlib.sha256(overlay.read_bytes()).hexdigest() != selection["overlay_sha256"]:
        raise ValueError("HallSprint overlay does not match the selected source")
    fast = next(row for row in SPRINT if row[0].startswith(board + "/"))
    target = fast[0].replace("Race1000", "HallSprint")
    ignored = shutil.ignore_patterns("build", "Objects*", "Listings*", "DebugConfig", "__pycache__",
                                     "*.uvguix.*", "*.bak")
    with tempfile.TemporaryDirectory(prefix="linecar-hall-profile-") as location:
        work = Path(location)
        for folder in ("shared", board):
            shutil.copytree(ROOT / folder, work / folder, ignore=ignored)
        with zipfile.ZipFile(overlay) as archive:
            expected = selection["source_sha256"]
            if sorted(archive.namelist()) != sorted(expected):
                raise ValueError("Unexpected file in HallSprint overlay")
            for name, digest in expected.items():
                parts = Path(name).parts
                if len(parts) != 2 or parts[0] != "shared" or Path(parts[1]).suffix not in (".c", ".h"):
                    raise ValueError("Invalid shared source name")
                contents = archive.read(name)
                if hashlib.sha256(contents).hexdigest() != digest:
                    raise ValueError("Changed overlay source " + name)
                (work / name).write_bytes(contents)
        powershell = shutil.which("pwsh") or "powershell"
        subprocess.run([powershell, "-NoProfile", "-NonInteractive", "-File", str(work / board / "build.ps1"),
                        "-RacePwmLimit", "1000"], cwd=work, check=True)
        built = work / fast[0]
        check(str(built), *fast[1:])
        dest = ROOT / target
        dest.parent.mkdir(exist_ok=True, parents=True)
        for ext in (fast[1], ".hex"):
            shutil.copyfile(built.with_suffix(ext), dest.with_suffix(ext))
        check(target, *fast[1:])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", choices=["MSPM0G3507", "STM32F103"], nargs="+",
                        default=["MSPM0G3507", "STM32F103"])
    for item in dict.fromkeys(parser.parse_args().board):
        build(item)
