"""Read a single STEP solid in millimetres and report uniform-volume properties."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import shutil


def measure(source):
    import gmsh
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setString("Geometry.OCCTargetUnit", "MM")
        # Some Windows OpenCASCADE builds use the ANSI path API.
        with tempfile.TemporaryDirectory(prefix="linecar-step-") as directory:
            local = Path(directory) / "plate.step"
            shutil.copyfile(str(source), str(local))
            gmsh.model.occ.importShapes(str(local))
        gmsh.model.occ.synchronize()
        solids = gmsh.model.getEntities(3)
        if len(solids) != 1:
            raise ValueError("Select a single chassis plate STEP solid")
        dim, tag = solids[0]
        occ = gmsh.model.occ
        lo_hi = list(occ.getBoundingBox(dim, tag))
        vol = occ.getMass(dim, tag)
        centre = list(occ.getCenterOfMass(dim, tag))
        inertia = list(occ.getMatrixOfInertia(dim, tag))
        # A centroidal tensor is invariant under a translation of the entire body.
        occ.translate(solids, 100, -30, 41)
        translated = list(occ.getMatrixOfInertia(dim, tag))
        if not all(math.isclose(a,b,rel_tol=1e-7,abs_tol=1e-4) for a,b in zip(inertia,translated)):
            raise ValueError("Unexpected CAD inertia reference frame")
        return {
            "source": source.name, "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
            "gmsh_version": gmsh.__version__, "solids": len(solids), "units": "mm",
            "bounds_min": lo_hi[:3], "bounds_max": lo_hi[3:],
            "size_mm": [hi-lo for lo,hi in zip(lo_hi[:3],lo_hi[3:])],
            "volume_mm3": vol, "uniform_volume_centroid_in_CAD_mm": centre,
            "centroidal_inertia_per_unit_mass_mm2": [v/vol for v in inertia],
            "radius_of_gyration_about_CAD_axes_mm": [math.sqrt(inertia[i]/vol) for i in (0,4,8)]
        }
    finally:
        gmsh.finalize()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("step", type=Path)
    cli.add_argument("--gmsh-dir", type=Path, help="Optional directory containing the Gmsh Python module")
    cli.add_argument("--out", type=Path)
    args = cli.parse_args()
    if args.gmsh_dir:
        sys.path.insert(0,str(args.gmsh_dir.resolve()))
    report = json.dumps(measure(args.step), ensure_ascii=False, indent=2)
    if args.out:
        args.out.write_text(report+"\n", encoding="utf-8")
    else:
        print(report)
