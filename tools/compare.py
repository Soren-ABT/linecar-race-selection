"""Bench immutable release sources plus saved candidate overlays on identical seeds."""
import argparse
import concurrent.futures
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import zipfile


ROOT = Path(__file__).resolve().parents[1]
UNITS = ["sim/track_sim.c", "sim/hcourse.c", "sim/chassis.c", "sim/chassis_test.c",
         "shared/Car.c", "shared/HRace.c", "shared/LineTracker.c",
         "shared/Mpu6050.c", "shared/PID.c"]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compile_controller(work,exe,pwm,nominal_lead=None,nominal_pitch=None):
    units=UNITS+[str(f.relative_to(work)) for f in sorted((work/"shared").glob("HNav*.c"))]
    for optional in ["printed_track","floor_grid","field","odometry_lab","odometry_fit"]:
        if (work/("sim/"+optional+".c")).is_file():
            units.append("sim/"+optional+".c")
    if os.name=="nt":
        units.append(str(ROOT/"tools/host_diagnostics.c"))
    geometry = []
    for define, value in (("CAR_SENSOR_LEAD_MM",nominal_lead),("CAR_SENSOR_PITCH_MM",nominal_pitch)):
        if value is not None:
            geometry.append("-D{}={}".format(define, repr(float(value))+"f"))
    cmd=["gcc","-O2","-std=c99","-Wall","-Wextra","-Werror","-DLINECAR_SIM",
         "-DLINECAR_10CH_4IN","-DCAR_H_PWM_LIMIT="+str(pwm),"-Ishared","-Isim"]+geometry+units+["-lm","-o",str(exe)]
    subprocess.run(cmd,cwd=str(work),check=True)


def normalized_outcomes(details):
    records = []
    for sample in csv.reader(io.StringIO(details)):
        if not sample:
            continue
        record = {"course": sample[0], "mode": sample[1]}
        for field in sample[2:]:
            if "=" in field:
                key, value = field.split("=", 1)
                record[key] = value
            else:
                record["reason"] = field
        if "seed" not in record:
            raise ValueError("Missing sample metadata")
        records.append(record)
    if not records:
        raise ValueError("Missing individual trials")
    fields = list(dict.fromkeys(key for record in records for key in record))
    out = io.StringIO()
    writer = csv.DictWriter(out, fields, lineterminator="\n")
    writer.writeheader()
    writer.writerows(records)
    return out.getvalue()


def compare(candidate, base, args):
    source = candidate / "source"
    label = "{}-{}-n{}-pace{}-pwm{}".format(
        args.route, args.seed, args.trials, args.pace, args.pwm)
    extra = []
    variants = {}
    if args.population=="mixed":
        label+="-mixed"; extra+=["--population","mixed"]; variants["population"]="mixed"
    if args.outline:
        outline_hash=digest(args.outline)
        label+="-outline"+outline_hash[:10]
        extra+=["--outline",str(args.outline)]
        variants["outline_sha256"]=outline_hash
    if args.track_mm is not None:
        label+="-track{:g}".format(args.track_mm)
        extra+=["--track-mm",str(args.track_mm)]
        variants["track_mm"]=args.track_mm
    for name in ("lead","pitch"):
        measured=getattr(args,name+"_mm")
        configured=getattr(args,"nominal_"+name+"_mm")
        if measured is not None:
            label+="-{}{:g}".format(name,measured)
            extra+=["--"+name+"-mm",str(measured)]
            variants[name+"_mm"]=measured
        if configured is not None:
            label+="-fw{}{:g}".format(name,configured)
            variants["nominal_"+name+"_mm"]=configured
    if args.motor_rpm:
        left,right=args.motor_rpm
        label+="-motor{:g}-{:g}".format(left,right)
        extra+=["--motor-left-rpm",str(left),"--motor-right-rpm",str(right)]
        variants["motor_rpm"]=[left,right]
    if args.calibration:
        label+="-bench"
        variants["calibration"]="six measured practice runs"
        extra+=["--bench-calibration"]
    if args.environment=="field":
        label+="-field"
        extra+=["--environment","field"]
        variants["environment"]="field"
    if args.course:
        variants["course"] = args.course
        label += "-" + args.course
        extra += ["--course", args.course]
        if args.course.startswith("uk-"):
            variants.update(print_scale=args.scale, spot_diameter_mm=args.spot, coverage=args.coverage)
            label += "-scale{:g}-spot{:g}-cov{:g}".format(args.scale,args.spot,args.coverage)
            extra += ["--printed", "sim/data/ukmars/" + args.course + ".track", "--print-scale", str(args.scale),
                      "--spot-mm", str(args.spot), "--coverage", str(args.coverage)]
    result = candidate / label
    overlays = {f.relative_to(source).as_posix(): digest(f)
                for f in sorted(source.rglob("*")) if f.is_file()}
    metadata = {"base": base.name, "base_sha256": args.base_sha, "overlays": overlays,
                "route": args.route, "first_seed": args.seed, "trials": args.trials,
                "pace": args.pace, "pwm_permille": args.pwm,
                "compiler": args.compiler}
    metadata.update(variants)
    if result.is_dir():
        previous = json.loads((result / "run.json").read_text(encoding="utf-8"))
        if previous != metadata:
            raise ValueError("Inputs changed; use a new candidate name: " + str(result))
        return (candidate.name, (result / "summary.csv").read_text(encoding="utf-8"))
    with tempfile.TemporaryDirectory(prefix="linecar-compare-") as temp:
        work = Path(temp)
        with zipfile.ZipFile(str(base)) as archive:
            for entry in archive.namelist():
                if entry.startswith(("sim/", "shared/")):
                    archive.extract(entry, temp)
        for rel in overlays:
            target = work / rel
            target.parent.mkdir(exist_ok=True, parents=True)
            shutil.copyfile(str(source / rel), str(target))
        exe = work / "bench.exe"
        compile_controller(work,exe,args.pwm,args.nominal_lead_mm,args.nominal_pitch_mm)
        run = subprocess.run([str(exe), "--model", "dynamics", "--route", args.route,
                              "--first-seed", str(args.seed), "--trials", str(args.trials),
                              "--pace", str(args.pace), "--detail"] + extra, cwd=temp, check=True,
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        summary = run.stdout.decode("ascii").replace("\r\n", "\n")
        details = run.stderr.decode("ascii").replace("\r\n", "\n")
        records = list(csv.DictReader(io.StringIO(summary)))
        per_course = [row for row in records if row.get("course") != "all"]
        if not per_course or any(int(row["trials"]) != args.trials for row in per_course):
            raise ValueError("Incomplete benchmark output")
        with tempfile.TemporaryDirectory(dir=str(candidate)) as scratch:
            ready = Path(scratch) / "result"
            ready.mkdir()
            (ready / "summary.csv").write_text(summary, encoding="utf-8")
            (ready / "trials.csv").write_text(details, encoding="utf-8")
            (ready / "outcomes.csv").write_text(normalized_outcomes(details), encoding="utf-8")
            (ready / "run.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
            ready.rename(result)
        return candidate.name, summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--base", type=Path, required=True)
    p.add_argument("--route", choices=["h1", "h2", "h3", "h4", "line"], default="h4")
    p.add_argument("--environment",choices=["reference","field"],default="reference")
    p.add_argument("--population",choices=["legacy","mixed"],default="legacy")
    p.add_argument("--outline",type=Path,help="Measured body footprint CSV for H-course judging")
    p.add_argument("--track-mm",type=float,help="Fixed physical wheel separation in millimetres")
    for name in ("lead","pitch"):
        for prefix in ("","nominal-"):
            p.add_argument("--"+prefix+name+"-mm",type=float,
                           help="{} detector {} in mm".format("Compiled" if prefix else "Physical",name))
    p.add_argument("--motor-rpm",type=float,nargs=2,metavar=("LEFT","RIGHT"),help="Measured no-load shaft speeds")
    p.add_argument("--calibration",action="store_true",help="Six untimed odometry measurements per chassis")
    p.add_argument("--course", choices=["straight","slalom","hairpin","false_marks","mixed_slip","chicane",
                                        "tightening_sag","uk-test","uk-2022","uk-2024"])
    p.add_argument("--scale",type=float,default=1.0)
    p.add_argument("--spot",type=float,default=3.0)
    p.add_argument("--coverage",type=float,default=.30)
    p.add_argument("--seed", type=int, default=150)
    p.add_argument("--trials", type=int, default=24)
    p.add_argument("--pace", type=int, default=100)
    p.add_argument("--pwm", type=int, default=650)
    p.add_argument("--jobs", type=int, default=3)
    p.add_argument("candidates", type=Path, nargs="+")
    args = p.parse_args()
    for name,lower,upper in (("lead",10,250),("pitch",2,35)):
        for prefix in ("","nominal_"):
            val=getattr(args,prefix+name+"_mm")
            if val is not None and not lower <= val <= upper:
                p.error("Invalid detector {} in mm".format(name))
    if args.course and args.route!="line":
        p.error("--course selects a continuous-line course")
    if args.calibration and args.route=="line":
        p.error("Odometer priors currently apply to H courses")
    if args.outline:
        args.outline=args.outline.resolve(strict=True)
    base = args.base.resolve()
    args.base_sha = digest(base)
    args.compiler = subprocess.check_output(["gcc", "--version"], universal_newlines=True).splitlines()[0]
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        jobs = {pool.submit(compare, c.resolve(), base, args): c for c in args.candidates}
        errors = []
        for job in concurrent.futures.as_completed(jobs):
            try:
                name, summary = job.result()
            except (subprocess.CalledProcessError, OSError, ValueError) as error:
                stderr = getattr(error, "stderr", None)
                reason = stderr.decode("ascii", errors="replace")[-1024:] if stderr else str(error)
                errors.append(str(jobs[job]) + ": " + reason)
                print(errors[-1], flush=True)
                continue
            scores = ["{mode}={finished}/{trials}@{median_finish_s}".format(**row)
                      for row in csv.DictReader(io.StringIO(summary)) if "median_finish_s" in row]
            if args.route == "line":
                scores = ["{mode}={finished}/{trials}@{mean_finish_s}".format(**row)
                          for row in csv.DictReader(io.StringIO(summary)) if row["course"] == "all"]
            print(name, " ".join(scores) if scores else "completed", flush=True)
        if errors:
            raise SystemExit(1)


if __name__ == "__main__":
    main()
