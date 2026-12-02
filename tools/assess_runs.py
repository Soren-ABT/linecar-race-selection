"""Measure repeated-start reliability with the vehicle as the sampling unit."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import random
import statistics


STATIC = ("plant_seed", "mass_kg", "cg_x_mm", "cg_y_mm", "cg_h_mm", "caster_x_mm",
          "caster_y_mm", "caster_type", "mu", "patch_factor", "track_mm", "diameter_mm",
          "free_left_rpm", "free_right_rpm", "stall_torque_Nm", "radius_delta_pct",
          "caster_trail_mm", "swivel_inertia_kg_m2", "swivel_damping_Nms",
          "bar_yaw_deg", "bar_shift_mm", "detector_lead_mm", "detector_pitch_mm",
          "outline_length_mm", "outline_width_mm", "calibrated", "cal_d", "cal_w", "cal_b_rad_m")


def interval(k, n):
    z = 1.95996398454
    f, a = k/n, z*z/n
    mid = (f+a/2)/(1+a)
    half = z*math.sqrt(f*(1-f)/n+a/(4*n))/(1+a)
    return [round(max(0, mid-half), 4), round(min(1, mid+half), 4)]


def percentile(values, q):
    if not values:
        return None
    ordered = sorted(values)
    a = (len(ordered)-1)*q
    i = int(a)
    return round(ordered[i]+(a-i)*(ordered[min(i+1,len(ordered)-1)]-ordered[i]), 4)


def load_runs(folders):
    samples, static, calibration, signature = {}, {}, set(), None
    for folder in folders:
        meta = json.loads((folder/"run.json").read_text(encoding="utf-8"))
        args = list(meta["command"])
        rep = int(args[args.index("--replicate")+1]) if "--replicate" in args else 0
        if "--replicate" in args:
            i = args.index("--replicate")
            del args[i:i+2]
        config = [args, meta["pwm"], meta.get("outline_sha256"), meta["sources"]]
        if signature is not None and config != signature:
            raise ValueError("Different controller, plant options, seed group or course: "+str(folder))
        signature = config
        for file, checksum in meta["output_sha256"].items():
            if hashlib.sha256((folder/file).read_bytes()).hexdigest() != checksum:
                raise ValueError("Changed result "+str(folder/file))
        calibration.add(meta["output_sha256"].get("measurements.csv"))
        with (folder/"outcomes.csv").open(encoding="utf-8", newline="") as stream:
            for row in csv.DictReader(stream):
                if row["mode"] == "line_baseline":
                    continue
                car = row["mode"], int(row["seed"])
                key = car+(rep,)
                if key in samples or int(row.get("replicate") or 0) != rep:
                    raise ValueError("Duplicate or inconsistent vehicle/run key")
                props = {k:row.get(k) for k in STATIC if k in row}
                if props != static.setdefault(car, props):
                    raise ValueError("Physical setup or odometry prior changed for "+str(car))
                samples[key] = row
    if len(calibration) != 1 or not samples:
        raise ValueError("Expected one shared practice-calibration dataset and complete runs")
    repetitions = sorted({key[2] for key in samples})
    modes = sorted({key[0] for key in samples})
    seeds = sorted({key[1] for key in samples})
    if len(samples) != len(modes)*len(seeds)*len(repetitions):
        raise ValueError("Missing repetitions for one or more vehicles")
    return samples, seeds, repetitions, modes, next(iter(calibration)), signature[:-1]


def describe(run):
    rows, seeds, reps, modes, checksum, _ = run
    data = dict(vehicles=len(seeds), repetitions=reps, calibration_sha256=checksum, modes={})
    for mode in modes:
        selected = [rows[mode,i,j] for i in seeds for j in reps]
        times = [float(r["s"]) for r in selected if r["reason"]=="finish"]
        counts = [sum(rows[mode,i,j]["reason"]=="finish" for j in reps) for i in seeds]
        all_good = counts.count(len(reps))
        first = sum(rows[mode,i,reps[0]]["reason"]=="finish" for i in seeds)
        data["modes"][mode] = dict(runs=len(selected), finishes=len(times), first_run_finishes=first,
            first_run_95ci=interval(first,len(seeds)), vehicles_all_finish=all_good,
            all_finish_95ci=interval(all_good,len(seeds)), vehicles_any_finish=len(seeds)-counts.count(0),
            successful_runs_per_vehicle=dict(sorted(Counter(counts).items())),
            median_finish_s=percentile(times,.5), p90_finish_s=percentile(times,.9),
            best_finish_s=min(times,default=None), finish_le24=sum(t<=24 for t in times),
            finish_le35=sum(t<=35 for t in times), reasons=dict(Counter(r["reason"] for r in selected)))
    return data


def paired(base, current, draws):
    a, ids, reps, modes, _, cfg=base
    b, ids_b, reps_b, modes_b, _, cfg_b=current
    if (ids,reps,modes,cfg)!=(ids_b,reps_b,modes_b,cfg_b):
        raise ValueError("Paired comparisons require the same seeds, repetitions, PWM and physical conditions")
    rng=random.Random(6407)
    result={}
    for mode in modes:
        effects=[]; time_changes=[]
        for i in ids:
            changes=[]
            for j in reps:
                old,new=a[mode,i,j],b[mode,i,j]
                for field in STATIC:
                    if field in old and field in new and old[field]!=new[field]:
                        raise ValueError("Baseline and candidate differ on "+field)
                xo,yn=old["reason"]=="finish",new["reason"]=="finish"
                changes.append(int(yn)-int(xo))
                if xo and yn: time_changes.append(float(new["s"])-float(old["s"]))
            effects.append(sum(changes)/len(changes))
        simulated=[sum(rng.choices(effects,k=len(ids)))/len(ids) for _ in range(draws)]
        result[mode]=dict(paired_finish_fraction_change=round(statistics.mean(effects),4),
            vehicle_bootstrap_95ci=[percentile(simulated,.025),percentile(simulated,.975)],
            joint_finishes=len(time_changes), median_time_change_on_joint_finishes_s=percentile(time_changes,.5))
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("runs",nargs="+",type=Path)
    p.add_argument("--baseline",nargs="+",type=Path)
    p.add_argument("--bootstrap",type=int,default=4000)
    p.add_argument("--output",type=Path)
    opt=p.parse_args()
    if opt.bootstrap<100: p.error("Use at least 100 vehicle resamples")
    r=load_runs(opt.runs)
    out=describe(r)
    if opt.baseline: out["paired_with_baseline"]=paired(load_runs(opt.baseline),r,opt.bootstrap)
    encoded=json.dumps(out,indent=2,allow_nan=False)+"\n"
    if opt.output: opt.output.write_text(encoded,encoding="utf-8")
    print(encoded,end="")
