"""Fit measured Hall odometry and print the signed UART command for each chassis."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import tempfile


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("measurements", type=Path, help="CSV with left_ticks,right_ticks,arc_mm,yaw_deg and optional vehicle")
    p.add_argument("--diameter-mm", type=float, default=65.0)
    p.add_argument("--track-mm", type=float, default=145.0)
    p.add_argument("--left-counts-per-rev", type=int, default=1320)
    p.add_argument("--right-counts-per-rev", type=int, default=1320)
    p.add_argument("--json", action="store_true")
    args = p.parse_args()
    if not (args.diameter_mm>0 and args.track_mm>0 and
            args.left_counts_per_rev>0 and args.right_counts_per_rev>0):
        p.error("Wheel dimensions and counts per revolution must be positive.")
    groups = {}
    with args.measurements.open(encoding="utf-8-sig",newline="") as stream:
        rows=csv.DictReader(stream)
        if not {"left_ticks","right_ticks","arc_mm","yaw_deg"}.issubset(rows.fieldnames or []):
            p.error("Missing left_ticks,right_ticks,arc_mm,yaw_deg columns.")
        for row in rows:
            try:
                left=int(row["left_ticks"])*math.pi*args.diameter_mm/(1000*args.left_counts_per_rev)
                right=int(row["right_ticks"])*math.pi*args.diameter_mm/(1000*args.right_counts_per_rev)
                arc=float(row["arc_mm"])/1000
                yaw=math.radians(float(row["yaw_deg"]))
            except (ValueError,TypeError) as ex:
                p.error("Invalid measurement at CSV line {}: {}".format(rows.line_num,ex))
            groups.setdefault(row.get("vehicle","car"),[]).append((left,right,arc,yaw))
    if not groups:
        p.error("No measurements.")
    source=Path(__file__).resolve().parents[1]/"sim"/"odometry_fit.c"
    results=[]
    rejected=False
    with tempfile.TemporaryDirectory(prefix="linecar-odom-") as temp:
        exe=Path(temp)/"fit.exe"
        subprocess.run(["gcc","-std=c99","-O2","-Wall","-Wextra","-Werror","-DODOM_FIT_CLI",
                        str(source),"-lm","-o",str(exe)],check=True)
        for vehicle,rows in groups.items():
            data=["{} {}".format(args.track_mm/1000,len(rows))]
            data.extend(" ".join(format(value,".12g") for value in row) for row in rows)
            out=subprocess.run([str(exe)],input="\n".join(data)+"\n",capture_output=True,text=True)
            if out.returncode:
                results.append(dict(vehicle=vehicle,accepted=False,reason=out.stderr.strip()))
                rejected=True
                continue
            d,w,b,track,ed,ea,n=map(float,out.stdout.split())
            # C lround rounds halves away from zero, including negative yaw bias.
            rounded=lambda x: int(math.copysign(math.floor(abs(x)*1000+.5),x))
            results.append(dict(vehicle=vehicle,accepted=True,
                command="odom {} {} {}".format(rounded(d),rounded(w),rounded(b)),
                track_mm=round(track*1000,3),consistent=int(n),runs=len(rows),
                distance_rms_mm=round(ed*1000,3),yaw_rms_deg=round(math.degrees(ea),3)))
    if args.json:
        print(json.dumps(results,ensure_ascii=False,indent=2))
    else:
        for r in results:
            print("{vehicle}  {command}  valid {consistent}/{runs}  RMS {distance_rms_mm} mm, {yaw_rms_deg} deg".format(**r)
                  if r["accepted"] else "{vehicle}  {reason}".format(**r))
    return int(rejected)


if __name__=="__main__":
    raise SystemExit(main())
