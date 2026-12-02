"""Run a matched factorial H-course benchmark and retain individual outcomes, timing and provenance."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import io
import itertools
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

from compare import ROOT, compile_controller, digest, normalized_outcomes


def evidence(directory):
    return {f.relative_to(ROOT).as_posix():digest(f) for d in ("sim","shared")
            for f in sorted((directory/d).glob("*.[ch]"))}


def run(case,ctx):
    route,env,pwm,cal,replicate=case
    args,build,inputs,compiler=ctx
    name="{}-{}-{}-pwm{}-{}-n{}{}".format(args.tag,route,env,pwm,args.seed,args.trials,
                                         "-bench" if cal=="bench" else "")
    if args.population=="mixed": name+="-mixed"
    if replicate: name+="-run"+str(replicate)
    dest=ROOT/"results"/name
    cmd=["--route",route,"--environment",env,"--first-seed",str(args.seed),"--trials",str(args.trials),"--detail"]
    if cal=="bench":
        cmd+=["--bench-calibration","--calibration-log","measurements.csv"]
    if args.population=="mixed": cmd+=["--population","mixed"]
    if replicate: cmd+=["--replicate",str(replicate)]
    if args.caster!="auto": cmd+=["--caster",args.caster]
    if args.outline: cmd+=["--outline","outline.csv"]
    for key in args.plant_options:
        value=getattr(args,key.replace("-","_"))
        if value is not None: cmd+=["--"+key,format(value,".12g")]
    exe=build/("pwm{}.exe".format(pwm))
    meta=dict(pwm=pwm,command=cmd,sources=inputs,compiler=compiler)
    if args.outline: meta["outline_sha256"]=digest(args.outline)
    if dest.exists():
        old=json.loads((dest/"run.json").read_text(encoding="utf-8"))
        if any(old.get(k)!=v for k,v in meta.items()):
            raise ValueError("Inputs changed for "+str(dest))
        for f,hash_value in old["output_sha256"].items():
            if digest(dest/f)!=hash_value: raise ValueError("Changed output "+str(dest/f))
        return
    with tempfile.TemporaryDirectory(dir=str(dest.parent)) as temp:
        ready=Path(temp)/"run";ready.mkdir()
        if args.outline: shutil.copyfile(str(args.outline),str(ready/"outline.csv"))
        job=subprocess.run([str(exe)]+cmd,cwd=str(ready),capture_output=True)
        if job.returncode: raise RuntimeError(name+" "+job.stderr.decode(errors="replace")[-1200:])
        summary=job.stdout.decode("ascii").replace("\r\n","\n")
        rows=list(csv.DictReader(io.StringIO(summary)))
        if len(rows)!=4 or any(int(r["trials"])!=args.trials for r in rows): raise ValueError("Incomplete "+name)
        (ready/"summary.csv").write_bytes(summary.encode("ascii"))
        outcomes=normalized_outcomes(job.stderr.decode("ascii").replace("\r\n","\n"))
        if len(list(csv.DictReader(io.StringIO(outcomes))))!=4*args.trials: raise ValueError("Incomplete outcomes")
        (ready/"outcomes.csv").write_bytes(outcomes.encode("ascii"))
        meta.update(executable_sha256=digest(exe),output_sha256={f.name:digest(f) for f in sorted(ready.iterdir())})
        (ready/"run.json").write_text(json.dumps(meta,indent=2),encoding="utf-8")
        ready.rename(dest)
    scores=["{mode} {finished}/{trials} @ {median_finish_s}".format(**row) for row in rows[1:]]
    print(name+"  "+"  ".join(scores),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--tag",required=True)
    p.add_argument("--routes",nargs="+",choices=["h1","h2","h3","h4"],default=["h4"])
    p.add_argument("--environments",nargs="+",choices=["reference","field"],default=["reference","field"])
    p.add_argument("--pwm",nargs="+",type=int,default=[650,1000])
    p.add_argument("--calibration",nargs="+",choices=["off","bench"],default=["off","bench"])
    p.add_argument("--seed",type=int,default=150)
    p.add_argument("--trials",type=int,default=24)
    p.add_argument("--jobs",type=int,default=3)
    p.add_argument("--population",choices=["legacy","mixed"],default="legacy")
    p.add_argument("--replicates",type=int,nargs="+",default=[0])
    p.add_argument("--outline",type=Path)
    p.add_argument("--caster",choices=["auto","ball","swivel"],default="auto")
    options=("mass-kg","cg-x-mm","cg-y-mm","cg-height-mm","caster-x-mm","caster-y-mm","grip",
             "track-mm","diameter-mm","motor-left-rpm","motor-right-rpm","stall-nm","lead-mm","pitch-mm")
    for key in options: p.add_argument("--"+key,type=float)
    args=p.parse_args()
    args.plant_options=options
    if (not re.fullmatch("[A-Za-z0-9][A-Za-z0-9_-]{0,55}",args.tag) or args.jobs<1 or
        not 1<=args.trials<=10000 or not 0<=args.seed<=1000000 or any(not 1<=v<=1000 for v in args.pwm)
        or any(not 0<=v<=1000000 for v in args.replicates)):
        p.error("Invalid benchmark size, label or duty limit.")
    (ROOT/"results").mkdir(exist_ok=True)
    inputs=evidence(ROOT)
    compiler=subprocess.check_output(["gcc","--version"],text=True).splitlines()[0]
    with tempfile.TemporaryDirectory(prefix="linecar-release-") as temp:
        build=Path(temp)
        for pwm in set(args.pwm): compile_controller(ROOT,build/("pwm{}.exe".format(pwm)),pwm)
        if evidence(ROOT)!=inputs: raise RuntimeError("Control or simulator source changed while compiling.")
        cases=list(dict.fromkeys(itertools.product(args.routes,args.environments,args.pwm,args.calibration,args.replicates)))
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            list(pool.map(lambda c:run(c,(args,build,inputs,compiler)),cases))
