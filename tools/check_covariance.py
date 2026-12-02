"""Compare the navigation EKF prediction with an independent dense matrix oracle."""
import argparse
import struct
import json
import math
from pathlib import Path
import random
import subprocess
import tempfile


def product(left, right):
    return [[sum(a*b for a, b in zip(row, column)) for column in zip(*right)] for row in left]


HARNESS = """
#include "HNav.h"
#include <stdio.h>
int main(void)
{
    for (;;) {
        HNav nav;
        float ds,wheel,gyro,side;
        int valid;
        int n=scanf("%f %f %d %f %f",&ds,&wheel,&valid,&gyro,&side);
        if (n==EOF) return 0;
        if (n!=5) return 2;
        HNav_Start(&nav,0);
        for (int i=0;i<HNAV_N;++i) if (scanf("%f",&nav.state[i])!=1) return 3;
        for (int i=0;i<HNAV_N;++i) for (int j=0;j<HNAV_N;++j)
            if (scanf("%f",&nav.cov[i][j])!=1) return 4;
        HNav_Predict(&nav,ds,wheel,valid,gyro,side);
        for (int i=0;i<HNAV_N;++i) for (int j=0;j<HNAV_N;++j)
            printf("%.9g%c",(double)nav.cov[i][j],i==HNAV_N-1 && j==HNAV_N-1?'\\n':' ');
    }
}
"""

def single(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]

def check(source, cases, seed):
    shared = Path(__file__).resolve().parents[1] / "shared"
    rng = random.Random(seed)
    inputs, answers = [], []
    for case in range(cases):
        state = list(map(single, [0, 0, rng.uniform(-3.15, 3.15), rng.uniform(.88, 1.11),
                                  rng.uniform(.77, 1.24), .085, rng.uniform(-.23, .23)]))
        q = [[rng.uniform(-.1, .1) for _ in range(7)] for _ in range(7)]
        p = product(q, list(zip(*q)))
        for i in range(7):
            p[i][i] += .00001
        p = [list(map(single, row)) for row in p]
        distance, wheel, gyro = map(single, (rng.uniform(-4, 18), rng.uniform(-.17, .17), rng.uniform(-.17, .17)))
        valid = case % 2
        side = (-1, 1)[(case//2) % 2]
        inputs.append(" ".join(format(value, ".9g") for value in
                      [distance, wheel, valid, gyro, side]+state+[v for row in p for v in row]))
        ds = .001*distance
        wheel_weight = .015 if valid else 1
        dw, db = side*wheel_weight*wheel, side*wheel_weight*ds
        turn = dw*state[4]+db*state[6]+(1-wheel_weight)*side*gyro
        mid = state[2]+turn/2
        dx, dy = ds*state[3]*math.cos(mid), ds*state[3]*math.sin(mid)
        f = [[float(i == j) for j in range(7)] for i in range(7)]
        f[0][2], f[1][2] = -dy, dx
        f[0][3], f[1][3] = ds*math.cos(mid), ds*math.sin(mid)
        f[0][4], f[1][4], f[2][4] = -.5*dy*dw, .5*dx*dw, dw
        f[0][6], f[1][6], f[2][6] = -.5*dy*db, .5*dx*db, db
        expected = product(product(f, p), list(zip(*f)))
        noise_heading = (6e-8+1e-5*abs(turn) if valid else
                         2.4*(3e-7+.00033*abs(turn)+.00008*abs(ds)))
        for i, noise in enumerate([1.5e-5*abs(ds)+1e-8]*2 + [noise_heading,
                                  1e-8*abs(ds), 8e-7*abs(turn), 0, 2e-6*abs(ds)]):
            expected[i][i] += noise
        answers.append(expected)
    with tempfile.TemporaryDirectory() as temp:
        test = Path(temp)
        (test/"harness.c").write_text(HARNESS, encoding="ascii")
        exe = test/"predict.exe"
        subprocess.run(["gcc", "-O2", "-std=c99", "-DLINECAR_SIM", "-DLINECAR_10CH_4IN",
                        "-I"+str(source.resolve().parent), "-I"+str(shared), str(test/"harness.c"),
                        str(source.resolve()), "-lm", "-o", str(exe)], check=True)
        observed = subprocess.check_output([str(exe)], input=("\n".join(inputs)+"\n").encode("ascii")).splitlines()
    if len(observed) != cases:
        raise ValueError("Incomplete predictions")
    peak = 0.0
    for case, (line, expected) in enumerate(zip(observed, answers)):
        values = list(map(float, line.split()))
        if len(values) != 49 or not all(map(math.isfinite, values)):
            raise ValueError("Invalid covariance")
        peak = max(peak, max(abs(values[i*7+j]-expected[i][j]) for i in range(7) for j in range(7)))
        if any(values[i*7+j] != values[j*7+i] for i in range(7) for j in range(7)):
            raise ValueError("Asymmetric covariance in case "+str(case))
    if peak > 7e-8:
        raise ValueError("Dense-reference error "+str(peak))
    return dict(cases=cases, seed=seed, maximum_absolute_covariance_error=peak)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", type=Path, default=Path(__file__).resolve().parents[1]/"shared/HNav.c")
    p.add_argument("--cases", type=int, default=600)
    p.add_argument("--seed", type=int, default=2371)
    a = p.parse_args()
    if a.cases < 1:
        p.error("--cases must be positive")
    print(json.dumps(check(a.source, a.cases, a.seed), indent=2))
