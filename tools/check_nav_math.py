"""Verify the ARM navigation approximations with double-precision libm on the host."""
from pathlib import Path
import subprocess
import tempfile


CHECK = r'''
#include "HMath.h"
#include <math.h>
#include <stdio.h>
int main(void)
{
    const double pi=acos(-1.0), scales[]={1e-9,.001,1,100,1e6};
    double normal=0,wide=0,angle=0;
    for (int i=0;i<=200000;++i) {
        double t=(i-100000)/100000.0;
        float s,c,x=(float)(3*pi*t),w=(float)(1000*t);
        HMath_SinCos(x,&s,&c);
        normal=fmax(normal,fmax(fabs(s-sin(x)),fabs(c-cos(x))));
        HMath_SinCos(w,&s,&c);
        wide=fmax(wide,fmax(fabs(s-sin(w)),fabs(c-cos(w))));
        for (unsigned j=0;j<5;++j) {
            float a=(float)(scales[j]*cos(t*pi)),b=(float)(scales[j]*sin(t*pi));
            double error=HMath_Atan2(b,a)-atan2(b,a);
            angle=fmax(angle,fabs(remainder(error,2*pi)));
        }
    }
    printf("sin/cos maximum absolute error, +/-3pi: %.9g; +/-1000: %.9g\n",normal,wide);
    printf("atan2 maximum angular error, radians: %.9g\n",angle);
    return !(normal<1.6e-6 && wide<3.2e-5 && angle<1.3e-5 && HMath_Atan2(0,0)==0);
}
'''


if __name__ == "__main__":
    shared = Path(__file__).resolve().parents[1] / "shared"
    with tempfile.TemporaryDirectory(prefix="linecar-nav-math-") as temp:
        folder = Path(temp)
        source, exe = folder/"check.c", folder/"check.exe"
        source.write_text(CHECK, encoding="ascii")
        subprocess.run(["gcc", "-O2", "-std=c99", "-I", str(shared), str(source),
                        "-lm", "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
