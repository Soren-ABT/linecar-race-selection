"""Fit assembled vehicle mass and centre of gravity from three contact scales.

Both driven-wheel contacts lie at x=0. x is forward, y right. All scales
and the contact patches must share one plane. Positive tilt raises the named
axis. Support against rolling at the contact plane. Use grams-equivalent
normal-force readings after taring the empty fixture in each orientation.
"""
import argparse
import csv
import json
import math
import statistics


def rows(path):
    with open(path, newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise ValueError("Contact readings must be finite and positive.")
    return number


def fit(scales, track_mm, caster_x_mm, caster_y_mm):
    if not scales or not all(map(math.isfinite, (track_mm, caster_x_mm, caster_y_mm))):
        raise ValueError("Supply scale readings and finite contact coordinates.")
    if track_mm <= 0 or caster_x_mm == 0:
        raise ValueError("The three wheel contacts must enclose a triangle.")
    moments = []
    masses = []
    for row in scales:
        axis = row["tilt_axis"].strip().lower()
        angle = math.radians(float(row["angle_deg"]))
        if axis not in ("flat", "x", "y") or not math.isfinite(angle) or abs(angle) >= math.pi / 2:
            raise ValueError("tilt_axis must be flat, x or y and |angle| < 90 degrees.")
        if axis == "flat" and angle != 0:
            raise ValueError("A flat reading requires angle_deg=0.")
        left, right, caster = (positive(row[k]) for k in ("left_g", "right_g", "caster_g"))
        total = left + right + caster
        masses.append(total / math.cos(angle))
        # COP = cg_xy - cg_height * [tan(tilt_x), tan(tilt_y)].
        moments.append(((math.tan(angle) if axis == "x" else 0,
                         math.tan(angle) if axis == "y" else 0),
                        (caster_x_mm * caster / total,
                         (.5 * track_mm * (right-left) + caster_y_mm * caster) / total)))
    avg = statistics.mean
    mean_t = [avg(t[i] for t, _ in moments) for i in (0, 1)]
    mean_p = [avg(p[i] for _, p in moments) for i in (0, 1)]
    denom = sum((t[i]-mean_t[i])**2 for t, _ in moments for i in (0, 1))
    height = None
    if denom > 1e-12:
        height = -sum((t[i]-mean_t[i])*(p[i]-mean_p[i])
                      for t, p in moments for i in (0, 1)) / denom
        if height < 0:
            raise ValueError("Negative fitted height. Verify the raised-side sign and tared readings.")
    elif any(mean_t):
        raise ValueError("At a single nonzero tilt the horizontal CG and its height are ambiguous.")
    centre = [mean_p[i] + (height or 0)*mean_t[i] for i in (0, 1)]
    residual2 = sum((centre[i]-(height or 0)*t[i]-p[i])**2 for t, p in moments for i in (0, 1))
    mass = avg(masses)
    return dict(readings=len(scales), mass_kg=mass/1000, cg_x_mm=centre[0], cg_y_mm=centre[1],
                cg_height_mm=height, centre_of_pressure_rms_mm=math.sqrt(residual2/len(scales)),
                equivalent_mass_rms_g=math.sqrt(avg((m-mass)**2 for m in masses)))


def fit_friction(readings):
    if not readings:
        raise ValueError("Supply measured positive normal load and longitudinal pull force in newtons.")
    forces = [(positive(r["normal_n"]), positive(r["pull_n"])) for r in readings]
    mu = sum(n*f for n, f in forces)/sum(n*n for n, _ in forces)
    return dict(readings=len(forces), mu=mu, force_rms_n=math.sqrt(
        statistics.mean((f-mu*n)**2 for n, f in forces)))


def self_test():
    data = []
    for axis, deg in (("flat", 0), ("x", 8), ("x", -8), ("y", 7), ("y", -7)):
        theta = math.radians(deg)
        px = -38 - (49*math.tan(theta) if axis == "x" else 0)
        py = 4 - (49*math.tan(theta) if axis == "y" else 0)
        total = 1120*math.cos(theta)
        caster = px*total/-135
        difference = (py*total-8*caster)/66
        data.append(dict(tilt_axis=axis, angle_deg=deg, left_g=(total-caster-difference)/2,
                         right_g=(total-caster+difference)/2, caster_g=caster))
    result = fit(data, 132, -135, 8)
    assert all(abs(result[k]-v) < 1e-9 for k, v in (
        ("mass_kg", 1.12), ("cg_x_mm", -38), ("cg_y_mm", 4), ("cg_height_mm", 49)))
    assert fit(data[:1], 132, -135, 8)["cg_height_mm"] is None
    assert abs(fit_friction([dict(normal_n=4, pull_n=2.4)])["mu"]-.6) < 1e-10
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scales", nargs="?")
    parser.add_argument("--track-mm", type=float)
    parser.add_argument("--caster-x-mm", type=float)
    parser.add_argument("--caster-y-mm", type=float, default=0)
    parser.add_argument("--friction", help="Optional CSV normal_n,pull_n from one tire/surface pair")
    parser.add_argument("--self-test", action="store_true", help="Check known synthetic scale readings")
    args = parser.parse_args()
    try:
        if args.self_test:
            answer = {"synthetic_self_test": self_test()}
        else:
            if not args.scales or args.track_mm is None or args.caster_x_mm is None:
                parser.error("Specify scales.csv, --track-mm and --caster-x-mm.")
            answer = fit(rows(args.scales), args.track_mm, args.caster_x_mm, args.caster_y_mm)
        if args.friction:
            answer["friction"] = fit_friction(rows(args.friction))
    except (KeyError, OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(answer, indent=2, allow_nan=False))
