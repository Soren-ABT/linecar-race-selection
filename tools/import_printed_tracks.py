"""Convert the unmodified UKMARS print PDFs to physical reflectance and a scoring centreline."""
import argparse
import math
from pathlib import Path

import fitz


MM_PER_POINT = 25.4 / 72
COURSES = {
    "uk-test": ("half-size-line-test-track_847x600.pdf", (400, 75), 0.0),
    "uk-2022": ("2022_half_size_course_1500x1000.pdf", (65, 600), -math.pi/2),
    "uk-2024": ("2024_half_size_course_1750x1150.pdf", (126, 700), -math.pi/2),
}


class Floor:
    def __init__(self, page):
        render = page.get_pixmap(matrix=fitz.Matrix(MM_PER_POINT, MM_PER_POINT),
                                 colorspace=fitz.csGRAY, alpha=False)
        self.width, self.height = render.width, render.height
        self.pixels = render.samples

    def brightness(self, x, y):
        # PDF device pixels sample the centres of millimetre squares.
        x -= .5
        y -= .5
        i, j = math.floor(x), math.floor(y)
        if not (0 <= i < self.width-1 and 0 <= j < self.height-1):
            return 0
        fx, fy = x-i, y-j
        k = j*self.width+i
        top = self.pixels[k]*(1-fx)+self.pixels[k+1]*fx
        k += self.width
        return top*(1-fy)+(self.pixels[k]*(1-fx)+self.pixels[k+1]*fx)*fy

    def packed(self):
        stride = (self.width+7)//8
        mask = bytearray(stride*self.height)
        for y in range(self.height):
            for x, pixel in enumerate(self.pixels[y*self.width:(y+1)*self.width]):
                if pixel >= 128:
                    mask[y*stride+(x>>3)] |= 1 << (x & 7)
        return mask


def middle_of_stripe(floor, x, y, angle):
    nx, ny = -math.sin(angle), math.cos(angle)
    # Search both white-to-dark edges of the same stripe. At a crossing the
    # section widens, so keep the incoming tangent until the edges reappear.
    if floor.brightness(x, y) < 128:
        raise ValueError("Scoring trace left the printed centreline at %.1f, %.1f" % (x, y))
    edges = []
    for direction in (-1, 1):
        last = floor.brightness(x, y)
        for k in range(1, 41):
            off = k*.5*direction
            value = floor.brightness(x+nx*off, y+ny*off)
            if value < 128:
                frac = (last-128)/(last-value)
                edges.append((k-1+frac)*.5*direction)
                break
            last = value
        else:
            return 0.0
    return sum(edges)*.5 if edges[1]-edges[0] <= 13.2 else 0.0


def trace_course(floor, start, angle):
    step = 2.4
    x, y = start
    direction = angle
    points = [start]
    for _ in range(25000):
        c, s = math.cos(direction), math.sin(direction)
        px, py = x+step*c, y+step*s
        offset = middle_of_stripe(floor, px, py, direction)
        px, py = px-s*offset, py+c*offset
        direction += .42*math.atan2(offset, step)
        x, y = px, py
        if len(points) > 350 and math.dist((x,y), start) < 1.6*step and math.cos(direction-angle) > .995:
            return points
        points.append((x, y))
    raise ValueError("Reference loop did not close")


def validate_vectors(page, guide):
    # Check the entire long 10 mm stroke in the original vector file. Following
    # the wrong branch at a crossing can produce a shorter closed loop.
    grid = {}
    for x, y in guide:
        grid.setdefault((int(x//10),int(y//10)), []).append((x,y))
    errors = []
    for drawing in page.get_drawings():
        if drawing['type']!='s' or abs(drawing['width']*MM_PER_POINT-10)>.1:
            continue
        for item in drawing['items']:
            if item[0] not in ('l','c'):
                raise ValueError("Unexpected ten-millimetre stroke type")
            pts=[(p.x*MM_PER_POINT,p.y*MM_PER_POINT) for p in item[1:]]
            length=sum(math.dist(a,b) for a,b in zip(pts,pts[1:]))
            if length<31:  # short start, finish or bend marker
                continue
            steps=math.ceil(length/5)
            for j in range(steps+1):
                t=j/steps
                a=pts
                while len(a)>1:
                    a=[((1-t)*p[0]+t*q[0],(1-t)*p[1]+t*q[1]) for p,q in zip(a,a[1:])]
                (x,y),=a
                i,k=int(x//10),int(y//10)
                nearby=[p for ix in range(i-1,i+2) for iy in range(k-1,k+2) for p in grid.get((ix,iy),())]
                err=min((math.dist((x,y),p) for p in nearby),default=1000)
                errors.append(err)
    if not errors or max(errors)>7:
        raise ValueError("Printed guide misses a source stroke (%.1f mm)" % max(errors,default=1000))
    return len(errors), max(errors)


def convert(name, folder):
    filename,start,angle=COURSES[name]
    with fitz.open(folder/filename) as doc:
        page=doc[0]
        floor=Floor(page)
        points=trace_course(floor,start,angle)
        checked,worst=validate_vectors(page,points)
    length=sum(math.dist(a,b) for a,b in zip(points, points[1:]+points[:1]))
    dest=folder/(name+'.track')
    with dest.open('wb') as out:
        out.write(("PRINTTRACK1 %d %d %d\n" % (floor.width,floor.height,len(points))).encode("ascii"))
        for x,y in points:
            out.write(("%.3f %.3f\n" % (x,y)).encode("ascii"))
        out.write(floor.packed())
    print("%s: %d x %d mm; full lap %.3f m; %d independent source points, maximum separation %.2f mm" %
          (name,floor.width,floor.height,length/1000,checked,worst))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('courses',nargs='*')
    options=parser.parse_args()
    for selection in options.courses or COURSES:
        convert(selection,Path(__file__).resolve().parents[1]/'sim/data/ukmars')
