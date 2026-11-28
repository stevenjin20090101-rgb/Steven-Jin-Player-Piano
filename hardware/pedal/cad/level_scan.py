#!/usr/bin/env python3
# ============================================================================
#  Player Piano - ESP32-S3 self-playing acoustic piano
#  Copyright (c) 2026 Steven Jin <stevenjin20090101@gmail.com>
#  Original author & creator: Steven Jin.
#  Licensed under the MIT License (see LICENSE). This copyright and attribution
#  notice MUST be preserved in all copies or substantial portions of the work.
#  Authorship provenance (Ed25519 fingerprint): eab16a502f679465  - see PROVENANCE.md
# ============================================================================
# Levels Steven's Polycam scan of the school piano's pedals ("Steinway Paddle.obj")
# into the pedal-actuator design frame, so it can sit behind the CAD as a reference:
#
#   X = the player's right, Y = into the piano (lower panel face at Y = 0),
#   Z = up from the floor, millimetres.
#
# The rotation, floor plane and face position were measured from this scan
# (2026-11-28): the case face points at azimuth 121.39 deg in the scan's XZ plane,
# the floor is tilted about 2.6 deg by phone-scan drift, and the lower panel sits at
# u = -0.215 in scan units.
#
# SCALE: the scan came from Polycam's photo mode and is NOT to size. At face value the
# pedal tips are 200+ mm off the floor and the pedals 300 mm apart, with no keyboard
# inside a 965 mm scan, so it reads about 2.5x too big. Pass the true scale once one
# tape measurement is known:  scale = true_mm / scan_mm  (pedal-tip height works: the
# sustain pedal's top at the tip is about 237 scan-mm).
#
#   python3 level_scan.py "Steinway Paddle.obj" scan_leveled.obj [scale] [x_shift_mm]
#
# x_shift moves the scan sideways after scaling so the sustain pedal's press point
# lands on X = 0 (the actuator's origin). At scale 0.4 that is +9 mm.
import math
import sys

def main():
    src, dst = sys.argv[1], sys.argv[2]
    scale = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
    x_shift = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0

    th = math.radians(121.39)
    c, s = math.cos(th), math.sin(th)
    uh = (c, 0.0, s)          # out of the front face, toward the player
    wh = (-s, 0.0, c)         # sideways; the player's right is -wh
    yh = (0.0, 1.0, 0.0)
    a, b, cw = 0.0496, -0.04617, 0.02047   # floor: y = a + b*u + cw*w (scan metres)
    u_face = -0.215

    def add(*vs): return tuple(sum(v[i] for v in vs) for i in range(3))
    def mul(k, v): return tuple(k * x for x in v)
    def dot(p, q): return sum(p[i] * q[i] for i in range(3))
    def cross(p, q):
        return (p[1]*q[2] - p[2]*q[1], p[2]*q[0] - p[0]*q[2], p[0]*q[1] - p[1]*q[0])
    def norm(v):
        n = math.sqrt(dot(v, v))
        return mul(1 / n, v)

    zh = norm(add(yh, mul(-b, uh), mul(-cw, wh)))      # floor normal
    right = mul(-1, wh)
    xh = norm(add(right, mul(-dot(right, zh), zh)))
    yh2 = cross(zh, xh)
    assert dot(yh2, uh) < 0, "Y must point into the piano"
    origin = add(mul(u_face, uh), mul(a + b * u_face, yh))

    k = 1000.0 * scale
    nv = 0
    with open(src) as f, open(dst, "w") as o:
        o.write("# Steinway pedal scan, levelled; mm; X right, Y into piano, Z up; "
                "scale %.4f, x shift %.1f mm\n" % (scale, x_shift))
        for line in f:
            if line.startswith("v "):
                p = tuple(float(t) for t in line.split()[1:4])
                d = add(p, mul(-1, origin))
                o.write("v %.2f %.2f %.2f\n" % (dot(d, xh) * k + x_shift,
                                                dot(d, yh2) * k, dot(d, zh) * k))
                nv += 1
            elif line.startswith("f "):
                o.write("f " + " ".join(t.split("/")[0] for t in line.split()[1:]) + "\n")
    print("vertices", nv, "scale", scale, "x shift", x_shift)

if __name__ == "__main__":
    main()
