#!/usr/bin/env python3
"""Check refsim (through rs274) against volumes worked out by hand.

    volumes.py PREFIX OUT [--cell C]        (default 0.05; standard library only)

Every case compares the removed volume and its centroid, for each dexel
direction refsim produces, with a closed formula. Exit code 0 if all agree.
"""
import argparse
import math
import re
import sys

sys.dont_write_bytecode = True  # keep __pycache__ out of the repository
from run import Tools  # noqa: E402

PI = math.pi


def integral(f, a, b, n=20000):
    h = (b - a) / n
    return sum(f(a + (i + 0.5) * h) for i in range(n)) * h


def off_axis(sense):
    """Flat 4 cutter at Y5, tip Z6, right along a radius 10 cylinder at A90."""
    depth = lambda y: math.sqrt(100 - y * y) - 6
    area = integral(depth, 3, 7)
    yc = integral(lambda y: y * depth(y), 3, 7) / area          # in the machine
    zc = integral(lambda y: (100 - y * y - 36) / 2, 3, 7) / area
    # +A turns the stock right handed about +X: (y, z) -> (-z, y) at A90.
    # Undoing that puts the machine point (y, z) at stock (z, -y).
    stock = (zc, -yc) if sense == "stock" else (-zc, yc)
    return 40 * area, (20, *stock)


def plunge(radius, depth):
    """Volume and centroid height of a solid of revolution below Z0."""
    v = integral(lambda h: PI * radius(h) ** 2, 0, depth)
    return v, (12, 9, integral(lambda h: PI * radius(h) ** 2 * (h - depth), 0, depth) / v)


def tapered(h):
    """Tip diameter 1, 10 degrees half angle, diameter 2.4: cone on a ball."""
    a = math.radians(10)
    join = 0.5 * (1 - math.sin(a))
    if h < join:
        return math.sqrt(0.25 - (0.5 - h) ** 2)
    return min(1.2, 0.5 * math.cos(a) + (h - join) * math.tan(a))


BOX = "stock box 0 0 -5 30 20 0"
ROD = "stock cylinder 0 40 10"

# name, job lines, program body, volume, centroid (None: not checked)
CASES = [
    ("slot_through", [BOX, "tool 1 flat 4"],
     "G0 X-5 Y10\nG1 Z-2 F100\nG1 X35",
     30 * 4 * 2, (15, 10, -1)),
    ("slot_round_ends", [BOX, "tool 1 flat 4"],
     "G0 X8 Y10\nG1 Z-2 F100\nG1 X22",
     (14 * 4 + PI * 4) * 2, (15, 10, -1)),
    ("plunge_flat", [BOX, "tool 1 flat 6"],
     "G0 X12 Y9\nG1 Z-3 F100",
     PI * 9 * 3, (12, 9, -1.5)),
    ("plunge_ball", [BOX, "tool 1 ball 6"],
     "G0 X12 Y9\nG1 Z-4 F100",
     PI * 9 * 1 + 2 / 3 * PI * 27,
     # cylinder from z -1 to 0, hemisphere below with centroid 3/8 r under it
     (12, 9, -(PI * 9 * 0.5 + 2 / 3 * PI * 27 * (1 + 3 * 3 / 8)) / (PI * 9 + 2 / 3 * PI * 27))),
    ("plunge_v", [BOX, "tool 1 v 6 90"],
     "G0 X12 Y9\nG1 Z-4 F100",
     *plunge(lambda h: min(h, 3), 4)),
    ("plunge_taper", [BOX, "tool 1 taper 1 10 2.4"],
     "G0 X12 Y9\nG1 Z-5 F100",
     *plunge(tapered, 5)),
    # turned down to radius 8 over the cutter's width
    ("full_turn", [ROD, "sense stock", "tool 1 flat 6"],
     "G0 X20 Y0 A0\nG1 Z8 F100\nG1 A360",
     PI * (100 - 64) * 6, (20, 0, 0)),
    ("off_axis_stock", [ROD, "sense stock", "tool 1 flat 4"],
     "G0 A90\nG0 X-5 Y5\nG1 Z6 F100\nG1 X45",
     *off_axis("stock")),
    ("off_axis_tool", [ROD, "sense tool", "tool 1 flat 4"],
     "G0 A90\nG0 X-5 Y5\nG1 Z6 F100\nG1 X45",
     *off_axis("tool")),
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("prefix")
    ap.add_argument("out")
    ap.add_argument("--cell", type=float, default=0.05)
    args = ap.parse_args()
    tools = Tools(args.prefix, args.out)
    bad = 0
    for name, job, body, volume, centroid in CASES:
        base = f"{tools.out}/{name}"
        with open(base + ".job", "w") as f:
            f.write("\n".join(job) + "\n")
        with open(base + ".nc", "w") as f:
            f.write(f"G21 G90 G17\nT1 M6\nG0 Z15\n{body}\nG0 Z15\nM2\n")
        canon = tools.canon(base + ".nc", job, name)
        report = tools.ref("sim", base + ".job", canon, base + ".dex", "--cell", str(args.cell))
        print(f"== {name}: by hand {volume:.3f} mm3, centroid "
              + " ".join(f"{v:.3f}" for v in centroid))
        for line in report.splitlines():
            m = re.match(r"dexels (\w): removed (\S+) mm3 \(by rapids (\S+)\) centroid (.*)", line)
            got = float(m[2])
            error = (got - volume) / volume
            off = max(abs(float(a) - b) for a, b in zip(m[4].split(), centroid))
            ok = abs(error) < 0.005 and off < 0.03 and float(m[3]) == 0
            bad += not ok
            print(f"   {m[1]} dexels {got:10.3f} mm3 {100 * error:+.3f} %  centroid {m[4]}"
                  f"  {'ok' if ok else 'WRONG'}")
    print("all agree" if not bad else f"{bad} disagree")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
