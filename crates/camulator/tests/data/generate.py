#!/usr/bin/env python3
"""Write the generated gcode test files next to this script.

Standard library only. The output is deterministic. See README.txt for the
stock, zero and tools of each file.

    python3 generate.py [output-directory]
"""
import math
import os
import sys


def n(v):
    """Format a coordinate with at most 3 decimals."""
    s = f"{v:.3f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def header(title, tool):
    return [f"({title})", "G21 G90 G17", f"T{tool} M6", "M3 S10000"]


def pocket_air():
    # 30 x 20 x 4 pocket, 6 mm flat tool. Air: approach from high above,
    # passes above the stock, each layer repeated, passes beyond the stock.
    out = header("3 axis pocket with many air passes", 1)

    def layer(z, label):
        out.append(f"({label})")
        out.append("G0 X18 Y13")
        out.append(f"G1 Z{n(z)} F150")
        ys = [13, 17, 21, 25, 27]
        x_from, x_to = 18, 42
        for i, y in enumerate(ys):
            if i:
                out.append(f"G1 Y{n(y)}")
            out.append(f"G1 X{n(x_to)} F600")
            x_from, x_to = x_to, x_from
        out.append("G0 Z5")

    out.append("G0 Z15")
    layer(3, "air: whole layer above the stock")
    layer(1, "air: second layer above the stock")
    layer(-2, "cut: first depth")
    layer(-2, "air: repeat of the first depth")
    layer(-4, "cut: final depth")
    layer(-4, "air: repeat of the final depth")
    out.append("(air: long feed passes beside the stock)")
    out.append("G0 X-10 Y-10")
    out.append("G1 Z-3 F150")
    out.append("G1 X70 F600")
    out.append("G1 Y50")
    out.append("G1 X-10")
    out.append("G1 Y-10")
    out.append("G0 Z15")
    out.append("M5")
    return out


def arcs_helix():
    out = header("3 axis arcs and helix", 1)
    out.append("(G3 helix into a round pocket, centre 15,20 radius 5)")
    out.append("G0 Z5")
    out.append("G0 X20 Y20")
    out.append("G1 Z0 F150")
    for k in range(1, 5):
        out.append(f"G3 X20 Y20 Z{n(-k)} I-5 J0 F400")
    out.append("(full circle at the bottom)")
    out.append("G3 X20 Y20 I-5 J0")
    out.append("G0 Z5")
    out.append("(G2 arcs by R)")
    out.append("G0 X30 Y10")
    out.append("G1 Z-2 F150")
    out.append("G2 X40 Y20 R10 F400")
    out.append("G2 X50 Y30 R10")
    out.append("(G3 by IJ)")
    out.append("G3 X40 Y35 I-5 J2.5")
    out.append("G0 Z5")
    out.append("(incremental G91)")
    out.append("G0 X8 Y5")
    out.append("G1 Z-1 F150")
    out.append("G91")
    out.append("G1 X10 F400")
    out.append("G2 X10 Y0 I5 J0")
    out.append("G90")
    out.append("G0 Z5")
    out.append("(ball nose, arcs in the XZ and YZ planes)")
    out.append("M5")
    out.append("T2 M6")
    out.append("M3 S10000")
    out.append("G0 X45 Y8")
    out.append("G1 Z0 F150")
    out.append("G18")
    out.append("G2 X55 Z0 I5 K0 F300")
    out.append("G0 Z5")
    out.append("G19")
    out.append("G0 X8 Y28")
    out.append("G1 Z0 F150")
    out.append("G3 Y36 Z0 J4 K0 F300")
    out.append("G17")
    out.append("G0 Z5")
    out.append("M5")
    return out


# 4 axis files: cylinder radius R along X, Z zero on the rotary axis.
R = 10.0


def indexed():
    out = header("4 axis indexed flats on a cylinder", 1)
    for a, depth in [(0, 2), (90, 1.5), (180, 2.5), (270, 1), (315, 1)]:
        out.append(f"(flat at A{a}, depth {n(depth)})")
        out.append(f"G0 Z{n(R + 5)}")
        out.append(f"G0 A{a}")
        out.append("G0 X5 Y-4")
        z = R - depth
        out.append(f"G0 Z{n(R + 1)}")
        out.append(f"G1 Z{n(z)} F150")
        x_to, x_from = 35, 5
        for i, y in enumerate([-4, 0, 4]):
            if i:
                out.append(f"G1 Y{n(y)}")
            out.append(f"G1 X{n(x_to)} F500")
            x_to, x_from = x_from, x_to
    out.append(f"G0 Z{n(R + 5)}")
    out.append("M5")
    return out


def helix_groove():
    out = header("4 axis helical groove, X and A together", 2)
    out.append(f"G0 Z{n(R + 5)}")
    out.append("G0 X5 Y0 A0")
    out.append(f"G1 Z{n(R - 1.5)} F150")
    # 3 turns over 30 mm, one line per 30 degrees.
    steps = 36
    for i in range(1, steps + 1):
        out.append(f"G1 X{n(5 + 30 * i / steps)} A{n(1080 * i / steps)} F900")
    out.append(f"G0 Z{n(R + 5)}")
    out.append("M5")
    return out


def air_toolchange():
    out = header("4 axis runs of air around a tool change", 1)
    safe = R + 5

    def along(z, a, label):
        out.append(f"({label})")
        out.append(f"G1 Z{n(z)} A{a} F200")
        for x in (12, 20, 28, 35):
            out.append(f"G1 X{x} F500")
        for y in (3, -3, 0):
            out.append(f"G1 Y{y}")
        for x in (28, 20, 12, 5):
            out.append(f"G1 X{x}")

    out.append(f"G0 Z{n(safe)}")
    out.append("G0 X5 Y0 A0")
    along(R - 1, 0, "cut")
    along(R + 1, 0, "air: above the stock")
    along(R - 1, 0, "air: repeat of the cut")
    out.append("(cut: lift out, then air while turning)")
    out.append("G1 Z12")
    out.append("G1 X10 A90 Z12")
    out.append("G1 X30 A180 Z13")
    out.append("G1 X20 A270 Z12")
    out.append(f"G0 Z{n(safe)}")
    out.append("M5")
    out.append("T2 M6")
    out.append("M3 S12000")
    out.append("G0 X5 Y0 A90")
    along(R + 0.5, 90, "air: above the stock after the tool change")
    along(R - 2, 90, "cut")
    out.append(f"G0 Z{n(safe)}")
    out.append("M5")
    return out


def inverse_time():
    """G93: every feed line has F = 1 / its minutes. The path is the XYZ
    length, or the degrees where only A turns, so that any F rule agrees."""
    out = header("4 axis in inverse time feed", 1)
    at = {"X": -5.0, "Y": 0.0, "Z": R + 5, "A": 0.0}

    def line(code, feed=None, **to):
        length = math.dist([at[k] for k in "XYZ"], [to.get(k, at[k]) for k in "XYZ"])
        length = length or abs(to.get("A", at["A"]) - at["A"])
        words = [code] + [f"{k}{n(v)}" for k, v in to.items()]
        if feed:
            words.append(f"F{n(feed / length)}")
        at.update(to)
        out.append(" ".join(words))

    out.append(f"G0 Z{n(at['Z'])}")
    out.append("G0 X-5 Y0 A0")
    out.append("G93")
    for a, label in ((0, "a flat"), (180, "the other side")):
        out.append(f"({label}, then back in the air)")
        if a:
            line("G1", 3600, A=a)
        line("G1", 150, Z=R - 1)
        line("G1", 600, X=45)
        line("G1", 600, Z=R + 2)
        line("G1", 600, X=-5)
    out.append("(a helical flat, and the same way back in the air)")
    line("G1", 150, Z=R - 1.5)
    for i in range(1, 9):
        line("G1", 600, X=-5 + 6.25 * i, A=180 + 45 * i)
    for i in range(7, -1, -1):
        line("G1", 600, X=-5 + 6.25 * i, A=180 + 45 * i)
    out.append("(a line in units per minute, in the air)")
    line("G0", Z=R + 2)
    out.append("G94")
    out.append("G1 X45 F900")
    at["X"] = 45.0
    out.append("G93")
    out.append("(a half circle that cuts, then turning in the air)")
    line("G0", X=20, Y=-4)
    line("G1", 150, Z=R - 3)
    out.append(f"G3 X20 Y4 I0 J4 F{n(600 / (4 * math.pi))}")
    at["Y"] = 4.0
    line("G1", 600, Z=R + 5)
    line("G1", 3600, A=900)
    line("G1", 600, X=-5)
    out.append(f"G0 Z{n(R + 5)}")
    out.append("M5")
    return out


def no_air():
    # Every feed move removes material: each pass starts and ends with the
    # tool just touching the end faces of the 60 x 40 x 10 box.
    out = header("3 axis program with no air", 1)
    out.append("G0 Z5")
    for z in (-2, -4):
        x_from, x_to = -3, 63
        for y in (8, 20, 32):
            out.append(f"G0 X{n(x_from)} Y{n(y)}")
            out.append(f"G0 Z{n(z)}")
            out.append(f"G1 X{n(x_to)} F600")
            out.append("G0 Z5")
            x_from, x_to = x_to, x_from
    out.append("M5")
    return out


FILES = {
    "gen_3axis_pocket_air.nc": pocket_air,
    "gen_3axis_arcs_helix.nc": arcs_helix,
    "gen_3axis_no_air.nc": no_air,
    "gen_4axis_indexed.nc": indexed,
    "gen_4axis_helix_groove.nc": helix_groove,
    "gen_4axis_air_toolchange.nc": air_toolchange,
    "gen_4axis_inverse_time.nc": inverse_time,
}


def main():
    where = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
    for name, make in FILES.items():
        with open(os.path.join(where, name), "w", newline="\n") as f:
            f.write("\n".join(make()) + "\n")
        print(name)


if __name__ == "__main__":
    main()
