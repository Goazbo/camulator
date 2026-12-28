#!/usr/bin/env python3
"""Does "camulator optimize" leave the same stock? Random programs, judged by
rs274 and refsim alone. Standard library only.

    fuzz.py PREFIX OUTDIR --camulator BINARY --seconds N [--seed S] [--jobs DIR]

PREFIX is the directory given to setup.sh. A seed is one case: program, stock,
tools, machine and settings. "--seed S --seconds 0" runs that case alone.
With --jobs DIR the camulator job files (*.json) of DIR are checked first, as
they are. A difference that the voxels may be too coarse for is tried again
with smaller ones, up to RETRIES times; if one passes, the case is only counted.
Any other failure is made smaller and written to OUTDIR/fail/. Exit status 1
when there is one.

The generator does not use camulator's. See README.txt.
"""
import argparse
import glob
import json
import math
import multiprocessing
import os
import random
import re
import resource
import shutil
import struct
import subprocess
import sys
import time
import traceback
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
import e2e  # noqa: E402
import run  # noqa: E402

MEMORY = 1 << 30  # per process, for everything it starts too
WORKERS = 4
# refsim, mm. compare forgives a difference where both results have a surface
# within one cell, so it sees a pass that is deeper than cell + TOLERANCE.
# Turning work needs dexels in three directions and many more poses.
CELL_FLAT, CELL_TURN = 0.03, 0.045
FINEST = 0.01  # mm, the smallest voxel of a retry
# A corner cut off at a, b, c along the axes misses the nearest voxel center, at
# x, y, z from it, when x / a + y / b + z / c > 1. The center is half a voxel from
# the side of the stock, or up to a whole one where the last voxel sticks out.
MISSED = 3
RETRIES = 3    # each with a smaller voxel than the one before
# Between refsim's poses. A pointed cutter leaves ridges between them of up to
# STEP / 2 / tan(half angle), 0.06 mm at 30 degrees, at places that move when a
# line is split: a difference only counts when it stays with FINE_STEP.
STEP, FINE_STEP = 0.03, 0.003
# Rounding of the output is at most 0.0005 mm a coordinate, rs274 prints 4
# decimals. 0.008 is far above that and far below a missing pass.
TOLERANCE = 0.008
RAPID_SLACK = 0.01   # mm3
SHRINK_SECONDS = 120


# ------------------------------------------------------------------ generator

def num(rng, value, decimals=None):
    """A number as a CAM program writes it."""
    d = rng.choice((3, 3, 3, 4, 2, 5)) if decimals is None else decimals
    text = f"{value:.{d}f}"
    if "." in text and rng.random() < 0.5:
        text = text.rstrip("0").rstrip(".")
    return "0" if text in ("-0", "-0.0", "-0.000") else text


class Program:
    """Lines of gcode, and where the machine is after them, as the program
    states it: without the G92 shift."""

    def __init__(self, rng, box, safe, rotary, own_feed):
        self.rng, self.safe, self.rotary = rng, safe, rotary
        # G0 has a speed of its own, and Smoothieware ignores numbered and lower
        # case lines: refused for it.
        self.own_feed = own_feed
        self.x0, self.x1, self.y0, self.y1, self.z0, self.z1 = box
        self.lines = []
        self.pos = {"X": 0.0, "Y": 0.0, "Z": self.z1 + 30, "A": 0.0}
        self.feed = 0
        self.motion = None  # of the last line, when it was a move

    def add(self, line):
        self.lines.append(line)
        self.motion = None

    def move(self, g, feed=None, **axes):
        """A G0 or G1 to absolute places. A move of the same kind as the line
        before often has no G word."""
        rng = self.rng
        words = [] if self.motion == g and rng.random() < 0.4 else [f"G{g}" if rng.random() < 0.9 else f"G0{g}"]
        for axis, value in axes.items():
            text = num(rng, value)
            words.append(axis + text)
            self.pos[axis] = float(text)
        if feed is not None and g == 1:
            words.append(f"F{feed}")
            self.feed = feed
        if g == 0 and rng.random() < (0.3 if self.own_feed else 0.05):
            # for G1 too, unless this machine's G0 has a speed of its own
            words.append(f"F{self.new_feed()}")
        line = " ".join(words)
        if rng.random() < 0.05 and not self.own_feed:
            line = line.lower()
        if rng.random() < 0.05:
            line = line.replace(" ", "")
        if rng.random() < 0.04 and not self.own_feed:
            line = f"N{rng.randrange(1, 9999)} {line}"
        if rng.random() < 0.04:
            line += " (cut)" if rng.random() < 0.5 else " ; cut"
        self.add(line)
        self.motion = g

    def new_feed(self):
        return self.rng.choice((100, 200, 300, 450, 600, 900, 1500))

    def approach(self, x, y, z):
        """Retract, travel, and go down to z with a feed move."""
        self.move(0, Z=self.safe)
        self.move(0, X=x, Y=y)
        above = min(self.safe, self.z1 + self.rng.choice((0.5, 1, 2)))
        if z < above:
            self.move(0, Z=above)
        self.move(1, feed=self.new_feed(), Z=z)

    def depth(self, thin):
        """A height in or on the stock. thin: the thinnest pass of this case."""
        r = self.rng
        return self.z1 - r.choice((thin, 2 * thin, 0.5, 1.0, r.uniform(thin, 2.0)))

    def beyond(self):
        return self.rng.choice((0.0, 0.3, 1.0, 3.0, self.rng.uniform(2, 12)))

    def sometimes_between(self):
        """Lines that are not moves, between moves."""
        r = self.rng
        if self.own_feed and r.random() < 0.02:
            self.add(f"G0 F{self.new_feed()}")
        if r.random() < 0.06:
            self.add(r.choice(("M8", "M9", "G4 P0.1", "M3 S9000", "", "(layer)", "G40",
                               f"F{self.new_feed()}", "S8000")))
        if self.lines and self.lines[-1].startswith("F"):
            self.feed = int(self.lines[-1][1:])


def block_raster(p, thin):
    r = p.rng
    z = p.depth(thin)
    along, across = ("X", "Y") if r.random() < 0.7 else ("Y", "X")
    lo = (p.x0, p.x1) if along == "X" else (p.y0, p.y1)
    side = (p.y0, p.y1) if along == "X" else (p.x0, p.x1)
    start, end = lo[0] - p.beyond() - 1, lo[1] + p.beyond() + 1
    at = r.uniform(side[0] - 2, (side[0] + side[1]) / 2)
    step = r.uniform(0.3, 3.0)
    zigzag = r.random() < 0.6
    p.approach(**{"x" if along == "X" else "y": start, "y" if along == "X" else "x": at, "z": z})
    feed = p.new_feed()
    for i in range(r.randrange(2, 6)):
        to = end if (i % 2 == 0 or not zigzag) else start
        p.move(1, feed=feed, **{along: to})
        p.sometimes_between()
        at += step
        if zigzag:
            p.move(1, **{across: at})
        else:
            p.move(0, Z=r.choice((p.safe, p.z1 + 0.3)))
            p.move(0, **{along: start, across: at})
            p.move(1, feed=feed, Z=z)
    if r.random() < 0.4:
        # the same ground again, a hair deeper or not at all
        z2 = z - r.choice((0.0, thin, -thin, 0.5))
        p.approach(start, at - step, z2) if along == "X" else p.approach(at - step, start, z2)
        p.move(1, feed=p.new_feed(), **{along: end})
        p.move(1, **{across: at - 2 * step})
        p.move(1, **{along: start})


def block_air(p, thin):
    """Feed moves that may or may not touch anything."""
    r = p.rng
    p.move(0, Z=p.safe)
    p.move(0, X=r.uniform(p.x0 - 8, p.x1 + 8), Y=r.uniform(p.y0 - 8, p.y1 + 8))
    feed = p.new_feed()
    for _ in range(r.randrange(2, 10)):
        axes = {}
        for axis in r.choice((("X",), ("Y",), ("X", "Y"), ("X", "Y", "Z"), ("Z",))):
            if axis == "X":
                axes[axis] = r.uniform(p.x0 - 8, p.x1 + 8)
            elif axis == "Y":
                axes[axis] = r.uniform(p.y0 - 8, p.y1 + 8)
            else:
                axes[axis] = r.choice((p.safe, p.z1 + 0.1, p.z1 + 1, p.z1,
                                       p.z1 - thin, p.z1 - 1))
        p.move(1, feed=feed, **axes)
        p.sometimes_between()


def arc(p, plane, cu, cv, radius, start, sweep, third=None, use_r=False, feed=None):
    """An arc about (cu, cv) in the plane, from angle start by sweep, which is
    positive for counterclockwise. The machine must be at its start."""
    r = p.rng
    u, v, cu_word, cv_word = {17: ("X", "Y", "I", "J"), 18: ("Z", "X", "K", "I"),
                              19: ("Y", "Z", "J", "K")}[plane]
    w = {17: "Z", 18: "Y", 19: "X"}[plane]
    end = start + sweep
    eu, ev = cu + radius * math.cos(end), cv + radius * math.sin(end)
    words = [f"G{3 if sweep > 0 else 2}"]
    full = abs(abs(sweep) - 2 * math.pi) < 1e-9
    values = {}
    if not full:
        values[u], values[v] = eu, ev
    if third is not None:
        values[w] = third
    for axis in "XYZ":
        if axis in values:
            text = f"{values[axis]:.4f}"
            words.append(axis + text)
            p.pos[axis] = float(text)
    if use_r and not full and abs(sweep) < 2.8:
        words.append(f"R{radius:.4f}")
    else:
        offsets = {cu_word: cu - p.arc_from[0], cv_word: cv - p.arc_from[1]}
        words += [f"{k}{offsets[k]:.4f}" for k in "IJK" if k in offsets]
    if feed or r.random() < 0.2:
        p.feed = feed or p.new_feed()
        words.append(f"F{p.feed}")
    p.add(" ".join(words))


def block_arcs(p, thin):
    """Circles and half circles and helices in any plane, chained."""
    r = p.rng
    plane = r.choice((17, 17, 17, 18, 19))
    radius = r.uniform(0.6, 6.0)
    cx, cy = r.uniform(p.x0 - 2, p.x1 + 2), r.uniform(p.y0 - 2, p.y1 + 2)
    z = p.depth(thin)
    u, v = {17: ("X", "Y"), 18: ("Z", "X"), 19: ("Y", "Z")}[plane]
    if plane == 17:
        center = {"X": cx, "Y": cy}
        angle = r.uniform(0, 2 * math.pi)
    else:
        # an upright arc that dips into the top
        zc = p.z1 + r.uniform(0.0, radius - thin)
        center = {"X": cx, "Y": cy, "Z": zc}
        angle = -math.pi / 2 - r.uniform(0.3, 1.5) if plane == 19 else math.pi + r.uniform(0.3, 1.5)
    cu, cv = center[u], center[v]
    su, sv = cu + radius * math.cos(angle), cv + radius * math.sin(angle)
    # the start, as written
    su, sv = round(su, 4), round(sv, 4)
    radius = math.hypot(su - cu, sv - cv)
    angle = math.atan2(sv - cv, su - cu)
    at = {"X": cx, "Y": cy, "Z": z}
    at[u], at[v] = su, sv
    p.move(0, Z=p.safe)
    p.add(f"G0 X{at['X']:.4f} Y{at['Y']:.4f}")
    p.add(f"G1 Z{at['Z']:.4f} F{p.new_feed()}")
    p.pos.update({k: round(at[k], 4) for k in "XYZ"})
    p.add(f"G{plane}")
    helix = r.random() < 0.4
    turn = p.rotary and r.random() < 0.2
    relative = r.random() < 0.15
    if relative:
        p.add("G91")
    for i in range(r.randrange(1, 5)):
        if plane == 17:
            sweep = r.choice((2 * math.pi, math.pi, r.uniform(0.2, 6.0))) * r.choice((1, -1))
        else:
            # to the mirror side under the center, and back
            down = -math.pi / 2 if plane == 19 else math.pi
            sweep = 2 * ((down - angle + math.pi) % (2 * math.pi) - math.pi)
            if abs(sweep) < 0.1:
                sweep = 0.5
        p.arc_from = (p.pos[u], p.pos[v])
        third = None
        if helix:
            w = {17: "Z", 18: "Y", 19: "X"}[plane]
            third = p.pos[w] + (r.uniform(-0.6, 0.3) if plane == 17 else r.uniform(-2, 2))
        before = dict(p.pos)
        arc(p, plane, cu, cv, radius, angle, sweep, third, use_r=r.random() < 0.2 and not p.own_feed)
        if relative:
            # the same arc, its end written from where it starts
            words = p.lines[-1].split()
            for j, word in enumerate(words):
                if word[0] in "XYZ":
                    words[j] = f"{word[0]}{float(word[1:]) - before[word[0]]:.4f}"
            p.lines[-1] = " ".join(words)
        if turn:
            a = p.pos["A"] + r.choice((30, -90, 360))
            p.lines[-1] += f" A{num(r, a - p.pos['A'] if relative else a, 3)}"
            p.pos["A"] = a
        angle += sweep
        p.sometimes_between()
        if r.random() < 0.15 and not relative:
            # a line without a G word stays an arc of the same kind
            p.arc_from = (p.pos[u], p.pos[v])
            half = math.pi if sweep > 0 else -math.pi
            end = angle + half
            eu, ev = cu + radius * math.cos(end), cv + radius * math.sin(end)
            names = {"X": "I", "Y": "J", "Z": "K"}
            line = (f"{u}{eu:.4f} {v}{ev:.4f} {names[u]}{cu - p.pos[u]:.4f} "
                    f"{names[v]}{cv - p.pos[v]:.4f}")
            if plane == 17 and p.lines[-1].startswith(("G2", "G3")):
                p.add(line)
                p.pos.update({u: round(eu, 4), v: round(ev, 4)})
                angle = end
    if relative:
        p.add("G90")
    p.add("G17")


def block_g91(p, thin):
    r = p.rng
    # half the time it starts in the air, dips into the stock and comes out
    # again: an edit then begins or ends in the middle of the stretch
    air = r.random() < 0.5
    z = p.z1 + r.choice((0.3, 1.0)) if air else p.depth(thin)
    p.approach(r.uniform(p.x0 - 6, p.x0), r.uniform(p.y0, p.y1), z)
    p.add("G91")
    feed = p.new_feed()
    count = r.randrange(4, 14)
    dip = r.randrange(2, count) if air else -1
    for i in range(count):
        if i == dip:
            down = p.depth(thin) - p.pos["Z"]
            p.add(f"G1 Z{down:.3f} F{feed}")
            p.pos["Z"] += round(down, 3)
            p.feed = feed
        axes = {"X": r.uniform(1, 10) * r.choice((1, 1, -1))}
        if r.random() < 0.4:
            axes["Y"] = r.uniform(-3, 3)
        if r.random() < 0.15:
            axes["Z"] = r.choice((thin, -thin, 1.5, -1.5))
        words = ["G1"]
        for k, value in axes.items():
            text = num(r, value)
            words.append(k + text)
            p.pos[k] += float(text)
        if r.random() < 0.3:
            words.append(f"F{feed}")
        if not p.feed:
            words.append(f"F{feed}")
        p.feed = feed
        p.add(" ".join(words))
        p.sometimes_between()
    p.add("G90")


def block_turn(p, thin):
    """Turning work: along X and about A, at any mix."""
    r = p.rng
    top = r.choice((p.z1 - thin, p.z1 - 0.5, p.z1 - 1, p.z1 + 0.5, p.safe, p.z1 - 2 * thin))
    p.approach(r.uniform(p.x0 - 4, p.x1), r.choice((0.0, r.uniform(-3, 3))), top)
    feed = p.new_feed()
    a = p.pos["A"]
    for _ in range(r.randrange(2, 7)):
        kind = r.randrange(5)
        a += r.choice((90, 180, 360, 720, r.uniform(-400, 400)))
        if kind == 0:
            p.move(1, feed=feed, A=a)
        elif kind == 1:
            p.move(1, feed=feed, X=r.uniform(p.x0 - 4, p.x1 + 4), A=a)
        elif kind == 2:
            p.move(1, feed=feed, X=r.uniform(p.x0 - 4, p.x1 + 4), Y=r.uniform(-4, 4),
                   Z=r.choice((p.safe, p.z1 - thin, p.z1 - 1, p.z1 + 1)), A=a)
        elif kind == 3:
            # out into the air, turn there, and back
            p.move(1, feed=feed, Z=p.safe)
            p.move(1, A=a + r.choice((720, 1800, -1080)))
            p.move(1, X=r.uniform(p.x0, p.x1))
            p.move(1, Z=top)
        else:
            p.move(1, feed=feed, X=r.uniform(p.x0 - 4, p.x1 + 4))
        a = p.pos["A"]
        p.sometimes_between()
    if r.random() < 0.3:
        p.move(0, Z=p.safe)
        p.move(0, A=r.choice((0.0, a % 360, a - 3600)))


def block_index(p, thin):
    """Turn the stock in the clear, then flat work."""
    r = p.rng
    p.move(0, Z=p.safe)
    p.move(0, A=r.choice((0, 90, 180, 270, 360, 450, -90, 45, 1080, r.uniform(-720, 720))))
    r.choice((block_raster, block_raster, block_arcs, block_g91))(p, thin)


def block_toolchange(p, thin):
    r = p.rng
    p.move(0, Z=p.safe)
    p.add(r.choice(("T2 M6", "M6 T2", "T1 M6")))
    # where the machine is after it is not known to camulator: state it, or some
    if r.random() < 0.4:
        partial_axes(p)
        return
    p.add(f"G0 Z{num(r, p.safe, 3)}")
    p.pos["Z"] = float(p.lines[-1].split("Z")[1])
    p.move(0, X=r.uniform(p.x0, p.x1), Y=r.uniform(p.y0, p.y1))
    if p.rotary:
        p.move(0, A=p.pos["A"])


def partial_axes(p):
    """G0 that each state some axes only, as may follow a tool change."""
    r = p.rng
    for _ in range(r.randrange(1, 4)):
        axis = r.choice("XYZA" if p.rotary else "XYZ")
        to = {"X": lambda: r.uniform(p.x0 - 4, p.x1 + 4), "Y": lambda: r.uniform(p.y0, p.y1),
              "Z": lambda: r.choice((p.safe, p.z1 - 1)), "A": lambda: r.uniform(-400, 400)}[axis]()
        p.move(0, **{axis: to})


def one_pass(p, y, z):
    """Along X at this Y and depth, the tool left down at its end."""
    p.move(0, Z=p.safe)
    p.move(0, X=p.x0 - p.beyond() - 1, Y=y)
    p.move(1, feed=p.new_feed(), Z=z)
    p.move(1, X=p.x1 + p.beyond() + 1)


def block_changed(p, thin):
    """A tool change while the tool is down, then G0 that do not say Z and so
    may cut, then a pass where they seem to have cut."""
    r = p.rng
    y, z = r.uniform(p.y0, p.y1), p.depth(thin)
    one_pass(p, y, z)
    if r.random() < 0.25:
        p.move(0, Z=p.safe)
    narrow, wide = p.by_width
    p.add(r.choice((f"T{wide} M6", f"M6 T{wide}", "T1 M6")))
    beside = y if r.random() < 0.25 else r.uniform(p.y0, p.y1)
    if r.random() < 0.75:
        p.move(0, X=p.x0 - 4, Y=beside)
        p.move(0, X=p.x1 + 4)
    else:
        partial_axes(p)
    p.move(0, Z=p.safe)
    if r.random() < 0.75:
        p.add(f"T{narrow} M6")
    p.move(0, Z=p.safe)
    # stated again, or nothing after the change is edited
    if p.rotary and r.random() < 0.75:
        p.move(0, A=p.pos["A"])
    one_pass(p, y if r.random() < 0.3 else beside, z)
    p.move(0, Z=p.safe)


def block_g92(p, thin):
    r = p.rng
    axes = r.choice((("X",), ("X", "Y"), ("Y",), ("A",) if p.rotary else ("X",), ("Z",)))
    words = ["G92"]
    for axis in axes:
        value = round(r.choice((0.0, r.uniform(-5, 5))), 3)
        words.append(f"{axis}{value}")
        shift = p.pos[axis] - value
        p.pos[axis] = value
        if axis == "X":
            p.x0, p.x1 = p.x0 - shift, p.x1 - shift
        elif axis == "Y":
            p.y0, p.y1 = p.y0 - shift, p.y1 - shift
        elif axis == "Z":
            p.z0, p.z1, p.safe = p.z0 - shift, p.z1 - shift, p.safe - shift
    p.add(" ".join(words))


def block_home(p, thin):
    r = p.rng
    p.move(0, Z=p.safe)
    if r.random() < 0.6:
        p.add("G28")
        p.pos.update({"X": 0.0, "Y": 0.0, "Z": 200.0, "A": 0.0})
    else:
        p.add("G53 G0 Z150")
        p.pos["Z"] = 150.0
    p.add(f"G0 Z{p.safe:.3f}" if r.random() < 0.5 else f"G90 G0 Z{p.safe:.3f}")
    p.pos["Z"] = round(p.safe, 3)
    p.move(0, X=r.uniform(p.x0, p.x1), Y=r.uniform(p.y0, p.y1))
    if p.rotary:
        p.move(0, A=p.pos["A"])


def tool(rng):
    kind = rng.choice(("flat", "flat", "flat", "ball", "ball", "v", "taper"))
    if kind in ("flat", "ball"):
        return kind, [rng.choice((0.4, 0.8, 1.0, 2.0, 3.0, 3.175, round(rng.uniform(0.5, 4), 3)))]
    if kind == "v":
        v = [rng.choice((2.0, 3.0, 4.0)), rng.choice((30.0, 60.0, 90.0))]
        if rng.random() < 0.5:
            v.append(rng.choice((0.1, 0.5)))
        return kind, v
    return kind, [rng.choice((0.3, 0.5, 1.0)), rng.choice((3.0, 10.0, 20.0)), 3.0]


def random_machine(r, machine):
    machine["rotary"]["feed_rule"] = {"extra": r.choice((0.0, 30.0)),
                                      "min_radius": r.choice((0.5, 1.0, 5.0)),
                                      "rotary_only_max": r.choice((60.0, 360.0, 3600.0))}
    if r.random() < 0.5:
        machine["rotary"]["feed_rule"] = r.choice(("Path", "AllAxes"))
    machine["max_rate"] = [r.choice((800.0, 1200.0, 5000.0)), r.choice((800.0, 1200.0, 5000.0)),
                           r.choice((300.0, 600.0, 2000.0)), r.choice((360.0, 1800.0, 36000.0))]
    machine["rapid_is_straight"] = r.random() < 0.75
    machine["rotary"]["endless"] = r.random() < 0.5
    machine["decimals"] = r.choice((2, 3, 3, 4))
    machine["dialect"] = {"drop_turns": "G92.4 A0 S0" if r.random() < 0.3 else None,
                          "return_a": "G92.4 A0 R0" if r.random() < 0.3 else None,
                          "max_line_length": r.choice((None, None, 63, 48)),
                          "firmware": "Smoothieware" if r.random() < 0.5 else "Standard"}
    # The community Makera firmware
    if machine["dialect"]["firmware"] == "Smoothieware" and r.random() < 0.5:
        seek = r.choice((800.0, 2000.0, 3000.0))
        machine["dialect"]["firmware"] = {"MakeraCommunity": {"seek_rate": seek}}
        if r.random() < 0.6:
            machine["rotary"]["feed_rule"] = "SurfaceSpeed"


def generate(seed, profiles):
    """(camulator job, refsim job text, notes) of a seed."""
    r = random.Random(seed)
    turning = r.random() < 0.4
    length = r.uniform(8, 14 if turning else 22)
    width = r.uniform(6, 10 if turning else 18)
    height = r.uniform(3, 7)
    thin = r.choice((0.1, 0.1, 0.15, 0.3, 0.5))
    if length * width * height < 700 and r.random() < 0.3:
        thin = 0.05
    zx = r.choice((0.0, round(r.uniform(-3, 3), 3)))
    zy = r.choice((0.0, 0.0, round(r.uniform(-2, 2), 3), round(width / 2, 3)))
    cylinder = turning and r.random() < 0.35
    surface = r.random() < (0.3 if turning else 0.8)
    x0, x1 = round(-zx, 4), round(-zx + length, 4)
    if cylinder:
        radius = width / 2
        axis_y = -zy
        axis_z = -radius if surface else 0.0
        stock = ("cylinder", [x0, x1, radius, axis_y, axis_z])
        box = (x0, x1, axis_y - radius, axis_y + radius, axis_z - radius, axis_z + radius)
        reach = radius + max(0.0, axis_z)
    else:
        zero_z = height if surface else height / 2
        y0, y1 = round(-width / 2 - zy, 4), round(width / 2 - zy, 4)
        z0, z1 = (round(-zero_z, 4), round(height - zero_z, 4))
        stock = ("box", [x0, y0, z0, x1, y1, z1])
        box = (x0, x1, y0, y1, z0, z1)
        reach = max(math.hypot(y, z) for y in (y0, y1) for z in (z0, z1))
    # camulator's lowest retract height, turning or not: 0.5 over the largest
    # radius of the stock, as far from the rotary axis as its middle is.
    center = e2e.stock_frame({"stock": stock})[1]
    radius = stock[1][2] if cylinder else math.hypot(box[3] - box[2], box[5] - box[4]) / 2
    lowest = (stock[1][4] if cylinder else 0.0) + radius + math.hypot(*center) + 0.5
    safe = round(max(reach if turning else box[5], lowest) + r.choice((1.0, 2.0, 5.0)), 2)
    tools = {1: tool(r), 2: tool(r)}
    refjob = {"stock": stock, "sense": r.choice(("stock", "tool")), "tools": tools,
              "start_tool": None}

    # A machine as it is shipped, or one with random settings.
    profile = r.choice(sorted(profiles)) if r.random() < 0.4 else None
    machine = json.loads(json.dumps(profiles[profile or "makera-z1-pro"]))
    if profile:
        refjob["sense"] = "stock" if machine["rotary"]["reversed"] else "tool"
    else:
        random_machine(r, machine)
    dialect = machine["dialect"]
    own, seek = e2e.own_feed(dialect), e2e.seek_rate(dialect)
    drop, back = [turning and dialect.get(k) for k in ("drop_turns", "return_a")]

    p = Program(r, box, safe, turning, own)
    # by the widest that each cuts
    p.by_width = sorted(tools, key=lambda n: tools[n][1][2 if tools[n][0] == "taper" else 0])
    p.add("G21 G90 G17 G94")
    # Now and then the only A of the program is stated from an unknown place,
    # where it is no move.
    once_a = not turning and r.random() < 0.12
    if once_a:
        p.add("G28")
    p.add("T1 M6")
    if once_a:
        p.add(f"G0 X{num(r, box[0] - 3, 3)} Y{num(r, box[2], 3)} Z{safe} A{r.choice((0, 45, 90, 180, -90))}")
    else:
        p.add(f"G0 Z{safe}")
        p.add(f"G0 X{num(r, box[0] - 3, 3)} Y{num(r, box[2], 3)}" + (" A0" if turning else ""))
    p.pos.update({"Z": safe, "X": round(box[0] - 3, 3), "Y": round(box[2], 3)})
    p.add(f"F{p.new_feed()}")
    p.feed = int(p.lines[-1][1:])
    header = len(p.lines)
    blocks = [block_raster] * 4 + [block_air] * 2 + [block_arcs] * 3 + [block_g91] * 2
    if turning:
        blocks += [block_turn] * 6 + [block_index] * 3
    # Some programs are nearly all of these: among other blocks, what a G0 seemed
    # to cut after a tool change is seldom all that keeps a later pass in air.
    if r.random() < 0.15:
        blocks = [block_changed]
    g92 = r.random() < 0.12
    if once_a:
        block_changed(p, thin)
    for _ in range(r.randrange(2, 6)):
        if r.random() < 0.2:
            r.choice((block_toolchange, block_changed))(p, thin)
        if not g92 and r.random() < 0.05:
            block_home(p, thin)
        if g92 and r.random() < 0.4:
            block_g92(p, thin)
        r.choice(blocks)(p, thin)
        if drop and r.random() < 0.3:
            p.move(0, Z=p.safe)
            p.add(drop)
            if abs(p.pos["A"]) > 360:
                p.pos["A"] = math.fmod(p.pos["A"], 360)
        if back and r.random() < 0.3:
            p.move(0, Z=p.safe)
            p.add(back)
            p.pos["A"] = 0.0
    p.move(0, Z=p.safe)
    if r.random() < 0.5:
        p.add("M2" if r.random() < 0.5 else "M30")
    # Makera's own firmware ignores G93. The community's knows it.
    if not own and r.random() < 0.6 or seek and r.random() < 0.4:
        p.lines = inverse_time(r, p.lines, header, alone=own)
    if own:
        p.lines = tagged(p.lines, dialect["max_line_length"], seek)
    ending = "\r\n" if r.random() < 0.15 else "\n"
    gcode = ending.join(p.lines) + (ending if r.random() < 0.9 else "")

    thin_pass = thin
    voxel = round(min(thin_pass / 2, r.uniform(0.05, 0.2)), 3)
    notes = [f"profile {profile}"] if profile else []
    if r.random() < 0.08:
        voxel = r.choice((0.25, 0.4))
        notes.append("coarse voxel")
    job = make_job(r, refjob, gcode, machine, voxel)
    # The recommended height, or one of the user's: safe is above all stock.
    if r.random() < 0.6:
        job["optimize"]["retract_z"] = safe + r.choice((0.0, 0.0, 1.0, 7.0))
    job["_header"] = header
    return job, job_text(refjob), notes


def tagged(lines, limit, seek=None):
    """The G0 lines get a comment of their own, by which check() finds those
    that the output keeps and compares the speed they run at."""
    out = []
    rows = e2e.rapid_lines("\n".join(lines), seek)
    for number, (line, parts, _, motion, _) in enumerate(rows):
        code = "".join(s for s in parts if not s.startswith(("(", ";")))
        if motion == 0 and re.search(r"(?i)[XYZA]", code):
            tag = f"(k{number})"
            at = line.find(";") if ";" in line else len(line)
            longer = f"{line[:at]} {tag}{line[at:]}"
            if not limit or len(longer) <= limit:
                line = longer
        out.append(line)
    return out


def wrong_rapids(job, output):
    """The speed of G0, where it has its own: a G0 line that is kept runs at the
    input's, none is faster than the input's fastest, and the program leaves the
    input's behind. With a seek rate, a new G0 has no F and none is left."""
    seek = e2e.seek_rate(job["machine"]["dialect"])

    def read(text):
        rows = list(e2e.rapid_lines(text.rstrip("\r\n"), seek))
        tags = {}
        for line, _, _, _, speed in rows:
            for tag in re.findall(r"\(k\d+\)", line):
                tags[tag] = speed
        speeds = [row[4] for row in rows]
        return tags, max(speeds, default=0.0), speeds[-1] if speeds else 0.0

    had, fastest, last = read(job["gcode"])
    has, its_fastest, its_last = read(output)
    for tag, speed in has.items():
        if abs(speed - had.get(tag, speed)) > 0.001:
            return f"the kept line {tag} runs at {speed}, not {had[tag]}"
    if its_fastest > fastest + 0.001:
        return f"a G0 at {its_fastest}, above the input's {fastest}"
    if not seek and abs(its_last - last) > 0.001:
        return f"the program ends with G0 at {its_last}, not {last}"
    return None


def inverse_time(r, lines, start, alone=False):
    """The program with G93 from line start on, or with parts in G93: every
    feed line there gets F = 1 / minutes, roughly from its feed and its length,
    and now and then any F at all. G94 comes back with a feed. `alone`: each
    mode and its feed on lines of their own, as Smoothieware needs it."""
    whole = r.random() < 0.5
    inverse, motion, feed, absolute = False, None, 300.0, True
    pos = dict.fromkeys("XYZA", 0.0)
    out = []
    for number, line in enumerate(lines):
        parts = re.split(r"(\([^)]*\)?|;.*)", line)
        code = "".join(s for s in parts if not s.startswith(("(", ";")))
        words = [(k.upper(), float(v)) for k, v in WORD.findall(code)]
        gs = [v for k, v in words if k == "G"]
        motion = next((v for v in gs if v in (0, 1, 2, 3)), motion)
        absolute = False if 91 in gs else True if 90 in gs else absolute
        feed = next((v for k, v in words if k == "F"), feed) if not inverse else feed
        before = dict(pos)
        for k, v in words:
            if k in pos:
                pos[k] = v if absolute else pos[k] + v
        other = any(v in gs for v in (0, 28, 30, 53, 92, 92.1, 92.2, 92.4))
        moves = motion in (1, 2, 3) and not other and (
            any(k in "XYZAIJKR" for k, _ in words) or any(v in (1, 2, 3) for v in gs))

        switch = number == start and (whole or r.random() < 0.3)
        switch = switch or not whole and number > start and r.random() < 0.06
        prefix = ""
        if switch:
            inverse = not inverse
            mode = "G93" if inverse else f"G94 F{feed:g}"
            if alone:
                out.extend(mode.split())
            elif moves and r.random() < 0.3 and not line.lstrip().upper().startswith("N"):
                # the line may have its own F
                prefix = "G93 " if inverse else "G94 " if "F" in code.upper() else mode + " "
            else:
                out.append(mode)
        if inverse and moves:
            length = math.dist([before[k] for k in "XYZ"], [pos[k] for k in "XYZ"])
            length = length or abs(pos["A"] - before["A"]) or r.uniform(1, 20)
            f = feed / length if r.random() < 0.9 else r.choice((0.01, 0.5, 40.0, 3000.0, 1e6))
            bare = [s if s.startswith(("(", ";")) else re.sub(r"(?i)\s*F\s*[\d.]+", "", s)
                    for s in parts]
            # before a comment
            line = bare[0].rstrip() + f" F{f:.6f}" + "".join([" ", *bare[1:]] if bare[1:] else [])
        out.append(prefix + line)
    return out


def slow_down(r, tools):
    """Limits for some of the tools, and now and then one that is not there."""
    return {"max_load": {str(n): r.choice((3.0, 30.0, 200.0, 1000.0))
                         for n in [*tools, 99] if r.random() < 0.6},
            "min_feed": r.choice((10.0, 60.0, 200.0))}


def make_job(r, refjob, gcode, machine, voxel):
    """With random optimize settings."""
    job = e2e.camulator_job(refjob, gcode, machine, voxel)
    job["analysis"] = {"air_margin": r.choice((1, 1, 1.5, 2, 3, 1, 1, 1, 1.5, 1, 1.2, 1, 2, 1, 1, 1, 0.5, 0)) * voxel
                       if r.random() < 0.85 else r.choice((0.5, 1.0)), "workers": 2}
    job["granularity"] = r.choice((0.1, 0.3, 1.0, 1.0, 1.0, 3.0, 20.0))
    job["optimize"] = {
        "min_air_run": r.choice((0.0, 0.1, 1.0, 1.0, 5.0, 20.0)),
        "lead_in": r.choice((0.5, 0.5, 0.7, 1.0, 5.0)),
        "retract_z": None,
        "plunge_gap": r.choice((0.5, 0.7, 1.0, 3.0)),
        "plunge_feed": r.choice((50.0, 150.0, 600.0)),
        "slow_down": slow_down(r, refjob["tools"]) if r.random() < 0.34 else None}
    return job


def job_text(refjob):
    kind, v = refjob["stock"]
    lines = [f"stock {kind} " + " ".join(f"{x:.6f}" for x in v), f"sense {refjob['sense']}"]
    for n, (shape, size) in refjob["tools"].items():
        lines.append(f"tool {n} {shape} " + " ".join(str(x) for x in size))
    if refjob.get("start_tool") is not None:
        lines.append(f"start_tool {refjob['start_tool']}")
    return "\n".join(lines) + "\n"


def refjob_of(job):
    """refsim's job of a camulator job file."""
    stock, zero = job["stock"], job["stock"]["xy_zero"]
    surface = stock["z_zero"] == "Surface"
    turns = re.search(r"(?i)A\s*[-+]?[\d.]", job["gcode"]) is not None
    center = job["machine"]["rotary"].get("center", [0.0, 0.0])
    if "Box" in stock["shape"]:
        b = stock["shape"]["Box"]
        zero_z = b["z"] if surface else b["z"] / 2
        ref = ("box", [-zero[0], -b["y"] / 2 - zero[1], -zero_z,
                       b["x"] - zero[0], b["y"] / 2 - zero[1], b["z"] - zero_z])
        axis = [zero[1], zero_z - b["z"] / 2]
    else:
        c = stock["shape"]["Cylinder"]
        half = c["diameter"] / 2
        ref = ("cylinder", [-zero[0], c["length"] - zero[0], half, -zero[1],
                            -half if surface else 0.0])
        axis = [0.0, 0.0]
    if turns and max(abs(a - b) for a, b in zip(center, axis)) > 1e-6:
        raise e2e.Failure(f"refsim cannot turn about {center} here")
    tools = {}
    for n, t in job["tools"].items():
        (shape, v), = t["shape"].items()
        if shape in ("Flat", "Ball"):
            tools[int(n)] = (shape.lower(), [v["diameter"]])
        elif shape == "V":
            tools[int(n)] = ("v", [v["diameter"], v["angle"], v["tip_diameter"]])
        else:
            tools[int(n)] = ("taper", [2 * v["tip_radius"], v["angle"] / 2, v["diameter"]])
    reversed_ = job["machine"]["rotary"].get("reversed", False)
    return {"stock": ref, "sense": "stock" if reversed_ else "tool", "tools": tools,
            "start_tool": 0 if 0 in tools else None}


# ----------------------------------------------- what rs274 refuses, worked out

WORD = e2e.WORD


def may_move(code):
    """Whether the machine may stand anywhere after this M code: a tool change,
    or one that is not known."""
    return code not in (0, 1, 2, 3, 4, 5, 7, 8, 9, 30)


def moved_to(rng, job):
    """A place about the stock, often inside it, for a machine that is not where
    the program left it. A stays where the job says if the program never says
    where it goes, as camulator takes it then."""
    kind, v = refjob_of(job)["stock"]
    if kind == "box":
        low, high = v[:3], v[3:]
    else:
        x0, x1, radius, axis_y, axis_z = v
        low, high = [x0, axis_y - radius, axis_z - radius], [x1, axis_y + radius, axis_z + radius]
    z = rng.choice((rng.uniform(low[2], high[2]), rng.uniform(high[2], high[2] + 15)))
    place = [rng.uniform(low[0] - 4, high[0] + 4), rng.uniform(low[1] - 2, high[1] + 2), z]
    turns = any(k in "Aa" for code in re.sub(r"\([^)]*\)?|;.*", "", job["gcode"]).split("\n")
                for k in code)
    a = float(round(rng.uniform(-400, 400))) if turns else job["start"][3]
    return [round(c, 3) for c in place] + [a]


def without_g92(text, start, lost=None, place=None):
    """The same moves without G92 and G92.4 lines, which refsim cannot read:
    the shift they make is added to the absolute words after them. G92.4 A0 R0
    drops whole turns and turns A back to zero by the rest. Into lost
    goes A, as the program names it, at each tool change and homing of A and at
    the end. With `place`, the machine is moved there before each line with an
    M code that may move it; refsim cuts nothing on the way."""
    pos = dict(zip("XYZA", start))  # as the program states it
    shift = dict.fromkeys("XYZA", 0.0)
    forgotten = 0.0  # degrees of A that the controller no longer counts
    absolute, motion, inverse, out = True, None, False, []
    # after a move of the machine: the next move line may have to name its motion
    unnamed = False
    for line in text.split("\n"):
        end = "\r" if line.endswith("\r") else ""
        code = re.sub(r"\([^)]*\)?|;.*", "", line).strip()
        words = [(k.upper(), float(v)) for k, v in WORD.findall(code)]
        gs = [v for k, v in words if k == "G"]
        axes = {k: v for k, v in words if k in "XYZA"}
        if place and any(k == "M" and may_move(v) for k, v in words):
            # XYZ as told; A by the whole turns that leave skipped ones skipped.
            turns = round((pos["A"] + shift["A"] - place[3]) / 360)
            there = dict(zip("XYZA", (*place[:3], place[3] + 360 * turns)))
            out += ["(fuzz: machine moved)" + end,
                    "G90 G0 " + " ".join(f"{k}{v:.6f}" for k, v in there.items()) + end]
            out += ["G91" + end] * (not absolute)
            for k, v in there.items():
                pos[k] = v - shift[k]
            unnamed = True
        # The line that moves the machine leaves G0 as the motion mode. A G0 of
        # its own would be an error beside G28, G53 or G92.
        if unnamed and motion is not None and (axes or {k for k, _ in words} & set("IJKR")):
            if not set(gs) & {0, 1, 2, 3, 28, 30, 53, 92, 92.4}:
                line = re.sub(r"^(\s*(?:[Nn]\d+)?)", rf"\1 G{motion:g} ", line, count=1)
                unnamed = False
        if unnamed and set(gs) & {0, 1, 2, 3}:
            unnamed = False
        # where that turn back exists, a line with only an F means G1
        bare = {k for k, _ in words} == {"F"}
        motion = 1 if bare else next((v for v in gs if v in (0, 1, 2, 3)), motion)
        absolute = False if 91 in gs else True if 90 in gs else absolute
        inverse = True if 93 in gs else False if 94 in gs else inverse
        modes = ["G91" + end] * (not absolute)
        # rs274 wants an F with it in G93, where it counts for that line only
        modes += [("G1 F1" if inverse else "G1") + end] * (motion == 1)
        homes = 28 in gs and (not axes or "A" in axes) or 53 in gs and "A" in axes
        if lost is not None and (homes or any(k == "M" and v == 6 for k, v in words)):
            lost.append(pos["A"])
        if 92 in gs:
            for k, v in axes.items():
                shift[k] += pos[k] - v
                pos[k] = v
        elif 92.4 in gs:
            # Makera's firmware sets its own position back (Robot.cpp), so that
            # homing does not find the turns again. With S, exactly 360 stays;
            # with R it is a whole turn like any other.
            returns = any(k == "R" for k, _ in words)
            if abs(pos["A"]) > 360 or returns:
                rest = math.fmod(round(pos["A"], 6), 360)
                forgotten += pos["A"] - rest
                shift["A"] += pos["A"] - rest
                pos["A"] = rest
            if returns:
                pos["A"] = 0.0
                out += [f"G90 G0 A{shift['A']:.6f}{end}"] + modes
                continue
        elif 28 in gs or 53 in gs:
            # places of the machine: not shifted
            if 28 in gs:
                axes = {"X": 0.0, "Y": 0.0, "Z": run.HOME_Z, "A": 0.0}
            if "A" in axes:
                axes["A"] += forgotten
            for k, v in axes.items():
                pos[k] = v - shift[k]
            if forgotten and "A" in axes:
                line = "G90 G0 " + " ".join(f"{k}{v:.6f}" for k, v in axes.items()) + end
                out += [line] + modes
            else:
                out.append(line)
            continue
        elif 92.1 in gs or 92.2 in gs:
            for k in "XYZA":
                pos[k] += shift[k]
                shift[k] = 0.0
        else:
            for k, v in axes.items():
                pos[k] = v if absolute else pos[k] + v
            if absolute and any(shift[k] for k in axes):
                def moved(m):
                    k = m[1].upper()
                    if k not in "XYZA" or not shift[k]:
                        return m[0]
                    return m[1] + f"{float(m[2]) + shift[k]:.6f}"
                # not inside comments
                parts = re.split(r"(\([^)]*\)?|;.*)", line.rstrip("\r"))
                line = "".join(s if s.startswith(("(", ";")) else WORD.sub(moved, s)
                               for s in parts) + end
            out.append(line)
            continue
        out.append(end)
    if lost is not None:
        lost.append(pos["A"])
    return "\n".join(out)


def out_of_range(before, after, retract_z, endless, decimals):
    """The output stays within the lowest and highest X, Y, Z (up to the retract
    height) and, on a table that is not endless, A of the input."""
    tolerance = 0.02 + 2 * 10.0 ** -decimals
    old = [p for move in before for p in move[3]]
    low = [min(p[k] for p in old) for k in range(4)]
    high = [max(p[k] for p in old) for k in range(4)]
    high[2] = max(high[2], retract_z)
    for move in after:
        for p in move[3]:
            for k in range(3 if endless else 4):
                if not low[k] - tolerance <= p[k] <= high[k] + tolerance:
                    return f"axis {k} goes to {p[k]}, the input's are {low[k]} to {high[k]}"
    return None


# ---------------------------------------------------------------- the checks

class Tools(run.Tools):
    """run.Tools with refsim compiled once, and a step of its own."""

    def __init__(self, prefix, out, refsim):
        self.prefix, self.out, self.refsim = os.path.abspath(prefix), out, refsim
        self.step = STEP
        os.makedirs(out, exist_ok=True)

    def ref(self, *args, check=True):
        if args[0] == "sim":
            args = (*args, "--step", str(self.step))
        p = subprocess.run([self.refsim, *args], capture_output=True, text=True, timeout=1800)
        if check and p.returncode != 0:
            raise RuntimeError(p.stderr)
        return p.stdout.strip()


def moves_of(canon):
    """(start, end, feed or None, [points]) of every move rs274 reports."""
    pos, feed, plane, out = [0.0] * 4, 0.0, (0, 1), []
    with open(canon) as f:
        for line in f:
            m = re.match(r".*?\b([A-Z0-9_]+)\((.*)\)\s*$", line)
            if not m:
                continue
            name, args = m[1], m[2]
            if name == "SELECT_PLANE":
                plane = (2, 0) if "XZ" in args else (1, 2) if "YZ" in args else (0, 1)
            elif name == "SET_FEED_RATE":
                feed = float(args)
            elif name in ("STRAIGHT_TRAVERSE", "STRAIGHT_FEED", "ARC_FEED"):
                n = [float(x) for x in args.split(",")]
                if name == "ARC_FEED":
                    a, b = plane
                    c = 3 - a - b
                    end = [0.0] * 4
                    end[a], end[b], end[c], end[3] = n[0], n[1], n[5], n[6]
                    t0 = math.atan2(pos[b] - n[3], pos[a] - n[2])
                    sweep = math.atan2(end[b] - n[3], end[a] - n[2]) - t0
                    if n[4] > 0:
                        sweep = sweep % (2 * math.pi) or 2 * math.pi
                    else:
                        sweep = sweep % (-2 * math.pi) or -2 * math.pi
                    if math.hypot(end[a] - pos[a], end[b] - pos[b]) < 1e-7:
                        sweep = math.copysign(2 * math.pi, n[4])
                    r0 = math.hypot(pos[a] - n[2], pos[b] - n[3])
                    r1 = math.hypot(end[a] - n[2], end[b] - n[3])
                    points = []
                    count = max(2, int(abs(sweep) * 40))
                    for i in range(count + 1):
                        s = i / count
                        p = [pos[k] + (end[k] - pos[k]) * s for k in range(4)]
                        radius = r0 + (r1 - r0) * s
                        p[a] = n[2] + radius * math.cos(t0 + sweep * s)
                        p[b] = n[3] + radius * math.sin(t0 + sweep * s)
                        points.append(p)
                else:
                    end = n[:4]
                    points = [pos, end]
                out.append((pos, end, None if name == "STRAIGHT_TRAVERSE" else feed, points))
                pos = end
    return out


def near(p, a, b):
    d = [b[i] - a[i] for i in range(3)]
    length = sum(x * x for x in d)
    t = 0.0 if length == 0 else max(0.0, min(1.0, sum((p[i] - a[i]) * d[i] for i in range(3)) / length))
    return math.dist(p[:3], [a[i] + d[i] * t for i in range(3)])


def wrong_feeds(before, after, job):
    """A feed move of the output, that does not turn, is a piece of one of the
    input at its feed, or a plunge. Slow-down may only lower it. This is what a
    wrong F, G0 or plane after an edit would break."""
    slow = job["optimize"]["slow_down"] is not None
    plunge = job["optimize"]["plunge_feed"]
    old = [(a, b, feed) for _, _, feed, points in before if feed is not None
           for a, b in zip(points, points[1:])]
    for start, end, feed, points in after[1:]:
        if feed is None or abs(end[3] - start[3]) > 1e-6:
            continue
        if math.dist(start[:3], end[:3]) < 1e-3:
            continue
        down = math.dist(start[:2], end[:2]) < 1e-6 and end[2] <= start[2]
        if down and abs(feed - plunge) < 1e-3:
            continue
        step = max(1, len(points) // 4)
        samples = points[::step] if len(points) > 2 else [
            [start[i] + (end[i] - start[i]) * s for i in range(4)] for s in (0.1, 0.5, 0.9)]
        for p in samples:
            feeds = [f for a, b, f in old if near(p, a, b) < 0.02]
            if not feeds:
                return f"a feed move where the input has none, at {[round(x, 3) for x in p]}"
            if slow:
                if feed > max(feeds) * 1.015 + 0.01:
                    return f"F{feed} is above the input's {max(feeds)} at {p[:3]}"
            elif not any(abs(f - feed) <= 0.015 * f + 0.01 for f in feeds):
                return f"F{feed} where the input has {sorted(set(feeds))} at {p[:3]}"
    return None


class Outcome:
    def __init__(self):
        self.problems = {}  # kind -> detail
        self.seen = Counter()
        self.output = None


def clean(job):
    return {k: v for k, v in job.items() if not k.startswith("_")}


def camulator(args, jobpath, out, *extra):
    if os.path.exists(out):
        os.remove(out)
    return subprocess.run([args.camulator, "optimize", jobpath, "-o", out, *extra],
                          capture_output=True, text=True, errors="replace", timeout=300)


def check(tools, args, job, jobtext, name="case"):
    """Runs camulator on the job and judges what it wrote."""
    result = Outcome()
    base = os.path.join(tools.out, name)
    with open(base + ".job.json", "w") as f:
        json.dump(clean(job), f)
    with open(base + ".nc", "w", newline="") as f:
        f.write(job["gcode"])
    with open(base + ".ref.job", "w") as f:
        f.write(jobtext)
    ran = optimize(args, base, result)
    if ran is None:
        return result
    said, refused = ran
    output = result.output
    count_cases(result, job, output, said)
    if output == job["gcode"]:
        result.seen["output is the input"] += 1
        return result
    check_text(result, job, output, said)
    sims = simulate_both(tools, job, output, base, name, result)
    if sims is None:
        return result
    check_stock_and_moves(tools.checker, result, job, said, base, *sims)
    if not result.problems:
        check_moved(tools, result, job, base, name)
    if refused and len(result.problems) == 1:
        result.seen["verification failed, but refsim finds no difference"] += 1
    return result


def optimize(args, base, result):
    """Runs camulator and puts what it wrote into result.output. Returns what it
    said and whether its own verification refused the output, or None if there
    is no output to judge."""
    optimized = base + ".opt.nc"
    first = camulator(args, base + ".job.json", optimized)
    refused = False
    written = first
    if first.returncode == 1 and re.search(r"(?m)^error: ", first.stderr):
        if "failed verification" not in first.stderr:
            reason = re.sub(r"\d+(\.\d+)?", "N", first.stderr.strip().split("\n")[-1])[:90]
            result.seen["refused: " + reason] += 1
            return None
        result.problems["camulator's own verification failed"] = first.stderr.strip()[-600:]
        refused = True
        # Written anyway, for the other judge.
        written = camulator(args, base + ".job.json", optimized, "--override")
        if written.returncode != 0:
            return None
    elif first.returncode != 0:
        result.problems[f"exit {first.returncode}"] = first.stderr.strip()[-600:]
        return None
    if not os.path.exists(optimized):
        result.problems["exit 0 without output"] = written.stdout
        return None
    with open(optimized, newline="") as f:
        result.output = f.read()
    return written.stdout, refused


def count_cases(result, job, output, said):
    """Counts what kind of case this is, to show what the run has covered."""
    if re.search(r"\bG93\b", job["gcode"]):
        result.seen["programs with G93"] += 1
        if output != job["gcode"]:
            result.seen["programs with G93, edited"] += 1
    counted = {"rapid": "feed moves in air made G0", "relink": "air passes replaced by a retract",
               "slow": "cuts slowed down"}
    for what, label in counted.items():
        m = re.search(label + r": (\d+)", said)
        if m and int(m[1]):
            result.seen[what + " edits"] += 1


def check_text(result, job, output, said):
    """What can be judged from the output's text and camulator's report."""
    if e2e.own_feed(job["machine"]["dialect"]):
        result.seen["edited with a speed of G0 of its own"] += 1
        wrong_g0 = wrong_rapids(job, output)
        if wrong_g0:
            result.problems["G0 speed"] = wrong_g0
    had = set(job["gcode"].splitlines())
    new = [line for line in output.splitlines() if line not in had]
    if any(re.match(r"G0?[23] ", line) for line in new):
        result.seen["an arc split or rewritten"] += 1
    if any(line in had and re.search(r"(?i)A[-\d.]", line) for line in job["gcode"].splitlines()
           if line not in set(output.splitlines())):
        result.seen["a line with an A word changed"] += 1
    for word in ("G91", "G92 ", "G92.4 A0 S0", "G92.4 A0 R0", "G28", "G53", "G18", "G19", "G93"):
        if word in job["gcode"]:
            result.seen["compared or refused with " + word.strip()] += 1
    for word in ("before", "after"):
        if not re.search(rf"(?m)^.*{word}.*\d\.\d\d min", said):
            result.problems["message"] = f"no '{word} ... min' line: {said!r}"
    limit = job["machine"]["dialect"]["max_line_length"]
    if limit:
        # a line that was too long before may have its A word rewritten
        bare = lambda line: re.sub(r"(?i)A[-+]?[\d.]+", "A", line)
        long = {bare(line): len(line) for line in sorted(had, key=len)}  # the longest
        for line in output.splitlines():
            if len(line) > max(limit, long.get(bare(line), 0)):
                result.problems["line too long"] = line


def check_moved(tools, result, job, base, name):
    """The stock again with the machine somewhere else at the start and after
    each tool change: the output must cut like the input wherever it stands."""
    place = moved_to(random.Random(json.dumps([job["stock"], job["start"]])), job)
    sims = simulate_both(tools, job, result.output, base, name, result, place)
    if sims is None:
        return
    before, after, _ = sims
    result.seen["compared with the machine moved"] += 1
    compare_stock(tools.checker, result, before, after, f"with the machine at {place}: ")
    e2e.remove(before, after)


def simulate_both(tools, job, output, base, name, result, place=None):
    """The input and the output through rs274 and refsim: their two results, and
    what A was where turns must be gone. None if one of them does not run. With
    `place`, the machine starts there and is moved there again, see without_g92."""
    machine, start = job["machine"], place or job["start"]
    cannot = "with the machine moved, " if place else ""
    jobfile = base + ".ref.job"
    sims = []
    lost = {"orig": [], "opt": []}
    for tag, text in (("orig", job["gcode"]), ("opt", output)):
        flat = base + f".{tag}.flat.nc"
        with open(flat, "w", newline="") as f:
            f.write(without_g92(text, start, lost[tag], place))
        try:
            sims.append(tools.checker.simulate(flat, jobfile, machine, start, f"{name}.{tag}"))
        except (RuntimeError, e2e.Failure, subprocess.TimeoutExpired) as e:
            message = str(e).strip().split("\n")[-1][:200]
            if tag == "orig":
                result.seen[cannot + "rs274 or refsim cannot run the input"] += 1
                result.seen[cannot + "input: " + re.sub(r"\d+(\.\d+)?", "N", message)[:80]] += 1
            else:
                result.problems["rs274 refuses the output"] = cannot + str(e).strip()[-600:]
            return None
    if not tools.checker.compare(*sims)[0]:
        return (*sims, lost)
    # A difference may come from the poses that refsim takes: again with more.
    e2e.remove(*sims)
    tools.step = FINE_STEP
    try:
        finer = [tools.checker.simulate(base + f".{tag}.flat.nc", jobfile, machine, start,
                                        f"{name}.{tag}")
                 for tag in ("orig", "opt")]
    finally:
        tools.step = STEP
    if not tools.checker.compare(*finer)[0]:
        result.seen["difference gone with finer poses in refsim"] += 1
    return (*finer, lost)


def check_stock_and_moves(checker, result, job, said, base, before, after, lost):
    """Judges the two simulations: the stock that is left, rapids that cut, the
    time, feeds, the range of the moves and the turns of A."""
    machine = job["machine"]
    result.seen["compared"] += 1
    if max(before.rapid) > RAPID_SLACK:
        result.seen["input rapids cut"] += 1
    compare_stock(checker, result, before, after)
    if job["optimize"]["slow_down"] is None:
        # The F of a split turning move is scaled when 1% off.
        # At a surface speed the firmware takes the radius once for each 5 mm,
        # so the pieces of a line may take a little longer than the whole.
        surface = job["machine"]["rotary"]["feed_rule"] == "SurfaceSpeed"
        if after.time > before.time * (1.05 if surface else 1.011) + 0.05:
            result.problems["slower"] = f"{before.time:.2f} -> {after.time:.2f} s"
    wrong_feed = wrong_feeds(moves_of(base + ".orig.canon"), moves_of(base + ".opt.canon"), job)
    if wrong_feed:
        result.problems["feed"] = wrong_feed
    used = re.search(r"(?m)^retract height (-?[\d.]+) mm", said)
    outside = out_of_range(moves_of(base + ".orig.canon"), moves_of(base + ".opt.canon"),
                           float(used[1]) if used else 0.0,
                           machine["rotary"].get("endless", False), machine["decimals"])
    if outside:
        result.problems["out of range"] = outside
    one, two = lost["orig"], lost["opt"]
    if len(one) != len(two) or any(abs(a - b) > 2 * 10.0 ** -machine["decimals"]
                                   for a, b in zip(one, two)):
        result.problems["turns are left"] = f"A at tool changes and the end {one} became {two}"
    result.before_rapid = max(before.rapid)
    e2e.remove(before, after)


def compare_stock(checker, result, before, after, note=""):
    """The stock that is left, and what rapids cut."""
    problems, difference = checker.compare(before, after)
    for problem in problems:
        kind = "rapids cut more" if problem.startswith("rapids") else problem
        result.problems[kind] = f"{note}{problem}; {difference}"
    if "stock differs" in result.problems:
        depth, place = where(before.dex, after.dex)
        result.problems["stock differs"] += "; " + place
        result.depth, result.seen_depth = depth


def read_dex(path):
    with open(path, "rb") as f:
        count = int(f.readline().split()[1])
        for _ in range(count):
            w = f.readline().split()
            d, nu, nv = int(w[0]), int(w[1]), int(w[2])
            u0, v0, c = float(w[3]), float(w[4]), float(w[5])
            columns = []
            for _ in range(nu * nv):
                n, = struct.unpack("<I", f.read(4))
                columns.append(f.read(8 * n))
            yield d, nu, u0, v0, c, columns


def longest_difference(one, two):
    """The longest piece that is in only one of two columns. Not the sum of the
    pieces: a column can cross several films."""
    ends = sorted({end for piece in one + two for end in piece})
    longest = length = 0.0
    for low, high in zip(ends, ends[1:]):
        inside = [any(l <= low and high <= h for l, h in column) for column in (one, two)]
        length = length + high - low if inside[0] != inside[1] else 0.0
        longest = max(longest, length)
    return longest


def where(a, b):
    """((thickness, thickness seen), the column whose material differs by most).
    The thickness is the longest differing column of the grid where that is
    shortest: of a film that the output leaves, it is how thick it is. It is 0
    if the film lies between the columns of a grid; the one seen is not."""
    worst, longest = (0.0, ""), []
    for (d, nu, u0, v0, c, one), (_, _, _, _, _, two) in zip(read_dex(a), read_dex(b)):
        longest.append(0.0)
        for i, (x, y) in enumerate(zip(one, two)):
            if x == y:
                continue
            sx = [struct.unpack_from("<ff", x, k) for k in range(0, len(x), 8)]
            sy = [struct.unpack_from("<ff", y, k) for k in range(0, len(y), 8)]
            length = longest_difference(sx, sy)
            longest[-1] = max(longest[-1], length)
            if length > worst[0]:
                u, v = [("y", "z"), ("x", "z"), ("x", "y")][d]
                at = (f"{u}={u0 + (i % nu + 0.637) * c:.3f} {v}={v0 + (i // nu + 0.637) * c:.3f}: "
                      f"input {[(round(l, 3), round(h, 3)) for l, h in sx]} "
                      f"output {[(round(l, 3), round(h, 3)) for l, h in sy]}")
                worst = (length, at)
    return (min(longest), min((l for l in longest if l), default=0.0)), "largest column difference " + worst[1]


# ---------------------------------------------------------------- shrinking

def shrink(tools, args, job, jobtext, kind, rapid_before):
    """Drops lines, halves first, then words, while it fails the same way."""
    end = time.time() + SHRINK_SECONDS
    newline = "\r\n" if "\r\n" in job["gcode"] else "\n"
    header = job.get("_header", 3)

    def fails(lines):
        if time.time() > end:
            return False
        trial = dict(job, gcode=newline.join(lines) + newline)
        r = check(tools, args, trial, jobtext, "shrink")
        # not by making the input's own rapids cut, which voxels may not see
        return kind in r.problems and getattr(r, "before_rapid", 0) <= rapid_before + 0.01

    lines = job["gcode"].splitlines()
    size = max(1, (len(lines) - header) // 2)
    while time.time() < end:
        i, smaller = header, False
        while i < len(lines):
            trial = lines[:i] + lines[i + size:]
            if fails(trial):
                lines, smaller = trial, True
            else:
                i += size
        if size > 1:
            size //= 2
        elif not smaller:
            break
    for i in range(len(lines)):
        words = lines[i].split()
        j = 0
        while j < len(words) and len(words) > 1:
            trial = lines[:i] + [" ".join(words[:j] + words[j + 1:])] + lines[i + 1:]
            if fails(trial):
                lines, words = trial, trial[i].split()
            else:
                j += 1
    return dict(job, gcode=newline.join(lines) + newline)


# ---------------------------------------------------------------- one case

def passes_finer(tools, args, job, jobtext, result):
    """The number of the retry with a smaller voxel that passes, or None. Voxels
    can miss a film thinner than they are, and a G0 may then brush it off. They
    count by their center, so at a corner of the stock they can miss a piece of up
    to MISSED voxels along each axis. What is thicker is not tried again."""
    film = getattr(result, "seen_depth", 0)
    differs = "stock differs" in result.problems
    if (not set(result.problems) <= {"stock differs", "rapids cut more", "camulator's own verification failed"}
            or differs and getattr(result, "depth", 9) >= MISSED * job["voxel"]):
        return None
    voxel = job["voxel"]
    for retry in range(1, RETRIES + 1):
        finer = voxel / 2
        if retry == RETRIES and film:
            finer = min(finer, film / 2)
        finer = max(finer, FINEST)
        if finer >= voxel:
            break
        voxel = finer
        margin = job["analysis"]["air_margin"] * voxel / job["voxel"]
        fine = dict(job, voxel=voxel, analysis=dict(job["analysis"], air_margin=margin))
        if not check(tools, args, fine, jobtext, "again").problems:
            return retry
    return None


def one_case(tools, args, seed, job, jobtext, notes, label):
    started = time.time()
    tools.cell = tools.checker.cell = CELL_TURN if re.search(r"(?i)A[-\d.]", job["gcode"]) else CELL_FLAT
    result = check(tools, args, job, jobtext)
    if not result.problems:
        for n in notes:
            result.seen["cases with " + n] += 1
        return result.seen, None
    retry = passes_finer(tools, args, job, jobtext, result)
    if retry:
        result.seen[f"passed with a finer voxel, retry {retry}"] += 1
        return result.seen, None
    kind = sorted(result.problems, key=lambda k: k != "stock differs")[0]
    fails = os.path.join(args.out, "fail")
    os.makedirs(fails, exist_ok=True)
    stem = os.path.join(fails, label)
    with open(stem + ".full.job.json", "w") as f:
        json.dump(clean(job), f, indent=1)
    with open(stem + ".ref.job", "w") as f:
        f.write(jobtext)
    small = shrink(tools, args, job, jobtext, kind, getattr(result, "before_rapid", 0))
    final = check(tools, args, small, jobtext, "final")
    if kind not in final.problems:
        small, final = job, result
    with open(stem + ".job.json", "w") as f:
        json.dump(clean(small), f, indent=1)
    with open(stem + ".nc", "w", newline="") as f:
        f.write(small["gcode"])
    with open(stem + ".opt.nc", "w", newline="") as f:
        f.write(final.output or "")
    report = {"seed": seed, "label": label, "kind": kind, "notes": notes,
              "thickness": getattr(result, "depth", None),
              "voxel": job["voxel"], "problems": final.problems,
              "first problems": result.problems, "seconds": round(time.time() - started, 1)}
    with open(stem + ".txt", "w") as f:
        json.dump(report, f, indent=1)
    return result.seen, report


def worker(number, args, refsim, profiles, todo, counter, deadline, queue):
    resource.setrlimit(resource.RLIMIT_AS, (MEMORY, resource.getrlimit(resource.RLIMIT_AS)[1]))
    os.environ["MALLOC_ARENA_MAX"] = "2"
    tools = Tools(args.prefix, os.path.join(args.out, f"w{number}"), refsim)
    tools.checker = e2e.Checker(tools, CELL_FLAT)
    e2e.TOLERANCE = TOLERANCE
    while True:
        with counter.get_lock():
            i = counter.value
            counter.value += 1
        if i >= len(todo) and i > len(todo) and (time.time() >= deadline or i >= args.cases):
            break
        seed = None
        try:
            if i < len(todo):
                label, job, jobtext = todo[i]
                notes = []
            else:
                seed = args.seed + i - len(todo)
                label = f"seed{seed}"
                job, jobtext, notes = generate(seed, profiles)
            queue.put(one_case(tools, args, seed, job, jobtext, notes, label))
        except Exception:
            queue.put((Counter({"errors of this script": 1}),
                       {"seed": seed, "kind": "script", "notes": [],
                        "problems": {"script": traceback.format_exc()[-1500:]}}))
    queue.put(None)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prefix")
    ap.add_argument("out")
    ap.add_argument("--camulator", required=True)
    ap.add_argument("--seconds", type=float, required=True)
    ap.add_argument("--seed", type=int, default=int(time.time()) % 1000000000)
    ap.add_argument("--jobs")
    ap.add_argument("--cases", type=int, default=10**9, help="at most, before --seconds are over")
    ap.add_argument("--workers", type=int, default=WORKERS)
    args = ap.parse_args()
    args.camulator, args.out = os.path.abspath(args.camulator), os.path.abspath(args.out)
    os.makedirs(args.out, exist_ok=True)
    refsim = run.Tools(args.prefix, args.out).refsim
    profiles = {}
    for path in glob.glob(os.path.join(e2e.ROOT, "machines", "**", "*.json"), recursive=True):
        with open(path) as f:
            profiles[os.path.basename(path)[:-5]] = json.load(f)
    todo = []
    if args.jobs:
        for path in sorted(glob.glob(os.path.join(args.jobs, "*.json"))):
            with open(path) as f:
                job = json.load(f)
            try:
                label = os.path.basename(path)[:-5]
                todo.append((label, job, job_text(refjob_of(job))))
            except (e2e.Failure, KeyError, TypeError) as e:
                print(f"left out {path}: {e}")
    print(f"first seed {args.seed}", flush=True)
    counter = multiprocessing.Value("l", 0)
    queue = multiprocessing.Queue()
    count = min(args.workers, os.cpu_count() or 1)
    begun = time.time()
    deadline = begun + args.seconds
    workers = [multiprocessing.Process(
        target=worker, args=(n, args, refsim, profiles, todo, counter, deadline, queue))
        for n in range(count)]
    for w in workers:
        w.start()
    totals, failures, cases, left = Counter(), [], 0, count
    while left:
        item = queue.get()
        if item is None:
            left -= 1
            continue
        seen, report = item
        cases += 1
        totals.update(seen)
        if cases % 1000 == 0:
            print(f"{cases} cases, {totals['compared']} compared, {len(failures)} failures, "
                  f"{time.time() - begun:.0f} s", flush=True)
        if report:
            failures.append(report)
            print(f"FAIL {report.get('label', report['seed'])} [{report['kind']}] "
                  f"{report['notes']}\n  "
                  + "\n  ".join(f"{k}: {v}" for k, v in report["problems"].items()), flush=True)
    for w in workers:
        w.join()
    print(f"\n{cases} cases, {len(failures)} failures")
    for key, value in sorted(totals.items()):
        print(f"  {value:6} {key}")
    for kind, n in sorted(Counter(f["kind"] for f in failures).items()):
        print(f"  {n:6} failures: {kind}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
