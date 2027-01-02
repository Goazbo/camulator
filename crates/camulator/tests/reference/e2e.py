#!/usr/bin/env python3
"""End-to-end check of camulator. Standard library only.

    e2e.py PREFIX OUT --camulator BINARY [NAME ...]
    e2e.py PREFIX OUT --self-test

For every program in ../data (or --data DIR) with a job in jobs/: write a
camulator job file, run "BINARY optimize JOB -o OUT/NAME.opt.nc", and compare
the original with the result using rs274 and refsim only. PREFIX is the
directory given to setup.sh. --self-test needs no binary: it shows that the
checks accept harmless rewrites and reject damaged programs.
"""
import argparse
import glob
import json
import math
import os
import re
import resource
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
import run  # noqa: E402  the reference tools: rs274 and refsim

ROOT = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
MEMORY = 3000000 * 1024  # as "ulimit -v 3000000", for everything started here

# refsim cell and compare tolerance, mm. compare forgives a difference where
# both results have a surface within one cell, so a pass of depth h is only
# seen if h - cell > tolerance. See README.txt.
CELL = 0.05
TOLERANCE = 0.01
RAPID_SLACK = 0.01  # mm3 more that rapids may cut, for rounding
TIME_SLACK = 0.01   # seconds

# camulator settings, mm and mm/min
VOXEL = 0.25
SETTINGS = {"min_air_run": 5.0, "lead_in": 1.0, "retract_z": None,
            "plunge_gap": 1.0, "plunge_feed": 150.0}
START_ABOVE = 30.0  # the start position is this far above the stock

# Programs written with air in them, and the least share of their time that
# must be gone. Lower bounds worked out from generate.py: the passes that are
# clear of the stock by more than the margin, ignoring the repeated depths, and
# those after the tool change, which stay because Z is not stated again.
# The inverse time program ends without M30, two turns of which were skipped once:
# A is left as the program has it, so that saving is gone.
# It also feeds past both ends of the block at depth, where the bar may go on,
# so those passes are not air the first time.
KNOWN_AIR = {"gen_3axis_pocket_air": 0.25, "gen_4axis_air_toolchange": 0.10,
             "gen_4axis_inverse_time": 0.12}
NOTHING_TO_DO = {"gen_3axis_no_air"}  # the output must be byte identical


class Failure(Exception):
    pass


# ------------------------------------------------------------------ job file

def read_job(path):
    """The .job file of refsim; the format is in the header of refsim.cpp."""
    job = {"tools": {}, "sense": "stock", "start_tool": None, "stock": None}
    with open(path) as f:
        for line in f:
            w = line.split("#")[0].split()
            if not w:
                continue
            if w[0] == "stock":
                job["stock"] = (w[1], [float(x) for x in w[2:]])
            elif w[0] == "sense" and w[1] in ("stock", "tool"):
                job["sense"] = w[1]
            elif w[0] == "tool":
                job["tools"][int(w[1])] = (w[2], [float(x) for x in w[3:]])
            elif w[0] == "start_tool":
                job["start_tool"] = int(w[1])
            else:
                raise Failure(f"{path}: unknown item {w}")
    return job


def stock_frame(job):
    """camulator's stock, the rotary center in its stock frame, and the highest
    program Z of the stock.

    refsim states the stock in program coordinates. camulator's stock frame has
    X from 0 along the stock and Y Z 0 in the middle of the cross-section, and
    stock position = program position + program zero.
    """
    kind, v = job["stock"]
    if kind == "box":
        x0, y0, z0, x1, y1, z1 = v
        shape = {"Box": {"x": x1 - x0, "y": y1 - y0, "z": z1 - z0}}
        ay = az = 0.0  # refsim turns about the program X axis
        mid_y, mid_z, half, top = (y0 + y1) / 2, (z0 + z1) / 2, (z1 - z0) / 2, z1
    else:
        x0, x1, radius = v[:3]
        ay, az = v[3:5] if len(v) > 3 else (0.0, 0.0)
        shape = {"Cylinder": {"length": x1 - x0, "diameter": 2 * radius}}
        mid_y, mid_z, half, top = ay, az, radius, az + radius
    if abs(mid_z) < 1e-9:
        z_zero, zero_z = "Centerline", 0.0
    elif abs(mid_z + half) < 1e-9:
        z_zero, zero_z = "Surface", half
    else:
        raise Failure("camulator can only have Z0 on the stock top or centerline")
    zero = [-x0, -mid_y, zero_z]
    stock = {"shape": shape, "z_zero": z_zero, "xy_zero": zero[:2]}
    center = [ay + zero[1], az + zero[2]]
    return stock, center, top


def cutter(shape, v):
    if shape == "flat":
        return {"Flat": {"diameter": v[0]}}
    if shape == "ball":
        return {"Ball": {"diameter": v[0]}}
    if shape == "v":  # both give the included angle
        return {"V": {"angle": v[1], "diameter": v[0],
                      "tip_diameter": v[2] if len(v) > 2 else 0.0}}
    if shape == "taper":  # refsim: the half angle; camulator: the included one
        return {"TaperedBall": {"angle": 2 * v[1], "tip_radius": v[0] / 2,
                                "diameter": v[2]}}
    raise Failure(f"unknown tool shape {shape}")


def camulator_job(job, gcode, machine, voxel):
    stock, center, top = stock_frame(job)
    machine = json.loads(json.dumps(machine))
    # camulator: +A turns the tool right handed about +X relative
    # to the stock, so the stock turns left handed unless "reversed".
    # refsim "stock": +A turns the stock right handed about +X.
    machine["rotary"] = dict(machine["rotary"], center=center,
                             reversed=job["sense"] == "stock")
    tools = {str(n): {"id": str(n), "name": f"T{n}", "shape": cutter(*t)}
             for n, t in job["tools"].items()}
    if job["start_tool"] is not None:  # camulator starts with tool 0
        tools["0"] = tools[str(job["start_tool"])]
    return {"gcode": gcode, "stock": stock, "machine": machine, "tools": tools,
            "start": [0.0, 0.0, top + START_ABOVE, 0.0],
            "voxel": voxel, "granularity": 1.0,
            "analysis": {"air_margin": voxel, "workers": 4},
            "optimize": SETTINGS}


# ------------------------------------------------------- motion and its time

def own_feed(dialect):
    """Whether F on a G0 line sets the speed of G0 only."""
    return dialect["firmware"] != "Standard"


def seek_rate(dialect):
    """The speed of a G0 without F in the community Makera firmware, else None."""
    firmware = dialect["firmware"]
    return firmware["MakeraCommunity"]["seek_rate"] if isinstance(firmware, dict) else None


def feed_minutes(rule, p0, p1, path, feed, unit):
    """Time of a feed move by the machine's F rule, before the axis limits."""
    turn = abs(p1[3] - p0[3])
    if path < 1e-9:  # rotary only: F is degrees/min, not converted from inches
        if turn == 0:
            return 0.0
        f = feed / unit
    else:
        f = feed
    if f <= 0:
        raise Failure("feed move without a feed rate")
    if turn == 0:
        return path / f
    if rule == "SurfaceSpeed":
        return surface_distance(p0, p1, path, turn) / f
    if rule == "Path":
        return (turn if path < 1e-9 else path) / f
    if rule == "AllAxes":
        return math.hypot(path, turn) / f
    around = 2 * math.pi * max(math.hypot(p1[1], p1[2]), rule["min_radius"]) + rule["extra"]
    if path < 1e-9:
        return turn * min(around, rule["rotary_only_max"]) / 360 / f
    return max(path, turn * around / 360) / f


def surface_distance(p0, p1, path, turn):
    """What F divides where it is the speed at the tool: the turn, at the radius
    where each 5 mm of the line ends."""
    def around(t):
        r = math.hypot(*(p0[i] + (p1[i] - p0[i]) * t for i in (1, 2)))
        return 2 * math.pi * (r if r > 0.1 else 1.0)

    if turn <= 1e-5:
        return path
    if path <= 1e-5:
        return turn * min(around(1.0), 360.0) / 360
    n = max(1, math.ceil(path / 5.0))
    return turn * sum(around(i / n) for i in range(1, n + 1)) / n / 360


def seconds(canon, machine):
    """Run time from the moves rs274 reports. No acceleration; a G0 takes as
    long as its slowest axis. The first move is the one to the start. In G93
    rs274 gives each move the rate that makes it take 1/F: the XYZ path, or
    the degrees if only A turns, over that rate."""
    rate, rule = machine["max_rate"], machine["rotary"]["feed_rule"]
    # With a seek rate G0 runs along the path, whatever the rule.
    rapid_rule = "Path" if seek_rate(machine["dialect"]) else rule
    pos, feed, unit, plane, total, first = [0.0] * 4, 0.0, 1.0, (0, 1), 0.0, True
    inverse = False
    rapid = 0.0  # the speed of G0, where it has its own
    with open(canon) as f:
        for line in f:
            m = re.match(r".*?\b([A-Z0-9_]+)\((.*)\)\s*$", line)
            if not m:
                continue
            name, args = m[1], m[2]
            if name == "COMMENT" and "feed mode set to" in args:
                inverse = "inverse time" in args
            elif name == "COMMENT" and re.match(r'"rapid [\d.]+"$', args):
                rapid = float(args[7:-1])
            elif name == "USE_LENGTH_UNITS":
                unit = 25.4 if "INCHES" in args else 1.0
            elif name == "SELECT_PLANE":
                plane = (2, 0) if "XZ" in args else (1, 2) if "YZ" in args else (0, 1)
            elif name == "SET_FEED_RATE":
                feed = float(args) * unit
            elif name in ("STRAIGHT_TRAVERSE", "STRAIGHT_FEED", "ARC_FEED"):
                n = [float(x) for x in args.split(",")]
                end = pos[:]
                sweep = None
                if name == "ARC_FEED":
                    a, b = plane
                    third = 3 - a - b
                    end[a], end[b], end[third], end[3] = n[0] * unit, n[1] * unit, n[5] * unit, n[6]
                    ca, cb, turns = n[2] * unit, n[3] * unit, int(n[4])
                    sweep = (math.atan2(end[b] - cb, end[a] - ca)
                             - math.atan2(pos[b] - cb, pos[a] - ca))
                    if turns > 0:
                        sweep = sweep % (2 * math.pi) or 2 * math.pi
                    else:
                        sweep = sweep % (-2 * math.pi) or -2 * math.pi
                    if math.hypot(end[a] - pos[a], end[b] - pos[b]) < 1e-7:
                        sweep = math.copysign(2 * math.pi, turns)
                    sweep = abs(sweep) + (abs(turns) - 1) * 2 * math.pi
                    flat = sweep * math.hypot(pos[a] - ca, pos[b] - cb)
                    path = math.hypot(flat, end[third] - pos[third])
                    limits = [flat / min(rate[a], rate[b]),
                              abs(end[third] - pos[third]) / rate[third],
                              abs(end[3] - pos[3]) / rate[3]]
                else:
                    end = [n[0] * unit, n[1] * unit, n[2] * unit, n[3]]
                    path = math.dist(pos[:3], end[:3])
                    limits = [abs(end[i] - pos[i]) / rate[i] for i in range(4)]
                if not first:
                    if name != "STRAIGHT_TRAVERSE":
                        limits.append(feed_minutes("Path" if inverse else rule,
                                                   pos, end, path, feed, unit))
                    elif rapid:
                        limits.append(feed_minutes(rapid_rule, pos, end, path, rapid * unit, unit))
                    total += max(limits)
                pos, first = end, False
    return total * 60


# ----------------------------------------------- a G0 with a speed of its own

WORD = re.compile(r"([A-Za-z])\s*([-+]?(?:\d+\.?\d*|\.\d+))")


def rapid_lines(text, seek=None):
    """(line, its parts with the comments apart, whether it is a bare F, the
    motion in effect and the speed of G0 once it has run, 0 before it has one) of a program for a machine
    whose G0 has a speed of its own: there F on a G0 line sets that speed, and a
    line with only an F means G1. With a seek rate, such an F counts for its
    line only, and G0 has that rate from the start."""
    motion, speed = None, seek or 0.0
    for line in text.split("\n"):
        parts = re.split(r"(\([^)]*\)?|;.*)", line.rstrip("\r"))
        code = "".join(s for s in parts if not s.startswith(("(", ";")))
        words = [(k.upper(), float(v)) for k, v in WORD.findall(code)]
        for k, v in words:
            if k == "G" and v in (0, 1, 2, 3):
                motion = v
        letters = {k for k, _ in words} - {"N"}
        bare = letters == {"F"}
        if bare:
            motion = 1
        if seek:
            speed = dict(words).get("F", seek) if motion == 0 and not bare else seek
        elif not bare and motion == 0:
            speed = dict(words).get("F", speed)
        yield line, parts, bare, motion, speed


def own_rapid_feed(text, seek=None):
    """The program as rs274 understands it, which does not know that speed: an F
    on a G0 line is left out, a line with only an F says its G1, and a comment
    says each new speed of G0, for seconds()."""
    out, said = [], 0.0
    for line, parts, bare, motion, speed in rapid_lines(text, seek):
        if bare:
            line = "G1 " + re.sub(r"^\s*[Nn]\d+", "", line)
        if speed != said:
            out.append(f"(rapid {speed:.6f})" + ("\r" if line.endswith("\r") else ""))
            said = speed
        # what sets the speed of G0 has no other use for its F
        if not bare and motion == 0:
            line = "".join(s if s.startswith(("(", ";")) else re.sub(r"(?i)F\s*[\d.]+", "", s)
                           for s in parts) + ("\r" if line.endswith("\r") else "")
        out.append(line)
    return "\n".join(out)


# ------------------------------------------------------------- the reference

class Result:
    def __init__(self, dex, rapid, time):
        self.dex, self.rapid, self.time = dex, rapid, time


class Checker:
    def __init__(self, tools, cell):
        self.tools, self.cell = tools, cell

    def simulate(self, program, jobfile, machine, start, name):
        """rs274 and refsim on one program."""
        with open(program, newline="") as f:
            text = f.read()
        if own_feed(machine["dialect"]):
            text = own_rapid_feed(text, seek_rate(machine["dialect"]))
        # rs274 assumes it starts at 0 0 0, which may be inside the stock. A
        # move before the program puts it where camulator was told it starts;
        # refsim takes the first move as positioning only.
        head = "G17 G21 G90 G0 X{} Y{} Z{} A{}\n".format(*start[:4])
        started = os.path.join(self.tools.out, name + ".start.nc")
        with open(started, "w", newline="") as f:
            f.write(head + re.sub(r"^\s*%[^\n]*\n", "", text))
        with open(jobfile) as f:
            lines = [line.split("#")[0].rstrip() for line in f]
        canon = self.tools.canon(started, lines, name)
        # A program may move before it selects a tool, as to the start above.
        # refsim wants a cutter for every move: give those the first of the job.
        parsed = read_job(jobfile)
        if parsed["start_tool"] is None:
            jobfile = os.path.join(self.tools.out, name + ".job")
            with open(jobfile, "w") as f:
                f.write("\n".join(lines) + f"\nstart_tool {min(parsed['tools'])}\n")
        dex = os.path.join(self.tools.out, name + ".dex")
        report = self.tools.ref("sim", jobfile, canon, dex, "--cell", str(self.cell),
                                "--three", "1")
        rapid = [float(x) for x in re.findall(r"by rapids ([\d.]+)", report)]
        if not rapid:
            raise Failure(f"no rapid volume in refsim's report:\n{report}")
        return Result(dex, rapid, seconds(canon, machine))

    def compare(self, a, b):
        """(problems, a line saying how far the two stocks differ)."""
        report = self.tools.ref("compare", a.dex, b.dex, "--tol", str(TOLERANCE), check=False)
        rows = re.findall(r"dexels (\w): \d+ of \d+ columns differ, largest ([\d.]+) mm; "
                          r"\d+ by more than \S+; (\d+) of those away from any step, "
                          r"largest ([\d.]+) mm", report)
        if not rows:
            raise Failure(f"refsim compare gave no result:\n{report}")
        difference = ", ".join(f"{d}: max {m}, {n} away from steps ({w})"
                               for d, m, n, w in rows)
        problems = []
        if not report.endswith("PASS"):
            problems.append("stock differs")
        more = max(y - x for x, y in zip(a.rapid, b.rapid))
        if more > RAPID_SLACK:
            problems.append(f"rapids cut {more:.3f} mm3 more than in the original")
        return problems, difference


def remove(*results):
    for r in results:
        if os.path.exists(r.dex):
            os.remove(r.dex)  # up to a quarter of a GB each


# ------------------------------------------------------------------ programs

def is_inches(program):
    with open(program) as f:
        return re.search(r"\bG20(?!\d)", f.read(), re.I) is not None


def check_program(checker, name, program, jobfile, machine, args):
    out = checker.tools.out
    with open(program, encoding="utf-8", newline="") as f:
        gcode = f.read()
    job = camulator_job(read_job(jobfile), gcode, machine, args.voxel)
    if gcode[:1].islower() or re.search(r"(?im)^[^(;]*G0?[23](?!\d)[^(;]*R", gcode):
        # Smoothieware ignores such lines, or the R of an arc, so the program is
        # for another machine.
        job["machine"]["dialect"]["firmware"] = "Standard"
    if re.search(r"(?im)^[^(;]*G93(?!\d)", gcode):
        # Smoothieware ignores G93: a controller like LinuxCNC.
        job["machine"]["rotary"]["feed_rule"] = "Path"
        job["machine"]["dialect"] = {"drop_turns": None, "max_line_length": None,
                                     "firmware": "Standard"}
    jobpath = os.path.join(out, name + ".job.json")
    with open(jobpath, "w") as f:
        json.dump(job, f, indent=1)
    optimized = os.path.join(out, name + ".opt.nc")
    if os.path.exists(optimized):
        os.remove(optimized)
    started = time.time()
    p = subprocess.run([args.camulator, "optimize", jobpath, "-o", optimized],
                       capture_output=True, text=True, errors="replace", timeout=900)
    ran = time.time() - started
    if p.returncode == 1 and p.stderr.strip():
        if "inch programs" in p.stderr and is_inches(program):
            print(f"== {name}: pass\n   refused, as it is in inches")
            return True
        raise Failure(f"camulator exit 1: {p.stderr.strip()[-2000:]}")
    if p.returncode != 0:
        raise Failure(f"camulator exit {p.returncode} (1 needs a message): {p.stderr[-2000:]}")
    if not os.path.exists(optimized):
        raise Failure("camulator exit 0 but wrote no output")

    machine, start = job["machine"], job["start"]
    before = checker.simulate(program, jobfile, machine, start, name + ".orig")
    after = checker.simulate(optimized, jobfile, machine, start, name + ".opt")
    problems, difference = checker.compare(before, after)
    remove(before, after)

    saved = 1 - after.time / before.time if before.time else 0.0
    if after.time > before.time + TIME_SLACK:
        problems.append("slower")
    if name in KNOWN_AIR and saved < KNOWN_AIR[name]:
        problems.append(f"has known air, but saved less than {KNOWN_AIR[name]:.0%}")
    with open(program, "rb") as a, open(optimized, "rb") as b:
        same = a.read() == b.read()
    if name in NOTHING_TO_DO and not same:
        problems.append("nothing to optimize, but the output differs")
    print(f"== {name}: {'FAIL: ' + '; '.join(problems) if problems else 'pass'}\n"
          f"   difference {difference}\n"
          f"   rapids cut {max(before.rapid):.3f} -> {max(after.rapid):.3f} mm3\n"
          f"   time {before.time:.1f} -> {after.time:.1f} s ({saved:.1%} saved)"
          f"{', output identical' if same else ''}; camulator ran {ran:.1f} s, "
          f"check {time.time() - started - ran:.1f} s")
    if max(before.rapid) > RAPID_SLACK:
        print("   note: the original's rapids cut too; only the volumes are compared")
    return not problems


# ----------------------------------------------------------------- self-test

# Each program cuts every place once, so that nothing hides a damaged pass.
JOB3 = "stock box 0 0 -10 40 30 0\ntool 1 flat 6\n"
P3 = """G21 G90 G17
T1 M6
G0 Z5
G0 X-5 Y6
G1 Z-2 F600
G1 X45
G0 Z5
(finishing pass, 0.1 deep)
G0 X-5
G1 Z-2.1
G1 X45
G0 Z5
(air above the stock)
G0 X-5 Y20
G1 Z2
G1 X45
G0 Z5
(second pass and an arc)
G0 X-5 Y22
G1 Z-3
G1 X10
G2 X30 Y22 I10 J0
G1 X45
G0 Z5
"""
# A0: groove along X. A90: flat off the center. A180: a flat and a 0.1 deep
# finishing pass over it. Then X and A together.
JOB4 = "stock cylinder 0 30 10\nsense stock\ntool 1 flat 6\n"
P4 = """G21 G90 G17
T1 M6
G0 Z15
G0 X-5 Y0 A0
G1 Z8 F600
G1 X14
G0 Z15
G0 X35 A90
G0 Y3
G1 Z7
G1 X16
G0 Z15
G0 X-5 Y0 A180
G1 Z8.5
G1 X14
G0 Z15
(finishing pass, 0.1 deep)
G0 X-5
G1 Z8.4
G1 X14
G0 Z15
(air, turning)
G1 X20 A270
G0 X35
G1 Z8.5
G1 X18 A330
G0 Z15
"""


def edit(text, old, new, count=1):
    if text.count(old) < count:
        raise Failure(f"self-test: {old!r} is not in the program")
    return text.replace(old, new, count)


def self_test_cases():
    """(job, program, cases); a case is (name, text, accept, faster)."""
    air3 = edit(P3, "G1 Z2\nG1 X45", "G0 Z2\nG0 X45")
    three = [
        ("itself", P3, True, 0),
        ("air G1 as G0", air3, True, 1),
        ("extra retract and return",
         edit(P3, "G1 X45\n", "G1 X20\nG0 Z5\nG0 Z-2\nG1 X45\n"), True, -1),
        ("line and arc split",
         edit(edit(P3, "G1 X45\n", "G1 X13.333\nG1 X45\n"),
              "G2 X30 Y22 I10 J0", "G2 X20 Y32 I10 J0\nG2 X30 Y22 I0 J-10"), True, 0),
        ("removed pass", edit(P3, "G1 Z-3\nG1 X10\n", "G0 Z-3\nG0 Z5\nG0 X10\nG0 Z-3\n"),
         False, None),
        ("removed 0.1 mm pass", edit(P3, "G0 X-5\nG1 Z-2.1\nG1 X45\nG0 Z5\n", ""), False, None),
        ("pass 0.1 mm too high", edit(P3, "G1 Z-3\n", "G1 Z-2.9\n"), False, None),
        # both less than a cell
        ("pass 0.03 mm too high", edit(P3, "G1 Z-3\n", "G1 Z-2.97\n"), False, None),
        ("walls 0.03 mm off", edit(P3, "G0 X-5 Y22\n", "G0 X-5 Y22.03\n"), False, None),
        # the stock ends up right: only the rapid check can see this one
        ("rapid through material, cut later anyway",
         edit(P3, "G0 X-5 Y22\n", "G0 X-5 Y22\nG0 Z-3\nG0 X10\nG0 Z5\nG0 X-5\n"), False, None),
        ("feed move as G0", edit(P3, "G1 X45\n", "G0 X45\n"), False, None),
    ]
    four = [
        ("itself", P4, True, 0),
        ("air G1 as G0", edit(P4, "G1 X20 A270", "G0 X20 A270"), True, 1),
        ("extra retract and return",
         edit(P4, "G1 X14\n", "G1 X7\nG0 Z15\nG0 Z8\nG1 X14\n"), True, -1),
        ("X and A split", edit(P4, "G1 X18 A330", "G1 X29.333 A290\nG1 X18 A330"), True, 0),
        ("removed pass", edit(P4, "G1 Z7\nG1 X16\n", ""), False, None),
        ("removed 0.1 mm pass", edit(P4, "G0 X-5\nG1 Z8.4\nG1 X14\nG0 Z15\n", ""), False, None),
        ("pass 0.1 mm too high", edit(P4, "G1 Z7\n", "G1 Z7.1\n"), False, None),
        ("pass 0.03 mm too high", edit(P4, "G1 Z7\n", "G1 Z7.03\n"), False, None),
        ("rotary angle 1 degree off", edit(P4, "A90", "A91"), False, None),
        ("rapid through material, cut later anyway",
         edit(P4, "G0 X35 A90\nG0 Y3\n",
              "G0 X35 A90\nG0 Y3\nG0 Z7\nG0 X20\nG0 Z15\nG0 X35\n"), False, None),
    ]
    return [("3axis", JOB3, three), ("4axis", JOB4, four)]


def check_sense(checker):
    """By hand: with sense "stock", A90 turns the side that faced +Y up, so a
    cut from above removes material at +Y of the stock as it stands at A0."""
    out = checker.tools.out
    jobfile, program = os.path.join(out, "sense.job"), os.path.join(out, "sense.nc")
    with open(jobfile, "w") as f:
        f.write(JOB4)
    with open(program, "w") as f:
        f.write("G21 G90\nT1 M6\nG0 X15 A90 Z15\nG1 Z8 F600\nG0 Z15\n")
    with open(jobfile) as f:
        canon = checker.tools.canon(program, [line for line in f], "sense")
    dex = os.path.join(out, "sense.dex")
    report = checker.tools.ref("sim", jobfile, canon, dex, "--cell", str(checker.cell))
    os.remove(dex)
    y, z = map(float, re.search(r"centroid \S+ (\S+) (\S+)", report).groups())
    return y > 8 and abs(z) < 0.1


def self_test(checker, machine):
    ok = check_sense(checker)
    print(f"rotation sense, stock at +Y after a cut at A90: {'ok' if ok else 'WRONG'}")
    for axes, jobtext, cases in self_test_cases():
        out = checker.tools.out
        jobfile = os.path.join(out, f"self_{axes}.job")
        with open(jobfile, "w") as f:
            f.write(jobtext)
        job = camulator_job(read_job(jobfile), "", machine, VOXEL)
        original = None
        for i, (name, text, accept, faster) in enumerate(cases):
            started = time.time()
            path = os.path.join(out, f"self_{axes}_{i}.nc")
            with open(path, "w") as f:
                f.write(text)
            result = checker.simulate(path, jobfile, job["machine"], job["start"],
                                      f"self_{axes}_{i}")
            original = original or result
            problems, difference = checker.compare(original, result)
            good = accept != bool(problems)
            saved = original.time - result.time
            if faster is not None:
                good = good and (saved > TIME_SLACK if faster > 0 else
                                 saved < -TIME_SLACK if faster < 0 else
                                 abs(saved) <= 0.05)
            ok = ok and good
            print(f"{'ok ' if good else 'BAD'} {axes} {name}: "
                  f"{'rejected, ' + '; '.join(problems) if problems else 'accepted'}\n"
                  f"      {difference}\n"
                  f"      time {original.time:.2f} -> {result.time:.2f} s "
                  f"({time.time() - started:.1f} s to check)")
            sys.stdout.flush()
            if result is not original:
                remove(result)
        remove(original)
    print("self-test " + ("passed" if ok else "FAILED"))
    return 0 if ok else 1


# --------------------------------------------------------------------- main

def limit_memory():
    hard = resource.getrlimit(resource.RLIMIT_AS)[1]
    cap = MEMORY if hard == resource.RLIM_INFINITY else min(MEMORY, hard)
    resource.setrlimit(resource.RLIMIT_AS, (cap, hard))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prefix")
    ap.add_argument("out")
    ap.add_argument("names", nargs="*")
    ap.add_argument("--camulator")
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--data", default=os.path.join(HERE, "..", "data"))
    ap.add_argument("--machine", default=os.path.join(ROOT, "machines", "makera-z1-pro.json"))
    ap.add_argument("--cell", type=float, default=CELL, help="refsim, mm (default %(default)s)")
    ap.add_argument("--voxel", type=float, default=VOXEL, help="camulator, mm")
    args = ap.parse_intermixed_args()
    if not args.self_test and not args.camulator:
        ap.error("need --camulator BINARY or --self-test")
    if args.camulator:
        args.camulator = os.path.abspath(args.camulator)
    limit_memory()  # inherited by everything started from here
    checker = Checker(run.Tools(args.prefix, args.out), args.cell)
    with open(args.machine) as f:
        machine = json.load(f)
    if args.self_test:
        return self_test(checker, machine)

    jobs = os.path.join(HERE, "jobs")
    names = args.names or sorted(
        n for n in (os.path.basename(p)[:-3] for p in glob.glob(os.path.join(args.data, "*.nc")))
        if os.path.exists(os.path.join(jobs, n + ".job")))
    if not names:
        ap.error("no programs")
    failed = []
    for name in names:
        try:
            if not check_program(checker, name, os.path.abspath(os.path.join(args.data, name + ".nc")),
                                 os.path.join(jobs, name + ".job"), machine, args):
                failed.append(name)
        except (Failure, RuntimeError, OSError, ValueError, KeyError,
                subprocess.SubprocessError) as e:
            print(f"== {name}: FAIL\n   {e}")
            failed.append(name)
        sys.stdout.flush()
    print(f"{len(names) - len(failed)} of {len(names)} passed"
          + (": FAILED " + " ".join(failed) if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
