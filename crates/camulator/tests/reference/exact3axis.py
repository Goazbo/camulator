#!/usr/bin/env python3
"""A third opinion for 3 axis results: the exact height at every column.

    exact3axis.py JOB PROG.canon REF.dex CAM.dex

Needs numpy. Shares no code with refsim or CAMotics: for each column it takes
the XY distance to the toolpath and works out the lowest cutter surface there.
Only for one flat or ball tool, box stock, and moves that are level in XY or
straight up and down (arcs in the XY plane only). That covers
pub_3axis_scorpion and pub_3axis_arcspiral.
"""
import math
import re
import struct
import sys

import numpy as np

jobfile, canon, ref_dex, cam_dex = sys.argv[1:]

tools = []
for line in open(jobfile):
    w = line.split("#")[0].split()
    if w[:2] == ["stock", "box"]:
        lo, hi = [float(v) for v in w[2:5]], [float(v) for v in w[5:8]]
    elif w[:1] == ["tool"]:
        tools.append((w[2], float(w[3]) / 2))
assert len(tools) == 1 and tools[0][0] in ("flat", "ball"), "one flat or ball tool"
shape, R = tools[0]


def read(path):
    with open(path, "rb") as f:
        assert f.readline().split()[1] == b"1", "Z dexels only"
        h = f.readline().split()
        nu, nv = int(h[1]), int(h[2])
        u0, v0, c = map(float, h[3:6])
        z = np.full((nv, nu), lo[2])
        for j in range(nv):
            for i in range(nu):
                k = struct.unpack("<I", f.read(4))[0]
                if k:
                    z[j, i] = struct.unpack("<%df" % (2 * k), f.read(8 * k))[-1]
    return z, u0, v0, c


ref, u0, v0, c = read(ref_dex)
cam = read(cam_dex)[0]
x = u0 + (np.arange(ref.shape[1]) + 0.637) * c
y = v0 + (np.arange(ref.shape[0]) + 0.637) * c

# the path as straight pieces, arcs broken into pieces of at most 0.1 mm
pieces, pos, unit = [], None, 1.0
for line in open(canon):
    m = re.search(r"(USE_LENGTH_UNITS|SELECT_PLANE|STRAIGHT_FEED|STRAIGHT_TRAVERSE|ARC_FEED)\((.*)\)", line)
    if not m:
        continue
    name, args = m.groups()
    if name == "USE_LENGTH_UNITS":
        unit = 25.4 if "INCHES" in args else 1.0
        continue
    if name == "SELECT_PLANE":
        assert "XY" in args, "XY arcs only"
        continue
    v = [float(a) for a in args.split(",")]
    if name == "ARC_FEED":
        end = np.array([v[0] * unit, v[1] * unit, v[5] * unit])
        cx, cy, turns = v[2] * unit, v[3] * unit, int(v[4])
        assert abs(turns) == 1 and abs(end[2] - pos[2]) < 1e-9, "level single turn arcs only"
        a0 = math.atan2(pos[1] - cy, pos[0] - cx)
        sweep = (math.atan2(end[1] - cy, end[0] - cx) - a0) % (2 * math.pi)
        if turns < 0:
            sweep -= 2 * math.pi
        r0, r1 = math.hypot(pos[0] - cx, pos[1] - cy), math.hypot(end[0] - cx, end[1] - cy)
        n = max(1, math.ceil(abs(sweep) * r0 / 0.1))
        last = pos
        for k in range(1, n + 1):
            s = k / n
            r = r0 + (r1 - r0) * s
            p = np.array([cx + r * math.cos(a0 + sweep * s), cy + r * math.sin(a0 + sweep * s), pos[2]])
            pieces.append((last, p))
            last = p
        pos = end
    else:
        end = np.array(v[:3]) * unit
        if pos is not None:  # the first move only positions the tool
            pieces.append((pos, end))
        pos = end

top = np.full(ref.shape, hi[2])
margin = np.full(ref.shape, np.inf)  # XY distance beyond R to the nearest cutting pass
for p, q in pieces:
    if min(p[2], q[2]) >= hi[2]:
        continue
    d = q - p
    length2 = d[0] ** 2 + d[1] ** 2
    assert length2 < 1e-12 or abs(d[2]) < 1e-9, "sloping move"
    i0, i1 = np.searchsorted(x, [min(p[0], q[0]) - R - 1, max(p[0], q[0]) + R + 1])
    j0, j1 = np.searchsorted(y, [min(p[1], q[1]) - R - 1, max(p[1], q[1]) + R + 1])
    if i0 == i1 or j0 == j1:
        continue
    wx = x[None, i0:i1] - p[0]
    wy = y[j0:j1, None] - p[1]
    t = np.clip((wx * d[0] + wy * d[1]) / length2, 0, 1) if length2 > 1e-12 else 0
    dist = np.hypot(wx - t * d[0], wy - t * d[1])
    rise = 0 if shape == "flat" else R - np.sqrt(np.maximum(R * R - dist * dist, 0))
    z = np.where(dist <= R, min(p[2], q[2]) + rise, hi[2])
    np.minimum(top[j0:j1, i0:i1], z, out=top[j0:j1, i0:i1])
    np.minimum(margin[j0:j1, i0:i1], dist - R, out=margin[j0:j1, i0:i1])
top = np.maximum(top, lo[2])

inside = (x[None, :] < hi[0]) & (y[:, None] < hi[1])  # the last column may stick out
print(f"{int(inside.sum())} columns")
for name, z in (("refsim", ref), ("camsim", cam)):
    off = (np.abs(z - top) > 0.05) & inside
    print(f"{name} against exact: {int(off.sum())} columns off by more than 0.05 mm, "
          f"{int((off & (np.abs(margin) > 0.001)).sum())} of them more than 0.001 mm from a cutter edge")
    if off.any():
        m = np.abs(margin[off])
        print(f"    distance from the nearest cutter edge: median {np.median(m):.4f}, "
              f"99% below {np.percentile(m[np.isfinite(m)], 99):.4f}, "
              f"no pass within 1 mm: {int(np.isinf(m).sum())}")
