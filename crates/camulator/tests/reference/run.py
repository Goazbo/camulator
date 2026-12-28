#!/usr/bin/env python3
"""Run the reference tools. Standard library only.

    run.py PREFIX OUT [NAME ...]            files in ../data, by name without .nc
    run.py PREFIX OUT --job J PROG.nc ...   any programs, all with job J

PREFIX is the directory given to setup.sh. For every program this writes into
OUT: NAME.canon (rs274), NAME.ref.dex and NAME.ref.png (refsim), and for box
stock also NAME.cam.dex (CAMotics) with a comparison of the two.
--cell C (default 0.25), --no-camsim.
"""
import argparse
import glob
import json
import math
import os
import re
import resource
import shutil
import signal
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
# camsim meshes curved surfaces with flat triangles and cuts arcs as chords
CAMSIM_TOLERANCE = 0.05
HOME_Z = 200.0

# Columns that camsim gets wrong, by (name, cell). See "Where camsim is wrong"
# in README.txt. Any other count is a failure.
CAMSIM_WRONG = {("pub_3axis_scorpion", 0.25): 17}


def memory_cap():
    return os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") // 2


def limit_memory():
    """camsim needs over 12 GB for a large stock with small cells, and has taken
    a whole desktop session down. Make it fail instead, at half of the RAM."""
    resource.setrlimit(resource.RLIMIT_AS, (memory_cap(), memory_cap()))


def run_camsim(argv, env, log, timeout=1800):
    """Run camsim under the memory cap; returns its peak resident size in GB."""
    with open(log, "w") as f:
        p = subprocess.Popen(argv, env=env, stdout=f, stderr=subprocess.STDOUT,
                             preexec_fn=limit_memory)
        timer = threading.Timer(timeout, p.kill)
        timer.start()
        try:
            _, status, usage = os.wait4(p.pid, 0)
        except BaseException:
            p.kill()
            raise
        finally:
            timer.cancel()
    p.returncode = os.waitstatus_to_exitcode(status)
    peak = usage.ru_maxrss * 1024 / 1e9
    with open(log, errors="replace") as f:
        text = f.read()
    # out of memory, camsim can exit 0 and leave a partial mesh: read its log
    if p.returncode != 0 or re.search(r"bad_alloc|ERROR:|Insufficient resources", text):
        how = (f"killed by {signal.Signals(-p.returncode).name}" if p.returncode < 0
               else f"exit status {p.returncode}")
        tail = text[-600:]
        raise RuntimeError(f"camsim failed: {how}, peak {peak:.2f} GB, memory cap "
                           f"{memory_cap() / 1e9:.1f} GB, timeout {timeout} s "
                           f"(try a larger --cell or a smaller stock); log {log}\n{tail}")
    return peak


class Tools:
    def __init__(self, prefix, out):
        self.prefix = os.path.abspath(prefix)
        self.out = os.path.abspath(out)
        os.makedirs(self.out, exist_ok=True)
        self.refsim = os.path.join(self.out, "refsim")
        subprocess.run(["g++", "-O2", "-std=c++17", "-pthread",
                        os.path.join(HERE, "refsim.cpp"), "-o", self.refsim], check=True)

    def canon(self, program, job, name):
        lc = os.path.join(self.prefix, "lcnc", "usr")
        # rs274 keeps the tool table in $HOME/.tool.mmap, which runs side by side
        # would overwrite for each other.
        env = dict(os.environ, PYTHONHOME=lc, HOME=self.out,
                   LD_LIBRARY_PATH=f"{lc}/lib:{lc}/lib/x86_64-linux-gnu")
        with open(program) as f:
            text = f.read()
        if not re.search(r"(?im)^\s*(n\d+\s*)?m0?(2|30)\b|^\s*%", text):
            text += "\nM2\n"  # rs274 insists on a program end
        base = os.path.join(self.out, name)
        with open(base + ".ngc", "w") as f:
            f.write(text)
        numbers = [int(line.split()[1]) for line in job if line.split()[:1] == ["tool"]]
        with open(base + ".tbl", "w") as f:
            f.writelines(f"T{n} P{n} D1 Z0\n" for n in numbers)
        with open(base + ".var", "w") as f:
            # Where G28 and G30 go: Z at home. The default, 0, may be in the stock.
            # rs274 reads these in inches, whatever the program's units.
            f.write(f"5163\t{HOME_Z / 25.4}\n5183\t{HOME_Z / 25.4}\n")
        if os.path.exists(base + ".canon"):
            os.remove(base + ".canon")
        # From inside the directory, as rs274 cuts long paths short.
        p = subprocess.run([f"{lc}/bin/rs274", "-g", "-t", name + ".tbl", "-v", name + ".var",
                            name + ".ngc", name + ".canon"], cwd=self.out,
                           env=env, capture_output=True, text=True, timeout=300)
        if p.returncode != 0:
            raise RuntimeError(f"rs274 exit {p.returncode} on {program}:\n{p.stdout}{p.stderr}")
        return base + ".canon"

    def camsim(self, program, job, name, cell):
        """Returns (STL path, peak GB), or None if CAMotics lacks a feature of the job."""
        tools, bounds = {}, None
        for line in job:
            w = line.split()
            if w[:1] == ["sense"]:  # it cannot turn the stock
                return None
            if w[:2] == ["stock", "cylinder"] or (w[:1] == ["tool"] and w[2] == "taper"):
                return None
            if w[:2] == ["stock", "box"]:
                v = [float(x) for x in w[2:8]]
                bounds = {"min": v[:3], "max": v[3:]}
            if w[:1] == ["tool"]:
                shape, d = w[2], float(w[3])
                t = {"units": "metric", "diameter": d, "length": 50}
                t["shape"] = {"flat": "cylindrical", "ball": "ballnose", "v": "conical"}[shape]
                if shape == "v":
                    angle = math.radians(float(w[4]) / 2)
                    tip = float(w[5]) if len(w) > 5 else 0
                    # the cone is all there is: cuts deeper than this differ
                    t["length"] = (d - tip) / 2 / math.tan(angle)
                    if tip:
                        t["shape"], t["snub_diameter"] = "snubnose", tip
                tools[w[1]] = t
        lib = os.path.join(self.prefix, "camotics", "usr", "lib")
        v8 = os.path.dirname(glob.glob(lib + "/**/libv8.so*", recursive=True)[0])
        env = dict(os.environ, LD_LIBRARY_PATH=f"{v8}:{lib}/x86_64-linux-gnu")
        base = os.path.join(self.out, name)
        shutil.copyfile(program, base + ".cam.nc")
        with open(base + ".camotics", "w") as f:
            json.dump({"units": "metric", "resolution-mode": "manual", "resolution": cell,
                       "tools": tools,
                       "workpiece": {"automatic": False, "margin": 0, "bounds": bounds},
                       "files": [name + ".cam.nc"]}, f)
        if os.path.exists(base + ".stl"):
            os.remove(base + ".stl")
        peak = run_camsim([os.path.join(self.prefix, "camotics", "usr", "bin", "camsim"),
                           "--binary", base + ".camotics", base + ".stl"], env, base + ".camsim.log")
        if not os.path.exists(base + ".stl"):
            raise RuntimeError(f"camsim wrote no STL; log {base}.camsim.log")
        return base + ".stl", peak

    def ref(self, *args, check=True):
        p = subprocess.run([self.refsim, *args], capture_output=True, text=True)
        if check and p.returncode != 0:
            raise RuntimeError(p.stderr)
        return p.stdout.strip()


def check_one(tools, name, program, jobfile, args):
    """Simulate one program. False if the two simulators disagree."""
    with open(jobfile) as f:
        job = [line.split("#")[0] for line in f]
    base = os.path.join(tools.out, name)
    cell = ["--cell", str(args.cell)]
    canon = tools.canon(program, job, name)
    # refsim skips a rapid to the start; a program that feeds there needs one.
    with open(canon) as f:
        first = re.search(r"STRAIGHT_TRAVERSE|STRAIGHT_FEED|ARC_FEED", f.read())
    above = [] if first and first[0] == "STRAIGHT_TRAVERSE" else ["--start", "0", "0", "100", "0"]
    start = time.time()
    report = tools.ref("sim", jobfile, canon, base + ".ref.dex", *cell, *above)
    print(f"== {name}: refsim {time.time() - start:.1f} s\n{report}")
    tools.ref("render", jobfile, base + ".ref.dex", base + ".ref.png")
    if args.no_camsim:
        return True
    start = time.time()
    result = tools.camsim(program, job, name, args.cell)
    if result is None:
        print("camsim: cannot do this stock or tool")
        return True
    stl, peak = result
    seconds = time.time() - start
    tools.ref("stl", jobfile, stl, base + ".cam.dex", *cell)
    report = tools.ref("compare", base + ".ref.dex", base + ".cam.dex",
                       "--tol", str(CAMSIM_TOLERANCE), "--near", str(args.cell), check=False)
    print(f"camsim {seconds:.1f} s, peak {peak:.2f} GB, against refsim:\n{report}")
    if report.endswith("PASS"):
        return True
    known = CAMSIM_WRONG.get((name, args.cell))
    away = re.search(r"(\d+) of those away", report)
    if known and away and int(away[1]) == known:
        print("a known error of camsim, accepted")
        return True
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("prefix")
    ap.add_argument("out")
    ap.add_argument("programs", nargs="*")
    ap.add_argument("--job")
    ap.add_argument("--cell", type=float, default=0.25)
    ap.add_argument("--no-camsim", action="store_true")
    args = ap.parse_intermixed_args()
    tools = Tools(args.prefix, args.out)
    data = os.path.join(HERE, "..", "data")
    if args.job:
        todo = [(os.path.splitext(os.path.basename(p))[0], p, args.job) for p in args.programs]
    else:
        names = args.programs or sorted(os.path.basename(p)[:-3] for p in glob.glob(data + "/*.nc"))
        todo = [(n, f"{data}/{n}.nc", f"{HERE}/jobs/{n}.job") for n in names]
    failed = []
    for name, program, jobfile in todo:
        try:
            if not check_one(tools, name, program, jobfile, args):
                failed.append(name)
        except (RuntimeError, OSError, ValueError, subprocess.SubprocessError) as e:
            print(f"== {name}: FAILED\n{e}")
            failed.append(name)
        sys.stdout.flush()
    if failed:
        print("FAILED:", " ".join(failed))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
