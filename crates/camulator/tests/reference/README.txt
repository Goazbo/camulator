Reference tools for the end-to-end test
=======================================

They give a second opinion on what a gcode program does to the stock, without
using any of camulator. They were written without reading camulator's sources,
its Rust tests or interfaces.txt. Keep it that way.

  setup.sh         fetches CAMotics 1.2.0 (camsim) and LinuxCNC 2.9 (rs274),
                   checksummed, unpacked into a directory, nothing installed
  fetch_public.py  fetches the pub_ programs into ../data (GPL and AGPL, so
                   they are not kept in this repository)
  refsim.cpp       the stock simulator, dexels, 3 and 4 axis
  run.py           rs274 -> refsim, and camsim + comparison where it can
  volumes.py       refsim against volumes worked out by hand
  exact3axis.py    exact surface for two 3 axis files, to settle disputes
  jobs/NAME.job    stock, tools and rotation sense for ../data/NAME.nc; the
                   format is in the header of refsim.cpp

Needs Ubuntu 24.04 / Mint 22 on x86_64, g++, curl, dpkg-deb, python3. Only
exact3axis.py needs numpy.


COMMANDS
--------
From this directory. PREFIX and OUT are any directories outside the repository.

  ./setup.sh PREFIX
  python3 fetch_public.py
  python3 run.py PREFIX OUT                      every file in ../data
  python3 run.py PREFIX OUT gen_4axis_indexed    one or more of them
  python3 run.py PREFIX OUT --job J PROG.nc ...  any programs with job file J
      options: --cell C (mm, default 0.25), --no-camsim
  python3 volumes.py PREFIX OUT                  [--cell C, default 0.05]
  python3 -I exact3axis.py jobs/pub_3axis_scorpion.job \
      OUT/pub_3axis_scorpion.canon OUT/pub_3axis_scorpion.ref.dex \
      OUT/pub_3axis_scorpion.cam.dex

To compare two programs (original and optimized), run both with the same job
and cell, then (run.py builds OUT/refsim):

  OUT/refsim compare OUT/a.ref.dex OUT/b.ref.dex --tol 0.01

Exit code 0 is a pass. A difference larger than --tol passes only where both
results have a surface or step within one cell.

run.py exits 1 if any file fails or the simulators disagree, after doing all
the files. The one known error of camsim, in pub_3axis_scorpion, is listed in
run.py with its exact size and does not count (see below).


CAMSIM AND MEMORY
-----------------
camsim can need more than 12 GB for a large stock with small cells, and once
took the whole desktop session down. run.py caps it at half of the RAM. Run
one at a time; by hand, only after "ulimit -v 7000000". Do not go below
--cell 0.25 on a large stock: scorpion already takes 3.5 GB at 0.25 and was
killed at 0.15. For finer cells crop the stock (a job file with a small box)
and use 0.1 or coarser.

When it runs out of memory camsim can still exit 0 and write an empty or
partial STL. run.py therefore also reads its log, kept as OUT/NAME.camsim.log.


VALIDATION
----------
Against hand-calculated volumes (volumes.py, cell 0.05): all agree. Slot,
slot with round ends, flat, ball, V and tapered ball plunges, a full turn of A
with a flat cutter (rod turned to radius 8), and a cut off the axis at A90 in
both rotation senses, where the wrong sign would mirror the centroid. Volumes
within 0.3 %, centroids within 0.01 mm.

Against camsim at 0.25 mm (cylinder stock and tapered tools are outside what
it does, so no 4 axis file is compared):

  file                        columns   >0.05 mm   away from any step
  gen_3axis_arcs_helix          38400         45   0
  gen_3axis_no_air              38400          0   0
  gen_3axis_pocket_air          38400          0   0
  pub_3axis_arcspiral          258064       8205   0
  pub_3axis_buildbotics_logo   622521       8873   0
  pub_3axis_scorpion           819517         63   17, largest 2.75 mm  FAIL

Time step: --step 0.005 instead of the default 0.02 changes no 4 axis result
by more than 0.004 mm.

4 axis, beyond the volumes: at every sampled point of every feed move at Y0,
the material left under the tool is no higher than the tool tip (worst 0.09 mm
above, within a cell). The air passes of gen_4axis_air_toolchange were checked
by deleting them: the result does not change.


WHERE CAMSIM IS WRONG
---------------------
camsim loses walls thinner than about one cell, and rounds edges by a few
hundredths of a mm. That is the whole scorpion failure; refsim is right there.

Evidence:
1. exact3axis.py computes the height at each column from the XY distance to
   the toolpath, sharing no code with either simulator. On scorpion at 0.25 mm
   refsim differs from it in 2 of 819517 columns, both exactly on a cutter
   edge. camsim differs in 61; 99 % are within 0.037 mm of a cutter edge, and
   one is at the corner of the stock.
2. Around X191.96 Y206.06 two passes of the 1 mm cutter are 0.501 and 0.510 mm
   from the column, leaving a wall about 0.011 mm thick and 3 mm high. refsim
   keeps it, camsim does not.
3. Two slots leaving a wall of chosen width (box 20 x 10 x 5, 1 mm flat tool,
   "G1 X2 Y3 -> X18 Y4.3" at Z-2, and the same moved sideways by 1 + width):

     wall width, mm      0.01   0.05   0.15   0.3    0.6
     kept at cell 0.25   none   none   28 %   all    all
     kept at cell 0.1    none   none   56 %   78 %   89 %

   refsim keeps all of every wall.

The tolerance was not changed. The comparison still prints FAIL for scorpion,
and run.py accepts it only with exactly 17 columns away from any step at 0.25
mm. Any other count or any other failing file is new.

pub_3axis_arcspiral.job uses a 2 mm ball for this reason. Its spiral is about
3.19 mm per turn and cuts 2.54 mm deep, so a 3.175 mm cutter (the size used at
first; the program names none) leaves walls 0.015 mm thick. With it, refsim
matches exact3axis.py in all but 2 columns while camsim is wrong in 5317, 1090
of them away from any step.

camsim also cuts arcs as chords: on arcspiral most of its differences from the
exact surface are within 0.14 mm of a cutter edge, which the one-cell rule
accepts.


NOT CONFIRMED
-------------
- No outside simulator has checked any 4 axis result. They rest on the hand
  cases, the tip height check and looking at the pictures.
- The rotation sense of the real machine. "stock" follows the statement that
  +A turns the Z1's stock right handed about +X; nothing here measured it.
- Real controllers: feed, acceleration and the shape of G0 are ignored.
- Arcs together with A, G18/G19 arcs and tool offsets have had no separate
  check (G18/G19 are covered only by the camsim comparison of arcs_helix;
  offsets are refused).
