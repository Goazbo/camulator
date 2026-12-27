Test gcode files
================

All lengths are mm unless a file says G20. A is in degrees about X. Tool
shapes are given by T number. camulator treats every cutter as continuing
upward, so flute lengths do not matter to it.

The files with a gen_ prefix come from generate.py (python3 generate.py).
The files with a real_ prefix were run, or meant to be, on a real machine by
the owner of this repository.
The files with a pub_ prefix are unmodified copies of public files, renamed.
They are GPL and AGPL files and are NOT kept in this repository (see
.gitignore). Fetch them, checksummed, with
  python3 ../reference/fetch_public.py

Checks used (../reference/README.txt has the commands and numbers):
  rs274    LinuxCNC 2.9.0~pre1 standalone interpreter. Parsing and motion.
  camsim   CAMotics 1.2.0. Box stock only, so 3 axis files only.
  refsim   ../reference/refsim.cpp, this project's own test-only simulator.
           3 and 4 axis.
The stock, tools and rotation sense of each file, as used, are in
../reference/jobs/NAME.job.


3 AXIS FILES
------------
Checked with rs274, camsim and refsim. The heightmap of each result was looked
at. camsim and refsim agree at 0.25 mm except on pub_3axis_scorpion, where
camsim drops walls thinner than a cell.

gen_3axis_pocket_air.nc
  Source: generate.py.        License: same as this repository.
  Stock: box 60 x 40 x 10.    Zero: X0 Y0 at the min corner, Z0 top surface.
  T1: flat, diameter 6.
  Exercises: a 30 x 20 x 4 pocket with whole layers above the stock, each
  depth repeated, and long feed passes beside the stock.

gen_3axis_arcs_helix.nc
  Source: generate.py.        License: same as this repository.
  Stock: box 60 x 40 x 10.    Zero: as above.
  T1: flat, diameter 6.  T2: ball nose, diameter 3.
  Exercises: G3 helix, full circle, G2/G3 by R and by IJ, G91, G18 and G19
  arcs, a tool change.

gen_3axis_no_air.nc
  Source: generate.py.        License: same as this repository.
  Stock: box 60 x 40 x 10.    Zero: as above.
  T1: flat, diameter 6.
  Exercises: nothing to optimize; output must be byte identical. Every feed
  move starts tangent to one end face and ends tangent to the other. This is
  by construction. refsim removes exactly 4320 mm3, six full passes of fresh
  material; it has not been measured per segment.

pub_3axis_scorpion.nc
  Source: github.com/CauldronDevelopmentLLC/CAMotics, commit e84665f,
  examples/scorpion/scorpion.nc.
  License: GPL-2.0-or-later (repository license, debian/copyright).
  Stock: box X 14.1468 to 216.309, Y -5.4365 to 247.905, Z -5 to 0. XY from
  the CAMotics project file; it is 3 thick there, which the program cuts
  through, so 5 is used here.   Zero: program zero, Z0 top surface.
  T1: flat, diameter 1.
  Exercises: a real profile program, G0/G1, modal coordinates, T1M6.

pub_3axis_buildbotics_logo.nc
  Source: CAMotics, commit e84665f, examples/buildbotics/buildbotics.gcode.
  License: GPL-2.0-or-later.
  Stock: box X -7.18 to 190, Y -7.18 to 190, Z -3.675 to 0 (chosen here to
  cover the program).           Zero: program zero, Z0 top surface.
  T1: flat, diameter 2.38 (0.0937 in). T2: V, 90 degrees, diameter 6.35, tip
  on a point (only T2 is used). Sizes from buildbotics.camotics.
  Exercises: V cutter engraving.

pub_3axis_arcspiral.nc
  Source: github.com/LinuxCNC/linuxcnc, commit 183369e,
  nc_files/arcspiral.ngc.
  License: GPL-2.0 (repository COPYING; the file has no notice of its own).
  Stock: box X and Y -63.5 to 63.5, Z -12.7 to 0. Chosen here; the file does
  not state one.                Zero: program zero, Z0 top surface.
  T1: ball nose, diameter 2. Chosen here. The program selects no tool.
  (3.175 would leave 0.015 mm walls between turns, which camsim loses.)
  Exercises: inches, lower case, about 1000 arcs by R. Also has G64.


4 AXIS FILES
------------
Checked with rs274 and refsim (0.25 mm, rotation sense "stock"). The unrolled
picture of each result was looked at, and under every sampled feed move at Y0
the material left is no higher than the tool tip. camsim cannot simulate these,
so NO OUTSIDE SIMULATOR HAS CONFIRMED THEM.

Seen in refsim:
  gen_4axis_indexed         five flats at the stated angles and depths
  gen_4axis_helix_groove    one groove, three turns, X 5 to 35
  gen_4axis_air_toolchange  the two flat-tool/ball-tool cuts at A0 and A90;
                            deleting the air passes changes nothing
  pub_4axis_cone_indexed    four passes along a cone, 90 degrees apart
  pub_4axis_cone_helical    the whole surface turned to a cone
  pub_4axis_groove          the whole surface cut, with a wavy depth

  gen_4axis_inverse_time    two flats, a helical one and a half circle

For all of them Y0 and Z0 are on the rotary axis. The stock is a cylinder
around the X axis unless stated.

gen_4axis_indexed.nc
  Source: generate.py.        License: same as this repository.
  Stock: cylinder diameter 20, X 0 to 40.   Zero: X0 at the left end.
  T1: flat, diameter 6.
  Exercises: flats at A 0, 90, 180, 270 and 315, with Y off the axis.

gen_4axis_helix_groove.nc
  Source: generate.py.        License: same as this repository.
  Stock: cylinder diameter 20, X 0 to 40.   Zero: X0 at the left end.
  T2: ball nose, diameter 3.
  Exercises: simultaneous X and A, three turns, 30 degrees per line.

gen_4axis_air_toolchange.nc
  Source: generate.py.        License: same as this repository.
  Stock: cylinder diameter 20, X 0 to 40.   Zero: X0 at the left end.
  T1: flat, diameter 6.  T2: ball nose, diameter 3.
  Exercises: runs of consecutive air lines, M5 / T2 M6 / M3 between runs, A
  turning during feed.

gen_4axis_inverse_time.nc
  Source: generate.py.        License: same as this repository.
  Stock: cylinder diameter 20, X 0 to 40.   Zero: X0 at the left end.
  T1: flat, diameter 6.
  Exercises: G93 feed, with a part in G94, arcs, A alone and with X, and runs
  of air between cuts. For a controller that knows G93: e2e.py runs it with the
  F rule of LinuxCNC and without the Z1's own F on G0.

real_4axis_chain.nc
  Source: written by DeskProto for a Makera Z1. The first pocket was off
  center by mistake; 4 was taken from Y in lines 10 to 74 to center it.
  License: same as this repository.
  Stock: box 17.5 x 8 x 8.                  Zero: X0 at the left end.
  T2: flat, diameter 3.175.
  Exercises: a pocket, facets with X, Z and A moving at once, holes at an
  angle and turning at both ends, box stock on a rotary axis, G28 at the end.

real_4axis_mixed.nc
  Source: made for these tests with DeskProto and its Makera Z1 postprocessor,
  as chained operations.              License: same as this repository.
  Stock: cylinder diameter 11, X 0 to 40.   Zero: X0 at the left end.
  T3: flat, diameter 3.  T2: ball nose, diameter 2.
  Exercises: three sides roughed, then turning all the way, then two more sides,
  in one file.

real_4axis_kiri.nc
  Source: made for these tests with Kiri:Moto 4.7.4.
  License: same as this repository.
  Stock: box 26 x 16 x 16.                  Zero: the center.
  T1: flat, diameter 3.  T2: ball nose, diameter 2.
  Exercises: indexed sides one after the other, G0 with several axes.

pub_4axis_cone_indexed.nc, pub_4axis_cone_helical.nc, pub_4axis_groove.nc
  Source: github.com/OpenChuckCAM/OpenChuckCAM, commit 5a5d7b7,
  testdata/golden/reference/ cone_indexed_linuxcnc.ngc, cone_linuxcnc.ngc and
  groove_linuxcnc.ngc. They are that program's own generated output.
  License: AGPL-3.0-or-later (testdata/README.md there).
  Stock: cylinder, X -1 to 31, diameter 22 (both cones) or 26 (groove), from
  the project files there.      Zero: X0 is 1 in from the left end.
  T1: ball nose, diameter 3.
  Exercises: indexed finishing at four angles; helical finishing over 15 turns
  with A up to 5400. Also has G54 (taken as no offset), G61 and M30.


LICENSES
--------
The pub_ files keep their own licenses, listed above, and are not part of this
repository. A local copy of this directory may also hold LICENSE-GPL-2.0.txt
and LICENSE-AGPL-3.0.txt, which are not kept either.
