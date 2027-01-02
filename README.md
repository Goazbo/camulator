# camulator

camulator takes a milling program that turns the stock, simulates it on a model
of that stock, and writes a new program with less time spent cutting air. It is
for people with a rotary axis, a table that turns the stock about X (A), and
programs from CAM tools such as Kiri:Moto, DeskProto or Makera Studio. It also
shows where the load on the cutter is high, and can slow down those cuts. A
program that never turns A works too, but gets no special treatment. A program
with nothing to improve comes out byte for byte the same.

## Build and start

With Rust 1.75 or newer, in this directory:

    cargo build --release

**Web page:** run `target/release/camulator serve` and open the address it
prints, http://127.0.0.1:8137. Only your computer can reach it. `--address`
changes that; there is no login.

**Command line:** a job file holds the program, stock, machine, tools and
settings. The web page keeps its current job as `job.json` in camulator's data
directory (on Linux `~/.local/share/camulator`).

    target/release/camulator analyze  job.json
    target/release/camulator optimize job.json --gcode part.nc -o faster.nc
    target/release/camulator --help

**Desktop app:** the same page in a window of its own. It needs Rust 1.85 and
the webview of the system, see [crates/desktop/README.md](crates/desktop/README.md).

    cargo build --release --manifest-path crates/desktop/Cargo.toml

## A first job

1. Load your gcode file (top left, or drop it on the page).
2. Choose your machine under Profile. If it is not there, copy a similar one in
   "Edit machines…" and enter your numbers.
3. Enter the stock: shape, size, and where X, Y and Z zero of the program are.
   Keep the voxel size at half your smallest depth of cut or less.
4. Give each tool number of the program a tool from the library, or add one.
5. Press Simulate and look at the result, then Optimize. Read the report, look
   at the stock after, and save the optimized gcode.

Machine profiles and tools marked **"AI, unverified"** were written by an AI and
never tried on the machine. Check every number before you rely on one.

## What it checks, and what not

The new program is simulated too: the finished stock must match the original's,
no new G0 may cut, and the tool may not go where the original never went. Past
the X ends of the stock the bar is taken to go on, held in the chuck or longer
than entered: G0 goes there only where the program has already cut it away. A
program that fails is not saved unless you override it.

It does **not** check:

- chuck, tailstock, clamps, soft jaws and tool holder: see yourself that the new
  G0 moves clear them;
- material thinner than a voxel, which the simulation may not see at all;
- acceleration, or anything about the material, such as chip load.

## Other documents

- [clarified_architecture.txt](clarified_architecture.txt): what it does, and why
- [interfaces.txt](interfaces.txt): file formats, web API and command line
- [architecture.txt](architecture.txt): the first sketch
- [tasks.txt](tasks.txt): what was built in which order, and what is open
- `cargo doc --open`: the library

License: LGPL 2.1, see [LICENSE](LICENSE).
