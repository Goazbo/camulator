#!/usr/bin/env python3
"""Run the tests. Standard library only.

    ./test.py               short tests of every module, the cli and the server;
                            lists long tests due
    ./test.py --long        the same, then the long tests that are due
    ./test.py --long cut    only these modules, long tests even if not due
    ./test.py --all         every long test, due or not

A long test is marked #[ignore = "long"]. A module's long tests are due when
something they depend on changed since they last passed: the module, any module
it or its test uses, the test itself, the shared helpers in tests/common, the
test data, or the build settings.
"reference" is the external simulators against tests/reference; it needs
tests/reference/setup.sh target/reference/prefix once. "e2e" optimizes the test
programs and has the external simulators compare the stock before and after.
"server" is not a module of the library, but is named like one. Its long tests
include the web UI and need Google Chrome.
"""
import argparse
import hashlib
import re
import resource
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CRATE = ROOT / "crates/camulator"
STAMPS = ROOT / "target/long-tests"
REFERENCE = ROOT / "target/reference"
LONG = '#[ignore = "long"]'
# Low-level modules first, so that the first failure is the closest to the cause.
MODULES = re.findall(r"^pub mod (\w+);", (CRATE / "src/lib.rs").read_text(), re.M)
MEMORY = 6 << 30
EXTERNAL = ["reference", "e2e"]


def module_files(module):
    """The files of a module, its submodules included."""
    return [CRATE / f"src/{module}.rs", *(CRATE / f"src/{module}").rglob("*.rs")]


def used_modules(module):
    """The module, what its test uses, and everything those use in turn."""
    found, todo = set(), [module]
    test = CRATE / f"tests/{module}.rs"
    if test.exists():
        todo += re.findall(r"\bcamulator::(\w+)", test.read_text())
    while todo:
        name = todo.pop()
        if name not in found and (CRATE / f"src/{name}.rs").exists():
            found.add(name)
            for source in module_files(name):
                todo += re.findall(r"\bcrate::(\w+)", source.read_text())
    return found


def inputs(target):
    data = [p for p in (CRATE / "tests/data").iterdir() if p.is_file()]
    if target == "reference":
        reference = (CRATE / "tests/reference").rglob("*")
        return data + [p for p in reference if p.is_file() and "__pycache__" not in p.parts]
    if target == "e2e":
        sources = [p for p in (ROOT / "crates").rglob("src/**/*.rs")]
        return inputs("reference") + sources + list((ROOT / "machines").glob("*.json"))
    if target == "server":
        sources = [p for p in (ROOT / "crates").rglob("*.rs") if "target" not in p.parts]
        builds = [ROOT / "Cargo.toml", ROOT / "Cargo.lock", *(ROOT / "crates").glob("*/Cargo.toml")]
        return sources + builds + [p for p in (ROOT / "web").iterdir() if p.is_file()]
    test = CRATE / f"tests/{target}.rs"
    files = [p for m in used_modules(target) for p in module_files(m)]
    files += [test, CRATE / "src/lib.rs", CRATE / "Cargo.toml", ROOT / "Cargo.toml",
              ROOT / "Cargo.lock"]
    text = test.read_text()
    if "mod common;" in text:
        files.append(CRATE / "tests/common/mod.rs")
    if "tests/data" in text:
        files += data
    if "machines" in text:
        files += (ROOT / "machines").glob("*.json")
    return files


def fingerprint(target):
    digest = hashlib.sha256()
    for path in sorted(set(inputs(target))):
        content = hashlib.sha256(path.read_bytes()).hexdigest()
        digest.update(f"{path.relative_to(ROOT)} {content}\n".encode())
    return digest.hexdigest()


def is_due(target):
    stamp = STAMPS / target
    return not stamp.exists() or stamp.read_text() != fingerprint(target)


def long_targets():
    tests = {m: CRATE / f"tests/{m}.rs" for m in MODULES}
    return [m for m, p in tests.items() if p.exists() and LONG in p.read_text()] + ["server"] + EXTERNAL


def limit_memory():
    # The shell may already have a lower limit, which cannot be raised.
    _, hard = resource.getrlimit(resource.RLIMIT_AS)
    limit = MEMORY if hard == resource.RLIM_INFINITY else min(MEMORY, hard)
    resource.setrlimit(resource.RLIMIT_AS, (limit, limit))


def run(*command):
    return subprocess.run([str(c) for c in command], cwd=ROOT, preexec_fn=limit_memory).returncode == 0


def run_external(target, prefix):
    """In parts, side by side. No memory limit here: the scripts set their own
    for the simulators, which need up to 3.5 GB for the largest program and
    2.3 GB for the others."""
    largest, slowest = "pub_3axis_scorpion", "pub_3axis_buildbotics_logo"
    names = sorted(p.stem for p in (CRATE / "tests/data").glob("*.nc"))
    if largest not in names:
        print("the public programs are missing: run tests/reference/fetch_public.py")
        return False
    if target == "reference":
        others = [n for n in names if n != largest]
        parts = {"volumes": ["volumes.py"], "largest": ["run.py", largest], "others": ["run.py", *others]}
    else:
        if not run("cargo", "build", "--offline", "-q", "--release", "-p", "camulator-cli"):
            return False
        others = [n for n in names if n not in (largest, slowest)]
        binary = ["--camulator", ROOT / "target/release/camulator"]
        groups = [[slowest], [largest], others[::2], others[1::2]]
        parts = {f"e2e{i}": ["e2e.py", *binary, *group] for i, group in enumerate(groups)}
    started = []
    for name, (script, *arguments) in parts.items():
        out = REFERENCE / name
        out.mkdir(parents=True, exist_ok=True)
        with open(out / "log.txt", "w") as log:
            command = [sys.executable, "-B", CRATE / "tests/reference" / script, prefix, out, *arguments]
            started.append((out, subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=log)))
    ok = True
    for out, process in started:
        if process.wait() != 0:
            ok = False
            print((out / "log.txt").read_text())
    return ok


def run_long(target):
    """True if it passed, None if it could not run."""
    before = fingerprint(target)
    start = time.time()
    print(f"\n== long: {target}", flush=True)
    if target in EXTERNAL:
        prefix = REFERENCE / "prefix"
        if not prefix.exists():
            print("skipped: run crates/camulator/tests/reference/setup.sh target/reference/prefix")
            return None
        ok = run_external(target, prefix)
    else:
        # Only the long ones: the short ones have just run.
        package = "camulator-server" if target == "server" else "camulator"
        ok = run("cargo", "test", "--offline", "-q", "--profile", "long", "-p", package,
                 "--test", target, "--", "--ignored")
        if target == "server" and ok:
            ok = run("cargo", "build", "--offline", "-q", "--release", "-p", "camulator-cli")
            # Not limited: Chrome reserves far more memory than it uses.
            ok = ok and subprocess.run([sys.executable, "-B", "web/test_ui.py"], cwd=ROOT).returncode == 0
    print(f"{target}: {'passed' if ok else 'FAILED'} in {time.time() - start:.0f} s")
    # Something edited during the run has not been tested.
    if ok and fingerprint(target) == before:
        STAMPS.mkdir(parents=True, exist_ok=True)
        (STAMPS / target).write_text(before)
    return ok


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("modules", nargs="*", help="only these; default all")
    parser.add_argument("--long", action="store_true")
    parser.add_argument("--all", action="store_true")
    args = parser.parse_args()
    unknown = set(args.modules) - set(MODULES) - {"server"} - set(EXTERNAL)
    if unknown:
        parser.error(f"unknown module: {' '.join(sorted(unknown))}")

    short = [m for m in args.modules or MODULES if (CRATE / f"tests/{m}.rs").exists()]
    if short:
        only = [word for m in short for word in ("--test", m)]
        if not run("cargo", "test", "--offline", "-q", "-p", "camulator", "--no-fail-fast", *only):
            print("\nShort tests failed; long tests were not run.")
            return 1
    for program in args.modules or ["cli", "server"]:
        if program in ("cli", "server"):
            if not run("cargo", "test", "--offline", "-q", "-p", f"camulator-{program}"):
                return 1

    targets = [t for t in long_targets() if not args.modules or t in args.modules]
    due = targets if args.all or (args.long and args.modules) else [t for t in targets if is_due(t)]
    if not (args.long or args.all):
        print("\nLong tests due:", " ".join(due) or "none", "(./test.py --long)" if due else "")
        return 0
    results = {target: run_long(target) for target in due}
    failed = [t for t, ok in results.items() if ok is False]
    skipped = [t for t, ok in results.items() if ok is None]
    print("\nLong tests:", f"{len(due) - len(failed) - len(skipped)} passed,",
          f"{len(targets) - len(due)} not due")
    if skipped:
        print("Not run:", " ".join(skipped))
    if failed:
        print("FAILED:", " ".join(failed))
    return 1 if failed or skipped else 0


if __name__ == "__main__":
    sys.exit(main())
