#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Compile the SSA regression suite for WASI and run it without device access."""
import argparse
from pathlib import Path
import shlex
import subprocess


HOST_TESTS = Path(__file__).resolve().parents[1]
SUITE_MARKERS = {
    "ssa-diagnostics-test": "-DAMS_HOST_SSA_DIAGNOSTICS_TEST=1",
    "cli-async-test": "production/cli_async_test.c",
}
WASI_START = """
const {readFileSync} = require("node:fs");
const {WASI} = require("node:wasi");
const wasi = new WASI({version: "preview1", returnOnExit: true});
const module = new WebAssembly.Module(readFileSync(process.argv[1]));
const instance = new WebAssembly.Instance(module, wasi.getImportObject());
process.exitCode = wasi.start(instance);
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sysroot", type=Path, required=True, help="WASI SDK sysroot")
    parser.add_argument("--builtins", type=Path, required=True,
                        help="wasm32-wasip1 compiler-rt libclang_rt.builtins.a")
    parser.add_argument("--make", default="make", help="path to GNU Make")
    parser.add_argument("--clang", default="clang", help="Clang with WebAssembly target")
    parser.add_argument("--node", default="node", help="Node with WASI preview 1 support")
    parser.add_argument("--suite", choices=SUITE_MARKERS, default="ssa-diagnostics-test")
    args = parser.parse_args()
    if not args.sysroot.is_dir() or not args.builtins.is_file():
        parser.error("the WASI sysroot directory and compiler-rt archive must exist")

    # Use Make's native regression recipe as the source of the inputs and defines.
    dry_run = subprocess.run(
        [args.make, "-n", "CC=clang", args.suite],
        cwd=HOST_TESTS, check=True, capture_output=True, text=True,
    )
    recipes = [
        line for line in dry_run.stdout.replace("\\\n", " ").splitlines()
        if line.startswith("clang ") and SUITE_MARKERS[args.suite] in line
    ]
    if len(recipes) != 1:
        raise SystemExit(f"Expected one compile recipe for {args.suite}")
    flags = shlex.split(recipes[0])[1:]
    output_index = flags.index("-o")
    flags[output_index + 1] += ".wasm"
    (HOST_TESTS / "build").mkdir(exist_ok=True)
    subprocess.run(
        [args.clang, "--target=wasm32-wasip1", f"--sysroot={args.sysroot.resolve()}",
         "-fuse-ld=lld", "-mllvm", "-wasm-enable-sjlj", "-mllvm",
         "-wasm-use-legacy-eh=false", "-nodefaultlibs", *flags,
         "-Wno-default-const-init-field-unsafe", "-Wno-unused-but-set-global",
         "-Wl,-z,stack-size=1048576", "-lc", "-lsetjmp", str(args.builtins.resolve())],
        cwd=HOST_TESTS, check=True,
    )
    subprocess.run(
        [args.node, "--no-warnings", "-e", WASI_START, flags[output_index + 1]],
        cwd=HOST_TESTS, check=True,
    )


if __name__ == "__main__":
    main()
