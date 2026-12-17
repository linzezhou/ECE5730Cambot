#!/usr/bin/env python3
"""Build and run the host-side unit tests for the pure-logic parts of the comm module.

Needs a native C compiler (gcc or clang): Linux, macOS, WSL or MSYS2. The Pico toolchain's
arm-none-eabi-gcc cannot run these, it cross-compiles for the RP2350.

    python firmware/src/comm/tests/run_tests.py
"""
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
COMM = HERE.parent

TESTS = {
    "test_safety":      ["test_safety.c", "../protocol.c", "../safety_logic.c"],
    "test_arbiter":     ["test_arbiter.c", "../link_arbiter.c"],
    "test_rssi_filter": ["test_rssi_filter.c", "../rssi_filter.c"],
    "test_recall":      ["test_recall.c", "../recall.c", "../rssi_filter.c"],
    "test_web_proto":   ["test_web_proto.c", "../net/web_proto.c"],
    "test_ws_crypto":   ["test_ws_crypto.c", "../net/ws_crypto.c"],
}


def main() -> int:
    cc = os.environ.get("CC") or shutil.which("gcc") or shutil.which("clang") or shutil.which("cc")
    if not cc:
        print("no native C compiler found (gcc / clang); see the docstring")
        return 2
    failed = []
    with tempfile.TemporaryDirectory() as out:
        for name, srcs in TESTS.items():
            exe = Path(out) / name
            cmd = [cc, "-O2", "-Wall", "-Wextra", "-std=c11", f"-I{COMM}", f"-I{COMM / 'net'}",
                   "-o", str(exe)] + [str((HERE / s).resolve()) for s in srcs] + ["-lm"]
            print(f"== {name}")
            if subprocess.run(cmd).returncode != 0:
                failed.append(name)
                continue
            r = subprocess.run([str(exe)], capture_output=True, text=True)
            print("\n".join(r.stdout.strip().splitlines()[-4:]))
            if r.returncode != 0:
                failed.append(name)
    print("\nALL PASSED" if not failed else f"\nFAILED: {', '.join(failed)}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
