#!/usr/bin/env python3
"""Compile-check ARCI translation units from WSL without idf.py.

Uses the Windows xtensa toolchain and build/compile_commands.json, adding
-fsyntax-only. Usage: python3 tools/syntax_check.py <file.cpp> [...]
Paths may be repo-relative or absolute. A file not yet in compile_commands.json
borrows the flags of another source in its directory. Exit code is non-zero
on any failure.
"""
import glob
import json
import os
import shlex
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BUILD = os.path.join(REPO, "build")
GXX_GLOB = "/mnt/c/Espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin/xtensa-esp32s3-elf-g++.exe"


def to_key(path):
    rel = os.path.relpath(os.path.abspath(path), REPO).replace(os.sep, "/")
    return rel.lower()


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    compilers = sorted(glob.glob(GXX_GLOB))
    if not compilers:
        print("xtensa g++ not found")
        return 2
    gxx = compilers[-1]
    with open(os.path.join(BUILD, "compile_commands.json")) as f:
        entries = json.load(f)
    by_rel = {}
    for e in entries:
        fpath = e["file"].replace("\\", "/")
        idx = fpath.lower().find("/arci/")
        if idx >= 0:
            by_rel[fpath[idx + len("/arci/"):].lower()] = e

    def sibling_entry(key):
        # A new file has no entry until the next Windows build; borrow the
        # flags of another source in the same directory.
        directory = key.rsplit("/", 1)[0] + "/"
        for k in sorted(by_rel):
            if k.startswith(directory) and "/" not in k[len(directory):]:
                return k, by_rel[k]
        return None, None

    def check(path):
        key = to_key(path)
        e = by_rel.get(key)
        if e is None:
            donor, e = sibling_entry(key)
            if e is None:
                return path, False, "no compile_commands entry and no sibling source to borrow flags from"
            donor_file = e["file"]
            sep = max(donor_file.rfind("\\"), donor_file.rfind("/"))
            new_file = donor_file[:sep + 1] + os.path.basename(path)
            e = dict(e, file=new_file, command=e["command"].replace(donor_file, new_file))
        cmd = e["command"].replace('\\"', "\x00").replace("\\", "/").replace("\x00", '\\"')
        argv = shlex.split(cmd)
        argv[0] = gxx
        if "-o" in argv:
            i = argv.index("-o")
            del argv[i:i + 2]
        argv.insert(1, "-fsyntax-only")
        r = subprocess.run(argv, cwd=BUILD, capture_output=True, text=True)
        return path, r.returncode == 0, (r.stdout + r.stderr).strip()

    ok_all = True
    with ThreadPoolExecutor(max_workers=4) as pool:
        for path, ok, out in pool.map(check, sys.argv[1:]):
            print(f"[{'OK' if ok else 'FAIL'}] {path}")
            if out and not ok:
                print(out[:6000])
            ok_all &= ok
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
