#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compare public iniFind results for literal section/key pairs in shipped INIs."""
import ctypes as ct
import os
from pathlib import Path
import re
import sys

libc = ct.CDLL(None)
libc.fopen.argtypes = [ct.c_char_p, ct.c_char_p]
libc.fopen.restype = ct.c_void_p
libc.fclose.argtypes = [ct.c_void_p]


def load(path):
    find = ct.CDLL(str(Path(path).resolve())).iniFind
    find.argtypes = [ct.c_void_p, ct.c_char_p, ct.c_char_p]
    find.restype = ct.c_char_p
    return find


def keys(path):
    section = None
    for line in path.read_bytes().splitlines():
        header = re.match(rb"\s*\[([^]]+)\]", line)
        if header:
            section = header[1]
        item = re.match(rb"\s*([A-Za-z_][A-Za-z_0-9.-]*)\s*=", line)
        if section and item:
            yield section, item[1]


def main(old, new):
    reference, candidate = load(old), load(new)
    files = queries = mismatches = 0
    root = Path(__file__).resolve().parents[4] / "configs"
    for path in sorted(root.rglob("*.ini")):
        fp = libc.fopen(os.fsencode(path), b"r")
        if not fp:
            raise OSError(path)
        try:
            files += 1
            for section, key in sorted(set(keys(path))):
                expected = reference(fp, key, section)
                got = candidate(fp, key, section)
                queries += 1
                if got != expected:
                    print(path, section, key, expected, got)
                    mismatches += 1
        finally:
            libc.fclose(fp)
    print(f"{files} INI files, {queries} lookups, {mismatches} mismatches")
    return int(not queries or mismatches != 0)


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
