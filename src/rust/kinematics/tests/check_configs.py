# SPDX-License-Identifier: GPL-2.0-only
"""Compare literal Trivkins parameter pairs without executing any machine config."""
from pathlib import Path
import re
import subprocess
import sys


def params(path):
    in_kins = False
    for line in path.read_text(errors="replace").splitlines():
        line = re.split("[;#]", line, maxsplit=1)[0].strip()
        if line.startswith("["):
            in_kins = line.lower().startswith("[kins]")
        if in_kins and re.match(r"kinematics\s*=\s*trivkins\b", line, re.I):
            args = dict((k.lower(), v) for k, v in
                        re.findall(r"(\w+)\s*=\s*(\S+)", line.split("=", 1)[1]))
            pair = args.get("coordinates", "-"), args.get("kinstype", "-")
            if not all(re.fullmatch(r"[a-zA-Z0-9-]+", x) for x in pair):
                print("Skipped nonliteral parameters:", path)
                return None
            return pair


if __name__ == "__main__":
    reference, candidate = map(Path, sys.argv[1:])
    cases = []
    for name in subprocess.check_output(["git", "ls-files", "-z", "configs"]).decode().split("\0"):
        if name.lower().endswith(".ini"):
            pair = params(Path(name))
            if pair:
                cases.append(pair)
    if not cases:
        sys.exit("No tracked Trivkins configurations found")
    for coords, kind in sorted(set(cases)):
        subprocess.run([candidate / "src/objects/check-trivkins",
                        reference / "rtlib/trivkins.so", candidate / "rtlib/trivkins.so",
                        coords, kind], check=True)
    print(len(cases), "INI files,", len(set(cases)), "parameter pairs,",
          len({x for x, _ in cases if x != "-"}), "explicit coordinate strings")
