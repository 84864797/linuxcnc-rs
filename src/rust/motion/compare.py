"""Offline differential test against the exact C sources and public headers."""
from pathlib import Path
import os
import subprocess
import sys
import tempfile

here = Path(__file__).resolve().parent
src = here.parents[1]
cc = os.environ.get("CC", "gcc")
# Debian rustc 1.63 emits unused sections into standalone no_std objects.
link = ["-Wl,--gc-sections"] if sys.platform.startswith("linux") else []
with tempfile.TemporaryDirectory() as td:
    work = Path(td)
    # The two kernels use only sqrt/fabs from RTAPI, no hardware functions.
    (work/"rtapi_math.h").write_text("#include <math.h>\n")
    (work/"posemath.h").write_text("/* No pose types used in cubic.c. */\n")
    cmd = [cc, "-O2", "-ffp-contract=off", "-I", td, "-I", str(src/"emc/motion"),
           "-I", str(src/"emc/kinematics"), str(here/"trace.c")]
    obj = work/"motion.o"
    subprocess.run(["rustc","--edition=2021","--crate-type=lib","--emit=obj",
                    "-Cpanic=abort","-O",str(here/"src/lib.rs"),"-o",str(obj)],check=True)
    def run(name, *files):
        exe = work/(name+".exe")
        subprocess.run([*cmd,*map(str, files),*link,"-lm","-o",str(exe)],check=True)
        return subprocess.check_output([str(exe)])
    expected = run("stock", src/"emc/motion/simple_tp.c",src/"emc/kinematics/cubic.c")
    actual = run("rust",obj)
    if expected != actual:
        for i,(a,b) in enumerate(zip(expected.splitlines(),actual.splitlines())):
            if a != b:
                raise SystemExit(f"Mismatch at cycle {i}: {a!r} != {b!r}")
        raise SystemExit("Trace length mismatch")
    print(len(actual.splitlines()), "cycles matched, including motion and cubic outputs")
