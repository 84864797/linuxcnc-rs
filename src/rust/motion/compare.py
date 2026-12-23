"""Offline differential test against the exact C sources and public headers."""
from pathlib import Path
import os
import re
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
    baseline = Path(os.environ["LINUXCNC_REFERENCE_SRC"])
    expected = run("stock", baseline/"emc/motion/simple_tp.c",baseline/"emc/kinematics/cubic.c")
    actual = run("rust",obj)
    if expected != actual:
        for i,(a,b) in enumerate(zip(expected.splitlines(),actual.splitlines())):
            if a != b:
                raise SystemExit(f"Mismatch at cycle {i}: {a!r} != {b!r}")
        raise SystemExit("Trace length mismatch")
    print(len(actual.splitlines()), "cycles matched, including motion and cubic outputs")

    if sys.platform.startswith("linux"):
        control = (baseline / "emc/motion/control.c").read_text()
        stock_functions = []
        for name in ("joint_feedback_c", "joint_compensate_c"):
            match = re.search(rf"^static void {name}\(.*?^}}", control, re.M | re.S)
            if match is None:
                raise SystemExit(f"Cannot extract C baseline {name}")
            stock_functions.append(match[0])
        includes = ["emc/tp", "emc/motion", "emc/nml_intf", "emc/kinematics",
                    "libnml/posemath", "rtapi", "hal"]
        # Use real motion and posemath types rather than the cubic-only stubs.
        header_dir = work / "headers"
        header_dir.mkdir()
        (header_dir / "joint_stock.inc").write_text("\n\n".join(stock_functions) + "\n")
        joint_cmd = [cc, "-O2", "-ffp-contract=off", "-DULAPI", "-DUSPACE",
                     "-I", str(header_dir), *[f"-I{src / path}" for path in includes],
                     str(here / "joint_trace.c")]

        def joint_trace(name, *args):
            exe = work / name
            subprocess.run([*joint_cmd, *map(str, args), *link, "-lm", "-o", str(exe)], check=True)
            return subprocess.check_output([str(exe)]).splitlines()

        expected = joint_trace("stock-joint", "-DSTOCK")
        actual = joint_trace("rust-joint", obj)
        if expected != actual:
            for i, (a, b) in enumerate(zip(expected, actual)):
                if a != b:
                    raise SystemExit(f"Joint I/O mismatch at sample {i}: {a!r} != {b!r}")
            raise SystemExit("Joint I/O trace length mismatch")
        print(len(actual), "cycles matched, including joint feedback and compensation")
