#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Open AXIS on the desktop with the private Rust software loopback."""
import argparse
from configparser import ConfigParser
from contextlib import ExitStack
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import tempfile

from gcode import component, wait_for


HERE = Path(__file__).resolve().parent
IPC_KEYS = {1397312882, 1397312883, *range(1397312891, 1397312896)}


def ipc_keys(kind):
    rows = Path("/proc/sysvipc", kind).read_text().splitlines()[1:]
    return {int(row.split()[0]) for row in rows}


def stop_hal(hal, socket):
    if not socket.exists():
        return
    for command in ("stop", "unload all"):
        subprocess.run([hal, *command.split()], check=True, timeout=10)
    wait_for(lambda: not socket.exists() and not (IPC_KEYS & (ipc_keys("shm") | ipc_keys("sem"))),
             "private HAL and NML shutdown")


def axis_ini(program_dir):
    return (HERE / "sim.ini").read_text().replace("DISPLAY = dummy", (
        "DISPLAY = axis\nPROGRAM_PREFIX = " + str(program_dir) +
        "\nMDI_HISTORY_FILE = axis-mdi-history\nUSER_COMMAND_FILE = sim-user.py"
    )).replace("MACHINE = Rust queue XYZ loopback", "MACHINE = LinuxCNC-RS XYZ Simulation")


def launch(rip, program, config_dir=None):
    if not os.environ.get("DISPLAY"):
        raise SystemExit("Open a terminal in the graphical desktop and run this command there.")
    if not (rip / ".private-motmod-sim").is_file():
        raise SystemExit("Pass a private USPACE build created by motmod/prepare.sh.")
    if os.geteuid() == 0 or (rip / "bin/rtapi_app").stat().st_mode & 0o4000:
        raise SystemExit("Use the unprivileged private build without sudo.")
    required = ("bin/axis", "bin/io", "bin/milltask", "lib/python/linuxcnc.so",
                "lib/python/gcode.so", "lib/python/_togl.so", "tcl/linuxcnc.so",
                "rtlib/tpmod_rust.so", "rtlib/motmod.so", "lib/python/rs274/libpathview_cache.so")
    missing = [name for name in required if not (rip / name).is_file()]
    if missing:
        raise SystemExit("The private source build is missing " + ", ".join(missing))

    socket = rip / "sim.sock"
    with ExitStack() as stack:
        lock = stack.enter_context((rip / ".sim-lock").open("a"))
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("The private simulation is already in use.") from None
        processes = subprocess.check_output(["ps", "-e", "-o", "comm="], text=True).split()
        if (socket.exists() or (IPC_KEYS | {1212238898}) & (ipc_keys("shm") | ipc_keys("sem"))
                or {"rtapi_app", "milltask", "linuxcnc", "linuxcncsvr"} & set(processes)):
            raise SystemExit("Close the running LinuxCNC instance before starting this simulation.")

        nml = (HERE / "sim.nml").read_bytes()
        loopback = (HERE / "loopback.hal").read_text().replace("loadrt tpmod\n", "loadrt tpmod_rust\n")
        if config_dir is None:
            work = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="axis-sim-", dir=rip)))
            (work / "sim.nml").write_bytes(nml)
            (work / "sim.ini").write_text(axis_ini(program.parent))
            (work / "loopback.hal").write_text(loopback)
        else:
            work = config_dir
            ini = ConfigParser(interpolation=None, strict=False)
            with (work / "sim.ini").open() as config:
                ini.read_file(config)
            if (ini.get("EMC", "NML_FILE", fallback=None) != "sim.nml"
                    or ini.getint("EMCMOT", "SHMEM_KEY", fallback=None) != 1397312883
                    or (work / "sim.nml").read_bytes() != nml
                    or (work / "loopback.hal").read_text() != loopback):
                raise SystemExit("The configuration must use the private AXIS loopback HAL and NML.")
        os.chdir(work)
        for name in ("sim.tbl", "sim.var"):
            if not Path(name).exists():
                Path(name).touch()
        multiarch = subprocess.check_output(["gcc", "-print-multiarch"], text=True).strip()
        os.environ.update(
            CONFIG_DIR=str(work), INI_FILE_NAME=str(work / "sim.ini"),
            LINUXCNC_HOME=str(rip), RTAPI_FIFO_PATH=str(socket),
            PATH=os.pathsep.join((str(rip / "bin"), str(rip / "scripts"), os.environ["PATH"])),
            LD_LIBRARY_PATH=os.pathsep.join((str(rip / "lib"), str(rip / "deps/usr/lib" / multiarch))),
            PYTHONPATH=str(rip / "lib/python"), TCLLIBPATH=str(rip / "tcl"),
            PYOPENGL_PLATFORM="x11",
            AXIS_PREFERENCES=str((config_dir or rip) / ".axis-sim-preferences"),
        )

        hal = rip / "bin/halcmd"
        stack.callback(stop_hal, hal, socket)
        subprocess.run([hal, "-f", "loopback.hal"], check=True, timeout=15)
        io = stack.enter_context(component(rip, "io"))
        wait_for(lambda: {1397312893, 1397312894, 1397312895} <= ipc_keys("shm"), "IO startup", [io])
        for name, source, target in (
            ("estop", "user-enable-out", "emc-enable-in"),
            ("prepare", "tool-prepare", "tool-prepared"),
            ("change", "tool-change", "tool-changed"),
        ):
            subprocess.run([hal, "net", name, f"iocontrol.0.{source}", f"iocontrol.0.{target}"],
                           check=True, timeout=5)
        task = stack.enter_context(component(rip, "milltask"))
        wait_for(lambda: {1397312891, 1397312892} <= ipc_keys("shm"), "task startup", [io, task])
        print(f"LinuxCNC-RS software loopback on {os.environ['DISPLAY']}\n"
              f"Build: {rip}\nProgram: {program}", flush=True)
        return subprocess.run([rip / "bin/axis", "-ini", "sim.ini", program], check=False).returncode


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path, help="private run-in-place USPACE source build")
    parser.add_argument("program", nargs="?", type=Path, default=HERE / "path.ngc")
    parser.add_argument("--config-dir", type=Path, help="directory containing the private sim.ini")
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, interrupt)
    try:
        config_dir = args.config_dir.resolve(strict=True) if args.config_dir else None
        raise SystemExit(launch(args.build.resolve(strict=True), args.program.resolve(strict=True), config_dir))
    except KeyboardInterrupt:
        raise SystemExit(130) from None
