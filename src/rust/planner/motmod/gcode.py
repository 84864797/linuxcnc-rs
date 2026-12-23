# SPDX-License-Identifier: GPL-2.0-only
"""Headless 2.9.10 AUTO test. Only called after loading the private loopback HAL."""
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager, ExitStack

HERE = Path(__file__).resolve().parent


@contextmanager
def component(rip, name):
    proc = subprocess.Popen([rip / "bin" / name, "-ini", "sim.ini"])
    try:
        yield proc
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def wait_for(check, label, processes=(), timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for proc in processes:
            if proc.poll() is not None:
                raise RuntimeError(f"{proc.args[0]} exited with {proc.returncode}")
        if check():
            return
        time.sleep(.005)
    raise TimeoutError(label)


def run(rip, directory):
    if not (rip / ".private-motmod-sim").is_file() or os.environ.get("RTAPI_FIFO_PATH") != str(rip / "sim.sock"):
        raise RuntimeError("Use the private motmod test runner")
    os.chdir(directory)
    os.environ.update(HOME=str(directory), CONFIG_DIR=str(directory),
                      INI_FILE_NAME=str(directory / "sim.ini"), LINUXCNC_HOME=str(rip),
                      PYTHONPATH=str(rip / "lib/python"))
    for name in ("sim.ini", "sim.nml", "path.ngc", "corners.ngc", "mixed.ngc", "helix.ngc",
                 "parabolic.ngc", "spindle-velocity.ngc", "spindle-position.ngc", "rigid-tap.ngc",
                 "abort.ngc"):
        shutil.copyfile(HERE / name, name)
    Path("sim.tbl").touch()
    Path("sim.var").touch()
    hal = rip / "bin/halcmd"

    def buffers_ready(*keys):
        allocated = {int(row.split()[0]) for row in Path("/proc/sysvipc/shm").read_text().splitlines()[1:]}
        return allocated.issuperset(keys)

    with ExitStack() as stack:
        procs = [stack.enter_context(component(rip, "io"))]
        wait_for(lambda: buffers_ready(1397312893, 1397312894, 1397312895), "IO startup", procs)
        for signal, a, b in (("estop", "user-enable-out", "emc-enable-in"),
                             ("prepare", "tool-prepare", "tool-prepared"),
                             ("change", "tool-change", "tool-changed")):
            subprocess.run([hal, "net", signal, "iocontrol.0."+a, "iocontrol.0."+b],
                           check=True, timeout=5)
        procs.append(stack.enter_context(component(rip, "milltask")))
        wait_for(lambda: buffers_ready(1397312891, 1397312892), "task startup", procs)
        # End the client before the NML owners so milltask can remove its status buffer.
        subprocess.run([sys.executable, "-I", "-u", __file__, rip, "--client"],
                       check=True, timeout=45)


def client(rip):
    sys.path.insert(0, str(rip / "lib/python"))
    import linuxcnc as cnc
    if Path(cnc.__file__).resolve() != rip / "lib/python/linuxcnc.so":
        raise RuntimeError("Unexpected Python module")
    cnc.nmlfile = str(Path.cwd() / "sim.nml")
    status, cmd, errors = cnc.stat(), cnc.command(), cnc.error_channel()

    def poll():
        message = errors.poll()
        if message:
            if message[0] in (cnc.NML_ERROR, cnc.OPERATOR_ERROR):
                raise RuntimeError(message)
            print(message)
        status.poll()
        return status

    def issue(fn, *args):
        fn(*args)
        result = cmd.wait_complete(5)
        poll()
        if result != cnc.RCS_DONE:
            raise RuntimeError(f"{fn.__name__}{args} returned {result}")

    wait_for(lambda: poll().task_state == cnc.STATE_ESTOP, "initial ESTOP")
    issue(cmd.state, cnc.STATE_ESTOP_RESET)
    issue(cmd.state, cnc.STATE_ON)
    issue(cmd.mode, cnc.MODE_MANUAL)
    issue(cmd.home, -1)
    wait_for(lambda: all(poll().homed[:3]), "XYZ homing")
    issue(cmd.mode, cnc.MODE_AUTO)

    def start(name):
        issue(cmd.program_open, str(Path.cwd() / name))
        cmd.auto(cnc.AUTO_RUN, 0)

    def idle():
        return (status.interp_state == cnc.INTERP_IDLE and status.inpos
                and status.exec_state == cnc.EXEC_DONE and status.queue == 0)

    start("path.ngc")
    observed = set()

    def finished():
        x, y, z = poll().position[:3]
        if .05 < x < .35 and abs(y) < 1e-8:
            observed.add("X")
        if .01 < y < .09 and abs(math.hypot(x-.4, y-.1)-.1) < 1e-7:
            observed.add("arc")
        if .02 < z < .13:
            observed.add("Z")
        return idle() and math.dist((x,y,z), (.5,.1,.15)) < 1e-7

    wait_for(finished, "AUTO program completion")
    wait_for(lambda: math.dist(poll().actual_position[:3], (.5,.1,.15)) < 1e-7,
             "XYZ feedback")
    if observed != {"X", "arc", "Z"}:
        raise RuntimeError(f"Incomplete trajectory: {observed}")
    print(f"AUTO path.ngc: XYZ homed, G1/G3/G1, feedback {status.actual_position[:3]} mm")
    # Each pair advances X then Y by 0.02 mm. Check the nearest point on
    # the programmed polyline, including both legs around every corner.
    legs = [(.5+i*.02, .1+i*.02) for i in range(16)]
    levels = [status.dout[0]]
    peak = 0.
    start("corners.ngc")

    def corners_done():
        nonlocal peak
        x, y, z = poll().position[:3]
        if not all(map(math.isfinite, (x, y, z))):
            raise RuntimeError("Non-finite G64 position")
        if status.dout[0] != levels[-1]:
            levels.append(status.dout[0])
        deviation = min(min(math.hypot(x-min(max(x,a),a+.02), y-b),
                            math.hypot(x-a-.02, y-min(max(y,b),b+.02))) for a,b in legs)
        if deviation > .0020001 or abs(z-.15) > 1e-7:
            raise RuntimeError(f"G64 deviation {deviation} mm at {(x,y,z)}")
        peak = max(peak, deviation)
        return idle() and math.dist((x,y,z), (.82,.42,.15)) < 1e-7

    wait_for(corners_done, "G64 staircase")
    wait_for(lambda: math.dist(poll().actual_position[:3], (.82,.42,.15)) < 1e-7,
             "G64 feedback")
    if levels != [0,1,0] or peak < 1e-7:
        raise RuntimeError(f"Missing synchronized IO or rounding: {levels}, {peak}")
    print(f"G64: 32 moves, sampled peak deviation {peak:.7f} mm, DOUT0 {levels}")

    # Out and back through the same two quarter circles. The final point
    # equals the start, so require the ordered interior checkpoints as well.
    start("mixed.ngc")
    diagonal = .2 / math.sqrt(2.)
    outbound = [(.72, .42), (.42+diagonal, .42+diagonal),
                (.22+diagonal, .62+diagonal), (.22, .72)]
    checkpoints = outbound + [(.22, .62)] + outbound[::-1]
    index = 0
    peak = 0.

    def mixed_done():
        nonlocal index, peak
        x, y, z = poll().position[:3]
        if not all(map(math.isfinite, (x, y, z))):
            raise RuntimeError("Non-finite mixed path position")
        deviation = min(math.hypot(x-min(.82, max(.62, x)), y-.42),
                        math.hypot(x-.22, y-min(.82, max(.62, y))))
        for cx, cy in ((.42, .42), (.22, .62)):
            if x >= cx and y >= cy:
                deviation = min(deviation, abs(math.hypot(x-cx, y-cy)-.2))
        if deviation > .0020001 or abs(z-.15) > 1e-7:
            raise RuntimeError(f"Mixed path deviation {deviation} at {(x,y,z)}")
        peak = max(peak, deviation)
        if index < len(checkpoints) and math.dist((x,y), checkpoints[index]) < .035:
            index += 1
        return (index == len(checkpoints) and idle() and
                math.dist((x,y,z), (.82,.42,.15)) < 1e-7)

    wait_for(mixed_done, "G64 mixed G3/G2 path")
    wait_for(lambda: math.dist(poll().actual_position[:3], (.82,.42,.15)) < 1e-7,
             "mixed path feedback")
    print(f"Mixed G3/G2: {index} checkpoints, sampled peak deviation {peak:.7f} mm")
    # Accumulate signed sweep independently of the endpoint. All three
    # revolutions end on the same XY point.
    start("helix.ngc")
    previous = (.06, 0.)
    clockwise = counterclockwise = 0.

    def helix_done():
        nonlocal previous, clockwise, counterclockwise
        x, y, z = poll().position[:3]
        radial = (x-.76, y-.42)
        if abs(math.hypot(*radial)-.06) > 1e-8 or not .14999999 <= z <= .18000001:
            raise RuntimeError(f"Unexpected circle/helix position: {(x,y,z)}")
        a, b = previous
        u, v = radial
        delta = math.atan2(a*v-b*u, a*u+b*v)
        clockwise -= min(0., delta)
        counterclockwise += max(0., delta)
        previous = radial
        return idle() and math.dist((x,y,z), (.82,.42,.18)) < 1e-7

    wait_for(helix_done, "full circle and two-turn helix")
    if abs(clockwise-math.tau) > 1e-6 or abs(counterclockwise-2*math.tau) > 1e-6:
        raise RuntimeError(f"Unexpected circle/helix sweep: {clockwise}, {counterclockwise}")
    wait_for(lambda: math.dist(poll().actual_position[:3], (.82,.42,.18)) < 1e-7,
             "helix feedback")
    print("G2 full circle and G3 two-turn helix: verified sweep and XYZ feedback")
    # Select the original parabolic corner path via the private INI HAL pin.
    hal = rip / "bin/halcmd"
    blend_pin = "ini.traj_arc_blend_enable"
    subprocess.run([hal, "setp", blend_pin, "false"], check=True, timeout=5)
    levels = [status.dout[0]]
    overlap_seen = False
    start("parabolic.ngc")

    def parabolic_done():
        nonlocal overlap_seen
        x, y, z = poll().position[:3]
        if status.dout[0] != levels[-1]:
            levels.append(status.dout[0])
        if .5500001 < x < .59 and .4200001 < y < .46:
            overlap_seen = True
        return (overlap_seen and idle() and
                math.dist((x,y,z), (.82,.42,.18)) < 1e-7)

    wait_for(parabolic_done, "G64 parabolic overlap")
    if levels != [0,1,0]:
        raise RuntimeError(f"Unexpected parabolic output sequence: {levels}")
    subprocess.run([hal, "setp", blend_pin, "true"], check=True, timeout=5)
    print(f"G64 parabolic overlap: both axes moved through the corner, DOUT0 {levels}")
    # Feed 10 simulated revolutions per second into the spindle feedback pin.
    subprocess.run([hal, "setp", "spindle.0.speed-in", "10"], check=True, timeout=5)
    subprocess.run([hal, "setp", "spindle.0.at-speed", "true"], check=True, timeout=5)
    saw_sync_speed = False
    reached_far_end = False
    previous_x = .82
    start("spindle-velocity.ngc")

    def spindle_velocity_done():
        nonlocal saw_sync_speed, reached_far_end, previous_x
        x, y, z = poll().position[:3]
        if .84 < x < .92 and x > previous_x and abs(status.current_vel-.4) < 1e-6:
            saw_sync_speed = True
        if x > .93999:
            reached_far_end = True
        previous_x = x
        return (saw_sync_speed and reached_far_end and idle() and
                math.dist((x,y,z), (.82,.42,.18)) < 1e-7)

    wait_for(spindle_velocity_done, "G95 spindle velocity feed and G94 return")
    wait_for(lambda: math.dist(poll().actual_position[:3], (.82,.42,.18)) < 1e-7,
             "G95 feedback")
    subprocess.run([hal, "setp", "spindle.0.speed-in", "0"], check=True, timeout=5)
    subprocess.run([hal, "setp", "spindle.0.at-speed", "false"], check=True, timeout=5)
    print("G95 spindle velocity feed: 10 rev/s × 0.04 mm/rev = 0.4 mm/s; endpoint verified")
    subprocess.run([hal, "-f", str(HERE / "spindle-index.hal")], check=True, timeout=5)
    subprocess.run([hal, "setp", "spindle.0.speed-in", "2"], check=True, timeout=5)
    subprocess.run([hal, "setp", "spindle.0.at-speed", "true"], check=True, timeout=5)
    start("spindle-position.ngc")

    def hal_pin(pin):
        return subprocess.run([hal, "getp", pin], check=True, capture_output=True,
                              text=True, timeout=5).stdout.strip()

    def index_requested():
        return hal_pin("spindle.0.index-enable").upper() == "TRUE"

    wait_for(index_requested, "G33 encoder index request")
    if math.dist(poll().position[:3], (.82,.42,.18)) > 1e-7:
        raise RuntimeError("G33 moved before an encoder index")
    subprocess.run([hal, "setp", "sim-encoder.0.speed", "2"], check=True, timeout=5)

    seen_tracking = False
    reached_thread_end = False

    def spindle_position_done():
        nonlocal seen_tracking, reached_thread_end
        x, y, z = poll().position[:3]
        if not .17999999 <= z <= .28000001:
            raise RuntimeError(f"G33 exceeded programmed travel: {z}")
        if .20 < z < .26 and not reached_thread_end and .03 < status.current_vel < .19:
            seen_tracking = True
        if z > .27999:
            reached_thread_end = True
        return (seen_tracking and reached_thread_end and idle() and
                math.dist((x,y,z), (.82,.42,.18)) < 1e-7)

    wait_for(spindle_position_done, "G33 synchronized travel and G94 return")
    if index_requested():
        raise RuntimeError("Encoder did not acknowledge the G33 index")
    wait_for(lambda: math.dist(poll().actual_position[:3], (.82,.42,.18)) < 1e-7,
             "G33 XYZ feedback")
    subprocess.run([hal, "setp", "sim-encoder.0.speed", "0"], check=True, timeout=5)
    subprocess.run([hal, "setp", "spindle.0.speed-in", "0"], check=True, timeout=5)
    subprocess.run([hal, "setp", "spindle.0.at-speed", "false"], check=True, timeout=5)
    print("G33 spindle position feed: waited for simulated index, reached Z0.28, returned in G94")

    subprocess.run([hal, "-f", str(HERE / "rigid-tap.hal")], check=True, timeout=5)
    subprocess.run([hal, "setp", "spindle.0.at-speed", "true"], check=True, timeout=5)
    start("rigid-tap.ngc")
    tap_commands = []
    deepest_z = .18

    def rigid_tap_done():
        nonlocal deepest_z
        x, y, z = poll().position[:3]
        deepest_z = min(deepest_z, z)
        if not .07 <= z <= .19 or math.dist((x, y), (.82, .42)) > 1e-7:
            raise RuntimeError(f"G33.1 unexpected XYZ travel: {(x, y, z)}")
        speed = float(hal_pin("spindle.0.speed-out-rps"))
        if speed and (not tap_commands or tap_commands[-1] != speed):
            tap_commands.append(speed)
        return (len(tap_commands) >= 3 and idle() and
                math.dist((x, y, z), (.82, .42, .18)) < 1e-7)

    wait_for(rigid_tap_done, "G33.1 depth, two spindle reversals and return")
    if deepest_z > .08001 or tap_commands != [2., -3., 2.]:
        raise RuntimeError(f"G33.1 depth={deepest_z}, spindle commands={tap_commands}")
    wait_for(lambda: math.dist(poll().actual_position[:3], (.82,.42,.18)) < 1e-7,
             "G33.1 XYZ feedback")
    print("G33.1 rigid tap: reached programmed depth, spindle +120/-180/+120 RPM, returned to start")

    # With the spindle stopped, a plain feed must not inherit the tap's at-speed wait.
    subprocess.run([hal, "setp", "spindle.0.at-speed", "false"], check=True, timeout=5)
    start("abort.ngc")
    wait_for(lambda: poll().position[0] < .7 and status.queue > 0, "motion before abort")
    cmd.abort()
    wait_for(lambda: poll().inpos and idle(), "abort and drain")
    stopped = status.position[:3]
    if not .4 < stopped[0] < .7 or status.dout[0]:
        raise RuntimeError(f"Unexpected abort result: {stopped}, DOUT0={status.dout[0]}")
    wait_for(lambda: math.dist(poll().actual_position[:3], stopped) < 1e-7, "abort feedback")
    print(f"AUTO abort at X{stopped[0]:.4f}, queue empty, pending M62 discarded")
    # Change the probe input while each move is active. Keeping the input
    # high between the moves exercises both the contact and release paths.
    for word, initial, target in (("G38.2", "false", "true"), ("G38.4", "true", "false")):
        subprocess.run([hal, "setp", "motion.probe-input", initial], check=True, timeout=5)
        path = Path("probe.ngc")
        path.write_text(f"G91 G94\n{word} X0.12 F6\nG90\nM2\n")
        initial_x = poll().position[0]
        start(path.name)
        wait_for(lambda: poll().probing and status.position[0] > initial_x + .01, f"{word} moving")
        subprocess.run([hal, "setp", "motion.probe-input", target], check=True, timeout=5)
        wait_for(lambda: poll().probe_tripped and idle(), f"{word} stopped")
        if not initial_x + .008 < status.probed_position[0] < initial_x + .115:
            raise RuntimeError(f"{word} unexpected probe position: {status.probed_position[:3]}")
        print(f"{word}: captured X{status.probed_position[0]:.4f} and stopped")
    # Move an external offset in coordinated mode, then clear it in teleop.
    # Use the joint feedback to verify the offset reaches the simulated motor.
    previous_z = poll().actual_position[2]
    subprocess.run([hal, "setp", "axis.z.eoffset-scale", ".001"], check=True, timeout=5)
    subprocess.run([hal, "setp", "axis.z.eoffset-enable", "true"], check=True, timeout=5)
    subprocess.run([hal, "setp", "axis.z.eoffset-counts", "20"], check=True, timeout=5)

    def offset_reached(offset):
        poll()
        return (abs(status.actual_position[2] - previous_z - offset) < 1e-7
                and abs(float(hal_pin("axis.z.eoffset")) - offset) < 1e-7)

    wait_for(lambda: offset_reached(.02), "coordinated Z external offset")
    issue(cmd.mode, cnc.MODE_MANUAL)
    issue(cmd.teleop_enable, 1)
    wait_for(lambda: poll().motion_mode == cnc.TRAJ_MODE_TELEOP, "external offset teleop handoff")
    if not offset_reached(.02):
        raise RuntimeError("External offset changed on entry to teleop")
    subprocess.run([hal, "setp", "axis.z.eoffset-clear", "true"], check=True, timeout=5)
    wait_for(lambda: offset_reached(0.), "clear external offset in teleop")
    print("Z external offset: coordinated +0.02 mm, retained into teleop, then cleared")
    issue(cmd.state, cnc.STATE_OFF)
    issue(cmd.state, cnc.STATE_ESTOP)


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    if sys.argv[2:] == ["--client"]:
        if Path.cwd().parent != root or os.environ.get("RTAPI_FIFO_PATH") != str(root / "sim.sock"):
            raise RuntimeError("Expected a private loopback session")
        client(root)
    else:
        with tempfile.TemporaryDirectory(dir=root) as tmp:
            run(root, Path(tmp))
