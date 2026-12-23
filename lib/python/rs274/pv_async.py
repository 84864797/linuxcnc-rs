# SPDX-License-Identifier: GPL-2.0-or-later
"""Isolated Gremlin preview. No GTK, GL or live status access in the reader."""
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
from types import SimpleNamespace

from rs274 import pv_store

_pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="preview-reader")
_groups = ("traverse", "feed", "arcfeed")
_header = struct.Struct("=II")
_result_fields = ("g5x_offset_x", "g5x_offset_y", "dwell_time", "tool_list",
                  "foam_z", "foam_w", "lineno", "notify", "notify_message")


def dump(canon, stream):
    for name in _groups:
        group = getattr(canon, name)
        group.seal()
        for block in group.blocks:
            stream.write(_header.pack(block.count, block.fmt.size))
            stream.write(block._buf)
        stream.write(_header.pack(0, 0))


def restore(canon, stream):
    for name in _groups:
        group = getattr(canon, name)
        if len(group):
            raise ValueError("Expected fresh preview storage")
        while True:
            count, width = _header.unpack(stream.read(_header.size))
            if not count and not width:
                break
            if not 0 < count <= pv_store.LIMIT or width not in (88, 184):
                raise ValueError("Invalid preview block")
            block = pv_store.Block(group.lib, stream.read(count*width), count, width=width)
            group.starts.append(group.total)
            group.blocks.append(block)
            group.total += count
    if stream.read(1):
        raise ValueError("Unexpected data after preview")


def worker(folder):
    import gcode
    from rs274 import glcanon, interpret

    class Canon(glcanon.GLCanon, interpret.StatMixin):
        def change_tool(self, pocket):
            glcanon.GLCanon.change_tool(self, pocket)
            interpret.StatMixin.change_tool(self, pocket)

    req = json.loads((folder/"request.json").read_text(encoding="utf8"))
    stat = SimpleNamespace(**req["stat"])
    c = Canon(req["colors"], req["geometry"], req["foam"])
    c.arcdivision = req["arcdivision"]
    interpret.StatMixin.__init__(c, stat, req["random"])
    interpret.tool_in_spindle = req["spindle"]
    c.parameter_file = str(folder/"linuxcnc.var")
    parser = gcode.parse
    if os.getenv("LINUXCNC_PATHVIEW_BATCH", "1") != "0":
        parser = getattr(gcode, "parse_pathview", parser)
    result, seq = parser(req["filename"], c, *req["codes"])
    if result > gcode.MIN_ERROR:
        meta = dict(error=gcode.strerror(result), seq=seq)
    else:
        with (folder/"moves.bin").open("wb") as stream:
            dump(c, stream)
        meta = {key: getattr(c, key) for key in _result_fields}
        meta.update(rotation_xy=c.rotation_xy, dwells=c.dwells, lo=c.lo,
                    gcodes=list(getattr(getattr(c, "state", None), "gcodes", ())))
    (folder/"result.json").write_text(json.dumps(meta), encoding="utf8")


class Job:
    def __init__(self, canon, filename, parameter, codes):
        from rs274 import interpret
        stat = {k:getattr(canon.s,k) for k in
                ("axis_mask","angular_units","linear_units","block_delete")}
        stat["tool_table"] = [tuple(t) for t in canon.tools]
        self.request = json.dumps(dict(filename=os.fspath(filename), codes=codes, colors=canon.colors,
            geometry=canon.geometry, foam=canon.is_foam, arcdivision=canon.arcdivision,
            random=canon.random, stat=stat, spindle=interpret.tool_in_spindle))
        self.cancelled = threading.Event()
        self.future = _pool.submit(self.read, canon, filename, parameter)

    def cancel(self):
        self.cancelled.set()
        self.future.cancel()

    def read(self, canon, filename, parameter):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            if parameter:
                shutil.copyfile(parameter, folder/"linuxcnc.var")
            (folder/"request.json").write_text(self.request, encoding="utf8")
            # Separate interpreter state. Only an explicit worker result can
            # replace the preview. Never unpickle objects from a child.
            with subprocess.Popen([sys.executable, "-m", "rs274.pv_async", tmp],
                                  stdin=subprocess.DEVNULL) as child:
                while child.poll() is None:
                    if self.cancelled.wait(0.03):
                        child.kill()
                        return None
                if child.returncode:
                    raise RuntimeError("PathView parser exited with code %d" % child.returncode)
            meta = json.loads((folder/"result.json").read_text(encoding="utf8"))
            if "error" in meta:
                raise ValueError("G-code line %d: %s" % (meta["seq"],meta["error"]))
            with (folder/"moves.bin").open("rb") as stream:
                restore(canon, stream)
            canon.state = SimpleNamespace(gcodes=tuple(meta["gcodes"]))
            canon.dwells[:] = [(n,tuple(color),*coords) for n,color,*coords in meta["dwells"]]
            canon.set_xy_rotation(meta["rotation_xy"])
            for key in _result_fields:
                setattr(canon, key, meta[key])
            canon.lo = tuple(meta["lo"])
            canon.calc_extents()
            with open(filename, "rb") as f:
                canon._pv_lines = sum(1 for _ in f)
            return canon


if __name__ == "__main__":
    worker(Path(sys.argv[1]))
