# SPDX-License-Identifier: GPL-2.0-or-later
"""Bounded bridge between GLCanon tuples and immutable Rust-owned blocks."""
from bisect import bisect_right
from concurrent.futures import ThreadPoolExecutor
from itertools import chain
import ctypes as C
import math
import operator
import os
import struct
import sys
import weakref
from collections.abc import Sequence
from functools import lru_cache
from pathlib import Path

Point = C.c_double * 9


class Arc(C.Structure):
    _fields_ = [(name, C.c_double * 9) for name in ("start", "g5x", "g92")] + [
        ("rotation", C.c_double * 2), ("end", C.c_double * 9),
        ("center", C.c_double * 2), ("length_units", C.c_double),
        ("plane", C.c_int), ("turns", C.c_int), ("division", C.c_int),
    ]


class Dwell(C.Structure):
    _fields_ = [("line", C.c_int), ("plane", C.c_int), ("position", C.c_double * 3),
                ("color", C.c_double * 3)]


LIMIT = 4096
FULL = struct.Struct("=q22d")
LINKED = struct.Struct("=q72x13d")
POINT = struct.Struct("=9d")
XYZ = struct.Struct("=q10d")
PAD = (0.0,)*6
_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="pathview")


@lru_cache(maxsize=1)
def backend():
    try:
        lib = C.CDLL(str(Path(__file__).with_name("libpathview_cache.so")))
        ptr, size = C.c_void_p, C.c_size_t
        for name, args, result in [
            ("pv_block_new", [ptr, size], ptr),
            ("pv_restore_block", [C.c_char_p, size, size], ptr),
            ("pv_block_stride", [ptr], size),
            ("pv_block_data", [ptr], ptr),
            ("pv_block_find", [ptr,C.c_int64,ptr,size],size),
            ("pv_block_free", [ptr], None),
            ("pv_chain", [ptr,ptr,size,C.c_int64,ptr], C.c_int),
            ("pv_finish_moves", [ptr,size,ptr], ptr),
            ("pv_bounds", [ptr,ptr,C.c_int,ptr], C.c_int),
            ("pv_linear", [ptr,ptr,size,ptr,ptr,C.c_int], C.c_int),
            ("pv_metrics", [ptr,C.c_int,C.c_double,ptr], C.c_int),
        ]:
            func = getattr(lib, name)
            func.argtypes, func.restype = args, result
        if hasattr(lib, "pv_arc"):
            lib.pv_arc.argtypes = [C.POINTER(Arc), ptr, size]
            lib.pv_arc.restype = size
        if hasattr(lib, "pv_draw_geometry"):
            lib.pv_draw_geometry.argtypes = [ptr, C.c_int, C.c_char_p, size, ptr, C.c_uint, C.c_int]
            lib.pv_draw_geometry.restype = C.c_int
        if hasattr(lib, "pv_highlight"):
            lib.pv_highlight.argtypes = [ptr, C.c_int64, C.c_char_p, size, ptr, C.c_uint, C.c_int, ptr]
            lib.pv_highlight.restype = None
        if hasattr(lib, "pv_draw_dwells"):
            lib.pv_draw_dwells.argtypes = [ptr, size, C.c_double, C.c_int, C.c_int]
            lib.pv_draw_dwells.restype = None
        if hasattr(lib, "pv_draw_xyz"):
            lib.pv_draw_xyz.argtypes = [ptr, C.c_int]
            lib.pv_draw_xyz.restype = C.c_int
        return lib
    except (OSError, AttributeError) as err:
        print("[PathView] stock lists:",err,file=sys.stderr)
        return None


class Block:
    def __init__(self, lib, raw, count, links=None, *, width=None):
        self.lib = lib
        if width is not None:
            if not isinstance(raw, bytes) or len(raw) != width * count:
                raise ValueError("Invalid preview block length")
            self.ptr = lib.pv_restore_block(raw, len(raw), width)
        else:
            self.ptr = (lib.pv_block_new(raw, count) if links is None else
                        lib.pv_finish_moves(raw, count, links))
        if not self.ptr:
            raise MemoryError("PathView block allocation failed")
        weakref.finalize(self, lib.pv_block_free, self.ptr)
        stride = lib.pv_block_stride(self.ptr)
        self.fmt = {XYZ.size: XYZ, FULL.size: FULL}[stride]
        self._buf = (C.c_ubyte*(count*stride)).from_address(lib.pv_block_data(self.ptr))
        self.count = count

    def matched(self, line):
        indexes = (C.c_uint32 * self.count)()
        n = self.lib.pv_block_find(self.ptr, line, indexes, self.count)
        return indexes[:n]


def unpack(t, rapid):
    if len(t) == 11:
        a, b = t[1:4]+PAD, t[4:7]+PAD
    else:
        a, b = t[1:10], t[10:19]
    if rapid:
        return (t[0], a, b, t[-3:])
    return (t[0], a, b, t[-4], t[-3:])


class Segments(Sequence):
    """Append-only sequence. One bounded, aligned staging block per type."""
    def __init__(self, lib, rapid=False):
        self.lib, self.rapid = lib, rapid
        self.blocks = []
        self.raw = None
        self.pending = 0
        self.total = 0
        self.starts = []
        self._job = None
        self._previous = None
        self._links = None
        self._linkable = hasattr(lib, "pv_finish_moves")
        self.background = (isinstance(lib, C.CDLL) and
                           os.getenv("LINUXCNC_PATHVIEW_ASYNC", "0") == "1")
        self.native_draw = (getattr(lib, "pv_draw_xyz", None)
                            if os.getenv("LINUXCNC_PATHVIEW_DRAW", "1") != "0" else None)

    def __len__(self):
        return self.total

    def append(self, row):
        if self.rapid:
            line, start, end, offset = row
            rate = 0.
        else:
            line, start, end, rate, offset = row
        if len(start)!=9 or len(end)!=9 or len(offset)!=3:
            raise ValueError("Expected 9-axis endpoints and XYZ offset")
        if self.raw is None:
            self.raw = (C.c_uint64 * (23*LIMIT))()
        if self._linkable and start is self._previous and type(start) is tuple:
            if self._links is None:
                self._links = (C.c_ubyte * LIMIT)()
            # Avoid constructing the temporary *args list on every linear move.
            LINKED.pack_into(self.raw, self.pending*FULL.size, line,
                             end[0], end[1], end[2], end[3], end[4], end[5],
                             end[6], end[7], end[8], rate, offset[0], offset[1], offset[2])
            self._links[self.pending] = 1
        else:
            FULL.pack_into(self.raw,self.pending*FULL.size,line,*start,*end,rate,*offset)
        self._previous = end
        self.pending += 1
        self.total += 1
        if self.pending == LIMIT:
            self._flush()

    def append_chain(self, line, start, ends, rate, offset):
        """Pack only the points once. Rust supplies shared endpoints and modal data."""
        native = isinstance(ends, C.Array) and ends._type_ is Point
        if self.rapid or not hasattr(self.lib, "pv_chain") or not (native or isinstance(ends, (tuple, list))):
            return False
        if not -(1 << 63) <= line < (1 << 63):
            raise OverflowError("PathView line number")
        if len(start) != 9 or len(offset) != 3 or (not native and any(len(p) != 9 for p in ends)):
            raise ValueError("Expected 9-axis endpoints and XYZ offset")
        modal = (C.c_double * 4)(rate, *offset)
        pos = 0
        while pos < len(ends):
            count = min(LIMIT - self.pending, len(ends) - pos)
            points = (C.c_double * (9*(count+1)))()
            if native:
                POINT.pack_into(points, 0, *start)
                C.memmove(C.byref(points, POINT.size), C.byref(ends, pos*POINT.size), count*POINT.size)
            else:
                part = ends[pos:pos+count]
                struct.pack_into("=%dd" % len(points), points, 0, *chain(start, chain.from_iterable(part)))
            if self.raw is None:
                self.raw = (C.c_uint64 * (23*LIMIT))()
            dst = C.byref(self.raw, self.pending * FULL.size)
            if not self.lib.pv_chain(dst, points, count, line, modal):
                raise RuntimeError("PathView chain rejected")
            self.pending += count
            self.total += count
            pos += count
            start = tuple(ends[pos-1])
            self._previous = start
            if self.pending == LIMIT:
                self._flush()
        return True

    def _join(self):
        if self._job is not None:
            self.blocks.append(self._job.result())
            self._job = None

    def _flush(self):
        if self.pending:
            # At most one in-flight buffer per group. ctypes releases the GIL
            # during Rust encoding. Never call the interpreter or GL here.
            self._join()
            queued = self.background and self.pending == LIMIT
            if queued:
                self._job = _worker.submit(Block, self.lib, self.raw, self.pending, self._links)
            else:
                self.blocks.append(Block(self.lib,self.raw,self.pending,self._links))
            self.starts.append(self.total-self.pending)
            # Rust owns the copied block. Reuse a full synchronous buffer
            # until seal, never a buffer still owned by the worker.
            if queued or self.pending != LIMIT:
                self.raw = None
            self.pending = 0
            self._previous = self._links = None

    def seal(self):
        # Only seal once preview parsing has finished. Record offsets so
        # further appends after a partial block keep indexing correct.
        self._flush()
        self._join()
        self.raw = None

    def __getitem__(self, i):
        if isinstance(i,slice):
            return [self[j] for j in range(*i.indices(len(self)))]
        i = operator.index(i)
        if i < 0:
            i += self.total
        if not 0 <= i < self.total:
            raise IndexError(i)
        boundary = self.total-self.pending
        if i >= boundary:
            pos = i-boundary
            t = FULL.unpack_from(self.raw,pos*FULL.size)
            if self._links is not None and self._links[pos]:
                start = POINT.unpack_from(self.raw,(pos-1)*FULL.size+80)
                t = (t[0],)+start+t[10:]
        else:
            self._join()
            k = bisect_right(self.starts,i)-1
            b = self.blocks[k]
            t = b.fmt.unpack_from(b._buf,(i-self.starts[k])*b.fmt.size)
        return unpack(t,self.rapid)

    def batches(self, geometry=None, selection=False, rotation=None):
        self._join()
        identity = geometry in ("XYZ", "ZYX") or (
            geometry == "WVUCBAZYX" and (rotation is None or not rotation[2]))
        direct = self.native_draw if identity else None
        general = getattr(self.lib, "pv_draw_geometry", None) if self.native_draw and rotation is not None else None
        if general:
            encoded = geometry.encode("utf8")
            offsets, mask, respect = rotation
            origin = (C.c_double * 3)(*offsets)
        for b in self.blocks:
            if direct and b.fmt is XYZ and direct(b.ptr, int(selection)):
                continue
            if general and general(b.ptr, int(selection), encoded, len(encoded), origin, mask, respect):
                continue
            yield [unpack(t,self.rapid) for t in b.fmt.iter_unpack(b._buf)]
        if self.pending:
            yield [self[i] for i in range(self.total-self.pending,self.total)]

    def __iter__(self):
        for batch in self.batches():
            yield from batch

    def highlight(self, line, geometry, rotation, sums):
        if not (self.native_draw and rotation is not None and hasattr(self.lib, "pv_highlight")):
            return self.matching(line)
        if line is None or not -(1 << 63) <= line < (1 << 63):
            return ()
        self._join()
        angles = geometry.encode("utf8")
        offsets, mask, respect = rotation
        origin = (C.c_double * 3)(*offsets)
        for block in self.blocks:
            self.lib.pv_highlight(block.ptr, line, angles, len(angles), origin, mask, respect, sums)
        pending = (self[i] for i in range(self.total-self.pending, self.total))
        return (row for row in pending if row[0] == line)

    def matching(self,line):
        if line is None:
            return
        line=operator.index(line)
        if not -(1<<63) <= line < (1<<63):
            return
        self._join()
        for k,b in enumerate(self.blocks):
            for i in b.matched(line):
                yield self[self.starts[k]+i]
        for i in range(self.total-self.pending,self.total):
            row=self[i]
            if row[0]==line:
                yield row


def linear(canon, rapid, payload):
    """Consume a run under one modal state. Never cross a change of units or offsets."""
    if canon.suppress > 0:
        return
    if not isinstance(payload, bytes) or not payload or len(payload) % 80:
        raise ValueError("Invalid linear preview batch")
    group = canon.traverse if rapid else canon.feed
    skip = rapid and canon.first_move
    modal = (C.c_double * 25)(
        *(getattr(canon, prefix+axis) for prefix in ("g92_offset_", "g5x_offset_")
          for axis in "xyzabcuvw"),
        canon.rotation_xy, getattr(canon, "rotation_cos", 1.), getattr(canon, "rotation_sin", 0.),
        0. if rapid else canon.feedrate, canon.xo, canon.yo, canon.zo)
    cursor = (C.c_double * 9)(*canon.lo)
    data = C.c_char_p(payload)
    base = C.cast(data, C.c_void_p).value
    pos = 0
    while pos < len(payload):
        count = min((len(payload)-pos)//80, LIMIT-group.pending)
        dst = None
        if not skip:
            if group.raw is None:
                group.raw = (C.c_uint64 * (23*LIMIT))()
            dst = C.byref(group.raw, group.pending*FULL.size)
        if not group.lib.pv_linear(dst, base+pos, count, modal, cursor, int(skip)):
            raise RuntimeError("PathView linear batch rejected")
        pos += count*80
        if not skip:
            group._previous = None
            group.pending += count
            group.total += count
            if group.pending == LIMIT:
                group._flush()
    canon.lo = tuple(cursor)
    if not rapid:
        canon.first_move = False


def draw_dwells(group, rows, alpha, selection, lathe):
    if not isinstance(group, Segments) or not group.native_draw or not hasattr(group.lib, "pv_draw_dwells"):
        return False
    if any(not -(1 << 31) <= row[0] < (1 << 31) for row in rows):
        return False
    records = (Dwell * len(rows))()
    for index, (line, color, x, y, z, plane) in enumerate(rows):
        records[index] = Dwell(line, plane, (C.c_double * 3)(x, y, z), (C.c_double * 3)(*color))
    group.lib.pv_draw_dwells(records, len(rows), alpha, selection, lathe)
    return True


def highlight_sums():
    return (C.c_double * 4)()


def arc_points(canon, x, y, cx, cy, turns, z, a, b, c, u, v, w):
    group = canon.arcfeed
    if (not isinstance(group, Segments) or not hasattr(group.lib, "pv_arc")
            or not hasattr(canon, "get_external_length_units")):
        return None

    def offsets(prefix):
        return (C.c_double * 9)(*(getattr(canon, prefix+axis) for axis in "xyzabcuvw"))

    arc = Arc((C.c_double * 9)(*canon.lo), offsets("g5x_offset_"), offsets("g92_offset_"),
              (C.c_double * 2)(getattr(canon, "rotation_cos", 1.), getattr(canon, "rotation_sin", 0.)),
              (C.c_double * 9)(x, y, z, a, b, c, u, v, w), (C.c_double * 2)(cx, cy),
              canon.get_external_length_units(), canon.plane, turns, canon.arcdivision)
    count = group.lib.pv_arc(C.byref(arc), None, 0)
    if not count:
        raise ValueError("Invalid preview arc")
    points = (Point * count)()
    if group.lib.pv_arc(C.byref(arc), points, count) != count:
        raise RuntimeError("PathView arc generation failed")
    return points


def program_metrics(canon, speed):
    native = metrics(canon, speed)
    if native is not None:
        return native
    def distance(row):
        x, y, z = row[1][:3]
        p, q, r = row[2][:3]
        return ((x-p)**2 + (y-q)**2 + (z-r)**2)**0.5
    t, f, a = canon.traverse, canon.feed, canon.arcfeed
    return (sum(map(distance, t)), sum(map(distance, f))+sum(map(distance, a)),
            sum(distance(r)/min(speed, r[3]) for r in f) +
            sum(distance(r)/min(speed, r[3]) for r in a) +
            sum(distance(r)/speed for r in t) + canon.dwell_time)


def metrics(canon, speed):
    """Return rapid distance, feed distance and estimated time in internal units."""
    results = []
    for group in (canon.traverse, canon.feed, canon.arcfeed):
        if not isinstance(group, Segments) or not hasattr(group.lib, "pv_metrics"):
            return None
        group.seal()
        out = (C.c_double * 2)()
        for block in group.blocks:
            if not group.lib.pv_metrics(block.ptr, group.rapid, speed, out):
                return None
        results.append(out)
    t, f, a = results
    return t[0], f[0]+a[0], f[1]+a[1]+t[1]+canon.dwell_time


def bounds(groups, rotation=None):
    """Sealed groups. Unrotated preview is a single combined sequence."""
    if not all(isinstance(g, Segments) and hasattr(g.lib, "pv_bounds") for g in groups):
        return None
    transform = None
    if rotation is not None:
        transform = (C.c_double * 4)(rotation.c, rotation.s, rotation.x, rotation.y)
    out = (C.c_double * 12)(*(([9e99]*3 + [-9e99]*3)*2))
    nonempty = [g for g in groups if g]
    for group in nonempty:
        group.seal()
        for block in group.blocks:
            last = block is group.blocks[-1] and (rotation is None or group is nonempty[-1])
            if not group.lib.pv_bounds(block.ptr, transform, int(last), out):
                return None
    return tuple(out[i:i+3] for i in range(0, 12, 3))


def create():
    if os.environ.get("LINUXCNC_PATHVIEW_STORE","1")!="0":
        lib=backend()
        if lib is not None:
            return Segments(lib,True),Segments(lib),Segments(lib)
    return [],[],[]


def matches(lines,line):
    if isinstance(lines,Segments):
        return lines.matching(line)
    return (row for row in lines if row[0]==line)


class Unrotated(Sequence):
    """Reuse upstream gcode.calc_extents, including its final endpoint rule."""
    def __init__(self,canon):
        self.groups = (canon.feed,canon.arcfeed,canon.traverse)
        self.sizes = tuple(map(len,self.groups))
        a=math.radians(-canon.rotation_xy)
        self.c,self.s=math.cos(a),math.sin(a)
        self.x,self.y=canon.g5x_offset_x,canon.g5x_offset_y

    def __len__(self):
        return sum(self.sizes)

    def point(self,p):
        x,y=p[0]-self.x,p[1]-self.y
        return (x*self.c-y*self.s+self.x,x*self.s+y*self.c+self.y)+p[2:]

    def __getitem__(self,i):
        if isinstance(i,slice):
            return [self[j] for j in range(*i.indices(len(self)))]
        i=operator.index(i)
        if i<0: i+=len(self)
        if i<0: raise IndexError(i)
        for group,n in zip(self.groups,self.sizes):
            if i<n:
                r=group[i]
                return (r[0],self.point(r[1]),self.point(r[2]))+r[3:]
            i-=n
        raise IndexError(i)
