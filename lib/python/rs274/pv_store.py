# SPDX-License-Identifier: GPL-2.0-or-later
"""Bounded bridge between GLCanon tuples and immutable Rust-owned blocks."""
from bisect import bisect_right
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

LIMIT = 4096
FULL = struct.Struct("=q22d")
XYZ = struct.Struct("=q10d")
PAD = (0.0,)*6


@lru_cache(maxsize=1)
def backend():
    try:
        lib = C.CDLL(str(Path(__file__).with_name("libpathview_cache.so")))
        ptr, size = C.c_void_p, C.c_size_t
        for name, args, result in [
            ("pv_block_new", [ptr, size], ptr),
            ("pv_block_stride", [ptr], size),
            ("pv_block_data", [ptr], ptr),
            ("pv_block_find", [ptr,C.c_int64,ptr,size],size),
            ("pv_block_free", [ptr], None),
        ]:
            func = getattr(lib, name)
            func.argtypes, func.restype = args, result
        return lib
    except (OSError, AttributeError) as err:
        print("[PathView] stock lists:",err,file=sys.stderr)
        return None


class Block:
    def __init__(self, lib, raw, count):
        self.lib = lib
        self.ptr = lib.pv_block_new(raw, count)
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
        FULL.pack_into(self.raw,self.pending*FULL.size,line,*start,*end,rate,*offset)
        self.pending += 1
        self.total += 1
        if self.pending == LIMIT:
            self._flush()

    def _flush(self):
        if self.pending:
            block = Block(self.lib,self.raw,self.pending)
            self.starts.append(self.total-self.pending)
            self.blocks.append(block)
            self.pending = 0
            self.raw = None

    def seal(self):
        # Only seal once preview parsing has finished. Record offsets so
        # further appends after a partial block keep indexing correct.
        self._flush()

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
            t = FULL.unpack_from(self.raw,(i-boundary)*FULL.size)
        else:
            k = bisect_right(self.starts,i)-1
            b = self.blocks[k]
            t = b.fmt.unpack_from(b._buf,(i-self.starts[k])*b.fmt.size)
        return unpack(t,self.rapid)

    def batches(self):
        for b in self.blocks:
            yield [unpack(t,self.rapid) for t in b.fmt.iter_unpack(b._buf)]
        if self.pending:
            yield [unpack(FULL.unpack_from(self.raw,i*FULL.size),self.rapid)
                   for i in range(self.pending)]

    def __iter__(self):
        for batch in self.batches():
            yield from batch

    def matching(self,line):
        if line is None:
            return
        line=operator.index(line)
        if not -(1<<63) <= line < (1<<63):
            return
        for k,b in enumerate(self.blocks):
            for i in b.matched(line):
                yield self[self.starts[k]+i]
        for i in range(self.total-self.pending,self.total):
            row=self[i]
            if row[0]==line:
                yield row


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
