#!/usr/bin/env python3
"""Check the ctypes bridge to libaxisgl.so and the Rust-enabled Python paths.

Run with LINUXCNC_AXISGL=1 and PYTHONPATH including lib/python.
"""
import ctypes
import json
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../.."))
sys.path[:0] = [os.path.join(ROOT, "lib/python"), os.path.join(ROOT, "lib/python/rs274")]

import axisgl

assert axisgl.available(), f"libaxisgl.so not loaded: {axisgl.load_error()}"

axisgl._HANDLE = axisgl.new_handle(False)
h = axisgl.handle()
assert h is not None

# Exercise the same primitive emission sequence as the Python differential cases.
axisgl.matrix_mode(0x1700)
axisgl.translatef(1.0, 2.0, 3.0)
axisgl.load_identity()
axisgl.translatef(0.0, 0.0, 0.0)
axisgl.rotatef(27.0, 1.0, 0.0, 0.0)
axisgl.rotatef(74.0, 0.0, 0.0, 1.0)
axisgl.translatef(-1.0, -2.0, -3.0)
calls = json.loads(axisgl.capture_json(h))
assert [c[0] for c in calls] == [
    "glMatrixMode", "glTranslatef", "glLoadIdentity", "glTranslatef",
    "glRotatef", "glRotatef", "glTranslatef",
], calls
assert calls[1][1] == [1.0, 2.0, 3.0]
assert calls[5][1] == [74.0, 0.0, 0.0, 1.0]
# Import the Rust-enabled Python modules (their GL calls now go to Rust).
import glnav
import rs274.OpenGLTk as OpenGLTk
import rs274.glcanon as glcanon
assert glnav.axisgl.available()
assert OpenGLTk.axisgl.available()
assert glcanon.axisgl.available()

# End-to-end check: Rust-enabled glnav.py emits the exact golden call stream.
axisgl.lib().axisgl_reset_capture(h)
class W:
    lat = 12.0
    lon = 34.0
    minlat = -90.0
    maxlat = 90.0
    rotation_vectors = [(1., 0., 0.), (0., 0., 1.)]
w = W()
glnav.glRotateScene(w, 0.5, 1.0, 2.0, 3.0, 120, 90, 40, 60)
assert (w.lat, w.lon) == (27.0, 74.0), (w.lat, w.lon)
rust_calls = json.loads(axisgl.capture_json(h))
gold = {c["name"]: c for c in
        json.load(open(os.path.join(ROOT, "src/rust/axisgl/tests/reference_trace.json")))}
expected = gold["nav_rotate"]["trace"]
assert len(rust_calls) == len(expected), (rust_calls, expected)
for got, want in zip(rust_calls, expected):
    assert got[0] == want[0], (got, want)
    assert len(got[1]) == len(want[1]), (got, want)
    for a, b in zip(got[1], want[1]):
        if isinstance(a, (int, float)):
            assert abs(a - b) <= 1e-12, (got, want)
        else:
            assert all(abs(x - y) <= 1e-12 for x, y in zip(a, b)), (got, want)

print("python bridge: ok,", len(calls), "primitive calls +",
      len(rust_calls), "glnav calls verified against golden trace")
