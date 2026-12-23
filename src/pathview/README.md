# LinuxCNC-RS 2.9.10

Use bash packaging/linuxcnc-rs/package.sh on a clean Debian 12 build host with all
build dependencies. The downstream package is linuxcnc-rs. Normal
upstream dpkg-buildpackage targets are NOT the parallel package recipe.
Only the tree under /opt/linuxcnc-rs and two dedicated public entry
points are included. No system library registration, stock config edits,
package conflicts or privileged helpers are added. For simulation testing
only. The launcher uses private Python, Tcl and library paths in its process.

Run linuxcnc-rs --pathview-check to verify module resolution, then
test with copies of the official sim configs. Never run two controllers
concurrently. Never assume third-party HAL modules or absolute paths work
unchanged. The shared GL cache uses GLX with a double buffered, single
sample default framebuffer. It queries the depth attachment type and uses
a matching 16-, 24- or 32-bit format when available. With an unsupported
format it draws the OpenGL lists directly. Compare with LINUXCNC_PATHVIEW=0.

PathView 2 stores feed, traverse and arcfeed in immutable Rust blocks of up
to 4096 rows. Use LINUXCNC_PATHVIEW_STORE=0 to select upstream Python lists.
This is independent of LINUXCNC_PATHVIEW=0, which controls the framebuffer.
Each XYZ row uses 88 payload bytes, a block with other axes uses 184 per
row. These are native-endian f64 records, not a persistent file format.
pv_store.Segments is an append-only Sequence, not a mutable list.
Rust expands connected segments and batches of arc endpoints. The Rust
bounds pass uses the final endpoint of each group for ordinary extents,
but only the last nonempty group for the combined unrotated sequence.
Linux display lists consume both compact XYZ and full nine-axis blocks.
Rust evaluates the configured axis order, signed axes and rotation offsets,
draws dwell markers, and preserves the source-line IDs used for selection
and highlighting. RS274 canonical arcs use the Rust tessellator, including
the three standard arc planes, helices and multiple turns.
LINUXCNC_PATHVIEW_DRAW=0 disables direct drawing. LINUXCNC_PATHVIEW_ASYNC=1
queues full block encoding on a single worker (one pending job per group).
This encoding option does not move parsing, frontend callbacks or GL.
LINUXCNC_PATHVIEW_LOAD=1 separately enables experimental subprocess loading
for Gremlin. LINUXCNC_PATHVIEW_BATCH=0 restores per-move callbacks for
comparison with the preview extension's native G0/G1 batching.
LINUXCNC_PATHVIEW_PROFILE=1 logs parse, bounds and display list timings.
Check downstream consumers for list identity, mutation or concatenation.
The build runs Rust and native ABI tests and a separate-process 100k-row
benchmark. Compare append, extents, lookup and peak RSS separately.

For a configured run-in-place source build, enable the real interpreter tests
with `PV_TEST_GCODE=1` and run `python3 src/pathview/store_checks.py --native`.
Set `PYTHONPATH` and `LD_LIBRARY_PATH` to the build's Python and library paths.
With the same paths, the offscreen renderer comparison runs through
`EGL_PLATFORM=surfaceless LIBGL_ALWAYS_SOFTWARE=1 PYOPENGL_PLATFORM=egl python3 src/pathview/render_checks.py`.

The AXIS UI was tested separately in Xvfb with private loopback HAL and
Mesa software GLX. It opened a line program, switched to an arc program and
back, selected source lines by clicking the preview, and opened 10,000
feed segments. Cached and directly drawn color and depth matched on the
32-bit depth framebuffer in that session.
