# LinuxCNC PathView 2.9.10

Use bash src/pathview/package.sh on a clean Debian 12 build host with all
build dependencies. The downstream package is linuxcnc-pathview. Normal
upstream dpkg-buildpackage targets are NOT the parallel package recipe.
Only the tree under /opt/linuxcnc-pathview and two dedicated public entry
points are included. No system library registration, stock config edits,
package conflicts or privileged helpers are added. For simulation testing
only. The launcher uses private Python, Tcl and library paths in its process.

Run linuxcnc-pathview --pathview-check to verify module resolution, then
test with copies of the official sim configs. Never run two controllers
concurrently. Never assume third-party HAL modules or absolute paths work
unchanged. The shared GL cache uses GLX with a double buffered, single
sample default framebuffer and 24-bit depth. Compare the same preview with
LINUXCNC_PATHVIEW=0. No initial file loading acceleration is claimed.
