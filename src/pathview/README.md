# PathView · LinuxCNC 2.9.10

Experimental downstream build. Only the shared GlCanonDraw program pass changes.
The normal Debian package includes pv_cache.py and libpathview_cache.so.
The cache is enabled by default. LINUXCNC_PATHVIEW=0 forces stock drawing.
No INI keys, HAL pins, motion code, interpreter or original configuration files are changed.

Build on Debian 12 with bash src/pathview/package.sh from a branch prepared
by create-branch.sh. Test on an isolated simulation machine first. Compare
the same configuration in both modes. Verify rapids, line selection, live
plot, reload, extents, view changes, machine offsets and tool occlusion.
Look for [PathView2910] hits on stderr. Unsupported buffers, grids or
transparency use the original lists. The cache needs a GLX context with a
single-sample double buffered default framebuffer and 24-bit depth.
It does not accelerate initial parsing or replace GLCanon geometry storage.
No claim of compatibility with all frontends or custom configurations.
When distributing a build, include corresponding full source, patches,
build scripts and the upstream license notices.
