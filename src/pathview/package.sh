#!/bin/bash
# Compatibility entry point for existing build scripts.
set -eu
exec bash "$(dirname "$0")/../../packaging/linuxcnc-rs/package.sh" "$@"
