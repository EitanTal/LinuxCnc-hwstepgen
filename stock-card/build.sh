#!/bin/bash
# Builds rnrcard.so into stock-card/build
set -e
here=$(cd "$(dirname "$0")" && pwd)
. "${LINUXCNC:-/home/pi/mycnc/linuxcnc}/scripts/rip-environment" >/dev/null
mkdir -p "$here/build"; cd "$here/build"
halcompile --compile "$here/rnrcard.c"
