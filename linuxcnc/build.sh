#!/bin/bash
# Builds motioncard.so, and the simulated card for the tests. Everything goes into linuxcnc/build
set -e
here=$(cd "$(dirname "$0")" && pwd)
LINUXCNC=${LINUXCNC:-/home/pi/mycnc/linuxcnc}
. "$LINUXCNC/scripts/rip-environment" >/dev/null
mkdir -p "$here/build"
cd "$here/build"
halcompile --compile "$here/motioncard.c"
gcc -O2 -Wall -o simcard -I"$here/test/sim" -I"$here/../Core/Inc" \
    "$here/test/sim/simcard.c" "$here/../Core/Src/motion.c" "$here/../Core/Src/stepgen.c"
echo "Done: $here/build/motioncard.so"
