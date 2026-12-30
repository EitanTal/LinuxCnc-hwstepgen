#!/bin/bash
# Tests the mill's configuration in the full LinuxCNC. A window opens for about a minute.
# Without anything: the simulated card. "test-mill.sh real": the real card, no motors and no relays
cd "$(dirname "$0")" && . "${LINUXCNC:-/home/pi/mycnc/linuxcnc}/scripts/rip-environment" >/dev/null
exec python2 -u test/test_mill.py "$@" </dev/null
