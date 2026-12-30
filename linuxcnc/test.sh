#!/bin/bash
# Tests the driver. Without anything: the simulated card. "test.sh real": the real card
cd "$(dirname "$0")" && . "${LINUXCNC:-/home/pi/mycnc/linuxcnc}/scripts/rip-environment" >/dev/null
exec python3 -u test/test_driver.py "$@" </dev/null
