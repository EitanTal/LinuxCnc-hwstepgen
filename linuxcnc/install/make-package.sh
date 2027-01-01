#!/bin/bash
# Makes the folder that installs claude-mill on the machine's Pi:  make-package.sh [where]
set -e
here=$(cd "$(dirname "$0")" && pwd)
out=${1:-$HOME/dropbox}/claude-mill-install
"$here/../build.sh" >/dev/null
rm -rf "$out"
mkdir -p "$out/files"
cp "$here/install.sh" "$here/uninstall.sh" "$out/"
cp "$here/../build/motioncard.so" "$here/usb-delay-test.py" "$here/update.sh" "$out/files/"
cp -r "$here/../claude-mill" "$out/files/"
cp "$here/99-motioncard.rules" "$out/files/"
changed=; [ -n "$(git -C "$here" status --porcelain -- .. ../../protocol)" ] && changed=" plus changes that aren't in git yet"
echo "made $(date '+%Y-%m-%d %H:%M') from $(git -C "$here" rev-parse --short HEAD)$changed" > "$out/files/version.txt"
cd "$out/files"
find . -type f ! -name md5sums.txt -print0 | sort -z | xargs -0 md5sum > md5sums.txt
echo "Made: $out"
