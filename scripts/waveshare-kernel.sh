#!/bin/sh
# From Waveshare's Jetson Orin image, what its bootloader uses (extlinux.conf's "primary" entry):
# the kernel, the initrd and the kernel command line, plus the root partition's PARTUUID.
#   sh scripts/waveshare-kernel.sh IMAGE OUTDIR      (needs Homebrew's e2fsprogs for debugfs)
set -eu
img=$1; out=$2
debugfs=$(command -v debugfs || echo /opt/homebrew/opt/e2fsprogs/sbin/debugfs)
test -x "$debugfs" || { echo "debugfs not found: brew install e2fsprogs"; exit 1; }
mkdir -p "$out"
set -- $(python3 "$(dirname "$0")/gpt-app.py" "$img")
for f in Image initrd extlinux/extlinux.conf; do
    "$debugfs" -R "dump /boot/$f $out/$(basename $f)" "$img?offset=$1" 2>/dev/null
done
# the primary entry's APPEND, without UEFI's ${cbootargs}
awk '/^LABEL primary/{p=1} p && $1=="APPEND"{$1=""; sub(/^ /,""); print; exit}' "$out/extlinux.conf" | sed 's/\${cbootargs} *//' > "$out/append"
echo "$2" > "$out/partuuid"
echo "kernel, initrd and command line in $out (root PARTUUID=$2):"; cat "$out/append"
