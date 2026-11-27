#!/bin/sh
# Extract the kernel and the root partition's PARTUUID from Waveshare's Jetson Orin image.
#   sh scripts/waveshare-kernel.sh IMAGE OUTDIR      (needs Homebrew's e2fsprogs for debugfs)
set -eu
img=$1; out=$2
debugfs=$(command -v debugfs || echo /opt/homebrew/opt/e2fsprogs/sbin/debugfs)
test -x "$debugfs" || { echo "debugfs not found: brew install e2fsprogs"; exit 1; }
mkdir -p "$out"
set -- $(python3 "$(dirname "$0")/gpt-app.py" "$img")
"$debugfs" -R "dump /boot/Image $out/Image" "$img?offset=$1" 2>/dev/null
echo "$2" > "$out/partuuid"
echo "kernel: $out/Image; root PARTUUID=$2"
