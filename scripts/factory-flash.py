#!/usr/bin/env python3
"""Merge Waveshare's factory ESP32 package into one flash image, at the offsets its flash tool uses
(configure/esp32/multi_download.conf): bootloader 0x1000, partition table 0x8000, boot_app0
(OTA data) 0xe000, app 0x10000. The rest is 0xFF, as erased flash.
    python3 scripts/factory-flash.py UNPACKED_DIR OUT.bin"""
import struct, sys
d, out = sys.argv[1], sys.argv[2]
parts = [(0x1000, "ROS_Driver.ino.bootloader.bin"), (0x8000, "ROS_Driver.ino.partitions.bin"),
         (0xe000, "boot_app0.bin"), (0x10000, "ROS_Driver.ino.bin")]
table = open(f"{d}/ROS_Driver.ino.partitions.bin", "rb").read()
end = 0
for i in range(0, len(table), 32):
    e = table[i:i + 32]
    if e[:2] != b"\xaa\x50": continue
    typ, sub, off, size = struct.unpack("<BBII", e[2:12])
    print(f"  {e[12:28].rstrip(bytes(1)).decode()}: type {typ} sub {sub:#x} at {off:#x} size {size:#x}")
    end = max(end, off + size)
flash = bytearray(b"\xff" * (1 << max(22, (end - 1).bit_length())))   # at least 4 MB
for off, name in parts:
    b = open(f"{d}/{name}", "rb").read()
    flash[off:off + len(b)] = b
open(out, "wb").write(flash)
print(f"{out}: {len(flash) >> 20} MB")
