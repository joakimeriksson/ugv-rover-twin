#!/usr/bin/env python3
"""Print the byte offset and PARTUUID of a GPT disk image's partition named APP (JetPack's root)."""
import struct, sys, uuid
f = open(sys.argv[1], 'rb'); f.seek(512); h = f.read(92)
if h[:8] != b'EFI PART': sys.exit('no GPT')
lba, n, sz = struct.unpack('<QII', h[72:88]); f.seek(lba * 512); t = f.read(n * sz)
for i in range(n):
    e = t[i * sz:(i + 1) * sz]
    if e[56:128].decode('utf-16le').rstrip('\0') == 'APP':
        print(struct.unpack('<Q', e[32:40])[0] * 512, uuid.UUID(bytes_le=e[16:32])); break
else: sys.exit('no APP partition')
