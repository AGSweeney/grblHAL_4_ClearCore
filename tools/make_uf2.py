"""Converts a ClearCore firmware .bin (linked at 0x4000, after the bootloader) to .uf2.

Same output as Teknic's uf2-builder.exe in the ClearCore library: 256 byte payloads, no family ID.
Usage: make_uf2.py firmware.bin firmware.uf2 [base address, default 0x4000]
"""
import struct
import sys

MAGIC0, MAGIC1, MAGIC_END = 0x0A324655, 0x9E5D5157, 0x0AB16F30
PAYLOAD = 256

src, dst = sys.argv[1], sys.argv[2]
base = int(sys.argv[3], 0) if len(sys.argv) > 3 else 0x4000
data = open(src, "rb").read()
blocks = (len(data) + PAYLOAD - 1) // PAYLOAD
with open(dst, "wb") as f:
    for i in range(blocks):
        chunk = data[i * PAYLOAD:(i + 1) * PAYLOAD].ljust(PAYLOAD, b"\0")
        f.write(struct.pack("<8I", MAGIC0, MAGIC1, 0, base + i * PAYLOAD, PAYLOAD, i, blocks, 0) + chunk
                + bytes(476 - PAYLOAD) + struct.pack("<I", MAGIC_END))
print(f"{dst}: {blocks} blocks, {base:#x}-{base + len(data):#x}")
