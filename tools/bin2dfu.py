#!/usr/bin/env python3
"""
bin2dfu.py - wrap a raw STM32 firmware image in a DfuSe (.dfu) container.

The .dfu file can be flashed with ST's DfuSe Demo / STM32CubeProgrammer or
with dfu-util (dfu-util -a 0 -D file.dfu). Default address and USB IDs match
the STM32F303 ROM bootloader used by the NanoVNA-H4.

Usage: bin2dfu.py input.bin output.dfu [address] [name]
"""
import struct
import sys
import zlib


def build_dfuse(data, address=0x08000000, name=b"NanoAA",
                vid=0x0483, pid=0xDF11, device=0xFFFF):
    # one image element: address, size, payload
    element = struct.pack("<II", address, len(data)) + data
    # target prefix: "Target", alt setting 0, named, 255-byte name, size, element count
    target = struct.pack("<6sBI255sII", b"Target", 0, 1, name, len(element), 1) + element
    # file prefix: "DfuSe", version 1, image size (prefix + targets), target count
    body = target
    prefix = struct.pack("<5sBIB", b"DfuSe", 1, 11 + len(body), 1)
    image = prefix + body
    # DFU suffix (DfuSe uses bcdDFU 0x011A); CRC covers everything but the CRC itself
    suffix = struct.pack("<HHHH3sB", device, pid, vid, 0x011A, b"UFD", 16)
    crc = (~zlib.crc32(image + suffix)) & 0xFFFFFFFF
    return image + suffix + struct.pack("<I", crc)


def main():
    if len(sys.argv) < 3:
        print(__doc__.strip())
        sys.exit(1)
    data = open(sys.argv[1], "rb").read()
    address = int(sys.argv[3], 0) if len(sys.argv) > 3 else 0x08000000
    name = sys.argv[4].encode() if len(sys.argv) > 4 else b"NanoAA"
    out = build_dfuse(data, address, name)
    open(sys.argv[2], "wb").write(out)
    print("%s: %d bytes at 0x%08X -> %s (%d bytes)" % (sys.argv[1], len(data), address, sys.argv[2], len(out)))


if __name__ == "__main__":
    main()
