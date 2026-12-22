#!/usr/bin/env python3
"""Build map/places.geo from map/places.dat for the O-NAV Near me list.

Format: "GEO1" + u32 count + count x 20 bytes:
  u32 cell (0.1 degree cell id), u32 dat offset, f32 lat, f32 lon, u8 db, 3 pad
Records are sorted by cell, so the firmware can binary-search nearby cells.
"""
import math
import os
import struct
import sys

SRC = sys.argv[1] if len(sys.argv) > 1 else "map/places.dat"
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(SRC), "places.geo")


def cell_of(lat, lon):
    ilat = max(0, min(1799, int(math.floor((lat + 90.0) * 10.0))))
    ilon = max(0, min(3599, int(math.floor((lon + 180.0) * 10.0))))
    return ilat * 3600 + ilon


def main():
    d = open(SRC, "rb").read()
    if d[:4] != b"PLC1":
        raise SystemExit("Bad places.dat header")
    n = struct.unpack("<I", d[4:8])[0]
    off = 8
    recs = []
    for _ in range(n):
        lat, lon, rank, zoom, le, lz, ld, ls = struct.unpack_from("<ffHBBBBB", d, off)
        recs.append((cell_of(lat, lon), off, lat, lon))
        off += 15 + le + lz + ld + ls
    recs.sort(key=lambda r: r[0])
    out = bytearray(b"GEO1" + struct.pack("<I", len(recs)))
    for cell, roff, lat, lon in recs:
        out += struct.pack("<IIffB3x", cell, roff, lat, lon, 0)
    with open(OUT, "wb") as f:
        f.write(out)
    print(f"Wrote {OUT}: {len(recs)} places, {len(out) / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
