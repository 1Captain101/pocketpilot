#!/usr/bin/env python3
"""Build map/places.geo from map/places.dat for the O-NAV Near me list.

Format: "GEO2" + u32 count + count x 20 bytes + 1801 x u32 row starts:
  u32 cell (0.1 degree cell id), u32 dat offset, f32 lat, f32 lon, u8 db, 3 pad
Records are sorted by cell. The row starts give the record range for each
latitude degree row, so the firmware can jump straight to the nearby rows.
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
    # Row directory: row r holds all cells with ilat == r. Cell = ilat*3600+ilon.
    counts = [0] * 1800
    for cell, _, _, _ in recs:
        counts[cell // 3600] += 1
    rows = [0] * 1801
    acc = 0
    for i in range(1800):
        rows[i] = acc
        acc += counts[i]
    rows[1800] = acc
    out = bytearray(b"GEO2" + struct.pack("<I", len(recs)))
    for cell, roff, lat, lon in recs:
        out += struct.pack("<IIffB3x", cell, roff, lat, lon, 0)
    out += struct.pack("<1801I", *rows)
    with open(OUT, "wb") as f:
        f.write(out)
    print(f"Wrote {OUT}: {len(recs)} places, {len(out) / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
