#!/usr/bin/env python3
"""Clean an existing places.dat / places.idx / places.geo set.

- Fold names and details to plain ASCII (the device font has no accents).
- Keep only the English part of a bilingual detail ("中文|English" -> "English").
- Drop the unused Chinese name field.
- Update record offsets in places.idx and places.geo.
"""
import array
import bisect
import os
import struct
import sys
import unicodedata


def clean(text, fallback=""):
    for a, b in (("\u2019", "'"), ("\u2018", "'"), ("\u201c", '"'), ("\u201d", '"'),
                 ("\u2013", "-"), ("\u2014", "-"), ("\u00b7", "-")):
        text = text.replace(a, b)
    text = unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode("ascii")
    text = " ".join(text.split())
    return text or fallback


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else "map"
    dat_p = os.path.join(root, "places.dat")
    idx_p = os.path.join(root, "places.idx")
    geo_p = os.path.join(root, "places.geo")

    data = open(dat_p, "rb").read()
    if data[:4] != b"PLC1":
        raise SystemExit("Bad places.dat header")
    n = struct.unpack_from("<I", data, 4)[0]
    old_offs = array.array("I")
    new_offs = array.array("I")
    out = bytearray(b"PLC1" + struct.pack("<I", n))
    off = 8
    changed_name = 0
    for _ in range(n):
        lat, lon, rank, zoom, le, lz, ld, ls = struct.unpack_from("<ffHBBBBB", data, off)
        p = off + 15
        en = data[p:p + le].decode("utf-8", "replace")
        p += le
        p += lz
        det = data[p:p + ld].decode("utf-8", "replace")
        p += ld
        sr = data[p:p + ls].decode("utf-8", "replace")
        p += ls
        old_offs.append(off)
        new_offs.append(len(out))

        det_en = det.split("|")[-1]
        det_en = clean(det_en)
        en_c = clean(en)
        if not en_c:
            en_c = clean(det_en.split(" - ")[0], "Place")
        if en_c != en:
            changed_name += 1
        sr_c = clean(sr)
        eb = en_c.encode("ascii")[:60]
        detb = det_en.encode("ascii")[:120]
        srb = sr_c.encode("ascii")[:160]
        out += struct.pack("<ffHBBBBB", lat, lon, rank, zoom, len(eb), 0, len(detb), len(srb))
        out += eb + detb + srb
        off = p
    if off != len(data):
        raise SystemExit("places.dat size mismatch")
    tmp = dat_p + ".new"
    with open(tmp, "wb") as f:
        f.write(out)
    os.replace(tmp, dat_p)
    print(f"places.dat: {n} records, {len(out)} bytes, {changed_name} names cleaned")

    # Rebuild the index with the new record offsets, keeping the sorted order.
    idx = open(idx_p, "rb").read()
    if idx[:4] != b"PIX1":
        raise SystemExit("Bad places.idx header")
    ni = struct.unpack_from("<I", idx, 4)[0]
    nidx = bytearray(idx[:8])
    pos = 8
    for _ in range(ni):
        ent = idx[pos:pos + 36]
        old = struct.unpack_from("<I", ent, 22)[0]
        k = bisect.bisect_left(old_offs, old)
        if k >= n or old_offs[k] != old:
            raise SystemExit(f"Index offset {old} not found")
        nidx += ent[:22] + struct.pack("<I", new_offs[k]) + ent[26:]
        pos += 36
    if pos != len(idx):
        raise SystemExit("places.idx size mismatch")
    tmp = idx_p + ".new"
    with open(tmp, "wb") as f:
        f.write(nidx)
    os.replace(tmp, idx_p)
    print(f"places.idx: {ni} keys updated, {len(nidx)} bytes")

    # Rebuild the geo index with the new offsets (order is unchanged).
    geo = open(geo_p, "rb").read()
    if geo[:4] != b"GEO1":
        raise SystemExit("Bad places.geo header")
    ng = struct.unpack_from("<I", geo, 4)[0]
    ngeo = bytearray(geo[:8])
    pos = 8
    for _ in range(ng):
        rec = geo[pos:pos + 20]
        cell, old = struct.unpack_from("<II", rec, 0)
        k = bisect.bisect_left(old_offs, old)
        if k >= n or old_offs[k] != old:
            raise SystemExit(f"Geo offset {old} not found")
        ngeo += struct.pack("<II", cell, new_offs[k]) + rec[8:]
        pos += 20
    if pos != len(geo):
        raise SystemExit("places.geo size mismatch")
    tmp = geo_p + ".new"
    with open(tmp, "wb") as f:
        f.write(ngeo)
    os.replace(tmp, geo_p)
    print(f"places.geo: {ng} records updated, {len(ngeo)} bytes")


if __name__ == "__main__":
    main()
