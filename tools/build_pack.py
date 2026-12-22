#!/usr/bin/env python3
"""Make a road pack folder for /map/packs/<id>/ on the SD card.

A pack is a folder with:
  index.txt   one line per road file: south north west east tier filename
  pack.txt    human-readable name and contents
  *.bin       RD03 road files (hi = detailed, lo = main roads)

Example:
  python3 tools/build_pack.py --id london --name "London" \
      --out /home/obot101ai/O-NAV/packs/london \
      --hi /home/obot101ai/roads_hi.bin --lo /home/obot101ai/roads_lo.bin
"""
import argparse
import os
import shutil
import struct


def rd03_info(path):
    with open(path, "rb") as f:
        head = f.read(12)
        if len(head) < 12 or head[:4] not in (b"RD03", b"RD02", b"RD01"):
            raise ValueError(f"{path}: not a road file")
        n, e = struct.unpack("<II", head[4:12])
        if head[:4] == b"RD03":
            raw = f.read(20)
            if len(raw) == 20:
                grid_n, _res, min_lat, max_lat, min_lon, max_lon = struct.unpack("<HHffff", raw)
                return n, e, min_lat, max_lat, min_lon, max_lon
    raise ValueError(f"{path}: old road file has no bounding box")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", required=True, help="short folder name, e.g. london")
    ap.add_argument("--name", default="", help="display name, e.g. London")
    ap.add_argument("--out", required=True, help="output pack folder")
    ap.add_argument("--hi", default=None, help="detailed RD03 file (optional)")
    ap.add_argument("--lo", default=None, help="main-road RD03 file (optional)")
    args = ap.parse_args()

    if not args.hi and not args.lo:
        raise SystemExit("Give --hi and/or --lo")
    os.makedirs(args.out, exist_ok=True)
    lines = []
    info = []
    for tier, src in (("hi", args.hi), ("lo", args.lo)):
        if not src:
            continue
        n, e, s, north, w, east = rd03_info(src)
        dst_name = f"{args.id}_{tier}.bin"
        dst = os.path.join(args.out, dst_name)
        if os.path.abspath(src) != os.path.abspath(dst):
            shutil.copyfile(src, dst)
        lines.append(f"{s:.6f} {north:.6f} {w:.6f} {east:.6f} {tier} {dst_name}")
        info.append(f"{tier}: {dst_name}, {n} nodes, {e} edges, bbox {s:.4f},{w:.4f} to {north:.4f},{east:.4f}")

    with open(os.path.join(args.out, "index.txt"), "w") as f:
        f.write("# south north west east tier filename\n")
        f.write("\n".join(lines) + "\n")
    with open(os.path.join(args.out, "pack.txt"), "w") as f:
        f.write(f"name={args.name or args.id}\n")
        f.write("\n".join(info) + "\n")
    print("Wrote pack", args.out)
    for line in info:
        print(" ", line)


if __name__ == "__main__":
    main()
