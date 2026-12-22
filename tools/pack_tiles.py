"""Pack map/tiles/{z}/{x}/{y}.png into a few large .pak files.

The firmware reads .pak files first. A few large files copy to the SD card
much faster than tens of thousands of small files.

Usage:
  python pack_tiles.py                 # read ./map/tiles, write ./map_pack/tiles/
  python pack_tiles.py --size 24       # max MB per pack

Format: "TPK1" + u32 count + count x {u64 key, u32 offset, u32 length} + PNG data
key = z<<48 | x<<24 | y. Keys are sorted inside each pack. Packs cover
non-overlapping key ranges.
"""
import argparse, os, struct, glob

SRC = "map/tiles"
OUT = "map_pack/tiles"

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=SRC)
    ap.add_argument("--out", default=OUT)
    ap.add_argument("--size", type=float, default=24, help="max MB per pack")
    a = ap.parse_args()

    keys = []
    for p in glob.glob(os.path.join(a.src, "*", "*", "*.png")):
        parts = p.replace("\\", "/").split("/")
        try:
            y = int(os.path.splitext(parts[-1])[0]); x = int(parts[-2]); z = int(parts[-3])
        except ValueError:
            continue
        keys.append(((z << 48) | (x << 24) | y, p))
    keys.sort()
    tiles = keys
    print(f"{len(tiles)} tiles")

    os.makedirs(a.out, exist_ok=True)
    # remove old packs
    for old in glob.glob(os.path.join(a.out, "*.pak")):
        os.remove(old)

    def write(packs, name, items):
        hdr = bytearray(b"TPK1")
        hdr += struct.pack("<I", len(items))
        body = bytearray()
        base = len(hdr) + 12 * len(items)
        for k, p in items:
            data = open(p, "rb").read()
            hdr += struct.pack("<QII", k, base + len(body), len(data))
            body += data
        path = os.path.join(a.out, name)
        with open(path, "wb") as f:
            f.write(hdr + body)
        return path, len(hdr) + len(body)

    limit = int(a.size * 1e6)
    packs = []
    i = 0
    n = 0
    while i < len(tiles):
        cur = []
        est = 0
        while i < len(tiles) and (not cur or est + os.path.getsize(tiles[i][1]) < limit):
            cur.append(tiles[i]); est += os.path.getsize(tiles[i][1]); i += 1
        n += 1
        path, size = write(packs, f"t{n:03d}.pak", cur)
        print(f"  {path}: {len(cur)} tiles, {size / 1e6:.1f} MB")
        packs.append(path)
    total = sum(os.path.getsize(p) for p in packs)
    print(f"Done: {len(packs)} packs, {total / 1e6:.0f} MB total")
    print("Copy these .pak files to /map/tiles/ on the SD card.")

if __name__ == "__main__":
    main()
