#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
O-NAV 

 map  SD 
  map/tiles/{z}/{x}/{y}.png   256x256 PNG
  map/earth.bin               3D 360x180 RGB565
  map/gcj.txt                 / GCJ-02 


  pip install requests pillow
  python download_tiles.py --dry-run        # 
  python download_tiles.py                  # 
  python download_tiles.py --only -   # 
  python download_tiles.py --lang en        #  / English map labels


"""
import argparse
import io
import math
import os
import random
import struct
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor, as_completed

try:
    import requests
    from PIL import Image, ImageEnhance
except ImportError:
    print(" pip install requests pillow")
    sys.exit(1)

SOURCES = {
    "google": {
        "url": "https://mt{s}.google.com/vt/lyrs=m&hl=en&gl=US&x={x}&y={y}&z={z}",
        "subs": "0123",
        "gcj": False,
        "maxz": 20,
    },
    "esri": {
        "url": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Street_Map/MapServer/tile/{z}/{y}/{x}",
        "subs": "",
        "gcj": False,
        "maxz": 19,
    },
    "esri_img": {
        "url": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
        "subs": "",
        "gcj": False,
        "maxz": 19,
    },
}

LAYERS = [
    ("World", "google", 0, 6, (-85, 85, -180, 180)),
    ("UK", "google", 7, 8, (49.8, 59.0, -8.5, 2.0)),
    ("Greater_London", "google", 9, 17, (51.28, 51.69, -0.51, 0.33)),
    ("Central_South_London", "google", 18, 18, (51.45, 51.54, -0.18, 0.00)),
]

EARTH_W, EARTH_H = 360, 180
EARTH_Z = 3

UA = "O-NAV-offline/1.0 (personal offline use on a handheld device)"
_local = threading.local()


def session():
    s = getattr(_local, "s", None)
    if s is None:
        s = requests.Session()
        s.headers["User-Agent"] = UA
        _local.s = s
    return s


def lat2y(lat, z):
    lat = max(min(lat, 85.0511), -85.0511)
    r = math.radians(lat)
    return (1 - math.log(math.tan(r) + 1 / math.cos(r)) / math.pi) / 2 * (2 ** z)


def lon2x(lon, z):
    return (lon + 180) / 360 * (2 ** z)


def tile_range(box, z):
    s, n, w, e = box
    n_t = 2 ** z
    x0 = int(math.floor(lon2x(w, z)))
    x1 = int(math.floor(lon2x(e, z) - 1e-9))
    y0 = int(math.floor(lat2y(n, z)))
    y1 = int(math.floor(lat2y(s, z) - 1e-9))
    x0, x1 = max(0, x0), min(n_t - 1, x1)
    y0, y1 = max(0, y0), min(n_t - 1, y1)
    return x0, x1, y0, y1


def layer_tiles(layer):
    name, src, z0, z1, box = layer
    for z in range(z0, z1 + 1):
        x0, x1, y0, y1 = tile_range(box, z)
        for x in range(x0, x1 + 1):
            for y in range(y0, y1 + 1):
                yield z, x, y


def count_layer(layer):
    name, src, z0, z1, box = layer
    c = 0
    for z in range(z0, z1 + 1):
        x0, x1, y0, y1 = tile_range(box, z)
        c += (x1 - x0 + 1) * (y1 - y0 + 1)
    return c


def fetch(src, z, x, y, retries=6):
    cfg = SOURCES[src]
    url = cfg["url"].format(s=random.choice(cfg["subs"]) if cfg["subs"] else "", z=z, x=x, y=y)
    for i in range(retries):
        try:
            r = session().get(url, timeout=20)
            if r.status_code == 200 and r.content:
                try:  # reject HTML error pages
                    Image.open(io.BytesIO(r.content)).load()
                    return r.content
                except Exception:
                    pass
            if r.status_code == 404:
                return None
        except requests.RequestException:
            pass
        time.sleep(2.0 * (i + 1) + random.random())  # backoff on 403/429
    return None


def is_blank(im):
    """True for a solid-colour tile or the grey "Map data not yet available" tile."""
    small = im.resize((32, 32))
    colors = small.getcolors(32 * 32)
    if colors:
        top = max(colors)[0]
        if top >= 0.97 * 32 * 32:
            return True
    hist = im.convert("L").histogram()
    gray = sum(hist[195:212])
    return gray > 0.85 * im.size[0] * im.size[1]


def to_device_png(data):
    """Return a 256x256 palette PNG, or None for a blank tile."""
    im = Image.open(io.BytesIO(data))
    if im.mode in ("P", "LA", "PA"):
        im = im.convert("RGBA")
    im = im.convert("RGB")
    if im.size != (256, 256):
        im = im.resize((256, 256), Image.LANCZOS)
    if is_blank(im):
        return None
    q = im.quantize(colors=256, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
    out = io.BytesIO()
    q.save(out, format="PNG", optimize=True)
    return out.getvalue()


_empty_lock = threading.Lock()


def load_empty(root):
    p = os.path.join(root, "empty_tiles.txt")
    out = set()
    if os.path.exists(p):
        with open(p) as f:
            for l in f:
                a = l.split()
                if len(a) == 3:
                    out.add(tuple(map(int, a)))
    return out


def add_empty(root, t):
    with _empty_lock:
        with open(os.path.join(root, "empty_tiles.txt"), "a") as f:
            f.write("%d %d %d\n" % t)


def tile_file(root, z, x, y):
    return os.path.join(root, "tiles", str(z), str(x), f"{y}.png")


def download_layer(layer, root, workers, delay, stats, lock):
    name, src, z0, z1, box = layer
    if z1 > SOURCES[src]["maxz"]:
        print(f"  ! {name}: {src} only goes up to Z{SOURCES[src]['maxz']}")
    empty = load_empty(root)
    todo = [t for t in layer_tiles(layer)
            if t not in empty and not os.path.exists(tile_file(root, *t))]
    total = count_layer(layer)
    print(f"\n[{name}] source={src} Z{z0}-{z1}: {total} tiles, {len(todo)} to fetch")
    if not todo:
        return

    def job(t):
        z, x, y = t
        time.sleep(delay)
        data = fetch(src, z, x, y)
        if data is None:
            return t, False, 0
        try:
            png = to_device_png(data)
        except Exception:
            return t, False, 0
        if png is None:
            add_empty(root, t)
            return t, True, 0
        p = tile_file(root, z, x, y)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        tmp = p + ".tmp"
        with open(tmp, "wb") as f:
            f.write(png)
        os.replace(tmp, p)
        return t, True, len(png)

    done = 0
    t0 = time.time()
    with ThreadPoolExecutor(max_workers=workers) as ex:
        futs = [ex.submit(job, t) for t in todo]
        for fu in as_completed(futs):
            t, ok, sz = fu.result()
            with lock:
                done += 1
                if ok:
                    stats["ok"] += 1
                    stats["bytes"] += sz
                else:
                    stats["fail"] += 1
                if done % 50 == 0 or done == len(todo):
                    el = time.time() - t0
                    eta = el / done * (len(todo) - done)
                    print(f"\r  {done}/{len(todo)}  fail {stats['fail']}  "
                          f"{stats['bytes'] / 1e6:.0f}MB  eta {eta / 60:.0f} min   ", end="", flush=True)
    print()


def build_earth(root, workers):
    print("\n[globe] building Z3 texture...")
    z = EARTH_Z
    n = 2 ** z
    big = Image.new("RGB", (256 * n, 256 * n), (170, 200, 220))

    def job(xy):
        x, y = xy
        d = fetch("esri_img", z, x, y)
        return x, y, d

    with ThreadPoolExecutor(max_workers=workers) as ex:
        for x, y, d in ex.map(job, [(x, y) for x in range(n) for y in range(n)]):
            if d:
                big.paste(Image.open(io.BytesIO(d)).convert("RGB"), (x * 256, y * 256))
    write_earth(big, z, os.path.join(root, "earth.bin"))


def write_earth(big, z, path):
    big = ImageEnhance.Color(big).enhance(1.3)
    big = ImageEnhance.Brightness(big).enhance(1.15)
    px = big.load()
    size = big.size[0]
    out = bytearray(b"ERT1" + struct.pack("<HH", EARTH_W, EARTH_H))
    for v in range(EARTH_H):
        lat = 90 - (v + 0.5) * 180 / EARTH_H
        yy = lat2y(max(min(lat, 85.0), -85.0), z) * 256
        for u in range(EARTH_W):
            lon = -180 + (u + 0.5) * 360 / EARTH_W
            xx = lon2x(lon, z) * 256
            r, g, b = px[min(int(xx), size - 1), min(int(yy), size - 1)]
            if abs(lat) > 80:  # polar ice cap
                k = min(1.0, (abs(lat) - 80) / 5)
                r, g, b = [int(c * (1 - k) + 235 * k) for c in (r, g, b)]
            c = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
            out += struct.pack("<H", c)
    with open(path, "wb") as f:
        f.write(out)
    print(f"   wrote {path} ({len(out) // 1024} KB)")


def write_gcj(root):
    lines = ["# zmin zmax south north west east - GCJ-02 offset areas"]
    for name, src, z0, z1, (s, n, w, e) in LAYERS:
        if SOURCES[src]["gcj"]:
            lines.append(f"{z0} {z1} {s} {n} {w} {e}")
    with open(os.path.join(root, "gcj.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description="O-NAV offline map downloader")
    ap.add_argument("--out", default="map", help="output folder (default ./map)")
    ap.add_argument("--dry-run", action="store_true", help="only count tiles")
    ap.add_argument("--only", help="comma-separated layer names from LAYERS")
    ap.add_argument("--workers", type=int, default=3, help="parallel downloads (default 3)")
    ap.add_argument("--delay", type=float, default=0.25, help="seconds to wait before each request")
    ap.add_argument("--earth-only", action="store_true", help="only build the globe texture")
    ap.add_argument("--no-earth", action="store_true", help="do not build the globe texture")
    ap.add_argument("-y", "--yes", action="store_true", help="start without asking")
    a = ap.parse_args()

    layers = LAYERS
    if a.only:
        want = set(a.only.split(","))
        layers = [l for l in LAYERS if l[0] in want]
        if not layers:
            print("No such layer:", a.only)
            return

    total = 0
    print(f"{'layer':<10}{'source':<7}{'zoom':<8}{'tiles':>9}")
    for l in layers:
        c = count_layer(l)
        total += c
        print(f"{l[0]:<10}{l[1]:<7}Z{l[2]}-{l[3]:<5}{c:>9}")
    est = total * 22 / 1024
    print(f"Total {total} tiles, about {est:.0f} MB (at 22 KB per tile)")
    if a.dry_run:
        return
    if a.earth_only:
        os.makedirs(a.out, exist_ok=True)
        build_earth(a.out, a.workers)
        return
    if not a.yes and input("Start download? (y/n) ").strip().lower() != "y":
        return

    os.makedirs(a.out, exist_ok=True)
    stats = {"ok": 0, "fail": 0, "bytes": 0}
    lock = threading.Lock()
    for l in layers:
        download_layer(l, a.out, a.workers, a.delay, stats, lock)
    if stats["fail"]:
        print("\nSome tiles failed, retrying...")
        stats["fail"] = 0
        for l in layers:
            download_layer(l, a.out, max(1, a.workers - 1), a.delay * 2, stats, lock)
    write_gcj(a.out)
    if not a.no_earth and not os.path.exists(os.path.join(a.out, "earth.bin")):
        build_earth(a.out, a.workers)
    print(f"\nDone: {stats['ok']} ok, {stats['fail']} failed")
    print(f"Copy the '{a.out}' folder to the SD card root so tiles sit at /map/tiles/0/0/0.png")


if __name__ == "__main__":
    main()
