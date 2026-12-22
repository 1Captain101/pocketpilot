#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
O-NAV offline place database builder (run on a PC).

Data sources:
  - GeoNames cities5000: world cities with population above 5000   CC-BY 4.0
  - OurAirports: large and medium airports (search by IATA/ICAO)     public domain
  - OpenStreetMap (Overpass): shops, buildings, schools, roads...    ODbL

Output (put in the SD card /map/ folder):
  map/places.dat   place records
  map/places.idx   sorted prefix index (words / airport codes)

Usage:
  pip install requests babel
  python build_places.py
"""
import argparse
import csv
import io
import json
import math
import os
import re
import struct
import sys
import time
import unicodedata
import zipfile

try:
    import requests
except ImportError:
    print("Run: pip install requests babel")
    sys.exit(1)

# Regions with detailed OSM places: name, (south, north, west, east)
REGIONS = [
    ("London", (51.42, 51.56, -0.22, 0.02)),
]

GEONAMES_CITIES = "https://download.geonames.org/export/dump/cities5000.zip"
GEONAMES_ADMIN1 = "https://download.geonames.org/export/dump/admin1CodesASCII.txt"
AIRPORTS = "https://davidmegginson.github.io/ourairports-data/airports.csv"
OVERPASS = [
    "https://overpass-api.de/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://maps.mail.ru/osm/tools/overpass/api/interpreter",
]
UA = "O-NAV-offline/1.0 (personal offline place index)"
CACHE = "cache"
KEY_LEN = 22


def get(url, cache_name, binary=False):
    os.makedirs(CACHE, exist_ok=True)
    p = os.path.join(CACHE, cache_name)
    if not os.path.exists(p):
        print("  download", url)
        r = requests.get(url, headers={"User-Agent": UA}, timeout=120)
        r.raise_for_status()
        with open(p, "wb") as f:
            f.write(r.content)
    with open(p, "rb") as f:
        d = f.read()
    return d if binary else d.decode("utf-8", "replace")


def overpass(query, cache_name):
    os.makedirs(CACHE, exist_ok=True)
    p = os.path.join(CACHE, cache_name)
    if os.path.exists(p):
        with open(p, encoding="utf-8") as f:
            return json.load(f)
    for url in OVERPASS:
        for attempt in range(2):
            try:
                print("  Overpass query:", url)
                r = requests.post(url, data={"data": query}, headers={"User-Agent": UA}, timeout=400)
                if r.status_code == 200 and r.text.lstrip().startswith("{"):
                    with open(p, "w", encoding="utf-8") as f:
                        f.write(r.text)
                    return r.json()
                print("  Overpass failed:", r.status_code, "trying next")
            except requests.RequestException as e:
                print("  Overpass error:", str(e)[:80])
            time.sleep(10)
    raise RuntimeError("All Overpass servers failed. Try again later.")


def ascii_lower(s):
    s = s.lower()
    rep = {"é": "e", "è": "e", "ê": "e", "ë": "e", "á": "a", "à": "a", "â": "a", "ä": "a", "ã": "a",
           "í": "i", "ì": "i", "î": "i", "ï": "i", "ó": "o", "ò": "o", "ô": "o", "ö": "o", "õ": "o",
           "ú": "u", "ù": "u", "û": "u", "ü": "u", "ç": "c", "ñ": "n", "'": "", "’": "", "&": " and "}
    for a, b in rep.items():
        s = s.replace(a, b)
    return re.sub(r"[^a-z0-9 ]+", " ", s).strip()


def words(s):
    return [w for w in ascii_lower(s).split() if w]


def ascii_fold(s):
    """Fold accents and symbols to plain ASCII for the device font."""
    for a, b in (("\u2019", "'"), ("\u2018", "'"), ("\u201c", '"'), ("\u201d", '"'),
                 ("\u2013", "-"), ("\u2014", "-"), ("\u00b7", "-")):
        s = s.replace(a, b)
    s = unicodedata.normalize("NFKD", s).encode("ascii", "ignore").decode("ascii")
    return " ".join(s.split())


def trunc_utf8(s, n):
    b = s.encode("utf-8")
    if len(b) <= n:
        return b
    b = b[:n]
    while b and (b[-1] & 0xC0) == 0x80:
        b = b[:-1]
    if b and b[-1] >= 0xC0:
        b = b[:-1]
    return b


class Place:
    __slots__ = ("lat", "lon", "rank", "zoom", "en", "zh", "det", "keys", "search")

    def __init__(self, lat, lon, rank, zoom, en, det, extra_keys=()):
        self.lat, self.lon = lat, lon
        self.rank, self.zoom = int(max(0, min(65535, rank))), zoom
        self.en, self.zh, self.det = ascii_fold(en or ""), "", ascii_fold(det or "")
        keys = set()
        search = []
        if self.en:
            ws = words(self.en)
            keys.update(ws)
            if len(ws) > 1:
                keys.add("".join(ws))
            search += ws + ["".join(ws)]
        for k in extra_keys:
            k = ascii_lower(k).replace(" ", "")
            if k:
                keys.add(k)
                search.append(k)
        self.keys = {k[:KEY_LEN] for k in keys if k}
        self.search = " ".join(dict.fromkeys(search))


def load_cities(min_pop=0):
    print("[cities] GeoNames cities5000")
    admin = {}
    for line in get(GEONAMES_ADMIN1, "admin1.txt").splitlines():
        a = line.split("\t")
        if len(a) >= 2:
            admin[a[0]] = a[1]
    z = zipfile.ZipFile(io.BytesIO(get(GEONAMES_CITIES, "cities5000.zip", binary=True)))
    out = []
    with z.open("cities5000.txt") as f:
        for line in io.TextIOWrapper(f, encoding="utf-8"):
            a = line.rstrip("\n").split("\t")
            if len(a) < 15:
                continue
            name, asci = a[1], a[2]
            lat, lon, fcode, cc, adm1 = float(a[4]), float(a[5]), a[7], a[8], a[10]
            pop = int(a[14] or 0)
            if pop < min_pop:
                continue
            rank = 300 + 60 * math.log10(pop + 10)
            if fcode == "PPLC":
                rank += 120
            elif fcode == "PPLA":
                rank += 50
            zoom = 10 if pop >= 1_000_000 else (12 if pop >= 100_000 else 13)
            region = admin.get(f"{cc}.{adm1}", "")
            reg = f" {region}" if region else ""
            det = f"City · {cc}{reg}"
            out.append(Place(lat, lon, rank, zoom, asci or name, det))
    print(f"  {len(out)} cities")
    return out


def load_airports():
    print("[airports] OurAirports")
    out = []
    rd = csv.DictReader(io.StringIO(get(AIRPORTS, "airports.csv")))
    for r in rd:
        t = r["type"]
        if t not in ("large_airport", "medium_airport"):
            continue
        iata, icao = r.get("iata_code", ""), r.get("gps_code", "") or r.get("ident", "")
        try:
            lat, lon = float(r["latitude_deg"]), float(r["longitude_deg"])
        except ValueError:
            continue
        rank = 820 if t == "large_airport" else 560
        code = " ".join(c for c in (iata, icao) if c)
        muni = r.get("municipality", "")
        det = f"Airport {code} · {r['iso_country']} {muni}".strip()
        out.append(Place(lat, lon, rank, 13, r["name"], det,
                         extra_keys=[iata, icao, r.get("municipality", "")]))
    print(f"  {len(out)} airports")
    return out


TYPE_RULES = [  # (tag, value or None, English label, rank, zoom)
    ("aeroway", "aerodrome", "Airport", 700, 14), ("aeroway", "terminal", "Terminal", 600, 17),
    ("railway", "station", "Railway station", 650, 16), ("public_transport", "station", "Station", 550, 16),
    ("amenity", "university", "University", 650, 15), ("amenity", "college", "College", 560, 16),
    ("amenity", "hospital", "Hospital", 560, 16), ("amenity", "library", "Library", 520, 17),
    ("amenity", "school", "School", 420, 17), ("amenity", "kindergarten", "Kindergarten", 300, 17),
    ("amenity", "restaurant", "Restaurant", 330, 17), ("amenity", "fast_food", "Fast food", 320, 17),
    ("amenity", "cafe", "Cafe", 320, 17), ("amenity", "bank", "Bank", 330, 17),
    ("amenity", "fuel", "Gas station", 330, 17), ("amenity", "pharmacy", "Pharmacy", 330, 17),
    ("amenity", "place_of_worship", "Place of worship", 330, 17), ("amenity", "police", "Police", 380, 17),
    ("amenity", "post_office", "Post office", 360, 17), ("amenity", "cinema", "Cinema", 400, 17),
    ("amenity", "theatre", "Theatre", 420, 17), ("amenity", "bus_station", "Bus station", 480, 17),
    ("amenity", "parking", "Parking", 250, 17), ("amenity", None, "Amenity", 280, 17),
    ("shop", "mall", "Mall", 560, 16), ("shop", "supermarket", "Supermarket", 450, 17),
    ("shop", "department_store", "Department store", 480, 17), ("shop", None, "Shop", 300, 17),
    ("tourism", "museum", "Museum", 600, 16), ("tourism", "hotel", "Hotel", 470, 17),
    ("tourism", "attraction", "Attraction", 540, 16), ("tourism", "zoo", "Zoo", 600, 15),
    ("tourism", None, "Tourism", 380, 17),
    ("leisure", "park", "Park", 500, 16), ("leisure", "stadium", "Stadium", 600, 16),
    ("leisure", "sports_centre", "Sports centre", 420, 17), ("leisure", None, "Leisure", 330, 17),
    ("office", None, "Office", 300, 17),
    ("place", "suburb", "District", 520, 14), ("place", "neighbourhood", "Neighbourhood", 460, 15),
    ("place", None, "Place", 450, 14),
    ("building", None, "Building", 360, 17),
    ("highway", None, "Road", 260, 16),
]


def classify(tags):
    for k, v, label, rank, zoom in TYPE_RULES:
        if k in tags and (v is None or tags[k] == v):
            return label, rank, zoom
    return None


def osm_query(box):
    s, n, w, e = box
    b = f"({s},{w},{n},{e})"
    sel = "".join(f'nwr["name"]["{k}"]{b};' for k in
                  ("amenity", "shop", "tourism", "leisure", "office", "place", "aeroway", "railway", "public_transport"))
    sel += f'nwr["name"]["building"]["building"!~"^(house|residential|garage|garages|shed|detached|apartments)$"]{b};'
    sel += f'way["name"]["highway"~"^(motorway|trunk|primary|secondary|tertiary|residential|unclassified|living_street|pedestrian)$"]{b};'
    return f"[out:json][timeout:300];({sel});out center tags;"


def load_osm():
    out = []
    for rname, box in REGIONS:
        print(f"[places] OSM {rname}")
        data = overpass(osm_query(box), f"osm_{rname}.json")
        streets = {}
        seen = []
        n0 = len(out)
        for el in data.get("elements", []):
            tags = el.get("tags", {})
            c = el if "lat" in el else el.get("center")
            if not c:
                continue
            lat, lon = c["lat"], c["lon"]
            name = tags.get("name", "")
            cls = classify(tags)
            if not name or not cls:
                continue
            label, rank, zoom = cls
            en = tags.get("name:en", "") or name
            if label == "Road":
                st = streets.setdefault(name, [0.0, 0.0, 0, en])
                st[0] += lat
                st[1] += lon
                st[2] += 1
                continue
            dup = False
            for (ol, on, onm) in seen[-400:]:
                if onm == name and abs(ol - lat) < 0.0014 and abs(on - lon) < 0.0018:
                    dup = True
                    break
            if dup:
                continue
            seen.append((lat, lon, name))
            out.append(Place(lat, lon, rank, zoom, en, f"{label} · {rname}"))
        for name, (sl, sn, cnt, en) in streets.items():
            out.append(Place(sl / cnt, sn / cnt, 260, 16, en, f"Road · {rname}"))
        print(f"  {len(out) - n0} places ({len(streets)} roads)")
    return out


def write(places, root):
    os.makedirs(root, exist_ok=True)
    dat = bytearray(b"PLC1" + struct.pack("<I", len(places)))
    idx = []
    for p in places:
        off = len(dat)
        en = trunc_utf8(p.en, 60)
        zh = b""
        det = trunc_utf8(p.det, 120)
        sr = trunc_utf8(p.search, 160)
        dat += struct.pack("<ffHBBBBB", p.lat, p.lon, p.rank, p.zoom, len(en), len(zh), len(det), len(sr))
        dat += en + zh + det + sr
        for k in p.keys:
            kb = k.encode("ascii", "ignore")[:KEY_LEN]
            idx.append((kb, -p.rank, off, p.lat, p.lon, p.rank))
    idx.sort()
    ib = bytearray(b"PIX1" + struct.pack("<I", len(idx)))
    for kb, _, off, lat, lon, rank in idx:
        ib += kb.ljust(KEY_LEN, b"\0") + struct.pack("<IHff", off, rank, lat, lon)
    with open(os.path.join(root, "places.dat"), "wb") as f:
        f.write(dat)
    with open(os.path.join(root, "places.idx"), "wb") as f:
        f.write(ib)
    print(f"\nDone: {len(places)} places, {len(idx)} index entries")
    print(f"  places.dat {len(dat) / 1e6:.1f} MB, places.idx {len(ib) / 1e6:.1f} MB")


def main():
    ap = argparse.ArgumentParser(description="O-NAV offline place database builder")
    ap.add_argument("--out", default="map")
    ap.add_argument("--no-osm", action="store_true", help="skip OSM detailed places")
    ap.add_argument("--min-pop", type=int, default=0, help="only cities above this population (default 5000+)")
    a = ap.parse_args()
    places = load_cities(a.min_pop) + load_airports()
    if not a.no_osm:
        places += load_osm()
    write(places, a.out)
    print(f"Copy {a.out}/places.dat and places.idx to /map/ on the SD card.")


if __name__ == "__main__":
    main()
