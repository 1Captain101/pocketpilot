#!/usr/bin/env python3
"""Build src/atlas_data.h for the O-NAVIGATION 2D vector atlas.

Inputs (Natural Earth public domain, 1:50m):
  ne_50m_coastline.geojson
  ne_50m_admin_0_countries.geojson
  ne_50m_lakes.geojson
  ne_110m_populated_places_simple.geojson

The GeoJSON files are downloaded to tools/cache/ne/ when missing.
Coordinates are stored as degrees * 100 in int16_t values.
Segment format: 0x7FFE,minLat,maxLat,minLon,maxLon, lat,lon,..., 0x7FFF.
Two 0x7FFF markers end an array.
"""
import json
import math
import os
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CACHE = os.path.join(ROOT, "tools", "cache", "ne")
OUT = os.path.join(ROOT, "src", "atlas_data.h")
BASE = "https://raw.githubusercontent.com/nvkelso/natural-earth-vector/master/geojson/"
FILES = {
    "coast": "ne_50m_coastline.geojson",
    "borders": "ne_50m_admin_0_boundary_lines_land.geojson",
    "lakes": "ne_50m_lakes.geojson",
    "land": "ne_50m_land.geojson",
    "cities": "ne_110m_populated_places_simple.geojson",
}
TOL = {"coast": 0.08, "borders": 0.09, "lakes": 0.08, "land": 0.08}  # degrees


def load(name):
    path = os.path.join(CACHE, FILES[name])
    if not os.path.exists(path):
        os.makedirs(CACHE, exist_ok=True)
        print("Downloading", FILES[name])
        urllib.request.urlretrieve(BASE + FILES[name], path)
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def geom_lines(g):
    t = g["type"]
    c = g["coordinates"]
    if t == "LineString":
        return [c]
    if t == "MultiLineString":
        return c
    if t == "Polygon":
        return c
    if t == "MultiPolygon":
        return [ring for poly in c for ring in poly]
    return []


def dp(pts, tol):
    if len(pts) <= 2:
        return pts
    keep = [False] * len(pts)
    keep[0] = keep[-1] = True
    stack = [(0, len(pts) - 1)]
    while stack:
        a, b = stack.pop()
        if b - a <= 1:
            continue
        ax, ay = pts[a]
        bx, by = pts[b]
        dx, dy = bx - ax, by - ay
        den = dx * dx + dy * dy
        dmax, idx = 0.0, a
        for i in range(a + 1, b):
            px, py = pts[i]
            if den == 0:
                d = math.hypot(px - ax, py - ay)
            else:
                t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / den))
                d = math.hypot(px - (ax + t * dx), py - (ay + t * dy))
            if d > dmax:
                dmax, idx = d, i
        if dmax > tol:
            keep[idx] = True
            stack.append((a, idx))
            stack.append((idx, b))
    return [p for i, p in enumerate(pts) if keep[i]]


def split_wrap(pts, tol, closed=False):
    parts = []
    cur = [pts[0]]
    for p in pts[1:]:
        if abs(p[0] - cur[-1][0]) > 180.0:
            parts.append(cur)
            cur = [p]
        else:
            cur.append(p)
    parts.append(cur)
    out = []
    for part in parts:
        if len(part) < 2:
            continue
        simp = dp(part, tol)
        if len(simp) < 2:
            continue
        # Simplifying the pole arc can create a long jump across the map.
        for sub in split_wrap(simp, 0.0) if False else [simp]:
            out.append(sub)
    return out


def layer_values(data, tol, filled=False):
    vals = []
    segs = 0
    pts_total = 0
    for ft in data["features"]:
        for ring in geom_lines(ft["geometry"]):
            pts = [(float(p[0]), float(p[1])) for p in ring]
            if len(pts) < 2:
                continue
            has_pole = any(abs(p[1]) > 89.0 for p in pts)
            parts = []
            if has_pole:
                parts = [pts]  # keep the pole arc so Antarctica fills correctly
            else:
                cur = [pts[0]]
                for p in pts[1:]:
                    if abs(p[0] - cur[-1][0]) > 180.0:
                        parts.append(cur)
                        cur = [p]
                    else:
                        cur.append(p)
                parts.append(cur)
            for part in parts:
                if len(part) < 2:
                    continue
                simp = part if has_pole else dp(part, tol)
                if filled:
                    # close each polygon ring
                    if simp[0] != simp[-1]:
                        simp = list(simp) + [simp[0]]
                else:
                    # split again in case simplification made a wrap jump
                    subparts = []
                    cur = [simp[0]]
                    for p in simp[1:]:
                        if abs(p[0] - cur[-1][0]) > 180.0:
                            subparts.append(cur)
                            cur = [p]
                        else:
                            cur.append(p)
                    subparts.append(cur)
                    out = []
                    for sp in subparts:
                        if len(sp) >= 2:
                            out.append(sp)
                    for sp in out:
                        cd = [(max(-90.0, min(90.0, p[1])), max(-180.0, min(180.0, p[0]))) for p in sp]
                        lats = [int(round(p[0] * 100)) for p in cd]
                        lons = [int(round(p[1] * 100)) for p in cd]
                        vals.extend([0x7FFE, min(lats), max(lats), min(lons), max(lons)])
                        for la, lo in zip(lats, lons):
                            vals.extend([la, lo])
                        vals.append(0x7FFF)
                        segs += 1
                        pts_total += len(cd)
                    continue
                if len(simp) < 2:
                    continue
                cd = [(max(-90.0, min(90.0, p[1])), max(-180.0, min(180.0, p[0]))) for p in simp]
                lats = [int(round(p[0] * 100)) for p in cd]
                lons = [int(round(p[1] * 100)) for p in cd]
                vals.extend([0x7FFE, min(lats), max(lats), min(lons), max(lons)])
                for la, lo in zip(lats, lons):
                    vals.extend([la, lo])
                vals.append(0x7FFF)
                segs += 1
                pts_total += len(cd)
    vals.append(0x7FFF)  # final end marker
    return vals, segs, pts_total


def c_array(name, vals):
    out = [f"static const int16_t PROGMEM {name}[] = {{"]
    line = "  "
    for i, v in enumerate(vals):
        tok = f"{v},"
        if len(line) + len(tok) > 100:
            out.append(line)
            line = "  "
        line += tok
    if line.strip():
        out.append(line)
    out.append("};")
    return "\n".join(out)


def main():
    coast = load("coast")
    borders = load("borders")
    lakes = load("lakes")
    land = load("land")
    cities = load("cities")
    parts = []
    stats = []
    for key, cname, filled in (("land", "atlasLand", True), ("coast", "atlasCoast", False), ("borders", "atlasBorders", False), ("lakes", "atlasLakes", True)):
        src = {"coast": coast, "borders": borders, "lakes": lakes, "land": land}[key]
        vals, segs, pts = layer_values({"features": src["features"]}, TOL[key], filled=filled)
        parts.append(c_array(cname, vals))
        stats.append(f"{cname}: {len(vals)} values ({len(vals)*2} bytes), {segs} segments, {pts} points")

    city_rows = []
    for ft in cities["features"]:
        p = ft["properties"]
        lat = round(float(ft["geometry"]["coordinates"][1]) * 100)
        lon = round(float(ft["geometry"]["coordinates"][0]) * 100)
        name = str(p.get("nameascii") or p.get("name") or "").encode("ascii", "ignore").decode("ascii")
        name = name.replace("\\", "").replace('"', "")[:17]
        if not name:
            continue
        rank = int(p.get("scalerank", 9))
        rank = max(0, min(9, rank))
        city_rows.append((lat, lon, rank, name))
    city_rows.sort(key=lambda x: (x[2], x[3]))
    city_lines = ["struct AtlasCity { int16_t lat, lon; uint8_t rank; char name[18]; };",
                  "static const AtlasCity PROGMEM atlasCities[] = {"]
    for lat, lon, rank, name in city_rows:
        city_lines.append(f'  {{{lat}, {lon}, {rank}, "{name}"}},')
    city_lines.append("};")
    city_lines.append(f"static const int ATLAS_CITY_COUNT = {len(city_rows)};")

    header = []
    header.append("// Auto-generated by tools/build_atlas.py. Do not edit by hand.")
    header.append("// Natural Earth public domain data: 1:50m coast/borders/lakes, 1:110m cities.")
    header.append("// Coordinates: degrees * 100 stored in int16_t.")
    header.append("// Segment: 0x7FFE,minLat,maxLat,minLon,maxLon, lat,lon,..., 0x7FFF. Ends with 0x7FFF.")
    header.append("#pragma once")
    header.append("#include <stdint.h>")
    header.append("")
    header.extend(parts)
    header.append("")
    header.extend(city_lines)
    header.append("")
    with open(OUT, "w", encoding="utf-8") as f:
        f.write("\n".join(header))
    print("Wrote", OUT)
    for s in stats:
        print(" ", s)
    print(f"  atlasCities: {len(city_rows)} entries")


if __name__ == "__main__":
    main()
