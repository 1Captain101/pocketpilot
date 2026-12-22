#!/usr/bin/env python3
"""Add the car-closed flag (0x200) to an RD03 road file.

For an already built RD03 file (for example a country pack), mark edges that
belong to a way closed to cars (access/motor_vehicle/vehicle/motorcar = no or
private) or that cross a barrier node (gate, bollard, planter, ...). The OSM
JSON is only used for the area it covers. New builds should use
build_roads.py or build_pack_uk.py, which set the flag directly.

Usage:
  python3 tools/patch_closures.py --roads packs/uk/uk_hi.bin \
      --osm tools/cache/osm_london_walk.json
"""
import argparse
import json
import math
import os
import struct

NO_CAR_BIT = 0x200
CLOSED_VALUES = ('no', 'private')
OPEN_VALUES = ('yes', 'permissive', 'designated', 'destination', 'customers', 'delivery')
M_PER_DEG = 111320.0


def car_access_value(tags):
    for k in ('motorcar', 'motor_vehicle', 'vehicle', 'access'):
        v = (tags.get(k) or '').strip().lower()
        if v:
            return v
    return ''


def way_blocks_car(tags):
    hw = (tags.get('highway') or '').strip().lower()
    if hw in ('construction', 'proposed', 'raceway', 'bus_guideway', 'busway'):
        return True
    return car_access_value(tags) in CLOSED_VALUES


def barrier_blocks_car(tags):
    b = (tags.get('barrier') or '').strip().lower()
    if not b:
        return False
    v = car_access_value(tags)
    if v in CLOSED_VALUES:
        return True
    if (tags.get('locked') or '').strip().lower() in ('yes', 'true', '1'):
        return True
    if v in OPEN_VALUES:
        return False
    return b in ('bollard', 'cycle_barrier', 'block', 'planter', 'chain',
                 'kissing_gate', 'turnstile', 'wall')


def bearing(la1, lo1, la2, lo2):
    cosl = math.cos((la1 + la2) * 0.5 * math.pi / 180.0)
    x = (lo2 - lo1) * cosl
    y = la2 - la1
    if x == 0.0 and y == 0.0:
        return 0.0
    return math.degrees(math.atan2(x, y))


def angle_diff(a, b):
    """Angle between two undirected lines (0..90 degrees)."""
    d = abs((a - b + 180.0) % 360.0 - 180.0)
    return 180.0 - d if d > 90.0 else d


def pt_seg_m(lat, lon, a, b):
    """Distance in metres from point to segment, and position (0..1)."""
    cosl = math.cos(lat * math.pi / 180.0)
    ax = (a[1] - lon) * cosl * M_PER_DEG
    ay = (a[0] - lat) * M_PER_DEG
    bx = (b[1] - lon) * cosl * M_PER_DEG
    by = (b[0] - lat) * M_PER_DEG
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    t = 0.0 if l2 < 1e-9 else max(0.0, min(1.0, -(ax * dx + ay * dy) / l2))
    px, py = ax + t * dx, ay + t * dy
    return math.hypot(px, py), 1.0 - t


class Grid:
    def __init__(self, cell_deg):
        self.c = cell_deg
        self.d = {}

    def key(self, la, lo):
        return (int(math.floor(la / self.c)), int(math.floor(lo / self.c)))

    def add(self, la, lo, item):
        self.d.setdefault(self.key(la, lo), []).append(item)

    def near(self, la, lo):
        ky, kx = self.key(la, lo)
        out = []
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                out.extend(self.d.get((ky + dy, kx + dx), ()))
        return out


def load_osm(path, bbox):
    s, n, w, e = bbox
    with open(path) as f:
        data = json.load(f)
    nodes, tags = {}, {}
    ways = []
    for el in data.get('elements', []):
        if el['type'] == 'node':
            la, lo = el['lat'], el['lon']
            nodes[el['id']] = (la, lo)
            t = el.get('tags')
            if t:
                tags[el['id']] = t
        elif el['type'] == 'way' and 'nodes' in el:
            ways.append((el['nodes'], el.get('tags', {})))
    seg_grid = Grid(0.0004)
    bar_grid = Grid(0.0004)
    nseg = nbar = 0
    covered = [1e9, -1e9, 1e9, -1e9]
    for wids, t in ways:
        pts = [nodes[i] for i in wids if i in nodes]
        pts = [p for p in pts if s <= p[0] <= n and w <= p[1] <= e]
        if len(pts) < 2:
            continue
        for p in pts:
            covered[0] = min(covered[0], p[0]); covered[1] = max(covered[1], p[0])
            covered[2] = min(covered[2], p[1]); covered[3] = max(covered[3], p[1])
        if way_blocks_car(t):
            for a, b in zip(pts, pts[1:]):
                br = bearing(a[0], a[1], b[0], b[1])
                item = (a[0], a[1], b[0], b[1], br)
                seg_grid.add((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, item)
                nseg += 1
        # Barrier nodes on this way, with the local way direction.
        for i, nid in enumerate(wids):
            if nid not in tags or not barrier_blocks_car(tags[nid]):
                continue
            p = nodes.get(nid)
            if not p or not (s <= p[0] <= n and w <= p[1] <= e):
                continue
            a = nodes.get(wids[i - 1]) if i > 0 else None
            b = nodes.get(wids[i + 1]) if i + 1 < len(wids) else None
            if a and b:
                br = bearing(a[0], a[1], b[0], b[1])
            elif b:
                br = bearing(p[0], p[1], b[0], b[1])
            elif a:
                br = bearing(a[0], a[1], p[0], p[1])
            else:
                continue
            bar_grid.add(p[0], p[1], (p[0], p[1], br))
            nbar += 1
    return seg_grid, bar_grid, nseg, nbar, covered


def edge_blocked(a, b, seg_grid, bar_grid):
    """True if edge a-b is on a car-closed way or crosses a car barrier."""
    la = (a[0] + b[0]) * 0.5
    lo = (a[1] + b[1]) * 0.5
    ebr = bearing(a[0], a[1], b[0], b[1])
    for s in seg_grid.near(la, lo):
        if angle_diff(ebr, s[4]) > 35.0:
            continue
        d, _ = pt_seg_m(la, lo, (s[0], s[1]), (s[2], s[3]))
        if d <= 5.0:
            return True
    for p in bar_grid.near(la, lo):
        # Edge must run along the barrier way and pass over the barrier point.
        if angle_diff(ebr, p[2]) > 35.0:
            continue
        d, t = pt_seg_m(p[0], p[1], a, b)
        if d <= 3.5 and 0.05 <= t <= 0.95:
            return True
    return False


def patch(path, osm, bbox):
    seg_grid, bar_grid, nseg, nbar, covered = load_osm(osm, bbox)
    print(f'OSM closures in bbox: {nseg} closed-way segments, {nbar} barrier nodes')
    if nseg == 0 and nbar == 0:
        print('  nothing to patch')
        return
    s, n, w, e = covered
    with open(path, 'r+b') as f:
        if f.read(4) != b'RD03':
            raise SystemExit(f'{path}: not an RD03 file')
        nn, ne = struct.unpack('<II', f.read(8))
        g, z, minla, maxla, minlo, maxlo = struct.unpack('<HHffff', f.read(20))
        cs = struct.unpack('<%dI' % (g * g + 1), f.read(4 * (g * g + 1)))
        base = f.tell()
        ebase = base + nn * 16
        gx0 = max(0, int((w - minlo) / (maxlo - minlo) * g))
        gx1 = min(g - 1, int((e - minlo) / (maxlo - minlo) * g))
        gy0 = max(0, int((s - minla) / (maxla - minla) * g))
        gy1 = min(g - 1, int((n - minla) / (maxla - minla) * g))
        coords = {}
        for gy in range(gy0, gy1 + 1):
            for gx in range(gx0, gx1 + 1):
                for i in range(cs[gy * g + gx], cs[gy * g + gx + 1]):
                    f.seek(base + i * 16)
                    la, lo, off, cnt, mask = struct.unpack('<ffIHH', f.read(16))
                    if s <= la <= n and w <= lo <= e:
                        coords[i] = (la, lo, off, cnt)
        print(f'  {path}: {len(coords)} nodes in area')
        flagged = 0
        for i, (la, lo, off, cnt) in coords.items():
            f.seek(ebase + off * 8)
            raw = f.read(cnt * 8)
            for k in range(cnt):
                to, dm, fl = struct.unpack_from('<IHH', raw, k * 8)
                if fl & NO_CAR_BIT:
                    continue
                t = coords.get(to)
                if t is None:
                    continue
                if edge_blocked((la, lo), (t[0], t[1]), seg_grid, bar_grid):
                    f.seek(ebase + (off + k) * 8 + 6)
                    f.write(struct.pack('<H', fl | NO_CAR_BIT))
                    flagged += 1
        print(f'  flagged {flagged} directed edges')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--roads', nargs='+', required=True, help='RD03 road file(s) to patch in place')
    ap.add_argument('--osm', required=True, help='OSM JSON with tags (e.g. tools/cache/osm_london_walk.json)')
    ap.add_argument('--bbox', nargs=4, type=float, default=None, help='south north west east (optional)')
    args = ap.parse_args()
    if args.bbox:
        bbox = tuple(args.bbox)
    else:
        bbox = (-90.0, 90.0, -180.0, 180.0)
    for p in args.roads:
        if not os.path.exists(p):
            raise SystemExit(f'{p}: not found')
        patch(p, args.osm, bbox)


if __name__ == '__main__':
    main()
