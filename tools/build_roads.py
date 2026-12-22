#!/usr/bin/env python3
import argparse, json, math, os, struct, urllib.request, urllib.parse

OVERPASS = [
    "https://overpass-api.de/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://maps.mail.ru/osm/tools/overpass/api/interpreter",
    "https://overpass.kumi.systems/api/interpreter",
    "https://maps.mail.ru/osm/tools/overpass/api/interpreter",
    "https://overpass-api.de/api/interpreter",
]
UA = "O-NAV-Roads/1.0 (offline ESP32 routing)"

def haversine_m(lat1, lon1, lat2, lon2):
    r = math.pi / 180.0
    x = (lon2 - lon1) * r * math.cos((lat1 + lat2) * 0.5 * r)
    y = (lat2 - lat1) * r
    return math.sqrt(x * x + y * y) * 6371000.0

def bearing_deg(lat1, lon1, lat2, lon2):
    r = math.pi / 180.0
    x = (lon2 - lon1) * math.cos((lat1 + lat2) * 0.5 * r)
    y = lat2 - lat1
    if x == 0.0 and y == 0.0:
        return 0.0
    return math.degrees(math.atan2(x, y))

HIGHWAYS = {
    # Detailed tier includes footpaths, steps and cycleways so Walk can use
    # the real shortest walking route, not just streets for cars.
    'hi': 'motorway|trunk|primary|secondary|tertiary|unclassified|residential|living_street|pedestrian|footway|path|steps|cycleway|bridleway',
    'lo': 'motorway|trunk|primary|secondary',
}

# Edge flags stored in RoadEdge.pad:
# bits 0..2 = class, bit 8 (0x100) = no entry in this direction (one-way),
# bit 9 (0x200) = closed to cars (permanent closure, gate, bollard, private)
CLS = {
    'motorway': 1,
    'trunk': 2, 'primary': 2, 'secondary': 2, 'tertiary': 2,
    'unclassified': 3, 'residential': 3, 'living_street': 3,
    'pedestrian': 4,
    'footway': 5, 'path': 5, 'steps': 5, 'cycleway': 5, 'bridleway': 5,
}
ONEWAY_BIT = 0x100
NO_CAR_BIT = 0x200
# Mode bits for RoadNode.pad: bit0 car, bit1 bike, bit2 walk
MODE_CAR, MODE_BIKE, MODE_WALK = 1, 2, 4

# Values that close an access tag to cars.
CLOSED_VALUES = ('no', 'private')
# Open values that override a barrier type.
OPEN_VALUES = ('yes', 'permissive', 'designated', 'destination', 'customers', 'delivery')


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

def class_access(cls):
    if cls == 0: return 7                 # old/unknown: all modes
    if cls == 1: return MODE_CAR         # motorway/trunk: car only
    if cls in (2, 3): return 7            # normal roads: all
    if cls == 4: return MODE_BIKE | MODE_WALK  # pedestrian street
    return MODE_WALK | MODE_BIKE          # path/cycleway (bikes may push)

def road_class(hw):
    return CLS.get(hw or '', 0)

def oneway_dir(tags):
    ow = (tags.get('oneway') or '').strip().lower()
    if ow in ('yes', 'true', '1'): return 1
    if ow in ('-1', 'reverse'): return -1
    if (tags.get('junction') or '').lower() in ('roundabout', 'circular'): return 1
    if ow in ('no', 'false', '0'): return 0
    return 0

def fetch_osm_roads(south, north, west, east, tier='hi'):
    hw = HIGHWAYS[tier]
    query = f'[out:json][timeout:90];(way["highway"~"^({hw})$"]({south},{west},{north},{east}););(._;>;);out body;'
    for url in OVERPASS:
        for _ in range(2):
            try:
                print(f"Downloading OSM road network from {url} ...", flush=True)
                req = urllib.request.Request(url, data=urllib.parse.urlencode({"data": query}).encode(), headers={"User-Agent": UA})
                with urllib.request.urlopen(req, timeout=180) as resp:
                    txt = resp.read().decode("utf-8", "replace")
                if not txt.lstrip().startswith("{"):
                    raise RuntimeError(f"HTTP {resp.status}")
                return json.loads(txt)
            except Exception as e:
                print(f"  Retry ({e})...")
    raise RuntimeError("Failed to download road data from Overpass API.")

def build_graph(osm_data, step=35.0, bend_deg=6.0, min_step=4.0, tier="hi"):
    allowed = set(HIGHWAYS[tier].split('|'))
    raw_nodes, ways, node_car_block = {}, [], set()
    for el in osm_data.get("elements", []):
        if el["type"] == "node":
            raw_nodes[el["id"]] = (el["lat"], el["lon"])
            if barrier_blocks_car(el.get("tags", {})):
                node_car_block.add(el["id"])
        elif el["type"] == "way" and "nodes" in el:
            tags = el.get("tags", {})
            if (tags.get("highway") or '') not in allowed:
                continue
            ways.append((el["nodes"], road_class(tags.get("highway")), oneway_dir(tags), way_blocks_car(tags)))

    ref_count = {}
    for w, _cls, _ow, _cb in ways:
        for idx, nid in enumerate(w):
            if nid in raw_nodes:
                ref_count[nid] = ref_count.get(nid, 0) + (2 if (idx == 0 or idx == len(w) - 1) else 1)

    kept_nodes, node_list, adj = {}, [], []
    node_mask = []
    def get_or_add(nid):
        if nid not in kept_nodes:
            kept_nodes[nid] = len(node_list)
            node_list.append(raw_nodes[nid])
            adj.append([])
            node_mask.append(0)
        return kept_nodes[nid]

    for w, cls, ow, car_blocked in ways:
        pts = [nid for nid in w if nid in raw_nodes]
        if len(pts) < 2:
            continue
        prev_idx = get_or_add(pts[0])
        acc_dist = 0.0
        for i in range(1, len(pts)):
            nid = pts[i]
            lat, lon = raw_nodes[nid]
            acc_dist += haversine_m(raw_nodes[pts[i - 1]][0], raw_nodes[pts[i - 1]][1], lat, lon)
            # Keep junctions, way ends, and every ~step metres. Also keep any
            # geometry point where the road bends, so the line follows curves
            # and corners instead of cutting through buildings.
            bend = 0.0
            if 0 < i < len(pts) - 1:
                a = raw_nodes[pts[i - 1]]
                c = raw_nodes[pts[i + 1]]
                b1 = bearing_deg(a[0], a[1], lat, lon)
                b2 = bearing_deg(lat, lon, c[0], c[1])
                d = (b2 - b1 + 180.0) % 360.0 - 180.0
                bend = abs(d)
            keep = (i == len(pts) - 1) or (ref_count.get(nid, 1) > 1) or (acc_dist >= step) \
                or (nid in node_car_block) \
                or (bend >= bend_deg and acc_dist >= min_step)
            if keep:
                cur_idx = get_or_add(nid)
                if cur_idx != prev_idx:
                    w_m = max(1, min(65535, int(round(acc_dist))))
                    fwd = cls & 7
                    rev = cls & 7
                    if ow == 1: rev |= ONEWAY_BIT
                    elif ow == -1: fwd |= ONEWAY_BIT
                    # A closed way or a barrier node (gate, bollard, ...) on the
                    # way blocks cars on the edge. Walk and cycle still use it.
                    if car_blocked or pts[i - 1] in node_car_block or nid in node_car_block:
                        fwd |= NO_CAR_BIT
                        rev |= NO_CAR_BIT
                    adj[prev_idx].append((cur_idx, w_m, fwd))
                    adj[cur_idx].append((prev_idx, w_m, rev))
                    # Access mask per node: union of modes that can use a road here
                    allow = class_access(cls)
                    node_mask[prev_idx] |= allow
                    node_mask[cur_idx] |= allow
                prev_idx = cur_idx
                acc_dist = 0.0
    return node_list, adj, node_mask

def write_roads_bin(out_path, nodes, adj, node_mask, grid_n=64):
    # RD03: same node/edge records as RD02, but nodes are grouped into a
    # grid and a cell index is stored at the front. The firmware then reads
    # only the cells near the route, not the whole file.
    if os.path.dirname(out_path):
        os.makedirs(os.path.dirname(out_path), exist_ok=True)
    eps = 1e-6
    min_lat = min(n[0] for n in nodes) - eps
    max_lat = max(n[0] for n in nodes) + eps
    min_lon = min(n[1] for n in nodes) - eps
    max_lon = max(n[1] for n in nodes) + eps
    la_span = max_lat - min_lat
    lo_span = max_lon - min_lon
    cells = grid_n * grid_n
    buckets = [[] for _ in range(cells)]
    for i, (lat, lon) in enumerate(nodes):
        gx = int((lon - min_lon) / lo_span * grid_n)
        gy = int((lat - min_lat) / la_span * grid_n)
        gx = 0 if gx < 0 else (grid_n - 1 if gx >= grid_n else gx)
        gy = 0 if gy < 0 else (grid_n - 1 if gy >= grid_n else gy)
        buckets[gy * grid_n + gx].append(i)
    order = []
    cell_start = [0]
    for b in buckets:
        order.extend(b)
        cell_start.append(len(order))
    new_idx = [0] * len(nodes)
    for ni, oi in enumerate(order):
        new_idx[oi] = ni
    node_records = []
    edge_records = []
    for oi in order:
        lat, lon = nodes[oi]
        off = len(edge_records)
        for to_idx, dist_m, flags in adj[oi]:
            edge_records.append((new_idx[to_idx], dist_m, flags))
        node_records.append((lat, lon, off, len(adj[oi]), node_mask[oi]))
    with open(out_path, "wb") as f:
        f.write(b"RD03")
        f.write(struct.pack("<II", len(node_records), len(edge_records)))
        f.write(struct.pack("<HHffff", grid_n, 0, min_lat, max_lat, min_lon, max_lon))
        for v in cell_start:
            f.write(struct.pack("<I", v))
        for lat, lon, off, cnt, mask in node_records:
            f.write(struct.pack("<ffIHH", lat, lon, off, cnt, mask))
        for to_idx, dist_m, flags in edge_records:
            f.write(struct.pack("<IHH", to_idx, dist_m, flags))
    print(f"Saved {out_path}: {len(node_records)} nodes, {len(edge_records)} edges ({os.path.getsize(out_path)/1024:.1f} KB)")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bbox", nargs=4, type=float, required=True)
    ap.add_argument("--out", default=None)
    ap.add_argument("--tier", choices=["hi", "lo"], default="hi")
    ap.add_argument("--step", type=float, default=35.0)
    ap.add_argument("--bend", type=float, default=6.0)
    ap.add_argument("--min-step", type=float, default=4.0)
    ap.add_argument("--from-json", default=None, help="Use a saved Overpass JSON file instead of downloading")
    args = ap.parse_args()
    if not args.out:
        args.out = f"map/roads_{args.tier}.bin"
    if args.from_json:
        with open(args.from_json, "r") as f:
            data = json.load(f)
    else:
        data = fetch_osm_roads(*args.bbox, tier=args.tier)
    nodes, adj, node_mask = build_graph(data, args.step, args.bend, args.min_step, args.tier)
    write_roads_bin(args.out, nodes, adj, node_mask)

if __name__ == "__main__":
    main()
