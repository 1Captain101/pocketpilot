#!/usr/bin/env python3
"""Build a country/region road pack from an OpenStreetMap .osm.pbf file.

Makes a pack folder /map/packs/<id>/ with:
  <id>_hi.bin   all roads and footpaths (Walk, Cycle, Drive)
  <id>_lo.bin   main roads only (motorway..tertiary)
  <id>_xl.bin   coarse long-distance tier (motorway/trunk/primary only)
  index.txt     bounding boxes for the firmware
  pack.txt      name and contents

Data source (free, ODbL): Geofabrik country extracts, e.g.
  https://download.geofabrik.de/europe/united-kingdom-latest.osm.pbf

Needs pyosmium and numpy in the tools venv:
  tools/venv/bin/pip install osmium numpy

Example (UK):
  tools/venv/bin/python tools/build_pack_uk.py \
      --pbf /home/obot101ai/O-NAV/osm/uk.osm.pbf \
      --id uk --name "United Kingdom" \
      --out /home/obot101ai/O-NAV/packs/uk \
      --work /home/obot101ai/O-NAV/osm/work

The build is made for big files and small RAM (UK: 5.1M roads, 249M points,
52M edges, 24M graph nodes):
  1. ways pass: save selected highway ways to ways.bin
  2. sorted unique list of node ids used by those ways (refids.bin)
  3. nodes pass: save coordinates only for those ids (ids/lats/lons.bin)
  4. per tier, in batches: node reference count, then geometry, simplify
     and write directed edges to temp files
  5. per tier: assemble RD03 with chunked numpy work and disk-backed arrays
     (memmap), so the process does not run out of RAM
  The RD03 format, road classes, speeds and node masks match
  tools/build_roads.py. Link roads get the class of the parent road.
--reuse skips work that already has files in --work; --reuse-edges also
reuses finished edge temp files and only assembles the RD03 file.
"""
import argparse
import gc
import heapq
import math
import os
import struct
import sys
import time
from array import array

import numpy as np

try:
    import osmium
except ImportError:
    sys.exit("Missing pyosmium. Run: tools/venv/bin/pip install osmium numpy")


# Same road classes as tools/build_roads.py, plus link roads.
HW_CLASS = {
    "motorway": 1, "motorway_link": 1,
    "trunk": 2, "trunk_link": 2,
    "primary": 2, "primary_link": 2,
    "secondary": 2, "secondary_link": 2,
    "tertiary": 2, "tertiary_link": 2,
    "unclassified": 3, "residential": 3, "living_street": 3,
    "pedestrian": 4,
    "footway": 5, "path": 5, "steps": 5, "cycleway": 5, "bridleway": 5,
}
# Highways kept in the coarse long-distance tier (ways_xl.bin).
MAJOR_HW = {"motorway", "motorway_link", "trunk", "trunk_link", "primary", "primary_link"}
# Mode bits for RoadNode.pad: bit0 car, bit1 bike, bit2 walk
CLASS_ALLOW = {1: 1, 2: 7, 3: 7, 4: 6, 5: 6}
ALLOW_LUT = np.array([0, 1, 7, 7, 6, 6, 0, 0], dtype=np.uint8)
ONEWAY_BIT = 0x100
NO_CAR_BIT = 0x200
# Access values that close a road or barrier to cars.
CLOSED_VALUES = ("no", "private")
OPEN_VALUES = ("yes", "permissive", "designated", "destination", "customers", "delivery")
# Bit in ways.bin cls byte: the whole way is closed to cars.
WAY_NO_CAR = 0x80


def car_access_value(tags):
    for k in ("motorcar", "motor_vehicle", "vehicle", "access"):
        v = (tags.get(k) or "").strip().lower()
        if v:
            return v
    return ""


def way_blocks_car(tags):
    return car_access_value(tags) in CLOSED_VALUES


def barrier_blocks_car(tags):
    b = (tags.get("barrier") or "").strip().lower()
    if not b:
        return False
    v = car_access_value(tags)
    if v in CLOSED_VALUES:
        return True
    if (tags.get("locked") or "").strip().lower() in ("yes", "true", "1"):
        return True
    if v in OPEN_VALUES:
        return False
    return b in ("bollard", "cycle_barrier", "block", "planter", "chain",
                 "kissing_gate", "turnstile", "wall")


# Maximum road class per tier (lo = motorway..tertiary, xl = motorway..primary)
TIER_MAXCLS = {"hi": 5, "lo": 2, "xl": 2}
# Coarse tier uses fewer bends and longer steps so 3000 nodes cover a long leg.
TIER_GEOM = {"xl": (300.0, 25.0, 20.0)}   # step m, bend deg, min_step m
R = math.pi / 180.0


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def oneway_dir(tags):
    ow = (tags.get("oneway") or "").strip().lower()
    if ow in ("yes", "true", "1"):
        return 1
    if ow in ("-1", "reverse"):
        return -1
    if (tags.get("junction") or "").lower() in ("roundabout", "circular"):
        return 1
    return 0


# ---------------------------------------------------------------------------
# Pass 1: ways -> ways.bin
# record: <bbI  cls, oneway(-1/0/1), node count, then node count * int64 ids
# ---------------------------------------------------------------------------
def scan_ways(pbf, ways_path, xl_path=None, skip_main=False, skip_xl=False):
    out = None if skip_main else open(ways_path, "wb")
    out_xl = None if (xl_path is None or skip_xl) else open(xl_path, "wb")
    buf = bytearray()
    buf_xl = bytearray()
    state = [0, 0]

    class H(osmium.SimpleHandler):
        def way(self, w):
            tags = w.tags
            hw = tags.get("highway")
            cls = HW_CLASS.get(hw) if hw else None
            if cls is None:
                return
            nodes = w.nodes
            n = len(nodes)
            if n < 2:
                return
            cls_byte = (cls & 7) | (WAY_NO_CAR if way_blocks_car(tags) else 0)
            rec = struct.pack("<bbI", cls_byte, oneway_dir(tags), n)
            rec += np.fromiter((nd.ref for nd in nodes), dtype="<i8", count=n).tobytes()
            if out is not None:
                buf.extend(rec)
                state[0] += 1
                if len(buf) >= 4_000_000:
                    out.write(buf)
                    buf.clear()
                    if state[0] % 500000 < 50:
                        log(f"  ways: {state[0]}")
            if out_xl is not None and hw in MAJOR_HW:
                buf_xl.extend(rec)
                state[1] += 1
                if len(buf_xl) >= 4_000_000:
                    out_xl.write(buf_xl)
                    buf_xl.clear()
                    if state[1] % 50000 < 50:
                        log(f"  xl ways: {state[1]}")

    h = H()
    h.apply_file(pbf)
    if out is not None:
        out.write(buf)
        out.close()
        log(f"  ways selected: {state[0]}")
    if out_xl is not None:
        out_xl.write(buf_xl)
        out_xl.close()
        log(f"  xl ways selected: {state[1]}")
    return state[0], state[1]


def iter_ways(ways_path):
    """Yield (cls, oneway, node_ids int64 array) from ways.bin."""
    with open(ways_path, "rb") as f:
        r = f.read
        while True:
            head = r(6)
            if len(head) < 6:
                return
            cls, ow, n = struct.unpack("<bbI", head)
            raw = r(8 * n)
            if len(raw) < 8 * n:
                return
            yield cls, ow, np.frombuffer(raw, dtype="<i8").copy()


# ---------------------------------------------------------------------------
# Sorted unique node ids used by the selected ways (on disk)
# ---------------------------------------------------------------------------
def iter_file_i8(fn, block=1 << 20):
    with open(fn, "rb") as f:
        while True:
            b = f.read(block * 8)
            if not b:
                return
            yield from np.frombuffer(b, dtype="<i8")


def build_ref_ids(ways_path, refs_path, tmp, chunk_refs=16_000_000):
    chunks = []
    arr = np.empty(chunk_refs, dtype="<i8")
    pos = 0
    total = 0

    def flush():
        nonlocal pos, arr, total
        if pos == 0:
            return
        arr[:pos].sort()
        fn = os.path.join(tmp, f"refs_{len(chunks)}.bin")
        arr[:pos].tofile(fn)
        chunks.append(fn)
        total += pos
        pos = 0

    for cls, ow, nids in iter_ways(ways_path):
        n = len(nids)
        if n > chunk_refs:
            nids.sort()
            fn = os.path.join(tmp, f"refs_{len(chunks)}.bin")
            nids.tofile(fn)
            chunks.append(fn)
            total += n
            continue
        if pos + n > chunk_refs:
            flush()
        arr[pos:pos + n] = nids
        pos += n
    flush()
    log(f"  road node references: {total}")

    out = open(refs_path, "wb")
    obuf = np.empty(2_000_000, dtype="<i8")
    opos = 0
    unique = 0
    last = None
    for v in heapq.merge(*[iter_file_i8(fn) for fn in chunks]):
        iv = int(v)
        if iv != last:
            obuf[opos] = iv
            opos += 1
            unique += 1
            last = iv
            if opos == len(obuf):
                out.write(obuf.tobytes())
                opos = 0
    if opos:
        out.write(obuf[:opos].tobytes())
    out.close()
    for fn in chunks:
        try:
            os.remove(fn)
        except OSError:
            pass
    log(f"  unique road nodes: {unique}")
    return unique


# ---------------------------------------------------------------------------
# Pass 2: node coordinates, only for road node ids (merge with refs list)
# ---------------------------------------------------------------------------
def scan_nodes(pbf, refs_path, ids_path, lats_path, lons_path, block_path=None):
    fi = open(ids_path, "wb")
    fl = open(lats_path, "wb")
    fo = open(lons_path, "wb")
    fb = open(block_path, "wb") if block_path else None
    ids, lats, lons, blocks = [], [], [], []
    state = [0, 0]
    refs = iter_file_i8(refs_path, block=1 << 18)
    cur = [next(refs, None)]

    def flush():
        fi.write(np.asarray(ids, dtype="<i8").tobytes())
        fl.write(np.asarray(lats, dtype="<f4").tobytes())
        fo.write(np.asarray(lons, dtype="<f4").tobytes())
        ids.clear()
        lats.clear()
        lons.clear()
        if fb is not None and blocks:
            fb.write(np.asarray(blocks, dtype="<i8").tobytes())
            blocks.clear()

    class H(osmium.SimpleHandler):
        def node(self, n):
            state[0] += 1
            r = cur[0]
            if r is None:
                return
            nid = n.id
            while r is not None and r < nid:
                r = next(refs, None)
            cur[0] = r
            if r == nid:
                loc = n.location
                ids.append(nid)
                lats.append(loc.lat)
                lons.append(loc.lon)
                if fb is not None and barrier_blocks_car(n.tags):
                    blocks.append(nid)
                state[1] += 1
                if len(ids) >= 1_000_000:
                    flush()
                    log(f"  nodes scanned: {state[0]}, kept: {state[1]}")
            if state[0] % 20_000_000 == 0:
                log(f"  nodes scanned: {state[0]}, kept: {state[1]}")

    h = H()
    h.apply_file(pbf)
    flush()
    fi.close()
    fl.close()
    fo.close()
    if fb is not None:
        fb.close()
    log(f"  nodes scanned: {state[0]}, kept: {state[1]}")


# ---------------------------------------------------------------------------
# Helpers for the tier build
# ---------------------------------------------------------------------------
def iter_batches(ways_path, maxcls, batch_ways=60000, batch_refs=1_000_000):
    """Yield (cls list, oneway list, count list, flat node ids) for a batch."""
    cls_l, ow_l, cnt_l, chunks = [], [], [], []
    nrefs = 0
    for cls, ow, nids in iter_ways(ways_path):
        if (cls & 7) > maxcls:
            continue
        cls_l.append(cls)
        ow_l.append(ow)
        cnt_l.append(len(nids))
        chunks.append(nids)
        nrefs += len(nids)
        if len(cls_l) >= batch_ways or nrefs >= batch_refs:
            yield cls_l, ow_l, cnt_l, np.concatenate(chunks)
            cls_l, ow_l, cnt_l, chunks = [], [], [], []
            nrefs = 0
    if cls_l:
        yield cls_l, ow_l, cnt_l, np.concatenate(chunks)


def lookup_flat(ids, nids):
    """Vector lookup of node ids in the sorted ids table (bool valid too)."""
    n = len(ids)
    pos = np.searchsorted(ids, nids)
    pos_c = np.minimum(pos, n - 1)
    valid = ids[pos_c] == nids
    return pos_c.astype(np.uint32), valid


def hav(la1, lo1, la2, lo2):
    x = (lo2 - lo1) * R * math.cos((la1 + la2) * 0.5 * R)
    y = (la2 - la1) * R
    return math.sqrt(x * x + y * y) * 6371000.0


def bearing(la1, lo1, la2, lo2):
    x = (lo2 - lo1) * math.cos((la1 + la2) * 0.5 * R)
    y = la2 - la1
    if x == 0.0 and y == 0.0:
        return 0.0
    return math.degrees(math.atan2(x, y))


def edge_paths(tag, tmp):
    return (os.path.join(tmp, tag + "_ef.u32"), os.path.join(tmp, tag + "_et.u32"),
            os.path.join(tmp, tag + "_ed.u16"), os.path.join(tmp, tag + "_efl.u16"))


def edges_complete(paths):
    """Return edge count if the four edge temp files look complete, else 0."""
    try:
        sizes = [os.path.getsize(p) for p in paths]
    except OSError:
        return 0
    if sizes[0] == 0 or sizes[0] % 4:
        return 0
    E = sizes[0] // 4
    if sizes[1] == E * 4 and sizes[2] == E * 2 and sizes[3] == E * 2:
        return E
    return 0


# ---------------------------------------------------------------------------
# Tier pass 1+2: node reference counts, geometry, edge temp files
# ---------------------------------------------------------------------------
def run_tier_edges(tier, tag, ways_path, ids, lats, lons, tmp, step, bend_deg, min_step, blocked=None):
    maxcls = TIER_MAXCLS[tier]
    n_nodes = len(ids)
    cnt = np.zeros(n_nodes, dtype=np.uint8)

    # pass 1: reference count per node (0, 1 or 2 = junction)
    nways = 0
    for cls_l, ow_l, cnt_l, nids in iter_batches(ways_path, maxcls):
        idx, valid = lookup_flat(ids, nids)
        if not valid.all():
            idx = idx[valid]
        np.add.at(cnt, idx, 1)
        cnt[idx] = np.minimum(cnt[idx], 2)
        nways += len(cls_l)
        log(f"  [{tier}] count pass: {nways} ways")
    log(f"  [{tier}] counted {nways} ways")

    # pass 2: geometry, simplify, write directed edges
    fout = [open(p, "wb") for p in edge_paths(tag, tmp)]
    edge_total = 0
    nways = 0
    for cls_l, ow_l, cnt_l, nids in iter_batches(ways_path, maxcls):
        pos_flat, valid_flat = lookup_flat(ids, nids)
        of = array("I")
        ot = array("I")
        od = array("H")
        ofl = array("H")
        off = 0
        for j in range(len(cls_l)):
            n0 = cnt_l[j]
            sl = slice(off, off + n0)
            off += n0
            idx = pos_flat[sl]
            ok = valid_flat[sl]
            if not ok.all():
                idx = idx[ok]
            n = len(idx)
            if n < 2:
                continue
            cl = cls_l[j]
            ow = ow_l[j]
            way_blocked = bool(cl & WAY_NO_CAR)
            fwd = cl & 7
            rev = cl & 7
            if ow == 1:
                rev |= ONEWAY_BIT
            elif ow == -1:
                fwd |= ONEWAY_BIT
            idx_l = idx.tolist()
            lat_l = lats[idx].tolist()
            lon_l = lons[idx].tolist()
            junc = (cnt[idx] > 1).tolist()
            prev_i = idx_l[0]
            acc = 0.0
            for i in range(1, n):
                la = lat_l[i]
                lo = lon_l[i]
                p_la = lat_l[i - 1]
                p_lo = lon_l[i - 1]
                acc += hav(p_la, p_lo, la, lo)
                if i == n - 1:
                    keep = True
                elif junc[i] or acc >= step or (blocked is not None and blocked[idx_l[i]]):
                    keep = True
                elif acc >= min_step and i < n - 1:
                    b1 = bearing(p_la, p_lo, la, lo)
                    b2 = bearing(la, lo, lat_l[i + 1], lon_l[i + 1])
                    d = (b2 - b1 + 180.0) % 360.0 - 180.0
                    keep = abs(d) >= bend_deg
                else:
                    keep = False
                if keep:
                    cur_i = idx_l[i]
                    w_m = int(round(acc))
                    if w_m < 1:
                        w_m = 1
                    elif w_m > 65535:
                        w_m = 65535
                    edge_blocked = way_blocked or (blocked is not None and (blocked[cur_i] or blocked[prev_i]))
                    ef = fwd | (NO_CAR_BIT if edge_blocked else 0)
                    er = rev | (NO_CAR_BIT if edge_blocked else 0)
                    of.append(prev_i)
                    ot.append(cur_i)
                    od.append(w_m)
                    ofl.append(ef)
                    of.append(cur_i)
                    ot.append(prev_i)
                    od.append(w_m)
                    ofl.append(er)
                    prev_i = cur_i
                    acc = 0.0
        if len(of):
            np.frombuffer(of, dtype=np.uint32).tofile(fout[0])
            np.frombuffer(ot, dtype=np.uint32).tofile(fout[1])
            np.frombuffer(od, dtype=np.uint16).tofile(fout[2])
            np.frombuffer(ofl, dtype=np.uint16).tofile(fout[3])
            edge_total += len(of)
        nways += len(cls_l)
        log(f"  [{tier}] edge pass: {nways} ways, {edge_total} edges")
    for fp in fout:
        fp.close()
    log(f"  [{tier}] {nways} ways, {edge_total} directed edges")
    del cnt
    gc.collect()
    return edge_total


# ---------------------------------------------------------------------------
# Tier assembly: chunked, low RAM, big arrays on disk via memmap
# ---------------------------------------------------------------------------
def assemble_rd03(tier, tag, ids, lats, lons, tmp, out_path, grid_n, E):
    N = len(ids)
    ef_p, et_p, ed_p, efl_p = edge_paths(tag, tmp)
    CH = 4_000_000
    efm = np.memmap(ef_p, dtype=np.uint32, mode="r")
    etm = np.memmap(et_p, dtype=np.uint32, mode="r")
    edm = np.memmap(ed_p, dtype=np.uint16, mode="r")
    eflm = np.memmap(efl_p, dtype=np.uint16, mode="r")

    # 1. used nodes and mode mask, from the edge list
    used = np.zeros(N, dtype=np.uint8)
    mask = np.zeros(N, dtype=np.uint8)
    for a in range(0, E, CH):
        b = min(E, a + CH)
        f = np.asarray(efm[a:b])
        t = np.asarray(etm[a:b])
        fl = np.asarray(eflm[a:b])
        used[f] = 1
        used[t] = 1
        al = ALLOW_LUT[(fl & 7).astype(np.intp)]
        np.bitwise_or.at(mask, f, al)
        np.bitwise_or.at(mask, t, al)
    log(f"  [{tier}] used/mask done")

    # 2. kept old node indices (ascending, int32)
    parts = []
    for a in range(0, N, CH):
        u = used[a:min(N, a + CH)]
        idx = np.flatnonzero(u)
        if len(idx):
            parts.append(idx.astype(np.int32) + a)
    kept = np.concatenate(parts)
    del parts, used
    K = len(kept)
    log(f"  [{tier}] {K} nodes used")

    # 3. bounding box over kept nodes (chunked)
    min_lat, max_lat, min_lon, max_lon = 1e9, -1e9, 1e9, -1e9
    for a in range(0, K, CH):
        kc = kept[a:min(K, a + CH)]
        la = lats[kc]
        lo = lons[kc]
        if float(la.min()) < min_lat:
            min_lat = float(la.min())
        if float(la.max()) > max_lat:
            max_lat = float(la.max())
        if float(lo.min()) < min_lon:
            min_lon = float(lo.min())
        if float(lo.max()) > max_lon:
            max_lon = float(lo.max())
    eps = 1e-6
    min_lat -= eps
    max_lat += eps
    min_lon -= eps
    max_lon += eps
    la_span = max_lat - min_lat
    lo_span = max_lon - min_lon
    cells = grid_n * grid_n

    # 4. grid cell per kept node (uint16 array in RAM)
    cell = np.empty(K, dtype=np.uint16)
    for a in range(0, K, CH):
        b = min(K, a + CH)
        kc = kept[a:b]
        la = np.asarray(lats[kc], dtype=np.float64)
        lo = np.asarray(lons[kc], dtype=np.float64)
        gx = ((lo - min_lon) / lo_span * grid_n).astype(np.int32)
        gy = ((la - min_lat) / la_span * grid_n).astype(np.int32)
        np.clip(gx, 0, grid_n - 1, out=gx)
        np.clip(gy, 0, grid_n - 1, out=gy)
        cell[a:b] = (gy * grid_n + gx).astype(np.uint16)
        del gx, gy, la, lo
    cell_counts = np.bincount(cell, minlength=cells).astype(np.uint32)
    cell_start = np.empty(cells + 1, dtype=np.uint32)
    cell_start[0] = 0
    np.cumsum(cell_counts, out=cell_start[1:])
    del cell_counts
    log(f"  [{tier}] grid cells done")

    # 5. old node index -> new position (grid order), and back
    o2n_p = os.path.join(tmp, tag + "_o2n.u32")
    n2o_p = os.path.join(tmp, tag + "_n2o.u32")
    old2new = np.memmap(o2n_p, dtype=np.uint32, mode="w+", shape=N)
    new2old = np.memmap(n2o_p, dtype=np.uint32, mode="w+", shape=K)
    cursor = cell_start[:-1].copy()
    for a in range(0, K, CH):
        b = min(K, a + CH)
        cc = cell[a:b]
        L = b - a
        perm = np.argsort(cc, kind="stable").astype(np.int32)
        cs = cc[perm]
        idxs = np.arange(L, dtype=np.int32)
        chg = np.empty(L, dtype=bool)
        chg[0] = True
        chg[1:] = cs[1:] != cs[:-1]
        start_run = np.maximum.accumulate(np.where(chg, idxs, 0))
        rank = (idxs - start_run).astype(np.uint32)
        pos = cursor[cs] + rank
        old_sorted = kept[a:b][perm]
        old2new[old_sorted] = pos
        new2old[pos] = old_sorted
        bc = np.bincount(cs, minlength=cells).astype(np.uint32)
        cursor += bc
        del perm, cs, idxs, chg, start_run, rank, pos, old_sorted, bc
    del cursor, cell, kept
    old2new.flush()
    new2old.flush()
    gc.collect()
    log(f"  [{tier}] node order done")

    # 6. edges per node, offsets (K+1) and edge order
    counts = np.zeros(K, dtype=np.uint32)
    for a in range(0, E, CH):
        b = min(E, a + CH)
        f = old2new[np.asarray(efm[a:b])]
        np.add.at(counts, f, 1)
    off_p = os.path.join(tmp, tag + "_off.u32")
    edgeOff = np.memmap(off_p, dtype=np.uint32, mode="w+", shape=K + 1)
    edgeOff[0] = 0
    run = 0
    for a in range(0, K, CH):
        b = min(K, a + CH)
        cs = np.cumsum(counts[a:b], dtype=np.uint32)
        edgeOff[a + 1:b + 1] = cs + np.uint32(run)
        run += int(cs[-1])
        del cs
    if run != E:
        raise RuntimeError(f"edge count mismatch: {run} != {E}")
    cursor = np.asarray(edgeOff[:K]).copy()
    del counts
    gc.collect()
    log(f"  [{tier}] edge counts done")

    perm_p = os.path.join(tmp, tag + "_perm.u32")
    edge_perm = np.memmap(perm_p, dtype=np.uint32, mode="w+", shape=E)
    for a in range(0, E, CH):
        b = min(E, a + CH)
        f = old2new[np.asarray(efm[a:b])]
        L = b - a
        perm = np.argsort(f, kind="stable").astype(np.int32)
        fs = f[perm]
        idxs = np.arange(L, dtype=np.int32)
        chg = np.empty(L, dtype=bool)
        chg[0] = True
        chg[1:] = fs[1:] != fs[:-1]
        start_run = np.maximum.accumulate(np.where(chg, idxs, 0))
        rank = (idxs - start_run).astype(np.uint32)
        pos = cursor[fs] + rank
        edge_perm[pos] = np.arange(a, b, dtype=np.uint32)[perm]
        uq, cnts = np.unique(fs, return_counts=True)
        cursor[uq] += cnts.astype(np.uint32)
        del f, perm, fs, idxs, chg, start_run, rank, pos, uq, cnts
    del cursor
    edge_perm.flush()
    gc.collect()
    log(f"  [{tier}] edge order done")

    # 7. write RD03 in order: header, cells, nodes, edges
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    chunk = 1_000_000
    with open(out_path, "wb") as fo:
        fo.write(b"RD03")
        fo.write(struct.pack("<II", K, E))
        fo.write(struct.pack("<HHffff", grid_n, 0, min_lat, max_lat, min_lon, max_lon))
        fo.write(cell_start.tobytes())
        for a in range(0, K, chunk):
            b = min(K, a + chunk)
            old = np.asarray(new2old[a:b])
            rec = np.empty(b - a, dtype=[("lat", "<f4"), ("lon", "<f4"), ("off", "<u4"), ("cnt", "<u2"), ("pad", "<u2")])
            rec["lat"] = lats[old]
            rec["lon"] = lons[old]
            rec["off"] = edgeOff[a:b]
            rec["cnt"] = (np.asarray(edgeOff[a + 1:b + 1]) - np.asarray(edgeOff[a:b])).astype(np.uint16)
            rec["pad"] = mask[old]
            fo.write(rec.tobytes())
        for a in range(0, E, chunk):
            b = min(E, a + chunk)
            orig = np.asarray(edge_perm[a:b])
            rec = np.empty(b - a, dtype=[("to", "<u4"), ("dist", "<u2"), ("pad", "<u2")])
            rec["to"] = old2new[np.asarray(etm[orig])]
            rec["dist"] = np.asarray(edm[orig])
            rec["pad"] = np.asarray(eflm[orig])
            fo.write(rec.tobytes())
    log(f"  [{tier}] wrote {out_path}: {K} nodes, {E} edges, {os.path.getsize(out_path)/1048576:.1f} MB")
    del old2new, new2old, edgeOff, edge_perm, mask
    gc.collect()
    return K, E, min_lat, max_lat, min_lon, max_lon


def build_tier(tier, tag, ways_path, ids, lats, lons, tmp, out_path,
               step, bend_deg, min_step, grid_n, reuse_edges, blocked=None):
    if tier in TIER_GEOM:
        gs, gb, gm = TIER_GEOM[tier]
        step, bend_deg, min_step = max(step, gs), max(bend_deg, gb), max(min_step, gm)
    ef_p, et_p, ed_p, efl_p = edge_paths(tag, tmp)
    E = edges_complete((ef_p, et_p, ed_p, efl_p)) if reuse_edges else 0
    if E:
        log(f"  [{tier}] reusing edge files: {E} edges")
    else:
        E = run_tier_edges(tier, tag, ways_path, ids, lats, lons, tmp, step, bend_deg, min_step, blocked)
    return assemble_rd03(tier, tag, ids, lats, lons, tmp, out_path, grid_n, E)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pbf", required=True, help=".osm.pbf file from Geofabrik")
    ap.add_argument("--id", required=True, help="pack id, e.g. uk")
    ap.add_argument("--name", default="", help="display name, e.g. United Kingdom")
    ap.add_argument("--out", required=True, help="pack folder to write")
    ap.add_argument("--work", default=None, help="temp folder (needs a few GB free); default: <out>/work")
    ap.add_argument("--step", type=float, default=35.0, help="node spacing in metres")
    ap.add_argument("--bend", type=float, default=6.0, help="min bend angle in degrees")
    ap.add_argument("--min-step", type=float, default=4.0, help="min distance for a bend point in metres")
    ap.add_argument("--grid", type=int, default=512, help="RD03 grid size")
    ap.add_argument("--tiers", default="hi,lo", help="comma list: hi,lo,xl")
    ap.add_argument("--keep-work", action="store_true")
    ap.add_argument("--reuse", action="store_true", help="reuse ways.bin, refids.bin and node files already in --work")
    ap.add_argument("--reuse-edges", action="store_true", help="also reuse finished tier edge temp files")
    args = ap.parse_args()

    tmp = args.work or os.path.join(args.out, "work")
    os.makedirs(tmp, exist_ok=True)

    ways_p = os.path.join(tmp, "ways.bin")
    xl_p = os.path.join(tmp, "ways_xl.bin")
    refs_p = os.path.join(tmp, "refids.bin")
    ids_p = os.path.join(tmp, "ids.bin")
    lats_p = os.path.join(tmp, "lats.bin")
    lons_p = os.path.join(tmp, "lons.bin")
    block_p = os.path.join(tmp, "blockids.bin")
    tiers = [t.strip() for t in args.tiers.split(",") if t.strip()]

    t0 = time.time()
    have_main = os.path.exists(ways_p) and os.path.getsize(ways_p) > 0
    have_xl = os.path.exists(xl_p) and os.path.getsize(xl_p) > 0
    need_main = any(t != "xl" for t in tiers)
    need_xl = "xl" in tiers
    if args.reuse and (not need_main or have_main) and (not need_xl or have_xl):
        log("Reusing ways files")
    else:
        log(f"Reading ways from {args.pbf}")
        scan_ways(args.pbf, ways_p, xl_p, skip_main=args.reuse and have_main, skip_xl=args.reuse and have_xl)
    if args.reuse and os.path.exists(refs_p) and os.path.getsize(refs_p) > 0:
        log("Reusing refids.bin")
    else:
        log("Collecting road node ids")
        build_ref_ids(ways_p, refs_p, tmp)

    ucount = os.path.getsize(refs_p) // 8
    have_nodes = (args.reuse and os.path.exists(ids_p) and os.path.exists(lats_p) and os.path.exists(lons_p)
                  and os.path.getsize(ids_p) == ucount * 8 and os.path.getsize(lats_p) == ucount * 4
                  and os.path.getsize(lons_p) == ucount * 4)
    if have_nodes:
        log(f"Reusing node coordinates ({ucount} nodes)")
    else:
        log("Reading node coordinates")
        scan_nodes(args.pbf, refs_p, ids_p, lats_p, lons_p, block_p)

    ids = np.memmap(ids_p, dtype="<i8", mode="r")
    lats = np.memmap(lats_p, dtype="<f4", mode="r")
    lons = np.memmap(lons_p, dtype="<f4", mode="r")
    if len(ids) < 2:
        sys.exit("No road nodes in PBF")
    log(f"Road nodes: {len(ids)}, ways file: {os.path.getsize(ways_p)/1048576:.0f} MB")
    blocked = None
    if os.path.exists(block_p) and os.path.getsize(block_p) > 0:
        blk_ids = np.fromfile(block_p, dtype="<i8")
        bpos, bvalid = lookup_flat(ids, blk_ids)
        blocked = np.zeros(len(ids), dtype=bool)
        blocked[bpos[bvalid]] = True
        log(f"Car-closed barrier nodes: {int(bvalid.sum())}")
    else:
        log("No barrier node file (old work folder?): run without --reuse to add it")

    os.makedirs(args.out, exist_ok=True)
    lines = []
    info = []
    for tier in tiers:
        bin_name = f"{args.id}_{tier}.bin"
        out_bin = os.path.join(args.out, bin_name)
        tier_ways = xl_p if tier == "xl" else ways_p
        nk, E, s, north, w, e = build_tier(
            tier, args.id + "_" + tier, tier_ways, ids, lats, lons, tmp,
            out_bin, args.step, args.bend, args.min_step, args.grid, args.reuse_edges, blocked)
        lines.append(f"{s:.6f} {north:.6f} {w:.6f} {e:.6f} {tier} {bin_name}")
        info.append(f"{tier}: {bin_name}, {nk} nodes, {E} edges, bbox {s:.4f},{w:.4f} to {north:.4f},{e:.4f}")

    # Merge with existing index.txt/pack.txt when only some tiers are built.
    idx_p = os.path.join(args.out, "index.txt")
    pk_p = os.path.join(args.out, "pack.txt")
    old_idx = {}
    if os.path.exists(idx_p):
        with open(idx_p) as f:
            for line in f:
                p = line.split()
                if not line.startswith("#") and len(p) >= 6:
                    old_idx[p[4]] = line.strip()
    for line in lines:
        old_idx[line.split()[4]] = line
    order = ["hi", "lo", "xl"] + [t for t in sorted(old_idx) if t not in ("hi", "lo", "xl")]
    with open(idx_p, "w") as f:
        f.write("# south north west east tier filename\n")
        for t in order:
            if t in old_idx:
                f.write(old_idx[t] + "\n")
    old_info = {}
    if os.path.exists(pk_p):
        with open(pk_p) as f:
            for line in f:
                line = line.rstrip("\n")
                if ":" in line and not line.startswith("name="):
                    old_info[line.split(":", 1)[0]] = line
    for line in info:
        old_info[line.split(":", 1)[0]] = line
    with open(pk_p, "w") as f:
        f.write(f"name={args.name or args.id}\n")
        for t in order:
            if t in old_info:
                f.write(old_info[t] + "\n")
    log(f"Wrote pack {args.out} in {(time.time()-t0)/60:.1f} min")
    for line in info:
        log("  " + line)

    del ids, lats, lons
    gc.collect()
    if not args.keep_work:
        keep = set()
        if args.reuse:
            keep = {"ways.bin", "ways_xl.bin", "refids.bin", "ids.bin", "lats.bin", "lons.bin", "blockids.bin"}
            if args.reuse_edges:
                for t in tiers:
                    for p in edge_paths(args.id + "_" + t, tmp):
                        keep.add(os.path.basename(p))
        for name in os.listdir(tmp):
            if name in keep:
                continue
            try:
                os.remove(os.path.join(tmp, name))
            except OSError:
                pass
        if not keep:
            try:
                os.rmdir(tmp)
            except OSError:
                pass


if __name__ == "__main__":
    main()
