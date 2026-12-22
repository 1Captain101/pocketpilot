#!/usr/bin/env python3
# Convert an RD02 road file to RD03 with a grid index (fast SD reads on device).
# Usage: index_roads.py in_rd02.bin [out_rd03.bin]
import struct, sys

def convert(inp, outp, grid_n=64):
    d = open(inp, 'rb').read()
    assert d[:4] == b'RD02', 'not an RD02 file'
    n, e = struct.unpack('<II', d[4:12])
    nodes = []
    p = 12
    for i in range(n):
        lat, lon, off, cnt, mask = struct.unpack('<ffIHH', d[p:p + 16]); p += 16
        nodes.append((lat, lon, off, cnt, mask))
    ebase = 12 + n * 16
    edges = []
    for i in range(e):
        to, dist, flags = struct.unpack('<IHH', d[ebase + i * 8:ebase + i * 8 + 8])
        edges.append((to, dist, flags))
    eps = 1e-6
    min_lat = min(x[0] for x in nodes) - eps
    max_lat = max(x[0] for x in nodes) + eps
    min_lon = min(x[1] for x in nodes) - eps
    max_lon = max(x[1] for x in nodes) + eps
    la_span = max_lat - min_lat
    lo_span = max_lon - min_lon
    cells = grid_n * grid_n
    buckets = [[] for _ in range(cells)]
    for i, x in enumerate(nodes):
        gx = int((x[1] - min_lon) / lo_span * grid_n)
        gy = int((x[0] - min_lat) / la_span * grid_n)
        gx = 0 if gx < 0 else (grid_n - 1 if gx >= grid_n else gx)
        gy = 0 if gy < 0 else (grid_n - 1 if gy >= grid_n else gy)
        buckets[gy * grid_n + gx].append(i)
    order = []
    cell_start = [0]
    for b in buckets:
        order.extend(b)
        cell_start.append(len(order))
    new_idx = [0] * n
    for ni, oi in enumerate(order):
        new_idx[oi] = ni
    node_records = []
    edge_records = []
    for oi in order:
        lat, lon, off, cnt, mask = nodes[oi]
        new_off = len(edge_records)
        for k in range(cnt):
            to, dist, flags = edges[off + k]
            edge_records.append((new_idx[to], dist, flags))
        node_records.append((lat, lon, new_off, cnt, mask))
    with open(outp, 'wb') as f:
        f.write(b'RD03')
        f.write(struct.pack('<II', n, e))
        f.write(struct.pack('<HHffff', grid_n, 0, min_lat, max_lat, min_lon, max_lon))
        for v in cell_start:
            f.write(struct.pack('<I', v))
        for lat, lon, off, cnt, mask in node_records:
            f.write(struct.pack('<ffIHH', lat, lon, off, cnt, mask))
        for to, dist, flags in edge_records:
            f.write(struct.pack('<IHH', to, dist, flags))
    print(f'Wrote {outp}: {n} nodes, {e} edges, {grid_n}x{grid_n} grid')

if __name__ == '__main__':
    convert(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else sys.argv[1])
