#!/usr/bin/env python3
"""
prepare_map.py
Converts the road editor's JSON (save or export format) into a simple
flat format that CustomMapLoader can parse without a full JSON parser.

Usage:
  python3 util/prepare_map.py data/roads.json
  python3 util/prepare_map.py data/editor_save.json

Outputs: data/roads_flat.json  (use with: ./traffic-sim custom data/roads_flat.json)
"""

import json, sys, math, os
from pathlib import Path

def ll_to_metres(lat, lng, ref_lat, ref_lng):
    m_lat = 111320.0
    m_lng = 111320.0 * math.cos(ref_lat * math.pi / 180.0)
    return (lng - ref_lng) * m_lng, -(lat - ref_lat) * m_lat

def extract_centerline(pts):
    """From a 4-point polygon, extract 2-point centerline."""
    if len(pts) == 2:
        return pts
    if len(pts) == 4:
        def elen(a, b): return math.hypot(b[0]-a[0], b[1]-a[1])
        e01 = elen(pts[0], pts[1])
        e12 = elen(pts[1], pts[2])
        if e01 < e12:
            A = ((pts[0][0]+pts[3][0])/2, (pts[0][1]+pts[3][1])/2)
            B = ((pts[1][0]+pts[2][0])/2, (pts[1][1]+pts[2][1])/2)
        else:
            A = ((pts[0][0]+pts[1][0])/2, (pts[0][1]+pts[1][1])/2)
            B = ((pts[2][0]+pts[3][0])/2, (pts[2][1]+pts[3][1])/2)
        return [A, B]
    # For longer polygons pair first half midpoints with second half
    mid = len(pts) // 2
    A = ((pts[0][0]+pts[-1][0])/2, (pts[0][1]+pts[-1][1])/2)
    B = ((pts[mid-1][0]+pts[mid][0])/2, (pts[mid-1][1]+pts[mid][1])/2)
    return [A, B]

def main():
    if len(sys.argv) < 2:
        print("Usage: python3 util/prepare_map.py data/roads.json")
        sys.exit(1)

    src = Path(sys.argv[1])
    with open(src) as f:
        data = json.load(f)

    # Get reference point — top-level or inside meta
    ref_lat = data.get('refLat') or data.get('meta', {}).get('refLat')
    ref_lng = data.get('refLng') or data.get('meta', {}).get('refLng')
    if not ref_lat or not ref_lng:
        print("ERROR: No refLat/refLng found"); sys.exit(1)

    print(f"Ref: ({ref_lat:.6f}, {ref_lng:.6f})")

    out_segs = []
    for seg in data.get('segments', []):
        seg_type = seg.get('type', 'highway')
        lanes    = max(1, min(6, seg.get('lanes', 2)))
        meta     = seg.get('meta', {})

        # Get lat/lng pairs from latLngs field
        lls = seg.get('latLngs', [])
        if not lls:
            print(f"  Segment #{seg['id']}: no latLngs, skipping")
            continue

        # Extract centerline
        cl = extract_centerline(lls)
        if len(cl) < 2:
            print(f"  Segment #{seg['id']}: too few points, skipping")
            continue

        # Convert to metres
        pts_m = [ll_to_metres(lat, lng, ref_lat, ref_lng) for lat, lng in cl]

        out_segs.append({
            "id":        seg['id'],
            "type":      seg_type,
            "lanes":     lanes,
            "direction": meta.get('direction', ''),
            "exit":      meta.get('exit', ''),
            "points":    [{"mx": round(mx, 2), "my": round(my, 2)}
                          for mx, my in pts_m],
        })
        print(f"  #{seg['id']} {seg_type} {lanes}L -> {len(pts_m)} centerline pts")

    # Auto-detect connections (within 10m)
    for seg in out_segs:
        ep = seg['points'][-1]
        seg['connects_to'] = []
        for other in out_segs:
            if other['id'] == seg['id']: continue
            sp = other['points'][0]
            if math.hypot(ep['mx']-sp['mx'], ep['my']-sp['my']) < 10:
                seg['connects_to'].append(other['id'])

    out = {
        "meta": {"refLat": ref_lat, "refLng": ref_lng},
        "segments": out_segs,
    }

    dst = src.parent / (src.stem + '_flat.json')
    with open(dst, 'w') as f:
        json.dump(out, f, indent=2)

    print(f"\nWrote {len(out_segs)} segments -> {dst}")
    print(f"Run: ./traffic-sim custom {dst}")

if __name__ == '__main__':
    main()
