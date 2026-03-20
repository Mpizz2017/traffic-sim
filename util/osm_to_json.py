#!/usr/bin/env python3
"""
osm_to_json.py
==============
Queries Overpass for a highway and its ramps, classifies everything,
and outputs a clean roads.json compatible with both the editor and
the C++ sim's CustomMapLoader.

Usage:
  python3 util/osm_to_json.py                          # Merritt, default bbox
  python3 util/osm_to_json.py --name "Merritt"         # explicit name filter
  python3 util/osm_to_json.py --bbox "41.0,-73.7,41.25,-72.8"
  python3 util/osm_to_json.py --file data/map.osm      # use local OSM file
  python3 util/osm_to_json.py --output data/roads.json # custom output path
  python3 util/osm_to_json.py --open                   # auto-open in editor after
"""

import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from urllib import request, parse
from urllib.error import URLError

# ── CONFIG ────────────────────────────────────────────────────────────────────
DEFAULT_NAME  = "Merritt"
DEFAULT_BBOX  = "41.0,-73.7,41.25,-72.8"   # minLat,minLon,maxLat,maxLon
OVERPASS_URL  = "https://overpass-api.de/api/interpreter"
LANE_WIDTH_M  = 3.7   # metres per lane (matches C++ Lane::WIDTH)

# ── OVERPASS QUERY ────────────────────────────────────────────────────────────
def build_query(name: str, bbox: str) -> str:
    """3-hop ramp query — grabs main highway + all connected ramp chains."""
    return f"""
[out:xml][timeout:90];
way["highway"="motorway"]["name"~"{name}",i]({bbox}) -> .hw;
node(w.hw) -> .hw_nodes;
way["highway"="motorway_link"](bn.hw_nodes)({bbox}) -> .hop1;
node(w.hop1) -> .hop1_nodes;
way["highway"="motorway_link"](bn.hop1_nodes)({bbox}) -> .hop2;
node(w.hop2) -> .hop2_nodes;
way["highway"="motorway_link"](bn.hop2_nodes)({bbox}) -> .hop3;
( .hw; .hop1; .hop2; .hop3; );
>;
out body;
""".strip()


def fetch_overpass(query: str) -> str:
    print("[Overpass] Querying...", end=" ", flush=True)
    data = parse.urlencode({"data": query}).encode()
    req  = request.Request(OVERPASS_URL, data=data,
                           headers={"User-Agent": "TrafficSimEditor/1.0"})
    try:
        with request.urlopen(req, timeout=120) as resp:
            xml = resp.read().decode("utf-8")
        print(f"OK ({len(xml)//1024} KB)")
        return xml
    except URLError as e:
        print(f"FAILED: {e}")
        sys.exit(1)


# ── OSM PARSING ───────────────────────────────────────────────────────────────
def parse_osm(xml_str: str):
    root = ET.fromstring(xml_str)
    nodes = {}
    for n in root.findall("node"):
        nodes[n.get("id")] = (float(n.get("lat")), float(n.get("lon")))

    ways = []
    for w in root.findall("way"):
        tags     = {t.get("k"): t.get("v") for t in w.findall("tag")}
        highway  = tags.get("highway", "")
        if highway not in ("motorway", "motorway_link"):
            continue
        refs = [nd.get("ref") for nd in w.findall("nd")]
        if len(refs) < 2:
            continue
        latlngs = [nodes[r] for r in refs if r in nodes]
        if len(latlngs) < 2:
            continue
        ways.append({
            "osm_id":  w.get("id"),
            "highway": highway,
            "name":    tags.get("name", ""),
            "lanes":   int(tags.get("lanes", 2 if highway == "motorway" else 1)),
            "oneway":  tags.get("oneway", "no") == "yes",
            "refs":    refs,
            "latlngs": latlngs,
        })

    print(f"[Parse] {len(nodes)} nodes, "
          f"{sum(1 for w in ways if w['highway']=='motorway')} highway ways, "
          f"{sum(1 for w in ways if w['highway']=='motorway_link')} ramp ways")

    # Debug: show unique highway names found
    names = set(w['name'] for w in ways if w['highway']=='motorway' and w['name'])
    if names:
        print(f"[Parse] Highway names found: {names}")
    else:
        print(f"[Parse] WARNING: No named highway ways found — check --name filter")
        # Show all highway names in file to help debug
        all_names = set(w['name'] for w in ways if w['name'])
        if all_names:
            print(f"[Parse] All way names in file: {sorted(all_names)[:10]}")

    return nodes, ways


# ── PROJECTION ────────────────────────────────────────────────────────────────
def make_projection(ref_lat, ref_lng):
    m_per_deg_lat = 111320.0
    m_per_deg_lng = 111320.0 * math.cos(ref_lat * math.pi / 180.0)
    def project(lat, lng):
        return (
             (lng - ref_lng) * m_per_deg_lng,
            -(lat - ref_lat) * m_per_deg_lat,
        )
    def unproject(mx, my):
        return (
            ref_lat - my / m_per_deg_lat,
            ref_lng + mx / m_per_deg_lng,
        )
    return project, unproject


def compute_ref(ways):
    all_lats = [ll[0] for w in ways for ll in w["latlngs"]]
    all_lngs = [ll[1] for w in ways for ll in w["latlngs"]]
    return (min(all_lats)+max(all_lats))/2, (min(all_lngs)+max(all_lngs))/2


# ── CLASSIFICATION ────────────────────────────────────────────────────────────
def classify_ways(ways):
    """
    Returns list of ways with 'type' field:
      highway, onramp, offramp, merge, unknown
    Uses full node-set topology (not just start/end).
    """
    # All nodes that appear in ANY highway way
    hw_node_set = set()
    for w in ways:
        if w["highway"] == "motorway":
            for r in w["refs"]:
                hw_node_set.add(r)

    # Build start/end node lookup for ramps
    ramp_ways = [w for w in ways if w["highway"] == "motorway_link"]

    # Initial classification
    for w in ways:
        if w["highway"] == "motorway":
            w["type"] = "highway"
            continue

        start_on_hw = w["refs"][0]  in hw_node_set
        end_on_hw   = w["refs"][-1] in hw_node_set

        if start_on_hw and end_on_hw:
            w["type"] = "merge"       # connects two highway points = merge zone
        elif start_on_hw:
            w["type"] = "offramp"     # leaves highway
        elif end_on_hw:
            w["type"] = "onramp"      # enters highway
        else:
            w["type"] = "unknown"     # interior — propagate below

    # Build adjacency for propagation
    end_to_ways   = {}   # endNode → [way]
    start_to_ways = {}   # startNode → [way]
    for w in ramp_ways:
        end_to_ways.setdefault(w["refs"][-1], []).append(w)
        start_to_ways.setdefault(w["refs"][0], []).append(w)

    # Propagate: interior segments inherit type from neighbours
    changed = True
    passes  = 0
    while changed and passes < 30:
        changed = False
        passes += 1
        for w in ramp_ways:
            if w["type"] != "unknown":
                continue

            # Forward: what comes after us?
            nexts = start_to_ways.get(w["refs"][-1], [])
            next_types = {n["type"] for n in nexts if n["type"] != "unknown"}
            if len(next_types) == 1:
                w["type"] = next_types.pop()
                changed = True
                continue

            # Backward: what comes before us?
            prevs = end_to_ways.get(w["refs"][0], [])
            prev_types = {p["type"] for p in prevs if p["type"] != "unknown"}
            if len(prev_types) == 1:
                w["type"] = prev_types.pop()
                changed = True

    # Count results
    from collections import Counter
    counts = Counter(w["type"] for w in ways)
    print(f"[Classify] {counts}")
    return ways


# ── AUTO-CONNECT ──────────────────────────────────────────────────────────────
def auto_connect(segments, threshold_m=5.0):
    """
    For each segment, find other segments whose start point is within
    threshold_m metres of this segment's end point and record connection.
    """
    for seg in segments:
        ep = seg["points"][-1]
        seg["connects_to"] = []
        for other in segments:
            if other["id"] == seg["id"]:
                continue
            sp = other["points"][0]
            dx = ep["mx"] - sp["mx"]
            dy = ep["my"] - sp["my"]
            if math.hypot(dx, dy) <= threshold_m:
                seg["connects_to"].append(other["id"])


# ── BUILD OUTPUT ──────────────────────────────────────────────────────────────
def build_json(ways, ref_lat, ref_lng):
    project, _ = make_projection(ref_lat, ref_lng)

    segments = []
    for i, w in enumerate(ways):
        points = []
        for lat, lng in w["latlngs"]:
            mx, my = project(lat, lng)
            points.append({
                "lat": round(lat, 7),
                "lng": round(lng, 7),
                "mx":  round(mx, 2),
                "my":  round(my, 2),
            })

        segments.append({
            "id":          i + 1,
            "type":        w["type"],
            "lanes":       max(1, min(6, w["lanes"])),
            "osm_id":      w["osm_id"],
            "name":        w["name"],
            "points":      points,
            "connects_to": [],   # filled by auto_connect
        })

    auto_connect(segments)

    # Count connections
    n_connected = sum(1 for s in segments if s["connects_to"])
    print(f"[Connect] {n_connected}/{len(segments)} segments have outgoing connections")

    return {
        "meta": {
            "refLat":    ref_lat,
            "refLng":    ref_lng,
            "source":    "osm_to_json.py",
            "segments":  len(segments),
        },
        "segments": segments,
    }


# ── MAIN ──────────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description="OSM → roads.json converter")
    ap.add_argument("--name",   default=DEFAULT_NAME,  help="Highway name filter")
    ap.add_argument("--bbox",   default=DEFAULT_BBOX,  help="Bounding box minLat,minLon,maxLat,maxLon")
    ap.add_argument("--file",   default=None,          help="Use local .osm file instead of Overpass")
    ap.add_argument("--output", default="data/roads.json", help="Output JSON path")
    ap.add_argument("--open",   action="store_true",   help="Open in editor after export")
    args = ap.parse_args()

    # Get XML
    if args.file:
        print(f"[Input] Reading {args.file}")
        xml_str = Path(args.file).read_text(encoding="utf-8")
    else:
        query   = build_query(args.name, args.bbox)
        xml_str = fetch_overpass(query)

    # Parse + classify
    nodes, ways = parse_osm(xml_str)
    if not ways:
        print("[Error] No matching ways found. Try --file with your local OSM file:")
        print(f"  python3 util/osm_to_json.py --file data/map.osm")
        sys.exit(1)
    ways = classify_ways(ways)

    # Reference point
    ref_lat, ref_lng = compute_ref(ways)
    print(f"[Ref] ({ref_lat:.6f}, {ref_lng:.6f})")

    # Build output
    output = build_json(ways, ref_lat, ref_lng)

    # Write
    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(output, indent=2))
    print(f"[Output] Wrote {len(output['segments'])} segments → {out_path}")

    # Open in editor
    if args.open:
        import subprocess, platform
        editor = Path(__file__).parent.parent / "editor" / "road_editor.html"
        if platform.system() == "Windows" or "microsoft" in platform.uname().release.lower():
            win_path = subprocess.check_output(["wslpath", "-w", str(editor)]).decode().strip()
            subprocess.Popen(["cmd.exe", "/c", "start", win_path])
        else:
            subprocess.Popen(["xdg-open", str(editor)])
        print(f"[Editor] Opening {editor}")
        print(f"         Load {out_path} using 'Load Work' button")


if __name__ == "__main__":
    main()
