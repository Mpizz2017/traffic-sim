#!/usr/bin/env python3
"""
check_projection.py
Projects the end node of each motorway way and the start node of its
continuation, and checks if they produce the same x,y coordinates.
"""

import sys
import math
import xml.etree.ElementTree as ET

def main(filepath):
    tree = ET.parse(filepath)
    root = tree.getroot()

    nodes = {}
    minLat, maxLat =  90, -90
    minLon, maxLon = 180, -180
    for node in root.findall('node'):
        nid = node.get('id')
        lat = float(node.get('lat'))
        lon = float(node.get('lon'))
        nodes[nid] = (lat, lon)
        minLat = min(minLat, lat); maxLat = max(maxLat, lat)
        minLon = min(minLon, lon); maxLon = max(maxLon, lon)

    refLat = (minLat + maxLat) / 2.0
    refLon = (minLon + maxLon) / 2.0
    print(f"Ref: ({refLat:.6f}, {refLon:.6f})")

    def project(lat, lon):
        mPerDegLat = 111320.0
        mPerDegLon = 111320.0 * math.cos(refLat * math.pi / 180.0)
        x = (lon - refLon) * mPerDegLon
        y = -(lat - refLat) * mPerDegLat
        return (x, y)

    ways = []
    for way in root.findall('way'):
        tags = {t.get('k'): t.get('v') for t in way.findall('tag')}
        if tags.get('highway') != 'motorway':
            continue
        refs = [nd.get('ref') for nd in way.findall('nd')]
        if len(refs) < 2:
            continue
        ways.append({'id': way.get('id'), 'refs': refs})

    start_map = {}
    for w in ways:
        start_map.setdefault(w['refs'][0], []).append(w)

    print(f"\n--- Projection Gap Check ---")
    max_gap = 0.0
    for w in ways:
        end_node = w['refs'][-1]
        continuations = [c for c in start_map.get(end_node, []) if c['id'] != w['id']]
        if not continuations:
            continue

        end_pos   = nodes.get(end_node)
        start_pos = nodes.get(continuations[0]['refs'][0])

        if not end_pos or not start_pos:
            continue

        # Should be SAME node so SAME lat/lon — project both and compare
        ep = project(*end_pos)
        sp = project(*start_pos)
        gap = math.sqrt((ep[0]-sp[0])**2 + (ep[1]-sp[1])**2)
        max_gap = max(max_gap, gap)

        if gap > 0.01:  # more than 1cm difference = problem
            print(f"  GAP {gap:.4f}m  way={w['id']} -> way={continuations[0]['id']} "
                  f"nodeId={end_node}")

    print(f"\nMax projected gap at boundaries: {max_gap:.6f} metres")
    if max_gap < 0.01:
        print("Projection is consistent — gap is floating point noise only.")
        print("The hopping is in enterVehicle() position offset or camera math.")
    else:
        print("Projection inconsistency found!")

if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'data/map.osm')
