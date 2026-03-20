#!/usr/bin/env python3
"""
check_ramps.py — analyze ramp topology in OSM file
"""
import sys, math, xml.etree.ElementTree as ET

def main(filepath):
    tree = ET.parse(filepath)
    root = tree.getroot()

    nodes = {}
    for node in root.findall('node'):
        nodes[node.get('id')] = (float(node.get('lat')), float(node.get('lon')))

    # Collect highway node IDs
    hw_nodes = set()
    for way in root.findall('way'):
        tags = {t.get('k'): t.get('v') for t in way.findall('tag')}
        if tags.get('highway') == 'motorway':
            refs = [nd.get('ref') for nd in way.findall('nd')]
            for r in refs:
                hw_nodes.add(r)

    print(f"Highway nodes: {len(hw_nodes)}")

    # Analyze ramps
    both_hw = 0
    start_hw_only = 0
    end_hw_only = 0
    neither = 0
    oneway_yes = 0
    oneway_no  = 0

    for way in root.findall('way'):
        tags = {t.get('k'): t.get('v') for t in way.findall('tag')}
        if tags.get('highway') != 'motorway_link':
            continue
        refs = [nd.get('ref') for nd in way.findall('nd')]
        if len(refs) < 2:
            continue

        s_hw = refs[0]  in hw_nodes
        e_hw = refs[-1] in hw_nodes
        ow   = tags.get('oneway', 'no')

        if ow == 'yes': oneway_yes += 1
        else:           oneway_no  += 1

        if   s_hw and e_hw:  both_hw       += 1
        elif s_hw:           start_hw_only += 1
        elif e_hw:           end_hw_only   += 1
        else:                neither       += 1

    print(f"\nRamp topology:")
    print(f"  Both ends on highway:   {both_hw}   (connector — promote to highway)")
    print(f"  Only START on highway:  {start_hw_only}   (off-ramp candidate)")
    print(f"  Only END on highway:    {end_hw_only}   (on-ramp candidate)")
    print(f"  Neither end on highway: {neither}   (interior ramp segment)")
    print(f"\nOneway tags:")
    print(f"  oneway=yes: {oneway_yes}")
    print(f"  oneway=no/missing: {oneway_no}")

if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'data/map.osm')
