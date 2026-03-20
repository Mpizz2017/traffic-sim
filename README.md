# Traffic Simulation

A C++ highway traffic simulator built on real OpenStreetMap data, implementing the **Intelligent Driver Model (IDM)** and **MOBIL lane-changing model** with per-vehicle personality traits. Designed to study emergent phenomena like **phantom traffic jams**, on/off-ramp merging, and lane-exit behavior.

Includes a **browser-based road editor** for drawing custom road networks on satellite imagery, and a **Python pipeline** for converting OSM data to a clean simulation format.

---

## Features

### Simulation
- **IDM physics** — realistic car-following with acceleration, braking, standstill gaps, and speed-based emergency braking
- **MOBIL lane changing** — incentive-based with politeness, safety checks, 6-second lookahead, and minimum speed differential threshold
- **Per-vehicle personality** — aggression, left-lane bias, lookahead time, pass threshold, reaction delay, exit eagerness
- **Cross-segment visibility** — ghost vehicle system lets cars see and react to traffic on the next road segment
- **Real OSM road data** — Merritt Parkway (or any highway) from OpenStreetMap
- **Custom road format** — draw your own roads in the editor, load in sim
- **On/off-ramp routing** — automatic ramp classification (onramp/offramp/merge), exit assignment per vehicle
- **Exit eagerness** — each driver has a personality trait controlling how early they move right for an exit
- **Density presets** — light, moderate, rush hour, gridlock via CLI
- **Straight highway mode** — 50-mile looping test track for controlled experiments

### Visualization
- **Speed-based fill color** — green (fast) → red (slow)
- **Personality outline color** — green (calm) → red (aggressive)
- **Click to inspect** — select any vehicle to see live IDM/MOBIL decision state, personality, exit assignment
- **Camera follow** — locks onto selected vehicle, snaps on segment transitions
- **Middle mouse drag** — pan camera
- **Scroll zoom** — zoom in/out
- **Ramp labels** — ON/OFF/MERGE labels at ramp midpoints for debugging

### Road Editor
- Satellite imagery background (Esri World Imagery)
- Draw roads directly on the map — click to place nodes
- Road types: Highway, On-ramp, Off-ramp, Merge zone
- Configurable lane count per segment
- Edge splitting — click any existing road line to insert a junction node
- Node snapping — click existing nodes to connect or close segments
- Segment list with delete
- Save/load working sessions (`editor_save.json`)
- Export to `roads.json` for the sim

### Python Tools
- `util/osm_to_json.py` — query Overpass or convert local OSM → clean `roads.json`
- `util/check_nodes.py` — verify OSM node connectivity
- `util/check_projection.py` — verify coordinate projection consistency
- `util/check_ramps.py` — analyze ramp topology in OSM file

---

## Build

```bash
# Install dependencies (Ubuntu/WSL2)
sudo apt install g++ libsfml-dev libpugixml-dev

# Build
g++ -std=c++17 -O2 -I. main.cpp vehicle/Vehicle.cpp render/Renderer.cpp road/OSMParser.cpp \
    -o traffic-sim -lsfml-graphics -lsfml-window -lsfml-system -lpugixml
```

---

## Usage

```bash
./traffic-sim                          # auto-detect mode
./traffic-sim straight                 # 50-mile straight highway (loops)
./traffic-sim straight rush            # rush hour density
./traffic-sim merritt                  # Merritt Parkway (needs data/map.osm)
./traffic-sim merritt rush             # rush hour on Merritt
./traffic-sim merritt data/map.osm light
./traffic-sim custom                   # custom map (needs data/roads.json)
./traffic-sim custom data/roads.json rush
```

**Density presets:** `light` · `moderate` · `rush` · `gridlock`

**Auto-detect priority:** `data/roads.json` → `data/map.osm` → straight fallback

---

## Controls

| Key / Mouse | Action |
|---|---|
| `Space` | Pause / unpause |
| `WASD` / Arrow keys | Pan camera |
| Scroll wheel | Zoom in/out |
| Middle mouse drag | Pan camera |
| Left click | Select vehicle (shows stats panel) |
| Right click | Deselect |

---

## Getting Map Data

### Option A — Automated (recommended)

```bash
# Query Overpass API and generate roads.json directly
python3 util/osm_to_json.py

# From local OSM file
python3 util/osm_to_json.py --file data/map.osm

# Custom area
python3 util/osm_to_json.py --name "Merritt" --bbox "41.0,-73.7,41.25,-72.8"

# Query and open editor for review
python3 util/osm_to_json.py --open

# Run the result
./traffic-sim custom rush
```

### Option B — Manual OSM download

Run this query on [Overpass Turbo](https://overpass-turbo.eu) and export as `data/map.osm`:

```
[out:xml][timeout:60];
way["highway"="motorway"]["name"~"Merritt"](41.0,-73.7,41.25,-72.8) -> .merritt;
node(w.merritt) -> .nodes;
way["highway"="motorway_link"](bn.nodes)(41.0,-73.7,41.25,-72.8) -> .ramps;
(.merritt; .ramps; >;);
out body;
```

Then run: `./traffic-sim merritt rush`

### Option C — Draw your own

1. Open `editor/road_editor.html` in your browser
2. Click the satellite map to set your origin point
3. Click to place road nodes, **Enter** to finish each segment
4. Set road type (Highway / On-ramp / Off-ramp / Merge) and lane count
5. Click existing road lines to insert junction nodes
6. **Export JSON** → save as `data/roads.json`
7. Run: `./traffic-sim custom`

---

## Project Structure

```
traffic-sim/
├── main.cpp                    # Entry point, game loop, CLI parsing
├── CMakeLists.txt
├── README.md
│
├── core/
│   ├── SimConfig.h             # All tuning constants
│   ├── TrafficManager.h        # Vehicle density tracking / HUD stats
│   └── CustomMapLoader.h       # Loads roads.json into RoadNetwork
│
├── vehicle/
│   ├── Personality.h           # IDM + MOBIL parameter bundle per driver
│   ├── Vehicle.h / .cpp        # Base class: IDM, MOBIL, emergency braking
│   ├── Car.h                   # 4.5m, 200 km/h cap
│   └── Truck.h                 # 16m, 100 km/h cap, cautious overrides
│
├── road/
│   ├── Lane.h                  # Vehicle queue, IDM stepping, GhostVehicle
│   ├── Road.h                  # Polyline geometry, multi-lane, exit/entry
│   ├── RoadNetwork.h           # Junction graph, routing, ramp classification
│   ├── OSMParser.h / .cpp      # Loads .osm XML into RoadNetwork
│   └── StraightHighway.h       # Looping straight test track
│
├── render/
│   ├── Camera.h                # Pan, zoom, middle-mouse drag
│   ├── Renderer.h / .cpp       # SFML drawing: roads, vehicles, HUD, info panel
│
├── editor/
│   └── road_editor.html        # Browser-based road editor (satellite + canvas)
│
├── util/
│   ├── osm_to_json.py          # Overpass query → roads.json
│   ├── check_nodes.py          # Verify OSM node connectivity
│   ├── check_projection.py     # Verify projection consistency
│   └── check_ramps.py          # Analyze ramp topology
│
└── data/
    ├── map.osm                 # OSM download
    ├── roads.json              # Generated by osm_to_json.py or editor
    └── editor_save.json        # Editor working session (optional)
```

---

## Physics

All positions and distances are in **metres**. The renderer converts to screen pixels via `METERS_TO_PX` in `SimConfig.h`.

### IDM (Intelligent Driver Model)

```
a = a_max · [1 − (v/v₀)⁴ − (s*/s)²]

s* = s₀ + v·T + v·Δv / (2·√(a·b))
```

`v₀` desired speed · `s₀` minimum jam gap · `T` desired headway · `b` comfort deceleration

**Emergency braking override:** uses speed-based stopping distance `v²/(2·maxDecel)` — vehicles brake in proportion to closing speed, not just gap threshold.

**Cross-segment lookahead:** ghost vehicles are placed at virtual positions past segment ends so IDM can react to traffic on the next segment.

### MOBIL Lane Changing

A driver changes lanes if the acceleration gain (with 6-second lookahead projection) exceeds a threshold, weighted by a politeness factor. Minimum speed delta prevents unnecessary lane changes. Left-lane bias and pass speed delta are per-personality.

### Personality Traits

| Trait | Effect |
|---|---|
| `aggression` | Desired speed, headway aggressiveness, outline color |
| `leftLaneBias` | 0 = stay right, 1 = camp left lane |
| `lookaheadTime` | Seconds projected forward when evaluating lane changes |
| `passSpeedDelta` | Min speed loss (m/s) before considering a pass |
| `reactionDelay` | Perception buffer lag in seconds |
| `exitEagerness` | 0 = last-minute exit, 1 = moves right 500m early |

### Ramp Routing

On simulation start, `RoadNetwork::buildGraph()` classifies every `motorway_link` as:
- **OFFRAMP** — starts at a highway node, leaves the highway
- **ONRAMP** — ends at a highway node, enters the highway
- **MERGE** — both ends on highway (connector/weave zone)

Multi-segment ramp chains are classified via propagation passes. At spawn, 15% of highway vehicles are assigned a random exit node. When they reach that node, they route onto the off-ramp and slow to 70% speed.

---

## Tuning

Edit `core/SimConfig.h`:

```cpp
static constexpr float PIXELS_PER_METRE   = 3.0f;   // map zoom level
static constexpr float VEHICLE_DRAW_SCALE = 1.4f;   // vehicle render size
static constexpr int   VEHICLES_PER_LANE  = 12;     // default density
static constexpr float MIN_ROAD_LENGTH    = 150.0f; // skip short stubs (m)
static constexpr float SPAWN_SPEED        = 28.0f;  // initial speed (m/s)
```

---

## Debug Tools

```bash
python3 util/check_nodes.py data/map.osm       # verify OSM connectivity
python3 util/check_projection.py data/map.osm  # verify projection
python3 util/check_ramps.py data/map.osm       # analyze ramp topology
```
