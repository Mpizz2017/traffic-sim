# Traffic Simulation

A real-time highway traffic simulator written in C++ using SFML for rendering. Models emergent traffic phenomena — phantom jams, lane-change cascades, and stop-and-go waves — using the **Intelligent Driver Model (IDM)** for longitudinal control and **MOBIL** for lane-change decisions. Supports real-world road geometry via OpenStreetMap data.

---

## Features

- **IDM physics** — each vehicle follows a car-following model that naturally produces phantom jams with no scripting required
- **MOBIL lane changing** — vehicles evaluate lane changes using a lookahead-based gain model with per-driver personality
- **Driver personalities** — every vehicle has randomized traits that affect how they drive: aggression, reaction time, desired speed, left-lane bias, lookahead horizon, and pass tolerance
- **Real-world roads** — load any `.osm` file from OpenStreetMap; tested on the Merritt Parkway (CT)
- **Inter-segment routing** — vehicles transfer between connected OSM road segments at junctions using heading-matched routing
- **Multi-lane support** — full side-by-side lanes with MOBIL-driven lane changes
- **Density presets** — launch with `light`, `moderate`, `rush`, or `gridlock` traffic conditions
- **Live vehicle inspector** — click any vehicle to see its IDM state, personality traits, and MOBIL decisions in real time
- **Camera follow** — click a vehicle and the camera locks onto it

---

## Building

### Dependencies

```bash
sudo apt install g++ libsfml-dev libpugixml-dev
```

### Compile

```bash
g++ -std=c++17 -O2 -I. main.cpp vehicle/Vehicle.cpp render/Renderer.cpp road/OSMParser.cpp \
    -o traffic-sim -lsfml-graphics -lsfml-window -lsfml-system -lpugixml
```

---

## Usage

```bash
./traffic-sim [mode] [density or osm file] [density]
```

### Modes

| Command | Description |
|---|---|
| `./traffic-sim` | Auto-detect: uses OSM if `data/map.osm` exists, else straight highway |
| `./traffic-sim straight` | 50-mile 3-lane straight highway (loops) |
| `./traffic-sim merritt` | Merritt Parkway from `data/map.osm` |
| `./traffic-sim merritt path/to/file.osm` | Merritt with a custom OSM file |

### Density Presets

| Preset | Vehicles/lane | Start speed | Notes |
|---|---|---|---|
| `light` | 6 | ~108 km/h | Free-flow, good for studying individual behavior |
| `moderate` | 12 | ~100 km/h | Default — normal highway conditions |
| `rush` | 20 | ~90 km/h | Congested; phantom jams form quickly |
| `gridlock` | 35 | ~54 km/h | Stop-and-go from the start |

```bash
./traffic-sim straight gridlock
./traffic-sim merritt rush
./traffic-sim merritt data/map.osm light
```

---

## Getting an OSM File (Merritt Parkway)

1. Go to **https://overpass-turbo.eu/**
2. Paste and run:
```
[out:xml][timeout:60];
way["highway"~"motorway"]["name"~"Merritt"](41.0,-73.7,41.25,-72.8);
(._;>;);
out body;
```
3. Export → Download as OSM → save as `data/map.osm`

---

## Controls

| Input | Action |
|---|---|
| `WASD` / Arrow keys | Pan camera |
| Scroll wheel | Zoom in/out |
| Middle mouse drag | Pan camera |
| `Space` | Pause / unpause |
| Left click | Select vehicle — shows inspector panel, camera follows |
| Right click | Deselect vehicle |

---

## Project Structure

```
traffic-sim/
├── main.cpp
├── core/
│   ├── SimConfig.h          — all tuning constants and density presets
│   └── TrafficManager.h     — live vehicle spawn/despawn
├── vehicle/
│   ├── Personality.h        — IDM + MOBIL parameter bundle per driver
│   ├── Vehicle.h/.cpp       — base class: IDM update, MOBIL, lateral animation
│   ├── Car.h                — 4.5m, 200 km/h cap
│   └── Truck.h              — 16m, 100 km/h cap, enforces cautious overrides
├── road/
│   ├── Lane.h               — sorted vehicle list, steps IDM, emits LC requests
│   ├── Road.h               — polyline geometry + N lanes, exit event system
│   ├── RoadNetwork.h        — collection of roads, junction graph, routes exits
│   ├── OSMParser.h/.cpp     — pugixml .osm reader → RoadNetwork
│   └── StraightHighway.h   — builds a looping straight test track
├── render/
│   ├── Camera.h             — SFML view: pan, zoom, middle-mouse drag
│   ├── Renderer.h/.cpp      — draws roads, vehicles, HUD, inspector panel
└── data/
    └── map.osm              — your downloaded OSM export (not included)
```

---

## How the Physics Works

### IDM (Intelligent Driver Model)

Each vehicle computes its acceleration each tick using:

```
a = a_max · [ 1 − (v/v₀)^4 − (s*/s)² ]
```

Where:
- `v₀` — desired speed
- `s` — actual gap to leader
- `s*` — desired gap: `s0 + v·T + v·Δv / (2·√(a·b))`
- `T` — desired time headway
- `b` — comfortable deceleration

The **reaction delay** buffers leader observations so each driver responds to a slightly stale picture of the world. This is what causes phantom jams — a small brake event gets amplified as it travels backward through delayed reactions.

### MOBIL Lane Changing

Before changing lanes a vehicle:
1. **Projects forward** `lookaheadTime` seconds in the current lane using IDM
2. **Gates on speed loss** — only considers moving left if projected speed loss exceeds `passSpeedDelta`
3. **Evaluates gain** — computes projected speed in the candidate lane vs current
4. **Safety check** — rejects moves that would force the new follower to brake harder than `4 m/s²`
5. **Lane preference** — adds a `leftLaneBias` bonus/penalty per driver

Both `lookaheadTime` and `passSpeedDelta` are personality traits, so aggressive drivers react to small slowdowns with short planning horizons, while cautious drivers need significant blockage before bothering to pass.

### Phantom Jams

The phantom jam (stop-and-go wave traveling backward against traffic flow) emerges from:
- Reaction delay causing over-braking
- Over-braking propagating backward through the platoon
- Vehicles with aggressive following distances amplifying the wave

Try `rush` or `gridlock` density on the straight highway and watch the red wave travel right-to-left while traffic moves left-to-right.

---

## Tuning

All key constants live in `core/SimConfig.h`:

```cpp    void drawLegend();
    void drawVehicleInfo(const Vehicle& v);

TRUCK_SPAWN_RATE   = 0.0f    // 0.0 = no trucks (Merritt is car-only)
MIN_ROAD_LENGTH    = 150.0f  // skip OSM stubs shorter than this (metres)
MIN_SPAWN_GAP      = 18.0f   // minimum spawn spacing (metres)
VEHICLE_DRAW_SCALE = 1.4f    // visual size multiplier
PIXELS_PER_METRE   = 3.0f    // map zoom level
```

Per-driver tuning is in `vehicle/Personality.h` — the `random()` factory controls the statistical distribution of each trait across the fleet.
