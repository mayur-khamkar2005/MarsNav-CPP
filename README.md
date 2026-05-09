# Autonomous Mars Rover Navigation System

A modular C++17 simulation for terrain-aware Mars rover navigation. The project combines A* path planning, fog-of-war exploration, noisy lidar, IMU-style terrain tilt, battery decay, delayed command delivery, and a live terminal ASCII dashboard that runs directly inside the VS Code terminal.

![Terminal ASCII UI preview](docs/terminal-ascii-ui-preview.svg)

## What This Project Does

The rover starts at `(1, 1)` on a procedurally generated `32 x 22` Mars terrain grid. A target command is sent through a `3 second` latency queue to simulate Mars-Earth command delay. After the command arrives, the rover scans nearby cells, plans a path with A*, moves toward the destination, updates fog-of-war visibility, and replans if newly discovered obstacles block the current route.

The simulation currently includes:

- Terrain generation with `Flat`, `Sand`, `Slope`, `Obstacle`, and `SolarZone` cells.
- A* pathfinding using Euclidean heuristic distance and terrain-weighted traversal cost.
- Fog-of-war visibility so unknown cells stay hidden until the rover scans them.
- 16-ray lidar simulation with Gaussian noise clipped to approximately `+/-5%`.
- IMU tilt estimation from local cell height differences.
- Battery drain using terrain weight and velocity squared.
- Sand wheel slip that reduces movement efficiency by `30%`.
- Rover finite state machine: `IDLE`, `SCANNING`, `MOVING`, `RECHARGING`, `EMERGENCY`.
- Live ASCII UI plus optional telemetry log mode.

## Quick Start In VS Code

Open the VS Code terminal with:

```text
Ctrl + `
```

Go to the project folder:

```powershell
cd C:\Users\MAYUR\OneDrive\Desktop\space_test
```

Configure and build:

```powershell
cmake -S . -B build
cmake --build build
```

Run a short UI test:

```powershell
.\build\mars_rover.exe 4 4
```

Run a longer mission:

```powershell
.\build\mars_rover.exe 28 18
```

Run the browser visual dashboard:

```powershell
.\build\mars_rover.exe --web 28 18
```

Then open:

```text
web/live.html
```

If your CMake generator creates a Visual Studio `Release` folder, run:

```powershell
.\build\Release\mars_rover.exe 28 18
```

## How To Check It Is Working

When the program starts, the rover remains `IDLE` for about `3 seconds` because the target command is still delayed by the command queue. After that, the rover enters `SCANNING` and then `MOVING`.

A successful run ends with:

```text
Mission complete at target (4, 4).
```

Exit codes:

| Code | Meaning |
| ---: | --- |
| `0` | Mission completed successfully |
| `1` | Mission timed out |
| `2` | Rover entered `EMERGENCY` |

To check the last exit code in PowerShell:

```powershell
$LASTEXITCODE
```

## Terminal UI Legend

| Symbol | Meaning |
| :---: | --- |
| `R` | Rover position |
| `T` | Current target |
| `*` | Planned path |
| `#` | Obstacle |
| `.` | Flat terrain |
| `~` | Sand |
| `^` | Slope |
| `S` | Solar recharge zone |
| `?` | Unknown fog-of-war cell |

Default UI mode:

```powershell
.\build\mars_rover.exe 28 18
```

Old scrolling telemetry mode:

```powershell
.\build\mars_rover.exe --telemetry 28 18
```

## Browser Visual Dashboard

The project now includes a dependency-free browser dashboard. It generates a self-refreshing file at `web/live.html`, so no SFML, SDL2, Node.js, or web server is required.

Start the simulation in web mode:

```powershell
.\build\mars_rover.exe --web 28 18
```

Open `web/live.html` in your browser while the simulation is running. The page refreshes automatically as the C++ program writes new frames.

The dashboard shows:

- Colored terrain grid.
- Fog-of-war cells.
- Rover marker.
- Mission target marker.
- Smoothed planned path.
- Lidar rays.
- Battery bar.
- FSM state, coordinate, tilt, and command status.

## System Architecture

```mermaid
flowchart LR
    Main["main.cpp<br/>Simulation Loop"] --> Queue["CommandQueue<br/>3s Latency"]
    Main --> Rover["Rover<br/>FSM + Battery + Motion"]
    Rover --> Sensors["SensorSuite<br/>Lidar + IMU"]
    Rover --> Nav["Navigation<br/>A* Planner"]
    Rover --> Map["MapManager<br/>Terrain + Fog of War"]
    Sensors --> Map
    Nav --> Map
    Rover --> UI["ConsoleRenderer<br/>ASCII Dashboard"]
    Rover --> Web["HtmlRenderer<br/>Browser Dashboard"]
    Rover --> Telemetry["TelemetryLogger<br/>Optional Log Mode"]
```

## Rover State Machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> SCANNING: delayed target command arrives
    SCANNING --> MOVING: path found
    SCANNING --> EMERGENCY: no valid path
    MOVING --> SCANNING: new obstacle blocks path
    MOVING --> RECHARGING: low battery and solar zone reached
    MOVING --> IDLE: target reached
    MOVING --> EMERGENCY: obstacle hit or battery < 5%
    RECHARGING --> SCANNING: battery restored and mission remains
    RECHARGING --> IDLE: recharge complete
    EMERGENCY --> [*]
```

## Runtime Flow

```mermaid
sequenceDiagram
    participant User
    participant Queue as CommandQueue
    participant Rover
    participant Sensors
    participant Map as MapManager
    participant Nav as Navigation
    participant UI as ConsoleRenderer / HtmlRenderer

    User->>Queue: target x,y
    Queue-->>Rover: deliver after 3s
    Rover->>Sensors: scan lidar + tilt
    Sensors->>Map: read terrain and obstacles
    Rover->>Map: reveal scan radius
    Rover->>Nav: plan or replan path
    Nav->>Map: read known traversal costs
    Rover->>Rover: move, drain battery, update FSM
    Rover->>UI: render dashboard every 100ms
```

## Current Coding Logic

### `MapManager`

Files:

- `include/MapManager.h`
- `src/MapManager.cpp`

Responsibilities:

- Stores the terrain grid as `std::vector<Cell>`.
- Stores fog-of-war as a `VisibleMask`.
- Generates deterministic terrain from a fixed seed.
- Reveals cells inside the rover scan radius.
- Treats unknown cells as flat for planning until they are scanned.

Terrain costs:

| Terrain | Cost |
| --- | ---: |
| `Flat` | `1.0` |
| `Sand` | `2.5` |
| `Slope` | `5.0` |
| `Obstacle` | `INF` |
| `SolarZone` | `1.0` |

### `Navigation`

Files:

- `include/Navigation.h`
- `src/Navigation.cpp`

The planner uses A* with `std::priority_queue`.

```text
f(n) = g(n) + h(n)
```

- `g(n)` is cumulative travel distance multiplied by terrain weight.
- `h(n)` is Euclidean distance to the target.
- Movement supports 8 directions, including diagonals.
- Parent pointers rebuild the final route from goal to start.
- Risk-aware scoring adds extra cost for unknown cells, visible slopes, and visible obstacle proximity.
- Line-of-sight smoothing removes unnecessary zig-zag waypoints after the raw A* path is found.
- If a newly visible obstacle intersects the current smoothed path segment, the rover calls `replanPath()`.

### `SensorSuite`

Files:

- `include/Sensors.h`
- `src/Sensors.cpp`

Current sensor behavior:

- Lidar casts `16` rays around the rover.
- Maximum range is `scanRadius + 3`, currently `8` grid cells.
- Lidar distance is disturbed with Gaussian noise and clamped to approximately `+/-5%`.
- IMU tilt is estimated from height differences in adjacent map cells.

### `Rover`

Files:

- `include/Rover.h`
- `src/Rover.cpp`

The rover owns the mission behavior:

- Accepts delayed target commands.
- Scans before planning.
- Moves using `p_new = p_old + v * dt`.
- Uses `nominalSpeed = 1.4` cells per second.
- Applies sand slip with `70%` movement efficiency on `Sand`.
- Drains battery using:

```text
drain = (base_rate * terrain_weight) + velocity^2
```

The rover enters `EMERGENCY` if the battery drops below `5%` or the path becomes impossible.

### `ConsoleRenderer`

Files:

- `include/ConsoleRenderer.h`
- `src/ConsoleRenderer.cpp`

The renderer clears and redraws the terminal dashboard every simulation tick. It displays the current time, rover coordinate, grid cell, battery, FSM state, lidar minimum distance, tilt, command status, terrain, fog-of-war, and remaining planned path.

### `HtmlRenderer`

Files:

- `include/HtmlRenderer.h`
- `src/HtmlRenderer.cpp`

The HTML renderer writes a self-refreshing browser dashboard to `web/live.html`. It draws the map as SVG, including terrain colors, fog-of-war, rover position, target, lidar rays, and the smoothed planned path.

### `CommandQueue`

Files:

- `include/CommandQueue.h`
- `src/CommandQueue.cpp`

The queue simulates Mars-Earth latency. A target command is inserted at simulation time `0.0`, but it is only delivered to the rover at `3.0` seconds.

### `TelemetryLogger`

Files:

- `include/Telemetry.h`
- `src/Telemetry.cpp`

Telemetry mode is still available for debugging:

```powershell
.\build\mars_rover.exe --telemetry 28 18
```

It streams:

```text
[TIME] | [COORD: x,y] | [BATT: %] | [STATE: FSM_State] | [SENSOR: Lidar_Dist] | [TILT]
```

## Project Structure

```text
space_test/
|-- CMakeLists.txt
|-- README.md
|-- docs/
|   |-- terminal-ascii-ui-preview.svg
|-- include/
|   |-- CommandQueue.h
|   |-- ConsoleRenderer.h
|   |-- HtmlRenderer.h
|   |-- MapManager.h
|   |-- Navigation.h
|   |-- Rover.h
|   |-- Sensors.h
|   |-- Telemetry.h
|   |-- Types.h
|-- src/
|   |-- CommandQueue.cpp
|   |-- ConsoleRenderer.cpp
|   |-- HtmlRenderer.cpp
|   |-- main.cpp
|   |-- MapManager.cpp
|   |-- Navigation.cpp
|   |-- Rover.cpp
|   |-- Sensors.cpp
|   |-- Telemetry.cpp
|   |-- Types.cpp
```

## Why A* Instead Of Dijkstra?

Dijkstra's algorithm is reliable, but it expands outward evenly from the start and does not use target direction. A* keeps the same shortest-path foundation while adding a goal heuristic. In this project, that heuristic is Euclidean distance, so the search tends to expand fewer cells and reaches useful paths faster.

That matters because the rover can replan during motion whenever fog-of-war reveals a new obstacle on the current path.

## Troubleshooting

If `mars_rover.exe` is not found:

```powershell
Get-ChildItem -Recurse build -Filter mars_rover.exe
```

Then run the path PowerShell prints.

If CMake is not found, install CMake and make sure it is added to your system `PATH`.

If the terminal keeps refreshing, that is expected in ASCII UI mode. Use telemetry mode for plain logs:

```powershell
.\build\mars_rover.exe --telemetry 4 4
```

If you want the visual dashboard instead of terminal refreshes:

```powershell
.\build\mars_rover.exe --web 4 4
```

Then open `web/live.html`.
