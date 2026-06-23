# Dev Notes – Drone Swarm Simulator

Personal notes on how everything works. Writing this so I can explain it in interviews
and also so I don't forget what I did if I come back to this later.

---

## The big picture

The idea is: 5 drones flying around on a grid, each one picks up missions (waypoints),
flies there, and comes back to charge when fuel gets low. They all run at the same time
and have to avoid crashing into each other.

The grid is 40 columns x 30 rows. Each cell is either empty, an obstacle, or the base.
Drones start at the base (bottom left) and get assigned random mission targets scattered
around the map.

---

## File breakdown

### Common.h

Just a bunch of shared types and constants that every file needs.

`Vec2i` – a simple x,y position on the grid (integers).
`Vec2f` – same but floats, used for smooth visual movement on screen.

`DroneState` is the enum that controls what a drone is doing:
- IDLE: sitting around waiting for a mission
- PLANNING: running A* to figure out a route
- NAVIGATING: actively moving along a planned path
- AVOIDING: got blocked, needs to replan
- RETURNING: fuel is low, heading back to base
- CHARGING: sitting at base refueling

`CellType` is what a grid cell can be: EMPTY, OBSTACLE, or BASE.

Constants at the bottom like GRID_W, FUEL_MAX, DRONE_UPDATE_MS etc. are all in one
place so I only have to change them in one spot if I want to tweak the simulation.

---

### Grid.h / Grid.cpp

Stores the 40x30 map as a 2D vector of CellType.

Has a `std::mutex` because multiple drone threads read the grid at the same time.
Every time a thread wants to check a cell, it locks the mutex briefly, reads, then
unlocks. The lock_guard handles that automatically so I don't forget to unlock.

`isWalkable()` – returns true if the cell is in bounds AND not an obstacle. This is
what A* calls constantly while searching for a path.

`generateObstacles()` – places random obstacles at startup. Takes a list of "reserved"
cells (the base zone) that it skips so drones always have somewhere to stand.

---

### AStar.h / AStar.cpp

This is the pathfinding. A* is a standard algorithm that finds the shortest path between
two points on a grid. It's smarter than BFS because it uses a heuristic to guess which
direction to search first, so it doesn't waste time exploring the wrong side of the map.

**How it works step by step:**

1. Start at the drone's current position
2. Keep a priority queue (min-heap) of cells to check, sorted by estimated total cost
3. Cost = steps taken so far (g) + estimated steps remaining (h)
4. For h I use Manhattan distance: |x1-x2| + |y1-y2|, works perfectly for grid movement
5. For each cell popped off the queue, check all 4 neighbors (up/down/left/right)
6. If a neighbor is walkable and cheaper to reach this way, add it to the queue
7. Keep going until we reach the goal, then trace back through parent pointers to get the path

The `blockedCells` parameter is how collision avoidance works. When a drone plans a path,
it passes in all the other drones' current positions. A* treats those as temporary
obstacles so the planned path naturally goes around them.

One thing I had to be careful about: never block the goal cell even if another drone
happens to be standing on it. Otherwise a drone could never reach its mission target
if someone is nearby.

Path reconstruction at the end walks backwards through the parent map from goal to
start, then reverses the list. So the returned path goes [start ... goal].

---

### Logger.h / Logger.cpp

Singleton logger (only one instance ever exists, you get it with `Logger::get()`).

Every drone thread calls this constantly to log what it's doing. Since multiple threads
call it at the same time, it has its own mutex so log entries don't get jumbled together.

Writes to both the console and a `simulation.log` file on disk. Keeps the last 600
entries in memory so the UI can display the most recent ones.

The timestamp on each entry is seconds since the simulation started, not wall clock time,
which makes it easier to read.

---

### Drone.h / Drone.cpp

This is the main one. Each drone is an object that owns its own `std::thread`.

**The thread loop (`loop()`):**

Runs continuously while the simulation is active. Every 220ms it calls `tick()` to
update the drone's state. Between ticks it sleeps for 10ms so it's not burning CPU
doing nothing.

**The state machine (`tick()`):**

Checks the current state and decides what to do:

- If CHARGING → call stepCharge(), add fuel, switch to IDLE when full
- If RETURNING → call stepReturn(), navigate toward base
- If fuel is low and not already going back → force state to RETURNING
- If IDLE → do nothing, wait for SwarmCoordinator to assign a mission
- If PLANNING or AVOIDING → call planPath()
- If NAVIGATING → call stepNavigate()

**planPath():**

Gets the current positions of all other drones from the coordinator (this is the
"communication" between drones). Runs A* with those positions as blocked cells.
If a path is found, saves it and switches to NAVIGATING.
If A* fails 5 times in a row, drops the mission and goes IDLE.

**stepNavigate():**

Tries to move to the next cell in the path. Checks if another drone is already
standing there first. If the cell is free, moves there, updates fuel, increments
the path index. If the cell is occupied 3 ticks in a row, switches to AVOIDING
which triggers a replan next tick with fresh drone positions.

When the drone reaches the end of its path (pathIdx >= path.size()), the mission
is marked complete and the drone goes IDLE to wait for the next one.

**stepReturn():**

Same as navigate but the goal is always `basePos`. Replans if the current path
runs out before reaching base.

**Mutex design:**

The drone's mutex protects all its internal state (position, fuel, state, path, mission).
Any time the render thread reads drone data (to draw it on screen), it briefly locks
the mutex. Drone logic also locks it during tick().

Important: the drone NEVER holds its own mutex while calling coordinator methods.
This prevents deadlock. If it did, you could get: Drone holds its mutex and waits
for coordinator mutex, while coordinator holds its mutex and tries to lock a drone mutex.
That's a classic deadlock. Keeping them separate avoids it entirely.

---

### SwarmCoordinator.h / SwarmCoordinator.cpp

Owns all 5 drone objects and manages missions. Acts as the hub for inter-drone
communication.

**Position snapshot map:**

`std::map<int, Vec2i> positions` stores the last known position of every drone.
When a drone moves, it calls `updatePosition()` which updates its entry in this map.
When a drone needs to know where everyone else is (for A*), it calls
`getPositionsExcept()` which returns a snapshot of all positions except its own.

This design is key. Drone threads never hold another drone's mutex. They just read
from this shared position map under the coordinator's own mutex. One lock, clean
and simple, no deadlock risk.

**Mission management:**

Missions are just a struct with an ID and a target Vec2i. The coordinator keeps a list
of them. A background thread (`updateThread`) runs every 300ms and calls
`tryAssignMissions()` which pairs up idle drones with unassigned missions.

When missions get completed, the pool gets topped back up so there's always something
for drones to do. Keeps the simulation running indefinitely.

---

### Simulation.h / Simulation.cpp

Everything SFML-related lives here. This is the only file that touches the graphics library.

Window is 1120x700. The grid takes up the left 800x600. Right side is a status panel
showing each drone's state and fuel level. Bottom strip shows the last few log entries.

**Rendering loop:**

Runs at 60 FPS on the main thread. Each frame:
1. Clear screen
2. Draw grid cells (color coded: dark = empty, gray = obstacle, green = base)
3. Draw mission targets (pulsing gold diamonds)
4. Draw path dots for each drone (faint colored dots along planned routes)
5. Draw drones (colored circles with fuel bars above them)
6. Draw top bar (title, timer, mission count)
7. Draw right panel (per-drone status)
8. Draw log strip at bottom

**Visual position interpolation:**

Drones logically "teleport" from cell to cell every 220ms. But drawing them that way
looks jerky. So visually, each drone has a float position that lerps (smoothly slides)
toward the logical position every frame. The lerp factor is frame-rate independent
using `1 - pow(0.05, dt)` so it looks the same whether running at 30 or 120 FPS.

Font loading tries a few common system paths (Consolas, Courier, Arial). If none are
found, the shapes still draw but text labels are skipped.

---

### main.cpp

Just creates a Simulation and calls run(). That's it.

---

## Threading summary

| Thread | What it does |
|---|---|
| Main thread | SFML event loop + all rendering |
| Drone 0-4 threads | Individual drone logic at 220ms intervals |
| Coordinator thread | Mission assignment + pool replenishment every 300ms |

Total: 7 threads running concurrently.

Shared data always accessed under a mutex. No thread directly touches another thread's
private data. Drones communicate only through the coordinator's snapshot map.

---

## Things that were tricky

**Deadlock prevention** – took me a while to figure out the lock ordering. The rule I
settled on: drone logic never holds its mutex while calling out to the coordinator.
Coordinator never calls back into drone internals while holding its own mutex.

**A* with moving obstacles** – the blockedCells approach is a bit of a shortcut.
It avoids cells that are occupied RIGHT NOW, but by the time the drone gets there the
other drone might have moved. In practice it works fine because drones replan when blocked.

**Smooth movement** – the lerp formula looks weird but it's standard. `pow(0.05, dt)`
gives you "5% of remaining distance per second" in a frame-rate independent way.

---

## How to build

Need: Visual Studio 2022, CMake, git, internet (first build downloads SFML)

```
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
build\Release\DroneSwarm.exe
```

Or just double-click `build.bat`.
