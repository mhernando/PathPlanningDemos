# PathPlanningDemos

Python implementations of the most relevant **sampling-based motion planners (SBMP)**: RRTs and PRMs.
The aim is a simple, educational, easy-to-follow (non-optimal) implementation for robotics teaching.
The planners work in a 2D Euclidean space (and a Dubins car for RRT).

![Planner demo](images/Captura3.JPG)

***prof.: Miguel Hernando (2026)***
Universidad Politécnica de Madrid — <https://github.com/mhernando/PathPlanningDemos>

## Installation

Python 3 with tkinter (included in the Windows/macOS installers; on Linux: `sudo apt install python3-tk`).

```
pip install -r requirements.txt
```

Dependencies: `pygame-ce` (drawing and geometry; it replaces `pygame`, which fails on Python ≥ 3.14),
`numpy`, `pandas`, `openpyxl` and `matplotlib` (experiments and Excel export in `main_new.py`).

## Running the demos

| Program | Content |
|---|---|
| `python main_new.py` | **RRT interface**: RRT, RRT-Connect, RRT\*, Informed RRT\*, N-Informed RRT\*, Dubins RRT. Continuous or discretized trees, maps, Excel logging and batch experiments. |
| `python main_prm.py` | **PRM interface**: basic PRM, Lazy PRM and Visibility PRM. |
| `python RRTdemos.py` | Keyboard-only RRT demo (menu shown in the window). |
| `python PRMdemos.py` | Keyboard-only PRM demo: `+`/`SPACE` add nodes, `S` solve, `C` clear, `7`–`9`/`A` maps, `0` menu. |

In both interfaces, while the planner is stopped, **left click** sets the start and **right click** sets the goal on the map.
Maps can be loaded from the predefined list, generated at random, or saved/loaded as `.map` files.

### main_new.py

- **PLAY / PAUSE / STOP**: run the selected planner. RRT, RRT-Connect and Dubins RRT stop at the first solution;
  the RRT\* variants keep optimizing the path until STOP.
- **SAVE**: export the iterations, time and path length of the last run to Excel.
- **EXPERIMENTS**: run the planner N times with a maximum number of samples (and an optional known optimum)
  to plot and save the averaged convergence.

Planners:

- **Simple RRT**: the tree grows towards random samples (and towards the goal every few samples).
- **RRT-Connect**: two trees, from the start and from the goal, that try to connect to each other.
- **RRT\***: each new node chooses the cheapest parent among its neighbours and rewires them, so the path improves over time.
- **Informed RRT\***: once a path is found, samples are taken only inside the ellipse that can contain a shorter path (drawn in green).
- **N-Informed RRT\***: like Informed RRT\*, but it also samples in smaller ellipses around sub-paths of the current solution.
  *Normalized node count* scales the node count by the sampled area (for comparisons).
- **Dubins RRT**: a car-like robot that can only move forward and turn with a minimum radius.

Tree types: *continuous* (new nodes can connect to any point of an edge) or *discretized* (edges are split into intermediate nodes).

### main_prm.py

PRMs are multi-query planners, so building the roadmap and solving queries are separate steps:

- **PLAY / PAUSE**: build the roadmap, or extend it after raising *Number of nodes* (or *Max consecutive failures*).
- **SOLVE**: find a path between start and goal in the current roadmap. Move the start/goal and solve again on the same roadmap.
- **CLEAR**: delete the roadmap (loading a map also deletes it).

Parameters: number of nodes, connection radius, max connections per node, max consecutive failures (Visibility PRM)
and speed (samples per frame). Only the parameters used by the selected planner are enabled.

- **Basic PRM**: every new sample is connected to its closest nodes within the radius.
- **Lazy PRM**: the roadmap is built without collision checking. Each query checks only the nodes/edges of the A\* path
  and removes the invalid ones (light red; checked edges in green). The cleaning is reused by later queries.
- **Visibility PRM**: guards (orange) and connectors (blue). Stops after N consecutive samples that add no new guard.

## Code structure

| File | Content |
|---|---|
| `maps.py`, `Definitions.py` | Map, obstacles, collision checking, predefined maps and constants |
| `RRTbase.py`, `RRTdemos.py`, `RRTmhg.py` | Trees and RRT planners |
| `PRMbase.py`, `PRMdemos.py` | Roadmap, A\* search and PRM planners |
| `logger.py`, `experimentmanager.py` | Data logging and experiments (`main_new.py`) |
