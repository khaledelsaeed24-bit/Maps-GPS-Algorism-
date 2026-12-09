# Maps & GPS: Route Planning with Straight-Line & Travel-Time Estimates

A Python implementation of GPS route planning over weighted road networks, comparing **uninformed search (Dijkstra's Algorithm)**, **informed optimal search (A\* Search)**, and **Greedy Best-First Search** using **straight-line distance** and **travel-time** heuristic estimates.

---

## Table of Contents

- [Overview](#overview)
- [Problem Formulation & Heuristics](#problem-formulation--heuristics)
  - [1. Straight-Line Distance Estimate](#1-straight-line-distance-estimate)
  - [2. Travel-Time Estimate](#2-travel-time-estimate)
  - [Algorithm Comparison](#algorithm-comparison)
- [Project Structure](#project-structure)
- [Getting Started](#getting-started)
  - [Prerequisites](#prerequisites)
  - [Running the Built-In Demo](#running-the-built-in-demo)
  - [CLI Usage](#cli-usage)
- [Example Output](#example-output)
- [Running Tests](#running-tests)

---

## Overview

Modern GPS navigation systems balance two distinct routing objectives:
1. **Shortest-Distance Routing**: Minimizes total kilometers traveled, guided by a **straight-line (Euclidean)** heuristic.
2. **Fastest-Time Routing**: Minimizes total travel time in minutes—accounting for road speed limits and traffic congestion—guided by an admissible **travel-time** heuristic.

Because shorter urban roads often suffer from lower speed limits and traffic congestion while highway bypasses are longer but faster, the shortest route and the fastest route frequently diverge. This project models that trade-off on a 12-location regional road network and benchmarks search efficiency via expanded node counts.

---

## Problem Formulation & Heuristics

A road network is modeled as a weighted graph $G = (V, E)$:
- **Vertices ($V$)**: Locations (`Node`) with 2D planar coordinates $(x, y)$ in kilometers.
- **Edges ($E$)**: Road segments (`Edge`) with `distance_km`, `speed_limit_kmh`, and `traffic_factor` ($\ge 1.0$).
  - Effective speed: $v_{\text{eff}} = \frac{\text{speed\_limit}}{\text{traffic\_factor}}$
  - Segment travel time (minutes): $t(e) = \frac{\text{distance\_km}}{v_{\text{eff}}} \times 60$

A\* Search evaluates nodes using:

$$f(n) = g(n) + h(n)$$

where $g(n)$ is the exact accumulated cost from the start node to $n$, and $h(n)$ is the estimated cost from $n$ to the goal.

### 1. Straight-Line Distance Estimate

Used when optimizing for **distance** (`mode="distance"`):

$$h_{\text{dist}}(n) = \sqrt{(x_{\text{goal}} - x_n)^2 + (y_{\text{goal}} - y_n)^2}$$

- **Admissibility**: Since any physical road between two points is at least as long as the straight line connecting them ($d_{\text{road}} \ge h_{\text{dist}}$), $h_{\text{dist}}(n)$ never overestimates the true remaining distance.
- *(Note: `src/heuristics.py` also provides `haversine_distance` for spherical latitude/longitude coordinates.)*

### 2. Travel-Time Estimate

Used when optimizing for **travel time** (`mode="time"`):

$$h_{\text{time}}(n) = \frac{h_{\text{dist}}(n)}{v_{\max}} \times 60$$

where $v_{\max} = \max_{e \in E} \text{speed\_limit}(e)$ is the highest speed limit in the road network.

- **Admissibility**: You cannot travel faster than the network's maximum speed limit or take a path shorter than the straight-line distance, so $h_{\text{time}}(n) \le t^*(n, \text{goal})$ always holds.

### Algorithm Comparison

| Algorithm | Priority Function $f(n)$ | Optimal? | Typical Nodes Expanded |
| :--- | :--- | :---: | :--- |
| **Dijkstra** | $g(n)$ | Yes | High (explores uniformly in all directions) |
| **A\* (Straight-Line / Travel-Time)** | $g(n) + h(n)$ | Yes (with admissible $h$) | Low (focused toward the goal) |
| **Greedy Best-First** | $h(n)$ | No | Very low (can be misled by slow/congested shortcuts) |

---

## Project Structure

```text
Maps & GPS (Algorism)/
├── main.py                  # CLI entry point, demo runner, and formatted output
├── README.md                # Project documentation
├── src/
│   ├── __init__.py
│   ├── models.py            # Node, Edge, RouteStep, RouteResult, and RoadGraph
│   ├── heuristics.py        # Straight-line, travel-time, Haversine, and zero heuristics
│   ├── algorithms.py        # Dijkstra, A*, Greedy Best-First, and comparison runner
│   └── sample_map.py        # 12-node regional road network with highways & urban traffic
└── tests/
    └── test_routing.py      # Unit tests for admissibility, optimality, and edge cases
```

---

## Getting Started

### Prerequisites

- **Python 3.10+** (uses only the Python standard library; no external packages required).

### Running the Built-In Demo

```bash
python main.py --demo
```

This runs a side-by-side comparison from **Downtown (`DT`)** to **International Airport (`AP`)** in both `distance` and `time` modes.

### CLI Usage

List all available map locations and their coordinates:

```bash
python main.py --list
```

Plan a route with specific options:

```bash
# Compare all algorithms optimizing for travel time
python main.py --start DT --goal AP --mode time --algo compare

# Run A* optimizing for straight-line distance
python main.py --start HB --goal HL --mode distance --algo astar

# Run Dijkstra optimizing for travel time
python main.py --start RS --goal EB --mode time --algo dijkstra
```

**Arguments:**
- `--list`: Display all node IDs, names, and $(x, y)$ coordinates.
- `--demo`: Run the built-in `DT -> AP` comparison demo.
- `--start <ID>`: Starting location ID (e.g., `DT`).
- `--goal <ID>`: Destination location ID (e.g., `AP`).
- `--mode {distance,time}`: Optimization objective (`distance` or `time`, default: `distance`).
- `--algo {astar,dijkstra,greedy,compare}`: Algorithm to execute (default: `compare`).

---

## Example Output

Running `python main.py --demo` demonstrates how **A\*** matches **Dijkstra's** optimal cost while expanding roughly half the nodes, and how **time** vs. **distance** optimization chooses different paths:

```text
Maps & GPS Route Planning Demo
Query: Downtown (DT) -> International Airport (AP)
Heuristic Estimates: Straight-Line = 42.00 km | Min Travel-Time (at 120 km/h) = 21.0 min

--- Mode: DISTANCE ---

Algorithm              Found   Distance (km)   Time (min)   Expanded   Path
--------------------------------------------------------------------------------------------
Dijkstra               True    45.67           75.0         10         DT -> OT -> MT -> AP
A* (Straight-Line)     True    45.67           75.0         4          DT -> OT -> MT -> AP
Greedy Best-First      True    45.67           75.0         4          DT -> OT -> MT -> AP

--- Mode: TIME ---

Algorithm              Found   Distance (km)   Time (min)   Expanded   Path
--------------------------------------------------------------------------------------------
Dijkstra               True    69.13           36.1         10         DT -> NG -> TP -> EB -> AP
A* (Travel-Time)       True    69.13           36.1         5          DT -> NG -> TP -> EB -> AP
Greedy Best-First      True    45.67           75.0         4          DT -> OT -> MT -> AP
```

Notice that in **TIME** mode, **Greedy Best-First** is misled into taking the congested urban route (`75.0 min`), whereas **A\* (Travel-Time)** finds the optimal highway bypass (`36.1 min`) while expanding only `5` nodes compared to Dijkstra's `10`.

---

## Running Tests

Run the full `unittest` suite to verify heuristic admissibility, all-pairs A\* vs. Dijkstra optimality, distance/time divergence, and edge cases:

```bash
python -m unittest discover -s tests -v
```
