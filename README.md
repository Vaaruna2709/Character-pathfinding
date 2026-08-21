# A* Pathfinding Visualizer for Game Characters

A Python and Tkinter-based visualizer for demonstrating the **A* Search Algorithm** on a heterogeneous-terrain grid. Designed for game development pathfinding, this application simulates 8-directional movement, varying terrain travel costs, dynamic heuristic scaling, and corner-cutting prevention around obstacles.

---

## Key Features

* **8-Directional Movement:** Supports both orthogonal and diagonal steps ($1.0$ and $\sqrt{2}$ base lengths).
* **Heterogeneous Terrain Types:** Paint roads, mud, water, danger zones, or solid walls with custom weight multipliers.
* **Admissible & Consistent Heuristic:** Uses Octile distance dynamically scaled by the map's active minimum terrain cost.
* **Corner-Cutting Prevention:** Prevents diagonal movement across wall corners to ensure realistic physical navigation.
* **Interactive UI:** Paint terrains, adjust map dimensions, customize terrain costs on the fly, and step through or animate search execution.

---

## Terrain Types & Movement Costs

Step cost is calculated as: $\text{Step Length} \times \text{Terrain Weight}$

| Symbol | Terrain Type | Default Cost Multiplier | Visual Representation |
| --- | --- | --- | --- |
| **`.`** | Road / Flat Ground | `1.0` | Light Gray |
| **`M`** | Mud / Swamp | `3.0` | Purple |
| **`W`** | Deep Water / Dense Forest | `5.0` | Blue |
| **`D`** | Danger / Enemy Zone | `8.0` | Red / Pink |
| **`X`** | Solid Wall / Obstacle | $\infty$ (Impassable) | Dark Charcoal |

---

## Getting Started

### Prerequisites

* Python 3.8 or higher
* Standard `tkinter` library (included with default Python installations on Windows/macOS)

### Installation & Running

1. Clone this repository:
```bash
git clone https://github.com/your-username/astar-pathfinding-visualizer.git
cd astar-pathfinding-visualizer

```


2. Run the visualizer:
```bash
python astar_search.py

```



---

## Usage Guide

1. **Paint the Map:** Select a terrain tool from the right sidebar and click/drag on the grid canvas to draw.
2. **Set Endpoints:** Switch modes to **Set start** or **Set goal** and place the **S** and **G** nodes.
3. **Run A***:
* Click **Run A*** for instant path calculation.
* Click **Animate Search** to watch the priority queue expansion step-by-step.


4. **Customize Rules:** Modify grid dimensions or change terrain cost values to observe how the path choice and expanded node count change dynamically.
