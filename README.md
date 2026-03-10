# Multi-Robot Path Planning using A* Search

This project implements a **Multi-Robot Path Planning system on a 2D grid** using the **A* search algorithm**. The goal is to compute collision-free paths for multiple robots while respecting environmental constraints such as **obstacles, one-way cells, checkpoints, energy limits, and robot priorities**.


# Problem Overview

Robots must navigate a **grid environment** from their **start location** to a **goal location** while:

* Avoiding obstacles
* Respecting one-way movement constraints
* Visiting required checkpoints in order
* Avoiding collisions with other robots
* Staying within their energy limit

Each robot moves in **discrete time steps**, and only **one cell per step**.

Robots are planned **sequentially based on priority**, ensuring higher-priority robots reserve their paths first.


# Algorithm Used

## A* Search

The planner uses the **A*** algorithm for pathfinding.

A* is chosen because it:

* Combines **actual path cost** with a **heuristic estimate**
* Efficiently guides the search toward the goal
* Guarantees an **optimal path** when the heuristic is admissible

### Cost Function

```
f(n) = g(n) + h(n)
```

Where:

* **g(n)** = cost from start to node `n`
* **h(n)** = heuristic estimate from `n` to goal

---

# Heuristic Function

The system uses **Manhattan Distance** as the heuristic.

```
h(n) = |x1 − x2| + |y1 − y2|
```

This heuristic is **admissible and consistent** because:

* Robots move only in **four directions** (up, down, left, right)
* Manhattan distance represents the **minimum possible number of moves**
* It **ignores obstacles and constraints**, ensuring it never overestimates the true cost

For robots with checkpoints, the heuristic estimates distance through the **remaining checkpoints and the goal**.

---

# Environment Rules

## Grid

The environment is an **N × M grid**.

Each cell may contain:

| Symbol | Meaning         |
| ------ | --------------- |
| `.`    | Free cell       |
| `X`    | Obstacle        |
| `^`    | Must move UP    |
| `v`    | Must move DOWN  |
| `<`    | Must move LEFT  |
| `>`    | Must move RIGHT |

---

## Movement Actions

Robots can perform:

* Move Up
* Move Down
* Move Left
* Move Right
* Wait

Each action:

* costs **1 energy**
* advances **time by 1 step**

---

# Multi-Robot Planning

Robots are planned using **Priority-Based Planning**.

Steps:

1. Robots are sorted by **descending priority**
2. Highest priority robot is planned first
3. Its path is stored in a **reservation table**
4. Lower-priority robots avoid reserved positions
5. Planning continues sequentially

---

# Collision Avoidance

Collision avoidance is handled using a **space-time reservation table**.

The table stores:

```
(x, y, t)
```

Meaning:

> Cell `(x,y)` is occupied at time `t`.

When planning a new robot, any move that enters a **reserved cell at the same time** is rejected.

This prevents **two robots occupying the same cell simultaneously**.

Robots may **wait in place** to avoid collisions.

---

# State Representation

Each search state includes:

```
(x, y, checkpoint_index, time)
```

Where:

* `(x,y)` = robot position
* `checkpoint_index` = next checkpoint to visit
* `time` = current timestep

---

# Input File Format

The program reads input from a text file.

Example structure:

```
N M
<Grid rows>
R
<Robot definitions>
```

Example:

```
5 5
.....
.X.X.
.....
.X.X.
.....
2
1 2 30
0 0
4 4
1
2 2
2 1 25
4 0
0 4
1
2 2
```

---

# Output Format

The program writes results to `output.txt`.

Example:

```
Robot 1:
Path: (0,0) -> (1,0) -> (2,0) -> (2,1) -> (2,2)
Total Time: 4
Total Energy: 4

Robot 2:
Path: (4,0) -> (3,0) -> (3,1) -> (2,1) -> (2,2)
Total Time: 4
Total Energy: 4
```

If no path exists:

```
Error: No valid path found for Robot X
```

---


# How to Run

1️⃣ Clone the repository

```
git clone https://github.com/yourusername/multi-robot-path-planning.git
```

2️⃣ Navigate into the project

```
cd Multi-Robot-Path-Planning-System
```

3️⃣ Place your test case in:

```
input.txt
```

4️⃣ Run the program

```
python code.py
```

5️⃣ Check results in:

```
output.txt
```

---


# Example Scenario

The system supports complex cases such as:

* Robots crossing paths
* Forced movement through one-way cells
* Robots waiting to avoid collisions
* Robots failing due to energy constraints

---

# Technologies Used

* Python 3
* Heap Priority Queue (`heapq`)
* Search Algorithms (A*)

---

# Future Improvements

Possible enhancements:

* Edge-collision prevention
* Dynamic replanning
* Multi-agent cooperative search
* Visualization of robot paths
* Performance optimization for larger grids

---

# Author
Ali Bin Salman
If you'd like, I can also show you **how to make your GitHub repo look much more professional** (with badges, diagrams, and path-planning visualizations).
