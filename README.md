# Large-Scale Fleet Optimization with Guided Local Search

An Operations Research tool designed to solve the **Capacitated Vehicle Routing Problem with Time Windows (VRPTW)**. Built with Python, Google OR-Tools, and OpenStreetMap data, this framework optimizes delivery schedules across 49 customer locations and five vehicles in Austin, TX.

This project expands the [Austin CVRP Optimizer](https://github.com/mclar65000/austin-cvrp-optimizer) by transitioning from Mixed-Integer Linear Programming (MILP) to metaheuristic usage, tackling the computational scalability limitations encountered in larger routing instances.

<img width="500" height="500" alt="METAScreenshot" src="https://github.com/user-attachments/assets/539e8461-94cc-45fe-9855-f0e55f64ee77" />


## Key Features
* **Real Street Network Routing:** Retrieves driving paths using **OSMnx** and **OpenStreetMap** for Austin, TX.
* **Metaheuristic Optimization:** Implements **Guided Local Search (GLS)** through Google OR-Tools to improve routing solutions within a fixed computational constraint.
* **Fleet Capacity Constraints:** Supports five delivery vehicles with individual capacities of 50 packages and reproducible randomized customer demands.
* **Time Window Enforcement:** Incorporates customer availability, service durations, waiting times, and an eight-hour operational horizon.
* **Detailed Route Reporting:** Displays vehicle departure times, customer arrivals, individual driving durations, waiting times, and depot returns.
* **Visualization:** Renders color-coded vehicle routes along Austin's street network using **NetworkX** and **Folium**.

---

## Mathematical Representation (VRPTW)

The problem is modeled on a directed graph $G = (V, A)$, where $V = \{0, 1, \dots, n\}$ represents the set of locations (node $0$ is the depot), and $A = \{(i,j) : i,j \in V, i \neq j\}$ represents the available travel arcs.

Let $C = V \setminus \{0\}$ represent the customer set and $K = \{1, \dots, 5\}$ represent the available fleet.

### 1. Decision Variables

* $x_{i,j,k} \in \{0,1\}$: Variable indicating whether vehicle $k$ travels directly from node $i$ to node $j$.
* $t_{i,k} \geq 0$: Scheduled arrival time of vehicle $k$ at node $i$.
* $w_{i,k} \geq 0$: Waiting time incurred by vehicle $k$ at node $i$.
* $q_{i,k} \geq 0$: Cumulative customer demand served by vehicle $k$ upon arrival at node $i$.

### 2. Objective Function

Minimize the total driving and service time across all vehicles in the fleet:

$$
\min \sum_{k \in K} \sum_{i \in V} \sum_{j \in V, j \neq i} (c_{i,j} + s_i)x_{i,j,k}
$$

where $c_{i,j}$ represents the travel time between nodes $i$ and $j$, and $s_i$ represents the service duration at node $i$.

Because every customer must be visited exactly once, total service time remains constant across feasible solutions. Consequently, minimizing this objective is equivalent to minimizing total fleet driving time.

### 3. Constraints

* **Customer Coverage:** Every customer node must be visited exactly once.

$$
\sum_{k \in K} \sum_{i \in V, i \neq j} x_{i,j,k} = 1
\quad \forall j \in C
$$

* **Flow Balance:** Every vehicle entering a customer node must also leave it.

$$
\sum_{i \in V, i \neq j} x_{i,j,k}
=
\sum_{i \in V, i \neq j} x_{j,i,k}
\quad \forall j \in C,\ \forall k \in K
$$

* **Fleet Utilization:** Each vehicle must depart from and return to the central depot exactly once.

$$
\sum_{j \in C} x_{0,j,k} = 1
\quad \forall k \in K
$$

$$
\sum_{i \in C} x_{i,0,k} = 1
\quad \forall k \in K
$$

* **Vehicle Capacities:** Total customer demand assigned to vehicle $k$ cannot exceed its maximum carrying capacity $Q_k$.

$$
\sum_{i \in V} \sum_{j \in C, j \neq i} d_j x_{i,j,k} \leq Q_k
\quad \forall k \in K
$$

where $d_j$ represents the package demand at customer node $j$, and $Q_k = 50$.

* **Time Propagation:** Arrival times must account for driving duration, service time, and waiting time between consecutive stops.

$$
x_{i,j,k}=1 \implies t_{j,k} = t_{i,k} + s_i + c_{i,j} + w_{i,k}
$$

for $i \in V$, $j \in C$, $i \neq j$, and $k \in K$.

* **Customer Time Windows:** Scheduled arrivals must occur within each customer's specified availability window.

$$
a_i \leq t_{i,k} \leq b_i
$$

for every customer $i$ visited by vehicle $k$, where $[a_i,b_i]$ defines the target delivery window.

* **Waiting Time Limits:** Vehicles may wait up to one hour at each stop to accommodate customer availability.

$$
0 \leq w_{i,k} \leq 3600
$$

* **Operational Horizon:** All vehicles must complete their routes within the eight-hour planning horizon.

$$
0 \leq t_k^{start} \leq t_k^{end} \leq 28800
\quad \forall k \in K
$$

> **Implementation Note:** The mathematical formulation above describes the underlying routing problem. Google OR-Tools enforces route connectivity, time propagation, and vehicle capacities through its Routing Model and cumulative dimensions, eliminating the need to explicitly construct Big-M constraints.

---

## Metaheuristic Optimization Framework

### 1. Initial Solution — Path Cheapest Arc

The routing engine constructs an initial feasible solution using the **PATH_CHEAPEST_ARC** strategy.

Starting from a vehicle's depot, the algorithm extends routes by selecting low-cost available arcs while respecting routing constraints.

The greedy selection principle can be represented as:

$$
j^* = \arg\min_{j \in F(i)} (c_{i,j} + s_i)
$$

where $F(i)$ represents the set of feasible successor nodes from the current location $i$.

### 2. Guided Local Search (GLS)

To escape local minima, the solver implements **Guided Local Search**, a metaheuristic that dynamically penalizes selected features of previously explored solutions.

The augmented objective function can be represented as:

$$
h(x) = f(x) + \lambda \sum_{(i,j) \in A} p_{i,j} I_{i,j}(x)
$$

where:

* $f(x)$ is the original routing objective.
* $\lambda$ controls the influence of accumulated penalties.
* $p_{i,j}$ represents the penalty associated with arc $(i,j)$.
* $I_{i,j}(x)$ indicates whether arc $(i,j)$ appears in solution $x$.

When the search reaches a local minimum, selected arcs are penalized to encourage exploration of alternative routing configurations.

### 3. Computational Time Limit

The solver operates under a fixed 30-second search budget.

$$
T_{search} \leq 30 \text{ seconds}
$$

This provides a predictable optimization budget while allowing the solver to iteratively improve its routing solution.

---

## Performance & Scalability Analysis

The current implementation evaluates a 50-node delivery network using real-world Austin street data.

| Parameter | Configuration |
| :--- | :--- |
| **Total Nodes** | 50 |
| **Customer Locations** | 49 |
| **Fleet Size** | 5 Vehicles |
| **Individual Vehicle Capacity** | 50 Packages |
| **Total Fleet Capacity** | 250 Packages |
| **Total Generated Demand** | 132 Packages |
| **Aggregate Capacity Utilization** | 52.8% |
| **Travel Time Matrix** | 50 × 50 |
| **Maximum Waiting Time** | 3,600 Seconds |
| **Operational Horizon** | 28,800 Seconds |
| **Initial Solution Strategy** | Path Cheapest Arc |
| **Metaheuristic** | Guided Local Search |
| **Solver Time Limit** | 30 Seconds |

### Exact Optimization vs. Metaheuristic Optimization

| Characteristic | Previous MILP Model | Current Metaheuristic Model |
| :--- | :--- | :--- |
| **Solver** | PuLP / CBC | Google OR-Tools |
| **Optimization Method** | Branch-and-Cut | Guided Local Search |
| **Time Propagation** | Big-M Constraints | Time Dimension |
| **Capacity Enforcement** | Linear Constraints | Capacity Dimension |
| **Solution Guarantee** | Proven Optimality When Certified | Best Feasible Solution Found |
| **Scalability** | Limited by MILP Search Complexity | Designed for Larger Routing Instances |
| **Routing Network** | OpenStreetMap | OpenStreetMap |

> **Engineering Finding:** The previous MILP implementation encountered significant computational growth as customer counts increased. Transitioning to Guided Local Search allows the routing engine to explore larger delivery networks under a fixed search budget while maintaining vehicle capacity and customer time window constraints.

> **Optimality Note:** Guided Local Search does not guarantee global optimality. The 30-second limit applies to the optimization process and excludes street network retrieval and map generation.

---

## Street Network Visualization

Following optimization, the routing engine translates the resulting customer sequences into street-level driving paths.

1. **Network Retrieval:** Downloads Austin's drivable street network using OSMnx.
2. **Node Matching:** Maps customer coordinates to their nearest OpenStreetMap network nodes.
3. **Shortest Path Computation:** Uses NetworkX to calculate minimum travel-time paths between consecutive stops.
4. **Interactive Rendering:** Displays vehicle routes and customer markers using Folium.

The street-level path between consecutive locations is determined by:

$$
P_{i,j}^{*} = \arg\min_{P \in \mathcal{P}_{i,j}} \sum_{e \in P} \tau_e
$$

where $\mathcal{P}_{i,j}$ represents the set of available street paths between locations $i$ and $j$, and $\tau_e$ represents the estimated travel time of street edge $e$.

---

## Installation & Usage

### 1. Clone the Repository

```bash
git clone https://github.com/mclar65000/large-scale-fleet-metaheuristics.git
cd large-scale-fleet-metaheuristics
```

### 2. Set Up Virtual Environment

```bash
# On macOS / Linux:
python3 -m venv venv
source venv/bin/activate

# On Windows (PowerShell):
python -m venv venv
.\venv\Scripts\Activate.ps1
```

### 3. Install Dependencies

```bash
pip install pandas numpy osmnx networkx folium ortools scikit-learn
```

### 4. Run the Optimization Engine

```bash
python solve_vrptw.py
```

### 5. View Results

The solver outputs:

* Individual vehicle schedules
* Customer visitation sequences
* Arrival and departure timestamps
* Driving durations between consecutive stops
* Waiting times at individual locations
* Final depot return times
* Interactive street-level route visualization

Open `route_map.html` in a web browser to explore the optimized fleet routes.

---

## Repository Structure

| File | Description |
| :--- | :--- |
| `solve_vrptw.py` | Main routing engine and metaheuristic optimization framework |
| `austin_nodes.csv` | Customer coordinates, service durations, and delivery time windows |
| `time_matrix.npy` | Precomputed 50 × 50 travel-time matrix |
| `route_map.html` | Interactive Folium visualization of fleet routes |
| `cache/` | Cached OpenStreetMap network data |

---

## Technologies Used

* **Python** — Core programming language
* **Google OR-Tools** — Constraint programming and metaheuristic optimization
* **OSMnx** — Real-world street network retrieval
* **NetworkX** — Graph traversal and shortest path computation
* **Folium** — Interactive geospatial visualization
* **NumPy** — Travel-time matrix storage and manipulation
* **Pandas** — Customer and delivery data management

---
