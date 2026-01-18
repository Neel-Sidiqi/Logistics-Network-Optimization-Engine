# Nova Shilda
**Group members:** Arda Köylü, Esmanur Sevim, Neelab Sidiqi

## System Architecture and Modelling

### 1. Global Design Philosophy
**Design Pattern Chosen:** Modular Architecture (Separation of Concerns)

**Modelling Decision:**
Instead of a single monolithic script, the project is divided into four distinct modules based on functionality:
* **Data Layer (`structures.py`):** Handles loading and storing data.
* **Logic Layer (`algorithms.py`):** Performs calculations and optimisation.
* **Presentation Layer (`visualisation.py`):** Handles graphs and output.
* **Control Layer (`main.py`):** Orchestrates the workflow.

**Why this structure?**
* **Maintainability:** An error in the drawing code (`visualisation.py`) does not break the math code (`algorithms.py`).
* **Scalability:** New algorithms can be added without modifying how data is loaded.
* **Debuggability:** Logical errors are isolated from syntax errors in the UI.

### 2. Component Analysis

#### Module: `structures.py` (The Data Model)
* **Problem Addressed:** How to efficiently represent a complex physical network (hubs, drones, charging stations, coordinates) in computer memory so that it is easy to query and modify.
* **Modeling Decisions:**
    * **Object-Oriented Wrapper:** A custom class `DroneNetwork` was created to "wrap" the raw graph data.
        * *Why?* It encapsulates complex logic (like loading JSONs or validating nodes) inside the object, keeping the main code clean.
    * **Graph Library:** NetworkX was chosen as the underlying engine.
        * *Why?* It is the industry standard for Python graph theory. It handles adjacency lists and neighbour lookups in O(1) time, which is far more efficient than writing custom node classes.
* **Data Structures Used:**
    * **Dictionaries:** Used for `nodes_data` to allow instant ID-based lookup (`network.nodes_data['D1']`).
    * **Adjacency List (via NetworkX):** Stores connections. This is preferred over Adjacency Matrices for sparse logistics networks to save memory.

#### Module: `visualisation.py` (The Presentation Layer)
* **Problem Addressed:** How to translate abstract mathematical results (paths, flows, cuts) into human-readable visual formats for verification and reporting.
* **Modeling Decisions:**
    * **Decoupled Rendering:** The visualization functions accept a generic network object and result data, meaning they depend only on data structures, not on the algorithms that produced them.
    * **Dynamic Layouts:** The layout engine uses node (x, y) coordinates from the input JSON rather than random positioning, ensuring the map matches the physical reality of the drone network.
* **Library Decisions:**
    * **Matplotlib:** Chosen for its tight integration with NetworkX and ability to overlay complex annotations (arrows for directed edges, color-coding for restricted zones).

#### Module: `main.py` (The Controller)
* **Problem Addressed:** How to provide a user-friendly interface to execute specific tasks without requiring the user to understand the underlying Python code.
* **Modeling Decisions:**
    * **Command Line Interface (CLI):** The program is designed to be run from a terminal.
    * **Sequential Execution:** The main function acts as an Orchestrator. It:
        1. Initializes the `DroneNetwork`.
        2. Validates the data.
        3. Calls specific functions from `algorithms.py`.
        4. Passes the results to `visualisation.py`.
    * **Error Handling:** It includes top-level try-except blocks to catch missing files or bad inputs.

#### Module: `algorithms.py` (The Logic Layer)
* **Role & Responsibility:** This module serves as the computational engine of the application. It contains the stateless implementations of graph theory algorithms required for logistics optimization.
* **Design Principle (Stateless Functions):** Functions in this module are designed to be "pure." They accept the network state as input, perform calculations (like finding a path or calculating flow), and return the result without permanently altering the global network topology (unless temporary modifications are explicitly required and reverted, as in Task F3).
* **Detailed Algorithmic Documentation:** For a comprehensive breakdown of the specific algorithms (BFS, Dijkstra, Edmonds-Karp), including complexity analysis, data structures, and mathematical modeling decisions, please refer to the Algorithmic Modeling Report below.

---

# Algorithmic Modelling Report

## Task F1: Reachability Analysis
* **Type of Problem Addressed:** Network Connectivity Verification. The objective is to verify that a path exists from the central HUB to every single node marked as a "Delivery Point." This ensures that no customer is isolated due to one-way streets or disconnected islands in the graph.
* **Modeling Decisions:**
    * **Source and Targets:** The algorithm dynamically identifies the start node (`type='hub'`) and the target set (all nodes where `type='delivery'`).
    * **Traversal Logic:** The traversal explores the graph layer-by-layer. If the set of visited nodes at the end does not contain all target nodes, the network is flagged as invalid.
* **Algorithm Chosen & Justification:** Breadth-First Search (BFS).
    * *Why?* BFS is the standard algorithm for unweighted reachability. It is optimal for answering "is there a path?" without the computational overhead of calculating edge weights (energy/distance).
    * *Justification:* Since we are only checking if the node is available, BFS is the better way compared to Dijkstra in terms of time and cost.
* **Data Structures Used:**
    * **`collections.deque`:** Used for the queue. Standard Python lists are inefficient for removing items from the front (O(N)), whereas deque is optimized for O(1) pops, ensuring the algorithm runs efficiently even on large graphs.
    * **Set (`visited`):** Used to track visited nodes. Sets allow O(1) average time complexity for checking if a node has already been processed, preventing infinite loops in cyclic graphs.
* **Complexity Analysis:**
    * **Time Complexity:** O(V + E) (Where V is vertices, E is edges).

## Task F2: Optimal Route Planning
* **Type of Problem Addressed:** Single-Source Shortest Path (SSSP). The goal is to find the most energy-efficient path between a specific start node (HUB) and a specific destination, minimizing the total energy cost rather than just distance.
* **Modeling Decisions:**
    * **Weighted Directed Graph:** The edges are weighted by the 'energy' attribute rather than physical distance. This accounts for scenarios where a shorter route might be windier (higher energy cost) or uphill.
    * **Battery Constraints:** The model includes an optional check to compare the total path cost against the drone's `battery_capacity` to determine feasibility.
* **Algorithm Chosen & Justification:** Dijkstra's Algorithm.
    * *Why?* Dijkstra is the industry standard for finding shortest paths in graphs with non-negative edge weights.
    * *Justification:* Unlike BFS, which assumes all edges cost the same; Dijkstra respects the variable energy costs of different routes. It guarantees minimal energy consumption.
* **Data Structures Used:**
    * **Priority Queue (Min-Heap):** Internally used by the `networkx.shortest_path` function. It allows the algorithm to always expand the "cheapest" known path next, which is central to Dijkstra's efficiency.
    * **Dictionary:** Used to map nodes to their current known shortest distance during calculation.
* **Complexity Analysis:**
    * **Time Complexity:** O(E * log V).

## Core Engine for F3 and F4: `_run_edmonds_karp_core`
* **Type of Problem Addressed:** Maximum Flow. Determining the maximum amount of flow (drones) that can be sent from a specific Source node to a specific Sink node in a directed graph, subject to edge capacity limits.
* **Modeling Decisions:**
    * **Graph Representation:** The network is modeled as a Directed Graph G = (V, E).
    * **Residual Graph:** A secondary graph structure (residual) is explicitly created to track available capacity (Cf) on forward edges and "cancellable flow" on reverse edges.
    * **Constraint Handling:** Edges with the property `restricted=True` are modeled as having 0 capacity (walls) during the initialization phase, effectively removing them from the calculation.
* **Algorithm Chosen & Justification:** Edmonds-Karp Algorithm.
    * *Why?* This is a specific implementation of the Ford-Fulkerson method that mandates the use of Breadth-First Search (BFS) to find augmenting paths.
    * *Justification:* Unlike generic Ford-Fulkerson (which can use DFS), Edmonds-Karp guarantees finding the shortest augmenting path (fewest edges). This prevents the algorithm from selecting inefficient paths or entering infinite loops, ensuring polynomial time convergence (O(V * E^2)).
* **Data Structures Used:**
    * **Nested Dictionary (`residual`):** `residual[u][v]` stores the integer capacity. Used for O(1) lookup speed when checking edge limits.
    * **`collections.deque`:** Used for the BFS queue.
    * **Dictionary (`parent`):** Stores the predecessor of each node during BFS, allowing the algorithm to reconstruct the path from Sink back to Source.
* **Alternative Approaches Considered:**
    * **Dinic's Algorithm:** Faster (O(V^2 * E)) for very dense graphs.
    * *Why Rejected:* Significantly more complex to implement. Given the sparse nature of logistics networks, the performance gain would be negligible.
* **Complexity Analysis:**
    * **Time Complexity:** O(V * E^2).

## Task F3: Delivery Capacity (Max Flow)
* **Type of Problem Addressed:** Multi-Sink Maximum Flow. Calculate total simultaneous capacity from a single source (HUB) to a set of multiple destination nodes.
* **Modeling Decisions (The Super Sink):**
    * **Graph Transformation:** A Virtual Node strategy was used to transform the "One-to-Many" problem into a standard "One-to-One" problem. A virtual node `URBAN_AREA_SINK` is added.
    * **Infinite Capacity Edges:** Virtual edges connect every real target node to the virtual sink with capacity "infinity".
    * *Logic:* By making the final connections infinite, we ensure they never act as bottlenecks.
* **Algorithm Chosen & Justification:** Wrapper for Edmonds-Karp. The function acts as a topology manager, temporarily modifying the graph structure, running the Core Engine, and then reverting the changes.
* **Alternative Approaches Considered:**
    * **Iterative Summation:** Running Max-Flow for D1, then D2, etc. separately.
    * *Why Rejected:* Mathematically flawed. It fails to account for shared resources (edges used by paths to both D1 and D2), leading to double-counting.
* **Complexity Analysis:**
    * **Time Complexity:** O(V * E^2).

## Task F4: Network Resilience (Min-Cut)
* **Type of Problem Addressed:** Minimum Cut / Bottleneck Identification. Identify the critical set of edges whose removal would completely disconnect the Source from the Targets.
* **Modeling Decisions:**
    * **Min-Cut Max-Flow Theorem:** The solution relies on the theorem that the "Min-Cut" partition is defined by the reachability in the residual graph after the max flow has been saturated.
    * **Graph Partitioning:** The problem is modeled as finding a partition of vertices into two sets: Set S (Reachable) and Set T (Unreachable).
* **Algorithm Chosen & Justification:** Residual Graph Analysis (Post-Flow BFS).
    * Run Edmonds-Karp to fully saturate flow.
    * Run BFS on the Residual Graph starting from the Source.
    * Identify edges crossing from Set S to Set T.
* **Data Structures Used:**
    * **Set (`reachable_from_hub`):** Stores the S partition.
    * **List (`critical_corridors`):** Stores the pairs of nodes (u, v) representing the bottleneck edges.
* **Alternative Approaches Considered:**
    * **Brute Force Removal:** Iterating through every edge, removing it, and re-running Max Flow.
    * *Why Rejected:* Extremely inefficient (O(V * E^3)). The Min-Cut approach requires only one run.
* **Complexity Analysis:**
    * **Time Complexity:** O(V * E^2).

## Task F6: Communication Infrastructure
* **Function:** `calculate_communication_network(network)`
* **Problem Type:** Minimum Spanning Tree (MST).
* **Modeling Decisions:**
    * **Undirected, Complete Graph:** Implicitly, every station can potentially connect to every other station via radio.
    * **Weights:** Euclidean distance (sqrt(delta_x^2 + delta_y^2)) representing wire/signal cost.
    * **Goal:** Connect all V nodes with exactly V-1 edges minimizing total weight.
* **Algorithm Chosen:** Prim's Algorithm.
    * *Why:* Prim's algorithm is intuitive for "infrastructure rollout" scenarios (start at the Hub, connect the nearest station, then the next nearest).
* **Data Structures Used:**
    * **Set:** Tracks visited nodes.
    * **Nested Loops:** The current implementation iterates through all visited nodes and compares them against all unvisited nodes to find the minimum edge.
* **Alternatives Considered:**
    * **Kruskal's Algorithm:** Better for sparse graphs, but since we are calculating distances between all pairs (dense context), Prim's is very effective.
* **Complexity Analysis:**
    * **Time Complexity:** O(V^2).
    * **Optimization Note:** Using a Min-Heap (Priority Queue) would reduce time complexity to O(E * log V), preferred for very large datasets (V > 1000).