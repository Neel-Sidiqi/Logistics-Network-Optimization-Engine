import networkx as nx
import collections
import random
import matplotlib.pyplot as plt
import math
# ==========================================
# TASK F1: REACHABILITY (BFS)
# ==========================================
def check_reachability(network):
    """
    Checks if all Delivery points in the network are reachable from the HUB.

    This function implements a Breadth-First Search (BFS) starting from the 
    node identified as 'hub'. It verifies if the set of visited nodes includes 
    all nodes identified as 'delivery'.

    Args:
        network (DroneNetwork): The network object containing the graph and node data.

    Returns:
        bool: True if all delivery points are reachable, False otherwise.
    """
    # 1. Find the Hub and Delivery targets
    start_node = None
    targets = set()
    
    for node_id, data in network.nodes_data.items():
        if data['type'] == 'hub':
            start_node = node_id
        elif data['type'] == 'delivery':
            targets.add(node_id)
            
    if not start_node:
        print("❌ ERROR: No Hub found!")
        return False

    # 2. Run BFS (The "Paint Bucket")
    print(f"--- F1: Checking Reachability from {start_node} ---")
    visited = set()
    queue = collections.deque([start_node])
    visited.add(start_node)
    
    while queue:
        current = queue.popleft()
        for neighbor in network.graph.neighbors(current):
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append(neighbor)
    
    # 3. Check results
    unreachable = targets - visited
    if not unreachable:
        print(f"✅ SUCCESS: All {len(targets)} delivery points are reachable.")
        return True
    else:
        print(f"❌ FAILURE: {len(unreachable)} points unreachable: {unreachable}")
        return False


# ==========================================
# TASK F2: EFFICIENT ROUTE (Dijkstra)
# ==========================================
def get_optimal_route(network, start, end, battery_capacity=None):
    """
    Calculates the most energy-efficient route between two nodes using Dijkstra's Algorithm.

    It computes the shortest path based on edge weights defined by 'energy'. 
    If a battery capacity is provided, it also checks if the route is feasible.

    Args:
        network (DroneNetwork): The network object containing the graph.
        start (str): The ID of the starting node.
        end (str): The ID of the destination node.
        battery_capacity (int, optional): The maximum energy capacity of the drone. Defaults to None.

    Returns:
        tuple: A tuple containing:
            - list: A list of node IDs representing the path (or None if no path found).
            - float: The total energy cost of the path.
    """
    if start not in network.graph or end not in network.graph:
        print(f"❌ Error: Start or End node not found.")
        return None, 0

    try:
        # Dijkstra is built into NetworkX. We tell it to use 'energy' as the cost.
        path = nx.shortest_path(network.graph, source=start, target=end, weight='energy')
        cost = nx.shortest_path_length(network.graph, source=start, target=end, weight='energy')
        
        print(f"✅ F2: Optimal Route {start} -> {end}: {path}")
        print(f"   Total Energy Cost: {cost}")
        
        if battery_capacity is not None:
            if cost > battery_capacity:
                print(f"   ⚠️ WARNING: Cost ({cost}) exceeds battery ({battery_capacity})!")
            else:
                print(f"   🔋 Battery OK: {battery_capacity - cost} remaining.")
        return path, cost
        
    except nx.NetworkXNoPath:
        print(f"❌ F2: No path found between {start} and {end}!")
        return None, float('inf')


# ==========================================
# THE EDMONDS-KARP ENGINE
# ==========================================

def _run_edmonds_karp_core(network, source, sink):
    """
    Docstring for _run_edmonds_karp_core
    This private helper function manually calculates the maximum flow from a source to a sink
    using Breadth-First Search (BFS) to find augmenting paths in the residual graph.
    It serves as the calculation engine for both Task F3 (Capacity) and Task F4 (Resilience).
    
    :param network: The network object containing the graph structure.
    :param source: The node ID where flow originates (the Hub).
    :param sink: The node ID where flow ends (the Target).

    Returns:
        tuple: A tuple containing:
            - int: The maximum flow value (total max drones).
            - dict: The 'residual graph' (a nested dictionary representing remaining capacity 
              on every edge after the network is fully saturated).
    """
  
    # 1. SETUP: INITIALIZE RESIDUAL GRAPH (The "Live Dashboard")
    # We create a blank dictionary to track available space on every pipe.
    residual = {node: {} for node in network.graph.nodes()}

    # Fill the dashboard with initial capacities from the map
    for current_node in network.graph.nodes():
        for neighbor in network.graph.neighbors(current_node):
            
            # Get raw data from the map
            edge_data = network.graph[current_node][neighbor]
            capacity = edge_data.get('capacity', 0)
            is_restricted = edge_data.get('restricted', False)

            # SAFETY CHECK: If road is restricted, treat it as a wall (0 capacity)
            if is_restricted:
                capacity = 0

            # 1. Set Forward Capacity (Space remaining)
            residual[current_node][neighbor] = capacity
            
            # 2. Set Reverse Capacity (Undo space)
            # If the reverse lane doesn't exist yet, create it with 0 capacity.
            if current_node not in residual[neighbor]:
                residual[neighbor][current_node] = 0

    max_flow = 0

    # 2. THE LOOP: FIND AUGMENTING PATHS
    while True:

        # PHASE A: RUN BFS 
        # We use a dictionary 'parent' to store the breadcrumbs (How did we get here?)
       
        parent = {node: None for node in network.graph.nodes()}
        
        # Start the Queue with the Source
        queue = collections.deque([source])
        path_found = False
        
        while queue:
            current_node = queue.popleft() # Get the node at the front of the line
            
            # Did we reach the destination?
            if current_node == sink:
                path_found = True
                break
            
            # Look at all neighbors of the current node
            for neighbor, available_capacity in residual[current_node].items():
                
                # RULE: Only visit if we haven't been there AND there is space in the pipe
                if parent[neighbor] is None and available_capacity > 0:
                    parent[neighbor] = current_node  # Leave a breadcrumb: "I came from current_node"
                    queue.append(neighbor)           # Add neighbor to the line
        
        # If the queue is empty and we never found the sink, the network is full. STOP.
        if not path_found:
            break 

        # --- PHASE B: CALCULATE BOTTLENECK (The Limit) ---
        # Trace the path backwards from Sink -> Source to find the smallest pipe
        path_flow = float('inf')
        current_node = sink
        
        while current_node != source:
            previous_node = parent[current_node] # Step back one hop using breadcrumbs
            
            # Check the capacity of the specific pipe between Previous -> Current
            available_capacity = residual[previous_node][current_node]
            
            # The flow is limited by the smallest pipe on the route
            path_flow = min(path_flow, available_capacity)
            
            current_node = previous_node # Move back to the next step

        # --- PHASE C: UPDATE RESIDUALS (The "Flow" & "Undo") ---
        # Walk backwards again to apply the changes to the dashboard
        max_flow += path_flow
        current_node = sink
        
        while current_node != source:
            previous_node = parent[current_node]
            
            # 1. Forward Direction: Decrease available space (Pipe is fuller)
            residual[previous_node][current_node] -= path_flow 
            
            # 2. Reverse Direction: Increase undo space (Receipt for returning flow)
            residual[current_node][previous_node] += path_flow 
            
            current_node = previous_node
            
    return max_flow, residual

# ==========================================
# TASK F3: DELIVERY CAPACITY (General Case)
# ==========================================
def calculate_max_capacity(network, delivery_nodes):
    """
    TASK F3 – Delivery Capacity (General Case)

    Calculates the maximum number of drones that can be delivered
    simultaneously from the HUB to an urban area.

    The urban area may consist of one or multiple delivery points.
    This is solved by converting the multi-target problem into a
    single-target max-flow problem using a virtual "super sink".

    Args:
        network (DroneNetwork):
            The drone network containing nodes and edges with capacities.
        delivery_nodes (str or list of str):
            One delivery node (e.g. "D1") or multiple delivery nodes
            (e.g. ["D1", "D2"]).

    Returns:
        int:
            Maximum number of drones that can be delivered at the same time.
    """

    # ---------------------------------------------------------
    # 1. Normalize input (always work with a list)
    # ---------------------------------------------------------
    # This allows us to treat single and multiple targets uniformly.
    if isinstance(delivery_nodes, str):
        delivery_nodes = [delivery_nodes]

    # ---------------------------------------------------------
    # 2. Find the HUB (source node)
    # ---------------------------------------------------------
    # The hub is the node where all drones start from.
    hub = next(
        (node for node, data in network.nodes_data.items()
         if data['type'] == 'hub'),
        None
    )

    # If no hub exists, no delivery is possible
    if hub is None:
        return 0

    # ---------------------------------------------------------
    # 3. Validate delivery nodes
    # ---------------------------------------------------------
    # Keep only delivery nodes that actually exist in the graph.
    delivery_nodes = [d for d in delivery_nodes if d in network.graph]

    # If none of the targets exist, return 0
    if not delivery_nodes:
        return 0

    # ---------------------------------------------------------
    # 4. Create a virtual "Super Sink" (Urban Area)
    # ---------------------------------------------------------
    # This fake node represents the entire urban area.
    # It allows us to convert a multi-sink problem into a single-sink problem.
    urban_area_sink = "URBAN_AREA_SINK"
    network.graph.add_node(urban_area_sink)

    # ---------------------------------------------------------
    # 5. Connect all delivery points to the Super Sink
    # ---------------------------------------------------------
    # We use infinite capacity so that these artificial edges
    # never become bottlenecks. Only real roads should limit flow.
    for delivery_node in delivery_nodes:
        network.graph.add_edge(
            delivery_node,
            urban_area_sink,
            capacity=float('inf')
        )

    # ---------------------------------------------------------
    # 6. Run Edmonds–Karp (Hub → Urban Area)
    # ---------------------------------------------------------
    # The algorithm automatically distributes flow optimally
    # across all delivery nodes.
    max_capacity, _ = _run_edmonds_karp_core(
        network,
        hub,
        urban_area_sink
    )

    # ---------------------------------------------------------
    # 7. Cleanup
    # ---------------------------------------------------------
    # Remove the temporary super sink so the original network
    # is not modified for future tasks.
    network.graph.remove_node(urban_area_sink)

    return max_capacity



# ==========================================
# TASK F4: NETWORK RESILIENCE (General Case)
# ==========================================
def analyze_resilience(network, delivery_nodes):
    """
    TASK F4 – Network Resilience (General Case)

    Identifies the critical corridors (edges) whose removal would
    disconnect the HUB from the entire urban delivery area.

    The urban area may consist of one or multiple delivery points.
    A virtual super sink is used to reduce the multi-target problem
    to a single-target problem.

    Args:
        network (DroneNetwork):
            The drone network containing nodes and corridors.
        delivery_nodes (str or list of str):
            One or more delivery nodes forming the urban area.

    Returns:
        list of tuple (u, v):
            List of critical corridors. Removing any of these
            disconnects the HUB from the urban area.
    """

    # ---------------------------------------------------------
    # 1. Normalize input (always use a list)
    # ---------------------------------------------------------
    if isinstance(delivery_nodes, str):
        delivery_nodes = [delivery_nodes]

    # ---------------------------------------------------------
    # 2. Find the HUB (source)
    # ---------------------------------------------------------
    hub = next(
        (node for node, data in network.nodes_data.items()
         if data['type'] == 'hub'),
        None
    )
    if hub is None:
        return []

    # ---------------------------------------------------------
    # 3. Validate delivery nodes
    # ---------------------------------------------------------
    delivery_nodes = [d for d in delivery_nodes if d in network.graph]
    if not delivery_nodes:
        return []

    # ---------------------------------------------------------
    # 4. Create a virtual "Urban Area Sink"
    # ---------------------------------------------------------
    urban_area_sink = "URBAN_AREA_SINK"
    network.graph.add_node(urban_area_sink)

    for d in delivery_nodes:
        network.graph.add_edge(d, urban_area_sink, capacity=float('inf'))

    # ---------------------------------------------------------
    # 5. Run Edmonds–Karp to get the residual graph
    # ---------------------------------------------------------
    # We do not care about the flow value here, only the residual network.
    _, residual = _run_edmonds_karp_core(
        network,
        hub,
        urban_area_sink
    )

    # ---------------------------------------------------------
    # 6. Find all nodes still reachable from the HUB
    # ---------------------------------------------------------
    # BFS on the residual graph using only edges with remaining capacity.
    reachable_from_hub = set([hub])
    queue = collections.deque([hub])

    while queue:
        current = queue.popleft()
        for neighbor, remaining_capacity in residual[current].items():
            if remaining_capacity > 0 and neighbor not in reachable_from_hub:
                reachable_from_hub.add(neighbor)
                queue.append(neighbor)

    # ---------------------------------------------------------
    # 7. Identify critical corridors (Minimum Cut)
    # ---------------------------------------------------------
    critical_corridors = []

    for u in network.graph.nodes():
        if u == urban_area_sink:
            continue  # Ignore fake node

        if u in reachable_from_hub:
            for v in network.graph.neighbors(u):
                if v == urban_area_sink:
                    continue  # Ignore fake edges

                # Edge crosses from reachable → unreachable
                if v not in reachable_from_hub:
                    critical_corridors.append((u, v))

    # ---------------------------------------------------------
    # 8. Cleanup
    # ---------------------------------------------------------
    network.graph.remove_node(urban_area_sink)

    return critical_corridors

# ==========================================
# TASK F6: COMMUNICATION INFRASTRUCTURE (Prim's MST)
# ==========================================
def calculate_communication_network(network):
    """
    Builds a minimum-cost radio communication network connecting all stations.

    This function uses Prim's Minimum Spanning Tree algorithm to connect every station
    (Hub, Delivery Points, Charging Stations, Relays) with radio links using the 
    minimum total wire length. It calculates Euclidean distances between stations
    based on their x,y coordinates.

    Args:
        network (DroneNetwork): The network object containing nodes with coordinate data.

    Returns:
        tuple: A tuple containing:
            - networkx.Graph: The MST graph with radio links as edges.
            - float: The total wire length required for the communication network.
    """
    print(f"--- F6: Building Communication Infrastructure (Prim's MST) ---")
    
    # Get all nodes that need communication
    nodes = list(network.graph.nodes())
    if len(nodes) < 2:
        print("❌ Error: Need at least 2 stations for communication network.")
        return nx.Graph(), 0
    
    # Calculate distance matrix using coordinates
    def euclidean_distance(u, v):
        """Calculate Euclidean distance between two nodes using their coordinates."""
        u_data = network.nodes_data[u]
        v_data = network.nodes_data[v]
        dx = u_data['x'] - v_data['x']
        dy = u_data['y'] - v_data['y']
        return math.sqrt(dx*dx + dy*dy)
    
    # Prim's Algorithm
    # Start with an arbitrary node
    mst_graph = nx.Graph()
    visited = set([nodes[0]])
    total_cost = 0
    
    # Add the starting node to MST
    mst_graph.add_node(nodes[0])
    
    print(f"🏗️ Starting MST construction from {nodes[0]}")
    
    # The Prim's Loop: Always pick the cheapest edge to an unvisited node
    while len(visited) < len(nodes):
        min_edge = None
        min_cost = float('inf')
        
        # Find the minimum weight edge from visited to unvisited nodes
        for u in visited:
            for v in nodes:
                if v not in visited:
                    distance = euclidean_distance(u, v)
                    if distance < min_cost:
                        min_cost = distance
                        min_edge = (u, v)
        
        # Add the cheapest edge to MST
        if min_edge:
            u, v = min_edge
            mst_graph.add_node(v)
            mst_graph.add_edge(u, v, weight=min_cost)
            visited.add(v)
            total_cost += min_cost
            print(f"   📡 Connected {u} -> {v} (wire length: {min_cost:.2f})")
    
    print(f"✅ Communication network complete!")
    print(f"   📊 Total wire length needed: {total_cost:.2f} units")
    print(f"   🔗 Radio links created: {mst_graph.number_of_edges()}")
    print(f"   📍 Stations connected: {mst_graph.number_of_nodes()}")
    
    return mst_graph, total_cost
