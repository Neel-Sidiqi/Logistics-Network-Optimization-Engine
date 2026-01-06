import networkx as nx
import collections
import random
import matplotlib.pyplot as plt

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
def calculate_max_capacity(network, target_nodes):
    """
    Calculates Max Flow to an 'Urban Area' (simultaneous delivery to multiple points).
    
    Args:
        network: The drone network.
        target_nodes: A single string "D1" OR a list ["D1", "D2"].
    """
    # 1. Handle Input (Force everything into a list)
    if isinstance(target_nodes, str):
        target_nodes = [target_nodes]

    source = next((n for n, d in network.nodes_data.items() if d['type'] == 'hub'), None)
    if not source: return 0
    
    # Validation: Only keep nodes that actually exist in the graph
    valid_targets = [t for t in target_nodes if t in network.graph]
    if not valid_targets:
        return 0

    print(f"--- F3: Max Capacity to Urban Area {valid_targets} ---")

    # 2. Add the Virtual "Super Sink"
    super_sink = "SUPER_SINK_TEMP"
    network.graph.add_node(super_sink)

    # 3. Connect targets to Super Sink with INFINITE capacity
    # This ensures the bottleneck is always the real roads, not these fake lines.
    for node in valid_targets:
        network.graph.add_edge(node, super_sink, capacity=float('inf'))

    # 4. Run the Engine (Hub -> Super Sink)
    # The engine distributes flow optimally across all targets automatically.
    flow_val, _ = _run_edmonds_karp_core(network, source, super_sink)

    # 5. Cleanup (Important! Remove the fake node so we don't break the map for later)
    network.graph.remove_node(super_sink)

    print(f"📊 Max Simultaneous Drones to Area: {flow_val}")
    return flow_val


# ==========================================
# TASK F4: NETWORK RESILIENCE (General Case)
# ==========================================
def analyze_resilience(network, target_nodes):
    """
    Identifies the minimum set of corridors that, if removed, 
    disconnect the Hub from the ENTIRE Urban Area.
    """
    if isinstance(target_nodes, str):
        target_nodes = [target_nodes]

    source = next((n for n, d in network.nodes_data.items() if d['type'] == 'hub'), None)
    if not source: return []
    
    valid_targets = [t for t in target_nodes if t in network.graph]
    if not valid_targets: return []

    print(f"--- F4: Resilience Analysis for Area {valid_targets} ---")

    # 1. Add Virtual Super Sink
    super_sink = "SUPER_SINK_TEMP"
    network.graph.add_node(super_sink)
    for node in valid_targets:
        network.graph.add_edge(node, super_sink, capacity=float('inf'))

    # 2. Run Engine to get the Residual Graph
    _, residual = _run_edmonds_karp_core(network, source, super_sink)

    # 3. Find the Cut (BFS on Residual Graph)
    reachable = set()
    queue = collections.deque([source])
    reachable.add(source)
    
    while queue:
        u = queue.popleft()
        for v, cap in residual[u].items():
            if cap > 0 and v not in reachable:
                reachable.add(v)
                queue.append(v)

    # 4. Identify Critical Edges
    # We must IGNORE any edge touching our fake "SUPER_SINK"
    critical_edges = []
    for u in network.graph.nodes():
        if u == super_sink: continue # Skip fake node
        
        if u in reachable:
            for v in network.graph.neighbors(u):
                if v == super_sink: continue # Skip fake edge
                
                # If u is reachable, but v is NOT, the edge (u,v) is broken/full
                if v not in reachable:
                    critical_edges.append((u, v))

    # 5. Cleanup
    network.graph.remove_node(super_sink)

    print(f"🛑 Critical Bottlenecks for Area: {critical_edges}")
    return critical_edges