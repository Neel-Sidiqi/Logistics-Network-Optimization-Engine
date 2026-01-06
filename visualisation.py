import networkx as nx
import matplotlib.pyplot as plt

def visualize_network(network, path=None, critical_edges=None, charging_stations=None, title="Drone Network"):
    """
    A "Swiss Army Knife" visualizer.
    It draws the base map and overlays any specific results you want to see.
    
    Args:
        network: Your DroneNetwork object.
        path: (List) A list of nodes from Task F2 (Dijkstra).
        critical_edges: (List) A list of edge tuples from Task F4 (Resilience).
        charging_stations: (List) A list of node IDs from Task F5 (Placement).
        title: (Str) The title of the chart.
    """
    plt.figure(figsize=(12, 10))
    
    # 1. Get positions (x,y coordinates)
    # If your JSON didn't have coordinates, this would crash. 
    # But structures.py ensures they are loaded.
    pos = nx.get_node_attributes(network.graph, 'pos')
    
    # 2. Draw the Base Network (The "Background")
    # Draw Nodes
    colors = []
    for n in network.graph.nodes():
        node_type = network.nodes_data.get(n, {}).get('type', 'unknown')
        if node_type == 'hub':
            colors.append('#FFD700') # Gold for Hub
        elif node_type == 'delivery':
            colors.append('#ADD8E6') # Light Blue for Delivery
        else:
            colors.append('#D3D3D3') # Grey for others (charging, etc.)
            
    nx.draw_networkx_nodes(network.graph, pos, node_color=colors, node_size=700, edgecolors='black')
    
    # Draw Edges (Roads)
    nx.draw_networkx_edges(network.graph, pos, edge_color='gray', arrows=True, width=1, arrowstyle='-|>', arrowsize=15)
    
    # Draw Labels (Names)
    nx.draw_networkx_labels(network.graph, pos, font_size=10, font_family="sans-serif")
    
    # Draw Edge Weights (Energy Cost) - Optional, can get messy
    #edge_labels = nx.get_edge_attributes(network.graph, 'energy')
    edge_labels = {}
    for u, v, data in network.graph.edges(data=True):
        energy = data.get('energy', '')
        capacity = data.get('capacity', '')
        edge_labels[(u, v)] = f"E:{energy} | C:{capacity}"


    # Only draw labels if the map isn't too huge (heuristic)
    if len(network.graph.edges()) < 50:
        nx.draw_networkx_edge_labels(network.graph, pos, edge_labels=edge_labels, font_size=8)

    # --- LAYER 1: HIGHLIGHT ROUTE (Task F2) ---
    if path:
        # Convert list of nodes [A, B, C] into list of edges [(A,B), (B,C)]
        path_edges = list(zip(path, path[1:]))
        nx.draw_networkx_edges(network.graph, pos, edgelist=path_edges, edge_color='green', width=4)
        nx.draw_networkx_nodes(network.graph, pos, nodelist=path, node_color='lightgreen', node_size=800)

    # --- LAYER 2: HIGHLIGHT BOTTLENECKS (Task F4) ---
    if critical_edges:
        nx.draw_networkx_edges(network.graph, pos, edgelist=critical_edges, edge_color='red', width=5)
        
    # --- LAYER 3: HIGHLIGHT CHARGERS (Task F5) ---
    if charging_stations:
        nx.draw_networkx_nodes(network.graph, pos, nodelist=charging_stations, node_color='orange', node_shape='*', node_size=1000, label="New Charger")

    plt.title(title, fontsize=15)
    plt.axis('off') # Hide the axis ruler
    plt.tight_layout()
    plt.show()

def visualize_mst(mst_graph):
    """
    Specific visualizer for Task F6 (Radio Network).
    Since MST uses different edges (radio links) than the flight map, 
    it needs its own simple function.
    """
    plt.figure(figsize=(10, 8))
    pos = nx.spring_layout(mst_graph) # MST often doesn't have x,y, so we auto-calculate layout
    
    nx.draw(mst_graph, pos, with_labels=True, node_color='violet', node_size=800, edge_color='purple', width=2, style='dashed')
    
    labels = nx.get_edge_attributes(mst_graph, 'weight')
    nx.draw_networkx_edge_labels(mst_graph, pos, edge_labels={k: f"{v:.1f}" for k,v in labels.items()})
    
    plt.title("Task F6: Communication Network (Minimum Spanning Tree)")
    plt.show()