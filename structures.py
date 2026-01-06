import json
import networkx as nx

class DroneNetwork:
    """
    A class to represent the autonomous drone delivery network of Nova Schilda.

    Attributes:
        graph (nx.DiGraph): A directed graph where nodes represent locations (Hubs, Delivery Points)
                            and edges represent flight corridors. We use a DiGraph because flight
                            paths may have different costs or restrictions in different directions.
        nodes_data (dict): A dictionary mapping node IDs to their raw attribute data (type, coordinates, etc.).
    """

    def __init__(self):
        """
        Initializes an empty drone network.
        
        Creates a NetworkX Directed Graph (DiGraph) to store the network topology.
        """
        self.graph = nx.DiGraph() 
        self.nodes_data = {}      
        
    def load_from_json(self, filename):
        """
        Parses a JSON file to build the drone network graph.

        This method reads nodes and edges from the provided file. It handles:
        - Node creation with attributes (x, y coordinates, type).
        - Edge creation with weights (energy cost, capacity).
        - Logic for 'restricted' edges (Task B2: No-Fly Zones are skipped).
        - Bidirectional edge handling (creating return trips if specified).

        Args:
            filename (str): The path to the JSON file containing network data.
                            Must contain 'nodes' and 'edges' lists.

        Raises:
            FileNotFoundError: If the specified file does not exist.
            json.JSONDecodeError: If the file is not valid JSON.
        """
        try:
            with open(filename, 'r') as f:
                data = json.load(f)
        except FileNotFoundError:
            print(f"❌ Error: The file '{filename}' was not found.")
            return

        # Clear existing data to ensure a fresh start for this load
        self.graph.clear()
        self.nodes_data.clear()
        
        # 1. Load Nodes
        for node in data['nodes']:
            self.nodes_data[node['id']] = node
            # Add node to graph with position data for visualization
            self.graph.add_node(node['id'], pos=(node['x'], node['y']), type=node['type'])
            
        # 2. Load Edges
        for edge in data['edges']:
            # TASK B2 Logic: If an edge is marked 'restricted', it is a permanent No-Fly Zone.
            # We skip adding it to the graph entirely so no algorithm can use it.
            if edge.get('restricted', False):
                continue
                
            u, v = edge['from'], edge['to']
            
            # Robustness: Check for 'energy_cost' OR 'energy' to handle different JSON formats
            energy = edge.get('energy_cost', edge.get('energy', 0))
            
            # Add the forward edge
            self.graph.add_edge(u, v, energy=energy, capacity=edge['capacity'], distance=edge.get('distance', 1))
            
            # If the flight path is bidirectional, we must manually add the reverse edge
            # because DiGraph edges are strictly one-way.
            if edge.get('bidirectional', False):
                self.graph.add_edge(v, u, energy=energy, capacity=edge['capacity'], distance=edge.get('distance', 1))

        print(f"✅ Network loaded from {filename}: {self.graph.number_of_nodes()} nodes, {self.graph.number_of_edges()} edges.")
    
    def set_no_fly_zone(self, u, v):
        """
        Manually activates a No-Fly Zone between two specific nodes (Task B2).

        This effectively removes the flight corridor from the graph. Algorithms
        like Dijkstra or BFS will treat this path as non-existent.

        Args:
            u (str): The start node ID of the restricted corridor.
            v (str): The end node ID of the restricted corridor.
        """
        # Block the forward path
        if self.graph.has_edge(u, v):
            self.graph.remove_edge(u, v)
            print(f"🚫 No-Fly Zone Activated: Path {u} -> {v} removed.")
        else:
            print(f"⚠️ Warning: No path exists from {u} to {v} to block.")

        # Block the return path if it exists (assuming the storm/issue affects both directions)
        if self.graph.has_edge(v, u): 
            self.graph.remove_edge(v, u)
            print(f"🚫 No-Fly Zone Activated: Path {v} -> {u} removed.")

# test block for structures.py to make sure it reads the map properly
"""
if __name__ == "__main__":
    print(" Testing structures.py directly")
    net = DroneNetwork()
    net.load_from_json('drone_testdata_1.json')
    
    print("\n PEEKING INSIDE THE MEMORY:")
    
    # 1. Print the list of all nodes (Buildings)
    print("Nodes stored:", net.graph.nodes())
    
    # 2. Print the list of all edges (Roads)
    print("Edges stored:", net.graph.edges())
    
"""