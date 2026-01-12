from structures import DroneNetwork
import algorithms
import visualisation

def main():
    # ---------------------------------------------------------
    # SETUP & LOADING
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print("INITIALIZATION")
    print("="*60)
    
    print("Loading network data...")
    net = DroneNetwork()
    net.load_from_json('drone_testdata_1.json')


    # ---------------------------------------------------------
    # TASK F1: REACHABILITY
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print("TASK F1: REACHABILITY ANALYSIS")
    print("="*60)
    
    # Checks if the Hub can reach every single Delivery Point
    algorithms.check_reachability(net)


    # ---------------------------------------------------------
    # TASK F2: OPTIMAL ROUTE
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print("TASK F2: OPTIMAL ROUTE PLANNING")
    print("="*60)
    
    target_f2 = "D3"
    print(f"Calculating path from HUB to {target_f2}...")
    
    path, cost = algorithms.get_optimal_route(net, "HUB", target_f2)
    
    if path:
        print(f"Route found with total cost: {cost}")
        visualisation.visualize_network(
            net, 
            path=path, 
            title=f"Task F2: Optimal Route to {target_f2} (Cost {cost})"
        )
    else:
        print("Result: No route found.")


    # ---------------------------------------------------------
    # TASK F3: MAX CAPACITY
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print("TASK F3: DELIVERY CAPACITY ANALYSIS")
    print("="*60)

    # Case A: Single Node
    single_target = "D3"
    print(f"\n--- TEST A: Single Destination ({single_target}) ---")
    algorithms.calculate_max_capacity(net, single_target)
    print(algorithms.calculate_max_capacity(net, single_target))
    # Case B: Urban Area
    urban_area = ["D1", "D2", "D3"]
    print(f"\n--- TEST B: Urban Area ({', '.join(urban_area)}) ---")
    algorithms.calculate_max_capacity(net, urban_area)
    print(    algorithms.calculate_max_capacity(net, urban_area))
    # ---------------------------------------------------------
    # TASK F4: RESILIENCE
    # ---------------------------------------------------------
    print("\n" + "="*60)
    print("TASK F4: NETWORK RESILIENCE ANALYSIS")
    print("="*60)

    # Case A: Single Node
    print(f"\n--- TEST A: Bottlenecks for Single Node ({single_target}) ---")
    single_cuts = algorithms.analyze_resilience(net, single_target)
    
    if single_cuts:
        visualisation.visualize_network(
            net, 
            critical_edges=single_cuts, 
            title=f"Task F4: Bottlenecks for {single_target}"
        )

    # Case B: Urban Area
    print(f"\n--- TEST B: Bottlenecks for Urban Area ({', '.join(urban_area)}) ---")
    area_cuts = algorithms.analyze_resilience(net, urban_area)
    
    if area_cuts:
        visualisation.visualize_network(
            net, 
            critical_edges=area_cuts, 
            title=f"Task F4: Bottlenecks for Area {urban_area}"
        )
    
    

    # F6: Communication Infrastructure
    mst_graph, wire_cost = algorithms.calculate_communication_network(net)

    print("\n" + "="*60)
    print("EXECUTION COMPLETE")
    print("="*60 + "\n")

if __name__ == "__main__":
    main()