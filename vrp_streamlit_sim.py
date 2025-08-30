import streamlit as st
import random
import time
from datetime import datetime, timedelta
from geopy.distance import geodesic
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
import pandas as pd

# ------------------- STREAMLIT SIDEBAR CONFIG ------------------- #
st.sidebar.header("⚙️ Simulation Parameters")

DEPOT_LOCATION = (
    st.sidebar.number_input("Depot Latitude", value=12.9716, format="%.5f"),
    st.sidebar.number_input("Depot Longitude", value=77.5946, format="%.5f")
)

NUM_VEHICLES = st.sidebar.slider("Number of Vehicles", 1, 10, 3)
MAX_TRIPS = st.sidebar.slider("Max Trips per Vehicle", 1, 5, 3)
VEHICLE_SPEED_KMPH = st.sidebar.slider("Vehicle Speed (km/h)", 10, 5000, 3000)
SIMULATION_SPEED = st.sidebar.slider("Simulation Speed (seconds/tick)", 1, 10, 1)
MAX_ORDERS_PER_VEHICLE = st.sidebar.slider("Max Orders per Vehicle", 1, 10, 3)

VOL_RANGE = st.sidebar.slider("Order Volume Range", 5, 100, (10, 30))
WEIGHT_RANGE = st.sidebar.slider("Order Weight Range", 1, 100, (5, 20))

PRIORITY1_WAIT = st.sidebar.slider("Priority 1 Wait Time (min)", 5, 120, 30)
PRIORITY2_WAIT = st.sidebar.slider("Priority 2 Wait Time (min)", 10, 180, 60)

# ------------------- STATE ------------------- #
if "orders" not in st.session_state:
    st.session_state.orders = []
if "vehicles" not in st.session_state:
    st.session_state.vehicles = [
        {"id": f"V{i+1}", "max_vol": 100, "max_weight": 200,
         "available_at": datetime.now(), "trip_count": 0}
        for i in range(NUM_VEHICLES)
    ]
if "out_for_delivery" not in st.session_state:
    st.session_state.out_for_delivery = []
if "delivery_log" not in st.session_state:
    st.session_state.delivery_log = []

# ------------------- HELPERS ------------------- #
def travel_time_km(loc1, loc2):
    distance_km = geodesic(loc1, loc2).km
    return (distance_km / VEHICLE_SPEED_KMPH) * 60  # in minutes


def generate_random_order(i):
    lat = round(random.uniform(12.95, 12.99), 5)
    lon = round(random.uniform(77.55, 77.65), 5)
    priority = random.choice([1, 2])
    wait_time = PRIORITY1_WAIT if priority == 1 else PRIORITY2_WAIT
    return {
        "id": f"O{i}",
        "location": (lat, lon),
        "volume": random.randint(*VOL_RANGE),
        "weight": random.randint(*WEIGHT_RANGE),
        "priority": priority,
        "wait_time": wait_time,
        "arrival_time": datetime.now()
    }

# ------------------- VRP SOLVER ------------------- #
def assign_orders(orders, vehicles):
    if not orders or not vehicles:
        return []

    all_locations = [DEPOT_LOCATION] + [order["location"] for order in orders]
    distance_matrix = [
        [int(geodesic(loc1, loc2).km * 1000) for loc2 in all_locations]
        for loc1 in all_locations
    ]

    volumes = [order["volume"] for order in orders]
    weights = [order["weight"] for order in orders]

    manager = pywrapcp.RoutingIndexManager(len(distance_matrix), len(vehicles), 0)
    routing = pywrapcp.RoutingModel(manager)

    def distance_callback(from_index, to_index):
        return distance_matrix[manager.IndexToNode(from_index)][manager.IndexToNode(to_index)]

    transit_callback_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    # Order count dimension
    def demand_callback(from_index):
        from_node = manager.IndexToNode(from_index)
        return 0 if from_node == 0 else 1

    demand_callback_index = routing.RegisterUnaryTransitCallback(demand_callback)
    routing.AddDimensionWithVehicleCapacity(
        demand_callback_index,
        0,
        [MAX_ORDERS_PER_VEHICLE] * len(vehicles),
        True,
        "OrderCount"
    )

    # Volume
    def volume_callback(from_index):
        node = manager.IndexToNode(from_index)
        return 0 if node == 0 else volumes[node - 1]

    volume_callback_index = routing.RegisterUnaryTransitCallback(volume_callback)
    routing.AddDimensionWithVehicleCapacity(
        volume_callback_index,
        0,
        [v["max_vol"] for v in vehicles],
        True,
        'Volume'
    )

    # Weight
    def weight_callback(from_index):
        node = manager.IndexToNode(from_index)
        return 0 if node == 0 else weights[node - 1]

    weight_callback_index = routing.RegisterUnaryTransitCallback(weight_callback)
    routing.AddDimensionWithVehicleCapacity(
        weight_callback_index,
        0,
        [v["max_weight"] for v in vehicles],
        True,
        'Weight'
    )

    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    search_parameters.time_limit.seconds = 2

    solution = routing.SolveWithParameters(search_parameters)

    assignments = []
    if solution:
        for v_id in range(len(vehicles)):
            index = routing.Start(v_id)
            route = []
            while not routing.IsEnd(index):
                node_index = manager.IndexToNode(index)
                if node_index != 0:
                    order = orders[node_index - 1]
                    route.append(order)
                index = solution.Value(routing.NextVar(index))
            if route:
                assignments.append((vehicles[v_id], route))
    return assignments

# ------------------- SIMULATION ------------------- #
def run_simulation_step():
    # Add a new random order each step
    new_order = generate_random_order(len(st.session_state.orders))
    st.session_state.orders.append(new_order)

    # Filter available vehicles
    available = [v for v in st.session_state.vehicles if v["available_at"] <= datetime.now() and v["trip_count"] < MAX_TRIPS]

    if st.session_state.orders and available:
        assignments = assign_orders(st.session_state.orders, available)
        for v, orders_assigned in assignments:
            # Calculate route time
            route_locations = [DEPOT_LOCATION] + [o["location"] for o in orders_assigned] + [DEPOT_LOCATION]
            total_route_minutes = sum(travel_time_km(route_locations[i], route_locations[i+1]) for i in range(len(route_locations)-1))
            return_time = datetime.now() + timedelta(minutes=total_route_minutes)

            v["available_at"] = return_time
            v["trip_count"] += 1

            st.session_state.out_for_delivery.append({
                "vehicle": v["id"],
                "orders": [o["id"] for o in orders_assigned],
                "return_at": return_time
            })

            for o in orders_assigned:
                st.session_state.delivery_log.append({
                    "order_id": o["id"],
                    "vehicle_id": v["id"],
                    "delivered_at": datetime.now().strftime('%H:%M:%S')
                })

            # Remove assigned orders
            st.session_state.orders = [o for o in st.session_state.orders if o not in orders_assigned]

# ------------------- STREAMLIT UI ------------------- #
st.title("🚚 Dynamic Vehicle Routing Simulation")

col1, col2 = st.columns(2)
if col1.button("▶ Start Simulation"):
    st.session_state.running = True
if col2.button("⏹ Stop Simulation"):
    st.session_state.running = False

# Auto-run simulation
if st.session_state.get("running", False):
    run_simulation_step()
    time.sleep(SIMULATION_SPEED)
    st.experimental_rerun()

# Show Orders
if st.session_state.orders:
    df_orders = pd.DataFrame([
        {"Order": o["id"], "Priority": o["priority"], "Wait (min)": o["wait_time"],
         "Volume": o["volume"], "Weight": o["weight"], "Lat": o["location"][0], "Lon": o["location"][1]}
        for o in st.session_state.orders
    ])
    st.subheader("📦 Pending Orders")
    st.dataframe(df_orders, use_container_width=True)
    st.map(df_orders[["Lat", "Lon"]])

# Show Vehicles
if st.session_state.vehicles:
    df_veh = pd.DataFrame([
        {"Vehicle": v["id"], "Trips": v["trip_count"], "Available At": v["available_at"].strftime('%H:%M:%S')}
        for v in st.session_state.vehicles
    ])
    st.subheader("🚛 Vehicle Status")
    st.dataframe(df_veh, use_container_width=True)

# Delivery Log
if st.session_state.delivery_log:
    df_log = pd.DataFrame(st.session_state.delivery_log)
    st.subheader("✅ Delivery Log")
    st.dataframe(df_log, use_container_width=True)
