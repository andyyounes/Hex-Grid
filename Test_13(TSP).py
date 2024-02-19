import numpy as np
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import Circle
from scipy.spatial import distance_matrix
from scipy.optimize import linear_sum_assignment

# Function to rotate points
def rotate_points(x, y, angle):
    rotated_x = x * np.cos(angle) - y * np.sin(angle)
    rotated_y = x * np.sin(angle) + y * np.cos(angle)
    return rotated_x, rotated_y

# Definitions
radius = 2
hexagon_twist_angle = 60
grid_twist_angle = 60
gap_factor = 0.999
translation_step = 0.5
rotation_steps = np.linspace(0, 2 * np.pi, 100)
population_size = 50
generations = 50
max_waypoints_inside_1 = 0
max_waypoints_inside_2 = 0

# Define the center and radius of the no-go zones
no_go_zone1_center = (0, 0)
no_go_zone2_center = (15, 0)
no_go_zone_radius = 5

# Function to initialize the population
def initialize_population(population_size):
    population = []
    for _ in range(population_size):
        individual = {
            'translation_x': np.random.uniform(-translation_step, translation_step),
            'translation_y': np.random.uniform(-translation_step, translation_step),
            'rotation_angle': np.random.uniform(0, 2 * np.pi)
        }
        population.append(individual)
    return population

# Function for crossover (blend crossover)
def crossover(parent1, parent2):
    alpha = 0.5
    child = {
        'translation_x': alpha * parent1['translation_x'] + (1 - alpha) * parent2['translation_x'],
        'translation_y': alpha * parent1['translation_y'] + (1 - alpha) * parent2['translation_y'],
        'rotation_angle': alpha * parent1['rotation_angle'] + (1 - alpha) * parent2['rotation_angle']
    }
    return child

# Function to analyze the grid and find the optimal placement for both fences
def analyze_grid(grid_center_x, grid_center_y, custom_fence_path_1, custom_fence_path_2, no_go_zones):
    max_waypoints_inside_1 = 0
    max_waypoints_inside_2 = 0
    optimal_placement_1 = None
    optimal_placement_2 = None
    current_waypoints_inside_1 = 0
    current_waypoints_inside_2 = 0

    for i in range(len(grid_center_x)):
        x = grid_center_x[i]
        y = grid_center_y[i]

        # Exclude waypoints inside no-go zones
        if any(zone.contains_point((x, y)) for zone in no_go_zones):
            continue

        if custom_fence_path_1.contains_point((x, y)):
            current_waypoints_inside_1 += 1

        if custom_fence_path_2.contains_point((x, y)):
            current_waypoints_inside_2 += 1

        if current_waypoints_inside_1 > max_waypoints_inside_1:
            max_waypoints_inside_1 = current_waypoints_inside_1
            optimal_placement_1 = x, y

        if current_waypoints_inside_2 > max_waypoints_inside_2:
            max_waypoints_inside_2 = current_waypoints_inside_2
            optimal_placement_2 = x, y

    return (optimal_placement_1, max_waypoints_inside_1, current_waypoints_inside_1), (optimal_placement_2, max_waypoints_inside_2, current_waypoints_inside_2)

# Function to calculate the total distance for a given order of waypoints
def calculate_total_distance(order, waypoints_x, waypoints_y):
    total_distance = 0
    for i in range(len(order) - 1):
        distance = np.sqrt((waypoints_x[order[i]] - waypoints_x[order[i + 1]])**2 +
                           (waypoints_y[order[i]] - waypoints_y[order[i + 1]])**2)
        total_distance += distance
    return total_distance

def solve_tsp_nearest_neighbor(waypoints_x, waypoints_y):
    num_waypoints = len(waypoints_x)

    # Create a set of unvisited waypoints
    unvisited = set(range(num_waypoints))

    # Initialize the order of waypoints
    waypoints_order = []

    # Start from the first waypoint (you can choose a random one if you prefer)
    current_waypoint = list(unvisited)[0]
    unvisited.remove(current_waypoint)

    # Build the TSP solution
    while unvisited:
        next_waypoint = find_nearest_neighbor(current_waypoint, unvisited, waypoints_x, waypoints_y)
        waypoints_order.append((current_waypoint, next_waypoint))
        current_waypoint = next_waypoint
        unvisited.remove(current_waypoint)

    return waypoints_order

def find_nearest_neighbor(current_waypoint, unvisited, waypoints_x, waypoints_y):
    """
    Find the nearest unvisited neighbor to the current waypoint.

    Parameters:
    - current_waypoint: Index of the current waypoint.
    - unvisited: Set of indices of unvisited waypoints.
    - waypoints_x: X-coordinates of waypoints.
    - waypoints_y: Y-coordinates of waypoints.

    Returns:
    - Index of the nearest unvisited neighbor.
    """
    current_x, current_y = waypoints_x[current_waypoint], waypoints_y[current_waypoint]

    # Find the index of the nearest neighbor
    nearest_neighbor = min(unvisited, key=lambda waypoint: distance_between_points(
        current_x, current_y, waypoints_x[waypoint], waypoints_y[waypoint]
    ))

    return nearest_neighbor

def distance_between_points(x1, y1, x2, y2):
    """
    Calculate the Euclidean distance between two points.

    Parameters:
    - x1, y1: Coordinates of the first point.
    - x2, y2: Coordinates of the second point.

    Returns:
    - Euclidean distance between the two points.
    """
    return np.sqrt((x1 - x2)*2 + (y1 - y2)*2)

# Function to visit all waypoints inside a given fence in a nearest-neighbor fashion
def visit_all_within_fence(fence_path, rotated_center_x, rotated_center_y):
    waypoints_inside_fence = fence_path.contains_points(np.column_stack((rotated_center_x, rotated_center_y)))

    # Extract waypoints inside the fence
    waypoints_x_fence = rotated_center_x[waypoints_inside_fence]
    waypoints_y_fence = rotated_center_y[waypoints_inside_fence]

    num_waypoints_fence = len(waypoints_x_fence)

    # Initialize the order of waypoints
    waypoints_order = []

    # Start from the first waypoint
    current_waypoint = 0

    # Build the nearest-neighbor TSP solution within the fence
    unvisited = set(range(num_waypoints_fence))
    unvisited.remove(current_waypoint)

    while unvisited:
        next_waypoint = find_nearest_neighbor(current_waypoint, unvisited, waypoints_x_fence, waypoints_y_fence)
        waypoints_order.append((current_waypoint, next_waypoint))
        current_waypoint = next_waypoint
        unvisited.remove(current_waypoint)

    # Plot the TSP solution within the fence
    tsp_order_indices = [waypoint[0] for waypoint in waypoints_order]
    plt.plot(waypoints_x_fence[tsp_order_indices].tolist() + [waypoints_x_fence[tsp_order_indices[0]]],
             waypoints_y_fence[tsp_order_indices].tolist() + [waypoints_y_fence[tsp_order_indices[0]]],
             'm-', linewidth=2, label='TSP Solution (Inside Fence)')

# Function to solve TSP between waypoints inside two fences
def solve_tsp_between_fences(rotated_center_x, rotated_center_y, fence_path_1, fence_path_2):
    waypoints_inside_fence_1 = fence_path_1.contains_points(np.column_stack((rotated_center_x, rotated_center_y)))
    waypoints_inside_fence_2 = fence_path_2.contains_points(np.column_stack((rotated_center_x, rotated_center_y)))

    waypoints_inside_both_fences = waypoints_inside_fence_1 | waypoints_inside_fence_2

    # Extract waypoints inside both fences
    waypoints_x_both_fences = rotated_center_x[waypoints_inside_both_fences]
    waypoints_y_both_fences = rotated_center_y[waypoints_inside_both_fences]

    num_waypoints_both_fences = len(waypoints_x_both_fences)

    # Initialize the order of waypoints
    waypoints_order = []

    # Start from the first waypoint
    current_waypoint = 0

    # Build the nearest-neighbor TSP solution between the two fences
    unvisited = set(range(num_waypoints_both_fences))
    unvisited.remove(current_waypoint)

    while unvisited:
        next_waypoint = find_nearest_neighbor(current_waypoint, unvisited, waypoints_x_both_fences, waypoints_y_both_fences)
        waypoints_order.append((current_waypoint, next_waypoint))
        current_waypoint = next_waypoint
        unvisited.remove(current_waypoint)

    # Plot the TSP solution between the two fences
    tsp_order_indices = [waypoint[0] for waypoint in waypoints_order]
    plt.plot(waypoints_x_both_fences[tsp_order_indices].tolist() + [waypoints_x_both_fences[tsp_order_indices[0]]],
             waypoints_y_both_fences[tsp_order_indices].tolist() + [waypoints_y_both_fences[tsp_order_indices[0]]],
             'm-', linewidth=2, label='TSP Solution (Fence 1 to Fence 2)')

# Convert angles to radians
hexagon_twist_angle_rad = np.deg2rad(hexagon_twist_angle)
grid_twist_angle_rad = np.deg2rad(grid_twist_angle)

# Generate honeycomb centers
center_x = []
center_y = []

range_val = 10
for i in range(-range_val, range_val + 1):
    for j in range(-range_val, range_val + 1):
        cx = (3 * radius * j) - (j) * 1.5 * radius
        cy = np.sqrt(3) * radius * i + (j % 2) * np.sqrt(3) * radius / 2

        center_x.append(cx)
        center_y.append(cy)

# Convert lists to NumPy arrays for element-wise operations
center_x = np.array(center_x)
center_y = np.array(center_y)

# Perform rotation transformations
rotated_center_x, rotated_center_y = rotate_points(center_x, center_y, hexagon_twist_angle_rad)

grid_center_x, grid_center_y = rotate_points(rotated_center_x, rotated_center_y, grid_twist_angle_rad)

# Generate twisted honeycomb grid
x = []
y = []

for i in range(len(grid_center_x)):
    t = np.linspace(0, 2 * np.pi, 7) + hexagon_twist_angle_rad
    x_cell = grid_center_x[i] + gap_factor * radius * np.cos(t + grid_twist_angle_rad)
    y_cell = grid_center_y[i] + gap_factor * radius * np.sin(t + grid_twist_angle_rad)

    x.extend(x_cell)
    y.extend(y_cell)

# Custom coordinates for the first non-geometric fence shape
custom_fence_1_x = [0, 5, 8, 10, 8, 5, 0, -5, -8, -10, -8, -5, 0]
custom_fence_1_y = [15, 10, 5, 0, -5, -10, -15, -10, -5, 0, 5, 10, 15]

# Custom coordinates for the second non-geometric fence shape
custom_fence_2_x = [20, 25, 28, 30, 28, 25, 20, 15, 12, 10, 12, 15, 20]
custom_fence_2_y = [35, 30, 25, 20, 15, 10, 5, 10, 15, 20, 25, 30, 35]

# Create paths for the custom fences
custom_fence_1_path = Path(np.column_stack((custom_fence_1_x, custom_fence_1_y)))
custom_fence_2_path = Path(np.column_stack((custom_fence_2_x, custom_fence_2_y)))

# Custom coordinates for no-go zones (Fence 1)
no_go_zone1_x = [3, 4, 4, 3, 3]
no_go_zone1_y = [10, 10, 9, 9, 10]

# Custom coordinates for no-go zones (Fence 2)
no_go_zone2_x = [-7, -6, -6, -7, -7]
no_go_zone2_y = [-3, -3, -2, -2, -3]

# Create paths for the no-go zones
no_go_zone1_circle = Circle((3, 9.5), radius=5, color='orange', label='No-Go Zone 1 (Fence 1)')
no_go_zone2_circle = Circle((-6.5, -2.5), radius=5, color='green', label='No-Go Zone 2 (Fence 1)')
# List of custom fence paths
custom_fence_paths = [custom_fence_1_path, custom_fence_2_path]

# List of no-go zones
no_go_zones = [no_go_zone1_circle, no_go_zone2_circle]

# Create a figure and axis
fig, ax = plt.subplots(figsize=(8, 8))

# Plot the hexagon grid with blue centers
for x, y in zip(grid_center_x, grid_center_y):
    hexagon_vertices_x = x + radius * np.cos(np.linspace(0, 2 * np.pi, 7))
    hexagon_vertices_y = y + radius * np.sin(np.linspace(0, 2 * np.pi, 7))
    ax.plot(hexagon_vertices_x, hexagon_vertices_y, 'k')
    ax.plot(x, y, 'b.', markersize=4)

# Plot the custom fence shapes
hexagon, = ax.plot(custom_fence_1_x + [custom_fence_1_x[0]], custom_fence_1_y + [custom_fence_1_y[0]], 'r-', label='Fence 1 (Custom Shape)')
hexagon, = ax.plot(custom_fence_2_x + [custom_fence_2_x[0]], custom_fence_2_y + [custom_fence_2_y[0]], 'y-', label='Fence 2 (Custom Shape)')

# Plot the no-go zones
for no_go_zone in no_go_zones:
    ax.add_patch(no_go_zone)

# Plot the optimal placement for Fence 1
(optimal_placement_1, max_waypoints_inside_1, current_waypoints_inside_1), (optimal_placement_2, max_waypoints_inside_2, current_waypoints_inside_2) = analyze_grid(grid_center_x, grid_center_y, custom_fence_1_path, custom_fence_2_path, no_go_zones)
ax.plot(optimal_placement_1[0], optimal_placement_1[1], 'mo', markersize=8, label='Optimal Placement for Fence 1')
ax.text(optimal_placement_1[0], optimal_placement_1[1], f' Max Waypoints: {max_waypoints_inside_1}', fontsize=8, ha='right', va='bottom')

# Plot the optimal placement for Fence 2
ax.plot(optimal_placement_2[0], optimal_placement_2[1], 'co', markersize=8, label='Optimal Placement for Fence 2')
ax.text(optimal_placement_2[0], optimal_placement_2[1], f' Max Waypoints: {max_waypoints_inside_2}', fontsize=8, ha='right', va='bottom')

# Display legend
ax.legend()


# Solve TSP within Fence 1
visit_all_within_fence(custom_fence_1_path, rotated_center_x, rotated_center_y)

# Solve TSP within Fence 2
visit_all_within_fence(custom_fence_2_path, rotated_center_x, rotated_center_y)

# Solve TSP between Fences 1 and 2
solve_tsp_between_fences(rotated_center_x, rotated_center_y, custom_fence_1_path, custom_fence_2_path)

# Display optimal placement and max waypoints inside each fence
print(f'Optimal Placement Fence 1: {optimal_placement_1} | Max Waypoints Inside: {max_waypoints_inside_1}')
print(f'Optimal Placement Fence 2: {optimal_placement_2} | Max Waypoints Inside: {max_waypoints_inside_2}')

# Show the plot
plt.show()
