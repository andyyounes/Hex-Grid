import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, PathPatch
from matplotlib.path import Path
from shapely.geometry import Point
from shapely.ops import cascaded_union
from shapely.geometry import Polygon

# Function to rotate points
def rotate_points(x, y, angle):
    rotated_x = x * np.cos(angle) - y * np.sin(angle)
    rotated_y = x * np.sin(angle) + y * np.cos(angle)
    return rotated_x, rotated_y

# Function to analyze the grid and find the optimal placement
def analyze_grid(grid_center_x, grid_center_y, custom_fence_paths, no_go_zones):
    waypoints_inside_fences = [0] * len(custom_fence_paths)

    for i in range(len(grid_center_x)):
        x = grid_center_x[i]
        y = grid_center_y[i]

        # Check if the point is inside any custom fence
        for fence_idx, custom_fence_path in enumerate(custom_fence_paths):
            if custom_fence_path.contains_point((x, y)):
                waypoints_inside_fences[fence_idx] += 1

        # Check if the point is inside any of the no-go zones
        for no_go_zone in no_go_zones:
            if no_go_zone.contains_point((x, y)):
                for fence_idx in range(len(custom_fence_paths)):
                    waypoints_inside_fences[fence_idx] -= 1

    return waypoints_inside_fences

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

# Function to perform genetic algorithm optimization
def genetic_algorithm_optimization(grid_center_x, grid_center_y, custom_fence_paths, no_go_zones, generations=50, population_size=50):
    max_waypoints_inside = 0
    optimal_placement = None

    # Initialize the population
    population = initialize_population(population_size)

    for generation in range(generations):
        best_parents = []

        for _ in range(population_size):
            # Move the entire grid based on individual's translation
            grid_center_x_moved = grid_center_x + population[_]['translation_x']
            grid_center_y_moved = grid_center_y + population[_]['translation_y']

            # Rotate the grid based on individual's rotation
            rotated_center_x, rotated_center_y = rotate_points(grid_center_x_moved, grid_center_y_moved, population[_]['rotation_angle'])

            # Analyze the grid and find the optimal placement
            _, max_inside, current_inside = analyze_grid(rotated_center_x, rotated_center_y, custom_fence_paths, no_go_zones)

            # Update the maximum number of waypoints inside the fence
            if current_inside > max_waypoints_inside:
                max_waypoints_inside = current_inside
                optimal_placement = (rotated_center_x.copy(), rotated_center_y.copy())

            # Select parents for crossover
            parents_indices = np.random.choice(population_size, size=2, replace=False)
            parent1 = population[parents_indices[0]]
            parent2 = population[parents_indices[1]]

            # Crossover
            child = crossover(parent1, parent2)

            best_parents.append((_, child))

            # Discard unnecessary variables
            del grid_center_x_moved, grid_center_y_moved, rotated_center_x, rotated_center_y

        # Update the population with the best parents
        population = [child for _, child in best_parents]

    return optimal_placement, max_waypoints_inside

# Function to perform crossover
def crossover(parent1, parent2):
    child = {
        'translation_x': (parent1['translation_x'] + parent2['translation_x']) / 2,
        'translation_y': (parent1['translation_y'] + parent2['translation_y']) / 2,
        'rotation_angle': (parent1['rotation_angle'] + parent2['rotation_angle']) / 2
    }
    return child

# Definitions
radius = 2
hexagon_twist_angle = 60
grid_twist_angle = 60
gap_factor = 0.999
translation_step = 0.5
rotation_steps = np.linspace(0, 2 * np.pi, 100)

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

# Custom coordinates for a non-geometric fence shape (Fence 1)
custom_fence_x = [0, 5, 8, 10, 8, 5, 0, -5, -8, -10, -8, -5, 0]
custom_fence_y = [15, 10, 5, 0, -5, -10, -15, -10, -5, 0, 5, 10, 15]

# Custom coordinates for a second fence shape (Fence 2, bigger and distant)
custom_fence2_x = [20, 25, 28, 30, 28, 25, 20, 15, 12, 10, 12, 15, 20]
custom_fence2_y = [35, 30, 25, 20, 15, 10, 5, 10, 15, 20, 25, 30, 35]

# Custom coordinates for a third fence shape (Fence 3, smaller and on the grid)
custom_fence3_x = [-15, -10, -5, 0, 5, 10, 15, 10, 5, 0, -5, -10, -15]
custom_fence3_y = [20, 25, 30, 35, 30, 25, 20, 15, 10, 5, 10, 15, 20]

# Custom coordinates for a third fence shape (Fence 3, smaller and on the grid)
custom_fence3_x = [-15, -10, -5, 0, 5, 10, 15, 10, 5, 0, -5, -10, -15]
custom_fence3_y = [20, 25, 30, 35, 30, 25, 20, 15, 10, 5, 10, 15, 20]

# Custom coordinates for a third fence shape (Fence 3, smaller and on the grid)
optimal_placement3, _ = genetic_algorithm_optimization(rotated_center_x, rotated_center_y, [Point(custom_fence3_x, custom_fence3_y)], [])
custom_fence3_x, custom_fence3_y = optimal_placement3

# Custom coordinates for no-go zones (Fence 1)
no_go_zone1_x = [3, 4, 4, 3, 3]
no_go_zone1_y = [10, 10, 9, 9, 10]

# Custom coordinates for no-go zones (Fence 2)
no_go_zone2_x = [-7, -6, -6, -7, -7]
no_go_zone2_y = [-3, -3, -2, -2, -3]

# Custom coordinates for no-go zones (Fence 3)
no_go_zone3_x = [1, 2, 2, 1, 1]  # Adjusted placement and size with genetic algorithm
no_go_zone3_y = [12, 12, 11, 11, 12]  # Adjusted placement and size with genetic algorithm

# Additional no-go zones (Fence 1)
no_go_zone4_x = [6, 7, 7, 6, 6]
no_go_zone4_y = [5, 5, 4, 4, 5]

# Additional no-go zones (Fence 2)
no_go_zone5_x = [-10, -9, -9, -10, -10]
no_go_zone5_y = [15, 15, 14, 14, 15]

# Additional no-go zones (Fence 3)
no_go_zone6_x = [0, 1, 1, 0, 0]
no_go_zone6_y = [-15, -15, -16, -16, -15]

# Create paths for the custom fences
custom_fence_path = Path(list(zip(custom_fence_x, custom_fence_y)))
custom_fence2_path = Path(list(zip(custom_fence2_x, custom_fence2_y)))
custom_fence3_path = Path(list(zip(custom_fence3_x, custom_fence3_y)))

# Create paths for the no-go zones
no_go_zone1_circle = Circle((3, 9.5), radius=5, color='orange', label='No-Go Zone 1 (Fence 1)')
no_go_zone2_circle = Circle((-6.5, -2.5), radius=5, color='green', label='No-Go Zone 2 (Fence 1)')
no_go_zone3_circle = Circle((1.5, 11.5), radius=2, color='blue', label='No-Go Zone 3 (Fence 1)')  # Adjusted size
no_go_zone4_circle = Circle((6, 4.5), radius=3, color='red', label='No-Go Zone 4 (Fence 1)')

no_go_zone5_circle = Circle((-10.5, 14.5), radius=7, color='purple', label='No-Go Zone 5 (Fence 2)')
no_go_zone6_circle = Circle((0.5, -15.5), radius=3, color='yellow', label='No-Go Zone 6 (Fence 2)')

# Additional no-go zones (Fence 3, smaller)
no_go_zone7_circle = Circle((-10.5, 25.5), radius=4, color='magenta', label='No-Go Zone 7 (Fence 3, smaller)')

# List of custom fence paths
custom_fence_paths = [custom_fence_path, custom_fence2_path, custom_fence3_path]

# List of no-go zones
no_go_zones = [no_go_zone1_circle, no_go_zone2_circle, no_go_zone3_circle, no_go_zone4_circle,
               no_go_zone5_circle, no_go_zone6_circle, no_go_zone7_circle]

# Create a figure and axis
fig, ax = plt.subplots(figsize=(8, 8))

# Plot the hexagon grid with blue centers
for x, y in zip(grid_center_x, grid_center_y):
    hexagon_vertices_x = x + radius * np.cos(np.linspace(0, 2 * np.pi, 7))
    hexagon_vertices_y = y + radius * np.sin(np.linspace(0, 2 * np.pi, 7))
    ax.plot(hexagon_vertices_x, hexagon_vertices_y, 'k')
    ax.plot(x, y, 'b.', markersize=4)

# Plot the custom fence shapes
hexagon, = ax.plot(custom_fence_x + [custom_fence_x[0]], custom_fence_y + [custom_fence_y[0]], 'r-', linewidth=1.5, label='Custom Fence 1')
hexagon2, = ax.plot(custom_fence2_x + [custom_fence2_x[0]], custom_fence2_y + [custom_fence2_y[0]], 'g-', linewidth=1.5, label='Custom Fence 2')
hexagon3, = ax.plot(custom_fence3_x + [custom_fence3_x[0]], custom_fence3_y + [custom_fence3_y[0]], 'c-', linewidth=1.5, label='Custom Fence 3')

# Add the circular no-go zones
for no_go_zone in no_go_zones:
    ax.add_patch(no_go_zone)

ax.set_title(f'Max Waypoints Inside - Fences')
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.legend(loc='upper right')
ax.axis('equal')

# Simulation for the fences
max_direction_change = 4  # Set the threshold for a full loop

# Initialize empty arrays to store the trajectory for each fence
trajectory_x_inside_fence1 = []
trajectory_y_inside_fence1 = []
trajectory_x_inside_fence2 = []
trajectory_y_inside_fence2 = []
trajectory_x_inside_fence3 = []
trajectory_y_inside_fence3 = []

# Maximum number of waypoints inside the fences
max_waypoints_inside1 = 0
max_waypoints_inside2 = 0
max_waypoints_inside3 = 0

# Simulation for the fences
direction_change_counter1 = 0
direction_change_counter2 = 0
direction_change_counter3 = 0

while True:
    for rotation_step in rotation_steps:
        # Move the entire grid translation_step units
        grid_center_x += translation_step
        grid_center_y += translation_step

        rotated_center_x, rotated_center_y = rotate_points(grid_center_x, grid_center_y, rotation_step)

        # Analyze the grid and find the optimal placement for each fence
        waypoints_inside_fences = analyze_grid(rotated_center_x, rotated_center_y, custom_fence_paths, no_go_zones)

        # Redirect if Fence 3 reaches the border without any waypoints inside
        if waypoints_inside_fences[2] == 0:
            direction_change_counter3 += 1
            if direction_change_counter3 >= max_direction_change:
                optimal_placement3, _ = genetic_algorithm_optimization(rotated_center_x, rotated_center_y, [Point(custom_fence3_x, custom_fence3_y)], [])
                custom_fence3_x, custom_fence3_y = optimal_placement3
                no_go_zone3_circle.center = (custom_fence3_x[1], custom_fence3_y[1])

        # Update the maximum number of waypoints inside the fences
        max_waypoints_inside1 = max(max_waypoints_inside1, waypoints_inside_fences[0])
        max_waypoints_inside2 = max(max_waypoints_inside2, waypoints_inside_fences[1])
        max_waypoints_inside3 = max(max_waypoints_inside3, waypoints_inside_fences[2])

        ax.clear()
        for x, y in zip(rotated_center_x, rotated_center_y):
            hexagon_vertices_x = x + radius * np.cos(np.linspace(0, 2 * np.pi, 7))
            hexagon_vertices_y = y + radius * np.sin(np.linspace(0, 2 * np.pi, 7))
            ax.plot(hexagon_vertices_x, hexagon_vertices_y, 'k')
            ax.plot(x, y, 'b.', markersize=4)

        # Plot the custom fence shapes
        hexagon, = ax.plot(custom_fence_x + [custom_fence_x[0]], custom_fence_y + [custom_fence_y[0]], 'r-', linewidth=1.5, label='Custom Fence 1')
        hexagon2, = ax.plot(custom_fence2_x + [custom_fence2_x[0]], custom_fence2_y + [custom_fence2_y[0]], 'g-', linewidth=1.5, label='Custom Fence 2')
        hexagon3, = ax.plot(custom_fence3_x + [custom_fence3_x[0]], custom_fence3_y + [custom_fence3_y[0]], 'c-', linewidth=1.5, label='Custom Fence 3')

        # Add the circular no-go zones
        for no_go_zone in no_go_zones:
            ax.add_patch(no_go_zone)

        ax.set_title(f'Max Waypoints Inside - Fences: {waypoints_inside_fences}')
        ax.set_xlabel('X')
        ax.set_ylabel('Y')
        ax.legend(loc='upper right')
        ax.axis('equal')

        # Pause to make the animation visible
        plt.pause(0.01)

        # Check if a full loop has been made for each fence
        if waypoints_inside_fences[0] > 0:
            direction_change_counter1 += 1
        if waypoints_inside_fences[1] > 0:
            direction_change_counter2 += 1
        if waypoints_inside_fences[2] > 0:
            direction_change_counter3 += 1

        if direction_change_counter1 >= max_direction_change and direction_change_counter2 >= max_direction_change and direction_change_counter3 >= max_direction_change:
            break

    # Check if a full loop has been made for each fence
    if direction_change_counter1 >= max_direction_change and direction_change_counter2 >= max_direction_change and direction_change_counter3 >= max_direction_change:
        break

# Use genetic algorithm optimization to find optimal placement
optimal_placement3, _ = genetic_algorithm_optimization(rotated_center_x, rotated_center_y, [custom_fence3_path], [])

# Plot the optimal placement and trajectory
ax.clear()
ax.plot(optimal_placement[0], optimal_placement[1], 'co', markersize=8, label='Optimal Placement')
ax.plot(trajectory_x_inside_fence1, trajectory_y_inside_fence1, 'g-', linewidth=1.5, label='Trajectory - Fence 1')

ax.plot(trajectory_x_inside_fence2, trajectory_y_inside_fence2, 'm-', linewidth=1.5, label='Trajectory - Fence 2')
ax.plot(optimal_placement2[0], optimal_placement2[1], 'yo', markersize=8, label='Optimal Placement - Fence 2')

ax.plot(trajectory_x_inside_fence3, trajectory_y_inside_fence3, 'b-', linewidth=1.5, label='Trajectory - Fence 3')
ax.plot(optimal_placement3[0], optimal_placement3[1], 'ro', markersize=8, label='Optimal Placement - Fence 3')

ax.set_title(f'Max Waypoints Inside - Fences: {max_waypoints_inside}')
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.legend(loc='upper right')
ax.axis('equal')

plt.show()

# Display optimal placement and max waypoints inside the fences
print(f'Optimal Placement - Fence 1: {optimal_placement1}')
print(f'Max Waypoints Inside - Fence 1: {max_waypoints_inside1}')
print(f'Optimal Placement - Fence 2: {optimal_placement2}')
print(f'Max Waypoints Inside - Fence 2: {max_waypoints_inside2}')
print(f'Optimal Placement - Fence 3: {optimal_placement3}')
print(f'Max Waypoints Inside - Fence 3: {max_waypoints_inside3}')
