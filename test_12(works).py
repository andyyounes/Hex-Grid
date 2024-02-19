import numpy as np
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import Circle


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

# Function to rotate points
def rotate_points(x, y, angle):
    rotated_x = x * np.cos(angle) - y * np.sin(angle)
    rotated_y = x * np.sin(angle) + y * np.cos(angle)
    return rotated_x, rotated_y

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
def analyze_grid(grid_center_x, grid_center_y, custom_fence_path_1, custom_fence_path_2):
    max_waypoints_inside_1 = 0
    max_waypoints_inside_2 = 0
    optimal_placement_1 = None
    optimal_placement_2 = None
    current_waypoints_inside_1 = 0
    current_waypoints_inside_2 = 0

    for i in range(len(grid_center_x)):
        x = grid_center_x[i]
        y = grid_center_y[i]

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
hexagon, = ax.plot(custom_fence_1_x + [custom_fence_1_x[0]], custom_fence_1_y + [custom_fence_1_y[0]], 'r-', linewidth=1.5, label='Custom Fence 1')
hexagon2, = ax.plot(custom_fence_2_x + [custom_fence_2_x[0]], custom_fence_2_y + [custom_fence_2_y[0]], 'g-', linewidth=1.5, label='Custom Fence 2')

# Add the circular no-go zones
for no_go_zone in no_go_zones:
    ax.add_patch(no_go_zone)

ax.set_title('Optimization Animation')
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.legend()
ax.axis('equal')

plt.ion()  # Turn on interactive mode

# Initialize the population
population = initialize_population(population_size)

# Genetic Algorithm
for generation in range(generations):
    best_parents = []

    for _ in range(population_size):
        # Move the entire grid based on individual's translation
        grid_center_x_moved = grid_center_x + population[_]['translation_x']
        grid_center_y_moved = grid_center_y + population[_]['translation_y']

        # Rotate the grid based on individual's rotation
        rotated_center_x, rotated_center_y = rotate_points(grid_center_x_moved, grid_center_y_moved, population[_]['rotation_angle'])

        # Analyze the grid and find the optimal placement for both fences
        (optimal_placement_1, max_inside_1, current_inside_1), (optimal_placement_2, max_inside_2, current_inside_2) = analyze_grid(rotated_center_x, rotated_center_y, custom_fence_1_path, custom_fence_2_path)

        
        waypoints_inside_no_go1 = np.logical_and.reduce([
            np.sqrt((rotated_center_x - no_go_zone1_center[0])**2 + (rotated_center_y - no_go_zone1_center[1])**2) < no_go_zone_radius,
            ~custom_fence_1_path.contains_points(np.column_stack((rotated_center_x, rotated_center_y)))
        ])

        waypoints_inside_no_go2 = np.logical_and.reduce([
            np.sqrt((rotated_center_x - no_go_zone2_center[0])**2 + (rotated_center_y - no_go_zone2_center[1])**2) < no_go_zone_radius,
            ~custom_fence_2_path.contains_points(np.column_stack((rotated_center_x, rotated_center_y)))
        ])


        # Randomly place waypoints inside no-go zones
        rotated_center_x[waypoints_inside_no_go1] = np.random.uniform(-radius, radius, np.sum(waypoints_inside_no_go1))
        rotated_center_y[waypoints_inside_no_go1] = np.random.uniform(-radius, radius, np.sum(waypoints_inside_no_go1))

        rotated_center_x[waypoints_inside_no_go2] = np.random.uniform(-radius, radius, np.sum(waypoints_inside_no_go2))
        rotated_center_y[waypoints_inside_no_go2] = np.random.uniform(-radius, radius, np.sum(waypoints_inside_no_go2))

        # Update the maximum number of waypoints inside each fence
        if current_inside_1 > max_waypoints_inside_1:
            max_waypoints_inside_1 = current_inside_1

        if current_inside_2 > max_waypoints_inside_2:
            max_waypoints_inside_2 = current_inside_2
        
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

    # Animation update
    hexagon.set_data(custom_fence_1_x + [custom_fence_1_x[0]], custom_fence_1_y + [custom_fence_1_y[0]])
    hexagon2.set_data(custom_fence_2_x + [custom_fence_2_x[0]], custom_fence_2_y + [custom_fence_2_y[0]])

    ax.set_title(f'Optimization Animation - Max Waypoints Inside: {max_inside_1} (Fence 1) | {max_inside_2} (Fence 2)')
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.axis('equal')

    # Pause to make the animation visible
    plt.pause(0.01)

    # Discard unnecessary variables
    del best_parents

# Turn off interactive mode
plt.ioff()

# Display optimal placement and max waypoints inside each fence
print(f'Optimal Placement Fence 1: {optimal_placement_1} | Max Waypoints Inside: {max_waypoints_inside_1}')
print(f'Optimal Placement Fence 2: {optimal_placement_2} | Max Waypoints Inside: {max_waypoints_inside_2}')

plt.show()

