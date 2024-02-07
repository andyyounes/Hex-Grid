import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, PathPatch
from matplotlib.path import Path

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

# Custom coordinates for a third fence shape (Fence 3, outside and separate)
custom_fence3_x = [-30, -25, -20, -15, -10, -5, 0, 5, 10, 15, 20, 25, 30]
custom_fence3_y = [30, 35, 40, 45, 50, 55, 60, 55, 50, 45, 40, 35, 30]

# Custom coordinates for no-go zones (Fence 1)
no_go_zone1_x = [3, 4, 4, 3, 3]
no_go_zone1_y = [10, 10, 9, 9, 10]

# Custom coordinates for no-go zones (Fence 2)
no_go_zone2_x = [-7, -6, -6, -7, -7]
no_go_zone2_y = [-3, -3, -2, -2, -3]

# Custom coordinates for no-go zones (Fence 3)
no_go_zone3_x = [12, 13, 13, 12, 12]
no_go_zone3_y = [-5, -5, -6, -6, -5]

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
custom_fence_path = Path(np.column_stack((custom_fence_x, custom_fence_y)))
custom_fence2_path = Path(np.column_stack((custom_fence2_x, custom_fence2_y)))
custom_fence3_path = Path(np.column_stack((custom_fence3_x, custom_fence3_y)))

# Create paths for the no-go zones
no_go_zone1_circle = Circle((3, 9.5), radius=5, color='orange', label='No-Go Zone 1 (Fence 1)')
no_go_zone2_circle = Circle((-6.5, -2.5), radius=5, color='green', label='No-Go Zone 2 (Fence 1)')
no_go_zone3_circle = Circle((12.5, -5.5), radius=5, color='blue', label='No-Go Zone 3 (Fence 1)')
no_go_zone4_circle = Circle((6, 4.5), radius=3, color='red', label='No-Go Zone 4 (Fence 1)')

no_go_zone5_circle = Circle((-10.5, 14.5), radius=7, color='purple', label='No-Go Zone 5 (Fence 2)')
no_go_zone6_circle = Circle((0.5, -15.5), radius=3, color='yellow', label='No-Go Zone 6 (Fence 2)')

# Additional no-go zones (Fence 3)
no_go_zone7_circle = Circle((-15.5, 55.5), radius=8, color='magenta', label='No-Go Zone 7 (Fence 3)')
no_go_zone8_circle = Circle((25.5, 30.5), radius=6, color='cyan', label='No-Go Zone 8 (Fence 3)')

# List of custom fence paths
custom_fence_paths = [custom_fence_path, custom_fence2_path, custom_fence3_path]

# List of no-go zones
no_go_zones = [no_go_zone1_circle, no_go_zone2_circle, no_go_zone3_circle, no_go_zone4_circle,
               no_go_zone5_circle, no_go_zone6_circle, no_go_zone7_circle, no_go_zone8_circle]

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
max_direction_change = 4  # Set the threshold for a full loop

while True:
    for rotation_step in rotation_steps:
        # Move the entire grid translation_step units
        grid_center_x += translation_step
        grid_center_y += translation_step

        rotated_center_x, rotated_center_y = rotate_points(grid_center_x, grid_center_y, rotation_step)

        # Analyze the grid and find the optimal placement for each fence
        waypoints_inside_fences = analyze_grid(rotated_center_x, rotated_center_y, custom_fence_paths, no_go_zones)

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

# Return to the optimal placement for each fence
ax.clear()
ax.plot(trajectory_x_inside_fence1, trajectory_y_inside_fence1, 'g-', linewidth=1.5, label='Trajectory - Fence 1')
ax.plot(optimal_placement1[0], optimal_placement1[1], 'co', markersize=8, label='Optimal Placement - Fence 1')

ax.plot(trajectory_x_inside_fence2, trajectory_y_inside_fence2, 'm-', linewidth=1.5, label='Trajectory - Fence 2')
ax.plot(optimal_placement2[0], optimal_placement2[1], 'yo', markersize=8, label='Optimal Placement - Fence 2')

ax.plot(trajectory_x_inside_fence3, trajectory_y_inside_fence3, 'b-', linewidth=1.5, label='Trajectory - Fence 3')
ax.plot(optimal_placement3[0], optimal_placement3[1], 'r^', markersize=8, label='Optimal Placement - Fence 3')

# Add the circular no-go zones for each fence
for no_go_zone in no_go_zones:
    ax.add_patch(no_go_zone)

ax.set_title(f'Returned to Optimal Placement - Fences')
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.legend(loc='upper right')
ax.axis('equal')

# Show the final plot for each fence
plt.show()

# Display optimal placement and max waypoints inside the fences
print(f'Optimal Placement - Fence 1: {optimal_placement1}')
print(f'Max Waypoints Inside - Fence 1: {max_waypoints_inside1}')
print(f'Optimal Placement - Fence 2: {optimal_placement2}')
print(f'Max Waypoints Inside - Fence 2: {max_waypoints_inside2}')
print(f'Optimal Placement - Fence 3: {optimal_placement3}')
print(f'Max Waypoints Inside - Fence 3: {max_waypoints_inside3}')
