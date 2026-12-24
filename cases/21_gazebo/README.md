# Case 21: Gazebo worlds for ArduPilot SITL

The second simulator from the to-do list. [`gazebo_world.py`](gazebo_world.py) writes a Gazebo world of each field, and [`fly_missions.py`](fly_missions.py) flies case 11's missions in it with ArduPilot SITL and logs time, distance and battery for every flight.

## The worlds

- The same farm as the QLabs scene of [case 12](../12_qdrone_sim): the fence, a tree on each lone no-go hexagon, lakes where no-go hexagons join up, the buildings, the three calibration squares and the grass.
- Grown from the QLabs size (0.25 m per field unit) to the size of [case 11's](../11_mission_export) missions (5 m per unit), so a hexagon is 20 m across. Heights are real ones: trees up to 12 m, buildings 6 m and a 1.5 m fence, all below the 20 m flight height.
- The world's origin is the field's bottom-left corner, at case 11's origin (ArduPilot SITL's default home), with x to the east and y to the north. So case 11's GPS waypoints land on the right hexagons. The top views below check this: every flight goes around the lake and stays inside the fence.
- The drone is ArduPilot's `iris_with_gimbal`, standing on flight 1's base hexagon. `fly_missions.py` points its camera straight down.

| Test field (300 m) | Real field (400 m) |
|---|---|
| ![](worlds/test_field_top_view.png) | ![](worlds/real_field_top_view.png) |

## How to fly it (on my computer)

This needs Ubuntu 22.04 or 24.04 (or WSL2 on Windows), Gazebo Harmonic, ArduPilot and the ardupilot_gazebo plugin. I haven't run these steps yet, so this part has no results.

1. Install Gazebo Harmonic: [gazebosim.org/docs/harmonic/install](https://gazebosim.org/docs/harmonic/install).
2. Install ArduPilot SITL: [ardupilot.org/dev/docs/building-setup-linux.html](https://ardupilot.org/dev/docs/building-setup-linux.html).
3. Build the plugin: [github.com/ArduPilot/ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo), and set `GZ_SIM_SYSTEM_PLUGIN_PATH` and `GZ_SIM_RESOURCE_PATH` as its README says, so Gazebo finds `iris_with_gimbal`.
4. In this repository:
   ```
   python cases/11_mission_export/export_missions.py
   python cases/21_gazebo/gazebo_world.py
   pip install pymavlink
   ```
5. Terminal 1: `gz sim -v4 -r cases/21_gazebo/worlds/test_field.sdf`
6. Terminal 2: `sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console`
7. Terminal 3, once SITL shows a GPS fix: `python cases/21_gazebo/fly_missions.py --field test_field`

The log goes to `cases/21_gazebo/test_field_flights.json`. SITL's battery isn't swapped between flights, so for a long list fly a few at a time with `--flights 1 2 3` and restart SITL in between. A world made with another `--metres-per-unit` needs case 11 exported with the same value.

## What it adds

QLabs flew the routes with the QDrone 2's own position controller. Gazebo with ArduPilot flies the same plan with the autopilot that real drones run, from GPS waypoints, with a real battery model. Comparing the two logs with case 4's energy model (time, distance, battery for the shortest and the lowest-energy flights) is the last open part of this to-do item.
