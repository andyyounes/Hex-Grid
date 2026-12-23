# Case 11: drone missions for the simulator

This is the first Gazebo step from the to-do list. Every flight from case 4 (the lowest-energy tour cut into flights with a 20% battery reserve) is written as a mission a drone or simulator can load:

- `test_field/flight_XX.plan` and `real_field/flight_XX.plan`: QGroundControl plans (JSON)
- `test_field/flight_XX.waypoints` and `real_field/flight_XX.waypoints`: ArduPilot waypoint files (QGC WPL 110)

Each mission takes off at the base, follows the planned route (which goes around no-go zones), hovers 2 s at each hexagon centre on its first visit for the photo, returns to the base and lands. There are 8 missions for the test field and 15 for the real field.

**Units and position.** One field unit is 5 m, so a hexagon of radius 2 units is 10 m. Field coordinates become latitude and longitude around an origin at the field's bottom-left corner, with a flat-earth approximation that is accurate over a field:

$$\text{lat} = \text{lat}_0 + \frac{180}{\pi}\cdot\frac{y \cdot m}{R}, \qquad \text{lon} = \text{lon}_0 + \frac{180}{\pi}\cdot\frac{x \cdot m}{R \cos(\text{lat}_0)}$$

where $m$ is metres per unit and $R = 6\,378\,137$ m. The default origin is ArduPilot SITL's standard test location, so the files fly as they are in the simulator. Set the real field corner with `--origin LAT LON` before flying anywhere else.

```
python cases/11_mission_export/export_missions.py --origin -35.363261 149.165230 --metres-per-unit 5 --altitude 20 --hover 2
```

**Next, on a computer with Gazebo:** install ArduPilot SITL with the Gazebo plugin (ardupilot_gazebo), start the Iris quadcopter world, connect QGroundControl, load a `.plan` file and fly it. Logging battery use in each flight then checks the energy model of case 4 against the simulator.
