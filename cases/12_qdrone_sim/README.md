# Case 12: flying the missions with a Quanser QDrone 2

Each flight planned in [case 4](../04_energy_turns) (lowest-energy tour, cut into battery flights with a 20% reserve) is flown by a Quanser QDrone 2 in Quanser Interactive Labs (QLabs). The drone takes off at the base and follows the planned route around the no-go zones. It comes to a full stop and hovers at each hexagon centre the first time it reaches it, then flies back and lands. A PID position controller does the flying. Every flight is logged, and the flight times are then fitted to the energy model to check the turn cost that case 4 assumed.

![Test field, flight 1](charts/kinematic_test_flight_1.gif)

## Files

| File | What it does |
|---|---|
| `qdrone_missions.py` | loads the flights, flies them in QLabs or with a stand-in drone, writes `logs/` |
| `field_scene.py` | builds the field in the QLabs scene: grass, wooden fence, no-go zones as trees and lakes (or red blocks), buildings, a gravel track, pads, and outside a road, barn, hay bales, pond, trees and mountains |
| `live_map.py` | live map window: drones, trails, heights, no-go and photographed hexagons while they fly |
| `controller_test.py` | P against PID: step response, wind, a whole flight |
| `photo_map.py` | puts the QDrone 2 photos together: a contact sheet and a map with each photo on its hexagon |
| `check_qvl.py` | lists the drone and shape classes in your installed qvl |
| `analyse.py` | fits the flight times, draws the charts and the animation |
| `logs/<backend>_<field>/flight_XX.json` | time, position, speed and hover flag every 0.05 s, plus the planned stops |
| `analysis_<backend>.json`, `controller_results.json` | fitted coefficients, controller numbers |

## Run

Stand-in drone (no QLabs needed):

```bash
python cases/12_qdrone_sim/qdrone_missions.py --backend kinematic
python cases/12_qdrone_sim/analyse.py --backend kinematic
python cases/12_qdrone_sim/controller_test.py
```

In QLabs:

1. Install Quanser's Python packages from the Quanser SDK folder, then check that they load. QLabs runs without them, but the scripts need them. In PowerShell:

```powershell
python -m pip install --upgrade --find-links (Join-Path $env:QSDK_DIR "python") quanser_api
python -c "import quanser.communications; print('ok')"
```

   `qvl` itself comes with Quanser's QLabs resources (Documents\Quanser\libraries\python) and needs OpenCV (`python -m pip install opencv-python`). `python cases/12_qdrone_sim/check_qvl.py` lists the classes your qvl version has.
2. Open QLabs and the QDrone 2 **Plane** workspace. The plane has no edges, so the script builds the field on it, centred on the origin: a pale grass meadow, the fence as a wooden fence 0.6 m tall (posts every half metre, three rails), the no-go hexagons as trees (round trees and pines below the flying height) with the big connected no-go patches as lakes, a few buildings on free ground, a gravel track across the field, and the base as a dark pad. Around the outside it adds an asphalt road, a barn, hay bales, a pond, trees and mountains in the distance. `nogo="blocks"` in `build_scene` brings back the plain red blocks. `clear_pads` moves a landing pad, when needed, to the nearest spot at least 0.4 m clear of trees, lakes and buildings, inside the fence and 1.2 m from the other pads, so no drone starts inside a tree. The field image itself can't be laid on the ground through the Python API, so these shapes stand in for it.
3. Run one flight first:

```bash
python cases/12_qdrone_sim/qdrone_missions.py --backend qlabs --field test_field --flights 1 --markers
python cases/12_qdrone_sim/qdrone_missions.py --backend qlabs            # every flight on both fields
python cases/12_qdrone_sim/analyse.py --backend qlabs
```

If your qvl has no `qdrone2` module (older QLabs resources, such as the QCar set), use `--backend qlabs-shape`. It flies the stand-in drone model with the same PID controller and draws it live in QLabs as a drone made of basic shapes (a coloured body and four rotor discs). It works in any open workspace, such as the plane, and places a free camera looking down at the field:

```bash
python cases/12_qdrone_sim/qdrone_missions.py --backend qlabs-shape --field test_field --flights 1 --time-scale 3
```

| Option | Default | What it does |
|---|---|---|
| `--backend` | kinematic | `kinematic`, `qlabs` (QDrone 2) or `qlabs-shape` (drone drawn with basic shapes) |
| `--time-scale` | 1 | `qlabs-shape`: run this many times faster than real time |
| `--scale` | 0.25 | metres per field unit; a hexagon is then 1 m across, the test field 15 × 15 m, the real field 20 × 20 m |
| `--altitude` | 1.5 | flight height in metres |
| `--speed` | 1.0 | top speed in m/s |
| `--hover` | 1.0 | seconds at each hexagon centre |
| `--controller` | pid | `pid`, or `p` for proportional only |
| `--stop-all` | off | also stop at the centres it flies past a second time on a detour |
| `--wind` | 0 0 | stand-in only: steady wind in m/s (x y) |
| `--flights` | all | fly only the first N flights |
| `--markers` | off | also put small green discs on the free hexagon centres |
| `--camera` | overhead | QLabs view to watch from: `overhead`, `trailing`, `downward` or `front` |
| `--live` | off | `qlabs`: show drone cameras live in a Python window, e.g. `--live downward front` (also `left`, `back`, `right`, `depth`) |
| `--photos` | downward | `qlabs`: camera that photographs every hexagon centre: `downward`, `front` or `none` |

The QLabs backend uses the QDrone 2 API: `spawn_id` to place the drone, `set_velocity_and_request_state` to send a velocity and read back position, yaw, velocity and collisions, `set_transform_and_dynamics` to reset it to the base before each flight, and `possess` for the camera ([QDrone 2 library](https://qlabs.quanserdocs.com/en/latest/Objects/qdrone2_library.html)). The scene uses `QLabsBasicShape` (cubes for rails and the barn, cylinders for posts, blocks and pads, spheres and cones for trees).

## Camera

With `--backend qlabs`, the QDrone 2 takes a photo with its downward camera (at QLabs' own resolution; `--photo-size W H` asks for another) at every hexagon centre, as soon as it has settled there and before the hover ends. Photos are saved as `photos/<field>/flight_XX/stop_NNN_hex_<hexagon>.jpg`, and `photos.json` beside them records each photo's hexagon, time, target and measured position. Then

```bash
python cases/12_qdrone_sim/photo_map.py
```

builds `photos/<field>/contact_sheet.jpg` (every photo in flight order) and `photos/<field>/photo_map.png` (each photo drawn on its own hexagon over the field). To watch through the drone's own camera while it flies, add `--camera downward` or `--camera front` (this switches the QLabs view). To keep the QLabs view and see the cameras at the same time, add `--live downward front`: a Python window shows those cameras side by side about 5 times a second, with time, height, speed and the photo count written on it. In QLabs the downward camera is black and white; the front camera is colour but looks ahead, not down.

## Controller

Two loops, as on a real quadrotor. The inner loop (attitude and velocity) is the QDrone 2's own flight controller in QLabs. The outer loop is ours: a PID position controller that turns the position error $e = w - p$ into a velocity command. The drone holds yaw at 0 throughout.

At a stop point:

$$
v_{\text{cmd}} = K_p\,e + K_i \int e\,dt - K_d\,v, \qquad K_p = 2.0,\; K_i = 1.0,\; K_d = 0.3
$$

with the derivative taken on the measured velocity $v$, so a new waypoint doesn't cause a kick. Between stops, where the route only bends slightly, the drone flies at full speed toward the next point: $v_{\text{cmd}} = v_{\max}\,(w-p)/\lVert w-p\rVert$. The command is capped at $v_{\max}$ and rotated into the body frame with the measured yaw, $v_{\text{body}} = R_z(-\psi)\,v_{\text{cmd}}$.

**Anti-windup.** The integral only runs while the drone is within 0.4 m of the point, slower than 0.3 m/s and not capped. It carries over from one waypoint to the next, since the wind does too.

**What counts as a stop.** The drone must be within 8 cm of the hexagon centre and slower than 0.1 m/s. It then holds the point under the same controller for the hover time. It stops at every hexagon centre on its first visit, at every bend sharper than 20°, and at take-off and landing. With `--stop-all` it also stops at centres it only passes again.

**Tuning.** The stand-in drone's velocity follows the command with a lag, $\tau\,\dot v = v_{\text{cmd}} - v$ with $\tau = 0.35$ s, and an acceleration limit of 1.5 m/s². Closing the loop with $v_{\text{cmd}} = K_p e - K_d v$ gives

$$
\tau\,\ddot e + (1 + K_d)\,\dot e + K_p\,e = 0, \qquad \omega_n = \sqrt{K_p/\tau}, \qquad \zeta = \frac{1 + K_d}{2\sqrt{K_p\,\tau}}
$$

With $K_p = 2$, P alone has $\zeta = 0.60$, and $K_d = 0.3$ raises it to 0.78. Because of the acceleration limit, the final gains came from a grid search on the step response with and without wind. Under P control a steady wind $w$ leaves an offset $e_{ss} = w / K_p$. That is more than the 8 cm a stop needs once $w > 0.16$ m/s, and the integral term removes it.

## P against PID

![Step response](charts/controller_1_step.png)

![Wind](charts/controller_2_wind.png)

![Whole flight](charts/controller_3_mission.png)

| | Overshoot (2 m move) | Settles within 5 cm | Offset in 0.4 m/s wind | Test field flight 1, calm | Same, 0.4 m/s wind |
|---|---|---|---|---|---|
| P | 6.8 cm | 3.4 s | 20 cm | 125 s, overshoot 6.4 cm, drift while hovering 6.8 cm | never completes a stop |
| PID | 1.6 cm | 2.7 s | 0 cm | 130 s, overshoot 0.9 cm, drift while hovering 1.9 cm | 137 s, all 46 stops |

## Fitting the energy model

For each flight: $L$ is the route length in metres, $\Theta$ the total turning in radians, and $S$ the number of hexagons it stops at. A least-squares fit of the flight time

$$
T = a\,L + b\,\Theta + c\,S + d
$$

gives the time cost of one radian of turning next to the time cost of one metre. The simulated turn cost in field units is therefore

$$
\beta_{\text{sim}} = \frac{b / a}{\text{scale}}
$$

which can be set against the $\beta = 2$ used in case 4 ($E = L + \beta\,\Theta$).

## Results with the stand-in drone (PID, no wind)

All 23 flights (8 on the test field, 15 on the real field) finished with no collisions. Each took 79 to 132 s, and the drone came to a full stop at every hexagon centre. Overshoot past a stop was at most 1.4 cm, and drift while hovering at most 3.4 cm. The flown distance was 0.3 to 0.6 m more than planned, from braking and settling at each stop.

![Time model](charts/kinematic_flights_1_time_model.png)

| Term | Fitted value |
|---|---|
| per metre, $a$ | 1.46 s |
| per radian of turning, $b$ | 0.11 s |
| per stop, $c$ | 1.77 s (1 s of it is the hover) |
| constant, $d$ | 0.2 s |
| fit, $R^2$ | 0.99 |
| $\beta_{\text{sim}}$ | 0.30 field units per radian |

For this stand-in a turn costs far less than the $\beta = 2$ that case 4 assumed. That's expected: the drone already brakes at every stop and sharp bend, so the time a turn costs mostly shows up in $c$. The QLabs run gives the number that matters, since the QDrone 2 model has to tilt to brake and accelerate. If it also comes out well below 2, case 4 should be rerun with the fitted $\beta$, or with an energy model that charges each stop instead of each radian.

![Test field, flight 1](charts/kinematic_flights_2_test_flight_1.png)

## Limitations

- The QLabs backend is written from Quanser's documentation and checked against a stand-in for the `qvl` calls, but it hasn't been run in QLabs here, since QLabs needs a licence and runs on a local computer. The PID gains were tuned on the stand-in and may need retuning on the QDrone 2.
- Time stands in for battery use. QLabs does not report battery charge for the QDrone 2, so energy is measured as flight time.
- The field is flat. The wind in the stand-in is steady, with no gusts.
