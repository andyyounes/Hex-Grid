# Case 14: planning on site from one overview photo

In cases 1 to 13 the planner reads a field that was prepared beforehand. Here the mission comes only from what is seen on the day. Before take-off, one photo of the whole field is taken from high above. That photo is segmented, the hexagon grid is laid over it, the route is planned, and the QDrone 2 flies it.

![Overview photo](out/simulate/charts/onsite_test_field_1_photo.png)

## Pipeline

1. **Photo.** The QDrone 2 takes off outside the fence and climbs above the middle of the field, 2 m at a time from 6 m. At each height it takes a test photo with its downward camera, and it stops climbing as soon as the photo shows all three calibration squares and the square they mark out around the field fits inside the photo. That photo is the overview. The drone then hovers there while it plans (planning runs in a second thread, the PID keeps the hover) and flies from the hover straight into its first flight. If the drone can't see the whole field by 40 m, a free camera above the field, at height $h = 1.35\,(R + 1.5) / \tan(\text{FOV}/2)$ where $R$ is the field's half-width, takes the photo instead (`--survey camera` uses it from the start). With `--backend simulate` the view is drawn here, rotated by an unknown angle and with shadows, blur and sensor noise.
2. **Pixels to metres.** Three coloured squares lie just outside the field at known places: cyan at $(a, 0)$, magenta at $(0, a)$ and yellow at $(-a, -a)$ (cyan rather than green, so it can't be mistaken for a tree). Their centroids $(u_i, v_i)$ fix an affine map

$$
\begin{bmatrix} x \\ y \end{bmatrix} = A \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}, \qquad
A = \begin{bmatrix} x_1 & x_2 & x_3 \\ y_1 & y_2 & y_3 \end{bmatrix}
\begin{bmatrix} u_1 & u_2 & u_3 \\ v_1 & v_2 & v_3 \\ 1 & 1 & 1 \end{bmatrix}^{-1}
$$

   which takes care of the camera's height, field of view, rotation and any mirror flip at once.

   QLabs lighting washes colours out (a cyan square can come out with saturation 0.2), and a lake can look almost as cyan as the cyan square. So the squares are found by hue alone, every blob that could be one is kept, and of all the ways to pick one blob per colour the planner takes the three whose map is closest to a plain rotation and zoom, with no stretch or slant ($\log(\sigma_1/\sigma_2)$ of $A$'s 2 × 2 part below 0.1), and whose sizes all match a 0.5 m square. Picking the largest cyan blob instead took a lake for the square on a 10-drone run in QLabs, and the whole plan came out slanted.

   The squares' true colours are known, so they also measure the lighting: a straight-line fit $\text{seen} = \alpha \cdot \text{true} + \beta$ over their nine colour channels, and the photo is turned back with $(\text{seen} - \beta)/\alpha$ before segmentation. On a screenshot of the real field in QLabs ($\alpha = 0.25$, $\beta = 0.75$, very washed out) this finds 61 of 61 no-go hexagons, 3 of 3 buildings and 96.7% fence overlap.
3. **Segmentation.** In HSV, no-go is anything that looks like a tree (saturated green), water (saturated blue) or a red roof or red block, and the brown of the wooden fence is the boundary. The pale grass is far less saturated than the trees, so it stays free ground, and so do the grey gravel track and the grey-blue floor. Red accepts saturation down to 0.28, in case the lighting fit leaves it a little pale. A 3 × 3 opening removes single specks of no-go colour. Small specks of fence colour are dropped (only pieces at least 5% the size of the largest one count), because the floor's grid lines can pass a colour test here and there. Shadows and the floor grid are grey (low saturation), so they drop out. The fence pieces are closed with a 7 × 7 morphological closing, the outside is flood-filled from the image border, and what is left inside is the field. Only colours inside the square marked out by the three calibration squares are used, so anything at the photo's edge (the drone's own legs, the end of the plane) is ignored. The field is then shrunk by a 0.12 m safety margin, because the fence found in a photo comes out a few centimetres larger than the real one: without the margin, 12 waypoints on the test field sat up to 5 cm outside the real fence. Its outline, simplified with Douglas-Peucker (tolerance 0.4% of the perimeter), becomes the fence polygon.
4. **Plan.** The no-go mask and the fence are resampled into field units, and the planner of cases 1 to 4 runs: grid placement search (grid, Monte Carlo, GA), then three coverage tours around the no-go zones (nearest neighbour, lawnmower rows, and a spiral from the outer ring inward), each improved with 2-opt and Or-opt and then an energy 2-opt with $E = L + 2\,\Theta$. The tour with the least energy is cut into battery flights with a 20% reserve (dynamic programming: fewest flights, then least energy). As a second way to make flights, the field is also cut into pie slices around the base with one tour each, and the plan with fewer flights, then less energy, is kept.
5. **Fly.** The flights go to the PID controller of [case 12](../12_qdrone_sim): a QDrone 2 in QLabs, or a stand-in drone.

The QLabs scene is built from each field's `results.json`, so the photo can be checked against the truth. That file is only used to build the scene and to score the result. The planner never reads it.

## Run

```bash
python cases/14_onsite_planning/plan_onsite.py                                   # drawn photo, stand-in drone
python cases/14_onsite_planning/plan_onsite.py --field real_field
python cases/14_onsite_planning/plan_onsite.py --backend qlabs --field test_field --flights 1 --live downward
```

For `--backend qlabs`, open QLabs and the QDrone 2 Plane workspace first. The script builds the farm scene (grass, wooden fence, trees and lakes as no-go, `--buildings N` houses and sheds, default 3, a gravel track, and a road, barn, pond, trees and mountains outside), places the three calibration squares, and spawns the QDrone 2 just south of the fence. The drone climbs and prints each height and what its test photo sees, takes the overview photo, hovers while it plans, and then flies the plan with photos at every hexagon centre. `--backend qlabs-shape` works with a qvl that has no QDrone 2. `--flights -1` stops after planning.

Everything goes to `out/<backend>/`: the overview photo, `plan_<field>.json` (the result and every flight in metres), `flown_<field>.json`, `trajectory_<field>.json` (every position the drone flew through), the charts, and with `qlabs` the photos and the survey's test photos (`survey_test_photos/`).

After every run the trajectory is drawn in `out/<backend>/charts/`: from above over the planned honeycomb, in 3D, and height over time. In QLabs the height chart shows the climb in 2 m steps, the hover while planning and then the flights.

## Results (`--backend simulate`)

![Segmentation](out/simulate/charts/onsite_test_field_2_segmentation.png)

![Plan](out/simulate/charts/onsite_test_field_3_plan.png)

| | Test field | Real field |
|---|---|---|
| no-go hexagons found in the photo (trees and lakes) | 29 of 29 | 61 of 61 |
| buildings found in the photo | 3 of 3 | 3 of 3 |
| fence overlap with the real fence (IoU), after the 0.12 m margin | 96.4% | 96.3% |
| photo stops outside the real fence, or closer to it than 0.3 m | 0 of 209 | 0 of 355 |
| closest photo stop to the real fence | 0.38 m | 0.50 m |
| photo resolution | 2.4 cm per pixel | 3.1 cm per pixel |
| hexagons planned on site | 210 | 356 |
| hexagons planned from the prepared field (cases 1 and 2) | 235 | 404 |
| battery flights (20% reserve) | 7 | 13 |
| planning time (segmentation + placement search + tours) | 52 s | 85 s |

All flights finished with no collisions. The overlap is below 100% on purpose, since the margin pulls the fence in.

**A hexagon whose centre is on or near the fence counts as no-go.** A centre has to be at least 0.3 m inside the fence (`--fence-clearance`): about the QDrone 2's half-width plus how far it drifts while it holds a photo. Otherwise the drone would hover with its arms over the fence to take that photo. The rule is applied on top of the 0.12 m margin, because the fence found in the photo comes out a few centimetres larger than the real one. With it, the closest photo stop is 0.38 m from the real fence on the test field and 0.50 m on the real field. The rule, the lakes (water spreads a little past its hexagons) and the 3 buildings cost 25 hexagons on the test field and 48 on the real field, against the prepared field. Without the 0.12 m margin, planning on site found a few more hexagons than the prepared field (244 and 412), because the QLabs no-go blocks are discs that cover 82% of their hexagon, but some of those waypoints were just outside the fence.

Which tour and which way of making flights won (energy $E$ in field units, lower is better):

| | Test field | Real field |
|---|---|---|
| tour: nearest neighbour | 1029 | 1858 |
| tour: lawnmower | **990** | **1755** |
| tour: spiral, outer to inner | 1038 | 1797 |
| flights: lawnmower tour cut into battery pieces | **7 flights, E = 1148** | 14 flights, E = 2186 |
| flights: pie slices around the base | 7 flights, E = 1256 | **13 flights, E = 2301** |

The spiral turns less at the corners but makes longer moves between rings, so the lawnmower stays best on both fields. Pie slices keep each flight compact, but slices far from the base waste battery on the way out and back, so they need more energy. On the real field they still need one flight fewer (13 instead of 14), and the planner takes the fewest flights first, so pie slices win there.

![Trajectory from above](out/simulate/charts/trajectory_test_field_1_top.png)

### Planning window

While the drone hovers, a planning window shows the plan being made, step by step: the segmented photo, the hexagon grid each time the placement search finds a placement with more hexagons, the three tours with their energies (the winner drawn thicker), and the battery flights in colour. The planner runs in a second thread and the window is drawn in the main one. The last picture of each step is saved as `charts/<field>_planning_1.png` to `_4.png`. `--plan-view off` turns it off, `--plan-view on` shows it with `--backend simulate` too.

![Planning: grid search](out/simulate/charts/test_field_planning_2.png)

![Planning: flights](out/simulate/charts/test_field_planning_4.png)

### Live map

With `--backend qlabs` a second window, next to the camera window, draws the field from above while the drone flies: the drone as a numbered dot with its height, its trail, white hexagons still to photograph, grey no-go hexagons, and every hexagon filling in as it is photographed (`--live-map off` turns it off, `--live-map on` shows it with the other backends too). The last frame is saved as `charts/live_map_<field>.png`.

![Real field segmentation](out/simulate/charts/onsite_real_field_2_segmentation.png)

![Real field plan](out/simulate/charts/onsite_real_field_3_plan.png)

## Limitations

- The segmentation looks for the colours this scene uses: green trees, blue water, red roofs and a brown wooden fence. A real field needs the segmentation model that made the heatmap in case 2, with its output used as the mask.
- The calibration squares stand in for GPS. On a real drone, the photo's position comes from the drone's GPS and height, or from ground control points.
- One photo has to show the whole field. A large field needs several photos stitched together, or a lower-resolution survey flight first.
