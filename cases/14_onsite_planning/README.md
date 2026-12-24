# Case 14: planning on site from one overview photo

In cases 1 to 13 the planner reads a field that was prepared beforehand. Here the mission comes only from what is seen on the day. Before take-off, one photo of the whole field is taken from high above. That photo is segmented, the hexagon grid is laid over it, the route is planned, and the QDrone 2 flies it.

![Overview photo](out/simulate/charts/onsite_test_field_1_photo.png)

## Pipeline

1. **Photo.** The QDrone 2 takes off outside the fence and climbs above the middle of the field, 2 m at a time from 6 m. At each height it takes a test photo with its downward camera, and it stops climbing as soon as the photo shows all three calibration squares and a closed fence that doesn't touch the image edge. That photo is the overview. The drone then hovers there while it plans (planning runs in a second thread, the PID keeps the hover) and flies from the hover straight into its first flight. If the drone can't see the whole field by 40 m, a free camera above the field, at height $h = 1.35\,(R + 1.5) / \tan(\text{FOV}/2)$ where $R$ is the field's half-width, takes the photo instead (`--survey camera` uses it from the start). With `--backend simulate` the view is drawn here, rotated by an unknown angle and with shadows, blur and sensor noise.
2. **Pixels to metres.** Three coloured squares lie just outside the field at known places: green at $(a, 0)$, magenta at $(0, a)$ and yellow at $(-a, -a)$. Their centroids $(u_i, v_i)$ fix an affine map

$$
\begin{bmatrix} x \\ y \end{bmatrix} = A \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}, \qquad
A = \begin{bmatrix} x_1 & x_2 & x_3 \\ y_1 & y_2 & y_3 \end{bmatrix}
\begin{bmatrix} u_1 & u_2 & u_3 \\ v_1 & v_2 & v_3 \\ 1 & 1 & 1 \end{bmatrix}^{-1}
$$

   which takes care of the camera's height, field of view, rotation and any mirror flip at once.
3. **Segmentation.** In HSV, saturated red is no-go and saturated blue is the fence wall. Shadows and the floor grid are grey (low saturation), so they drop out. The walls are closed with a 7 × 7 morphological closing, the outside is flood-filled from the image border, and what is left inside is the field. Only colours inside the square marked out by the three calibration squares are used, so anything at the photo's edge (the drone's own legs, the end of the plane) is ignored. The field is then shrunk by a 0.12 m safety margin, because the fence found in a photo comes out a few centimetres larger than the real one: without the margin, 12 waypoints on the test field sat up to 5 cm outside the real fence. Its outline, simplified with Douglas-Peucker (tolerance 0.4% of the perimeter), becomes the fence polygon.
4. **Plan.** The no-go mask and the fence are resampled into field units, and the planner of cases 1 to 4 runs unchanged: grid placement search (grid, Monte Carlo, GA), coverage tour around no-go zones, energy 2-opt with $E = L + 2\,\Theta$, and battery flights with a 20% reserve.
5. **Fly.** The flights go to the PID controller of [case 12](../12_qdrone_sim): a QDrone 2 in QLabs, or a stand-in drone.

The QLabs scene is built from each field's `results.json`, so the photo can be checked against the truth. That file is only used to build the scene and to score the result. The planner never reads it.

## Run

```bash
python cases/14_onsite_planning/plan_onsite.py                                   # drawn photo, stand-in drone
python cases/14_onsite_planning/plan_onsite.py --field real_field
python cases/14_onsite_planning/plan_onsite.py --backend qlabs --field test_field --flights 1 --live downward
```

For `--backend qlabs`, open QLabs and the QDrone 2 Plane workspace first. The script builds the field (blue walls, red no-go blocks), places the three calibration squares, and spawns the QDrone 2 just south of the fence. The drone climbs and prints each height and what its test photo sees, takes the overview photo, hovers while it plans, and then flies the plan with photos at every hexagon centre. `--backend qlabs-shape` works with a qvl that has no QDrone 2. `--flights -1` stops after planning.

Everything goes to `out/<backend>/`: the overview photo, `plan_<field>.json` (the result and every flight in metres), `flown_<field>.json`, `trajectory_<field>.json` (every position the drone flew through), the charts, and with `qlabs` the photos and the survey's test photos (`survey_test_photos/`).

After every run the trajectory is drawn in `out/<backend>/charts/`: from above over the planned honeycomb, in 3D, and height over time. In QLabs the height chart shows the climb in 2 m steps, the hover while planning and then the flights.

## Results (`--backend simulate`)

![Segmentation](out/simulate/charts/onsite_test_field_2_segmentation.png)

![Plan](out/simulate/charts/onsite_test_field_3_plan.png)

| | Test field | Real field |
|---|---|---|
| no-go blocks found in the photo | 29 of 29 | 61 of 61 |
| fence overlap with the real fence (IoU), after the 0.12 m margin | 96.2% | 96.3% |
| waypoints outside the real fence | 0 of 311 | 0 of 584 |
| photo resolution | 2.4 cm per pixel | 3.1 cm per pixel |
| hexagons planned on site | 233 | 395 |
| hexagons planned from the prepared field (cases 1 and 2) | 235 | 404 |
| battery flights (20% reserve) | 7 | 14 |
| planning time (segmentation + placement search + tour) | 38 s | 59 s |

All flights finished with no collisions. The overlap is below 100% on purpose, since the margin pulls the fence in. The margin costs 2 hexagons on the test field and 9 on the real field, against the prepared field. Without it, planning on site found a few more hexagons than the prepared field (244 and 412), because the QLabs no-go blocks are discs that cover 82% of their hexagon, but some of those waypoints were just outside the fence.

![Trajectory from above](out/simulate/charts/trajectory_test_field_1_top.png)

![Real field segmentation](out/simulate/charts/onsite_real_field_2_segmentation.png)

![Real field plan](out/simulate/charts/onsite_real_field_3_plan.png)

## Limitations

- The segmentation looks for the colours this scene uses: red no-go blocks and blue walls. A real field needs the segmentation model that made the heatmap in case 2, with its output used as the mask.
- The calibration squares stand in for GPS. On a real drone, the photo's position comes from the drone's GPS and height, or from ground control points.
- One photo has to show the whole field. A large field needs several photos stitched together, or a lower-resolution survey flight first.
