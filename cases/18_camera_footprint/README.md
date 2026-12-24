# Case 18: hexagon size from the camera footprint

Until now the hexagon radius was fixed (0.5 m in the QLabs scene). But a hexagon is there for its photo: one photo should cover its whole hexagon. The camera's footprint on the ground grows with the flying height, so the height sets the largest hexagon one photo still covers. The hexagon size then sets how many photo stops, flights and minutes the field takes.

## Footprint and hexagon

A downward camera with fields of view $\text{FOV}_h$ and $\text{FOV}_v$ at height $h$ sees a rectangle

$$
W = 2h\tan\frac{\text{FOV}_h}{2}, \qquad H = 2h\tan\frac{\text{FOV}_v}{2}
$$

A hexagon of circumradius $r$, flat side down, is $2r$ wide and $\sqrt{3}\,r$ tall. It fits in the photo, with a share $m$ kept free for the drone's drift while it hovers, when

$$
r \le (1 - m)\,\min\!\left(\frac{W}{2},\ \frac{H}{\sqrt{3}}\right)
$$

The QDrone 2's downward camera is taken as $\text{FOV}_h = 70°$, the value case 14's survey uses. At the 640 × 480 photo size case 12 asks for, that gives $\text{FOV}_v = 55.4°$. With $m = 0.15$, the largest hexagon is $r = 0.52\,h$. At the 1.5 m the drones fly at, that is $r = 0.77$ m, half as wide again as the 0.5 m hexagons used so far.

For each height the script takes the largest hexagon that fits and plans the field with it (case 14's planner on case 14's overview photo, 0.3 m fence clearance). The flying time is for one drone: the tour at 1 m/s, 2 s per photo stop (1 s hover, 1 s braking), and the climb and descent of every flight at 0.5 m/s.

## Results

| height | hexagon radius | cm per pixel | test field: hexagons, flights, minutes | real field: hexagons, flights, minutes |
|---|---|---|---|---|
| 0.75 m | 0.39 m | 0.16 | 346, 9, 16.3 | 589, 17, 27.6 |
| 1.0 m | 0.52 m | 0.22 | 197, 7, 10.3 | 331, 14, 17.5 |
| **1.5 m** (flying height so far) | **0.77 m** | 0.33 | **91, 5, 5.7** | **149, 8, 9.2** |
| 2.0 m | 1.03 m | 0.44 | 54, 4, 4.1 | 86, 6, 6.4 |
| 2.5 m | 1.29 m | 0.55 | 35, 3, 3.1 | 57, 5, 5.0 |
| 3.0 m | 1.55 m | 0.66 | 24, 2, 2.4 | 41, 4, 4.3 |

![Photo stops against height](charts/footprint_1_hexagons.png)

![Flying time against height](charts/footprint_2_time.png)

![Flights against height](charts/footprint_3_flights.png)

- Photo stops fall with the square of the height, since the hexagon's area grows with $h^2$: 346 stops at 0.75 m against 91 at 1.5 m on the test field.
- At the drones' 1.5 m, a photo covers a 0.77 m hexagon. The 0.5 m hexagons used so far overlap their neighbours' photos by a lot: 210 stops where 91 would do (test field), and 356 where 149 would do (real field). Choosing the hexagon from the camera would cut the photo stops by more than half.
- The price is detail: each pixel covers 0.33 cm at 1.5 m and 0.66 cm at 3 m, and the field's edge is covered less well by big hexagons (fewer of them fit against the fence).
- So the planner's question becomes: what's the lowest resolution the farmer can work with? That fixes the height, and the height fixes the hexagon.

## Run

```
python cases/18_camera_footprint/footprint.py
python cases/18_camera_footprint/footprint.py --heights 1 1.5 2 --margin 0.1
```

## Limits

- The 70° field of view is case 14's assumption. With the camera's real value, the same formula gives the hexagon.
- The scene is the QLabs farm at 0.25 m per field unit, so the centimetres per pixel are for that small field. The ratios between the heights carry over.
- The other cases still use the 0.5 m hexagons, so their results stay comparable with each other.
