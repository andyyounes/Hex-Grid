# Hexagon path planning for agricultural drones

A field is covered by a hexagon grid. The centre of every hexagon is a waypoint where the
drone stops. No-go zones (lakes, steep terrain) are found by segmentation and the hexagons
they cover are removed. On what is left, this project asks four questions:

1. **Grid placement:** how should the grid be shifted and twisted so the most hexagons fit in one path?
2. **Start to goal:** which planner finds the route around no-go zones with the least work? (Dijkstra, A\*, D\* Lite, BFS, greedy best-first)
3. **Coverage:** what is the shortest single path that stops at every free hexagon? (TSP heuristics)
4. **Battery:** if one charge is not enough, how should the field be split into flights?

Everything runs on two fields: a generated test field, and a real field taken from my
segmentation heatmap of a drone photo (see [Real field](#real-field-from-my-segmentation-heatmap)).

This continues my earlier experiments (`Test_13(TSP).py`, `test_12(works).py` and the
genetic algorithm in `Test_7.2_ga.py`). The grid generation, the custom fence and the
nearest-neighbour idea come from those files.

![Routes](routes.png)
![Comparison](comparison.png)

## Run

```bash
pip install numpy pillow matplotlib
python make_visuals.py          # runs everything: results.json, routes.png, comparison.png, index.html
python hex_path_planning.py     # numbers only, printed as tables
python plot_results.py --show   # matplotlib windows

# real field, from the segmentation heatmap
cd real_field
python ../hex_path_planning.py --heatmap segmentation_heatmap.jpg --field-size 80 --battery 250 --budget 120 --out results_real.json
python ../plot_results.py --results results_real.json --prefix real_
python make_mask_preview.py
```

Options for `hex_path_planning.py`:

| Option | What it does |
|---|---|
| `--mask my_mask.png` | use your own segmentation mask (white = no-go) instead of the built-in test field |
| `--battery 180` | flight length one charge allows |
| `--no-optimize` | keep the original grid placement |
| `--heatmap heatmap.jpg` | segmentation heatmap over a drone photo: red/orange = no-go, dark border = outside the photo |
| `--field-size 80` | field width in units (the hexagon radius is 2) |
| `--budget 250` | placements each search method may try |

`index.html` opens in any browser: toggle each route, and tap a hexagon to plan A\* to it.

## How it works

**Grid.** Honeycomb centres as in `Test_13`, twisted by the hexagon and grid twist angles (60 + 60 degrees), then moved over the field. Hexagons whose centre lies inside the fence are waypoints.

**No-go zones.** The test field has an RGB image and an elevation map. Water is segmented by colour (blue clearly above red and green). Steep terrain is where the slope of the elevation map is above 0.35. A hexagon is no-go if 30% or more of it is no-go, and an edge between two neighbouring hexagons is removed if the straight line between their centres crosses a no-go pixel. A real field can be plugged in with `--mask`.

**Graph.** Free hexagon centres are nodes. Neighbouring hexagons (centres sqrt(3) x radius apart) are joined by an edge.

**Flying over no-go zones.** The drone goes around no-go zones. It only flies over one when there is no other way, which is when a pocket of hexagons is walled in by no-go zones. A run where flying over is always allowed is included for comparison.

## The math

**Hexagon grid.** With hexagon radius $r$, column $j$ and row $i$:

$$x_{ij} = 1.5\,r\,j, \qquad y_{ij} = \sqrt{3}\,r\,i + (j \bmod 2)\,\frac{\sqrt{3}}{2}\,r$$

then every centre is twisted by $\theta = \theta_{hex} + \theta_{grid} + \phi$ and shifted by $(s_x, s_y)$:

$$\begin{pmatrix} x' \\ y' \end{pmatrix} = \begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix} \begin{pmatrix} x \\ y \end{pmatrix} + \begin{pmatrix} s_x \\ s_y \end{pmatrix}$$

Neighbouring centres are $d = \sqrt{3}\,r$ apart.

**Grid placement.** The lattice repeats after one period and after a 60 degree twist, so the search space is

$$(u, v) \in [0, 1)^2, \quad \phi \in [0^\circ, 60^\circ), \qquad (s_x, s_y) = R(\theta)\,(1.5\,r\,u,\ \sqrt{3}\,r\,v)$$

$$\max_{u, v, \phi} \; N(u, v, \phi) = \big|\,\text{largest connected set of free hexagons inside the fence}\,\big|$$

Among placements with the most hexagons, those within 2 percentage points of the best border coverage are kept, and the one with the shortest coverage path wins.

**Edge coverage.** Every point of the field belongs to the hexagon of its nearest grid centre $c(p)$. With $F$ the free area inside the fence and $W$ the waypoints the drone stops at:

$$\text{coverage} = \frac{\big|\{p \in F : c(p) \in W\}\big|}{|F|}$$

The border coverage is the same ratio for the strip of $F$ within one hexagon radius $r$ of the fence, where coverage is usually lost.

**No-go hexagons.** For a hexagon $h$ with sample points $S_h$ and segmentation mask $M$ (1 = no-go):

$$\text{no-go}(h) \iff \frac{1}{|S_h|} \sum_{p \in S_h} M(p) \ \ge\ 0.3$$

Water: $B > R + 40$ and $B > G + 20$. Steep: $\lVert \nabla z \rVert > 0.35$ for elevation $z$.

**Shortest route (Dijkstra, A\*).** Edge weight $w(a,b) = \lVert p_a - p_b \rVert$. Dijkstra relaxes

$$g(v) \leftarrow \min\big(g(v),\ g(u) + w(u, v)\big)$$

and opens nodes in order of $g$. A\* opens them in order of

$$f(n) = g(n) + h(n), \qquad h(n) = \lVert p_n - p_{goal} \rVert$$

$h$ never overestimates, so A\* still returns the shortest route. Greedy best-first uses $f(n) = h(n)$ only.

**D\* Lite.** Searches from the goal. For each node it keeps $g(s)$ and the one-step lookahead

$$rhs(s) = \min_{s' \in \text{succ}(s)} \big(c(s, s') + g(s')\big)$$

and opens nodes in order of the key

$$k(s) = \big[\min(g(s), rhs(s)) + h(s_{start}, s) + k_m,\ \ \min(g(s), rhs(s))\big]$$

When a new no-go zone sets some $c(s, s') = \infty$, only the nodes whose $g \ne rhs$ are opened again.

**Coverage path (TSP).** With $D_{ab}$ the shortest-route distance between waypoints $a$ and $b$ (around no-go zones), find the closed order $\pi$ of all $n$ free waypoints that minimises

$$L(\pi) = \sum_{k=1}^{n} D_{\pi_k \pi_{k+1}}, \qquad \pi_{n+1} = \pi_1$$

Every stop needs at least one hexagon step, so

$$L(\pi) \ \ge\ n\,\sqrt{3}\,r$$

A path that reaches this bound is optimal. 2-opt reverses the segment $\pi_i \dots \pi_k$ when

$$\Delta = D_{\pi_{i-1}\pi_k} + D_{\pi_i\pi_{k+1}} - D_{\pi_{i-1}\pi_i} - D_{\pi_k\pi_{k+1}} < 0$$

and Or-opt moves a chain of 1 to 3 waypoints to the place where it adds the least length.

**Battery.** With base $b$ and battery range $B$, every flight (a run of waypoints $f_1 \dots f_m$) must satisfy

$$D_{b f_1} + \sum_{k=1}^{m-1} D_{f_k f_{k+1}} + D_{f_m b} \ \le\ B$$

Splitting one tour into flights is solved by dynamic programming over cut points, minimising (number of flights, total distance):

$$C(j) = \min_{i \le j,\ \text{flight}(i..j) \le B} \Big( C(i-1) + \text{flight}(i..j) \Big)$$

The base is the hexagon with the smallest worst-case distance: $b = \arg\min_a \max_c D_{ac}$.

## Which algorithm to use

Picked by the measured results below, on the same field:

| Problem | Pick | Why |
|---|---|---|
| Grid placement | grid search | reached the best count first on both fields (136 and 404) |
| Start to goal | A\* | shortest route with about a quarter of Dijkstra's work |
| Replanning | D\* Lite | on the real field (405 hexagons) its repair opened 5 and 7 hexagons, against 84 and 67 for A\* from scratch; on the small test field A\* was as cheap |
| Coverage path | 2-opt + Or-opt, started from nearest neighbour or lawnmower rows | reaches the lower bound on the test field and is within 5% of it on the real field; run both starts and keep the shorter |
| Battery | sweep subzones | one charge fewer than splitting the single tour |

## Results (built-in test field, radius 2, battery 180)

### 1. Grid placement: most hexagons in one path

The grid repeats itself after one lattice step and after a 60 degree twist, so the search only covers shifts inside one period and twists from 0 to 60 degrees. Score = free hexagons one path can reach; among the best, placements within 2 points of the best border coverage are kept and the shortest coverage path wins. Every method had 250 tries.

| Placement | Hexagons in one path | Coverage path | Hexagons per 100 units | Area covered | Border strip covered |
|---|---|---|---|---|---|
| Original (`Test_13`) | 130 | 478.0 | 27.2 | 89.4% | 77.0% |
| Optimized (shift -3.54, 0.24, twist +12.1 deg) | **136** | **471.1** | **28.9** | **92.8%** | **86.0%** |

| Search method | Best | Found after |
|---|---|---|
| Grid search | 136 | 52 tries |
| Genetic algorithm | 136 | 64 tries |
| Monte Carlo | 136 | 220 tries |

All three reach the same 136, which suggests it is the most this field allows. Grid search got there first.

### 2. Start to goal (going around no-go zones)

| Planner | Route length | Hexagons opened |
|---|---|---|
| Dijkstra | 58.9 | 123 |
| A\* | 58.9 | 33 |
| D\* Lite | 58.9 | 67 |
| BFS | 58.9 | 116 |
| Greedy best-first | 58.9 | 18 |

All five find the shortest route here. A\* opens about a quarter of what Dijkstra opens. Greedy best-first opens the fewest, but it does not guarantee the shortest route on every field. D\* Lite searches backwards from the goal, which costs more on the first plan; its job is the next case.

### 3. Replanning mid-flight

The drone flies 30% of the way, then finds a new no-go zone on its route.

| New no-go zone | D\* Lite repair | A\* from scratch | Dijkstra from scratch |
|---|---|---|---|
| 1 hexagon | 30 opened | 22 opened | 127 opened |
| 7 hexagons | 78 opened | 59 opened | 75 opened |

All three find the same new route. On a field this small, A\* from scratch is as cheap as D\* Lite's repair. D\* Lite pays off on large maps with many small changes, which is the next thing to test.

### 4. Coverage: one path over all 136 hexagons

| Method | Path length | Hexagons visited twice |
|---|---|---|
| Nearest neighbour | 571.6 | 29 |
| Nearest neighbour + 2-opt | 488.4 | 5 |
| **Nearest neighbour + 2-opt + Or-opt** | **471.1** | **0** |
| Boustrophedon (lawnmower rows) | 665.1 | 56 |
| Boustrophedon + 2-opt + Or-opt | 478.0 | 2 |
| Flying over no-go zones allowed | 471.1 | 0 |
| Old method (`Test_13`: straight-line nearest neighbour on the original grid) | 609.6 | 4 legs fly over a no-go zone |

The lower bound is 471.1: every stop needs at least one hexagon step (sqrt(3) x radius). Nearest neighbour + 2-opt + Or-opt reaches it, so that path is the shortest possible: every move is one hexagon step and no hexagon is visited twice. Flying over no-go zones gains nothing here.

The lawnmower pattern used by farm machinery does badly on its own because the no-go zones cut its rows and every cut costs a detour.

### 5. Battery: splitting the field into flights

The base (take-off and charging point) is the hexagon with the smallest worst-case distance to every other hexagon.

| Method | Flights | Total distance |
|---|---|---|
| Subzones by sweep, going around | 3 (48, 43, 44 hexagons) | 520 |
| Subzones by sweep, flying over allowed | 3 (48, 46, 41 hexagons) | 505 |
| One tour split at recharges | 4 (40, 45, 47, 3 hexagons) | 520 |

**Sweep:** hexagons are sorted by angle around the base and added to the current flight while its round trip still fits one charge. **One tour split at recharges:** the best single path is cut into flights by dynamic programming, fewest charges first. That idea comes from Alyassi et al., *Autonomous Recharging and Flight Mission Planning for Battery-Operated Autonomous Drones* (IEEE T-ASE, 2023). On this field the sweep needs one charge less.

## Real field (from my segmentation heatmap)

I no longer have the original drone photo, only the segmentation heatmap laid over it (`real_field/segmentation_heatmap.jpg`). The no-go zones are read straight from that heatmap:

1. The old hexagon lines drawn on the image are removed (white pixels are filled from their neighbours).
2. Red, orange and yellow (hue up to 75 degrees, saturation above 0.38, brightness above 0.3) is no-go. Holes inside each no-go area are filled.
3. The dark border around the photo is outside the field. The field outline is the convex hull of the photo.
4. The image is padded to a square so the field is not stretched, and scaled to 80 units wide (hexagon radius 2).

![Mask](real_field/mask_preview.png)
![Real routes](real_field/real_routes.png)
![Real comparison](real_field/real_comparison.png)

| | Result |
|---|---|
| Hexagons in the field | 466, of which 61 are no-go and 405 free |
| Grid placement | original 403 hexagons in one path, optimized **404** (grid search; Monte Carlo 402, GA 399) |
| Edge coverage | area 90.1% → 90.3%; border strip 74.3% → 69.3% (the extra hexagon comes at the cost of the border) |
| Start to goal | every planner finds 86.6; A\* and D\* Lite opened 164, Dijkstra 400, BFS 398, greedy best-first 27 |
| Replanning, 1 new no-go hexagon | D\* Lite repair 5 opened, A\* 84, Dijkstra 398 |
| Replanning, 7 new no-go hexagons | D\* Lite repair 7 opened, A\* 67, Dijkstra 390 |
| Coverage path, going around | lawnmower + 2-opt + Or-opt **1465.3**, 16 repeats; nearest neighbour + 2-opt + Or-opt 1467.6, 17 repeats (lower bound 1403.0); nearest neighbour alone 1962.9 |
| Coverage path, flying over allowed | 1413.7, close to the lower bound |
| Forced fly-overs | 1 hexagon is walled in by no-go zones, so the path flies over a zone twice to reach it |
| Old method (`Test_13`) | 1765.5, with 42 legs flying over no-go zones |
| Battery 250 per charge | sweep, going around: 7 flights, 1696; sweep, flying over: 7 flights, 1552; one tour split: 8 flights, 1729 |

On the real field, the no-go zones are scattered, so going around them costs about 4% over flying across. D\* Lite is the clear pick for replanning here: it repairs the route with about a tenth of the work A\* needs to start over.

## What was fixed from the earlier code

- `distance_between_points` used `*2` instead of `**2`, so nearest neighbour picked the wrong waypoints.
- The tour was planned on `rotated_center_x` (one twist) but the grid was drawn with `grid_center_x` (two twists), so the tour was on different points.
- The tour ignored no-go zones and flew straight over them.
- The plotted tour dropped its last waypoint.
- `analyze_grid` reported the last counted waypoint as the "optimal placement".
- `Circle.contains_point` compares screen coordinates, so the no-go check was wrong once the circle was on the axes.
- In `hex_grid.py`, `linear_sum_assignment` is not a TSP solver: with zero distances on the diagonal it returns the waypoints in their original order.
- The genetic algorithm parameters were defined but never used. The GA now runs as one of the placement searches.

## Next steps

- Run it on the original drone photo with a fresh segmentation, and with a hexagon size matched to the camera footprint.
- Energy instead of distance: wind makes a leg cost more one way than the other, which turns the coverage problem into an asymmetric TSP (as in the Alyassi et al. paper).
- Several drones sharing a few charging pads, which becomes a scheduling problem (DClEVerNet, below, is a learning-based approach to charging schedules).
- Move the chosen planner into a real-world drone simulator.

## References

- E. W. Dijkstra, "A note on two problems in connexion with graphs," *Numerische Mathematik*, vol. 1, pp. 269–271, 1959.
- P. E. Hart, N. J. Nilsson and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Transactions on Systems Science and Cybernetics*, vol. 4, no. 2, pp. 100–107, 1968. (A\*)
- A. Stentz, "Optimal and efficient path planning for partially-known environments," *IEEE ICRA*, 1994. (D\*)
- S. Koenig and M. Likhachev, "D\* Lite," *AAAI Conference on Artificial Intelligence*, pp. 476–483, 2002.
- G. A. Croes, "A method for solving traveling-salesman problems," *Operations Research*, vol. 6, no. 6, pp. 791–812, 1958. (2-opt)
- I. Or, "Traveling salesman-type combinatorial problems and their relation to the logistics of regional blood banking," PhD thesis, Northwestern University, 1976. (Or-opt)
- H. Choset, "Coverage of known spaces: the boustrophedon cellular decomposition," *Autonomous Robots*, vol. 9, pp. 247–253, 2000.
- B. E. Gillett and L. R. Miller, "A heuristic algorithm for the vehicle-dispatch problem," *Operations Research*, vol. 22, no. 2, pp. 340–349, 1974. (sweep)
- J. E. Beasley, "Route first—cluster second methods for vehicle routing," *Omega*, vol. 11, no. 4, pp. 403–408, 1983. (splitting one tour into flights)
- R. Alyassi, M. Khonji, A. Karapetyan, S. C.-K. Chau, K. Elbassioni and C.-M. Tseng, "Autonomous recharging and flight mission planning for battery-operated autonomous drones," *IEEE Transactions on Automation Science and Engineering*, vol. 20, no. 2, 2023. doi:10.1109/TASE.2022.3175565
- B. Alshehhi, A. Karapetyan, K. Elbassioni, S. C.-K. Chau and M. Khonji, "DClEVerNet: deep combinatorial learning for efficient EV charging scheduling in large-scale networked facilities," *ACM e-Energy '23*, 2023. doi:10.1145/3575813.3595205
- J. H. Holland, *Adaptation in Natural and Artificial Systems*, University of Michigan Press, 1975. (genetic algorithms)
- N. Metropolis and S. Ulam, "The Monte Carlo method," *Journal of the American Statistical Association*, vol. 44, no. 247, pp. 335–341, 1949.

## Files

| File | What it does |
|---|---|
| `hex_path_planning.py` | grid, segmentation, graph, all planners, placement search, battery split, results |
| `plot_results.py` | matplotlib charts: `routes.png`, `comparison.png` |
| `make_visuals.py` | runs everything and builds `index.html` |
| `results.json` | all numbers and routes from the last test-field run |
| `real_field/` | heatmap, mask preview, real-field results and charts |
