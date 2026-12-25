# Hex-Grid: hexagon path planning for agricultural drones

A field is covered by a hexagon grid. The centre of every hexagon is a waypoint where the
drone stops. No-go zones (shrubs, buildings, anything the segmentation marks) remove the
hexagons they cover. On what is left, this project answers:

1. **Grid placement:** how should the grid be shifted and twisted so the most hexagons fit in one path, including along the fence edge?
2. **Start to goal:** which planner finds the route around no-go zones with the least work? (Dijkstra, A\*, D\* Lite, BFS, greedy best-first)
3. **Replanning:** what happens when a new no-go zone appears mid-flight?
4. **Coverage:** what is the shortest single path that stops at every free hexagon? (TSP heuristics)
5. **Battery:** how should the field be split into flights when one charge is not enough?
6. **Soft no-go costs:** how much distance should the drone spend to stay away from risky (but passable) ground?
7. **Energy and turns:** which coverage path uses the least energy once every turn costs battery?
8. **Emergency stops:** how many charges does the field take with a battery reserve kept for emergencies, and how far is the drone ever from a safe place to land?
9. **Exact optimum:** how far are the coverage heuristics from the best possible tour? (integer linear programming)
10. **Grid by the mission:** does choosing the grid by battery flights and energy, instead of by hexagon count, give a cheaper mission?
11. **Segmentation uncertainty:** how much coverage does the drone give up to keep the chance of stopping on no-go ground low?
12. **Border walk, two fences, reinforcement learning:** other ways to place the grid, from my mentor's notes and my multi-fence work.
13. **Missions:** the planned flights as files a simulator or a real drone can fly.

Both fields come from the same reference: my drone photo and its segmentation heatmap.

A short research summary, with the methods compared, the best one for each question and references, is in [RESEARCH_SUMMARY.md](RESEARCH_SUMMARY.md).

## Cases

Each case has its own folder with its results, charts and a short README.

| Folder | What it tries |
|---|---|
| [`cases/01_test_field`](cases/01_test_field) | every planner on a generated field modelled on my drone photo (dirt roads, shrubs, a vegetation patch, a building), segmented from its colours |
| [`cases/02_real_field`](cases/02_real_field) | every planner on a real field, read from my segmentation heatmap of a drone photo |
| [`cases/03_soft_no_go`](cases/03_soft_no_go) | risk-weighted routes: distance against risk, on both fields |
| [`cases/04_energy_turns`](cases/04_energy_turns) | coverage paths optimized for energy (length + turning), an emergency battery reserve and safe landing spots, on both fields |
| [`cases/05_exact_solver`](cases/05_exact_solver) | the coverage tour solved exactly (ILP), to measure how far the heuristics are from the optimum |
| [`cases/06_mission_placement`](cases/06_mission_placement) | the grid chosen by battery flights and energy instead of hexagon count (new idea 1) |
| [`cases/07_uncertainty`](cases/07_uncertainty) | coverage planned with the segmentation's no-go probability, trading coverage for risk (new idea 2) |
| [`cases/08_border_walk`](cases/08_border_walk) | a hexagon pinned to points along the fence, with the twist varied at each one |
| [`cases/09_two_fences`](cases/09_two_fences) | two fenced fields: one shared grid against a grid per field, one tour over both |
| [`cases/10_rl_placement`](cases/10_rl_placement) | reinforcement learning (REINFORCE) for grid placement, against grid search, Monte Carlo and GA |
| [`cases/11_mission_export`](cases/11_mission_export) | every flight as a QGroundControl plan and an ArduPilot waypoint file, ready for SITL and Gazebo |
| [`cases/12_qdrone_sim`](cases/12_qdrone_sim) | every flight flown by a Quanser QDrone 2 in QLabs (or a stand-in drone) with a PID position controller, stopping at each hexagon centre; flight times fitted to the energy model |
| [`cases/13_multi_drone`](cases/13_multi_drone) | 2 to 4 QDrones flying the flights at once, kept apart by planned departure times and height layers |
| [`cases/14_onsite_planning`](cases/14_onsite_planning) | planning on site in a farm scene (grass, wooden fence, trees and lakes as no-go, buildings, roads, mountains): the drone climbs, takes one overview photo, segments it, plans while it hovers with a planning window (lawnmower, spiral and nearest-neighbour tours compared), then flies with a live map |
| [`cases/15_fleet_auction`](cases/15_fleet_auction) | several drones: the scout photographs and plans, each drone gets its own zone, they keep apart by height and clear climb columns, and the others take over a broken drone's work by auction |
| [`cases/16_charging`](cases/16_charging) | charging on the pads instead of battery swaps, with fewer chargers than drones: charge only what the next flight needs, and book flights and chargers together |
| [`cases/17_scenarios`](cases/17_scenarios) | seven scenarios and how the drones coordinate: a tractor crossing the field, a radio shadow, one charger for five drones, rising wind, a tired battery, hotspots first, and dusk with sun glare |
| [`cases/18_camera_footprint`](cases/18_camera_footprint) | the hexagon size from the camera's footprint at each flying height, and what it does to photo stops, flights and minutes |
| [`cases/19_learned_segmentation`](cases/19_learned_segmentation) | a small calibrated segmentation model: per hexagon, how much of it is no-go and how unsure the model is (glare), kept apart |
| [`cases/20_rl_new_fields`](cases/20_rl_new_fields) | a reinforcement learning placement policy that reads the field and is tested on fields it never saw (it doesn't beat random yet) |
| [`cases/21_gazebo`](cases/21_gazebo) | Gazebo worlds of both fields for ArduPilot SITL, lined up with case 11's GPS missions, and a script that flies and logs them |
| [`cases/22_cbba`](cases/22_cbba) | full CBBA with bundles: drones bid on several flights at once and agree hop by hop when each only hears its neighbours |
| [`cases/23_wind_atsp`](cases/23_wind_atsp) | wind as an asymmetric TSP: why the tour's order doesn't matter in a steady wind, and the battery split does |
| [`cases/24_cnn_placement`](cases/24_cnn_placement) | a convolutional network that sees the field at hexagon scale and picks the grid placement (no better than random on new fields yet) |

![Optimized coverage path on the test field](cases/01_test_field/charts/routes_2_after.png)

## In pictures

A tour of the project, from the field photo to a fleet of drones in QLabs. Each case folder has the details.

### The fields and their no-go zones

| **Test field, modelled on my drone photo** | **Its segmentation: no-go in red** |
|---|---|
| ![Test field, modelled on my drone photo](cases/01_test_field/charts/field_preview_1_field.png) | ![Its segmentation: no-go in red](cases/01_test_field/charts/field_preview_2_segmentation.png) |
| **Real field: my segmentation heatmap** | **The no-go mask taken from it** |
| ![Real field: my segmentation heatmap](cases/02_real_field/charts/mask_preview_1_heatmap.png) | ![The no-go mask taken from it](cases/02_real_field/charts/mask_preview_3_no_go_mask.png) |

### Placing the grid and planning the routes

| **Original grid** | **Optimized grid: 221 → 235 hexagons in one path** |
|---|---|
| ![Original grid](cases/01_test_field/charts/routes_1_before.png) | ![Optimized grid: 221 → 235 hexagons in one path](cases/01_test_field/charts/routes_2_after.png) |
| **Start to goal: Dijkstra, A*, D* Lite, BFS, greedy** | **Replanning when new no-go zones appear** |
| ![Start to goal: Dijkstra, A*, D* Lite, BFS, greedy](cases/02_real_field/charts/routes_3_start_to_goal.png) | ![Replanning when new no-go zones appear](cases/02_real_field/charts/routes_4_replanning.png) |
| **The coverage path cut into battery flights** | **Soft no-go costs: keeping away from risky ground** |
| ![The coverage path cut into battery flights](cases/02_real_field/charts/routes_5_battery.png) | ![Soft no-go costs: keeping away from risky ground](cases/03_soft_no_go/charts/real_field_soft_no_go_1_routes.png) |

### Energy, safety and the exact optimum

| **Lowest-energy path: far fewer turns** | **Safe landing hexagons for emergency stops** |
|---|---|
| ![Lowest-energy path: far fewer turns](cases/04_energy_turns/charts/real_field_energy_turns_3_lowest_energy_path.png) | ![Safe landing hexagons for emergency stops](cases/04_energy_turns/charts/real_field_emergency_stops_1_safe_landing.png) |
| **Exact optimum (integer programming) on the test field** | **Choosing the grid by the mission, not the count** |
| ![Exact optimum (integer programming) on the test field](cases/05_exact_solver/charts/test_field_exact_2_full_field.png) | ![Choosing the grid by the mission, not the count](cases/06_mission_placement/charts/real_field_mission_2_mission_choice.png) |

### New ideas: uncertainty, the border, two fences and learning

| **No-go probability per hexagon** | **Partly no-go against unsure, under sun glare** |
|---|---|
| ![No-go probability per hexagon](cases/07_uncertainty/charts/real_field_uncertainty_2_probability_map.png) | ![Partly no-go against unsure, under sun glare](cases/19_learned_segmentation/charts/test_field_dusk_glare_partly_vs_unsure.png) |
| **Every placement: hexagons against border coverage** | **Two fences, a grid for each** |
| ![Every placement: hexagons against border coverage](cases/08_border_walk/charts/real_field_border_walk_3_pareto.png) | ![Two fences, a grid for each](cases/09_two_fences/charts/two_fences_2_grid_per_fence.png) |
| **Hexagon size from the camera footprint** | **A placement policy tested on fields it never saw** |
| ![Hexagon size from the camera footprint](cases/18_camera_footprint/charts/footprint_1_hexagons.png) | ![A placement policy tested on fields it never saw](cases/20_rl_new_fields/charts/new_fields.png) |

### Flying it in Quanser QLabs

| **My QDrone 2 flying the route in QLabs** | **The PID position controller on a whole mission** |
|---|---|
| ![My QDrone 2 flying the route in QLabs](docs/images/qlabs_qdrone2_flying.png) | ![The PID position controller on a whole mission](cases/12_qdrone_sim/charts/controller_3_mission.png) |
| **On site: the drone's one overview photo** | **Segmented on the spot** |
| ![On site: the drone's one overview photo](cases/14_onsite_planning/out/simulate/charts/onsite_test_field_1_photo.png) | ![Segmented on the spot](cases/14_onsite_planning/out/simulate/charts/onsite_test_field_2_segmentation.png) |
| **Planned while it hovers** | **The flown trajectory in 3D** |
| ![Planned while it hovers](cases/14_onsite_planning/out/simulate/charts/onsite_test_field_3_plan.png) | ![The flown trajectory in 3D](cases/14_onsite_planning/out/simulate/charts/trajectory_real_field_3_3d.png) |

### Several drones working together

| **3 drones in QLabs: 235 of 235 hexagons in 4.6 min** | **6 drones in QLabs sharing the field** |
|---|---|
| ![3 drones in QLabs: 235 of 235 hexagons in 4.6 min](docs/images/qlabs_3_drones_live_map.png) | ![6 drones in QLabs sharing the field](docs/images/qlabs_6_drones_live_map.png) |
| **A drone breaks: the others take its work by auction** | **Three drones kept apart by time and height** |
| ![A drone breaks: the others take its work by auction](cases/15_fleet_auction/out/kinematic/charts/fault_map_real_field_4_zones_auction.png) | ![Three drones kept apart by time and height](cases/13_multi_drone/charts/three_drones_real_field_2_paths.png) |
| **Sharing one charger: charge only what the next flight needs** | **Seven scenarios: baseline against coordinated** |
| ![Sharing one charger: charge only what the next flight needs](cases/16_charging/charts/test_field_3d_1p_partial.png) | ![Seven scenarios: baseline against coordinated](cases/17_scenarios/charts/compare.png) |

### Scenarios and Gazebo

| **A tractor crosses the field: drones reroute and revisit** | **Rising wind: flights re-cut so none eats the reserve** |
|---|---|
| ![A tractor crosses the field: drones reroute and revisit](cases/17_scenarios/charts/test_field_tractor_coordinated.png) | ![Rising wind: flights re-cut so none eats the reserve](cases/17_scenarios/charts/test_field_wind_coordinated.png) |
| **Dusk and glare: two photos merged** | **The Gazebo world with the GPS missions on it** |
| ![Dusk and glare: two photos merged](cases/17_scenarios/charts/real_field_dusk.png) | ![The Gazebo world with the GPS missions on it](cases/21_gazebo/worlds/real_field_top_view.png) |

## Demo

[`demo/index.html`](demo/index.html) opens in any browser, with no install. Load one of the two example fields or upload your own image: the page finds the no-go zones from the colours, lays the hexagon grid over the field, finds the grid with the most hexagons, and plans one closed route around the no-go zones. Sliders set the hexagon size, twist and shift. `python demo/build_demo.py` rebuilds it after changing `demo/template.html`.

## Run

```bash
pip install numpy pillow matplotlib highspy networkx
python run_cases.py                 # runs cases 1-4 into cases/
python cases/05_exact_solver/exact_tsp.py                 # each of cases 5-11 has its own script
python cases/06_mission_placement/mission_placement.py
python cases/07_uncertainty/uncertainty.py
python cases/08_border_walk/border_walk.py
python cases/09_two_fences/two_fences.py
python cases/10_rl_placement/rl_placement.py
python cases/plot_new_cases.py                            # charts for cases 5-10
python cases/11_mission_export/export_missions.py         # mission files
python cases/12_qdrone_sim/qdrone_missions.py --backend kinematic   # or --backend qlabs with QLabs open
python cases/12_qdrone_sim/analyse.py --backend kinematic
python cases/12_qdrone_sim/controller_test.py            # P against PID
python cases/13_multi_drone/coordinate.py                 # several drones at once
python cases/13_multi_drone/plot_fleet.py
python cases/14_onsite_planning/plan_onsite.py            # plan from one overview photo, then fly
python cases/15_fleet_auction/auction.py                  # share the flights by auction, with and without a fault
python cases/15_fleet_auction/plot_auction.py
python cases/16_charging/charging.py                       # charging, fewer chargers than drones
python cases/17_scenarios/scenarios.py                     # the seven scenarios, baseline against coordinated
python cases/18_camera_footprint/footprint.py              # hexagon size from the flying height
python cases/19_learned_segmentation/learned_seg.py        # calibrated segmentation, partly no-go against unsure
python cases/20_rl_new_fields/rl_new_fields.py             # a placement policy for new fields
python cases/21_gazebo/gazebo_world.py                     # Gazebo worlds (then fly_missions.py, see its README)
python cases/22_cbba/cbba.py                               # CBBA with bundles against the one-flight auction
python cases/23_wind_atsp/wind_atsp.py                     # wind as an asymmetric TSP
python cases/24_cnn_placement/cnn_placement.py             # a CNN picks the grid placement
python cases/17_scenarios/plot_scenarios.py
python hex_path_planning.py         # test field only, numbers printed as tables
python plot_results.py --show       # charts for results.json in matplotlib windows
```

Options for `hex_path_planning.py`:

| Option | What it does |
|---|---|
| `--heatmap heatmap.jpg` | segmentation heatmap over a drone photo: red, orange and yellow = no-go, dark border = outside the photo |
| `--mask my_mask.png` | a plain no-go mask instead (white = no-go) |
| `--field-size 80` | field width in units (the hexagon radius is 2) |
| `--battery 180` | flight length one charge allows |
| `--turn-cost 2` | energy of turning one radian, in distance units |
| `--budget 250` | grid placements each search method may try |
| `--no-optimize` | keep the original grid placement |

`cases/01_test_field/index.html` opens in any browser: toggle each route, and tap a hexagon to plan A\* to it.

## Why hexagons

The drone's camera sees roughly a circle of radius $r$ under it, so each waypoint covers a disc. The question is how to place the discs so the whole field is seen with as few stops as possible.

1. **Circles alone leave gaps.** Discs can't tile a plane, so they either leave strips unseen or overlap. What matters is the shape of the cell each disc is responsible for. Only three regular shapes tile the plane: triangles, squares and hexagons. The hexagon is the one closest to a circle.

2. **Fewest waypoints for the same camera.** The largest regular cell that fits inside a disc of radius $r$ has area

$$A_{\text{tri}} = \tfrac{3\sqrt{3}}{4}\,r^2 \approx 1.30\,r^2, \qquad A_{\text{square}} = 2\,r^2, \qquad A_{\text{hex}} = \tfrac{3\sqrt{3}}{2}\,r^2 \approx 2.60\,r^2$$

Waypoints per unit area is $1/A$, so a hexagonal grid needs $1 - 2/2.60 \approx 23\%$ fewer stops than a square grid and half as many as a triangular one. Put another way, the covering density (disc area divided by cell area) is $\pi / 2.60 \approx 1.21$ for hexagons against $\pi/2 \approx 1.57$ for squares, so far less ground is photographed twice. The hexagonal arrangement is the thinnest possible covering of the plane by equal circles (Kershner 1939).

3. **Every neighbour is the same distance away.** All six neighbours sit exactly $\sqrt{3}\,r$ away. A square grid has four neighbours at distance $s$ and four diagonal ones at $s\sqrt{2}$, which biases paths and makes "neighbour" ambiguous. Equal steps make the graph search and the coverage lower bound $n\sqrt{3}\,r$ clean.

4. **Gentler turns.** Moving between hexagon neighbours turns by multiples of 60 degrees instead of 90, which matters once turns cost energy (case 4).

5. **Least boundary for the area.** Hexagons divide a plane into equal cells with the shortest total edge length (the honeycomb theorem, Hales 2001), so cells hug an irregular fence and no-go boundary more closely than squares of the same area.

Hexagonal grids are standard in ecology sampling and in UAV coverage for the same reasons (Birch et al. 2007; Kadioglu et al. 2019, who found hexagonal paths shorter than square-grid paths on large areas).

## Problem formulation

**Grid.** Hexagon centres of radius $r$ form a lattice, shifted by $(u, v)$ inside one lattice period and twisted by $\varphi$:

$$c_{ij}(u, v, \varphi) = R(\varphi_0 + \varphi)\begin{pmatrix} 1.5\,r\,(j + u) \\ \sqrt{3}\,r\,(i + v) + (j \bmod 2)\,\tfrac{\sqrt{3}}{2}\,r \end{pmatrix} + c_0, \qquad (u, v) \in [0, 1)^2,\ \varphi \in [0°, 60°)$$

where $R$ is a rotation and $\varphi_0 = 120°$ is the hexagon and grid twist of the earlier code. Beyond one period or 60° the pattern repeats, so this covers every distinct placement.

**Waypoints.** With fence polygon $\Phi$ and no-go set $Z$ from the segmentation, the waypoints are $W = \{\, c \in \Phi : \text{less than 30\% of the hexagon at } c \text{ lies in } Z \,\}$. Two waypoints are joined when they are neighbours ($\sqrt{3}\,r$ apart) and the line between them misses $Z$. $D_{ij}$ is the shortest flight distance on that graph, and a straight line only where no detour exists.

**Placement problem.** Let $N(u, v, \varphi)$ be the number of waypoints one path can reach. Cases 1-2 solve

$$\max_{u, v, \varphi}\ N(u, v, \varphi)$$

with ties broken by border-strip coverage and tour length. Case 6 instead minimises the mission's battery flights and energy subject to $N \ge N_{\max} - 3$.

**Coverage problem.** Visit every waypoint once in a closed tour $\pi$ of minimum length, a travelling salesman problem on $D$:

$$\min_{\pi}\ \sum_{k=1}^{n} D_{\pi_k \pi_{k+1}}, \qquad \pi_{n+1} = \pi_1$$

As an integer linear program with $x_{ij} \in \{0, 1\}$ for each leg:

$$\min \sum_{i<j} D_{ij}\, x_{ij} \quad \text{s.t.} \quad \sum_{j} x_{ij} = 2\ \ \forall i, \qquad \sum_{i \in S,\, j \notin S} x_{ij} \ge 2\ \ \forall\, S \subset W,\ 2 \le |S| \le n - 2$$

**Energy and battery.** A tour's energy is $E(\pi) = L(\pi) + \beta \sum_k \theta_k$ with turn angles $\theta_k$, and with battery $B$ and reserve $\sigma$ every flight $F$ must satisfy $E(F) \le (1 - \sigma)\,B$.

## How it works

**Grid.** Honeycomb centres as in my earlier `Test_13`, twisted by the hexagon and grid twist angles (60 + 60 degrees), then moved over the field. Hexagons whose centre lies inside the field outline (the edge of the photo) are waypoints. Every honeycomb chart is drawn over the field it was planned on.

**No-go zones.** Test field: shrubs and vegetation are segmented with the excess green index $ExG = 2g - r - b$ on chromatic coordinates ($ExG > 0.08$), and the building by its red roof; dirt roads (bright, low saturation) are a soft cost, not blocked. Real field: red, orange and yellow in the heatmap are no-go (the old hexagon lines drawn on it are removed first). A hexagon is no-go if 30% or more of it is no-go, and an edge between two neighbouring hexagons is removed if the line between their centres crosses a no-go pixel.

**Graph.** Free hexagon centres are nodes. Neighbouring hexagons (centres $\sqrt{3}\,r$ apart) are joined by an edge.

**Flying over no-go zones.** The drone goes around them. It flies over one only when there is no other way, which is when a pocket of hexagons is walled in. A run where flying over is always allowed is included for comparison.

## The math

**Hexagon grid.** With hexagon radius $r$, column $j$ and row $i$:

$$x_{ij} = 1.5\,r\,j, \qquad y_{ij} = \sqrt{3}\,r\,i + (j \bmod 2)\,\frac{\sqrt{3}}{2}\,r$$

then every centre is twisted by $\theta = \theta_{hex} + \theta_{grid} + \phi$ and shifted by $(s_x, s_y)$:

$$\begin{pmatrix} x' \\ y' \end{pmatrix} = \begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix} \begin{pmatrix} x \\ y \end{pmatrix} + \begin{pmatrix} s_x \\ s_y \end{pmatrix}$$

**Grid placement.** The lattice repeats after one period and after a 60 degree twist, so the search space is

$$(u, v) \in [0, 1)^2, \quad \phi \in [0^\circ, 60^\circ), \qquad (s_x, s_y) = R(\theta)\,(1.5\,r\,u,\ \sqrt{3}\,r\,v)$$

$$\max_{u, v, \phi} \; N(u, v, \phi) = \big|\,\text{largest connected set of free hexagons inside the fence}\,\big|$$

Among placements with the most hexagons, those within 2 percentage points of the best border coverage are kept, and the one with the shortest coverage path wins.

**Edge coverage.** Every point belongs to the hexagon of its nearest grid centre $c(p)$. With $F$ the free area inside the fence and $W$ the waypoints the drone stops at:

$$\text{coverage} = \frac{\big|\{p \in F : c(p) \in W\}\big|}{|F|}$$

The border coverage is the same ratio for the strip of $F$ within one hexagon radius of the fence.

**No-go hexagons.** For a hexagon $h$ with sample points $S_h$ and mask $M$ (1 = no-go): $\ \text{no-go}(h) \iff \frac{1}{|S_h|} \sum_{p \in S_h} M(p) \ge 0.3$.

**Shortest route.** Edge weight $w(a,b) = \lVert p_a - p_b \rVert$. Dijkstra relaxes $g(v) \leftarrow \min\big(g(v),\ g(u) + w(u, v)\big)$ and opens nodes in order of $g$. A\* opens them in order of

$$f(n) = g(n) + h(n), \qquad h(n) = \lVert p_n - p_{goal} \rVert$$

$h$ never overestimates, so A\* still returns the shortest route. Greedy best-first uses $f(n) = h(n)$ only.

**D\* Lite.** Searches from the goal, keeping $g(s)$ and the lookahead $rhs(s) = \min_{s'} \big(c(s, s') + g(s')\big)$, and opens nodes in order of

$$k(s) = \big[\min(g(s), rhs(s)) + h(s_{start}, s) + k_m,\ \ \min(g(s), rhs(s))\big]$$

When a new no-go zone sets some $c(s, s') = \infty$, only nodes with $g \ne rhs$ are opened again.

**Coverage path (TSP).** With $D_{ab}$ the shortest-route distance between waypoints (around no-go zones), find the closed order $\pi$ of all $n$ free waypoints that minimises

$$L(\pi) = \sum_{k=1}^{n} D_{\pi_k \pi_{k+1}}, \qquad \pi_{n+1} = \pi_1, \qquad L(\pi) \ \ge\ n\,\sqrt{3}\,r$$

A path that reaches the bound is optimal. 2-opt reverses $\pi_i \dots \pi_k$ when $\Delta = D_{\pi_{i-1}\pi_k} + D_{\pi_i\pi_{k+1}} - D_{\pi_{i-1}\pi_i} - D_{\pi_k\pi_{k+1}} < 0$, and Or-opt moves a chain of 1 to 3 waypoints to where it adds the least length.

**Battery.** With base $b$ and range $B$, every flight $f_1 \dots f_m$ must satisfy $D_{b f_1} + \sum_{k} D_{f_k f_{k+1}} + D_{f_m b} \le B$. Splitting one tour into flights is solved by dynamic programming over cut points, minimising (flights, distance):

$$C(j) = \min_{i \le j,\ \text{flight}(i..j) \le B} \Big( C(i-1) + \text{flight}(i..j) \Big)$$

The base is the hexagon with the smallest worst-case distance: $b = \arg\min_a \max_c D_{ac}$.

**Soft no-go cost.** With risk $\rho(p) \in [0, 1]$ (heatmap colour between cyan and yellow on the real field; dirt roads and ground right next to shrubs on the test field), an edge costs

$$w_\lambda(a, b) = \lVert p_a - p_b \rVert \,\big(1 + \lambda\,\bar\rho_{ab}\big), \qquad \text{exposure}(P) = \sum_{(a,b) \in P} \lVert p_a - p_b \rVert\,\bar\rho_{ab}$$

where $\bar\rho_{ab}$ is the mean risk along the edge. Since $w_\lambda \ge w$, the straight-line heuristic keeps A\* exact. $\lambda = 0$ is plain shortest distance.

**Energy and turns.** With $\theta_k$ the heading change at stop $k$ (0 = straight on, $\pi$ = U-turn) and $\beta$ the energy of turning one radian:

$$E(\pi) = L(\pi) + \beta \sum_{k=1}^{n} \theta_k$$

The stopping cost is the same for every path, so it drops out. Reversing a segment in 2-opt flips both headings inside it, so only the turns at its two ends change:

$$\Delta E = \Delta L + \beta\,\big(\theta'_{i-1} + \theta'_{i} + \theta'_{k} + \theta'_{k+1} - \theta_{i-1} - \theta_{i} - \theta_{k} - \theta_{k+1}\big)$$

Headings use the straight line between consecutive stops.

**Emergency stops.** A share $\sigma$ of the battery is kept back for emergencies, so every flight $F$ (base → stops → base) must satisfy

$$E(F) \ \le\ (1 - \sigma)\,B$$

The single lowest-energy tour is cut into flights by the same dynamic programming as above, with flight energy in place of length. A hexagon is a safe landing spot when all six neighbours are free and its risk is below 0.3. For each route, $d_{safe}(p) = \min_{s \in S} D_{ps}$ is the flight distance from stop $p$ to the nearest safe spot, and the report gives its worst case $\max_p d_{safe}(p)$ and the share of stops within one hexagon step of one.

## Which algorithm to use

| Problem | Pick | Why |
|---|---|---|
| Grid placement (most hexagons) | run the GA and REINFORCE together | the GA found the most on the test field (235), REINFORCE and the border walk on the real field (409) |
| Grid placement (cheapest mission) | choose by battery flights, then energy (case 6) | one flight fewer and 3.4% less energy on the real field |
| Start to goal | A\* | same shortest route as Dijkstra with less than half of its work (D\* Lite opened even fewer on the test field) |
| Replanning | D\* Lite | its repair opened 5 to 26 hexagons on both fields, against 67 to 93 for A\* from scratch |
| Shortest coverage path | 2-opt + Or-opt from both nearest neighbour and lawnmower rows, keep the shorter | 1.7% above the proven optimum (test field), at most 2.0% above the proven bound (real field), in about a second |
| Proving how good a tour is | ILP with subtour cuts, or its LP bound (case 5) | the optimum on 236 hexagons in 95 s; the bound on 405 hexagons in 5 s |
| Lowest-energy coverage path | energy-aware 2-opt | 17 to 19% less energy than the shortest path |
| Risky ground | A\* with $\lambda \approx 1$ to 10 | a route of the same length cuts the risk by 64% on the real field; on the test field 5% more distance cuts it by 39% |
| Battery | sweep subzones, with a 20% emergency reserve in energy terms | the reserve costs 2 extra flights on the test field and 4 on the real field |

## Results at a glance

| | Test field (modelled on the photo) | Real field (from the heatmap) |
|---|---|---|
| Free hexagons | 236 of 265 | 405 of 466 |
| Hexagons in one path: original → optimized grid | 221 → **235** | 403 → **404** |
| Border strip covered: original → optimized | 54.9% → 69.5% | 74.3% → 69.3% |
| Start to goal, opened by A\* / Dijkstra / D\* Lite | 103 / 234 / 52 | 164 / 400 / 164 |
| Replanning, D\* Lite repair / A\* redo (1 and 7 new no-go hexagons) | 26 / 93 and 20 / 79 | 5 / 84 and 7 / 67 |
| Shortest coverage path (lower bound) | **839.9** (817.5), 5 repeats | **1465.3** (1403.0), 16 repeats |
| Old `Test_13` method | 935.5, 24 legs over no-go zones | 1765.5, 42 legs over no-go zones |
| Lowest-energy path: energy, length, turning | 1163.8, 969.0, 5580° | 2033.1, 1590.0, 12692° |
| Shortest path for comparison: energy, length, turning | 1394.9, 839.9, 15900° | 2523.1, 1467.6, 30240° |
| Battery 250: flights by distance (sweep) | 4 | 7 |
| Battery 250: flights by energy, no reserve / 20% reserve | 6 / 8 | 11 / 15 |
| Safe landing hexagons; worst distance to one | 88; 10.4 | 145; 17.3 |
| Exact coverage optimum or proven bound (case 5) | 826.1 (optimum) | 1436.4 (bound) |
| Grid by the mission: hexagons, flights, flight energy (case 6) | 232, 8, 1352 (was 235, 8, 1418) | 407, 14, 2597 (was 404, 15, 2687) |
| Hexagons with at most 1 expected no-go stop (case 7) | 54 | 142 |
| Border walk: hexagons, border strip (case 8) | 234, 70.0% | 409, 65.6% |
| Best REINFORCE run (case 10) | 231 | 409 |
| Border walk, every placement scored: pick within 1% of the most hexagons (case 8) | 232, 70.5% | 406, 68.7% |
| On-site planning from one photo: no-go found, hexagons, flights (case 14) | 29 of 29, 210, 7 | 61 of 61, 356, 13 |
| 3 drones, one breaks: hexagons photographed, zones only / auction (case 15) | 176 / **209 of 209** | 274 / **355 of 355** |
| 3 drones in QLabs, zones + auction (my run) | 235 of 235 in 4.6 min | |
| One charger for 3 drones, partial charging (case 16) | 22.3 min | 52.4 min |
| Hexagon size from the camera at 1.5 m: hexagons, flights, minutes (case 18) | 91, 5, 5.7 | 149, 8, 9.2 |
| No-go pixels found at dusk (IoU), learned model / colour rules (case 19) | **0.90** / 0.32 | **0.90** / 0.31 |
| Placement policy on a field it never saw, best of 10 / search of 250 (case 20) | 226 / 235 | 399 / 404 |

Details and charts are in each case folder.

## What was fixed from the earlier code

- `distance_between_points` used `*2` instead of `**2`, so nearest neighbour picked the wrong waypoints.
- The tour was planned on `rotated_center_x` (one twist) but the grid was drawn with `grid_center_x` (two twists).
- The tour ignored no-go zones and flew straight over them, and the plotted tour dropped its last waypoint.
- `analyze_grid` reported the last counted waypoint as the "optimal placement".
- `Circle.contains_point` compares screen coordinates, so the no-go check was wrong once the circle was on the axes.
- `linear_sum_assignment` (in Hexagon-Image-Segmentation) is not a TSP solver: with zero distances on the diagonal it returns the waypoints in their original order.
- The genetic algorithm parameters were defined but never used. The GA now runs as one of the placement searches.

Removed from this repo because they no longer run correctly (they stay in the git history):

| File | Problem |
|---|---|
| `Test_13(TSP).py` | broken distance formula gives NaN distances; replaced by `hex_path_planning.py` |
| `test_7.1_anim.py` | stops with `NameError: optimal_placement1` |
| `Test_7.2_ga.py` | imports `shapely.ops.cascaded_union`, which Shapely 2 removed, and builds a `Point` from two coordinate lists |

`test_3_anim(works).py` and `test_12(works).py` still run and are kept as the earlier fence-fitting experiments.

## Limitations

- **The test field is generated.** It follows the layout of my drone photo, but it isn't the photo, and the real field comes from one heatmap without the original image.
- **The energy model is assumed.** The turn cost (2 distance units per radian) and the 20% reserve are my choices, not measured on a drone. Flying the case 11 missions in a simulator would check them.
- **The coverage heuristics are not optimal.** Case 5 measures the gap: 1.7% on the test field and at most 2.0% on the real field, and up to 6.7% on one small window.
- **The no-go probability mixes two things.** In case 7, a hexagon that is partly covered by a no-go zone and a hexagon the segmentation is unsure about both get a middle value.
- **One drone, no wind.** Several drones, charging pads and wind are on the to-do list.
- **Random searches depend on their seed.** Monte Carlo, the GA and REINFORCE can land on different placements from run to run; case 10 runs three seeds to show the spread.

## Still to run on my own computer

Everything above runs from this repository. These steps need my computer, because they use QLabs or software I install myself:

- **Gazebo:** install Gazebo Harmonic, ArduPilot SITL and the ardupilot_gazebo plugin, then fly case 11's missions in case 21's worlds with `fly_missions.py` and compare time, distance and battery with QLabs and the energy model.
- **Scenarios in QLabs:** run case 17's scenarios with `--backend qlabs`, starting with emergency stops (`--scenario battery`).
- **Turn cost from QLabs:** fit the turn cost to real QDrone 2 flights with `python cases/12_qdrone_sim/analyse.py --backend qlabs`, then rerun case 4 with it.
- **Segmentation on QLabs photos:** train case 19's model on QLabs overview photos too, so it matches what the drone really sees.

## To-do

Done: hexagon grid and placement search, no-go zones from segmentation, start-to-goal planners, replanning, coverage paths, battery subzones, soft no-go costs, energy and turns, emergency stops, and the list below.

- [x] **New idea 1: choose the grid by the mission** ([case 6](cases/06_mission_placement)). On the real field: 14 flights instead of 15, 3.4% less energy and 3 more hexagons. Hexagon coverage papers so far fix the grid (Kadioglu et al. 2019; Cho et al. 2022; Sepúlveda & Ruz 2026), and sweep-angle work covers lawnmower paths only (Yang et al. 2025).
- [x] **New idea 2: plan with segmentation uncertainty** ([case 7](cases/07_uncertainty)). Coverage against the expected number of no-go stops; at most one expected no-go stop keeps about a third of the field. Coverage planners that use segmentation treat it as a hard mask (Lara-Molina 2025); risk-bounded planning exists only for point-to-point flights (Wu et al. 2021).
- [x] **TSP with integer linear programming** ([case 5](cases/05_exact_solver)). The planner is within 1.7% of the proven optimum (test field) and 2.0% of the proven bound (real field).
- [x] **Second fence** ([case 9](cases/09_two_fences)). A grid per fence fits 6% more hexagons than one shared grid.
- [x] **A point that walks around the border** ([case 8](cases/08_border_walk)). 409 hexagons on the real field, the most of any search, but less border coverage.
- [x] **Reinforcement learning for placement** ([case 10](cases/10_rl_placement)). REINFORCE beat all earlier searches on the real field and trailed the GA on the test field.
- [x] **Problem formulation section** (above)
- [x] **Limitations section** (above)
- [ ] **Simulation with a Quanser QDrone 2 in QLabs** ([case 12](cases/12_qdrone_sim))
  - [x] Script that flies every planned flight and logs time, position and collisions
  - [x] Build the field in the QLabs scene: fence walls, no-go blocks, base pad
  - [x] PID position controller that stops at every hexagon centre and holds it against wind
  - [x] Test it with a stand-in drone: 23 of 23 flights finished, no collisions
  - [x] Fit flight time to length, turning and stops, to check the turn cost of 2 per radian
  - [x] Fly the real QDrone 2 in QLabs on my computer, with a photo at every hexagon centre and its cameras shown live
  - [ ] Fly every flight in QLabs and fit the QDrone 2's own turn cost (`analyse.py --backend qlabs`), retuning the PID if needed
  - [ ] Rerun case 4 with that turn cost if it differs from 2
  - [x] Emergency stops with the stand-in drones ([case 17](cases/17_scenarios), battery): a point-of-no-return check returns the drone to its pad, where a fixed 20% reserve left it landing in the field
  - [ ] Emergency stops in QLabs (`scenarios.py --scenario battery --backend qlabs`)
- [x] **Planning on site** ([case 14](cases/14_onsite_planning)): the drone climbs until it sees the whole field, takes one overview photo, segments it (29 of 29 and 61 of 61 no-go blocks found, no waypoint outside the real fence), plans while it hovers, then flies on; a live map shows the drone and the photographed hexagons while it flies, and every run draws its trajectory from above, in 3D and height over time
  - [x] Run it in QLabs on my computer: the QDrone 2 climbs and its downward camera sees all three calibration squares from 20 m
  - [x] Finish a full QLabs run: plan and fly from the drone's own photo (on my computer: 3 drones photographed all 235 hexagons in 4.6 min, each in its own zone)
  - [x] A hexagon whose centre is on or near the fence counts as no-go: centres at least 0.3 m inside the fence (`--fence-clearance`)
  - [ ] Use the case 2 segmentation model on the overview photo instead of colour thresholds
- [x] **Several drones at once** ([case 13](cases/13_multi_drone)): height layers keep every pair at least 1 m apart, and three drones cover the real field in 11.3 min instead of 33.2
  - [x] Fly the fleet in QLabs (3 and 6 drones on my computer)
  - [x] Hand a drone's remaining hexagons to the others when it has to land early ([case 15](cases/15_fleet_auction)): with an auction, every hexagon is still photographed when drone 2 breaks part-way (zones keep 176 of 209, LPT 176 of 209)
- [x] **Drones share the on-site plan** ([case 15](cases/15_fleet_auction)): in QLabs the scout takes the photo and plans live, each drone gets its own zone (zones + auction), keep apart by height and clear climb columns, and re-auction a broken drone's work; one window shows every drone's camera, and every run draws the paths
  - [x] Limited radio range ([case 17](cases/17_scenarios), radio): the broken drone's work spreads from drone to drone and is auctioned among those that know
  - [x] Full CBBA with bundles ([case 22](cases/22_cbba)): same result as the auction when all drones hear each other, and it still agrees hop by hop when each only hears its neighbours
  - [x] Fly the auction fleet in QLabs (zones + auction)
  - [x] Recharging ([case 16](cases/16_charging)): charging time on the pads instead of a 30 s battery swap
- [ ] **Simulation in Gazebo** (other option)
  - [x] Choose the stack: ArduPilot SITL with Gazebo, since the mission files load in it and in QGroundControl
  - [x] Turn hexagon centres into GPS waypoints ([case 11](cases/11_mission_export))
  - [x] Build a Gazebo world of each field, lined up with the GPS missions ([case 21](cases/21_gazebo))
  - [ ] Install Gazebo Harmonic, ArduPilot SITL and the ardupilot_gazebo plugin on my computer
  - [ ] Fly the shortest and the lowest-energy missions and log time, distance and battery
- [x] **Web demo** ([demo/index.html](demo/index.html)): upload a field image and see the hexagon grid, no-go zones and the route
- [x] Score border coverage for every placement in the border walk, not only the finalists ([case 8](cases/08_border_walk)): on the real field, 3 fewer hexagons buy 3 points of border coverage
- [x] A reinforcement learning policy that reads the field image, so it carries over to new fields ([case 20](cases/20_rl_new_fields)): tried with a coarse 8 × 8 view, and it doesn't beat a random placement yet
  - [x] Let it see the field at hexagon scale ([case 24](cases/24_cnn_placement)): a convolutional network over the 64 × 64 mask is still no better than random on new fields
  - [ ] A network that respects the lattice's symmetry, trained on far more fields
- [x] Separate "partly no-go" from "unsure" in the no-go probability ([case 19](cases/19_learned_segmentation)): a calibrated model (calibration error 0.004), far better than colour thresholds in the dark
  - [ ] Train it on several QLabs photos (one photo wasn't enough, [case 19](cases/19_learned_segmentation)); under heavy glare its mistakes stay confident, so a second photo from the other side is the answer
- [x] Wind ([case 17](cases/17_scenarios), wind): drones measure the wind from their photo hovers, share it, and re-cut the flights nobody has started so none eats into the reserve
- [x] Wind as an asymmetric TSP ([case 23](cases/23_wind_atsp)): with power growing with airspeed squared, headwind and tailwind cancel exactly on any closed loop, so the order gains nothing and the wind matters through the battery split
- [x] Hexagon size from the camera footprint ([case 18](cases/18_camera_footprint)): r = 0.52 h for the QDrone 2's camera, so at 1.5 m a hexagon can be 0.77 m
- [x] Several drones sharing fewer charging pads than drones ([case 16](cases/16_charging)): partial charging and booking flights and chargers together

## References

- E. W. Dijkstra, "A note on two problems in connexion with graphs," *Numerische Mathematik*, vol. 1, pp. 269–271, 1959.
- P. E. Hart, N. J. Nilsson and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Transactions on Systems Science and Cybernetics*, vol. 4, no. 2, pp. 100–107, 1968. (A\*)
- A. Stentz, "Optimal and efficient path planning for partially-known environments," *IEEE ICRA*, 1994. (D\*)
- S. Koenig and M. Likhachev, "D\* Lite," *AAAI Conference on Artificial Intelligence*, pp. 476–483, 2002.
- G. A. Croes, "A method for solving traveling-salesman problems," *Operations Research*, vol. 6, no. 6, pp. 791–812, 1958. (2-opt)
- I. Or, "Traveling salesman-type combinatorial problems and their relation to the logistics of regional blood banking," PhD thesis, Northwestern University, 1976. (Or-opt)
- H. Choset, "Coverage of known spaces: the boustrophedon cellular decomposition," *Autonomous Robots*, vol. 9, pp. 247–253, 2000. (lawnmower paths)
- B. E. Gillett and L. R. Miller, "A heuristic algorithm for the vehicle-dispatch problem," *Operations Research*, vol. 22, no. 2, pp. 340–349, 1974. (sweep)
- J. E. Beasley, "Route first—cluster second methods for vehicle routing," *Omega*, vol. 11, no. 4, pp. 403–408, 1983. (splitting one tour into flights)
- R. Alyassi, M. Khonji, A. Karapetyan, S. C.-K. Chau, K. Elbassioni and C.-M. Tseng, "Autonomous recharging and flight mission planning for battery-operated autonomous drones," *IEEE Transactions on Automation Science and Engineering*, vol. 20, no. 2, 2023. doi:10.1109/TASE.2022.3175565
- B. Alshehhi, A. Karapetyan, K. Elbassioni, S. C.-K. Chau and M. Khonji, "DClEVerNet: deep combinatorial learning for efficient EV charging scheduling in large-scale networked facilities," *ACM e-Energy '23*, 2023. doi:10.1145/3575813.3595205
- D. M. Woebbecke, G. E. Meyer, K. Von Bargen and D. A. Mortensen, "Color indices for weed identification under various soil, residue, and lighting conditions," *Transactions of the ASAE*, vol. 38, no. 1, pp. 259–269, 1995. (excess green index)
- C. Di Franco and G. Buttazzo, "Energy-aware coverage path planning of UAVs," *IEEE International Conference on Autonomous Robot Systems and Competitions (ICARSC)*, pp. 111–117, 2015. (turns cost UAV energy)
- S. Bochkarev and S. L. Smith, "On minimizing turns in robot coverage path planning," *IEEE International Conference on Automation Science and Engineering (CASE)*, 2016.
- J. H. Holland, *Adaptation in Natural and Artificial Systems*, University of Michigan Press, 1975. (genetic algorithms)
- N. Metropolis and S. Ulam, "The Monte Carlo method," *Journal of the American Statistical Association*, vol. 44, no. 247, pp. 335–341, 1949.
- Kadioglu, Urtis and Papanikolopoulos, "UAV coverage using hexagonal tessellation," *27th Mediterranean Conference on Control and Automation (MED)*, 2019.
- S.-W. Cho, J.-H. Park, H.-J. Park and S. Kim, "Multi-UAV coverage path planning based on hexagonal grid decomposition in maritime search and rescue," *Mathematics*, vol. 10, no. 1, 2022.
- C. S. Sepúlveda and G. A. Ruz, "Critic-free deep reinforcement learning for maritime coverage path planning on irregular hexagonal grids," arXiv:2603.28385, 2026.
- C. S. Sepúlveda and G. A. Ruz, "Benchmarking classical coverage path planning heuristics on irregular hexagonal grids for maritime coverage scenarios," arXiv:2604.15202, 2026.
- T. Yang, X. Du, B. Zhang, X. Wang, Z. Zhang and C. Wu, "Coverage path planning based on region segmentation and path orientation optimization," *Agriculture*, vol. 15, no. 14, 1479, 2025.
- F. A. Lara-Molina, "Optimization of coverage path planning for agricultural drones in weed-infested fields using semantic segmentation," *Agriculture*, vol. 15, no. 12, 1262, 2025.
- P. Wu, J. Xie, Y. Liu and J. Chen, "Risk-bounded path planning for urban air mobility operations under uncertainty," arXiv:2109.04606, 2021.
- R. Kershner, "The number of circles covering a set," *American Journal of Mathematics*, vol. 61, no. 3, pp. 665–671, 1939. (hexagonal arrangement is the thinnest covering by equal circles)
- T. C. Hales, "The honeycomb conjecture," *Discrete & Computational Geometry*, vol. 25, pp. 1–22, 2001.
- C. P. D. Birch, S. P. Oom and J. A. Beecham, "Rectangular and hexagonal grids used for observation, experiment and simulation in ecology," *Ecological Modelling*, vol. 206, no. 3–4, pp. 347–359, 2007.
- G. Dantzig, R. Fulkerson and S. Johnson, "Solution of a large-scale traveling-salesman problem," *Journal of the Operations Research Society of America*, vol. 2, no. 4, pp. 393–410, 1954. (subtour elimination ILP)
- M. Held and R. M. Karp, "The traveling-salesman problem and minimum spanning trees," *Operations Research*, vol. 18, no. 6, pp. 1138–1162, 1970. (Held-Karp lower bound)
- M. Stoer and F. Wagner, "A simple min-cut algorithm," *Journal of the ACM*, vol. 44, no. 4, pp. 585–591, 1997. (finding violated subtour constraints)
- Q. Huangfu and J. A. J. Hall, "Parallelizing the dual revised simplex method," *Mathematical Programming Computation*, vol. 10, pp. 119–142, 2018. (HiGHS solver)
- R. J. Williams, "Simple statistical gradient-following algorithms for connectionist reinforcement learning," *Machine Learning*, vol. 8, pp. 229–256, 1992. (REINFORCE)
- K. J. Åström and R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*, Princeton University Press, 2008. (PID control, anti-windup)
- M. Erdmann and T. Lozano-Pérez, "On multiple moving objects," *Algorithmica*, vol. 2, pp. 477–521, 1987. (prioritized planning)
- R. L. Graham, "Bounds on multiprocessing timing anomalies," *SIAM Journal on Applied Mathematics*, vol. 17, no. 2, pp. 416–429, 1969. (LPT scheduling)
- H.-L. Choi, L. Brunet and J. P. How, "Consensus-based decentralized auctions for robust task allocation," *IEEE Transactions on Robotics*, vol. 25, no. 4, pp. 912–926, 2009.
- M. G. Lagoudakis et al., "Auction-based multi-robot routing," *Robotics: Science and Systems*, 2005.

## Files

| File | What it does |
|---|---|
| `hex_path_planning.py` | grid, segmentation, graph, all planners, placement search, battery, soft costs, energy |
| `plot_results.py` | matplotlib charts |
| `make_visuals.py` | interactive page `index.html` |
| `run_cases.py` | runs cases 1-4 into `cases/`, drawing the honeycomb over each field |
| `cases/05_exact_solver/exact_tsp.py` … `cases/11_mission_export/export_missions.py` | one script per case 5-11 |
| `cases/12_qdrone_sim/qdrone_missions.py`, `field_scene.py`, `controller_test.py`, `analyse.py` | QDrone 2 flights in QLabs or with a stand-in drone, the QLabs field scene, P against PID, and the fit of flight time |
| `cases/14_onsite_planning/plan_onsite.py` | on-site planning: overview photo, segmentation, plan, flight |
| `cases/12_qdrone_sim/live_map.py` | live map window: drones, trails, heights and photographed hexagons while they fly |
| `cases/15_fleet_auction/auction.py`, `plot_auction.py` | live survey and plan by the scout in QLabs; sharing flights by zones, LPT or auction; re-auction after a fault; safe climbs and landings; trajectory charts |
| `cases/14_onsite_planning/plan_view.py` | planning window: the plan being made, step by step |
| `cases/16_charging/charging.py` | charging policies with fewer chargers than drones |
| `cases/17_scenarios/scenarios.py`, `plot_scenarios.py` | the scenarios (tractor, radio, charger, wind, battery, hotspots, dusk), with the stand-in drones or in QLabs, and their charts |
| `cases/18_camera_footprint/footprint.py` | hexagon radius from flying height and field of view, replanned at each height |
| `cases/19_learned_segmentation/learned_seg.py` | the segmentation model, its calibration and the per-hexagon maps (`model.npz` is the trained model) |
| `cases/20_rl_new_fields/rl_new_fields.py` | REINFORCE across random fields, tested on new ones |
| `cases/21_gazebo/gazebo_world.py`, `fly_missions.py` | Gazebo world files, and flying case 11's missions in SITL with a log |
| `cases/22_cbba/cbba.py` | CBBA (bundle building and consensus) with full or neighbour-only radio, and a dropped drone |
| `cases/23_wind_atsp/wind_atsp.py` | asymmetric leg costs in the wind, 2-opt and Or-opt on them, and the battery split |
| `cases/24_cnn_placement/cnn_placement.py` | a small numpy CNN scoring 216 placements from the 64 × 64 field mask |
| `cases/19_learned_segmentation/qlabs_glare.py` | the segmentation model with a QLabs photo, and two ways to be more unsure under glare |
| `cases/13_multi_drone/coordinate.py`, `plot_fleet.py` | several drones at once: flight sharing, departure delays, height layers, safety hold |
| `cases/plot_new_cases.py` | charts for cases 5-10 |
| `demo/index.html`, `demo/template.html`, `demo/build_demo.py` | the browser demo, its source and the script that embeds the example fields |
| `test_3_anim(works).py`, `test_12(works).py` | earlier fence-fitting experiments |
| `Problem Statement.docx`, `Hexagon Grid.docx` | the original problem statement and notes |
