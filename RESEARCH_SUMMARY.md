# Research summary: coverage path planning for UAV field surveys on a hexagonal lattice

Andy Younes, December 2026. Code, data and every chart: [this repository](README.md).

## Abstract

A drone photographs an agricultural field by stopping at the centre of every cell of a hexagonal lattice. Segmentation marks no-go zones (trees, water, buildings), and the cells they cover are removed. I study the whole pipeline: where to place the lattice, how to route between cells, how to cover every free cell with the least distance or energy, how to split the tour into battery-feasible flights, and how several drones share the work when one fails. Each question compares classical methods on two fields (a synthetic field modelled on my drone photo and a real field from my segmentation heatmap), checks the best heuristics against exact optima, and validates the plans in simulation with a Quanser QDrone 2 in QLabs. Two ideas I have not found in the literature are tested: choosing the lattice by mission cost instead of cell count, and separating "partly no-go" from "uncertain" cells with a calibrated segmentation model.

## Problem formulation

- **Lattice placement:** hexagons of circumradius $r$, placed by a shift $(u, v)$ within one lattice period and a rotation $\varphi \in [0°, 60°)$. A cell is no-go if 30% or more of it is no-go; an edge between neighbours is removed if the straight line between centres crosses a no-go pixel. Objective: maximise the number of cells in the largest connected component, then border coverage [17, 26].
- **Coverage tour:** a closed tour through every free cell (a TSP on shortest-path distances in the cell graph) [27].
- **Energy:** $E = L + \beta\,\Theta$, where $L$ is length and $\Theta$ total turning, since turns cost UAV energy [13, 14].
- **Battery:** split the tour into flights with energy at most $B$, keeping a 20% reserve, route first, cluster second [9, 10].

## Research questions, methods compared, and the best method

| Question | Methods compared | Best (optimised) | Result |
|---|---|---|---|
| Lattice placement | grid search, Monte Carlo [16], genetic algorithm [15], REINFORCE [31], border-walking anchor | GA (test field), border walk and REINFORCE (real field) | 221 → **235** cells (test), 403 → **409** (real) |
| Placement vs border coverage | Pareto front over all 4440 placements | pick within 1% of the most cells | real field: 406 cells with 68.7% border, against 409 with 65.6% |
| Start to goal | Dijkstra [1], A\* [2], BFS, greedy best-first, D\* Lite [4] | **A\*** | same shortest route as Dijkstra, opening 103 cells against 234 (test) |
| Replanning when new no-go cells appear | A\* from scratch vs D\* Lite repair [3, 4] | **D\* Lite** | repair opened 5 to 26 cells, against 67 to 93 for A\* |
| Shortest coverage tour | nearest neighbour, boustrophedon [7], sweep [8], each improved by 2-opt [5] and Or-opt [6] | **2-opt + Or-opt** from both starts, keep the shorter | 839.9 (test), 1465.3 (real) |
| How good is that tour? | ILP with subtour elimination [27, 29], HiGHS [30]; LP bound [28] | exact check | **1.7%** above the optimum 826.1 (test), at most **2.0%** above the bound 1436.4 (real) |
| Lowest-energy tour | shortest tour vs energy-aware 2-opt | **energy-aware 2-opt** | energy 1394.9 → 1163.8 (−17%), turning 15900° → 5580° (test) |
| Risky but passable ground | A\* with cost $(1 + \lambda\rho)$ | $\lambda \approx 1$ to 10 | same route length cuts risk by 64% (real field) |
| Battery flights | sweep subzones vs dynamic-programming split of one tour [9] | DP split, with a 20% reserve | 6 flights, 8 with the reserve (test) |
| Grid chosen by the mission (new) | most cells vs fewest flights, then least energy | **by mission** | real field: 14 flights instead of 15, 3.4% less energy |
| Segmentation uncertainty (new) | colour thresholds [12] vs a calibrated per-pixel network (temperature and bias scaling) | **calibrated model** | calibration error 0.004; IoU at dusk 0.90 against 0.31 for colour thresholds |
| Several drones, one fails | static zones, LPT scheduling [34], auction [35, 36], zones + auction | **zones + auction** | all 209 cells covered against 176 for static zones (test), with 6 messages against 48 for a full auction |
| Bidding on several flights at once, limited radio | sequential greedy auction vs CBBA with bundles [35] | **CBBA** | same mission time as the auction with full radio; agrees hop by hop when each drone hears only 2 neighbours, with half the messages (6 drones) |
| Steady wind | tour planned with no wind, reversed, asymmetric TSP search [10] | **any good tour** (order doesn't matter) | with power ∝ airspeed², headwind and tailwind cancel exactly on a closed loop; a 0.5 m/s wind costs 25% more energy and 30 to 47% more flights |
| Charging with fewer chargers than drones | full charge, partial charge, shortest charge first, joint booking [10, 11] | **joint booking / partial charge** | 5 drones, 3 chargers: 17.8 min against 21.1 (real field) |
| Placement policy that transfers to new fields | REINFORCE on 300 random fields (8 × 8 view), and a CNN on the 64 × 64 mask, vs random placement | **neither** (negative result) | neither beat random placement on unseen fields; 10 random placements reach within 1 to 4% of the best |


## Figures

| **Optimised lattice and coverage path (test field)** | **Lowest-energy path: far fewer turns (real field)** |
|---|---|
| ![](cases/01_test_field/charts/routes_2_after.png) | ![](cases/04_energy_turns/charts/real_field_energy_turns_3_lowest_energy_path.png) |
| **Start to goal and replanning (A\*, D\* Lite)** | **Battery flights with a 20% reserve** |
| ![](cases/02_real_field/charts/routes_4_replanning.png) | ![](cases/02_real_field/charts/routes_5_battery.png) |
| **Hexagons against border coverage (Pareto front)** | **Partly no-go against uncertain cells under glare** |
| ![](cases/08_border_walk/charts/real_field_border_walk_3_pareto.png) | ![](cases/19_learned_segmentation/charts/test_field_dusk_glare_partly_vs_unsure.png) |

## Simulation

The planner works in simulation. I tested it in **Quanser Interactive Labs (QLabs)**, and built the worlds for **Gazebo** with ArduPilot SITL.

- **Where the QLabs environment comes from:** QLabs is Quanser's simulator. I used its built-in **QDrone 2 Plane workspace** and the QDrone 2 model that come with it, and built the farm on that plane through Quanser's Python library (`qvl`): the fence, trees and lakes on the no-go cells, buildings, the calibration targets and the landing pads, all placed from my own field data (my drone photo and its segmentation heatmap).
- **What ran in QLabs:** a PID position controller with anti-windup [32] flies every flight. The drone plans on site: it climbs, takes one overview photo, finds three colour calibration targets by shape and size, undoes the lighting with a per-channel affine fit, segments the field and plans while hovering. It found 61 of 61 no-go cells on the real field (fence overlap IoU 0.96). A fleet of 3 QDrone 2s covered all 235 cells in 4.6 minutes, separated by flight levels and prioritised planning [33], and 6 drones shared the field the same way.
- **Gazebo:** the same farm is written as a Gazebo world for each field, scaled to 5 m per field unit and placed at the GPS origin of the exported missions, with ArduPilot's `iris_with_gimbal` drone from the `ardupilot_gazebo` plugin. A script flies the missions in ArduPilot SITL and logs time, distance and battery.
- **Scenarios with coordination:** a moving obstacle (tractor), limited radio range (gossip, then auction), one shared charger, rising wind estimated from hover commands, a point-of-no-return battery check, priority hotspots, and dusk with sun glare (two photos fused).
- **Camera footprint:** the largest cell one photo covers is $r = 0.52\,h$ for the QDrone 2's camera, which sets the cell size from the flying height.

| **My QDrone 2 flying the route in QLabs** | **3 drones in QLabs: 235 of 235 cells in 4.6 min** |
|---|---|
| ![](docs/images/qlabs_qdrone2_flying.png) | ![](docs/images/qlabs_3_drones_live_map.png) |
| **On site: the overview photo, segmented** | **The plan made while hovering** |
| ![](cases/14_onsite_planning/out/simulate/charts/onsite_test_field_2_segmentation.png) | ![](cases/14_onsite_planning/out/simulate/charts/onsite_test_field_3_plan.png) |
| **6 drones in QLabs sharing the field** | **The Gazebo world with the GPS missions on it** |
| ![](docs/images/qlabs_6_drones_live_map.png) | ![](cases/21_gazebo/worlds/real_field_top_view.png) |

## Contributions

1. A full, reproducible pipeline from a segmented field image to battery-feasible, energy-aware multi-UAV missions on a hexagonal lattice, with every method compared on the same two fields.
2. An exact optimality check showing the classical tour heuristics stay within 2% of the optimum on these fields.
3. Mission-aware lattice placement: choosing the grid by flights and energy instead of cell count.
4. A calibrated segmentation model that separates partly no-go cells (a geometry question) from uncertain cells (a question for a second photo).
5. On-site planning and decentralised multi-UAV recovery from failure, validated in QLabs.

## Limitations

- All results are in simulation. The segmentation model is trained on my own rendered scenes, not real farm photos.
- The fields are small (236 and 405 free cells). Larger fields would need the LP bound instead of the exact ILP.
- The RL placement policy did not generalise; it would need a convolutional view of the field at cell scale.

## Next steps

- Fly the same missions in Gazebo with ArduPilot SITL (worlds and scripts are ready in case 21) and compare time, distance and battery with QLabs and the energy model.
- Fit the turn cost to real QDrone 2 flights.
- Train the segmentation model on QLabs and real photos.
- Wind models where power isn't quadratic in airspeed, and missions with several bases, where an asymmetric TSP [10] does matter.

## References

1. E. W. Dijkstra, "A note on two problems in connexion with graphs," *Numerische Mathematik*, vol. 1, pp. 269–271, 1959.
2. P. E. Hart, N. J. Nilsson and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Trans. Systems Science and Cybernetics*, vol. 4, no. 2, pp. 100–107, 1968.
3. A. Stentz, "Optimal and efficient path planning for partially-known environments," *IEEE ICRA*, 1994.
4. S. Koenig and M. Likhachev, "D\* Lite," *AAAI*, pp. 476–483, 2002.
5. G. A. Croes, "A method for solving traveling-salesman problems," *Operations Research*, vol. 6, no. 6, pp. 791–812, 1958.
6. I. Or, "Traveling salesman-type combinatorial problems and their relation to the logistics of regional blood banking," PhD thesis, Northwestern University, 1976.
7. H. Choset, "Coverage of known spaces: the boustrophedon cellular decomposition," *Autonomous Robots*, vol. 9, pp. 247–253, 2000.
8. B. E. Gillett and L. R. Miller, "A heuristic algorithm for the vehicle-dispatch problem," *Operations Research*, vol. 22, no. 2, pp. 340–349, 1974.
9. J. E. Beasley, "Route first, cluster second methods for vehicle routing," *Omega*, vol. 11, no. 4, pp. 403–408, 1983.
10. R. Alyassi, M. Khonji, A. Karapetyan, S. C.-K. Chau, K. Elbassioni and C.-M. Tseng, "Autonomous recharging and flight mission planning for battery-operated autonomous drones," *IEEE Trans. Automation Science and Engineering*, vol. 20, no. 2, 2023.
11. B. Alshehhi, A. Karapetyan, K. Elbassioni, S. C.-K. Chau and M. Khonji, "DClEVerNet: deep combinatorial learning for efficient EV charging scheduling in large-scale networked facilities," *ACM e-Energy*, 2023.
12. D. M. Woebbecke, G. E. Meyer, K. Von Bargen and D. A. Mortensen, "Color indices for weed identification under various soil, residue, and lighting conditions," *Trans. ASAE*, vol. 38, no. 1, pp. 259–269, 1995.
13. C. Di Franco and G. Buttazzo, "Energy-aware coverage path planning of UAVs," *IEEE ICARSC*, pp. 111–117, 2015.
14. S. Bochkarev and S. L. Smith, "On minimizing turns in robot coverage path planning," *IEEE CASE*, 2016.
15. J. H. Holland, *Adaptation in Natural and Artificial Systems*, University of Michigan Press, 1975.
16. N. Metropolis and S. Ulam, "The Monte Carlo method," *J. American Statistical Association*, vol. 44, no. 247, pp. 335–341, 1949.
17. Kadioglu, Urtis and Papanikolopoulos, "UAV coverage using hexagonal tessellation," *Mediterranean Conference on Control and Automation*, 2019.
18. S.-W. Cho, J.-H. Park, H.-J. Park and S. Kim, "Multi-UAV coverage path planning based on hexagonal grid decomposition in maritime search and rescue," *Mathematics*, vol. 10, no. 1, 2022.
19. C. S. Sepúlveda and G. A. Ruz, "Critic-free deep reinforcement learning for maritime coverage path planning on irregular hexagonal grids," arXiv:2603.28385, 2026.
20. C. S. Sepúlveda and G. A. Ruz, "Benchmarking classical coverage path planning heuristics on irregular hexagonal grids for maritime coverage scenarios," arXiv:2604.15202, 2026.
21. T. Yang, X. Du, B. Zhang, X. Wang, Z. Zhang and C. Wu, "Coverage path planning based on region segmentation and path orientation optimization," *Agriculture*, vol. 15, no. 14, 1479, 2025.
22. F. A. Lara-Molina, "Optimization of coverage path planning for agricultural drones in weed-infested fields using semantic segmentation," *Agriculture*, vol. 15, no. 12, 1262, 2025.
23. P. Wu, J. Xie, Y. Liu and J. Chen, "Risk-bounded path planning for urban air mobility operations under uncertainty," arXiv:2109.04606, 2021.
24. R. Kershner, "The number of circles covering a set," *American Journal of Mathematics*, vol. 61, no. 3, pp. 665–671, 1939.
25. T. C. Hales, "The honeycomb conjecture," *Discrete & Computational Geometry*, vol. 25, pp. 1–22, 2001.
26. C. P. D. Birch, S. P. Oom and J. A. Beecham, "Rectangular and hexagonal grids used for observation, experiment and simulation in ecology," *Ecological Modelling*, vol. 206, no. 3–4, pp. 347–359, 2007.
27. G. Dantzig, R. Fulkerson and S. Johnson, "Solution of a large-scale traveling-salesman problem," *J. Operations Research Society of America*, vol. 2, no. 4, pp. 393–410, 1954.
28. M. Held and R. M. Karp, "The traveling-salesman problem and minimum spanning trees," *Operations Research*, vol. 18, no. 6, pp. 1138–1162, 1970.
29. M. Stoer and F. Wagner, "A simple min-cut algorithm," *Journal of the ACM*, vol. 44, no. 4, pp. 585–591, 1997.
30. Q. Huangfu and J. A. J. Hall, "Parallelizing the dual revised simplex method," *Mathematical Programming Computation*, vol. 10, pp. 119–142, 2018.
31. R. J. Williams, "Simple statistical gradient-following algorithms for connectionist reinforcement learning," *Machine Learning*, vol. 8, pp. 229–256, 1992.
32. K. J. Åström and R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*, Princeton University Press, 2008.
33. M. Erdmann and T. Lozano-Pérez, "On multiple moving objects," *Algorithmica*, vol. 2, pp. 477–521, 1987.
34. R. L. Graham, "Bounds on multiprocessing timing anomalies," *SIAM J. Applied Mathematics*, vol. 17, no. 2, pp. 416–429, 1969.
35. H.-L. Choi, L. Brunet and J. P. How, "Consensus-based decentralized auctions for robust task allocation," *IEEE Trans. Robotics*, vol. 25, no. 4, pp. 912–926, 2009.
36. M. G. Lagoudakis et al., "Auction-based multi-robot routing," *Robotics: Science and Systems*, 2005.
