# Case 8: a point that walks around the border

From my mentor's notes: "have a point that walks around the border, change your angles". A hexagon centre is pinned to a point $p_k$ on the fence, moved inward by a margin $\delta$ along the inward normal $n_k$, and the grid is twisted around it:

$$c_0 = p_k + \delta\, n_k, \qquad k = 1, \dots, K \ (\text{one point every } r), \quad \delta \in \{r/2,\ \sqrt{3}\,r/2\}, \quad \varphi \in \{0°, 4°, \dots, 56°\}$$

Each placement is scored by the hexagons in one path. Among the placements with the best count, the one with the most border-strip coverage is kept.

### Real field

**Grid from the border walk**

![Grid](charts/real_field_border_walk_1_grid.png)

**Against the earlier searches**

![Comparison](charts/real_field_border_walk_2_comparison.png)

### Test field

**Grid from the border walk**

![Grid](charts/test_field_border_walk_1_grid.png)

**Against the earlier searches**

![Comparison](charts/test_field_border_walk_2_comparison.png)

| | Real field: cases 1-2 | Real field: border walk | Test field: cases 1-2 | Test field: border walk |
|---|---|---|---|---|
| Placements tried | 750 (3 searches) | 4440 | 750 (3 searches) | 3150 |
| Hexagons in one path | 404 | **409** | **235** | 234 |
| Area covered | 90.3% | **91.2%** | **91.8%** | 91.3% |
| Border strip covered | **69.3%** | 65.6% | 69.5% | **70.0%** |

On the real field the border walk fits 5 more hexagons than any earlier search, but its border strip coverage is lower, because more hexagons fit inside while fewer sit right on the edge. On the test field it lands within one hexagon of the GA and slightly ahead on the border. Pinning a hexagon to the fence is a good way to generate candidates, but it doesn't guarantee a better border by itself; the next section scores the border of every placement.

## Border coverage for every placement

`python cases/08_border_walk/border_walk.py --all` scores the border strip of all 3150 (test) and 4440 (real) placements, not only the ones with the most hexagons. Each grey dot below is one placement. The green line is the Pareto front: the placements no other placement beats on both hexagons and border at once. The pick is the placement with the most border among those within 1% of the most hexagons.

| | Most hexagons | Pick (within 1%) | Most border |
|---|---|---|---|
| Test field | 234, border 70.0% | 232, border 70.5% | 229, border 71.7% |
| Real field | 409, border 65.6% | 406, border 68.7% | 395, border 76.6% |

On the real field, giving up 3 hexagons (less than 1%) buys 3 points of border coverage, and the pick still has 2 more hexagons than the cases 1-2 pick (404). Going all the way to the most border costs 14 hexagons for 11 points. On the test field the front is short (4 placements) and flat, so the choice hardly matters there. Which point on the front to fly is the mission's call, as in case 6: a survey of the field's edge wants the left end, a photo count the right end.

**Real field**

![Pareto, real field](charts/real_field_border_walk_3_pareto.png)

**Test field**

![Pareto, test field](charts/test_field_border_walk_3_pareto.png)

All numbers are in `results_all_placements.json` (about 30 minutes for both fields).
