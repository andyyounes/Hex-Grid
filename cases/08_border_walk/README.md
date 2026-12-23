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

On the real field the border walk fits 5 more hexagons than any earlier search, but its border strip coverage is lower, because more hexagons fit inside while fewer sit right on the edge. On the test field it lands within one hexagon of the GA and slightly ahead on the border. Pinning a hexagon to the fence is a good way to generate candidates, but it doesn't guarantee a better border by itself; adding border coverage to the score of every placement, not only the finalists, is the next step.
