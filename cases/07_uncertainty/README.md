# Case 7: plan with segmentation uncertainty

A segmentation heatmap is a confidence map, not a yes/no mask. Here each hexagon gets a probability $p_h$ that it is no-go: the mean no-go probability over 37 points inside it.

- **Real field:** $p = 1$ on red, orange and yellow, and the heatmap's own colour scale elsewhere (blue 0, cyan to yellow rising to 1).
- **Test field:** the no-go mask blurred over about one hexagon, which acts like a segmentation that is unsure near the edges of shrubs and the building.

For a threshold $\tau$, the drone stops only at hexagons with $p_h \le \tau$. Along the coverage route (every hexagon it stops at or flies over):

$$E(\tau) = \sum_{h \in \text{route}} p_h \qquad R(\tau) = 1 - \prod_{h \in \text{route}} (1 - p_h)$$

$E$ is the expected number of stops on no-go ground, and $R$ the chance of at least one. The chance-constrained choice is the threshold that visits the most hexagons with $E(\tau) \le \varepsilon$. The hard 30% rule of cases 1-4 is one point on this curve.

### Real field

**Coverage against risk**

![Trade-off](charts/real_field_uncertainty_1_tradeoff.png)

**No-go probability per hexagon, and the route with at most 1 expected no-go stop**

![Probability map](charts/real_field_uncertainty_2_probability_map.png)

### Test field

**Coverage against risk**

![Trade-off](charts/test_field_uncertainty_1_tradeoff.png)

**No-go probability per hexagon, and the route with at most 1 expected no-go stop**

![Probability map](charts/test_field_uncertainty_2_probability_map.png)

| | Real field: hexagons | Real field: E | Test field: hexagons | Test field: E |
|---|---|---|---|---|
| Hard 30% rule (cases 1-4) | 404 | 36.0 | 235 | 35.7 |
| τ = 0.05 | 142 | 0.82 | 82 | 1.21 |
| τ = 0.15 | 310 | 10.1 | 145 | 5.8 |
| τ = 0.3 | 376 | 25.5 | 187 | 15.6 |
| Chance-constrained, E ≤ 1 | 142 (τ = 0.05) | 0.82 | 54 (τ = 0.02) | 0.27 |

The hard rule visits the most hexagons, but it stops on about 36 hexagons that are partly no-go or uncertain. Asking for at most one expected no-go stop keeps only about a third of the field. This shows what the segmentation's uncertainty costs in coverage, which a yes/no mask hides.

One limit: $p_h$ mixes two things, a hexagon that is partly covered by a no-go zone and a hexagon the segmentation is unsure about. A segmentation model that outputs calibrated probabilities would separate them.

Coverage planners that use segmentation treat it as a hard mask (Lara-Molina 2025), and risk-bounded planning exists for point-to-point flights (Wu et al. 2021), so planning coverage this way is the second new idea of the project.
