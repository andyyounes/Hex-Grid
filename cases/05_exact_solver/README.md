# Case 5: how far are the coverage heuristics from the optimum?

The coverage path is a closed travelling salesman tour over the free hexagons, with flight distances that go around no-go zones. Here it is solved exactly as an integer linear program (ILP), with one variable $x_{ij} \in \{0, 1\}$ per leg:

$$\min \sum_{i<j} D_{ij}\, x_{ij} \quad \text{s.t.} \quad \sum_{j} x_{ij} = 2\ \ \forall i, \qquad \sum_{i \in S,\, j \notin S} x_{ij} \ge 2\ \ \forall S$$

The second rule forbids separate loops. There are far too many subsets $S$ to list, so they are added only when a solution breaks them (Dantzig, Fulkerson and Johnson 1954), and the HiGHS solver does the rest.

- **Windows:** squares of 12 to 114 hexagons cut from each field, solved to proven optimality and compared with the planner's own method (nearest neighbour and lawnmower starts, 2-opt, Or-opt).
- **Full fields:** the same problem without the 0/1 rule gives the Held-Karp lower bound (Held and Karp 1970), which no tour can beat; violated loops are found with a minimum cut (Stoer and Wagner 1997). The ILP is then run on each hexagon's 10 shortest legs for at most 15 minutes. When it finishes and matches the bound, the tour is the proven optimum.

### Real field

**Windows: heuristic against the exact optimum**

![Windows](charts/real_field_exact_1_windows.png)

**Full field**

![Full field](charts/real_field_exact_2_full_field.png)

### Test field

**Windows: heuristic against the exact optimum**

![Windows](charts/test_field_exact_1_windows.png)

**Full field**

![Full field](charts/test_field_exact_2_full_field.png)

| | Test field (236 hexagons) | Real field (405 hexagons) |
|---|---|---|
| Simple bound (one step per hexagon) | 817.5 | 1403.0 |
| Held-Karp bound (proven) | 826.1 | 1436.4 |
| Exact optimum | **826.1** (proven, 95 s) | not reached in 15 minutes |
| Planner's tour from cases 1-2 | 839.9 | 1465.3 |
| Planner above the optimum or bound | **1.7%** | **at most 2.0%** |

| Window size (hexagons) | Test field gap | Real field gap |
|---|---|---|
| 12-30 | 0.0% | 0.0% to 6.7% (15 hexagons: 55.4 against 52.0) |
| 48-51 | 1.9% | 2.0% |
| 78-79 | 0.0% | 1.2% |
| 114 | 2.5% | 3.5% |

The planner's coverage path is within 1.7% of the proven optimum on the test field and at most 2.0% above the proven bound on the real field, found in about a second instead of minutes. The heuristic is good enough for planning, and the ILP is worth running when a field is small or a percent matters.
