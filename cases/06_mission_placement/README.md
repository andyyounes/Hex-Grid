# Case 6: choose the grid by the mission

Cases 1 and 2 place the grid to fit the most hexagons, then plan the route. Here the twist and shift are chosen by what the whole mission costs: the number of battery flights with a 20% emergency reserve first, then the energy of all flights (energy = length + 2 × turning in radians, as in case 4). The only rule is that the grid may give up at most 3 hexagons compared with the best count.

$$\min_{u,\,v,\,\varphi}\ \big(F(u,v,\varphi),\ E(u,v,\varphi)\big) \quad \text{subject to} \quad N(u,v,\varphi) \ \ge\ N_{\max} - 3$$

Placements are screened by count first (700 of them: the case 1-2 grid, 300 random ones and 150 small moves around the case 1-2 choice). The mission is then planned for up to 40 that pass.

### Real field

**Most hexagons (cases 1-2)**

![Most hexagons](charts/real_field_mission_1_most_hexagons.png)

**Chosen by the mission**

![Chosen by the mission](charts/real_field_mission_2_mission_choice.png)

**Every placement that was planned**

![Placements](charts/real_field_mission_3_placements.png)

### Test field

**Most hexagons (cases 1-2)**

![Most hexagons](charts/test_field_mission_1_most_hexagons.png)

**Chosen by the mission**

![Chosen by the mission](charts/test_field_mission_2_mission_choice.png)

**Every placement that was planned**

![Placements](charts/test_field_mission_3_placements.png)

| | Real field: most hexagons | Real field: by mission | Test field: most hexagons | Test field: by mission |
|---|---|---|---|---|
| Twist | 0.0° | 59.0° | 37.0° | 36.5° |
| Hexagons in one path | 404 | **407** | 235 | 232 |
| Flights (20% reserve) | 15 | **14** | 8 | 8 |
| Energy of all flights | 2687 | **2597** | 1418 | **1352** |
| Area covered | 90.3% | 91.1% | 91.8% | 91.1% |
| Border strip covered | 69.3% | 69.6% | 69.5% | 64.4% |

On the real field, choosing by the mission saves one whole battery charge and 3.4% energy, and it also covers 3 more hexagons, because the wider screen found a placement the case 2 search missed. On the test field the flights stay at 8 and the energy drops 4.7%, but it gives up 3 hexagons and 5 points of border coverage. So the mission choice helps most on large fields, where one flight more or less is at stake.

Hexagon coverage papers fix the grid before planning (Kadioglu et al. 2019; Cho et al. 2022; Sepúlveda & Ruz 2026), so this joint choice is the main new idea of the project.
