# Case 9: two fences

My multi-fence work (test_12) placed one honeycomb over two fenced fields. Here the same two fence shapes and the two circular no-go zones from test_12 sit on the test field (moved by +15, +17 so both fit), on top of the field's own segmentation. One drone covers both fields in a single closed tour: inside a fence it goes around no-go zones, and between the fences it flies straight.

- **One shared grid:** one shift and twist for both fences, chosen for the most hexagons in total, as one survey grid would be.
- **A grid per fence:** each fence gets its own best shift and twist.

**One shared grid**

![Shared grid](charts/two_fences_1_shared_grid.png)

**A grid per fence**

![Grid per fence](charts/two_fences_2_grid_per_fence.png)

| | Fence 1 | Fence 2 | Total | One tour over both |
|---|---|---|---|---|
| One shared grid | 21 | 32 | 53 | 212.1 |
| A grid per fence | 23 | 33 | **56** | 230.6 |

Giving each field its own grid fits 3 more hexagons (6%), for a tour 9% longer, which is mostly the extra stops. When fields are separate, they should each get their own grid.
