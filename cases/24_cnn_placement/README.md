# Case 24: a convolutional network that picks the grid placement

Case 20's policy saw the field as an 8 × 8 picture and didn't beat a random placement. Its README guessed that a network seeing the field at hexagon scale might. Here a small convolutional network sees the whole mask at 64 × 64, where a hexagon is about 4 pixels wide, and scores each of 216 placements (6 × 6 shifts within one lattice period, and 6 twists from 0° to 50°).

## Setup

- **Network:** two convolution layers (8 and 16 filters), max pooling, and a dense layer with 216 outputs. Pure numpy, trained with Adam.
- **Training:** supervised, since every placement of a training field can be scored exactly. The target is the softmax of each field's placement scores (hexagons in one path, scaled so the best is 1, temperature 0.01). The loss is the cross-entropy with the network's softmax. It trained on 300 random fields for 40 epochs (data about 22 minutes, training a few minutes).
- **Testing:** on 30 new random fields and on the test and real fields, with 1 try (the placement it scores highest) and 10 tries (the best of its top 10). Random placements (1 and 10) and all 216 placements are the comparison.

## Results

| Field | CNN, 1 try | Random, 1 try | CNN, best of its top 10 | Random, best of 10 | Best of all 216 | Worst of all 216 |
|---|---|---|---|---|---|---|
| 30 new random fields (mean) | 57.4 | 57.5 | 60.7 | 61.0 | 63.2 | 51.0 |
| Test field | 222 | 222.1 | 228 | 227.2 | 230 | 210 |
| Real field | 398 | 390.2 | 404 | 399.4 | 405 | 377 |

![Results](charts/cnn_placement.png)

## What this shows

- **On new random fields, the network is no better than random.** It closes 49% of the gap from the worst to the best placement with one try, against 52% for a random one. With 10 tries it closes 78%, against 80% for random.
- **On the real field it did better:** 398 hexagons with one try against 390 on average for random, and 404 of the best possible 405 with 10 tries. On the test field it matched random. One field is too few to call that a real gain.
- **Its training loss kept falling (3.04 → 2.88 from epoch 20 to 40) while the test results didn't improve,** so it learned the training fields rather than a rule that carries over.

Together with case 20, this points to the same answer. Which placement wins depends on where lattice points fall against the fence and no-go edges, a detail that shifts with every small change to the field. Learning it needs far more fields than 300, or a network built to respect the lattice's symmetry (shifting the field by one lattice period gives the same answer). For now, the cheapest good answer for a new field is still a short search: 10 random placements reach within 1 to 4% of the best.

Run: `python cases/24_cnn_placement/cnn_placement.py` (makes `data.npz` on the first run).
