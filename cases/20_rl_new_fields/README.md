# Case 20: a placement policy that reads the field (carries over to new fields)

Case 10's reinforcement learning finds a good grid placement for one field and has to start again on the next. Here the policy reads the field first and answers with a placement straight away, with no search on the new field.

- **What it sees:** the field shrunk to 8 × 8 (the share of no-go in each cell), the fence's main directions mod 60° (sin and cos of 6θ, weighted by edge length) and the free share.
- **What it answers:** a Gaussian over the placement (shift u, v and twist φ), with its mean a learned function of what it sees.
- **Reward:** hexagons in one connected path, as in cases 1-10, compared only with the other samples on the same field, so big and small fields count alike.
- **Training:** REINFORCE on 300 randomly made fields (a random fence, sometimes long and thin, at a random angle, and 2-7 no-go blobs), 8 samples per field, 6 rounds (14,400 placements, about 7 minutes).

## Results on fields it never saw

| Field | Policy, 1 try | Random, 1 try | Policy, best of 10 | Random, best of 10 | Search, 250 tries |
|---|---|---|---|---|---|
| 20 new random fields (mean) | 60.1 | 60.8 | 63.7 | 63.7 | |
| Test field | 218 | 221.8 | 226 | 227 | 235 |
| Real field | 387 | 388.4 | 399 | 395 | 404 |

![](charts/new_fields.png)

## What this shows

The policy didn't learn to beat a random placement: the mean reward stayed at 65.3-65.4 hexagons through all six rounds. I think there are two reasons:

1. **The placement matters little next to the field.** On one field the best and worst placements differ by only about 5%, so the signal is small against the noise between samples.
2. **A coarse picture can't see what matters.** Which placement wins depends on where the lattice points fall against the fence and the no-go edges, at the scale of one hexagon. An 8 × 8 picture can't see that, and the best shift jumps around as the field changes a little.

So for a new field, the cheapest good answer is still a short search: ten random placements already get within 3% of the 250-placement search on both fields. A policy that could carry over would need to see the field at hexagon scale (a convolutional network over the full mask), or to learn which way to move a placement rather than where it lands. Both would need more than numpy.

Run: `python cases/20_rl_new_fields/rl_new_fields.py`
