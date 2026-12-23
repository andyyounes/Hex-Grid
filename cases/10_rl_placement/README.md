# Case 10: reinforcement learning for grid placement

The placement is one action $a = (u, v, \varphi)$: a shift inside one lattice period and a twist in $[0°, 60°)$. The reward is the number of hexagons in one path. A Gaussian policy $\pi(a) = \mathcal{N}(\mu, \mathrm{diag}\,\sigma^2)$ is trained with REINFORCE (Williams 1992), with the batch mean as baseline:

$$\nabla J \approx \frac{1}{B}\sum_{b=1}^{B} (R_b - \bar R)\, \nabla \log \pi(a_b), \qquad \nabla_\mu \log \pi = \frac{a-\mu}{\sigma^2}, \qquad \nabla_{\log\sigma} \log \pi = \frac{(a-\mu)^2}{\sigma^2} - 1$$

It gets the same budget as the searches in cases 1-2: 250 placements, in batches of 10. Three seeds are run.

### Real field

![Real field](charts/real_field_rl_1_convergence.png)

### Test field

![Test field](charts/test_field_rl_1_convergence.png)

| | Real field: hexagons (found after) | Test field: hexagons (found after) |
|---|---|---|
| Grid search | 404 (2) | 232 (173) |
| Monte Carlo | 402 (85) | 230 (72) |
| Genetic algorithm | 399 (40) | **235** (145) |
| REINFORCE, seed 0 | 407 (180) | 229 (71) |
| REINFORCE, seed 1 | **409** (164) | 231 (103) |
| REINFORCE, seed 2 | 405 (213) | 231 (12) |

On the real field every REINFORCE run beat all three earlier searches, up to 409 hexagons. On the test field the GA stays best. The policy learns one field at a time, so it doesn't carry over to a new field yet; a policy that reads the field image (for example a small convolutional network) would be needed for that.
