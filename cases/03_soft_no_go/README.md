# Case 3: soft no-go costs

Hard no-go zones stay blocked. Ground next to them is risky but passable: on the test field that is slope below the hard limit, on the real field it is heatmap colour between cyan and yellow. Each edge costs its length times (1 + lambda x mean risk), and A\* finds the cheapest route for lambda = 0, 1, 3 and 10.

![Test field](test_field_soft_no_go.png)
![Real field](real_field_soft_no_go.png)

| lambda | Test field: length / risk exposure | Real field: length / risk exposure |
|---|---|---|
| 0 (shortest) | 58.9 / 9.4 | 86.6 / 1.1 |
| 1 | 58.9 / 9.2 | 86.6 / 0.4 |
| 3 | 62.4 / 6.4 | 86.6 / 0.4 |
| 10 | 65.8 / 5.4 | 86.6 / 0.4 |

On the test field, 6% more distance (lambda 3) cuts risk exposure by 32%, and 12% more (lambda 10) cuts it by 43%. On the real field the shortest route already passes little risky ground, so a different route of the same length removes most of it for free.
