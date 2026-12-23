# Case 3: soft no-go costs

Hard no-go zones stay blocked. Some ground is risky but passable: on the test field that is the dirt roads (vehicles) and the ground right next to shrubs; on the real field it is heatmap colour between cyan and yellow. Each edge costs its length times (1 + lambda x mean risk), and A\* finds the cheapest route for lambda = 0, 1, 3 and 10. Both fields come from my drone photo.

### Test field

**Routes for each lambda over the risk map**

![Routes for each lambda over the risk map](charts/test_field_soft_no_go_1_routes.png)

**Distance against risk**

![Distance against risk](charts/test_field_soft_no_go_2_trade_off.png)

### Real field

**Routes for each lambda over the risk map**

![Routes for each lambda over the risk map](charts/real_field_soft_no_go_1_routes.png)

**Distance against risk**

![Distance against risk](charts/real_field_soft_no_go_2_trade_off.png)

| lambda | Test field: length / risk exposure | Real field: length / risk exposure |
|---|---|---|
| 0 (shortest) | 72.7 / 1.8 | 86.6 / 1.1 |
| 1 | 72.7 / 1.5 | 86.6 / 0.4 |
| 3 | 72.7 / 1.5 | 86.6 / 0.4 |
| 10 | 76.2 / 1.1 | 86.6 / 0.4 |

On both fields, a different route of the same length already cuts the risk (by 17% on the test field and 64% on the real field). On the test field, 5% more distance (lambda 10) cuts it by 39%.
