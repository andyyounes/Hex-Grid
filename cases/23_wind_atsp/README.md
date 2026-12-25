# Case 23: wind as an asymmetric TSP

In a steady wind, flying from hexagon $a$ to $b$ no longer costs the same as flying from $b$ to $a$. Alyassi et al. (2023) plan drone missions as an asymmetric TSP for that reason. Here I test whether planning the tour's order for the wind saves energy on these fields.

## Model

A leg of length $L$, flown at ground speed $v$ in direction $u$ against an air flow $w$, needs airspeed $|v u - w|$. Power grows roughly with its square (as in case 17), so

$$c(a \to b) = L\,\frac{|v u - w|^2}{v^2}, \qquad E = \sum c + \beta\,\Theta \quad (\beta = 2)$$

Legs between hexagons that aren't neighbours follow the cheapest path in the wind over the hexagon graph, which can differ out and back.

Compared for winds of 0.3 and 0.5 m/s (the drone flies at 1 m/s) from 8 directions, on both fields:
- **Case 4 tour:** the lowest-energy tour planned with no wind, flown as it is.
- **Reversed:** the same loop flown the other way round.
- **Asymmetric TSP search:** 2-opt (exact asymmetric costs) and Or-opt in the wind, from both of the above.
- **Control:** the same search run with no wind, then flown in the wind.

## Results

| Field, wind | Case 4 tour | Reversed | Asymmetric TSP search in the wind | Same search with no wind, flown in the wind | Flights (case 4 tour) |
|---|---|---|---|---|---|
| Test, no wind | 1398 | | | 1281 | 10 |
| Test, 0.3 m/s | 1484 to 1493 | 1480 to 1488 | 1349 to 1373 | 1358 | 11 to 12 |
| Test, 0.5 m/s | 1645 to 1654 | 1645 to 1650 | 1486 to 1505 | 1495 | 13 to 14 |
| Real, no wind | 2311 | | | 2219 | 19 |
| Real, 0.3 m/s | 2442 to 2463 | 2451 to 2455 | 2350 to 2368 | 2350 | 22 to 23 |
| Real, 0.5 m/s | 2710 to 2719 | 2710 to 2719 | 2583 to 2592 | 2583 | 27 to 28 |

Ranges are over the 8 wind directions. Flights are cut greedily with a 250-unit battery and a 20% reserve.

![Test field](charts/test_field_wind_atsp.png)

![Real field](charts/real_field_wind_atsp.png)

## What this shows

**Planning the order for the wind gains nothing here.** The search in the wind ends within 1% of the same search run with no wind, sometimes above it, sometimes below. The search does save 4 to 9%, but it saves about the same with no wind: that gain comes from the search counting turns along the detours, not from the wind.

The reason is exact for this power model:

$$L\,|u - w|^2 = L\,(1 + |w|^2) - 2\,w \cdot (L\,u)$$

and the sum of $L\,u$ over a closed loop is its net displacement, zero. Every closed tour, and every flight (each starts and ends at the base), costs $(1 + |w|^2)$ times its no-wind leg cost, whatever the wind's direction. The headwind legs and the tailwind legs cancel exactly. The small differences between directions above come only from the turns and from detours chosen differently in the wind.

**The wind matters through the battery split.** A 0.5 m/s wind adds 25% to every leg, so the case 4 tour needs 13 to 14 flights instead of 10 on the test field and 27 to 28 instead of 19 on the real field. Case 17's wind scenario already handles that: the drones measure the wind and re-cut the flights nobody has started.

**When the order would matter:** a power model that isn't quadratic in airspeed, flights that don't return to where they started (several bases), or a wind that changes during the mission. Those are the cases where an asymmetric TSP, as in Alyassi et al., pays off.

Run: `python cases/23_wind_atsp/wind_atsp.py` (about 3 minutes). One hexagon on each field has no path to the others over the hexagon graph, so it is left out here.
