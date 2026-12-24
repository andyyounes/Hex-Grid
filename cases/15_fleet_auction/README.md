# Case 15: drones share the on-site plan by auction

Case 14 has one drone take the overview photo, plan on site and fly. Here several drones take part. The drone that took the photo, the scout, hovers while it plans, then shares the battery flights with the others by radio. The drones then have to agree on who flies what, and keep going if one of them breaks.

![Each drone's share](out/kinematic/charts/shares_test_field_1_auction.png)

## How the flights are shared

Three ways are compared on the case 14 plans (244 hexagons in 8 flights on the test field, 412 in 14 on the real field):

| | who decides | how |
|---|---|---|
| **zones (50/50 split)** | fixed before the mission | The field is cut into one zone per drone, each with the same number of hexagons. Whole flights are grouped by their direction from the base, so each zone is one piece of the field. With two drones this is a 50/50 split. |
| **central (LPT)** | a ground computer | Longest flight first to the drone that is free first, as in [case 13](../13_multi_drone). |
| **auction** | the drones themselves | Every drone bids for every open flight with the time at which it would finish it. The lowest bid wins one flight per round, until every flight is taken. |

The auction bid of drone $d$ for flight $f$ is

$$
b_{d,f} = F_d + T_{d,f}, \qquad F_d \leftarrow b_{d,f} + T_\text{swap} \text{ when } d \text{ wins } f
$$

where $F_d$ is the time at which drone $d$ is free, $T_{d,f}$ the predicted time of flight $f$ flown from $d$'s pad at $d$'s height (case 12 controller, stand-in drone), and $T_\text{swap} = 30$ s the battery swap. Each round every drone broadcasts its best bid, $K - 1$ messages each, so a full auction costs $K(K-1)$ messages per flight. This is a sequential greedy auction, which is the result the consensus-based bundle algorithm (CBBA) reaches when every drone can hear every other [1]. The scout bids from where it hovers, so its first flight starts later.

## When a drone breaks

Part-way through the mission (at 40% of the planned time), drone 2 has a fault and flies straight back to its pad at its own height.

* With **zones** or **LPT** the plan was made before take-off, so drone 2's unfinished hexagons are missed.
* With the **auction**, drone 2 broadcasts what it has not done. That is the rest of its current flight and its queued flights. The rest of a flight keeps the original route, which goes around the no-go zones, but it only stops at the hexagons not yet photographed. The other drones bid for this work with their projected free time, and the winners add it to the end of their queues.

A central planner that re-plans after the fault would also photograph everything, but only while the ground computer can reach every drone. The auction needs no ground computer.

## Safety in the air

Each drone flies at its own height (1.5, 2.5 and 3.5 m). The danger is a drone going up or down through the other drones' heights, above its pad near the base. So:

1. A drone that wants to climb or come down first waits until nobody is within $D_\text{safe} + 0.5$ m of its pad, at any height it will pass through. The extra 0.5 m is how far a drone still slides after it is told to stop (1 m/s, 1.5 m/s² braking, 0.35 s lag).
2. Once it has started, it owns that column of air, and the others stay out of it.
3. Between cruising drones, the lower number goes first, as in case 13.

The scout comes down straight above its pad from survey height, so rule 1 covers it too. In every run below no two drones were ever closer than $D_\text{safe} = 1$ m sideways while less than $0.8$ m apart in height, and there were no collisions.

## Results (stand-in drones, three drones, photo and planning included)

![Coverage](out/kinematic/charts/compare_2_coverage.png)

| | test field, no fault | test field, drone 2 fault | real field, no fault | real field, drone 2 fault |
|---|---|---|---|---|
| zones (50/50 split) | 9.3 min | 227 of 243 hexagons, 9.3 min | 13.3 min | 339 of 411, 13.3 min |
| central (LPT) | **7.7 min** | 212 of 243, 7.7 min | **12.9 min** | 327 of 411, 12.6 min |
| auction | 8.1 min | **243 of 243, 9.8 min** | 13.3 min | **411 of 411, 16.1 min** |

With two drones a fault hurts more: zones keep 206 of 243 and 293 of 411 hexagons, LPT 178 and 292, while the auction photographs all of them in 15.2 and 28.0 min.

* With no fault, LPT is the fastest. It sorts all flights by length before it gives any out, and the auction can't do that because every round it only takes the best bid. The auction is 0.4 min slower on the test field and 0.4 min on the real field.
* Zones are the slowest with no fault. Equal hexagon counts are not equal times, since some zones are further from the base or have more turns.
* With a fault, only the auction still photographs every hexagon. It takes longer because the other drones do drone 2's work too, instead of skipping it.
* The auction used 48 radio messages on the test field and 84 on the real field, plus 6 and 8 more to re-auction after the fault.

![Test field schedule with a fault](out/kinematic/charts/fault_schedule_test_field_3_auction.png)

![Test field with a fault, LPT](out/kinematic/charts/fault_map_test_field_2_lpt.png)

![Test field with a fault, auction](out/kinematic/charts/fault_map_test_field_3_auction.png)

## Run

```bash
python cases/15_fleet_auction/auction.py                     # all three ways, 2 and 3 drones, with and without a fault
python cases/15_fleet_auction/plot_auction.py                # the charts
python cases/15_fleet_auction/auction.py --backend qlabs --field test_field --drones 3 --method auction
python cases/15_fleet_auction/auction.py --backend qlabs-shape --field test_field --drones 3 --method auction --time-scale 4
```

`--fault 0` turns the fault off, `--fault 3 --fault-at 0.6` breaks drone 3 at 60% of the planned time, and `--no-survey` skips the scout's climb. The plan is read from case 14: `out/qlabs/plan_<field>.json` if you ran case 14 in QLabs, otherwise `out/simulate`.

## Limitations

* Every drone hears every other drone. With a limited radio range, CBBA needs extra rounds to agree, and that isn't simulated here.
* The fault is a clean return to the pad. A drone that just stops answering would need the others to notice it is silent first.
* Bids use predicted flight times from the stand-in drone. The QDrone 2's own times should be fitted in QLabs (see the to-do list in the main README).

## References

1. H.-L. Choi, L. Brunet and J. P. How, "Consensus-based decentralized auctions for robust task allocation," *IEEE Transactions on Robotics*, 25(4), 912–926, 2009.
2. M. G. Lagoudakis et al., "Auction-based multi-robot routing," *Robotics: Science and Systems*, 2005.
