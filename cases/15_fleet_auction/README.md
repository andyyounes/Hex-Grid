# Case 15: drones share the on-site plan by auction

Case 14 has one drone take the overview photo, plan on site and fly. Here several drones take part. Drone 1, the scout, climbs until its downward camera sees the whole field, takes the overview photo, and hovers there while it segments the photo and plans (case 14). It then shares the battery flights with the others by radio. The drones have to agree on who flies what, keep out of each other's way, and keep going if one of them breaks.

## Coordination in short

Two layers keep the fleet working together:

1. **Who flies what:** an auction. Each drone bids for each battery flight with the time at which it would finish it, and the lowest bid wins. A drone that breaks broadcasts its unfinished hexagons and the others bid for them again.
2. **Not hitting each other:** one flying height per drone, a clear column of air above a pad before a drone climbs or lands, and the lower number goes first between cruising drones.

In the simulation the drones' messages are counted, not sent: everything runs in one Python script.

![Each drone's share](out/kinematic/charts/shares_test_field_1_auction.png)

## How the flights are shared

Three ways are compared on the case 14 plans (233 hexagons in 7 flights on the test field, 393 in 14 on the real field; the base hexagon is the take-off point, so 232 and 392 photo stops):

| | who decides | how |
|---|---|---|
| **zones (50/50 split)** | fixed before the mission | The field is cut into one zone per drone, each with the same number of hexagons. Whole flights are grouped by their direction from the base, so each zone is one piece of the field. With two drones this is a 50/50 split. |
| **central (LPT)** | a ground computer | Longest flight first to the drone that is free first, as in [case 13](../13_multi_drone). |
| **auction** | the drones themselves | Every drone bids for every open flight with the time at which it would finish it. The lowest bid wins one flight per round, until every flight is taken. |

The auction bid of drone $d$ for flight $f$ is

$$
b_{d,f} = F_d + T_{d,f}, \qquad F_d \leftarrow b_{d,f} + T_\text{swap} \text{ when } d \text{ wins } f
$$

where $F_d$ is the time at which drone $d$ is free, $T_{d,f}$ the predicted time of flight $f$ flown from $d$'s pad at $d$'s height (case 12 controller, stand-in drone), and $T_\text{swap} = 30$ s the battery swap. Each round every drone broadcasts its best bid, $K - 1$ messages each, so a full auction costs $K(K-1)$ messages per flight. This is a sequential greedy auction, which is the result the consensus-based bundle algorithm (CBBA) reaches when every drone can hear every other [1]. The scout bids from where it hovers, so its first flight starts later. With the stand-in drones the scout's climb is a stand-in too and the plan comes from case 14's saved file. In QLabs the scout really takes the photo and plans in the same run (see Run).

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
| zones (50/50 split) | **7.6 min** | 193 of 232 hexagons, 7.6 min | **11.9 min** | 324 of 392, 11.6 min |
| central (LPT) | 7.8 min | 171 of 232, 5.6 min | 12.4 min | 342 of 392, 12.4 min |
| auction | 7.9 min | **232 of 232, 8.3 min** | 12.7 min | **392 of 392, 15.5 min** |

With two drones a fault hurts more: zones keep 182 of 232 and 288 of 392 hexagons, LPT 185 and 284, while the auction photographs all of them in 13.1 and 27.1 min.

* With no fault, the three are within 0.8 min of each other, and the zones happen to come out fastest on both fields. The auction is the slowest by a little: every round it only takes the best bid, while LPT sorts all flights by length first, and the zones keep each drone's flights close together.
* With a fault, only the auction still photographs every hexagon. It takes longer because the other drones do drone 2's work too, instead of skipping it. (LPT with a fault finishes early on the test field because drone 2's work is simply dropped.)
* The auction used 42 radio messages on the test field and 84 on the real field, plus 6 and 8 more to re-auction after the fault.

![Test field schedule with a fault](out/kinematic/charts/fault_schedule_test_field_3_auction.png)

![Test field with a fault, LPT](out/kinematic/charts/fault_map_test_field_2_lpt.png)

![Test field with a fault, auction](out/kinematic/charts/fault_map_test_field_3_auction.png)

### Trajectories and the live map

With `--backend qlabs` a live map window, next to the camera window, draws the field from above while the drones fly: each drone as a numbered dot with its height and trail, what it is doing, and every hexagon filling in with the colour of the drone that photographed it (`--live-map off` turns it off). Its last frame is saved as `charts/<field>_<drones>_<method>_<ok|fault>_live_map.png`.

Every run draws each drone's path from above and in 3D, in `out/<backend>/charts/`. From above, the path of the drone that breaks stops at the cross, and its unfinished hexagons are flown by the others. In 3D, the scout's climb for the photo stands out above the three flying heights.

![Paths from above, with a fault](out/kinematic/charts/test_field_3_auction_fault_trajectory_top.png)

![Paths in 3D, with a fault](out/kinematic/charts/test_field_3_auction_fault_trajectory_3d.png)

## Run

```bash
python cases/15_fleet_auction/auction.py                     # all three ways, 2 and 3 drones, with and without a fault
python cases/15_fleet_auction/plot_auction.py                # the charts
python cases/15_fleet_auction/auction.py --backend qlabs --field test_field --drones 3 --method auction
python cases/15_fleet_auction/auction.py --backend qlabs-shape --field test_field --drones 3 --method auction --time-scale 4
```

With `--backend qlabs`, open QLabs and the QDrone 2 Plane workspace first. The script builds the field with its calibration squares and spawns the drones on pads around the middle of the field. Drone 1 climbs, takes the overview photo with its downward camera and plans while it hovers, exactly as in case 14 (the photo, segmentation and plan charts go to `out/qlabs/charts/`). Then the auction shares the flights out and all drones fly. A window shows every drone's downward camera side by side, with what each drone is doing (`--live front` for the front cameras, `--live none` for no window). `--saved-plan` skips the photo and uses case 14's saved plan instead.

`--fault 0` turns the fault off (in QLabs that also means one run instead of two), `--fault 3 --fault-at 0.6` breaks drone 3 at 60% of the planned time, and `--no-survey` skips the scout's climb with stand-in drones. Without QLabs the plan is read from case 14: `out/qlabs/plan_<field>.json` if you ran case 14 in QLabs, otherwise `out/simulate`.

## Limitations

* Every drone hears every other drone. With a limited radio range, CBBA needs extra rounds to agree, and that isn't simulated here.
* The fault is a clean return to the pad. A drone that just stops answering would need the others to notice it is silent first.
* In QLabs the pads ring the middle of the field, not the planned base, because the drones are placed before the photo is taken. Each drone's first and last legs are a few metres longer for it.
* Bids use predicted flight times from the stand-in drone. The QDrone 2's own times should be fitted in QLabs (see the to-do list in the main README).

## References

1. H.-L. Choi, L. Brunet and J. P. How, "Consensus-based decentralized auctions for robust task allocation," *IEEE Transactions on Robotics*, 25(4), 912–926, 2009.
2. M. G. Lagoudakis et al., "Auction-based multi-robot routing," *Robotics: Science and Systems*, 2005.
