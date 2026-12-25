# Case 22: full CBBA with bundles

Case 15's auction gives out one flight per round, and every drone has to hear every other drone. CBBA (consensus-based bundle algorithm, Choi, Brunet and How 2009) lets each drone bid on several flights at once, a bundle, and reach agreement by talking only to the drones in radio range.

## How it works

- **Bundle building:** each drone adds, one at a time, the flight that raises its score most, at the best place in its queue, as long as its bid beats the best bid it knows. A flight finished at time $T$ earns $e^{-T/\tau}$, so drones prefer to finish early and share the work. $\tau$ is the time one drone would need for all flights, divided by the fleet size.
- **Consensus:** each drone tells its neighbours, for every flight, the best bid it knows, who made it and when it last heard from each drone. The decision rules of Choi et al. (Table 1) say whom to believe. A drone outbid on a flight drops it and every flight it added after it.
- **Repeat** until no drone changes anything.

Two layouts, with 3, 4 and 6 drones on both fields:
- **Pads together:** every pad in the ring around the base, as in cases 13 to 15, so every drone hears every other.
- **Pads spread:** the pads around the edge of the field, and each drone's radio reaches only its two neighbours. The one-flight-a-round auction can't run here, because it needs everyone to hear every bid. (With 3 drones the two neighbours are everyone.)

## Results

| Field, drones | Auction (one a round): time, messages | CBBA, pads together: time, messages, rounds | CBBA, pads spread: time, messages, rounds | Best possible time |
|---|---|---|---|---|
| Test, 3 | 5.6 min, 42 | 5.6 min, 54, 9 | 5.9 min, 54, 9 | 5.0 min |
| Test, 4 | 4.9 min, 84 | 4.9 min, 96, 8 | 5.2 min, 72, 9 | 4.5 min |
| Test, 6 | 3.1 min, 210 | 3.1 min, 270, 9 | 3.3 min, 120, 10 | 2.6 min |
| Real, 3 | 10.6 min, 78 | 10.6 min, 72, 12 | 11.3 min, 72, 12 | 10.3 min |
| Real, 4 | 8.4 min, 156 | 8.4 min, 108, 9 | 8.9 min, 120, 15 | |
| Real, 6 | 6.1 min, 390 | 6.1 min, 360, 12 | 6.6 min, 168, 14 | |

Times are the mission time (the last drone's finish). "Best possible" tries every way of splitting the flights, which is only feasible for the smaller cases.

- **With everyone in range, CBBA reaches exactly the auction's result**, as Choi et al. prove. On the real field it needs fewer messages (72 to 360 against 78 to 390), because a round settles several flights at once. On the test field, with only 7 flights, it needs a few more.
- **With neighbours only, CBBA still agrees**, hop by hop, in 9 to 15 rounds, with no flight given twice. With 6 drones it sends half the messages or fewer (120 against 270, 168 against 360), since each drone talks to two others, not five. The 4 to 7% longer missions come from the pads, not from CBBA: drones whose pads are at the edge fly farther to the base where every flight starts.
- **A drone dropping out:** after drone 2's first flight, the others re-ran CBBA on what was left and took every remaining flight (1 to 10 flights) in 3 to 12 rounds.
- **Limit:** CBBA, like the greedy auction, is 2% (real field, 3 drones) to 19% (test field, 6 drones) slower than the best possible split. Greedy bids can't undo an early choice, and with few, unequal flights that shows.

![Test field](charts/test_field_cbba.png)

![Real field](charts/real_field_cbba.png)

Run: `python cases/22_cbba/cbba.py` (uses case 14's plans and case 15's flight times).
