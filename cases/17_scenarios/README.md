# Case 17: scenarios, and how the drones work them out together

Things happen in a real field: a tractor drives through, the wind picks up, a battery is old, the radio doesn't reach, there's one charger, the farmer wants some patches first, the light fades. Each scenario here adds one of these to the case 15 mission (case 14's on-site plan, flown by several drones with zones + auction) and gives the drones a way to deal with it together.

Each scenario is flown twice with the stand-in drones: once where the drones carry on as planned (baseline), and once where they coordinate. The difference is the effect of the coordination.

![Baseline against coordinated](charts/compare.png)

| scenario | what happens | how the drones coordinate | test field | real field |
|---|---|---|---|---|
| **tractor** | a tractor drives across the field, through the strip a drone is about to photograph | the drone that sees it in its downward camera broadcasts where it is and where it is heading; every drone takes the hexagons in its path out of its route and flies around them; when it has left, the skipped hexagons go up for auction as one flight | photos with the tractor in them: **3 → 0**, 6.6 → 7.6 min | **2 → 1**, 12.2 → 12.1 min |
| **radio** | drone 2 breaks part-way; radios reach 3 m | its unfinished work spreads from drone to drone (gossip, one hop every 0.5 s) and is auctioned among the drones that know; one that hears later can still win flights nobody has started | everyone knew after 73.4 s, shared out after 17.9 s, same 6.3 min as with full radio | everyone knew after 0.8 s, same 10.1 min |
| **charger** | 5 drones, 1 charger | each drone charges only what its next flight needs, the shortest charge goes first, and every request and booking is broadcast | 7.5 min either way: only 7 flights for 5 drones, so nobody waits | **18.9 → 17.6 min**, waiting 27.0 → 24.3 min |
| **wind** | the wind rises from calm to 0.46 m/s part-way | each drone measures the wind from the push its controller needs to hold every photo hover and shares it; flights nobody has started are re-cut for the battery with the wind's extra energy and auctioned again | flights into the 20% reserve: **3 → 0**, 7.2 → 8.1 min | **3 → 0**, 12.9 → 13.7 min |
| **battery** | drone 2's battery holds half the charge | it checks every step whether it can still get home (point of no return), not just whether 20% is left; it returns or lands on the nearest free hexagon, and the others take over its work | fixed 20%: landed in the field at 25 units; point of no return: **back on its pad** at 50.5 units | same: 25 units in the field against 51.1 on its pad |
| **hotspots** | the farmer marks 3 patches to photograph first | a short hotspot flight is auctioned before anything else; the other flights pass over those hexagons | every hotspot photographed after **6.3 → 3.0 min** (whole mission 6.6 → 8.1 min) | **11.3 → 3.6 min** (12.2 → 12.5 min) |
| **dusk** | dim orange light, and the low sun glaring into one camera | the colour squares measure the light, one straight-line fit per colour channel; two drones photograph from opposite sides and their maps are merged where each photo has no glare | with glare, no-go found **21 → 29 of 29** (light 0.45) | **27 → 59 of 61** |

Every hexagon was photographed in every run, and no run had a collision or two drones too close.

## Tractor

![Tractor, baseline](charts/test_field_tractor_baseline.png)

![Tractor, coordinated](charts/test_field_tractor_coordinated.png)

The tractor (0.7 m, 0.2 m/s) turns up when a quarter of the field is done, timed so it crosses a drone's path when the drone gets there. A drone sees it when it is inside its camera footprint, $h \tan 35^\circ$ at height $h$. The first sighting and one every 5 s are broadcast ($K-1$ messages each). From two sightings the drones estimate its velocity $\hat v$ and block every hexagon within $r_t + 0.45\,\text{m} + s/2$ of the segment from its last position $\hat p$ to $\hat p + 30\,\text{s} \cdot \hat v$, where $s$ is the hexagon spacing. A flying drone whose route touches a blocked hexagon gets a new route from where it is, around them on the hexagon graph (A*). A drone about to take off with such a flight gets the same treatment. Once the tractor has left, the skipped hexagons (7 on the test field, 15 on the real field) become one flight, ordered nearest first, and the auction gives it to the drone that can finish it first. On the real field one photo still had the tractor in it: it was taken before any drone had seen the tractor. On the test field the extra revisit flight costs a minute.

## Radio shadow

![Radio](charts/test_field_radio.png)

At full range (case 15) a broken drone's work is auctioned at once. Here a drone only hears drones within $R = 3$ m. Every 0.5 s each drone that knows about the open work tells every drone in range that doesn't (1 message per link). Once the set of drones that know has stopped growing for 2 s, or everyone knows, they auction the flights among themselves. If more drones learn about it later, flights that nobody has started yet are auctioned again with them included. On the test field the drones were spread out when drone 2 broke. The first drones that heard about it shared the work after 17.9 s, and it took 73.4 s until everyone had heard, but the mission took no longer than with full radio. On the real field they were all within range (0.8 s).

`--radio-range` sets $R$.

## One charger

![Charger, coordinated](charts/real_field_charger_coordinated.png)

The battery model and the policies are the ones from [case 16](../16_charging): a full charge takes `--ratio` times as long as flying a full battery empty (1 here, a fast charger; case 16 uses 3), and a drone takes off only with at least its next flight's energy plus 20% of the battery. In the baseline each drone charges to full and the charger goes to whoever came first. With coordination each drone charges only what its next flight needs, and the shortest charge goes first.

## Wind

![Wind, baseline](charts/real_field_wind_baseline.png)

The wind pushes every drone in the air: it is added to the velocity command, and the controller has to hold the position against it, in the stand-in drone and in QLabs alike. While a drone hovers for a photo, its controller pushes back with exactly $-w$, so the mean command over a second of hover is its wind estimate $\hat w$. Each drone shares its estimate when it changes by more than 0.05 m/s. When the fleet's mean estimate is above 0.2 m/s and steady, the flights nobody has started are cut again along the tour with the energy in wind:

$$
E = \sum_\text{legs} L \left(\frac{\lVert v\,u - \hat w\rVert}{v}\right)^2 + 2\Theta
$$

for a leg of length $L$ in direction $u$ flown at ground speed $v$: the drone needs airspeed $\lVert v\,u - w\rVert$, and its power grows with the square of the airspeed. A headwind leg costs more than a tailwind leg saves, so a flight planned for calm air can eat into the reserve. The new flights are auctioned again. That costs about a minute (one to three more flights), but no flight that took off after the wind had risen ate into the 20% reserve. Without the re-cut, 3 flights on each field did.

## Tired battery

![Battery, fixed reserve](charts/test_field_battery_baseline.png)

![Battery, point of no return](charts/test_field_battery_coordinated.png)

Drone 2's battery holds 125 of 250 units and drains as its flight's planned energy over its predicted time. With a fixed 20% reserve it turned back at 25 units, too far away to get home, and had to land on the nearest free hexagon. With a point-of-no-return check it turns back as soon as

$$
B \le 1.15\,\frac{d_\text{pad}}{s_c} + 4 + 0.05\,B_\text{max}
$$

where $d_\text{pad}$ is the straight-line distance to its pad in metres and $s_c$ the metres per field unit. It turned back at 50.5 units and landed on its own pad. Either way, its unfinished work went up for auction and every hexagon was photographed.

## Hotspots first

![Hotspots, baseline](charts/real_field_hotspots_baseline.png)

![Hotspots, coordinated](charts/real_field_hotspots_coordinated.png)

The three patches (5 hexagons each) are spread out. With coordination, one flight visits them nearest patch first and goes to the drone with the lowest bid, at the front of its queue. The regular flights still pass over those hexagons, but don't stop for them. The patches the farmer cares about are done in 3.0 instead of 6.3 min on the test field and 3.6 instead of 11.3 min on the real field. The extra flight costs some time on the test field (8.1 instead of 6.6 min for the whole mission), and almost nothing on the real field (12.5 instead of 12.2 min).

## Dusk

![Dusk, real field](charts/real_field_dusk.png)

![Dusk light](out/kinematic/test_field_dusk_0.45.jpg)

![Dusk light with glare](out/kinematic/test_field_dusk_0.45_glare.jpg)

The photo is darkened and tinted orange (gain 0.45 and lower, tint 1 : 0.78 : 0.55 for red, green and blue), with haze and sensor noise. The calibration squares measure the light: one straight-line fit per colour channel, $\text{seen}_c = \alpha_c\,\text{true}_c + \beta_c$, undoes it, and a square caught in glare is left out of the fit. A dark photo is median-filtered before segmentation, since undoing the light also amplifies the noise. Without glare one drone's photo still finds every no-go hexagon down to light 0.3.

With glare, a bright washed-out patch hides what's under it. Two drones photograph the field from opposite sides, so the glare falls in different places. Both photos are put on one grid in metres. A pixel's no-go or fence colour counts only where its photo has no glare, and a spot glared in every photo counts as no-go (unknown, so keep away). That brings the no-go hexagons found from 21 to 29 of 29 on the test field and from 27 to 59 of 61 on the real field (light 0.45). The fence is still poorly found under glare (overlap 0.4 to 0.7). It is the one thing a real farm already knows from its boundary map.

## Run

```
python cases/17_scenarios/scenarios.py                                   # every scenario, stand-in drones
python cases/17_scenarios/scenarios.py --scenario tractor --field both
python cases/17_scenarios/plot_scenarios.py                              # the charts
```

In QLabs (open the QDrone 2 Plane workspace first), only the coordinated version is flown, and the scout takes the photo and plans first as in case 15:

```
python cases/17_scenarios/scenarios.py --scenario tractor --backend qlabs --field test_field
python cases/17_scenarios/scenarios.py --scenario hotspots --backend qlabs --field test_field
python cases/17_scenarios/scenarios.py --scenario battery --backend qlabs --field test_field
python cases/17_scenarios/scenarios.py --scenario wind --backend qlabs --field test_field
python cases/17_scenarios/scenarios.py --scenario charger --backend qlabs --field test_field --drones 5
python cases/17_scenarios/scenarios.py --scenario radio --backend qlabs --field test_field --drones 4
```

In QLabs the tractor is an orange box driving across the field, and the live map shows it (and the hotspots) as circles. Options: `--drones`, `--radio-range`, `--chargers`, `--ratio`, `--live none` (no camera window), `--live-map off`.

## Limits

- The charger is a slot on the ground, not a place: a drone charges without flying to it.
- The wind is steady once it has risen. Gusts and a wind that changes direction are not modelled.
- In the tractor scenario the hexagon graph only knows the planned hexagons, so a detour can't use hexagons the plan left out.
- The radio range is a sphere. The barn and the ground don't block it.
- Dusk is tested on drawn photos. QLabs' lighting can't be changed from Python, so the dusk scenario has no QLabs run.
