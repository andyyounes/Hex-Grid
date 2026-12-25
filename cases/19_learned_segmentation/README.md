# Case 19: a calibrated segmentation model, "partly no-go" against "unsure"

Case 7 gives each hexagon one no-go probability, so a hexagon half covered by a tree and a hexagon the camera can't read (sun glare) both come out near 0.5. Here a small learned model gives every pixel a calibrated no-go probability, and each hexagon gets two numbers instead:

- **f, how much of it is no-go:** the share of its pixels with p > 0.5. A hexagon half under a tree has f ≈ 0.5.
- **u, how unsure the model is:** the mean entropy of p over the hexagon, in bits (0 = sure, 1 = a coin toss). Glare makes u high.

Partly no-go is a geometry question, which the 30% rule of cases 1-4 already answers. Unsure is a question for a second, closer photo.

## The model

- **Input:** the overview photo with the light undone as in case 14, then 14 features per pixel: colour, hue, saturation and brightness, their 5 × 5 local means and spread, and how washed out the raw photo is there.
- **Network:** one hidden layer of 24, trained with Adam on 400,000 balanced pixels from overview photos of both fields in four lights (day, washed out as in QLabs, dusk, dusk with sun glare). Pure numpy.
- **Labels:** from the scene itself (the tree discs, lakes and building roofs where QLabs puts them), so no hand labelling.
- **Calibration:** training on balanced pixels makes the model call no-go too often, because no-go is rarer than that in a real photo. Temperature scaling with a shift (Platt), fitted on held-out photos as they come, fixes it: the calibration error drops from 0.024 to 0.002, and on unseen photos it is 0.004.

## Results on unseen photos (new photo positions, and two lights it never trained on)

| Field, light | IoU, model | IoU, colour thresholds | Hexagons partly no-go (sure) | Hexagons unsure |
|---|---|---|---|---|
| Test, washed with sky tint | 0.923 | 0.842 | 8 | 14 |
| Test, dusk 0.3 | 0.903 | 0.324 | 6 | 15 |
| Test, dusk with glare | 0.806 | 0.197 | 4 | 30 |
| Real, washed with sky tint | 0.925 | 0.855 | 16 | 24 |
| Real, dusk 0.3 | 0.902 | 0.307 | 9 | 28 |
| Real, dusk with glare | 0.517 | 0.111 | 7 | 70 |

IoU is pixel overlap with the true no-go area. "Partly no-go (sure)" means 0.15 < f < 0.85 with u < 0.3 bits; "unsure" means u ≥ 0.3 bits.

- The model finds the no-go pixels far better than the colour thresholds in the dark (0.90 against 0.31-0.32). Case 14 still found every no-go hexagon at dusk 0.3, because it counts blocks, not pixels, but its pixel map was poor.
- Glare doubles or triples the unsure hexagons. On the test field they sit under the glare spot, as the first chart shows. In daylight the unsure ones are mostly tree edges.
- The real field under glare is still hard (IoU 0.52). The glare hides part of its lake, and there the model is only a little unsure (light purple in the second chart) when it should be very unsure. So under heavy glare, a hexagon the model calls free isn't safe to trust; case 17's merge of photos from two sides is the better answer there.

![](charts/test_field_dusk_glare_partly_vs_unsure.png)

![](charts/real_field_dusk_glare_partly_vs_unsure.png)

![](charts/reliability.png)

## In case 14

`python cases/14_onsite_planning/plan_onsite.py --segmenter model` uses this model for the no-go pixels in place of the colour thresholds. It found 29 of 29 and 61 of 61 no-go hexagons on dusk photos, and 60 of 61 on my QLabs screenshot (the colour thresholds found 61), since it was trained on drawn overview photos and not on QLabs itself. Training on QLabs photos would close that gap.

## Limits

- The labels come from my own drawn scene, so this shows the method, not a model for real farm photos. My segmentation model from case 2 isn't in this repository, so it isn't compared here.
- Run: `python cases/19_learned_segmentation/learned_seg.py` (about two minutes).

## Part 2: a real QLabs photo, and glare

[`qlabs_glare.py`](qlabs_glare.py) tries both open points from the to-do list.

**Training on a QLabs photo.** I have one QLabs overview of the real field ([docs/images/qlabs_overview_real_field.png](../../docs/images/qlabs_overview_real_field.png)). QLabs draws its own tree and lake shapes, so its pixels are labelled by hexagon: near a no-go centre is no-go, far from every no-go centre and building is free, and the ring between is left out. The left half joined the training pixels, and the right half was held out.

| | Pixel accuracy on the held-out half (clear pixels) |
|---|---|
| Drawn photos only | 0.999 |
| With the QLabs half added | 0.958 |

The model trained only on drawn photos already reads the QLabs photo almost perfectly on clear pixels. Adding half of one QLabs photo made it slightly worse: one photo is too little to learn from, and it pulls the model towards that photo's exact lighting. A fair test needs several QLabs overview photos (both fields, a few heights and lights), which I can take on my computer.

**Being more unsure under heavy glare.** Two fixes were tried on unseen dusk photos with glare:
- A temperature that grows with how washed out the photo is at that pixel, $p = \sigma\big(z / (T(1 + k\,w)) + c\big)$, fitted by likelihood. The fit chose almost no growth ($k = 1$, the smallest non-zero value tried), and nothing changed.
- A rule that anything under heavy glare is unsure. It flagged 25% (test field) and 36% (real field) of the no-go pixels the model wrongly calls free, against 25% and 34% without it.

Neither fix catches most of the mistakes, because most wrongly free pixels aren't washed out: they are dark, low-contrast lake and tree edges that look like grass, so the model is confidently wrong there. A single pixel can't show what the photo doesn't. The answer remains case 17's: take a second photo from the other side and merge the two where each has no glare.
