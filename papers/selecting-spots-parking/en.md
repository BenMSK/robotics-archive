> **TL;DR** When another car is hunting for a spot in the same aisle, guess which spot it wants from how it has been moving, and do not pick that one. This Honda Research Institute pipeline does that with a learned intention model, fed by a belief map that fills in the parts of the lot the ego cannot see. In 500 randomized simulated scenarios it parks in 99.8% of runs against drivers who never yield (about 90% for the two earlier approaches), and it never takes a spot another car was heading for.

| At a glance | |
|---|---|
| **Task** | Autonomous valet parking in a lot shared with other drivers: decide which spot to drive to, then park |
| **Input → output** | Known lot map + occluded observations within 11.5 m + 4 s of history for each visible car → a target spot with a Hybrid A\* plan, or "explore", or "wait" |
| **Core idea** | Predict each visible car's intended spot from its past motion with a learned model, after rebuilding that car's bird's-eye view from a belief map; avoid every spot whose belief is above 0.3 |
| **Tested on** | The authors' own 2D simulator: a 40-spot lot, 500 random setups, each run with yielding and with non-yielding drivers |
| **Headline result** | 99.8% success vs 90.4–90.8% against non-yielding drivers; 0% stolen spots vs 3.4–4.6% against yielding ones |
| **Code** | A project website is given (sites.google.com/view/chung2026selecting); the paper does not say whether code is released |

## Why this paper

Parking planners such as TargetTree-RRT\* start working once the slot is chosen. In a real valet-parking run nobody hands you the slot. The car enters, looks around and has to pick one while other drivers are doing the same. Pick the spot someone is about to back into and you block them, race them, or end up waiting in the aisle.

This paper is about that layer above the motion planner: **which slot to drive to**, given what the other cars seem to want. It also measures "social" failures (stolen spots, interrupted drivers) and not only collisions. And its main bottleneck turns out to be the path planner, which is where sampling-based parking planners are strong.

## Before you read

- **Autonomous valet parking (AVP).** The passengers get out at the entrance and the car does the rest: explore the lot, find a spot, deal with other cars, park. Here the ego knows the map (entrance, spot poses, roads) but not which spots are free.
- **Intention.** In this paper, the spot another driver is going to park in, or "keep exploring". It is a long-term goal, not a short piece of trajectory. A trajectory prediction says where the car will be in the next few seconds; an intention says where it will end up.
- **Bird's-eye view (BEV) image.** A top-down picture of the scene around one car, with roads, spots, parked cars and moving cars drawn in different colors. Learned parking predictors take such a picture as input, because the layout around a car says a lot about what it can do next.
- **Belief map.** One number per spot between 0 and 1: how likely it is that the spot is taken or about to be taken by someone else. 0 means "free and nobody wants it", 1 means "a car is in it", 0.5 means "no idea".
- **Cubic Bézier curve.** A smooth curve defined by four points: a start, an end, and two inner control points that set the direction in which the curve leaves the start and arrives at the end. Cheap to compute, and it can bend into a slot.

## The problem

Spot selection is hard for three reasons.

- **Intentions are many and ambiguous.** Any free spot is a possible goal, and drivers in a lot do not follow lanes. A car creeping forward may be heading for the spot ahead, or pulling past a spot in order to back into it.
- **Short-term motion is a weak hint.** The simplest forecast is **constant velocity**: assume the car keeps its current speed and direction. Apply it to a car that is pulling forward before reversing and you conclude it is leaving.
- **The one learned intention model needs data the ego does not have.** ParkPredict+, trained on the Dragon Lake Parking (DLP) dataset, wants a 400 × 400 semantic BEV image of a 40 m square around the *other* car. The ego sees only part of that area. DLP is also the only public parking motion dataset the authors know of: 3.5 hours from one lot.

| Earlier approach | How it picks a spot | Where it fails |
|---|---|---|
| **Implicit** (ParkPredict+ applied to the ego) | Ranks spots for the ego itself; other cars are only obstacles | Never asks what the others want, so it drives to contested spots |
| **Explicit, Future** (Nawaz et al., the occupancy-aware AVP paper in this list) | Predicts each car's future trajectory, then reads the intention off it | Its original tests assumed the true future was known. With a realistic forecast the intention is often wrong |

![Fig. 2, top row: the "Implicit" baseline and the legend for all panels of this figure. The ego (red) enters from the top; the yellow car is another driver, with its recent path shown faded. The implicit method only ranks the three free spots for the ego (1, 2, 3) and has no opinion about what the yellow car wants. (From the paper.)](fig7.jpg)

There is also a circularity. The learned trajectory predictors for parking are themselves conditioned on an intention. Using them inside the "Explicit, Future" scheme would mean predicting an intention from a trajectory that was predicted from an intention.

The earlier AVP pipeline was also tested under three shortcuts, which this paper removes: its sensing ignored occlusion, the other cars did not react to the ego, and the future trajectories of all cars were assumed known.

## Key idea

Predict **explicitly** where each visible car wants to park, from its **past** motion, with a learned model. Fill in the parts of that car's surroundings the ego cannot see with a **belief map**. Then stay away from the spots someone else probably wants.

**An analogy.** In a supermarket lot a car rolls slowly past an empty slot and stops at a slight angle. Draw a straight arrow from its motion and it is driving away. Anyone who has parked knows better: it is about to reverse into that slot. You read the plan from the whole pattern of what the car has just done, not from the direction of its last meter.

| | Implicit | Explicit, Future | Explicit, Past (this paper) |
|---|---|---|---|
| Asks "what do the others want?" | No | Yes | Yes |
| Evidence used | Ego's surroundings | A forecast of the other car | The other car's last 4 s and its surroundings |
| Weak point | Blind to competition | The forecast is too simple for parking maneuvers | Needs a BEV the ego has to reconstruct |

![Fig. 2. The three approaches on one scene (legend at the top right). Top: Implicit only ranks the free spots for the ego. Middle: Explicit, Future. Bottom: Explicit, Past, next to what really happens. The two lower rows are enlarged in the worked example below. (From the paper.)](fig2.jpg)

## How it works

Everything below happens once per timestep.

```flow
1. Observe | 360 rays within 11.5 m; parked cars block the view.
2. Update the belief map | Seen vacant → 0, seen occupied → 1, unseen → keep the old value (0.5 at the start).
3. Rebuild each car's BEV | Draw what was observed; in unseen spots draw a default car if the belief is at least 0.5.
4. Predict intentions | The ParkPredict+ CNN gives each candidate spot a probability η.
5. Fold intentions into the belief | A vacant spot's belief becomes the chance that at least one car wants it.
6. Predict trajectories | A cubic Bézier curve to every intention with η ≥ 0.3.
7. Decide | Park in a vacant spot with belief ≤ 0.3 if a safe plan exists; otherwise explore; otherwise wait.
```

![Fig. 1. One timestep. Top: the current observation (left, the light fan is what the ego sees) plus the belief map (middle) give a reconstructed BEV around another car (right, rotated into that car's frame). Bottom: intentions and trajectories are predicted from it, and the ego parks, explores or idles depending on which plan exists. (From the paper.)](fig1.jpg)

**The setting in symbols.** The lot has one entrance and n_spot rectangular spots, each with a center and a heading that points away from the road. Straight roads separate the groups of spots. The ego knows all of this in advance; unmapped lots are left to future work. Cars follow the simplest car model that can reverse (a Reeds-Shepp car in discrete time, Eq. 1):

```
x ← x + v·cos(θ)·Δt      y ← y + v·sin(θ)·Δt      θ ← θ + ω·Δt
```

(x, y) is the position, θ the heading, v the speed (negative when reversing) and ω the turn rate. The task (Problem 1) is to find the ego's controls that minimize the parking time t_park, such that the ego ends up entirely inside some spot, never overlaps another car or pedestrian, and never leaves the lot.

### Step 1: Observe

The ego's sensor is a disc of radius 11.5 m. From the ego's position, 360 rays go out in all directions. Each ray stops at the first thing it meets: the lot boundary, the edge of the disc, or another car. The ego observes every car, spot and pedestrian touched by at least one ray. So a spot behind a row of parked cars is not seen.

For everything it sees, the ego is assumed to know the truth:

- whether a spot is **vacant** or **occupied**;
- whether a car is **static** (inside a spot) or **dynamic** (not inside a spot);
- each visible car's length, width, and its states over the last t_hist = 4 s;
- each visible pedestrian's radius and its current and previous position.

The earlier pipeline lowered the confidence of far observations. This paper drops that, because it is unclear how to feed uncertain observations to the intention model.

### Step 2: Update the belief map

Each spot i carries a belief b_i: the estimated probability that another car is parked there or will park there in the near future. All spots start at 0.5. Then at every timestep, Eq. (7):

```
b̃_i = 0                 if spot i is seen vacant
b̃_i = 1                 if spot i is seen occupied
b̃_i = previous b_i      if spot i is not seen
```

In words: trust what you see, and keep what you remembered for the rest. The tilde marks this as a first version, to be refined in Step 5.

### Step 3: Rebuild each car's BEV

The intention model wants, for each dynamic car, a picture of the 40 m square around that car: roads, spots, parked cars, and the current and past states of moving cars. The ego sees only part of that square. So for every dynamic car in view the pipeline draws the picture itself:

1. the roads and spots, which are known from the map;
2. every observed car, the ego included, with its current and past states;
3. for each **unseen** spot inside the square, a car of default size (4.97 m × 1.86 m) if b_i ≥ β, with β = 0.5.

Why bother? The authors of ParkPredict+ showed that the model loses a lot of accuracy without the BEV image, so a best-guess picture is better than none. Note the consequence of starting at 0.5: a spot the ego has never seen is drawn as occupied.

### Step 4: Predict intentions

The intention model is the convolutional network (CNN) from ParkPredict+, used as it is. The authors chose it because, to their knowledge, it is the only learned parking-intention model with public code. For dynamic car k it takes:

- the semantic BEV image (400 × 400 × 3), once per candidate spot with that spot marked, and once with no spot marked;
- the distance d from the car to the candidate spot;
- the cosine similarity a between the car's heading and the direction to the spot (1 = pointing straight at it, −1 = pointing away);
- the car's speed, its distance to the lot entrance, and the time it has spent in the lot;
- the candidate "exploration points", which stand for "keep driving along this road".

The **candidate spots** of car k are the spots inside its BEV that the ego believes vacant (b_i < β). The output is a probability η_k,i for each candidate spot i and a probability for each exploration point.

### Step 5: Fold intentions into the belief

Now the belief of every spot that is **seen vacant** is replaced, Eq. (8):

```
b_i = 1 − Π (1 − η_k,i)        product over all observed dynamic cars k that have spot i as a candidate
```

All other spots keep b̃_i from Step 2.

In words: (1 − η) is the chance that car k does *not* go for spot i. Multiply these over all cars and you get the chance that nobody takes it. One minus that is the chance that at least one car does.

A two-line numeric example (toy numbers for illustration, not from the paper). Two moving cars are in view. The model gives the same vacant spot η = 0.25 for the first car and η = 0.20 for the second. Then b = 1 − 0.75 × 0.80 = 0.40. Neither car alone would push the spot above the ego's limit of 0.3 (Step 7), but together they do. Interest from several drivers adds up.

This is the step that turns a "which spots are occupied" map into a "which spots are contested" map.

### Step 6: Predict trajectories

Knowing where a car wants to go also tells you roughly how it will drive there. For every intention with probability at least μ = 0.3 (a spot or an exploration point), the pipeline draws a cubic Bézier curve from the car to that goal. A cubic Bézier curve is

```
B(s) = (1−s)³·p0 + 3(1−s)²s·p1 + 3(1−s)s²·p2 + s³·p3        s from 0 to 1
```

(the standard formula; the paper only cites it). The curve starts at p0, ends at p3, leaves p0 in the direction of p1 and arrives at p3 from the direction of p2. The paper sets the four points with Eq. (9)–(12):

- `p0` = the car's current position;
- `p3` = the goal position (the spot center, or the exploration point);
- `p1` = the car's position, shifted by a distance ζ·v̄ along the car's own axis;
- `p2` = the goal position, shifted by ζ·v̄ along the goal's axis, back out toward the road.

v̄ is the car's speed and ζ = 3 s. So the "handles" are as long as the distance the car covers in 3 seconds: a faster car gets a wider, rounder curve, a creeping car an almost straight one (our observation).

As printed, both shifts use the angle plus π. For p2 that puts the handle on the road side of the spot, which makes the curve arrive along the spot's axis. For p1 it would put the handle behind the car. The example in Figure 4 leaves the car forwards, so we read p1 as lying on the car's axis on the side it is moving toward. Either way the curve starts tangent to the car's axis.

Toy numbers for illustration, not from the paper. A car at (0, 0) drives east at 2 m/s, so the handle length is 6 m. The goal spot is centered at (10, −5), south of the aisle, pointing south. Then p1 = (6, 0) and p2 = (10, 1). At the middle of the curve (s = 0.5, weights 1/8, 3/8, 3/8, 1/8) the predicted position is (7.25, −0.25): the car is still in the aisle, about to swing into the spot.

The car is then assumed to move along the curve at its current speed v̄, which gives a predicted state for each future timestep up to the prediction time t_pred. If the planner needs predictions beyond t_pred, the rest is filled with constant velocity. Pedestrians get only a constant-velocity guess from their last two positions, because no intention model exists for pedestrians in a parking lot.

![Fig. 4. The four trajectory predictors compared in the paper, on the same case: a car (yellow, with its past path faded) whose predicted intention is the green spot on the right. The Bézier curve, Hybrid A\* and the learned model all bend into the spot; constant velocity drives straight past it. (From the paper.)](fig4.jpg)

Figure 4 shows why conditioning on the intention matters. All three intention-conditioned predictors end in the green spot. Constant velocity, which ignores the intention, sends the car up the aisle.

### Step 7: Decide

The ego chooses among three behaviors, in this order.

**Park.** The ego's candidate spots are those **seen vacant** with b_i ≤ δ, where δ = 0.3. For each candidate, Hybrid A\* searches for a path that ends inside the spot, stays in the lot, and stays out of every spot with b ≥ β (believed occupied). A path that collides with a predicted trajectory of a car or pedestrian is dropped. If several paths survive, the one with the lowest cost is taken (the cost is the one from the earlier pipeline; this paper does not restate it). The ego follows the plan until new observations or predictions block it.

**Explore.** If no parking plan survives, the ego drives to an exploration point: a point where a road's center line crosses the edge of its sensing disc. Points ahead of the ego are tried before points behind it, so the ego only turns back when the road ahead stays blocked.

**Idle.** If no exploration plan is safe either, the ego stays put for this timestep and lets the others move out of the way.

The three thresholds work together:

| Threshold | Value | What it controls |
|---|---|---|
| β | 0.5 | Above it a spot counts as occupied: drawn as a car in the BEV, avoided by the planner, not a candidate for other cars |
| μ | 0.3 | An intention needs at least this probability to get a predicted trajectory |
| δ | 0.3 | The ego only parks in seen-vacant spots with belief at or below this |

### The simulator

The authors built their own simulator to remove the three shortcuts of the earlier work. Sensing is by ray casting, so parked cars occlude what is behind them. Predictions are imperfect, since the pipeline has to make them itself. And the other agents react.

Reaction is governed by one number per agent, its **passiveness** n_pass. Each agent has a scripted plan. At every timestep it checks whether any of its own next n_pass planned positions overlaps the ego's current position. If yes, it applies zero control (it stops) for this step; if no, it continues with the next piece of its plan. A higher passiveness means the agent looks further ahead and brakes earlier. With passiveness 0 it never brakes; this "non-reactive" mode is the harder test for the ego.

![Fig. 3. The test scene at the start. The ego (red) enters from the top. One or two other cars (yellow) are already in the aisle, each with a goal among the bottom spots. Green spots are vacant. The zoomed circles show passiveness: the yellow outlines are the look-ahead states an agent checks against the ego, 5 steps for one car and 3 for the other. (From the paper.)](fig3.jpg)

The authors admit that braking is a crude model of a driver. They did not use a learned driver model because the existing ones do not cover pedestrians and do not guarantee drivable trajectories.

## Worked example

**Part 1. The scene in Fig. 2 of the paper.** A yellow car has pulled forward at an angle; it is about to back into a spot on the right ("Ground Truth" panel). Three spots are free: one on the left, two on the right. The numbers are the ones printed in the figure.

![Fig. 2, middle row: "Explicit, Future". From left to right: the motion history; a constant-velocity forecast (yellow) that runs toward the left spot; the intention read from it (0.35 left, 0.00 for both right spots); the resulting candidate spots for the ego, outlined in pink. (From the paper.)](fig5.jpg)

![Fig. 2, bottom row: "Explicit, Past" (this paper) and the ground truth. The intention model gives 0.40 to the upper right spot, 0.29 to the left one and 0.05 to the lower right one. The ego's candidates (pink) are the left and lower right spots. Far right: the car really backs into the upper right spot. (From the paper.)](fig6.jpg)

| Step | Explicit, Future | Explicit, Past (this paper) |
|---|---|---|
| Evidence | A straight-line forecast | 4 s of motion history in a reconstructed BEV |
| Left spot | 0.35 | 0.29 |
| Upper right spot (the true goal) | 0.00 | 0.40 |
| Lower right spot | 0.00 | 0.05 |
| Spots the ego may take (belief ≤ 0.3) | Both right spots | Left and lower right |
| Trajectory predicted for the other car | Straight line, away from its goal | A Bézier curve into the upper right spot (0.40 ≥ 0.3) |
| Outcome | The ego may drive to the very spot the other car is backing into | The contested spot is excluded |

The straight-line forecast points away from the true goal, so the old method declares the contested spot perfectly free. The history-based model is not certain either (0.40 is far from 1), but it is enough to push that spot over the 0.3 threshold. Note also the left spot: 0.29 is just under both thresholds, so it stays a candidate for the ego and no trajectory is drawn toward it.

**Part 2. A belief map over three timesteps.** Toy numbers for illustration, not from the paper. Four spots A–D, one moving car in view.

| Time | What the ego sees | Beliefs after Step 5 (A, B, C, D) | Ego's candidates |
|---|---|---|---|
| Start | Nothing yet | 0.5, 0.5, 0.5, 0.5 | None |
| t1 | A vacant, B occupied, D vacant; C hidden. The model gives the moving car η = 0.40 for A and 0.05 for D | 0.40, 1, 0.5, 0.05 | D only |
| t2 | A drops out of view; D still vacant, now with η = 0.10 | 0.40, 1, 0.5, 0.10 | D only |
| t3 | A is seen again, with the other car inside it | 1, 1, 0.5, 0.10 | D only |

Three things to notice. Spot C is never seen, so it stays at 0.5: it is drawn as a parked car in the other car's BEV and is never offered to the ego. Spot A keeps its 0.40 while out of view, because unseen spots keep their last belief, intention part included. And the ego never needed to see the other car finish parking in A to stay away from it.

## Results

**Setup.** A small lot with four columns of 10 spots, divided by 3 vertical and 2 horizontal roads. One or two other cars spawn with a random goal among the bottom spots of the two middle columns and one of 8 parking maneuver types (near or far lane, starting before or after the spot, head-in or tail-in). Two extra spots on the outer columns are always free, in case the ego loses the competition. The ego starts at the top of the middle road, facing down. There are 500 random setups, each run once with reactive agents (passiveness drawn uniformly from 2 to 6) and once with non-reactive ones, without pedestrians. All methods share exploration, sensing and the Hybrid A\* planner; **only the spot-selection rule differs.** Both baselines predict other cars with a constant-velocity model. For "Explicit, Future" this replaces the true futures its original paper assumed. Everything runs in Python on a laptop (24-core i9, 64 GB RAM, RTX 4090).

**Metrics.**

- **Success**: parked before 100 s with no collision.
- **Spots stolen**: the share of runs in which the ego took the spot another car was assigned. Every other car starts closer to its spot than the ego, so any takeover is a real steal.
- **Interrupted timesteps**: how many steps per run another car had to deviate from its plan (brake) because of the ego.
- **minADE / minFDE**: average and final position error of the best predicted trajectory.
- **Times**: spot selection per step, path planning per step, and the time the ego needs to park.

The first row of each table is the proposed pipeline. Rows 2–4 keep the pipeline and swap only the trajectory predictor of Step 6. The last two rows are the baselines.

**Non-reactive agents (they never brake): task and accuracy**

| Method | Success % | Spots stolen % | minADE / minFDE (m) |
|---|---|---|---|
| **Explicit, Past + Bézier (this paper)** | **99.8** | 0.0 | 2.02 / **2.40** |
| Explicit, Past + constant velocity | 92.0 | 0.2 | 3.09 / 5.59 |
| Explicit, Past + Hybrid A\* | 94.6 | 0.0 | 2.46 / 3.81 |
| Explicit, Past + learned transformer | 96.4 | 0.2 | **1.82** / 2.46 |
| Implicit | 90.4 | 0.2 | 2.77 / 5.00 |
| Explicit, Future | 90.8 | 0.0 | 3.13 / 5.64 |

**Non-reactive agents: time**

| Method | Spot selection (s) | Path planning (s) | Parking time (s) |
|---|---|---|---|
| **Explicit, Past + Bézier** | 0.0052 | 1.28 | 20.1 |
| + constant velocity | 0.0058 | 1.28 | 19.3 |
| + Hybrid A\* | 0.7360 | 1.34 | 20.1 |
| + learned transformer | 0.0535 | 1.35 | 20.9 |
| Implicit | 0.0006 | 2.91 | 21.1 |
| Explicit, Future | 0.0010 | 1.59 | 19.4 |

**Reactive agents: task and social acceptance**

| Method | Success % | Spots stolen % | Interrupted timesteps |
|---|---|---|---|
| **Explicit, Past + Bézier (this paper)** | **100.0** | **0.0** | **0.072** |
| Explicit, Past + constant velocity | 99.0 | 2.8 | 0.870 |
| Explicit, Past + Hybrid A\* | 98.4 | 2.8 | 0.672 |
| Explicit, Past + learned transformer | 99.0 | 4.4 | 0.824 |
| Implicit | 98.6 | 3.4 | 0.208 |
| Explicit, Future | 98.8 | 4.6 | 0.408 |

**Reactive agents: accuracy and time**

| Method | minADE / minFDE (m) | Selection / planning (s) | Parking time (s) |
|---|---|---|---|
| **Explicit, Past + Bézier** | 2.02 / **2.39** | 0.0052 / 0.76 | 20.4 |
| + constant velocity | 2.98 / 5.38 | 0.0057 / 0.76 | 19.2 |
| + Hybrid A\* | 2.39 / 3.75 | 0.4274 / 0.80 | 20.0 |
| + learned transformer | **1.80** / 2.46 | 0.0529 / 0.81 | 20.7 |
| Implicit | 2.52 / 4.59 | 0.0006 / 1.68 | 20.9 |
| Explicit, Future | 2.90 / 5.28 | 0.0010 / 1.02 | 19.2 |

How to read these numbers:

- **Against drivers who never yield**, the full pipeline adds about 9 points of success over both baselines, and the final prediction error drops by more than half (2.40 m against 5.00–5.64 m).
- **Against drivers who brake**, almost everything succeeds, so the difference is social. The earlier methods take someone else's spot in 3.4–4.6% of runs; this one never does, and it makes others brake less.
- **Stolen spots are near zero for everyone in the non-reactive runs**, and interrupted timesteps are zero by construction. Our reading: a driver who never yields cannot be robbed. A bad choice shows up as a failed run instead.
- **Intention-based spot choice alone is a small gain.** With constant-velocity trajectories the pipeline reaches 92.0%, only 1.2–1.6 points above the baselines, which also use constant velocity. The jump to 99.8% comes when the predicted intention also shapes the predicted trajectory. The paper itself attributes the gain to better trajectory accuracy.
- **Simple beats fancy.** The Bézier predictor has the best success rate and matches the learned transformer on final error (2.40 vs 2.46 m) while being about 10 times faster in spot selection (0.005 vs 0.054 s).
- **Zero stolen spots needs both parts.** With reactive agents, the pipeline with the other three predictors still steals 2.8–4.4% of spots and interrupts others more (0.67–0.87 timesteps) than the two baselines do (0.21 and 0.41).
- **The interruption averages hide rare long blockages.** The table's standard deviations are 7 to 11 timesteps for four of the methods against means below 1, so most runs have no interruption and a few have many (our reading).
- **Cost.** Spot selection takes about 5 ms, some 4 ms more than the baselines. Hybrid A\* path planning takes 0.76–1.28 s per step for this pipeline (the text says about 1–1.5 s) and dominates everything. The authors expected planning time to be the same for all methods, but the table shows 2.91 s for Implicit and 1.59 s for Explicit, Future in the non-reactive runs; the paper does not comment on this. Parking time is about the same for all methods, 19–21 s.
- **The intention model transfers.** The lot and the scripted drivers are not from the DLP dataset the model was trained on. The authors take the results as evidence that it generalizes to their setup.

## Limitations

The authors list three:

- **Not real time.** Hybrid A\* dominates; the target is 10 Hz.
- **Scripted drivers, simulation only.** Human-in-the-loop and real-car tests are planned but need real-time planning first.
- **The intention model ignores** pedestrians, cars leaving their spots, and other vehicle types such as bicycles, motorcycles and trucks. The authors are training their own model on DLP to address this.

What we notice in addition:

- **Perfect perception within line of sight.** Vacant or occupied, parked or moving, and 4 s of history for every visible car are all assumed correct.
- **A small, forgiving scene.** 40 spots, one or two other cars, no pedestrians, and two spare spots that are always free.
- **A weak forecast for the main baseline.** "Explicit, Future" is given only constant velocity. A better intention-free forecaster might narrow the gap; the authors say none exists for parking.
- **Still large prediction errors.** A final error of 2.4 m is about the width of a parking spot (our comparison).
- **No ablation of the belief map or of the thresholds.** The paper does not show how much the BEV reconstruction itself contributes, or how sensitive the results are to β = 0.5, μ = 0.3, δ = 0.3 and ζ = 3 s.
- **The reactive drivers only brake.** They never change their goal, so there is no real negotiation.
- **Unknown means occupied.** A never-seen spot starts at 0.5 and is treated as taken. The intention model therefore cannot predict that a car is heading for a spot the ego has not seen yet.
- **Settings inherited without being stated.** The timestep, the prediction horizon t_pred and the planner's cost are "chosen to match" the earlier pipeline and are not printed here.

## Questions you might have

**Q. We care about the future. Why is predicting from the past better than predicting from the future?**
Because the "future" here is not the real future. It is a forecast, and the only intention-free forecast available for parking is constant velocity, which is built from the car's last instant of motion. Reading an intention off that forecast cannot recover more than the forecast contains. The history-based model sees 4 s of motion plus the layout around the car. In Fig. 2 the forecast gives the true goal 0.00 and the history model gives it 0.40. This also explains why "Explicit, Future" is no better than "Implicit" (90.8% vs 90.4%): a confident wrong intention is not better than none.

**Q. Where does the 9-point gain really come from: choosing other spots, or predicting trajectories better?**
Mostly the second. Keep the intention-based spot choice but predict trajectories with constant velocity, and success is 92.0%, against 90.4–90.8% for the baselines. Add intention-conditioned trajectories and it rises to 94.6–99.8% depending on the predictor. So the intention matters mainly because it tells the ego where the other car will drive, and the planner then keeps out of the way.

**Q. The learned transformer has the lowest average error. Why is the Bézier curve preferred?**
Its average error (minADE) is lower, 1.82 m vs 2.02 m, but its final error is not (2.46 vs 2.40 m), it is ten times slower, and its success rate is lower (96.4% vs 99.8%). The paper does not analyze why lower error fails to give higher success. It does note elsewhere that learned trajectory models do not guarantee drivable trajectories. Our reading is that for collision checking, where the car ends up and a plausible swing into the spot matter more than the average error.

**Q. What happens with a spot the ego has not seen?**
Its belief stays at 0.5, which equals β. So it is drawn as a parked car in other cars' BEV images, it is not a candidate goal for those cars, the planner avoids driving through it, and the ego cannot choose it (only seen-vacant spots are candidates). In effect, unknown is treated as occupied until the ego looks.

**Q. Why is the ego's limit (0.3) stricter than the "occupied" limit (0.5)?**
The paper gives the values without a justification or a sensitivity study. Our reading: the two thresholds do different jobs. β decides what to draw and what to drive around, where 0.5 is the natural "more likely than not". δ decides whether to compete for a spot, and there caution is cheap, because the scene always has two spare spots. In a full lot a low δ could leave the ego with no candidate at all, and it would keep exploring.

**Q. What would I need to run this myself?**
A map of the lot with spot poses and road center lines; a perception stack that tells vacant from occupied spots and parked from moving cars, and tracks each moving car for 4 s; the public ParkPredict+ intention model; and a parking planner. The belief map, the BEV drawing, the Bézier predictor and the park / explore / idle logic are simple to write from the equations above. The paper gives no link to its own code or simulator beyond the project website.

## Practical lens

**Where it fits a parking stack.** This is the layer directly above TargetTree-RRT\*. Their pipeline calls Hybrid A\* once per candidate spot at every step, and that is their bottleneck. The authors themselves name faster planners, sampling-based ones included, as the obvious swap. A target tree suits many candidate spots well. The continuous-curvature entry paths of each slot can be built ahead of time, one RRT\* tree can grow toward all of them, and the belief b_i becomes a cost on each goal. "Plan to N spots, then choose" turns into a single planning query.

**What would break on a real car.**

- **Spot identity.** The belief map is indexed by spot. In an indoor garage, spot positions come from AVM slot detection plus SLAM. With repetitive pillars and lines, a small drift attaches a belief to the wrong slot. This is exactly where AVM-based SLAM with weighted GICP matters.
- **History of other cars.** The model needs 4 s of clean history for each moving car. Pillars and parked cars cut that history short, and an AVM alone sees only a few meters.
- **Domain shift.** ParkPredict+ was trained on one open-air lot filmed by a drone. Korean underground garages, with tighter aisles and mostly reverse-in parking, may show different maneuver patterns.
- **Unknown means occupied.** In a garage with pillars most spots are hidden until the car is next to them. A pipeline that only parks in seen-vacant spots and cannot predict others' goals among unseen spots would likely spend much of its time in "explore".

**What you could try in a week.** The non-learned parts are cheap: the belief map, the Bézier predictor and the park / explore / idle logic. Put them in a parking simulator, use TargetTree-RRT\* or Biased Target-tree\* as the parking planner, and measure planning time per step against their roughly 1 s Hybrid A\*. A second check: record a few drives through a busy lot, label the slot each other car finally took, and see how early a constant-velocity or Bézier-per-slot guess would have found it.

**Paper opportunity.** "Belief-aware multi-goal target-tree planning": one sampling-based tree, one target tree per candidate slot, each slot's cost weighted by the probability that someone else takes it, running at 10 Hz. Their open problem is planning speed, where target-tree planners are strongest, and a real-car run would go beyond anything in this paper.

## Key terms

- **Autonomous valet parking (AVP)**: the car finds a spot and parks by itself after the passengers get out.
- **Intention**: here, the spot another driver is going to park in, or "keep exploring".
- **Belief map**: one probability per spot that another car is in it or will be soon.
- **BEV reconstruction**: drawing the top-down image around another car from what the ego observed plus the belief map.
- **Explicit vs implicit intention**: predicting the other drivers' goals as a separate output, versus letting an end-to-end model handle them internally.
- **Constant-velocity prediction**: assuming an agent keeps its current speed and direction.
- **Passiveness**: how many steps ahead a simulated driver looks for a collision before it brakes.
- **minADE / minFDE**: the average / final position error of the best of several predicted trajectories.
