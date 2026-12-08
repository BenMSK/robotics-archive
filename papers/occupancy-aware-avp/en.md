> **TL;DR** A valet-parking car cannot see the whole lot, and spots keep changing as other cars come and go. This paper forecasts with a Bayes filter which spots will be free 5 s from now. It treats "vacant now" and "occupied now" spots differently and reads the motion of nearby cars. A planner then parks, waits a few seconds for a spot that is about to open, or explores. In 50 randomized runs in a simulated mall lot it parks about 26% faster than earlier valet-parking methods, on shorter and smoother paths.

| At a glance | |
|---|---|
| **Task** | Find and take a parking spot in a busy lot using only the car's own sensors, while other cars arrive and leave |
| **Input → output** | Static map + spot observations inside a limited field of view + predicted paths of nearby cars and pedestrians → a reference trajectory: park now, wait then park, or explore |
| **Core idea** | Forecast each spot's occupancy 5 s ahead with different rules for vacant and occupied spots, driven by where nearby cars are heading; make "wait a few seconds" an ordinary candidate plan |
| **Tested on** | A simulated 8 × 12 mall lot, 50 randomized runs per method, in Python; no real car |
| **Headline result** | Parking time 17.2 s against 23.4–26.7 s for three earlier methods; path 24.0 m against 32.9–42.4 m; 45 ms per planning step |
| **Code** | Not stated; no link in the paper |

## Why this paper

Every driver knows two tricks in a busy lot. If a car is backing out, wait a few seconds and take its spot. If a car is creeping toward the free spot ahead, forget that spot. A planner that only looks at what is free *right now* misses both.

This paper turns the two tricks into a probability model and plugs it into a Hybrid A\* parking planner. It is a useful paper because it sits one level above the path planner: it decides **which** slot to plan to and **when** to start, the layer that most parking path planners take as given. It comes from Honda Research Institute; the "Selecting Spots" paper in this list builds on it and uses it as a baseline.

After reading this post you should be able to write the occupancy filter yourself. Every equation is short, and the paper gives most of the constants.

## Before you read

- **Type-1 AVP.** Autonomous valet parking (AVP) done by the car alone, with no cameras in the lot and no vehicle-to-infrastructure link. Everything the car knows about occupancy comes from its own sensors.
- **Belief and Bayes filter.** A **belief** is a probability the car holds about something it cannot see directly. Here there is one belief per spot: b = the probability that the spot is occupied. A Bayes filter keeps beliefs up to date with a two-step loop. **Predict**: move the belief forward in time using a model of how things change ("cars sometimes leave"). **Update**: correct it with the newest measurement, trusting the measurement more when the sensor is more reliable.
- **Mahalanobis distance.** Distance measured in units of uncertainty. If a car's predicted position is uncertain by 2 m, a spot 1 m away is "close"; if the uncertainty is 10 cm, the same spot is "far".
- **Entropy and information gain.** Entropy measures how unsure a belief is: 1 bit at probability 0.5, zero at 0 or 1. The information gain of a path is how much the total entropy over all spots would drop if the car drove it and looked around.
- **Hybrid A\*.** A search-based planner that only expands motions a car can drive (limited steering, forward and reverse). It gives the path into each candidate spot.

## The problem

The ego car knows the static map: lot boundary, aisles and where each spot is. It does not know which spots are taken. Three things make that hard.

- **Partial view.** Spots far away or outside the field of view (FoV) are unknown, and sensing gets less reliable with distance.
- **The lot changes.** Cars arrive and leave. A spot's status now says little about its status in 5 s.
- **Selection and planning are coupled.** The best spot depends on the path to it, and the path depends on the other cars.

![Fig. 2. The simulated mall lot (entrance at the top). The ego is the green car, driving downward. Spots inside the blue rectangle are fully observed, spots between blue and orange are partially observed, and nothing outside orange is seen. Note that both rectangles reach further ahead of the car than behind it. Red rectangles are the predicted motion of other cars, the red dot with a fading trail is a pedestrian, dark boxes are parked cars, and a grey dot marks every spot center. (From the paper.)](fig1.jpg)

Figure 2 already contains the whole problem. Three red cars are moving near the ego: one coming up the same aisle, one turning at the bottom, one near the entrance. Each of them may be about to take a spot or may have just freed one, and most of the lot is outside the orange rectangle.

| Earlier approach | How it works | Where it fails |
|---|---|---|
| Nearest free spot (Rule-OBCA) | Take the closest spot that is free now; avoid others with MPC | No foresight: cannot wait for a leaving car or give up a contested spot |
| Vanilla Bayes filter (InfPath) | Track occupancy from observations | Ignores other cars' motion; assumes the same sensor confidence everywhere in the FoV |
| Exploration-driven search | Drive where the most information is | Forgets that the goal is to park |
| Connected vehicles (V2V, V2I) | The lot or other cars report free spots | Needs infrastructure that Type-1 AVP does not have |
| Parking trajectory planners in general | Plan a maneuver into a given spot | Assume the spot is already chosen and available |

## Key idea

Forecast the **future** occupancy of every spot with a Bayes filter whose prediction step depends on two things:

- **whether the spot is vacant or occupied now.** A vacant spot can only be *taken*; an occupied spot can only be *freed*. The model uses a different equation for each.
- **where nearby cars and pedestrians are heading.** An agent threatens a spot only if it is close to it **and** moving toward it.

Then let one cost function choose between **park now**, **wait briefly, then park**, and **explore**.

**An analogy.** A weather forecast versus looking out of the window. Looking out tells you it is dry now. The forecast tells you whether to take an umbrella. Earlier AVP methods look out of the window; this one reads the clouds (the other cars) and decides for five seconds ahead.

| | Before | This paper |
|---|---|---|
| Spot status used | Now | Predicted 5 s ahead |
| Vacant vs occupied spots | Same rule | Different rules and thresholds |
| Other cars | Obstacles only | Also evidence about spots |
| Sensor confidence | Constant inside the FoV | Falls with distance |
| Waiting | Not a choice | A candidate plan with a cost |

## How it works

```flow
1. Observe | Spots in the FoV are read with a confidence that drops from 1 to 0.5 with distance.
2. Score other agents | For each spot: how close is each agent's predicted position, and is it heading there?
3. Predict 5 s ahead | Separate equations for spots that are vacant now, occupied now, or unseen.
4. Update | Fuse the prediction with the observation by Bayes' rule.
5. Filter spots | Keep spots likely to be free in 5 s: at most 0.3 if vacant now, 0.7 if occupied now.
6. Plan and score | Hybrid A\* to every candidate, with a start delay of 0 to 5 s. Pick the lowest cost.
7. Explore if none | Go straight, left or right; cost minus information gain.
```

![Fig. 3. The pipeline. Top row: the perception module feeds the spot occupancy estimator, which feeds the strategy planner, which sends a reference trajectory to the controller. Bottom row, the insides of each block. Yellow: the estimator loops between Predict and Update and outputs future occupancy probabilities. Green: the planner filters spots, then computes and evaluates paths; the two arrows into "Exploration" are the two ways to end up exploring ("no promising spots" and "no feasible path"). (From the paper.)](fig2.jpg)

The loop in Figure 3 runs once per planning step. Steps 1–4 below are the yellow block (the estimator), Steps 5–7 the green block (the planner). The car moves like a kinematic bicycle (the usual simplified car model) and the planner outputs a reference trajectory; a separate controller tracks it.

### Step 1: Observe

**In:** the ego pose and the true state of the lot. **Out:** for each spot, an observation (occupied / vacant) and a confidence in it.

The FoV is a rectangle attached to the car and shifted forward. The paper measures how far a spot is from the car with one dimensionless number d:

```
d  =  max( |along| / r_x ,  |across| / r_y )

along, across = the spot's position in the car's frame, measured from a point ζ ahead of the rear axle
r_x = 2.5 × car length = 12.4 m      r_y = 3 × car width = 5.6 m      ζ = 0.5 × car length = 2.5 m
```

In words: scale the forward offset by 12.4 m and the sideways offset by 5.6 m, and take the larger of the two. Then

- d ≤ 1: the spot is **fully observed** (the blue rectangle in Figure 2, about 24.9 m × 11.2 m);
- d ≥ 1.5: the spot is **unobserved** (outside the orange rectangle, about 37.3 m × 16.7 m);
- in between: **partially observed**.

The **observation accuracy** p_c is the probability that the car reads a spot correctly (says "occupied" when it is occupied, "vacant" when it is vacant). It depends only on d:

```
p_c(d)  =  2 ^ ( − sigmoid( 25 × (d − 1.25) ) )
```

That is the paper's Eq. 4 rewritten: an S-shaped curve centered halfway between the two thresholds, with steepness 25. It equals 1 near the car and 0.5 far away. 0.5 is a coin flip: the reading carries no information.

| d | 1.0 | 1.1 | 1.2 | 1.25 | 1.3 | 1.4 | 1.5 |
|---|---|---|---|---|---|---|---|
| p_c | 1.00 | 0.98 | 0.86 | 0.71 | 0.58 | 0.51 | 0.50 |

(Our arithmetic from the formula.) So confidence does not fade gently across the whole band. It is nearly perfect up to d ≈ 1.1 and nearly useless beyond d ≈ 1.4, which along the car's axis is the stretch from about 13.7 m to 17.4 m from the rectangle's center.

Why bother? Earlier work used one fixed confidence everywhere in the FoV. With a distance-dependent one, a far spot that "looks free" is treated as a hint, not a fact.

### Step 2: Score other agents

**In:** the predicted trajectory of every nearby car and pedestrian over the next 5 s (50 steps of 0.1 s). **Out:** for every spot s and every future step k, the probability q(s, k) that some agent will be in it.

The predictions are **assumed to be given** at every planning step; the paper does not build a predictor. Each predicted position is treated as a Gaussian: a mean ŷ_j(k) and a covariance Σ(k) that starts at roughly the size of the agent and grows by a process noise Q at every step, so positions further in the future are fuzzier.

For one agent j and one spot s, the paper multiplies two factors:

```
p(s, j, k)  =  E_d × A_f

E_d  =  (α_d + 1) / (α_d + exp(α₁ · m_d))          proximity
m_d  =  (ŷ − s)ᵀ Σ⁻¹ (ŷ − s)                        Mahalanobis distance from the agent to the spot

A_f  =  sigmoid( α₂ · v̂ · (s − ŷ) / σ_v )           alignment
```

- **E_d (proximity)** is 1 when the predicted position sits exactly on the spot (m_d = 0) and falls toward 0 as the spot moves out of the agent's uncertainty ellipse. (We read Eq. 7 as this ratio; it is the form that gives 1 at zero distance.)
- **A_f (alignment)** looks at the dot product of the agent's predicted velocity v̂ with the direction from the agent to the spot. Positive (moving toward the spot) pushes A_f toward 1. Negative (moving away) pushes it toward 0. Zero (moving sideways, or standing still) gives 0.5. Dividing by the velocity uncertainty σ_v makes the factor less decisive when the velocity is uncertain.
- α_d, α₁ and α₂ are tuning constants. The paper does not give their values, nor Q.

A numeric feel (toy numbers for illustration, not from the paper; we set α_d = α₁ = 1 and α₂/σ_v = 0.5):

| Agent | m_d | E_d | v̂ · (s − ŷ) | A_f | p |
|---|---|---|---|---|---|
| Predicted 1 "sigma" from the spot, driving toward it | 1 | 0.54 | +6 | 0.95 | 0.51 |
| Same place, driving away | 1 | 0.54 | −6 | 0.05 | 0.03 |
| Same place, driving past sideways | 1 | 0.54 | 0 | 0.50 | 0.27 |
| 2 "sigma" away, driving toward it | 4 | 0.04 | +6 | 0.95 | 0.03 |

The first two rows are the point of the alignment factor: same position, opposite conclusions. Without it (the paper's "Position only" ablation) both rows would give 0.54.

Finally all agents are combined:

```
q(s, k)  =  1 − Π over agents j of ( 1 − p(s, j, k) )
```

This is "the chance that at least one agent is in the spot", treating agents as independent. With two agents at 0.51 and 0.10, q = 1 − 0.49 × 0.90 = 0.56.

### Step 3: Predict 5 s ahead

**In:** the current belief b for each spot and q from Step 2. **Out:** a prior belief for each of the 50 future steps.

This is the paper's main contribution. Earlier filters pushed every spot forward with the same rule. Here the rule depends on what the car sees in the spot **now**.

**Case 1: the spot is vacant now.** The worry is arrival.

```
b_next  =  q · (1 − b)  +  μ₁ · b            μ₁ = exp(−λ_d · Δt)
```

Read it as two ways to be occupied at the next step. Either the spot is free now (probability 1 − b) and an agent takes it (q). Or it is already occupied (b) and the car stays (μ₁). λ_d = 0.000378 per second is the average departure rate of a parked car, taken from a parking-availability study, so with Δt = 0.1 s, μ₁ = 0.99996: parked cars practically never leave within one step.

Example: b = 0 and q = 0.1 gives b_next = 0.1. With q = 0.1 again, b_next = 0.1 × 0.9 + 1.0 × 0.1 = 0.19. Every step in which an agent is aimed at the spot ratchets the belief up.

**Case 2: the spot is occupied now.** The hope is departure. The paper writes the probability of being *vacant* at the next step:

```
1 − b_next  =  (already vacant, stays vacant)  +  (1 − q) · b
```

The important part is the second term: the spot is occupied (b) and becomes free with probability 1 − q, where q is now computed from the predicted motion of the car in the spot. While that car is predicted to sit in the spot, q is near 1 and nothing changes. As its predicted trajectory carries it out, q falls and the belief falls with it: roughly b_next ≈ q · b.

Example (toy numbers): b = 0.9 and q = 0.95, 0.9, 0.5, 0.5 over four steps gives 0.86, 0.77, 0.38, 0.19. The belief collapses as soon as the prediction shows the car leaving.

A note on the first term. As printed, Eq. 13 multiplies the "already vacant" part by μ₂, the probability that a vacant spot gets **taken** by background arrivals. We would expect its complement, 1 − μ₂ (the spot stays vacant). We read this as a typo. Numerically μ₂ is tiny, so only the corrected form makes sense.

**Case 3: the spot is not observed.** No agents are visible there, so only slow background rates apply:

```
b_next  =  μ₂ · (1 − b)  +  μ₁ · b            μ₂ = 1 − exp(−λ_a),   λ_a = 0.000624 per second
```

These rates are very small on a 5 s scale: an unseen occupied spot has about a 0.2% chance of opening within 5 s. Over minutes they matter. Left alone, the belief of an unseen spot drifts toward λ_a / (λ_a + λ_d) ≈ 0.62 (our arithmetic), that is, "probably occupied, but not sure".

Why three cases instead of one? The paper's "Identical prediction" ablation applies Case 1 to every spot. An occupied spot then has no mechanism for becoming free except the tiny background rate, so a car that is visibly backing out does not change the forecast. The worked example below shows exactly that.

### Step 4: Update

**In:** the prior from Step 3 and the current observation. **Out:** the posterior belief used by the planner.

- **Fully observed spots (p_c = 1).** The car trusts what it sees now and lets the forecast evolve from agent predictions only: b = prior.
- **Partially observed spots.** Bayes' rule fuses the prior with the observation:

```
b  =  P(observation | occupied) · prior  /  P(observation)
```

Example: prior 0.2, the car reads "vacant" from a distance where p_c = 0.71. Then P(reads vacant | occupied) = 0.29 and P(reads vacant) = 0.29 × 0.2 + 0.71 × 0.8 = 0.626, so b = 0.058 / 0.626 = 0.09. The reading pulled the belief down from 0.2 to 0.09. Had p_c been 1.0, it would have gone to 0.

- **Unobserved spots.** p_c ≈ 0.5, and Bayes' rule with a coin-flip sensor returns the prior unchanged.

One detail to know if you reimplement this: the car only has the *current* observation, so the paper reuses it at every future step of the horizon (it sets the future observation equal to the present one).

### Step 5: Filter spots

**In:** the forecast belief at the end of the horizon, b(t + 5 s), for each spot in the FoV. **Out:** the candidate set.

```
vacant now    and  b(t + 5 s) ≤ 0.3     →  candidate   ("will stay free")
occupied now  and  b(t + 5 s) ≤ 0.7     →  candidate   ("will become free")
```

The thresholds are named P_v = 0.3 and P_o = 0.7. The paper explains the asymmetry only briefly, as reflecting "the asymmetry in availability reasoning". Our reading: a vacant spot has to be *convincingly* safe from being taken (at most 30% risk), while for an occupied spot it is enough that the belief has clearly started to fall. Note that only the value at the end of the horizon counts, not what happens in between.

### Step 6: Plan and score

**In:** the candidate spots. **Out:** the best trajectory and its start delay.

Hybrid A\* plans a path from the ego to every candidate, in parallel. Static obstacles are handled inside the search. Moving agents are **not**: they enter only through the cost and through the waiting time below. Planner settings: a 0.2 m position grid, 10° heading resolution, and steering and speed each cut into 5 values.

Each path τ gets one number:

```
C(τ)  =  N  +  t_w                                  time to drive the path + time spent waiting
       +  Σ obstacle cost while waiting             the ego stands still, the others move
       +  Σ obstacle cost while driving             the ego's path shifted by t_w against the others' predictions
       +  Σ smoothness cost
```

**Obstacle cost.** For every obstacle at distance d_o from the ego, at every step:

```
h  =  exp(−α_o · d_o)         α_o = 2 for moving agents,  α_o = 3 for static obstacles
```

| Distance | Moving agent | Static obstacle |
|---|---|---|
| 0.5 m | 0.37 | 0.22 |
| 1 m | 0.14 | 0.05 |
| 3 m | 0.002 | 0.0001 |

A barrier that is almost flat a few meters away and rises steeply up close. The same distance costs more for a moving agent than for a wall, because walls are perceived more reliably and do not surprise you. Distances to moving agents use five circles along the car body; distances to static obstacles use the car's exact outline.

**Smoothness cost**, per step:

```
c_smooth  =  ‖acceleration‖  +  change of driving direction  +  1 if reversing  +  1 if a gear change
```

The "change of direction" term is the cosine distance between consecutive velocity vectors: 0 when the car keeps going the same way, larger as it turns. The first two terms are scaled to [0, 1]. So every step driven in reverse costs 1 and every switch between forward and reverse costs 1 more. This is what makes "drive past, then back up" expensive.

**Waiting.** Each path is also evaluated with a start delay t_w of up to T_w = 5 s. The delayed path is checked against the other agents' predictions at the *shifted* times: where will they be when the ego is actually there? So "wait 3 s for the car to back out, then go in" is simply one more candidate with its own cost: +3 for the wait, plus whatever obstacle cost accrues while standing next to the moving car. If a path takes longer than the 5 s the predictions cover, the others are extrapolated at constant velocity.

**Hard limits** apply on top of the cost: at least 50 cm to vehicles, 90 cm to pedestrians, 20 cm to static obstacles. The planner picks the lowest-cost trajectory that respects them.

### Step 7: Explore if none

**In:** no candidate, or no safe path to any candidate. **Out:** a trajectory to an exploration goal.

The car considers three goals: **straight ahead** in the current aisle, or **left** or **right** at the next road (ending at the center of the proper lane of that road, turned by 90°). The straight path is a 5th-order spline; the turns are planned by Hybrid A\*.

For each, the planner simulates what the car would observe along the way, updates the beliefs with those simulated observations, and measures how much total uncertainty would disappear:

```
H(b)  =  −b · log₂ b − (1 − b) · log₂(1 − b)          entropy of one spot, in bits
I(τ)  =  Σ over all spots of ( H before − H after driving τ )
C_e(τ)  =  C(τ) − I(τ)                                  exploration cost
```

H(0.5) = 1 bit, H(0.6) = 0.97, H(0.9) = 0.47, H(0.99) = 0.08. A turn that brings six never-seen spots (b ≈ 0.6) into full view removes about 6 × 0.97 ≈ 5.8 bits. That gain is subtracted directly from the motion cost, so the car prefers a short, smooth, safe path that also reveals a lot. Note that bits are subtracted from a time-like cost with no weighting factor between them.

If no trajectory is safe, a **contingency planner** keeps the car stationary or steers it away from an agent on a collision course.

## Worked example

**Part 1. One decision.** Toy numbers for illustration, not from the paper. The ego is in an aisle and sees three spots.

| Spot | Now | Forecast at 5 s | Passes the filter? | Plan |
|---|---|---|---|---|
| A | Vacant, 30 m ahead, nobody near | 0.10 | Yes (≤ 0.3) | Drive 14 s |
| B | Occupied, car reversing out, 8 m ahead | 0.06 | Yes (≤ 0.7) | Wait 3 s, drive 6 s |
| C | Vacant, 5 m ahead, a car is turning toward it | 0.45 | No (> 0.3) | Dropped |

Trace each spot through the steps.

- **C** is vacant now, so Case 1 applies. A car is close and its velocity points at C: high proximity, high alignment, q well above zero for many steps, and the belief ratchets up to 0.45. That is above 0.3, so C is dropped in Step 5.
- **B** is occupied now, so Case 2 applies. The predicted trajectory of the car in B leaves the spot, q falls, and the belief collapses to 0.06. That is below 0.7, so B is a candidate even though it is occupied at this moment.
- **A** has nobody near. q ≈ 0 and the belief stays low.

Step 6 then compares the plans. A costs about 14 (time) plus small obstacle and smoothness terms. B costs 3 + 6 = 9 plus the obstacle cost of standing near the reversing car, say at 2 m: exp(−2 × 2) ≈ 0.02 per step, small. B wins.

A greedy planner sees two free spots and drives to C, the nearest one, only to find it taken.

**Part 2. A real case from the paper (Fig. 5).** A red car leaves its spot close to the ego; a vacant spot V lies nearby.

![Fig. 5, panels (a)–(c). The ego is the green car, driving downward. Left (a): the starting scene with the FoV rectangles; the red car is about to leave its spot (red box, right), and its predicted path is the trail of red rectangles. "V" marks a vacant spot on the left. Middle (b): with Greedy or Identical prediction the ego drives on past the red car's spot and parks further down. Right (c): with the paper's estimator it turns into the spot the red car has just left. (From the paper.)](fig3.jpg)

![Fig. 5, panels (d) and (e). Left (d): belief that the red car's spot is occupied. Green (this paper) collapses within 2 s; orange (same rule for all spots) stays high. Right (e): this paper's beliefs for the red car's spot (orange, falling) and for the vacant spot V (blue, rising and then falling). (From the paper.)](fig8.jpg)

| Time on the plot | Red car's spot (this paper) | Same spot, identical rule | Spot V |
|---|---|---|---|
| 0 s | about 0.90 | about 0.96 | 0 |
| 1 s | about 0.49 | about 0.94 | about 0.67 |
| 2 s | about 0.07 | about 0.90 | about 0.83 |
| 5 s | about 0.05 | about 0.79 | about 0.51 |

Values are read off the plot. The forecast for the red car's spot ends far below the 0.7 threshold, so the ego can commit to it at once and parks in 11.5 s, against 16.5 s for the two variants that drive on (panel (b) of the first picture). With the identical rule the same spot still looks about 80% occupied at the end, because that rule only models arrivals. Since 0.79 is above 0.7, the spot would be filtered out and never considered (our reading of the threshold; the paper only reports the outcome).

Spot V shows the other half of the model. Its belief *rises* while the red car's predicted path passes close by, and falls again later; the paper credits the velocity term, which sees the car moving away. It still ends near 0.5, above the 0.3 threshold. The paper's text gives a different reason for skipping V: parked cars around it make it hard to reach.

One caveat from checking it ourselves. Taken literally, the Case 1 equation with μ₁ ≈ 1 can only raise a belief, never lower it, so it cannot produce the falling half of the blue curve; and the printed departure rate would lower the orange "identical" curve in panel (d) by far less than the 0.96 → 0.79 shown. The paper does not say whether the horizontal axis is the forecast horizon of one planning step or simulation time with a fresh forecast at each step, and it does not list all its constants. So treat the curves as the behavior of the authors' implementation, not as something you can recompute from the printed equations alone.

## Results

**Setup.** A simulated shopping-mall lot with 8 rows × 12 columns of spots. Spots are 6.1 m × 2.74 m and the road is 7.62 m wide (taken from a US municipal code). The car is modeled on a 2024 Honda Accord: 4.97 m × 1.86 m, wheelbase 2.83 m, up to 3.5 m/s, steering up to 34.9°. Other cars start in a spot or outside the rows and follow Hybrid A\* paths to leave or enter a spot. Pedestrians are spawned at random with speeds up to 1.5 m/s. Each method gets 50 randomized runs that vary the initial occupancy, the ego's start and the other agents' behavior. Everything runs in Python 3.13 on an Intel Xeon E5-2643 v4.

![Fig. 4. How full the lot starts. Each cell is one spot (12 columns, 8 rows); the color is the probability that the spot is occupied at the start of a run. Near the entrance (top middle, yellow) it is about 0.9; in the far corners (bottom, dark blue) about 0.5. (From the paper.)](fig7.jpg)

Figure 4 shows that the lot is never empty: every spot starts occupied with a probability between about 0.5 and 0.9, highest near the entrance. So the free spots are mostly far from where the cars come in, which is what makes waiting for a nearby departure worthwhile.

**Metrics.** Parking time and path length (lower is better); runtime per planning step; the average distance to the closest moving agent and the minimum distance to the closest static obstacle (higher is safer); and three smoothness measures (lower is better). **Smoothness cost** is, as we read it, the smoothness term of the planner's own cost. Entries are "mean ± a spread" over the 50 runs; we show means.

**Baselines.**

| Method | What it does |
|---|---|
| InfPath – Traversal | A vanilla Bayes filter (no agent motion, distance-independent confidence). Samples trajectories over 5 s and either parks at the closest spot or explores by information gain |
| InfPath – MCBFT | Same filter; builds a policy tree (Monte Carlo Bayes Filter Tree) and picks trajectories by Upper Confidence Bound |
| Rule-OBCA | Picks the nearest available spot in the FoV; avoids moving agents with rule-based MPC |

InfPath was designed for exploration without moving obstacles, so the authors added their own safety thresholds to it and let it select the closest vacant spot with the same filter rule as Step 5.

**Against existing AVP methods (means over 50 runs)**

| Method | Parking time | Path length | Runtime per step |
|---|---|---|---|
| InfPath – Traversal | 26.7 s | 42.4 m | 0.059 s |
| InfPath – MCBFT | 23.4 s | 35.7 m | 0.281 s |
| Rule-OBCA | 25.2 s | 32.9 m | 0.416 s |
| **This paper** | **17.2 s** | **24.0 m** | **0.045 s** |

| Method | Smoothness cost | Mean distance to moving agents | Min. distance to static obstacles |
|---|---|---|---|
| InfPath – Traversal | 13.6 | 5.2 m | 0.26 m |
| InfPath – MCBFT | 14.5 | 6.6 m | 0.28 m |
| Rule-OBCA | 20.5 | **9.4 m** | **0.34 m** |
| **This paper** | **3.5** | 8.6 m | 0.27 m |

| Method | Mean heading rate | Mean curvature |
|---|---|---|
| InfPath – Traversal | 16.9 °/s | 0.061 /m |
| InfPath – MCBFT | 14.7 °/s | 0.077 /m |
| Rule-OBCA | 15.4 °/s | 0.062 /m |
| **This paper** | **11.1 °/s** | **0.024 /m** |

**Ablations of the estimator** (the planner is kept; only the occupancy estimator changes)

| Variant | Parking time | Path length | Smoothness cost | Distance to moving agents |
|---|---|---|---|---|
| Greedy (0.1 s horizon) | 23.7 s | 34.6 m | 4.7 | 3.3 m |
| Identical prediction | 22.6 s | 32.6 m | 4.3 | 3.7 m |
| Position only (no alignment) | 21.5 s | 33.7 m | 5.0 | 8.3 m |
| **Full method** | **17.2 s** | **24.0 m** | **3.5** | 8.6 m |

**Ablations of the planner** (the estimator is kept; only the strategy changes)

| Variant | Parking time | Path length | Smoothness cost | Distance to moving agents |
|---|---|---|---|---|
| No waiting (t_w = 0) | 28.5 s | 45.7 m | 32.7 | 9.2 m |
| Lawn-mower exploration (information gain only) | 32.5 s | 41.9 m | 12.5 | 3.3 m |
| **Full method** | **17.2 s** | **24.0 m** | **3.5** | 8.6 m |

How to read these numbers:

- **Time and distance.** 26% less parking time than the best baseline (InfPath – MCBFT) and 27% less path than the best one (Rule-OBCA). The paper's text says "at least 25%".
- **Smoothness is the largest gap**: 3.5 against 13.6–20.5, and mean curvature 0.024 against 0.061–0.077 per meter. Less backing up and fewer detours.
- **It is fast.** 45 ms per planning step for the estimator and planner together, including Hybrid A\* to all candidates. Rule-OBCA, which solves an MPC, needs 416 ms. (The Greedy ablation is slightly faster still, at 41 ms.)
- **It is not the most cautious.** Rule-OBCA keeps more distance to both moving and static obstacles. On minimum static clearance the full method (0.27 m) is in the lower half of all nine rows of the paper's table.
- **Waiting matters most.** Without it, parking time rises to 28.5 s, the path to 45.7 m and the smoothness cost to 32.7: the car drives past, then backs up to the freed spot. The paper's "at least 39%" for the planner ablations checks out (39.8% less time than No waiting, 42.7% less path than Lawn-mower).
- **One claim needs care.** The paper says the full estimator keeps "at least 2.3×" more clearance than the other estimators. That holds against Greedy and Identical (3.3–3.7 m vs 8.6 m) but not against Position only (8.3 m). Its "22%" time saving is 20–28% by the table.
- **Spread.** The ± value on parking time is 4.3 s for the full method and 5.2 s for Greedy, so single runs overlap a lot.

**The alignment factor at work (Fig. 6).** A red car drives up the aisle past a vacant spot; a pedestrian (red dot) is outside the FoV at the start.

![Fig. 6, panels (a) and (b). Left (a): the starting scene. The ego (green) drives down; a red car drives up the same aisle past the vacant spots on the right; the red dot at the bottom is a pedestrian outside the orange FoV. Right (b): forecast belief that the vacant spot will be occupied. With position only (orange) it peaks near 0.72 and ends at about 0.50. With position and velocity (green) it peaks near 0.43 and ends at about 0.27, just under the dashed threshold P_v = 0.3. (From the paper.)](fig4.jpg)

![Fig. 6, panels (c) and (d). Left (c), position only: the ego passes the spot, backs up, and briefly waits for the pedestrian who has walked into the aisle before parking: 24 s. Right (d), this paper: the ego turns straight into the spot: 11 s. (From the paper.)](fig9.jpg)

In Figure 6(b) the two curves have the same shape; the alignment factor scales the whole curve down, because the red car is moving *along* the aisle and not *into* the spot. The decision hangs on the last point: 0.27 passes the 0.3 filter, 0.50 does not. Notice also that the green curve is above 0.3 for most of the horizon and only dips under it at the end. The outcome is sensitive to the threshold and to the horizon length (our reading).

**Why waiting is a plan (Fig. 7).**

![Fig. 7. (a) A red car is leaving its spot (red box); its predicted path is the red trail. (b) Without waiting, the ego (green trail from the top right) drives past, goes further down the aisle and then backs up to the freed spot: 27 s. (c) With wait-and-go it pauses briefly and drives straight in: 18 s. (From the paper.)](fig5.jpg)

In Figure 7(b) the estimator already predicts that the spot will open, but a planner that may not wait cannot use a spot that is still blocked at this instant. So it moves on, and comes back in reverse.

**Exploration with a purpose (Fig. 8).**

![Fig. 8. (a) The ego (green, top) starts outside the rows; two cars (red) and a pedestrian are at the mouth of the nearest row. (b) Pure information-gain ("lawn-mower") exploration enters that crowded row and has to wait for the other cars: 43.5 s. (c) With cost and information gain balanced, the ego drives on to a quieter row: 25.5 s. (From the paper.)](fig6.jpg)

## Limitations

The authors list these:

- **Coarse Hybrid A\*.** Steering and speed are each cut into 5 values.
- **No intent inference.** Predictions of other agents are assumed to be given; no predictor is built or tested.
- **No occlusion.** The FoV rectangle sees through parked cars.
- **Fixed maximum wait** of 5 s, whatever the traffic.
- **Simulation only**, with agents that do not react to the ego.

What we notice in addition:

- **Where the predictions come from is not stated.** Our reading is that the estimator consumes the simulated cars' own planned paths, which would make them essentially perfect. Its accuracy with a real, noisy predictor is unknown.
- **Simple layout.** Parallel rows in the open, with three exploration goals. Ramps, dead ends and multi-level garages are future work.
- **No failure statistics.** The table reports times and distances but no success or collision rates.
- **Hand-set thresholds.** 0.3 and 0.7 are given without a sensitivity study, and Figure 6(b) shows a decision that passes by 0.03.
- **Known map and exact ego pose.**
- **Equations and plots do not fully match**, and several constants (α_d, α₁, α₂, the process noise Q, the initial covariance scales) are missing. See the caveat at the end of the worked example and the typo in Eq. 13.
- **Parked cars that never move.** Case 2 frees an occupied spot when no agent is predicted to be in it. The paper does not spell out how a parked car with no predicted motion is represented so that its spot stays occupied; a reimplementation has to decide this.

## Questions you might have

**Q. Why are the two thresholds different (0.3 and 0.7)?**
The paper only says the choice reflects the asymmetry between the two cases. Our reading: the two kinds of error cost differently. Driving to a vacant spot that someone else takes wastes the whole approach, so the bar is strict (at most 30% risk). An occupied spot only enters the list when its belief has dropped from near 1 to below 0.7, which already requires a predicted departure; and the planner can still wait next to it. There is no sensitivity study, so 0.3 and 0.7 are hand-picked.

**Q. How is this different from the Bayes filter in InfPath?**
Three ways. InfPath's prediction step ignores moving agents, so a spot's forecast does not react to a car heading for it or leaving it. Its sensor confidence is the same everywhere in the FoV. And it uses one transition rule for all spots. InfPath is also built for exploration (estimating occupancy), not for parking as fast as possible.

**Q. What happens if the car that seemed to be leaving does not leave?**
The paper does not test this. By design the damage is bounded in two ways: a plan may wait at most 5 s, and the whole pipeline is re-run at every planning step, so once the prediction no longer shows a departure the spot's forecast goes back up and it drops out of the candidate set. With a poor predictor the ego could still dither in front of a spot that never opens.

**Q. Where does the speed-up really come from?**
Mostly from waiting, then from the three estimator pieces. Removing waiting costs 11.3 s (17.2 → 28.5 s). Removing the 5 s horizon costs 6.5 s, the vacant/occupied distinction 5.4 s, and the alignment factor 4.4 s. The estimator and the waiting only work together: the forecast says a spot will open, and the wait-and-go plan is what lets the car use that.

**Q. Why can it plan to every candidate spot and still be the fastest method?**
The paper states that trajectory generation and evaluation are parallelized across goals and that the Hybrid A\* grid is coarse (0.2 m, 10°, 5 steering and 5 speed values). The slower baselines do heavier work per step: MCBFT builds a search tree and Rule-OBCA solves an MPC with nonlinear constraints. The paper does not break the 45 ms down further.

**Q. What would I need to run this myself?**
A map with spot centers, a per-spot occupied/vacant detector, a tracker that outputs 5 s predictions with uncertainty for nearby cars and pedestrians, and a parking planner. The filter itself is a few lines per spot. You would have to choose the constants the paper leaves out (α_d, α₁, α₂, Q), and fit the observation-accuracy curve to your own sensor instead of the rectangle used here.

## Practical lens

**Where it fits a parking stack.** The planner here is "Hybrid A\* to every candidate spot, then choose by cost". Sampling-based parking planners such as TargetTree-RRT\* (T-ASE 2022) or narrow-space planners can sit in the same place and give better paths. What such a stack usually lacks is the layer above. Two pieces transfer directly.

- **Wait-and-go as a time shift.** When a car blocks the aisle, keep the continuous-curvature path and add a start delay, checked against time-shifted predictions. This is a cheap way to give a geometric parking planner some dynamic behavior without replanning geometry.
- **Asymmetric occupancy as the slot-scoring layer.** A spot being freed next to the ego car can beat a free spot far away.

**What would break on a real car.**

- **The observation model.** Their confidence depends only on distance inside a clean rectangle about 25 m long. On a real car, slot observations typically come from AVM images: short range, fisheye distortion, and pillars and parked cars in the way.
- **Slot identity and localization.** Spots are given in a known map and the ego pose is exact. In a GNSS-denied garage with repetitive lines and pillars, matching an observed slot to a map slot depends on SLAM accuracy, the error source that AVM SLAM work such as weighted GICP (Sensors 2023) addresses.
- **Prediction.** The filter trusts the predicted paths of other cars. A wrong prediction of a reversing car makes the ego wait for a spot that never opens.
- **Layout.** "Straight, left, right" assumes a grid of rows. Rural Postman planning of parking roads (ITSC 2019) is a natural replacement for exploring a real garage graph.

**What you could try in a week.** Fit their observation model to real data. Record a few AVM drives in a lot, compare slot detections with hand labels, and plot accuracy against distance and angle from the car. If the curve is far from their sigmoid, you get a calibrated model, and evidence that the simulated results are optimistic.

**Paper opportunity.** Both HRI papers stop at simulation with ideal perception. A real-car AVP study in an actual garage would fill the gap by combining an AVM-calibrated, occlusion-aware occupancy filter, intention prediction for nearby cars, and a fast continuous-curvature planner with wait-and-go. A team with a test car, access to real lots and a working planner has most of it. The missing piece is mostly the occupancy layer described here.

## Key terms

- **Type-1 AVP**: valet parking done by the car alone, with no help from lot infrastructure.
- **Belief**: the probability the car assigns to "this spot is occupied".
- **Bayes filter**: a recursive estimator that predicts a probability forward, then corrects it with each new observation.
- **Field of view (FoV)**: the region the onboard sensors can observe.
- **Observation accuracy (p_c)**: the probability of reading a spot's state correctly; 1 near the car, 0.5 at the edge of the FoV.
- **Mahalanobis distance**: distance scaled by uncertainty.
- **Alignment factor**: a term that is high when an agent's predicted velocity points toward a spot.
- **Information gain**: the drop in uncertainty (entropy) of the spot beliefs expected from driving a path.
- **Wait-and-go**: a candidate plan that pauses for a few seconds before moving, so that another agent can clear.
