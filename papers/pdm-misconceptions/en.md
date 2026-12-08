> **TL;DR** On the nuPlan benchmark, the authors show that predicting where a human driver will go (open-loop) and actually driving well (closed-loop) pull in opposite directions. A 20-year-old car-following rule, IDM, beats every learned planner they test in closed loop, and a lightly extended version (PDM-Closed) scores 92–93 out of 100. A tiny network that sees only the lane centerline gives the best open-loop score, and the combination (PDM-Hybrid) won the 2023 nuPlan challenge.
>
> **Why it is a classic:** It made the driving-planning community re-check its assumptions: open-loop imitation scores do not measure driving, and rule-based baselines belong in every table. PDM-Closed became the standard nuPlan baseline, and the later NAVSIM benchmark named its main metric the PDM Score.

| At a glance | |
|---|---|
| **Task** | Motion planning for a car on nuPlan: drive 15-second real-world scenarios in simulation, and forecast the ego car's own next 8 s |
| **Input → output** | Lane graph and route from an HD map, ground-truth positions and speeds of other agents, ego history → an 8 s trajectory of waypoints, tracked by an LQR controller |
| **Core idea** | Forecasting and driving are different tasks. Drive with rules: 15 IDM proposals, simulated through the real controller and scored. Let a small MLP correct only the part of the trajectory the controller never executes |
| **Tested on** | Val14 (1,118 nuPlan scenarios of 14 types) and the 2023 nuPlan challenge leaderboard |
| **Headline result** | Closed-loop score 92–93, against 72–73 for the best learned planner and 76–77 for plain IDM; first of 25 teams in the challenge |
| **Code** | Public: github.com/autonomousvision/tuplan_garage |

## Why this paper

Suppose you train a planner by imitation. On the test set its predicted trajectory lies within a small distance of what the human driver did, better than anything published. Then you let it drive in simulation, and three seconds later it is off the road. Was the planner good or bad?

That gap is what this paper measures. Planners that run on real cars increasingly use learning too (for example a learned-sampling parking planner at IROS 2023, or look-ahead imitation learning in Sci. Rep. 2022). A common story in the field is "rule-based planners do not generalize, so learn the planner from data". This paper tests that story on the first large real-world planning benchmark and finds it mostly wrong. Before claiming that a learned component helps, this is the bar to clear.

## Before you read

- **nuPlan.** A simulator built from 1,300 hours of recorded real driving. Each test is a 15-second scenario that starts from a real log. The planner gets an HD map and ground-truth perception, so there are no localization errors, no map errors and no missed detections.
- **Open-loop vs closed-loop.** In open-loop the log is simply replayed and the planner only *predicts*: its output never moves the car. In closed-loop the planner's output is executed, so the next input depends on its own earlier decisions.
- **Ego-forecasting.** Predicting the ego vehicle's own future trajectory, usually by supervised learning on human logs. Most learned planners are trained this way. The well-known weakness is compounding error: a small mistake puts the car in a state the training data never showed, which leads to a bigger mistake.
- **Intelligent Driver Model (IDM).** A car-following rule from over twenty years ago. It follows a lane centerline and only decides how hard to accelerate or brake, from its own speed and the gap to the vehicle ahead. It never steers off its centerline. Its formula is walked through in Step 3 below.
- **LQR and the kinematic bicycle model.** nuPlan does not teleport the car along the planned trajectory. An LQR controller (a standard feedback controller) turns the trajectory into steering and acceleration commands, and a bicycle model (a simple car model with one front and one rear wheel) moves the car. So the car's real path differs slightly from the plan.
- **Model predictive control (MPC), in one line.** Propose a few candidate plans, predict what would happen under each with a model, score the outcomes, execute the start of the best one, and repeat at the next step. PDM-Closed borrows exactly this loop.

## The problem

nuPlan grades a planner with three scores from 0 to 100.

| Score | Who drives | What is graded |
|---|---|---|
| OLS (open-loop score) | Nobody. The log is replayed. | Displacement and heading error, average and final, of an 8-second forecast against the human trajectory |
| CLS-NR (closed-loop, non-reactive) | The planner. Other agents replay their logs. | Time-to-collision, progress along the expert's route, speed-limit compliance, comfort |
| CLS-R (closed-loop, reactive) | The planner. Other vehicles are driven by IDM. | Same as CLS-NR |

Each score is a weighted average of sub-scores, multiplied by penalties. That multiplication is what makes the benchmark harsh.

- In **closed loop** the penalties are an at-fault collision, leaving the drivable area, driving the wrong way, and not making progress. They mostly set the scenario score to zero.
- In **open loop**, a forecast whose error is above a threshold gets zero for that scenario.

A sketch of how that plays out (toy numbers for illustration, not from the paper; the exact weights are in the paper's supplementary material, which is not part of the PDF this post is based on). A planner drives a scenario with sub-scores around 0.9 for progress, time-to-collision, speed limit and comfort, so about 90 points. If in the last second it clips a parked car, the collision multiplier turns those 90 points into 0. One hundred scenarios with one such mistake in every five average 72, not 90.

The paper adds one remark that matters later: the closed-loop score depends mainly on short-term actions, not on a consistent long-term plan.

The field held three beliefs about such a benchmark, and the paper tests each one.

| Common belief | What the paper finds |
|---|---|
| A better forecast of the human trajectory means better driving. | The two are *negatively* correlated on nuPlan. |
| Rule-based planners do not generalize to real-world complexity. | IDM alone beats every learned planner tested in closed loop. |
| Forecasting needs a rich scene representation (lane graphs, vectorized maps, agent tokens). | A centerline and the ego state are enough for the best open-loop score. |

![Figure 1. One nuPlan scenario at three times (columns). Grey is the drivable area, the dashed black line is the human trajectory, the red box is the ego car and the green line its current plan. Top row: IDM follows a different lane than the human, so its forecast is "wrong", but the car stays on the road. Bottom row: PDM-Open predicts the human's lane at t = 0, then drifts and has left the road by t = 3 s. (From the paper.)](fig1.jpg)

Figure 1 shows the conflict in one picture. IDM's plan is far from the human line, so it gets a low open-loop score and a high closed-loop score. The learned forecaster is the reverse. The worked example below enlarges both rows.

## Key idea

Stop treating forecasting and driving as the same task. Solve each with the simplest tool that works, and combine them only where they cannot hurt each other.

- **Driving (closed loop).** A rule-based planner with a little model-predictive control: generate a few candidate trajectories, simulate what the car would really do, score them, pick the best. This is **PDM-Closed**.
- **Forecasting (open loop).** A small MLP that sees only the route centerline and the ego state. This is **PDM-Open**.
- **Both.** Let the learned model correct only the far part of the trajectory, which the controller never executes. This is **PDM-Hybrid**.

**An analogy.** A driving examiner grades whether you drove safely. A "guess the route" game grades how close your guess is to the line a taxi driver took. If the taxi driver chose the left lane and you safely drive in the right lane, you pass the driving test and lose the guessing game. And someone who is brilliant at guessing taxi routes has not shown that they can keep a car on the road.

| | Typical learned planner | PDM |
|---|---|---|
| Training target | Imitate 8 s of human trajectory | None for driving; rules plus a scoring function |
| Scene input | Rasters, polygons or lane graphs | One centerline, constant-velocity forecasts |
| How a plan is chosen | The network's single output | Best of 15 simulated proposals |
| Role of learning | The whole planner | A correction after the first 2 s |

## How it works

PDM-Closed, the part that drives, is six steps that run at every planning cycle.

```flow
1. Select a centerline | Graph search on the lane graph finds the lanes along the route.
2. Forecast agents | Every vehicle and pedestrian moves at constant velocity for 8 s at 10 Hz.
3. Make proposals | IDM at 5 target speeds × 3 lateral offsets = 15 trajectories, each 4 s long.
4. Simulate | Each proposal is tracked with the same LQR controller and bicycle model that nuPlan uses.
5. Score | A function close to the nuPlan closed-loop metrics rates each simulated proposal.
6. Select | The best proposal is extended to 8 s. If it would collide within 2 s, brake instead.
```

![Figure 2, top half. PDM-Closed from left to right: pick the centerline (orange nodes) in the lane graph, forecast the other agents (blue) at constant velocity, generate IDM proposals for the ego car (red), simulate and score each of the N proposals (the star marks a predicted collision), and select one trajectory (green). (From the paper.)](fig2.jpg)

Figure 2 (top half) is the whole planner in one strip. The next two images enlarge its left and right parts.

![Figure 2, top half, left three boxes. Left: the lane graph, with the lanes along the route in orange; their centerlines are joined into one curve. Middle: the other agents (blue) get a straight constant-velocity forecast (arrows); the ego car is red. Right: the ego car's proposals fan out as several parallel curves along the centerline. (From the paper.)](fig6.jpg)

### Step 1: Select a centerline

**In:** the nuPlan map and the route. **Out:** one curve to follow.

The nuPlan map is a graph whose nodes are centerline segments (the middle line of each lane piece). A graph search picks the sequence of lanes that follows the route, exactly as the IDM baseline does. In the left box of the image above these are the orange nodes. Their centerlines, joined end to end, are the curve everything else builds on.

**Why it is needed.** It turns "where should I drive?" into a one-dimensional question: how fast to move along a known curve. That is a strong prior, and the paper's later results show how much of the benchmark it solves by itself. It is also the planner's main restriction: whatever lane the search picks, the car stays on it.

### Step 2: Forecast the other agents

**In:** the heading and speed of each dynamic agent (vehicles and pedestrians), which the simulator provides. **Out:** a straight-line future for each, 8 s long at 10 Hz (80 steps).

No learned predictor is used. A car doing 8 m/s is assumed to be 8 m further along its heading after 1 s and 64 m after 8 s.

**Why it is needed.** Proposals have to be checked against where others will be, not where they are now. The ablation shows this crude forecast is worth 6 closed-loop points and costs almost no time (91 ms with it, 90 ms without).

### Step 3: Make proposals with IDM

**In:** the centerline and the forecasts. **Out:** N = 15 candidate trajectories, each 4 s long at 10 Hz (40 steps).

Each proposal is produced by the IDM rule. Given the car's speed v and the distance s to the leading vehicle along the centerline, IDM repeatedly applies

```
dv/dt = a · ( 1 − (v / v₀)^δ − (s* / s)² )
```

| Symbol | Meaning |
|---|---|
| a | Acceleration limit (1.0 m/s² by default in the paper) |
| v₀ | Target speed |
| s* | Safety margin: the gap at which the rule stops accelerating |
| δ | An exponent that shapes how the acceleration fades near the target speed |

In words: accelerate with a, unless you are already near the target speed (second term) or the leader is only about s\* away (third term). All four parameters are chosen by hand.

A numeric example. The numbers are ours for illustration; the paper's exact IDM settings are in its supplementary material. Take a = 1.0 m/s², δ = 4, v₀ = 13.9 m/s (50 km/h), current speed v = 10 m/s and s\* = 20 m. Then (v / v₀)^δ = 0.27.

| Gap s to the leader | (s* / s)² | dv/dt | What the car does |
|---|---|---|---|
| No leader | 0 | 1 − 0.27 = +0.73 m/s² | Speeds up |
| 40 m | 0.25 | +0.48 m/s² | Speeds up more gently |
| 20 m | 1.00 | −0.27 m/s² | Eases off |
| 10 m | 4.00 | −3.27 m/s² | Brakes hard |

The squared gap term is why IDM is safe: halving the gap quadruples the braking term.

**From one IDM to fifteen.** When tuning IDM, the authors noticed that no single target speed v₀ works everywhere: a high one drives aggressively, a low one makes too little progress. So they run IDM five times, with target speeds of 20%, 40%, 60%, 80% and 100% of the speed limit. For each speed there are three lateral offsets from the centerline (−1 m, 0, +1 m).

| | Offset −1 m | Offset 0 | Offset +1 m |
|---|---|---|---|
| v₀ = 20% of limit | proposal | proposal | proposal |
| v₀ = 40% | proposal | proposal | proposal |
| v₀ = 60% | proposal | proposal | proposal |
| v₀ = 80% | proposal | proposal | proposal |
| v₀ = 100% | proposal | proposal | proposal |

At a 50 km/h limit the five target speeds are 10, 20, 30, 40 and 50 km/h. The right box of the image above shows the lateral variants as parallel curves.

**Why it is needed.** One rule with one setting is brittle. Fifteen cheap variants of the same rule cover "go", "go slowly", "almost stop" and "shift a little sideways", and the choice between them is postponed to the scoring step, where the consequences are known. Proposals are only 4 s long to keep the next two steps cheap.

![Figure 2, top half, right part. Dashed box, repeated for each of the N proposals: "Simulation" rolls the ego car (red) forward along a proposal with the controller and vehicle model (faded boxes are future poses), and "Scoring" checks the result, here a predicted collision (star) with a forecast agent (blue). Right: the selected trajectory (green waypoints). (From the paper.)](fig7.jpg)

### Step 4: Simulate each proposal

**In:** 15 proposals. **Out:** 15 simulated rollouts, the paths the car is expected to really take.

In nuPlan, a trajectory is executed by repeatedly asking an LQR controller for an action and moving the car with a kinematic bicycle model. PDM runs each proposal through a faster re-implementation of this same two-stage pipeline, with the same parameters.

**Why it is needed.** This is the step most planners skip. A proposal is an ideal curve. The car will not follow it exactly: the controller lags, cuts corners or drifts. If you score the ideal curve, you can pick a proposal that looks collision-free and still hit something. Scoring the rollout means scoring "the expected movement in closed-loop", in the paper's words.

### Step 5: Score

**In:** 15 rollouts and the agent forecasts. **Out:** one number per proposal.

Each rollout is scored to favor traffic-rule compliance, progress and comfort. The paper states that the scoring function "closely resembles the nuPlan evaluation metrics"; its exact form is in the supplementary material. From the description of the metrics we can say what kind of function it is: multiplicative penalties (collision with a forecast, leaving the drivable area, wrong direction) times a weighted average of terms such as progress, time-to-collision and comfort.

The lateral and longitudinal variety is what gives the score something to choose from. It lets the planner avoid collisions with the forecasts, and correct drift when the controller has not tracked the previous plan accurately.

### Step 6: Select

**In:** 15 scores. **Out:** one 8-second trajectory.

The highest-scoring proposal is extended from 4 s to the full 8 s with its own IDM policy. One safeguard is added: if even the best proposal is expected to collide within 2 s, the output is overwritten with an emergency brake.

The whole cycle takes 91 ms. Plain IDM takes 27 ms.

### Step 7: PDM-Open, the forecaster

This is a separate model, built to answer one question: how little does it take to forecast the human trajectory well?

```flow
7. PDM-Open | An MLP maps the centerline and the ego history to 8 s of waypoints. It knows nothing about other agents.
8. PDM-Hybrid | A copy of that MLP adds offsets to the PDM-Closed waypoints, but only after the first 2 s.
```

| | PDM-Open |
|---|---|
| Input 1 | The centerline c from Step 1, sampled every 1 m up to 120 m |
| Input 2 | The ego history h: positions, velocities and accelerations over the last 2 s at 5 Hz |
| Network | Each input is linearly projected to a 512-d vector; the two are concatenated; an MLP with two 512-d hidden layers follows |
| Output | Waypoints for 8 s, spaced 0.5 s apart: w_Open = φ_Open(c, h) |
| Training | L1 loss against the human trajectory, on about 177k scenarios |
| Runtime | 7 ms |

Why 120 m? The paper's reasoning is that speeds reach 15 m/s and the horizon is 8 s, and 15 × 8 = 120.

It has no input about other vehicles, pedestrians, traffic lights or the rest of the map. By design it is far simpler than existing learned planners, and it still gets the best open-loop score.

### Step 8: PDM-Hybrid, the combination

**In:** the PDM-Closed trajectory, the centerline and the ego history. **Out:** the final 8 s trajectory.

![Figure 2, bottom half. PDM-Hybrid. The PDM-Closed trajectory (green), the centerline (orange) and the ego history (red) each pass through a linear layer into the MLP φ_Offset. It outputs offsets (purple arrows) that move only the later waypoints, giving the final output on the right. (From the paper.)](fig3.jpg)

A second MLP, PDM-Offset, has the same architecture as PDM-Open plus one extra linear projection for the PDM-Closed waypoints. It predicts a correction for each waypoint:

```
w_Hybrid(t) = w_Closed(t) + 1[t > C] · φ_Offset(w_Closed, c, h)(t)
```

1[t > C] is 1 when t is later than the **correction horizon** C and 0 otherwise. C = 2 s by default. In words: keep the rule-based waypoints for the first 2 s exactly as they are, and add the learned offset only after that. In Figure 2 (bottom half), look at the "Output" sketch on the far right: the first waypoints are still green (rule-based), the later ones are purple (moved by the offset).

A two-line example (toy numbers for illustration, not from the paper). The waypoint at t = 1.5 s is (14.0, 0.0) and stays (14.0, 0.0), whatever the MLP says. The waypoint at t = 6 s is (60.0, 0.0); the MLP outputs an offset of (−4.0, +3.2), so the final waypoint is (56.0, 3.2), nearer to the lane the human would probably have taken.

**Why it works.** nuPlan's LQR controller uses only the first 2 s of a trajectory to decide its actions. So the car drives exactly as PDM-Closed would, while the 8-second forecast, which is what OLS grades, becomes more human-like. The total runtime is 96 ms.

The authors present the hybrid as modular: any forecaster could take PDM-Open's place. The version that entered the challenge used GC-PGP instead.

## Worked example

**Part 1. One planning cycle of PDM-Closed.** Toy numbers for illustration, not from the paper. The speed limit is 50 km/h, and a parked van sticks out into the right side of the ego lane 30 m ahead. Four of the 15 proposals:

| Proposal (target speed, offset) | What the simulation shows | Score |
|---|---|---|
| 100%, 0 m | Hits the van's forecast box at 2.6 s | 0 (collision penalty) |
| 100%, 1 m to the right | Hits the van even earlier | 0 |
| 20%, 0 m | No collision within 4 s, but almost no progress | 0.45 |
| 100%, 1 m to the left | Passes the van with room, full progress | 0.90 |

The planner outputs the last one. Notice what did the work: not a clever model, but trying a few options and checking each against the forecast through the real controller. And if all 15 had collided within 2 s, the emergency brake would have replaced them.

**Part 2. The paper's scenario (Figure 1), row by row.** The dashed line is where the human drove: around the bend and on along one lane. IDM's centerline search picked a different lane.

![Figure 1, top row: IDM at t = 0, 0.5 and 3 s. In all three frames the green plan runs lower in the picture than the dashed human trajectory, along a different lane. The red car follows its green line and is still on the grey drivable area at 3 s. (From the paper.)](fig4.jpg)

![Figure 1, bottom row: PDM-Open at the same three times (t = 0, 0.5 and 3 s, left to right). At t = 0 the green forecast lies almost on the dashed human line. At 0.5 s it starts from a slightly shifted car and bends differently. At 3 s the red car is turned sideways and overlaps the white island, outside the grey drivable area. (From the paper.)](fig5.jpg)

| Time | IDM (top row) | PDM-Open (bottom row) |
|---|---|---|
| 0 s | Plans along a different lane than the human. Large displacement from the dashed line. | Plans along the human's lane. Small displacement. |
| 0.5 s | Still on its lane. | The car has moved a little off its own earlier prediction, and the new prediction extrapolates from there. |
| 3 s | On the road, driving on. | Off the drivable area. |
| Outcome | Low OLS, high CLS | High OLS, low CLS |

Two different things go wrong for the two scores. IDM loses OLS because it chose another, equally valid lane: a "wrong" forecast of a correct drive. PDM-Open loses CLS because its forecasts feed back into its own input: after 0.5 s the car is in a state slightly unlike the training data, the next forecast is a little worse, and the errors compound until the car leaves the road.

**Part 3. How far may learning reach into the plan?** These are the paper's numbers for PDM-Hybrid with different correction horizons C.

| C | CLS-R | OLS |
|---|---|---|
| 0 s (correct every waypoint) | 58 | 87 |
| 2 s (default) | 92 | 84 |
| 2.5 s | 92 | 84 |
| 3 s | 92 | 72 |

When the learned offset touches the first two seconds, driving collapses from 92 to 58. When it starts too late, the forecast gets worse. C = 2 s sits exactly where the controller stops looking.

## Results

The authors define a benchmark called **Val14**: up to 100 validation scenarios for each of the 14 scenario types used by the official leaderboard, 1,118 in total (not every type has 100). Training uses all 70 scenario types, at most 4k scenarios per type, about 177k in total. Their submission scored almost the same on Val14 as on the hidden leaderboard, so Val14 is a fair proxy.

The baselines, all learned by ego-forecasting:

| Baseline | Scene input | How it plans |
|---|---|---|
| Urban Driver | Polygons | PointNet layers encode the polygons, a multi-head attention block, then a linear layer outputs the trajectory. Trained here in the open-loop setting. |
| GC-PGP | Lane graph | Clusters trajectory proposals that follow route-constrained traversals of the lane graph and returns the most likely cluster center |
| PlanCNN | Raster image | A CNN predicts waypoints from a rasterized grid, with no ego state as input |

**Main comparison on Val14 (Table 2 of the paper)**

| Planner (input) | CLS-R / CLS-NR | OLS | Time (ms) |
|---|---|---|---|
| Urban Driver (polygons) | 50 / 53 | 82 | 64 |
| GC-PGP (lane graph) | 55 / 59 | 83 | 100 |
| PlanCNN (raster) | 72 / 73 | 64 | 43 |
| IDM (centerline) | 77 / 76 | 38 | 27 |
| PDM-Open (centerline) | 54 / 50 | **86** | 7 |
| PDM-Closed (centerline) | **92 / 93** | 42 | 91 |
| PDM-Hybrid (centerline) | **92 / 93** | 84 | 96 |
| PDM-Hybrid, preliminary (lane graph, GC-PGP) | 92 / 93 | 84 | 172 |
| Log replay (human) | 80 / 94 | 100 | – |

**The trade-off inside one method (Table 1)**

| Variant | CLS-R / CLS-NR | OLS |
|---|---|---|
| IDM, max acceleration 1.0 m/s² | 77 / 76 | 38 |
| IDM, max acceleration 0.1 m/s² | 54 / 66 | 48 |
| PDM-Open, current ego state only | 51 / 50 | 69 |
| PDM-Open + history | 38 / 34 | 72 |
| PDM-Open + centerline | 54 / 53 | 85 |
| PDM-Open + centerline + history | 54 / 50 | 86 |

**What each part of PDM-Closed is worth (Table 4b)**

| Variant | CLS-R | Time (ms) |
|---|---|---|
| Full PDM-Closed | 92 | 91 |
| No lateral offsets (5 proposals) | 89 | 55 |
| No speed variety (3 proposals) | 88 | 64 |
| No agent forecast | 86 | 90 |

**What PDM-Open needs (Table 4c)**

| Variant | OLS |
|---|---|
| Default (120 m centerline, 1 m spacing, 512-d MLP) | 86 |
| Shorter centerline (30 m) | 84 |
| Coarser centerline (every 10 m) | 86 |
| Smaller MLP (256-d hidden layers) | 84 |

**2023 nuPlan challenge (Table 3)**

| Entry | CLS-R / CLS-NR / OLS | Overall |
|---|---|---|
| PDM-Hybrid (preliminary) | 93 / 93 / 83 | **90** |
| hoplan | 89 / 88 / 85 | 87 |
| pegasus_multi_path | 82 / 85 / 88 | 85 |
| Urban Driver | 68 / 70 / 86 | 75 |
| IDM | 72 / 75 / 29 | 59 |

How to read these numbers:

- **Sort the main table by either column and the order flips.** The three best OLS values (86, 84, 83) belong to planners with CLS-R of 54, 92 (the hybrid, which is a special case) and 55. The best pure drivers, IDM and PDM-Closed, have the worst OLS (38 and 42).
- **IDM alone beats the best learned planner in closed loop** (77 vs 72 CLS-R for PlanCNN). PlanCNN is also the learned planner with the *worst* OLS. The authors suspect this is because it has no ego state as input, which trades OLS for CLS. They also note that its raster input shows no clear disadvantage for closed-loop driving, against the field's growing preference for graph and vector inputs.
- **The trade-off shows up within a single method.** Making IDM gentler (a = 0.1) raises OLS by 10 points and costs 23 points of CLS-R. Giving PDM-Open the ego history adds 1–3 OLS points and never raises a closed-loop score (without the centerline, CLS-R falls from 51 to 38).
- **The centerline is what makes forecasting work.** It lifts PDM-Open's OLS from 69 to 85. Everything else adds one point. Even a coarse centerline with a point every 10 m is enough (86), while a short one (30 m) or a smaller MLP costs 2 points.
- **PDM-Closed is 15–17 points above IDM** (92–93 vs 76–77). Removing the agent forecast costs 6 CLS-R points (92 → 86), removing the speed variety 4, and removing the lateral offsets 3. No single part explains the gain; the forecast matters most and costs almost nothing in time.
- **Proposals are what cost time.** With 5 or 3 proposals the planner takes 55 or 64 ms instead of 91 ms. (The proposal counts in the table are our arithmetic from 5 speeds × 3 offsets.)
- **It beats replaying the human log in reactive closed loop** (92 vs 80). The paper's explanation is partial: nuPlan's controller sometimes drifts from the given trajectory, and PDM scores proposals *after* the controller. Our reading of the rest: in the reactive setting the other vehicles are IDM agents that no longer do what they did in the log, so the replayed human trajectory can run into them. In the non-reactive setting, where the log is consistent, log replay scores 94.
- **PDM-Hybrid changes OLS, not driving.** 42 → 84 in OLS, identical CLS. The authors say this openly.
- **The challenge entry** was a preliminary version that used GC-PGP as its forecasting module (172 ms instead of 96 ms). It ranked first of 25 teams. The overall score is the mean of the three scores: (93 + 93 + 83) / 3 ≈ 90. It won on closed-loop driving while being slightly behind on OLS. The authors note that all top entries combined learned forecasting with rule-based post-processing.
- **Do not compare the leaderboard baselines with Val14.** IDM scores 72 / 75 / 29 on the leaderboard and 77 / 76 / 38 on Val14. The leaderboard's IDM and Urban Driver were run by the nuPlan team, likely with different training data and hyperparameters.

## Limitations

- **No lane changes.** In nuPlan, being caught between two lanes often leads to a collision and a heavy penalty, so PDM never tries.
- **Privileged inputs.** HD map and ground-truth perception. No localization error, no map error, no missed detection. The authors themselves say real-world deployment remains a significant challenge for rule-based approaches.
- **One simulator, with known flaws.** Non-reactive agents ignore the ego car, which makes them too aggressive. Reactive agents are IDM and stick to the centerline, which makes them too passive. If the planner drives faster than the human log did, objects pop up suddenly in front of it.
- **The scoring function is fitted to the benchmark.** PDM-Closed scores proposals with something close to the metric it is judged by, and simulates with the benchmark's own controller. That is good engineering, but part of the 92 comes from knowing the exam (our reading).
- **The learned baselines are weak in a specific way.** They are imitation-trained ego-forecasters used "out of the box". The paper shows that this recipe drives poorly on nuPlan; it does not show that no learned planner can drive well, and the authors say there is room for improvement.
- **PDM-Hybrid improves a number, not a driver.** That is the authors' point, but it also means the challenge-winning hybrid is a benchmark artifact.
- **Generalization is not tested** beyond the held-out split: no unseen towns, no new scenario types, no real car.
- **Key details are outside the main paper.** The IDM hyperparameters and the scoring function are in a supplementary document; the main text gives neither, nor the hardware behind the runtimes. The code is public.

## Questions you might have

**Q. Why would a better forecast make a worse driver? That sounds backwards.**
Two effects. First, a forecast is graded against the one thing the human happened to do, so a planner that picks a different but valid lane (IDM in Figure 1) is "wrong". Making IDM imitate better, for example by accelerating as gently as humans often do (a = 0.1), costs progress and 23 points of CLS-R. Second, a model trained only to match logged trajectories has never seen its own mistakes, so in closed loop its small errors feed back and grow (PDM-Open in Figure 1).

**Q. Is the paper saying learning is useless for planning?**
No. It says that ego-forecasting by imitation, the most common way to train planners, drives poorly on nuPlan out of the box, and that open-loop scores hide this. The authors expect more hybrid approaches and call for better imitation-based methods. They also keep a learned part in their own winning entry, even if it only improves the forecast.

**Q. How can a centerline be enough to forecast 8 seconds of human driving?**
Over 8 s, the largest part of the error is which path the car follows, and the route centerline answers that. The paper says PDM-Open improves on other methods in accurate long-horizon lane following. A related study on nuScenes, cited in the paper, found that an MLP with only the ego's dynamic state and no scene context was already competitive there. This paper adds that on nuPlan's long horizon, removing all context is harmful (OLS 69–72) and the centerline fixes it (85–86).

**Q. How can PDM-Closed score higher than the human log?**
Only in the reactive setting (92 vs 80); in the non-reactive one the log scores 94 and PDM 93. The paper's stated reason is that the LQR controller sometimes drifts from the trajectory it is given, which PDM anticipates by scoring simulated rollouts. Our reading adds that a replayed log cannot react when the IDM-driven traffic around it behaves differently from the original recording.

**Q. Why exactly 2 seconds for the correction horizon?**
Because nuPlan's LQR controller reads only the first 2 s of the trajectory. Waypoints after that never influence the car, so the learned model can change them freely. The ablation confirms it: correcting from 0 s costs 34 points of CLS-R, and waiting until 3 s costs 12 points of OLS.

**Q. Is PDM-Closed overfitted to nuPlan?**
Partly, in our reading. It simulates with nuPlan's own controller and scores with a function modelled on nuPlan's own metric, and it avoids lane changes because the metric punishes them. The ideas (several rule-based proposals, forward simulation through the real controller, scoring) are general. The specific 92 is not something to expect elsewhere.

**Q. What would I need to run it myself?**
The code is in the tuplan_garage repository named on the paper's first page, on top of the nuPlan devkit and dataset. PDM-Closed has no learned part, so nothing needs training. PDM-Open and PDM-Offset are small MLPs trained on the 177k-scenario split.

## Practical lens

**Where it fits a parking stack.** PDM-Closed is really a sampling-based planner with a tiny, structured sample set: 15 trajectories from a rule family, forward-simulated and scored. That is close to how sampling-based parking planners already work. For learned samplers, the lesson is about what to report: closed-loop success and planning time, not how well the network reproduces demonstrated trajectories. The simulate-then-score step also speaks to narrow-space parking planners: a path that is collision-free on paper may not be once the tracking controller's error is included.

**What would break on a real car.**

- **No centerline.** Parking lots and private site roads are semi-structured and often have no lane centerline, which is PDM's backbone. The closest equivalent is a parking-road graph like the one used for Rural Postman route planning (ITSC 2019).
- **No reversing.** IDM has no gear changes or multi-point turns, so PDM-Closed is not a parking planner.
- **Perfect perception.** nuPlan hides exactly the localization problems that AVM and SLAM work deals with. A constant-velocity forecast is also weak for pedestrians stepping out between parked cars.
- **Controller model.** The gain from simulation depends on having an accurate model of the car's own tracking controller and vehicle at low speed.

**What you could try in a week.** Build a PDM-Closed-style baseline for aisle driving in CARLA. Follow the parking-road route, generate IDM proposals at five speeds and three lateral offsets, simulate them through the car's own tracking controller, and score them. Compare it in closed loop with a sampling-based planner and an imitation-learning policy on success, collisions and comfort. If 15 rule-based proposals match the sampling-based planner in the aisle, you know where the hard part really is: the parking maneuver itself.

**Paper opportunity.** Replace PDM's hand-made proposals with samples from a learned trajectory distribution, keep the simulate-then-score step, and test in narrow, unstructured spaces where centerline proposals do not exist. Whether the open-loop accuracy of the learned distribution predicts closed-loop parking success is an open question that is easy to measure, and a negative answer would be as publishable as a positive one.

**What a 2026 reader should take from it.** Three habits. Judge any learned planner in closed loop, never by displacement error alone; the paper makes this point with a citation to UniAD, the other classic in this list that reports only open-loop numbers. Always include a strong rule-based baseline, tuned with the same care as the proposed method. And score candidate trajectories *after* passing them through the real controller and vehicle model.

## Key terms

- **Open-loop / closed-loop evaluation**: grading a forecast against a replayed log / letting the planner actually drive in simulation.
- **OLS, CLS-NR, CLS-R**: nuPlan's open-loop score and its closed-loop scores with non-reactive and reactive (IDM) traffic, each from 0 to 100.
- **Ego-forecasting**: predicting the ego vehicle's own future trajectory, usually by imitating the human driver.
- **IDM (Intelligent Driver Model)**: a classic car-following rule that sets acceleration from speed and the gap to the vehicle ahead.
- **Centerline**: the middle line of the lanes along the route; the one curve all PDM models are built on.
- **Proposal**: one candidate trajectory; PDM-Closed makes 15 and keeps the best.
- **Correction horizon C**: the time after which PDM-Hybrid is allowed to change the rule-based waypoints (2 s).
- **PDM-Closed / PDM-Open / PDM-Hybrid**: the rule-based planner, the centerline-only forecasting MLP, and their combination.
