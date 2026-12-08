> **TL;DR** PDM-C, the strongest rule-based planner on nuPlan, scores its candidate trajectories in an imagined future where every other car keeps a constant velocity. This paper swaps that for cars that follow the Intelligent Driver Model (IDM) and therefore react, and lets a small network (BehaviorNet) pick the IDM parameters from the last 2 s of the scene. The reactive closed-loop score (R-CLS) rises from 91.79 to 93.49 on Val-14 and from 75.18 to 78.87 on Test-14 Hard, for 17 ms of extra latency.

| At a glance | |
|---|---|
| **Task** | Closed-loop urban driving on nuPlan, where the other cars react to the ego vehicle |
| **Input → output** | Lane graph within 100 m + 2 s of agent and ego history → one set of five IDM parameters for the planner's internal simulation → the best-scoring ego trajectory |
| **Core idea** | Predict *how* the others drive (controller parameters), not *where* they will be (trajectories), so the imagined world reacts to each candidate plan |
| **Tested on** | nuPlan Val-14 and Test-14 Hard, plus a 560-scenario "mini val" set across 4 cities |
| **Headline result** | Test-14 Hard R-CLS 78.87, against 75.18 for PDM-C and 76.82 for PlanAgent |
| **Code** | The paper says "available on GitHub" and points to a project page, but no URL is printed in the PDF |

## Why this paper

Every planner that drives among moving cars has to answer one question before it can judge a candidate trajectory: *what will the others do in the next few seconds?* The cheapest answer is "they keep going exactly as they are now". That is what PDM-C does, and PDM-C is still the planner to beat on nuPlan.

The cheap answer is wrong in the cases that matter. A car that is about to brake behind a queue does not keep its speed. A car behind us does not plough into us when we pull out; it slows down. A planner that imagines the wrong future will pick the wrong plan, in both directions: sometimes too bold, sometimes frozen.

This paper makes the smallest possible fix. It keeps the rule-based planner, keeps hand-written scoring, and changes only the model of the other cars: from "constant velocity" to "a car-following controller with five numbers", where a network guesses the five numbers from what it just saw. It is a clean, short example of putting a small learned prior inside a classical planner, and the reader comes away knowing how PDM-C works, what IDM is, how to fit behaviour parameters from logs, and how much (and how little) the change buys.

## Before you read

- **Model-predictive control (MPC), the planner's loop.** At every time step: generate several candidate trajectories, simulate each one a few seconds ahead, score them, execute the first piece of the best one, then throw the rest away and repeat. The "simulate" step needs a model of everything that is not the ego car. In this paper, that model is what "world model" means. It is not a neural video generator.
- **The Intelligent Driver Model (IDM).** A classic car-following formula from traffic science (Treiber et al., 2000). Given my speed, the distance to the car ahead and its speed, it returns my acceleration. It has five knobs: the speed I want, the gap I keep at standstill, the time gap I keep while moving, how hard I accelerate and how hard I brake. Different knob settings give different "driver personalities".
- **nuPlan and its scores.** nuPlan is a planning benchmark built from real driving logs in Pittsburgh, Boston, Las Vegas and Singapore. It scores a planner in three ways. OLS compares the planned trajectory with the human one without driving it. **NR-CLS** (non-reactive closed-loop score) drives the plan while the other cars replay their recording. **R-CLS** (reactive closed-loop score) drives the plan while the other cars are simulated and react to the ego car. Both closed-loop scores run from 0 to 100 and combine progress, speed-limit and driving-direction compliance, time-to-collision and comfort. This paper cares most about R-CLS.
- **How nuPlan makes the others reactive.** In R-CLS each agent keeps the *path* it drove in the log but its *speed* along that path is controlled by IDM. The paper stresses that the simulator starts all agents with one fixed set of the five IDM parameters.
- **PDM-C (PDM-Closed).** The rule-based baseline from "Parting with misconceptions about learning-based vehicle motion planning" (Dauner et al.). It finds the lane centerline to the goal, creates candidate trajectories by running IDM for the ego car at several target speeds and lateral offsets, simulates each candidate against constant-velocity agents, scores them and drives the best. The paper notes that rule-based planners like this still beat learned planners on real data.

## The problem

PDM-C could plan perfectly if it had a perfect model of the other agents and infinitely many candidates. It has neither. Its internal model is what the paper calls **"world-on-rails"**: every agent moves at its current velocity for the whole rollout and reacts to nothing. The paper says this "may work well for short-horizon forecasting" but "fails to correctly simulate multi-agent interactions like lane changes and lane merges".

| Internal model of the others | How it works | Where it fails |
|---|---|---|
| Constant velocity ("world-on-rails", PDM-C) | Extrapolate each agent's current velocity | Agents never brake for a queue and never yield to the ego car, so candidates get the wrong score |
| A learned trajectory forecaster | A network predicts each agent's future positions | The forecast is fixed in advance, so it still does not react to the candidate being tested; the paper adds that running a state-of-the-art forecaster every step is "likely prohibitively slow" |
| IDM with one fixed parameter set | Agents follow their leader with default parameters | Reactive, but every driver in every city behaves the same |
| **This paper** | IDM whose parameters are predicted per scene | Still limited to what IDM can express (see Limitations) |

Why would one parameter set not be enough? The authors measured the gap between the ego vehicle and the car ahead of it in the nuPlan logs, city by city.

![Figure 1. Histograms of the gap to the lead car in the nuPlan logs, one panel per city (x-axis: distance in metres, 0 to 10; y-axis: fraction of drivers). Look at the left tails: Pittsburgh (top left) has almost nothing below about 5 m, while Boston (top right) has a thin tail reaching under 1 m. Singapore (bottom left) piles up near 10 m. (From the paper.)](fig1.jpg)

In Figure 1 the four distributions clearly differ. The paper's summary is that "Boston drivers are more aggressive (e.g. drive with lower average min-gap) than Pittsburgh drivers". It gives no averages; the shapes above are read off the plot. The conclusion the authors draw: a planner that imagines the same kind of driver everywhere is using the wrong world in at least some cities.

## Key idea

**Describe the other drivers by the parameters of their controller, and predict those parameters from what they just did.**

A trajectory forecast says "that car will be 12 m ahead in 2 s". A controller says "that car keeps a 1.5 s gap and brakes at up to 2 m/s²". The second description is only five numbers, yet it can be replayed against *any* candidate plan and gives a different future for each: if my plan cuts in front of the car, the controller makes it brake. The paper's wording is that each parameter set "unrolls a different world model", and that a library of parameter sets is an "ensemble of reactive world models".

**An analogy.** You land in a city you have never driven in and rent a car. You cannot predict where each car will be in five seconds. But within a minute of watching traffic you know the local style: people here leave half a car length, or people here leave three. From then on you judge every merge with that style in mind, and the same gap that is safe in one city is rude or dangerous in another. BehaviorNet is the "watch traffic for a moment" step (2 s, in fact), and the 16 parameter sets are the styles it can recognise.

| | PDM-C | AdaptiveDriver (this paper) |
|---|---|---|
| Model of other cars | Constant velocity | IDM car-following |
| Do they react to the ego plan? | No | Yes, to their leader |
| Same model everywhere? | Yes | No, one of K = 16 parameter sets chosen per scene |
| Learned parts | None | One classifier (BehaviorNet) |
| Proposals and scoring | PDM-C's | Unchanged from PDM-C |

![Figure 2. The same starting scene simulated with two different parameter sets (top vs. bottom in each column). Yellow is the ego car, gray are simulated agents, blue lines are lanes; "54/150" is the frame number. Left column: in the "BOS world" the gray cars queue almost bumper to bumper, in the "PIT world" they are spread out. Middle and right columns (frames 92 and 81): the agents end up in visibly different places under different parameters; the paper attributes this to the higher maximum acceleration of the LAS set compared with the default, and the higher maximum acceleration and min gap of the SIN set compared with PIT. (From the paper.)](fig2.jpg)

Figure 2 makes the point visually. Each column starts from an identical scene and stops at the same frame; only the five numbers differ. The futures are different enough that a merge that is free in one world is blocked in the other.

## How it works

Three steps happen offline (fit, cluster, train) and three happen at every planning step on the road (propose, simulate, score).

```flow
1. Fit IDM to the logs | Grid search over five IDM parameters so that simulated agents land where the recorded ones did (Eq. 1).
2. Cluster into behaviours | K-means over the per-log parameter sets gives K = 16 prototype driving styles.
3. Train BehaviorNet | A LaneGCN-style network classifies a scene (lane graph + 2 s of history) into one of the K styles.
4. Generate proposals | As in PDM-C: find the centerline, run ego IDM at several target speeds and lateral offsets.
5. Roll out a reactive world | Other agents follow IDM with the predicted parameters instead of constant velocity.
6. Score and drive | Rule compliance, progress and comfort; the best proposal is executed and the loop repeats.
```

![Figure 5. AdaptiveDriver's pipeline. Top row: map context, agent history and ego history go into BehaviorNet, which outputs IDM parameter sets Θ (max deceleration, max acceleration, target velocity, min gap, headway time). Bottom row, left to right: pick the centerline to the goal (orange nodes), generate ego proposals with IDM (three arrows), attach the predicted behaviour to the agents, simulate, score (the collision icon), and output one trajectory. Red is the ego car, blue are agents. (From the paper.)](fig3.jpg)

Figure 5 is the whole system. The bottom row is PDM-C; the only new arrow is the dashed one coming down from BehaviorNet into "Agent Behaviors".

### Step 1: Fit IDM to the logs

**What IDM computes.** The paper uses IDM without printing its formula. This is the standard form from the cited IDM paper:

```
a  =  a_max · [ 1 − (v / v₀)⁴ − (s* / s)² ]
s* =  s₀ + v·T + v·Δv / (2·√(a_max·b))
```

- `v` is the follower's speed, `s` the current gap to the car ahead, `Δv` the closing speed (my speed minus the leader's).
- `v₀` is the target velocity (θ0 in the paper), `s₀` the minimum gap (θ1), `T` the headway time (θ2), `a_max` the maximum acceleration (θ3) and `b` the maximum deceleration (θ4).
- `s*` is the gap the driver *wants* right now: the standstill gap, plus the distance covered in T seconds, plus an extra margin when closing in on the leader.

In words: accelerate at full strength on an empty road, ease off as the speed nears the target (the first subtracted term), and brake when the real gap `s` is smaller than the wanted gap `s*` (the second subtracted term).

**The paper's parameter sets.** Table I lists one fitted set per city, plus a default. It gives no units; m/s, m, s and m/s² are the natural reading.

| World model | Target vel. θ0 / Min gap θ1 / Headway θ2 | Max accel. θ3 / Max decel. θ4 |
|---|---|---|
| Default IDM | 10 / 1.0 / 1.5 | 1.0 / 2.0 |
| PIT | 10 / 2.0 / 0.5 | 1.5 / 3.0 |
| BOS | 10 / 1.0 / 1.5 | 2.0 / 3.5 |
| SIN | 10 / 2.5 / 1.5 | 2.0 / 1.0 |
| LAS | 10 / 1.0 / 0.5 | 1.5 / 0.5 |

**A numeric example** (our arithmetic with the standard formula above, using the paper's parameters). A car follows another at v = 8 m/s, both at the same speed (Δv = 0), with a gap of s = 10 m. The speed term is (8/10)⁴ = 0.41 in all cases.

| World | Wanted gap s* | Acceleration |
|---|---|---|
| Default | 1.0 + 8 × 1.5 = 13 m | 1.0 × (1 − 0.41 − 1.69) = −1.10 m/s², drops back |
| BOS | 1.0 + 8 × 1.5 = 13 m | 2.0 × (1 − 0.41 − 1.69) = −2.20 m/s², drops back faster |
| PIT | 2.0 + 8 × 0.5 = 6 m | 1.5 × (1 − 0.41 − 0.36) = +0.35 m/s², closes in |
| LAS | 1.0 + 8 × 0.5 = 5 m | 1.5 × (1 − 0.41 − 0.25) = +0.51 m/s², closes in |

Same scene, same instant, and the follower either falls back or closes in depending on five numbers. That is the whole reason the parameters matter to a planner.

**How the parameters are fitted (Eq. 1).**

```
θ_TARGET = argmin over θ of  ‖ X_SIM(θ) − X_LOG ‖²
```

`X_LOG` holds the recorded positions of all agents in a log. `X_SIM(θ)` holds the positions of the same agents when they are re-simulated with IDM parameters θ. During this fit the ego car simply replays its own recording. In words: try a parameter set, re-run the scene, measure how far the simulated cars end up from where the real cars were, and keep the set with the smallest squared distance.

The search is a plain **grid search** over θ = {θ0, …, θ4}. The paper does not list the grid; every value in Table I is a multiple of 0.5, which suggests a 0.5 step (our observation).

A two-line example. Toy numbers for illustration, not from the paper. A recorded follower is 38.0 m down the road after 5 s. Simulated with set A it reaches 35.0 m (squared error 9.0); with set B it reaches 37.5 m (squared error 0.25). Set B explains this driver better, so B is the target.

Eq. 1 can be minimised at three levels: over one agent, over one log, or over all logs of a city. Table I is the city level. The paper reads three things from it:

- BOS and LAS have a smaller minimum gap (1.0) than PIT (2.0) and SIN (2.5), which it says "better tracks" Figure 1.
- The default world accelerates and brakes more gently (1.0 / 2.0) than PIT (1.5 / 3.0) and BOS (2.0 / 3.5).
- By maximum acceleration and deceleration, BOS is the most aggressive and LAS the least.

One caution, which is our reading and not in the paper. "Tailgating" in the paper's text refers to the standstill gap θ1 only. The headway time θ2 points the other way for Pittsburgh: at any speed above 1 m/s the wanted gap of the PIT set (2.0 + 0.5·v) is *smaller* than that of the BOS set (1.0 + 1.5·v), as the table above shows at 8 m/s (6 m vs 13 m). Note also that the BOS set has exactly the default gap parameters and differs from the default only in acceleration and braking.

### Step 2: Cluster into behaviours

A city is too coarse. In the paper's example, "Boston drivers may tailgate within the city but drive more cautiously on highways". So Eq. 1 is minimised again, this time **separately for each training log**, giving one parameter set per log.

![Figure 4, panels (a) and (b). Each small dot is the fitted IDM parameter set of one log, projected to 2D with t-SNE. (a) Dots coloured by city; the four large dots are the per-city sets of Table I. The cities overlap heavily in the middle. (b) The same dots coloured by K-means cluster; large dots are cluster centres. Clusters cut across the city colours of panel (a). (From the paper.)](fig4.jpg)

Panel (a) of Figure 4 shows why the city label is a weak predictor: Boston, Pittsburgh and Singapore logs sit on top of each other, and the four big city dots are close together compared with the spread of the individual logs. So the authors drop the city label and group the per-log parameter sets by **K-means** into K clusters (panel (b)). Each cluster centre is one prototype behaviour.

K is tuned to maximise R-CLS on the nuPlan training set. The best value is **K = 16**, which the paper points out is "far more than the number of distinct cities (4)".

![Figure 4, panel (c). Gap-to-leader histograms for the logs in two of the clusters. Left ("aggressive", dark blue cluster): much of the mass sits at small gaps, with a spike near 4.5 m. Right ("passive", pink cluster): the mass rises steadily towards 10 m. (From the paper.)](fig5.jpg)

Do the clusters mean anything? Panel (c) compares the real gap statistics of two clusters. One has a visibly smaller typical gap than the other, so the paper labels them "aggressive" and "passive" and concludes that clusters "loosely" correspond to prototypical driving styles. The names are the authors'; the other 14 clusters are not characterised.

### Step 3: Train BehaviorNet

BehaviorNet answers, at run time, "which of the K styles does this scene look like?"

![Figure 3. BehaviorNet. Left: the inputs, past trajectories of the agents and the lane map. Middle: a 1D CNN with a feature pyramid (FPN) turns each trajectory into an agent feature; a graph convolutional network (GCN) turns the lane graph into map features. Right: LaneGCN's agent-map fusion mixes the two, and an MLP head outputs the IDM parameter sets Θ. (From the paper.)](fig6.jpg)

- **Input.** A vectorised road graph (lane centerlines as nodes, with their connections) within a radius R = 100 m of the ego car, and 2 s of trajectory history for all nearby agents.
- **Network.** It follows LaneGCN, a well-known motion-forecasting network. As Figure 3 shows, past trajectories go through a 1D CNN with a feature pyramid, the lane graph goes through graph convolutions, and LaneGCN's fusion blocks let agents and lanes exchange information. A final fully connected layer makes the prediction. The paper describes it as "several multi-scale graph convolution and attention modules followed by a fully connected layer". Layer sizes are not given.
- **Training settings.** 10 epochs, Adam, learning rate 5e−5. That is all the paper states.

**Output and loss.** Regressing five real numbers directly would be the obvious choice. The authors instead "reframe the problem as a simpler discrete classification task": the target is the index of the cluster that the log's fitted parameters fall into, and the network is trained with a K-way softmax loss, i.e. cross-entropy:

```
L = − log p(k*)        k* = the cluster of this log's fitted parameters
```

`p(k*)` is the probability the network assigns to the correct cluster. If it gives the correct cluster 0.6, the loss is 0.51; at 0.9 it is 0.11. A confident wrong answer is punished heavily. At run time the predicted cluster's centre is the parameter set handed to the planner.

There are two variants. **Log-BehaviorNet** is the one just described (16 clusters). **City-BehaviorNet** is its counterpart built on the per-city parameters of Table I. The paper does not spell out its output; our reading is a 4-way choice among the city sets.

Two things the paper leaves open: whether the prediction is refreshed at every planning step or made once per scenario, and whether one parameter set is used for all agents in the scene. Figure 5 draws a separate Θ for each agent, but the text says the model "adapts to each log" and lists "agent-specific behavior models" as future work, so our reading is one set per scene.

### Step 4: Generate proposals

This step is PDM-C's and is unchanged. A search over the lane graph finds the centerline that leads to the goal. Proposals are then made by running an IDM policy for the *ego* car along that centerline at different target speeds and different lateral offsets from it. (As we recall the PDM-C paper, that is five speeds × three offsets = 15 proposals; this paper does not restate the numbers.) Each proposal is a full spatio-temporal trajectory: where the ego car is at each future time.

### Step 5: Roll out a reactive world

Each proposal is now tested in an imagined future. This is the one place where AdaptiveDriver differs from PDM-C. In the paper's words, it "adds an IDM controller on top of PDM-C's constant velocity world model rollouts".

So the other agents no longer slide along at their current velocity. At each simulated instant each agent looks at the car ahead of it, applies the IDM formula of Step 1 with the parameter set BehaviorNet chose, and updates its speed. An agent whose leader stops will stop. This costs almost nothing: a few arithmetic operations per agent per step, no network inside the rollout.

Why not a full learned forecaster here? Because the rollout runs for every proposal at every planning step. The paper argues that a rule-based rollout keeps latency low, and that the controller captures "nuanced behaviors that may be difficult to learn like speeding up when merging".

### Step 6: Score and drive

Each rolled-out proposal gets a score from hand-written terms: traffic-rule compliance (Figure 5 draws it as a collision check), progress toward the goal, and ego comfort. The proposal with the highest score is executed. At the next time step the whole loop of Steps 4–6 runs again with fresh observations.

Nothing in the scoring changed. The proposals are the same and the judge is the same; only the imagined behaviour of the other cars is different, and that alone changes which proposal wins.

## Worked example

**Part 1. The gap that is not there.** Toy numbers for illustration, not from the paper. Positions are metres along the lane; cars are 4.5 m long.

The ego car is parked at the curb and wants to pull out. Car B is passing in the lane at 6 m/s; call its front bumper position 0 m. A queue is standing ahead: the rear bumper of the last car, A, is at 15 m. One of the ego proposals puts the ego car's nose into the lane at the 10 m mark at t = 3 s. Is that spot free at t = 3 s?

| Time | B in the constant-velocity world | B in the IDM world (default parameters) |
|---|---|---|
| 0 s | front at 0 m, 6 m/s | front at 0 m, 6 m/s |
| 1 s | 6 m | 5.2 m, slowed to 4.6 m/s |
| 2 s | 12 m | 9.0 m, 3.1 m/s |
| 3 s | 18 m: body covers 13.5–18 m | 11.4 m, 1.9 m/s: body covers 6.9–11.4 m |
| 4 s | 24 m | 12.8 m, 1.0 m/s, settling behind A |

- **Constant-velocity world.** At 3 s car B is at 18 m, so the 10 m mark is 3.5 m behind its rear bumper. The proposal is scored as collision-free. Notice that this world has already driven B *through* car A, which stands at 15 m: a future that cannot happen.
- **IDM world.** B wants a gap of s* = 1.0 + 6 × 1.5 + 6 × 6 / (2 × √(1.0 × 2.0)) ≈ 22.7 m to the standing car but has only 15 m, so it brakes from the first instant. At 3 s its body covers 6.9–11.4 m, which includes the 10 m mark. The proposal is scored as a collision and a slower proposal, one that enters behind B, wins.

The opposite error also exists. A car approaching from behind at constant velocity will, in the imagined world, drive straight into any proposal that merges in front of it, so the planner waits for a gap that a real (or IDM-simulated) driver would have opened by easing off.

**Part 2. A real scenario from the paper.** Figure 6 (left half) shows exactly the first situation: the ego car starts from a parked position beside the road.

![Figure 6, left half. One nuPlan scenario (15 s, 150 frames at 10 Hz), PDM-C on the left and AdaptiveDriver on the right. Top row, frame 34: the dashed outlines are where each car is heading; PDM-C's ego car (yellow) and the gray car next to it are about to overlap (red box). Bottom row, frame 40: under PDM-C the gray car is gone, because nuPlan removes vehicles that collide; under AdaptiveDriver all cars are still there and the ego car is merging. (From the paper.)](fig7.jpg)

| Frame (time) | PDM-C | AdaptiveDriver |
|---|---|---|
| 34 / 150 (3.4 s) | Pulling out; its predicted position overlaps the predicted position of the gray car alongside | "Approaches slowly": the ego car is further back and holding |
| 40 / 150 (4.0 s) | "Collided and agent removed": the gray car has disappeared from the simulation | "Merges safely": no collision, and every car is still in the simulation |

The paper's own description is short: AdaptiveDriver "initially slows down to avoid a collision before smoothly entering the road, while PDM-C collides". It does not say what the agent did that PDM-C failed to foresee. Our reading, in line with Part 1, is that the lane traffic was slower than a constant-velocity extrapolation predicted, so the space PDM-C planned to move into was still occupied.

## Results

**Setup.** nuPlan defines 73 scenario types and the official benchmark evaluates 14 of them. The main comparison uses the Val-14 and Test-14 Hard splits. All ablations use a "mini val" set the authors built by sampling 10 scenarios from each of the 14 types in each of the 4 cities (560 logs). Scores are NR-CLS and R-CLS, 0 to 100, higher is better. The table caption says the numbers of prior work are reproduced from the PlanTF paper.

**Main benchmark (Table II)**

| Planner | Val-14 (NR-CLS / R-CLS) | Test-14 Hard (NR-CLS / R-CLS) |
|---|---|---|
| Log Replay (the human recording) | 94.03 / 75.86 | 85.96 / 68.80 |
| IDM | 70.39 / 72.42 | 56.16 / 62.26 |
| PDM-C | 92.51 / 91.79 | 65.07 / 75.18 |
| RasterModel | 69.66 / 67.54 | 49.47 / 52.16 |
| UrbanDriver | 63.27 / 61.02 | 51.54 / 49.07 |
| GC-PGP | 55.99 / 51.39 | 43.22 / 39.63 |
| PDM-O | 52.80 / 57.23 | 33.51 / 35.83 |
| GameFormer | 80.80 / 79.31 | 66.59 / 68.83 |
| PlanTF | 84.83 / 76.78 | 72.68 / 61.70 |
| DTPP | 89.64 / 89.78 | 59.44 / 62.94 |
| LLM-Assist (UNC) | 90.11 / 90.32 | not reported |
| LLM-Assist (PAR) | 93.05 / 92.20 | not reported |
| PlanAgent | 93.26 / 92.75 | 72.51 / 76.82 |
| AdaptiveDriver + City-BehaviorNet | 92.97 / 93.28 | 70.11 / 78.02 |
| **AdaptiveDriver + Log-BehaviorNet** | 93.15 / **93.49** | **73.25** / **78.87** |

**Per city, on the mini val set (Table III)**

| City | PDM-C (NR / R) | City-BehaviorNet (NR / R) | Log-BehaviorNet (NR / R) |
|---|---|---|---|
| PIT | 92.94 / 90.59 | 91.48 / 91.94 | 92.39 / 92.42 |
| BOS | 95.56 / 94.45 | 96.32 / 96.21 | 96.39 / 96.44 |
| SIN | 93.49 / 94.15 | 95.31 / 95.29 | 95.22 / 95.30 |
| LAS | 95.95 / 95.21 | 96.75 / 97.08 | 96.61 / 97.25 |

**Predicted vs. oracle parameters, mini val, all cities (Table IV).** "Oracle" means the rollout uses the parameters fitted by Eq. 1 to that very log (or its city), instead of BehaviorNet's prediction.

| World model parameters | NR-CLS | R-CLS |
|---|---|---|
| City-Oracle | 95.10 | 95.20 |
| City-BehaviorNet | 94.97 (−0.13) | 95.13 (−0.07) |
| Log-Oracle | 95.29 | 95.47 |
| Log-BehaviorNet | 95.15 (−0.14) | 95.35 (−0.12) |

**Unseen city (Table V).** Log-BehaviorNet is trained on three cities and tested on the fourth, compared with training on all four.

| Test city | Trained without it (NR / R) | Trained on all (NR / R) |
|---|---|---|
| LAS | 96.55 / 97.21 | 96.61 / 97.25 |
| SIN | 95.05 / 95.12 | 95.22 / 95.20 |
| PIT | 91.60 / 92.02 | 92.39 / 92.42 |
| BOS | 96.22 / 96.23 | 96.39 / 96.44 |

**Latency (Table VI)**, one RTX 3090, batch size 1: PDM-C 232 ms, AdaptiveDriver with Log-BehaviorNet 249 ms.

How to read these numbers:

- **The gain over PDM-C in the reactive setting is consistent but modest.** R-CLS improves by 1.70 on Val-14 (91.79 → 93.49) and 3.69 on Test-14 Hard (75.18 → 78.87). The abstract's "2%" is the margin over the best previous planner, PlanAgent (76.82 → 78.87).
- **It is not the best everywhere.** On Val-14 NR-CLS, PlanAgent (93.26) is slightly ahead of AdaptiveDriver (93.15).
- **Log Replay is a useful sanity check.** The human recording scores 94.03 without reactive agents but only 75.86 with them. Once the other cars react, they no longer match the recording, so a replayed human looks like a bad driver (our reading). R-CLS measures how well you drive among IDM agents.
- **Per city, R-CLS improves in all four; NR-CLS does not.** In Pittsburgh both variants score *below* PDM-C on NR-CLS (91.48 and 92.39 vs 92.94). The paper says so: reactive world models "do not consistently improve" non-reactive performance. That makes sense: in NR-CLS the other cars replay their log and do not react, so a reactive model of them is the wrong model.
- **City vs. log clusters is a small step.** Log-BehaviorNet beats City-BehaviorNet by 0.21 R-CLS on Val-14 and 0.85 on Test-14 Hard. Most of the gain over PDM-C is already there with four city sets.
- **The network is not the bottleneck.** BehaviorNet is within 0.07–0.14 of the oracle. The flip side: even perfect parameters only reach 95.47 R-CLS on mini val, where PDM-C averages 93.60 (our average of Table III). The ceiling of "better IDM parameters" is about 1.9 points here.
- **Holding out a city costs little**: at most 0.79 NR-CLS and 0.40 R-CLS (both in Pittsburgh).
- **Two small inconsistencies in the paper.** (1) The text says per-city R-CLS improves "up to 1.74%", but the per-city gains in Table III are 1.15–2.04 for Log-BehaviorNet; 1.74 is close to the four-city *average* gain (95.35 − 93.60 = 1.75). (2) Table V lists the all-city Singapore R-CLS as 95.20, while Table III gives 95.30 for the same model and city.

![Figure 6, right half. A second scenario. Top row, frame 66: a small agent (the dark square) is about to cross in front of the ego car at a junction; under PDM-C the predicted positions (dashed) overlap (red box). Bottom row, frame 77: PDM-C has collided and the agent is no longer shown; AdaptiveDriver has driven past the agent, which is still there behind the ego car. (From the paper.)](fig8.jpg)

Figure 6 (right half) is the opposite failure from the worked example. Here, according to the caption, "PDM-C drives slowly and collides, whereas our planner safely navigates forward". Being too slow is also unsafe when someone is about to cross your path.

## Limitations

What the authors say:

- **IDM's flaws are inherited.** IDM can be too conservative, for example when it "mistakes a parked vehicle for a lead vehicle and stops", and too aggressive at high speed on a curve.
- **Only the lead vehicle matters to an IDM agent**, which limits multi-agent reasoning.
- **No lateral behaviour.** Simulated agents cannot change lanes or merge away from their reference path. The authors suggest richer controllers or a learned forecaster such as MTR++ or QCNet as next steps.
- **It may not get much better with more data**, because the model class is five numbers.
- **The fitting objective is crude**; they suggest objectives that match distributions instead of positions.

What we notice:

- **The key ablation is missing.** There is no row for "IDM rollouts with the default parameters". Without it, we cannot tell how much of the gain comes from making the world *reactive* and how much from making it *adaptive*, which is the paper's title claim. The small City-vs-Log gap and the 1.9-point oracle ceiling suggest reactivity does most of the work (our reading).
- **The planner's world model and the benchmark's simulator are the same model class.** nuPlan's reactive agents are IDM agents. A planner that imagines IDM agents is, in part, learning the simulator. The paper does not test against agents driven by anything else, and there is no real-vehicle test.
- **One parameter set per scene.** An aggressive car and a timid car in the same scene get the same five numbers.
- **K = 16 is reported without a curve**, and K was tuned on the training set's R-CLS.
- **Pedestrians and cyclists** are not discussed; IDM is a car-following model.
- **Latency is about a quarter of a second** per planning step on a desktop GPU. The paper reports only the 17 ms difference as the cost of its method; the 232 ms base is PDM-C's.
- **Missing details.** The search grid, the network sizes, the training set size for BehaviorNet, and how often the prediction is refreshed are not given.

## Questions you might have

**Q. Why predict controller parameters instead of trajectories, like every forecasting paper does?**
A predicted trajectory is a fixed recording: it cannot respond to the candidate plan being tested, so every proposal is scored against the same future. A controller is a rule, so the same five numbers produce a different future for each proposal. The paper also argues that the controller captures behaviours that are hard to learn, such as speeding up when merging, and that it is cheap, whereas running a state-of-the-art forecaster inside every rollout would be "likely prohibitively slow".

**Q. How much of the improvement comes from "reactive" and how much from "adaptive"?**
The paper does not separate them: there is no result for a reactive world with fixed default parameters. What we can see is that going from four city sets to 16 learned clusters adds 0.21 R-CLS on Val-14 and 0.85 on Test-14 Hard, and that perfect per-log parameters would add only about 0.1 more. Our reading is that the step from constant velocity to any reasonable IDM is the large one.

**Q. nuPlan's reactive agents are themselves IDM. Is the planner just learning the simulator?**
Partly, and the paper does not hide the set-up: it states that nuPlan's agents run closed-loop logic with one fixed parameter set. The parameters AdaptiveDriver uses are fitted to *recorded human* trajectories, not to the simulator's agents. Still, the model class matches the benchmark exactly, and the mixed NR-CLS results show the benefit depends on the test agents being reactive. How it would do against non-IDM agents is not tested.

**Q. Why classify into 16 clusters rather than regress the five numbers?**
The paper only says classification is "a simpler" task. It has a second benefit (our reading): every output is a parameter set that was actually fitted to real logs, so the network cannot output a strange in-between combination. K was chosen by R-CLS on the training set, and the best K being 16 rather than 4 is the paper's evidence that behaviour varies within a city more than between cities.

**Q. If city-agnostic clusters are better, why does the title story start with cities?**
The city comparison (Figure 1, Table I) is the motivation: it shows that one global parameter set is wrong somewhere. Figure 4 then shows that the city label is itself a rough proxy, because per-log parameters from different cities overlap. The practical advantage of clusters is in Table V: a model that never saw a city still works there, which a per-city lookup table cannot do.

**Q. What would I need to reproduce this?**
The nuPlan devkit and data, the PDM-C code base (the authors build on both), a LaneGCN-style network, and a grid search that re-simulates each training log with each candidate parameter set. Training is light: 10 epochs with Adam at 5e−5. The heavy part is the offline grid search over all logs, whose cost the paper does not report.

## Practical lens

**Where it fits a parking stack.** Any planner that checks candidate trajectories against moving obstacles needs a model of those obstacles, and constant velocity is the usual default. This paper's recipe is to keep the planner and learn only a small prior that feeds it, which is the same philosophy as learned-sampling parking planners such as LA3T\* (T-ASE 2025). There the learned prior says *where to sample*; here it says *how the others will respond*. The two are complementary: a sampling-based planner on an urban road could score its samples against IDM-driven agents instead of straight-line extrapolations. LA3T\*'s idea of trusting the network in proportion to its confidence also carries over directly: BehaviorNet outputs a softmax over 16 styles, so a low-confidence prediction could fall back to the default set. The paper does not do this.

**What would break on a real car.**

- **Parking lots have no car-following.** IDM needs a path for each agent and a leader on that path. A car reversing out of a slot, a pedestrian between pillars, or two cars facing each other in an aisle are not IDM situations. This method is for on-road driving, not for AVP as it stands.
- **It needs a lane graph and tracked agents with 2 s of history.** In a GNSS-denied garage with partial occlusion by pillars, a clean 2 s track of every nearby car is optimistic.
- **Compute.** 249 ms per step on an RTX 3090 is far from a real-time loop on an onboard computer, though almost all of that is PDM-C, not the new part.
- **Driving style.** The 16 clusters come from four cities in the US and Singapore. Whether they cover Korean urban traffic is unknown; the held-out-city result is encouraging but is not that test.

**What you could try in a week.** Skip the network and test the premise on real logs. Take recorded drives with tracked lead vehicles, fit IDM parameters per log with the grid search of Eq. 1, and compare the 2–4 s position error of (a) constant velocity, (b) IDM with the default set, (c) IDM with the fitted set. That is exactly the ablation this paper omits, and Table IV says the per-log oracle is the ceiling, so if (c) is not clearly better than (a) on real data there is no reason to train anything.

**Paper opportunity.** A controller-parameter world model for parking lots. Replace IDM with a small parametric model of aisle interactions (does the other car yield at the aisle entrance, how much clearance does it leave when passing, how long does it wait for a car backing out), fit its parameters to logs the way Eq. 1 does, predict them from a short history, and use it inside a sampling-based parking planner's time-indexed collision check. Nobody in this paper's line of work touches low-speed, lane-free interaction, and it sits directly on top of narrow-space parking planners.

## Key terms

- **Model-predictive control (MPC)**: plan by proposing trajectories, simulating them a short time ahead, executing the start of the best one, and repeating every step.
- **World model (in this paper)**: the planner's internal simulator of how other agents will move during a rollout.
- **World-on-rails**: a world model in which other agents move at constant velocity and do not react.
- **Intelligent Driver Model (IDM)**: a car-following rule that outputs acceleration from own speed, gap and closing speed, with five parameters.
- **Min gap / headway time**: the distance a driver keeps at standstill / the time gap a driver keeps while moving.
- **nuPlan NR-CLS / R-CLS**: closed-loop driving scores (0–100) with other agents replaying their log / reacting through IDM.
- **PDM-C**: the rule-based nuPlan planner this paper extends: IDM proposals, constant-velocity rollouts, rule-based scoring.
- **BehaviorNet**: the LaneGCN-style classifier that maps map + 2 s of history to one of K IDM parameter sets.
- **Oracle parameters**: the parameters obtained by fitting Eq. 1 to the test log itself; the upper bound for BehaviorNet.
