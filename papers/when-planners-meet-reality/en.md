> **TL;DR** nuPlan's "reactive" closed-loop benchmark moves the other cars with IDM, a rule that only watches the car directly ahead. The authors swap in SMART, a learned traffic model, and re-run 14 planners. Almost every score drops (imitation-learned planners lose 5.17 points on average on Val14), the ranking changes, and the RL-trained planner CaRL comes out on top. In dense edge cases learned planners collapse abruptly, while rule-based ones degrade gracefully.

| At a glance | |
|---|---|
| **Task** | Re-evaluate driving planners in nuPlan closed-loop simulation with more realistic background traffic |
| **Input → output** | 14 published planners with their released checkpoints, the nuPlan scenarios, and a learned traffic model → a new score (CLS-SR) next to the old IDM-based one (CLS-R) |
| **Core idea** | Change nothing except who drives the other cars: the IDM rule is replaced by the learned SMART model, and the score difference is reported |
| **Tested on** | nuPlan Val14 (1,090 scenarios), Test14-hard (280), interPlan lane change (30) |
| **Headline result** | 12 of 13 planners lose points on Val14 (none gains); CaRL becomes first with 90, and leads Test14-hard by 8 points |
| **Code** | SMART agents for nuPlan released at github.com/shgd95/InteractiveClosedLoop |

## Why this paper

A benchmark is only as honest as the other road users in it.

When a parking planner is tested in simulation, the "other car" in the aisle is usually a script. It drives along its path, stops if something is in front of it, and never does anything on its own. A planner that scores well against such a car has shown that it can handle a polite robot. It has not shown that it can handle a driver who suddenly backs out of a slot.

This paper measures that effect on the biggest public planning benchmark. It asks how much a passive background flatters the planner, and whether it changes which method looks best. The answer is useful for any team that evaluates in simulation before putting a planner on a real car.

## Before you read

- **nuPlan closed-loop simulation.** nuPlan starts each scenario from a real recorded scene and then lets the planner drive the ego car for 15 s at 10 Hz. It is an object-level simulator: the planner gets the map and the boxes of other agents directly, with no camera images. The score (0–100) combines progress, time-to-collision and comfort, and is multiplied by zero after an at-fault collision or after leaving the drivable area.
- **Traffic agent model.** The piece of the simulator that decides how the *other* cars move. If it replays the log, the others ignore the ego ("non-reactive"). If it computes their motion from the current scene, they respond to the ego ("reactive").
- **Intelligent Driver Model (IDM).** A car-following rule. It sets a car's acceleration from its own speed and the gap to the vehicle ahead in the same lane. It only controls speed along the lane, and knows nothing about lane changes or cars in the next lane.
- **Imitation learning (IL) vs reinforcement learning (RL) planners.** An IL planner is fitted to human demonstrations. It never sees the results of its own actions during training, so small errors can carry it into states it has not seen (covariate shift). An RL planner is trained by driving in the simulator and collecting reward, so it does see those results.
- **Next-token prediction.** Language models predict the next word piece from the previous ones. The same idea works for traffic if you cut motion into a fixed vocabulary of short movement pieces ("tokens") and predict each agent's next piece.

## The problem

![Figure 2. Two ways to evaluate a planner. Top: open-loop. The planner sees a real observation and its planned trajectory is compared with the driving log. Bottom: closed-loop. The plan is executed (Ego Update), a traffic agent model moves everyone else (Agents Update), and the result becomes the next observation. Driving metrics judge the whole rollout. (From the paper.)](fig1.jpg)

There are three common ways to score a planner, and each trusts something it should not. Figure 2 shows the first and the last two side by side.

| Evaluation | What the other cars do | Where it fails |
|---|---|---|
| Open-loop | Nothing is simulated. The plan is compared with the human log. | Does not correlate with real driving quality. |
| Closed-loop, non-reactive | Replay the log, whatever the ego does. | If the ego slows down, the car behind drives into it. |
| Closed-loop, IDM-reactive (nuPlan's default) | Follow their lane and keep a gap to the vehicle ahead. | The others are passive and half blind. |

The third row is the subject of this paper. IDM agents have three specific blind spots.

- They do not perceive vehicles in adjacent lanes, so they ignore a lane-change attempt.
- When the ego merges anyway, they notice it late and brake too hard.
- They never change lanes or make any maneuver of their own.

**Why IDM behaves like this.** The paper cites the IDM but does not print its formula. The standard form (background, from Treiber et al.) explains all three blind spots at once:

```
a  = a_max · [ 1 − (v / v0)⁴ − (s* / s)² ]
s* = s0 + v·T + v·Δv / (2·√(a_max · b))
```

`a` is the acceleration the agent applies. `v` is its own speed and `v0` the speed it would like to drive. `s` is the gap to the vehicle ahead in its own lane, and `Δv` is how fast that gap is closing. `s*` is the gap the agent would like to have: a standstill distance `s0`, plus a time headway `T`, plus a braking term with comfortable deceleration `b`. In words: speed up toward the desired speed, and slow down as the real gap shrinks below the desired one.

Look at what the formula takes as input: own speed, and one vehicle ahead in the same lane. A car alongside does not appear anywhere. Toy numbers for illustration, not from the paper: v = 10 m/s, v0 = 15 m/s, s0 = 2 m, T = 1.5 s, a_max = 1 m/s², b = 2 m/s², same speed as the leader.

- Desired gap: s* = 2 + 10 · 1.5 = 17 m.
- Leader 34 m ahead: a = 1 − 0.20 − (17/34)² = +0.55 m/s². The agent accelerates gently, even if the ego is half a meter away in the next lane with its indicator on.
- The ego then cuts in 8.5 m ahead: a = 1 − 0.20 − (17/8.5)² = −3.2 m/s². Hard braking, from one simulation step to the next.

That is "ignore, then overreact". The consequences go in two directions. A planner can exploit the passivity and look better than it is. And real interaction skills, such as negotiating a gap, are never tested at all.

![Figure 1. Same start, different world. Top: with IDM agents the blue cars drive on as if the red ego car were not moving into their lane. Bottom: a SMART agent reacts and moves over to the other lane. The checklist in the middle says what each background can test. (From the paper.)](fig2.jpg)

## Key idea

Keep nuPlan, its scenarios and its metrics. Replace only the traffic agent model with a learned one, re-run everything, and report the difference.

The learned model is **SMART**, chosen for its strong results in the Waymo 2024 Sim Agents Challenge and its fast inference. The score obtained with it is called **CLS-SR** (SMART-reactive closed-loop score). It sits next to nuPlan's existing CLS-NR (non-reactive) and CLS-R (IDM-reactive), and it is computed from exactly the same metrics.

**An analogy.** Imagine practicing lane changes on a training course where every other car runs on rails. Those cars never cut you off, so you look like a safe driver. They also never open a gap for you, so every attempt to merge looks worse than it would be on a real road. Put human drivers on the course, and both things change at once: your easy-driving score falls, and your merging score may rise.

| | IDM agents | SMART agents |
|---|---|---|
| Where the behavior comes from | A hand-written formula | Learned from real traffic logs |
| What an agent looks at | The lead vehicle in its own lane | All nearby traffic and the map |
| Own maneuvers | None | Lane changes, turns, U-turns, stopping at the roadside |
| Error against real logs over 8 s (nuPlan Val14) | 9.60 m | 0.75 m |

## How it works

```flow
1. Convert the data | nuPlan agents and maps are preprocessed into the token format SMART expects.
2. Train SMART | The 7M-parameter model learns next-token prediction on 150,000 nuPlan scenarios.
3. Plug it into nuPlan | Every 0.5 s SMART picks each agent's next motion token; nuPlan executes it.
4. Re-run the planners | 14 planners on Val14, Test14-hard and interPlan, with IDM agents and with SMART agents.
5. Compare | CLS-SR minus CLS-R, per planner, per metric and per scenario type.
```

The paper has no new equations. The method is an integration and a measurement, so the detail lies in how the pieces are connected.

### Step 1: Convert the data

SMART was published for the Waymo Open Motion Dataset. The authors write a preprocessing step that turns nuPlan agents and maps into the same input format, so the model itself needs no change.

SMART does not work with continuous coordinates. It turns the vectorized scene into discrete tokens:

- **1024 road tokens** describe pieces of the map.
- **1024 motion tokens** describe pieces of agent movement. Each one stands for what an agent does in 0.5 s, so the token rate is 2 Hz.

A logged trajectory becomes a token sequence by matching, at every 0.5 s step, the vocabulary entry closest to what the vehicle really did. The 8 s of future used in training are 16 tokens, and the 1 s of history is 2 (our arithmetic).

**Noise during tokenization.** One trick matters for closed-loop use. While matching, the best token is swapped for a random one of the 6 nearest tokens (the paper does not say how often), and matching continues from that slightly wrong state. The training data then contains small mistakes followed by the logged driver's way back. Without this the model would only ever see perfect histories, and in simulation its own small errors would pile up (compounding error).

### Step 2: Train SMART

SMART is a decoder-only Transformer, the same kind of network as a language model. Given the road tokens and all agents' motion tokens so far, it outputs for every agent a probability for each of the 1024 possible next tokens.

Training uses teacher forcing: the model is always fed the true (noised) history and asked for the next token. The loss is cross-entropy,

```
loss = − log p(correct next token)
```

In words: the loss is small when the model puts high probability on the token the real driver produced. If the model gives the right token probability 0.9 the loss is 0.105; with 0.5 it is 0.69; with 0.01 it is 4.6.

The settings from the paper:

| Item | Value |
|---|---|
| Model | The small SMART, 7M learnable parameters, architecture unchanged |
| Context and target | 1 s of history, 8 s of ground-truth future |
| Training data | nuPlan train 150k split: 150,000 scenarios across all scenario types |
| Schedule | 8 epochs, mini-batch size 4 |
| Compute | Four days on a single NVIDIA H200 GPU (as printed) |
| Checkpoint choice | By token accuracy on a separate validation set |

The authors say they also trained on varying amounts of nuPlan and Waymo data before settling on this checkpoint. They do not report those comparisons.

### Step 3: Plug it into nuPlan

nuPlan steps at 10 Hz and SMART thinks at 2 Hz, so the two are interleaved in a receding-horizon way:

1. Every 0.5 s, re-encode the current scene, including the last 1 s of history.
2. Run a single decoding step to get each agent's next token.
3. Take the most probable token. This makes every run deterministic.
4. Upsample the token to a 10 Hz trajectory with SMART's own procedure and let nuPlan's tracker execute it for the next 0.5 s.

Why one step at a time, instead of rolling out all 8 s at once? Two reasons from the paper. The computation per step stays bounded. And the agents always decide on the basis of what the ego really did up to half a second ago, which is the whole point of a reactive background.

Why the most probable token, instead of sampling? So that two planners are compared on exactly the same behavior model, and a run can be repeated. The price is that each scenario has only one future.

The result is packaged as a drop-in background: you select SMART in the simulator configuration exactly as you would select IDM.

### Step 4: Re-run the planners

**The score.** nuPlan's closed-loop score for one scenario has two layers, described in the paper in words:

```
scenario score = (hard multipliers) × (weighted average of soft metrics)
benchmark score = average of scenario scores, scaled to 0–100
```

The soft metrics are progress along the route, time-to-collision within bounds, and comfort (for example jerk). The hard multipliers are zero after an at-fault collision or a drivable-area violation. The paper does not list the weights. A small example. Toy numbers for illustration, not from the paper: a run with progress 0.8, time-to-collision 1.0 and comfort 1.0, equally weighted, scores 0.93, or 93 points. The same run with one at-fault collision scores 0. On a benchmark of 10 scenarios, that single collision costs 9.3 points of the average.

The same formula gives three scores, depending on who moves the other cars:

| Score | Background traffic |
|---|---|
| CLS-NR | Log replay: the others ignore the ego |
| CLS-R | IDM agents (nuPlan's reactive default) |
| CLS-SR | SMART agents (new in this paper) |

**Benchmarks.** All come from nuPlan, which holds about 1,300 hours of expert driving.

| Benchmark | Size | What it tests |
|---|---|---|
| Val14 | 1,090 scenarios, up to 100 for each of 14 types | Everyday driving |
| Test14-hard | 280 scenarios | The 20 scenarios per type (out of 100 candidates) on which PDM-Closed scored worst |
| interPlan lane change | 30 scenarios, 10 each at low, mid and high density | Hand-augmented edge cases: agents are added to real scenes, map and route stay the same |

**Planners.** Fourteen entries, all run with the authors' recommended checkpoints and default settings so that retraining does not blur the comparison.

| Planner | Family | What it is, in the paper's words |
|---|---|---|
| Log replay | Human | The recorded expert trajectory |
| IDM | Rule | Car-following, a conservative baseline |
| PDM-Closed | Rule | Follows the centerline and optimizes closed-loop metrics |
| PDM-Hybrid | Hybrid | A learned ego forecast plus rule-based refinement |
| GameFormer | Hybrid | A Transformer with game-theoretic interaction modeling, plus rule-based refinement |
| DTPP | Hybrid | Learns prediction and planning costs jointly, searches a trajectory tree |
| PLUTO | Hybrid | Imitation learning with vectorized encoding and contrastive training |
| Urban Driver | IL | An early policy-gradient planner trained from demonstrations |
| GC-PGP | IL | Behavior cloning with goal conditioning |
| PlanCNN | IL | A rasterized bird's-eye-view planner that scores candidate trajectories |
| PlanTF | IL | An early Transformer planner on vectorized features |
| PDM-Open | IL | A minimal learned planner that sees only the centerline and the ego state |
| Diffusion Planner | IL | Samples ego trajectories with a diffusion model |
| CaRL | RL | Trained with simple rewards on closed-loop rollouts in the nuPlan simulator, the only such model |

The family labels follow Table I of the paper. End-to-end planners that need camera or LiDAR input are left out, because nuPlan does not render sensors.

### Step 5: Compare

The quantity of interest is the shift

```
Δ = CLS-SR − CLS-R
```

for the same planner on the same scenarios. A negative Δ means the planner was getting help from IDM's passivity. A positive Δ means IDM was holding it back. The paper looks at Δ in three ways: per planner (Table I), per sub-metric and per scenario type (Figure 4).

A second, separate comparison checks the premise that SMART is the more realistic background. It uses two measures:

```
ADE = average over agents and time steps of ‖simulated position − logged position‖
```

ADE (average displacement error) over 8 s says how far the simulated agents end up from where the real ones drove. The **Realism Meta-Metric (RMM)** of the Waymo Sim Agents Challenge does not ask for imitation. It rewards traffic that is statistically like real traffic, and combines three parts: kinematics, interaction and map compliance.

## Worked example

**Part 1. One scenario, by the clock.** These are the paper's settings; the count of 30 is our arithmetic.

| Time | What happens |
|---|---|
| 0 s | The scene starts from a real log. Ego and agents are where they were in reality. |
| 0–0.5 s | The planner drives the ego at 10 Hz. Agents follow the trajectory from SMART's first token. |
| 0.5 s | SMART re-reads the scene, now including the ego's actual motion, and picks the next token for each agent. |
| … | The same cycle repeats 30 times. |
| 15 s | The scenario ends and nuPlan computes the score from progress, time-to-collision, comfort and the collision and off-road multipliers. |

**Part 2. A case where SMART shows a skill that IDM cannot (Scenario II in the paper).** The ego is driven by CaRL and has to make a turn.

![Figure 3, Scenario II. Four snapshots in time, left to right. The ego is red, other agents blue, the route dashed. Top row (IDM agents): the ego turns onto an empty road. Bottom row (SMART agents): one agent turns right and stops at the side of the road, and the ego steers around it after its own turn. (From the paper.)](fig4.jpg)

| | With IDM agents | With SMART agents |
|---|---|---|
| Other agents | Stay in their lanes | One turns right and then stops at the roadside |
| What the ego must do | Turn and drive on | Turn, then nudge around the stopped car |
| What is tested | Following the route | Following the route and an interaction |

Under IDM this ability stays invisible, because the situation never arises.

**Part 3. A case where it breaks (Scenario I), and what that does to the score.** The ego must make several lane changes in dense traffic to follow its route.

![Figure 3, Scenario I. Same layout. The ego (red, right of center) must cross several lanes of dense traffic to follow the dashed route. Top row (IDM): the queued agents behave passively. Bottom row (SMART): the agents in the turning lanes move into the intersection. In the SMART run the ego's sudden lane change inside the intersection surprises another vehicle and they collide. (From the paper.)](fig3.jpg)

CaRL's scores on the interPlan lane-change benchmark show the same story in numbers.

| Traffic density | Score with IDM | Score with SMART |
|---|---|---|
| Low | 63 | 69 (+6) |
| Mid | 38 | 49 (+11) |
| High | 66 | 29 (−37) |

When there are gaps, more realistic agents help CaRL. When there are none, the paper calls the task "near-impossible", and a single at-fault collision zeroes a scenario. With 10 scenarios per density level, each one is worth 10 points of the average.

**Part 4. One planner read across every table: the IDM planner.** Its Val14 score is 77 with IDM agents and 77 with SMART agents. That looks like "nothing changed". The breakdown in Figure 4 says otherwise.

| View | What moved for the IDM planner (CLS-SR − CLS-R) |
|---|---|
| Sub-metrics that improved | Time to collision +4.72, collisions +3.89, drivable area +2.24, comfort +1.91 |
| Sub-metrics that got worse | Progress −3.42, speed limit −0.19 |
| Scenario types that improved | Traversing pickup/dropoff +12.07, lane change +9.19, starting left turn +7.71, intersection traversal +7.20 |
| Scenario types that got worse | Near multiple vehicles −15.69, stopping with lead −11.92, high lateral acceleration −10.38, behind long vehicle −10.15 |

Two opposite effects cancel. When both the planner and the agents are IDM, neither sees the adjacent lane, and new vehicles "suddenly appear" in the lane, which causes collisions and abrupt braking. SMART agents remove that, so the interaction-heavy types improve. But in crowded and stop-and-go situations (near multiple vehicles, stopping behind a lead, behind a long vehicle) the planner loses about as much. The paper does not say why; our reading is that SMART agents are harder to follow than IDM agents, which keep generous, regular gaps. A total of zero hides both.

## Results

**Is SMART really more realistic?** The first number compares simulated agents with the real logs on nuPlan Val14. The others are the Waymo challenge's Realism Meta-Metric and its three parts, collected by the authors from published WOSAC 2024 results.

| Metric | IDM | SMART (7M) |
|---|---|---|
| ADE over 8 s (m) ↓ | 9.60 | 0.75 |
| Realism Meta-Metric ↑ | 0.62 | 0.76 |
| Kinematic ↑ | 0.48 | 0.48 |
| Interactive ↑ | 0.72 | 0.80 |
| Map compliance ↑ | 0.56 | 0.86 |

**Main table (Table I of the paper): score with IDM agents → score with SMART agents.** These closed-loop reactive runs were all executed by the authors under identical settings.

| Planner (type) | Val14 | Test14-hard |
|---|---|---|
| Log replay (human) | 80 → 76 (−4) | 69 → 64 (−5) |
| IDM (rule) | 77 → 77 (0) | 62 → 55 (−7) |
| PDM-Closed (rule) | 93 → 89 (−4) | 76 → 74 (−2) |
| PDM-Hybrid (hybrid) | 93 → 89 (−4) | 76 → 72 (−4) |
| GameFormer (hybrid) | 82 → 78 (−4) | 70 → 62 (−8) |
| DTPP (hybrid) | 64 → 62 (−2) | 47 → 47 (0) |
| PLUTO (hybrid) | 87 → 84 (−3) | 76 → 69 (−7) |
| Urban Driver (IL) | 51 → 43 (−8) | 41 → 38 (−3) |
| GC-PGP (IL) | 56 → 50 (−6) | 43 → 41 (−2) |
| PlanCNN (IL) | 70 → 65 (−5) | 58 → 51 (−7) |
| PlanTF (IL) | 77 → 72 (−5) | 59 → 58 (−1) |
| PDM-Open (IL) | 55 → 53 (−2) | 37 → 38 (+1) |
| Diffusion Planner (IL) | 83 → 78 (−5) | 68 → 63 (−5) |
| **CaRL** (RL) | 93 → **90** (−3) | 85 → **82** (−3) |

**The reference columns of Table I (Val14, taken by the authors from earlier papers).** OLS is the open-loop score, CLS-NR the closed-loop score with log-replay traffic.

| Planner | OLS | CLS-NR |
|---|---|---|
| Log replay | 100 | 94 |
| IDM | 38 | 76 |
| PDM-Closed | 42 | 93 |
| PDM-Hybrid | 84 | 93 |
| GameFormer | 82 | 81 |
| DTPP | 61 | 64 |
| PLUTO | — | 93 |
| Urban Driver | 82 | 53 |
| GC-PGP | 83 | 59 |
| PlanCNN | 64 | 73 |
| PlanTF | 89 | 85 |
| PDM-Open | 86 | 50 |
| Diffusion Planner | — | 90 |
| CaRL | — | 94 |

**Average change by planner family (CLS-SR − CLS-R)**

| Family | Val14 | Test14-hard |
|---|---|---|
| Rule-based (2) | −2.0 | −4.5 |
| Hybrid (4) | −3.25 | −4.75 |
| Imitation-learned (6) | −5.17 | −2.83 |

**Where the Val14 change comes from, by sub-metric (Figure 4, left).**

![Figure 4, left half. Change in each sub-metric on Val14 when IDM agents are replaced by SMART agents (CLS-SR minus CLS-R). Rows are planners, columns are metrics. Red means worse under SMART, blue means better. The Progress column is red for almost every planner, and the Drivable Area column is close to white. (From the paper.)](fig5.jpg)

The same numbers, typed out:

| Planner | Drivable area | Comfort | Progress |
|---|---|---|---|
| IDM | 2.24 | 1.91 | −3.42 |
| PDM-Closed | 0.12 | −0.16 | −2.77 |
| PDM-Hybrid | 0.00 | 0.20 | −3.13 |
| GameFormer | 0.79 | −2.09 | −3.87 |
| DTPP | 0.81 | 0.68 | −1.94 |
| PLUTO | −0.24 | 1.71 | −3.73 |
| Urban Driver | 2.20 | −1.21 | −1.46 |
| GC-PGP | −2.38 | −3.67 | 2.75 |
| PlanCNN | 1.00 | −0.13 | −2.34 |
| PlanTF | −0.27 | −4.26 | 0.15 |
| PDM-Open | 0.49 | 0.00 | −0.11 |
| Diffusion Planner | −0.02 | −4.77 | −3.03 |
| CaRL | 0.00 | −0.26 | −2.64 |

| Planner | Collisions | Speed limit | Time to collision |
|---|---|---|---|
| IDM | 3.89 | −0.19 | 4.72 |
| PDM-Closed | −0.26 | −0.18 | −1.01 |
| PDM-Hybrid | 0.22 | 0.05 | 0.66 |
| GameFormer | 2.82 | −0.34 | 3.48 |
| DTPP | 1.19 | 0.42 | 1.99 |
| PLUTO | −2.30 | 1.33 | −3.66 |
| Urban Driver | −1.86 | −1.91 | −3.12 |
| GC-PGP | −4.36 | −2.36 | −5.95 |
| PlanCNN | −2.39 | −1.23 | −2.56 |
| PlanTF | −3.89 | 9.40 | −4.77 |
| PDM-Open | −1.74 | 0.15 | −0.94 |
| Diffusion Planner | −0.55 | −1.20 | −0.83 |
| CaRL | 0.93 | −0.39 | −3.42 |

**Where it comes from, by scenario type (Figure 4, right).**

![Figure 4, right half. The same change split by the 14 Val14 scenario types (columns). The 13 rows are the same planners in the same order as in the left half, from the IDM planner at the top to CaRL at the bottom. Red columns such as "Behind Long Vehicle", "Follow Lane w. Lead" and "Stationary in Traffic" are car-following situations. The paler or blue columns, "Lane Change", "Starting Right Turn" and "Traversing Pickup Dropoff", are the interaction-heavy ones. (From the paper.)](fig6.jpg)

The figure has 182 cells. The table below condenses each column. The averages and counts are our arithmetic from the values printed in the figure.

| Scenario type | Mean change over 13 planners | Planners that improve |
|---|---|---|
| Behind long vehicle | −13.8 | 0 |
| Stationary in traffic | −11.5 | 1 |
| Follow lane with lead | −11.3 | 1 |
| Stopping with lead | −10.2 | 0 |
| Low magnitude speed | −9.5 | 1 |
| Near multiple vehicles | −7.7 | 1 |
| Wait for pedestrian crossing | −5.3 | 2 |
| High lateral acceleration | −3.0 | 4 |
| High magnitude speed | −2.6 | 3 |
| Starting left turn | −1.3 | 4 |
| Intersection traversal | +0.2 | 6 |
| Traversing pickup/dropoff | +0.8 | 8 |
| Lane change | +1.5 | 10 |
| Starting right turn | +1.6 | 8 |

**interPlan lane change (Table II): IDM → SMART**

| Planner | Low density | Mid density | High density |
|---|---|---|---|
| IDM | 63 → 59 (−4) | 62 → 58 (−4) | 63 → 53 (−10) |
| PDM-Closed | 61 → 62 (+1) | 62 → 54 (−8) | 62 → 46 (−16) |
| PDM-Hybrid | 62 → 62 (0) | 62 → 55 (−7) | 61 → 46 (−15) |
| GameFormer | 16 → 30 (+14) | 47 → 47 (0) | 28 → 37 (+9) |
| DTPP | 65 → 58 (−7) | 66 → 56 (−10) | 73 → 24 (−49) |
| PLUTO | 67 → 66 (−1) | 42 → 43 (+1) | 48 → 37 (−11) |
| Urban Driver | 0 → 0 (0) | 29 → 15 (−14) | 0 → 0 (0) |
| GC-PGP | 27 → 35 (+8) | 17 → 10 (−7) | 61 → 0 (−61) |
| PlanCNN | 46 → 56 (+10) | 68 → 12 (−56) | 61 → 0 (−61) |
| PlanTF | 50 → 34 (−16) | 41 → 37 (−4) | 74 → 42 (−32) |
| PDM-Open | 23 → 33 (+10) | 21 → 14 (−7) | 26 → 0 (−26) |
| Diffusion Planner | 40 → 21 (−19) | 21 → 40 (+19) | 16 → 27 (+11) |
| CaRL | 63 → 69 (+6) | 38 → 49 (+11) | 66 → 29 (−37) |

How to read these numbers:

- **IDM inflates scores.** On Val14 every planner except the IDM planner itself loses points. The sub-metric tables show where: progress falls for 11 of 13 planners, and time-to-collision, comfort and at-fault collisions fall for most of the learned ones. Drivable-area and speed-limit compliance, which depend little on other drivers, stay about the same, with one outlier (PlanTF, speed limit +9.40). IDM agents leave large gaps and yield early, and planners had been collecting points for that.
- **The losses are in car-following, the gains in interaction.** Scores fall most where the planner follows or queues behind someone, and fall least or rise in lane changes, turns, intersection traversals and pickup/dropoff areas. The paper's explanation: IDM reacts mainly to its in-lane leader, and SMART attends to all nearby traffic, so cross-lane interaction becomes realistic.
- **IDM also hides interaction skill.** The extreme case is the IDM planner among IDM agents (Part 4 of the worked example). The paper says SMART agents raise its score by "up to 12%"; the matching cell in Figure 4 is +12.07 for traversing pickup/dropoff.
- **Open-loop scores say little.** PDM-Closed has an open-loop score of 42 and a closed-loop score of 89. Urban Driver has 82 and 43.
- **Easy and hard scenarios punish different families.** On Val14 the imitation-learned planners lose the most. On Test14-hard the order reverses, and rule-based and hybrid planners lose more. The authors' reading: rules stabilize ordinary driving but cannot express gap negotiation or unprotected turns. PDM-Open barely moves in either set (−2 and +1). The authors put this down to its minimal input, which makes it a centerline follower.
- **Imitation still trails in absolute terms.** Even Diffusion Planner (78 and 63) stays below PDM-Closed (89 and 74) under SMART.
- **Closed-loop training wins.** CaRL was level with PDM-Closed under IDM (93 each). Under SMART it is first on Val14 (90 vs 89) and leads Test14-hard by 8 points (82 vs 74).
- **Beyond the limit, learned planners tip over.** At high density the rule-based planners lose 10–16 points, often by declining to change lanes at all. DTPP loses 49, PlanTF 32, CaRL 37, and PlanCNN and GC-PGP go from 61 to 0. CaRL was trained with IDM agents, which the authors read as a sign that the training background matters too.
- **The pattern has exceptions the text does not mention.** DTPP is a hybrid and has one of the largest drops (−49). GameFormer (+9) and Diffusion Planner (+11) improve at high density, both from low IDM scores of 28 and 16. The table caption is more careful than the text: "most methods with learned components".

## Limitations

- **Object-level only.** Perception is perfect, and camera-based end-to-end models are excluded.
- **Deterministic agents.** SMART always picks its most probable token, so each scenario has exactly one future. Real traffic has many. The stochastic mode is supported but not evaluated.
- **Still nuPlan-flavored.** SMART is trained on the same nuPlan data as most of the planners, and its kinematic realism is no better than IDM's.
- **The realism evidence is indirect.** For the nuPlan checkpoint that is actually released, the only realism number is the ADE. The RMM values come from published Waymo-challenge results, on other data. And a lower planner score under SMART does not by itself prove that SMART is the more realistic opponent (our observation).
- **Test14-hard is defined by PDM-Closed's failures.** The split contains the scenarios where PDM-Closed scored worst, so CaRL's 8-point lead there is measured on ground chosen against the runner-up (our reading). On Val14 the lead is 1 point.
- **Tiny edge-case sets.** interPlan has 10 scenarios per density level, and one collision zeroes a scenario. A drop to 0 or a jump of 19 points can come from a handful of runs. Some IDM-side numbers are also odd: several planners score higher at high density than at mid density.
- **No spread.** Every number is a single deterministic run with one checkpoint. There are no confidence intervals, and the simulation cost of SMART compared with IDM is not reported.
- **The human scores 76.** Log replay cannot react to SMART agents, so the absolute score is not a "distance to human driving".
- **No retraining.** Training CaRL against SMART agents is left for future work. No planner is tested on a real car.

## Questions you might have

**Q. Scores went down. How do we know SMART is more realistic and not just more erratic?**
The paper's evidence is Table III. Over 8 s SMART agents stay 0.75 m from the real logs on average, IDM agents 9.60 m. On the Waymo realism metric SMART scores higher on interaction (0.80 vs 0.72) and map compliance (0.86 vs 0.56) and equal on kinematics. That shows SMART traffic resembles real traffic more. It does not show that every point a planner loses is deserved, and the authors themselves write that SMART "is not flawless".

**Q. Why does the human log score only 76 to 80 in the reactive settings, when it scores 94 with log replay?**
The human log is a fixed trajectory. In the non-reactive setting everyone replays the same recording, so nothing conflicts. Once the other agents are simulated, they drift away from what they did in reality, and the replayed ego drives through a scene that is no longer the one the human reacted to. The drop measures that mismatch, not bad driving. This is our reading; the paper reports the numbers without comment.

**Q. The IDM planner's Val14 score does not change (77 → 77). Is it immune to the background?**
No. Its collisions and time-to-collision improve, because SMART agents see it coming from the side, and its progress and car-following scenarios get worse. The two effects happen to cancel on Val14. On Test14-hard it loses 7 points.

**Q. If closed-loop training is so good, why does CaRL collapse at high density?**
CaRL learned in closed loop, but against IDM agents. Dense traffic with SMART agents is far from that training distribution, and the paper describes the task itself as near-impossible there. The authors' conclusion is that the training background matters and that training with SMART agents could help. They did not try it.

**Q. Why does SMART pick the most probable token instead of sampling?**
For repeatability: every planner meets exactly the same behavior model, and a run gives the same result twice. The cost is that rare behaviors, which are exactly what stress a planner, are never drawn. The released code supports non-deterministic behavior, and the authors name it as future work.

**Q. Can the agents react faster than every 0.5 s?**
Not in this setup. SMART's tokens are 0.5 s long, so each agent commits to its motion for the next half second, while the planner acts at 10 Hz. The paper presents re-encoding every 0.5 s as "tight feedback". Our reading is that this is fine for road driving and coarse for very close maneuvering.

**Q. What would I need to run this myself?**
The nuPlan devkit and data, the released repository with the SMART checkpoint, and each planner's public checkpoint. SMART is selected in the simulator configuration like IDM. Training your own SMART took the authors four days on one GPU. The paper gives no inference timing; it only says SMART was chosen for real-time inference.

## Practical lens

**Where it fits a parking stack.** This is a paper about evaluation, not about planning, and it applies directly to parking. Parking and narrow-space experiments have moving obstacles too: a car coming down the aisle, a car backing out. In simulation these are scripts. The transferable habit is to **report the delta**. Run every planner against at least two background models, one scripted and one more active, and report the change in score as well as the score. A planner whose score barely moves is not exploiting the background. Part 4 of the worked example adds a caution: also look at the breakdown, because a total change of zero can hide two large opposite shifts.

**What would break on a real car.**

- **SMART does not know parking lots.** It learned from nuPlan road driving. Cars reversing out of slots, pedestrians walking between parked cars and a driver stopping to wait for a slot are not in that data. nuPlan's "traversing pickup/dropoff" type is the nearest thing.
- **The token vocabulary.** 0.5 s motion tokens learned from road traffic may not cover slow multi-point maneuvers with gear changes.
- **Perfect perception.** The agents and the planner both receive exact boxes. In a garage the hard cases come from AVM distortion and occlusion by pillars, and none of that is modeled.
- **What does carry over is the failure pattern.** At high density the rule-based planners lost a few points and the learned ones dropped to zero. In a narrow aisle, "there is no safe maneuver, so wait" is the correct answer, and a search-based planner such as TargetTree-RRT\* (T-ASE 2022) gives it naturally: if the tree finds no collision-free path, it does not invent one. For a team with a real car and a safety driver, graceful failure is worth more than a few benchmark points.

**What you could try in a week.** In a parking simulator, evaluate a narrow-space sampling-based planner and one learned baseline against three versions of the other car: (a) scripted replay, (b) a lead-follower like IDM, and (c) a version that also reacts from the side, for example by yielding when the ego's footprint enters its path, or by sometimes not yielding. Report success rate, collisions and time to park for each, and the shift from (b) to (c). If the ranking between the two planners flips, that is already a finding.

**Paper opportunity.** A learned reactive agent model for parking lots, trained from real vehicle logs or from overhead footage, and released as a drop-in background the way this paper did for nuPlan. We are not aware of one. It would make every parking benchmark harder to game, and it would give learned parking policies such as SEG-Parking a more demanding opponent than a scripted car.

## Key terms

- **Traffic agent model (sim agents)**: the part of a simulator that decides how the other road users move.
- **IDM (Intelligent Driver Model)**: a rule that sets a car's acceleration to keep a safe gap to the vehicle ahead in its own lane.
- **SMART**: a learned traffic model that predicts each agent's next motion token with a small decoder-only Transformer.
- **CLS-NR / CLS-R / CLS-SR**: nuPlan closed-loop score with log-replay traffic, IDM-reactive traffic, and SMART-reactive traffic.
- **Covariate shift**: a planner trained on expert states drifts into states it never saw, and its errors compound.
- **Val14 / Test14-hard / interPlan**: the standard, hardest-case and hand-augmented edge-case nuPlan scenario sets.
- **ADE (average displacement error)**: the mean distance between simulated and logged positions over a time window.
- **Realism Meta-Metric (RMM)**: the Waymo Sim Agents score that combines kinematic, interaction and map-compliance realism.
