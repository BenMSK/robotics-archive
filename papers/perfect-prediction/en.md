> **TL;DR** The authors take planners that tightly couple prediction and planning and hand them the *true* future motion of the other road users. Planning does not get better, and on hard scenes it gets worse. They then show that the real bottleneck is the set of candidate trajectories ("proposals"): learned planners, diffusion included, propose worse candidates than a simple lane-following rule set. Adding spline-based proposals on the other route lanes to that rule set raises the interPlan score from 41.88 to 63.66.

| At a glance | |
|---|---|
| **Task** | Find out what really limits driving planners that couple prediction with planning, then fix that part |
| **Input → output** | For the proposed SPDM planner: ego state, route lanes and the other agents → one trajectory chosen from 15–60 rule-based proposals |
| **Core idea** | Two controlled swaps (the predictions, then the proposal generator) show that proposals are the bottleneck; adding proposals on other route lanes fixes most of it |
| **Tested on** | nuPlan closed-loop simulation: Val14 (1,118 ordinary scenarios) and interPlan (80 long-tail scenarios) |
| **Headline result** | Perfect predictions add about one point on Val14 and lower every interPlan score; SPDM lifts interPlan from 41.88 to 63.66 |
| **Code** | Not stated. The paper gives no link |

## Why this paper

Picture the ego car turning at an intersection while a pedestrian crosses. Common sense says: if the planner knew exactly where the pedestrian will walk, it would never hit them. Figure 1 shows a state-of-the-art planner that is told exactly that, and still drives into the pedestrian. With its own noisy guess it happens to pass safely.

![Figure 1. A nuPlan Val14 intersection in reactive simulation; left and right are two moments of the same run. Red: the plan of the DTPP planner. Blue: the predicted motion of the pedestrian (small square). (a) Given the pedestrian's true future, DTPP still plans into a collision. (b) With its own, inaccurate prediction it avoids the pedestrian. (From the paper.)](fig1.jpg)

In Figure 1, compare the blue streaks. In the top row the blue streak is short and straight: that is where the pedestrian really goes, and the red plan cuts right through it. In the bottom row the blue streak is longer and jittery (the paper calls these predictions noisy and inaccurate), yet the red plan does not touch the pedestrian. The planner is not "reading" the blue streak the way we would.

A lot of recent work assumes that better prediction means better planning, and builds ever tighter "integrated prediction and planning" (IPP) systems. This paper runs the experiment few people run: give the planner a crystal ball and see what happens.

It matters for parking planners because it tests the claim behind "learn where to sample". If the bottleneck is the quality and coverage of the candidates, the proposal distribution is the place to invest. Learned-sampling parking planners such as the committed-trajectory-distribution planner (IROS 2023) made that bet, and this paper gives independent evidence for it on a large driving benchmark, with one twist that should not be ignored.

## Before you read

- **Prediction vs. planning.** Prediction forecasts where *other* agents will go. Planning decides where the *ego* goes. The classic stack runs them in sequence. IPP methods let them influence each other: the forecast depends on what the ego intends, and the reverse.
- **Propose, then score.** Many planners first generate a handful of candidate ego trajectories (**proposals**), then a **scorer** rates each one (collision, progress, comfort) and the best is executed. The scorer can only choose what the generator offers.
- **nuPlan closed-loop simulation.** The planner drives in a replay of a real log, and its own output moves the car, so errors come back to it. In **non-reactive (NR)** mode the other cars replay the log whatever the ego does. In **reactive (R)** mode they follow IDM and respond to the ego. **Open loop (OL)** is different: the planner's output is only compared with what the human did and never executed.
- **The nuPlan score.** One number from 0 to 100 per scenario, averaged over scenarios. It combines sub-scores for collisions, time-to-collision, progress, speed-limit compliance, comfort, staying on the drivable area and driving in the right direction. Some of them act as multipliers (Figure 4's legend calls them "multiplier metrics"): fail one and the whole score for that scenario collapses. interPlan adds a sub-score for lane changes toward the goal.
- **IDM and PDM-Closed.** IDM (Intelligent Driver Model) is a simple car-following rule: accelerate toward a target speed, but keep a safe gap to the leader. PDM-Closed is a rule-based planner built on it. It rolls out 15 IDM lane-following proposals, assumes other agents keep constant velocity, and picks a proposal with a score close to the nuPlan metric.
- **Val14 vs. interPlan.** Val14 has 1,118 mostly ordinary scenes, many solvable by lane following. interPlan has 80 hand-modified long-tail scenes: nudging around parked vehicles, jaywalkers, lane changes in dense traffic.

## The problem

IPP papers share one hypothesis: a planner that reasons jointly about everyone's future handles interaction better, so more accurate prediction should give better plans. Nobody had checked how much the planner really uses the prediction.

| IPP planner | How prediction and planning are coupled |
|---|---|
| DTPP | Grows a tree of ego trajectories from rule-based proposals. A Transformer predicts the others *conditioned on each ego branch*; a learned cost (trained by inverse RL) ranks the branches. Two expansion stages. |
| GameFormer | A level-k game. Transformer decoders refine the futures of all agents, ego included, over 3 interaction levels. |
| DIPP | A network predicts the others and an initial ego plan; a differentiable optimizer refines the plan under costs for speed limit, comfort, rules and safety. |
| GameFormer + DIPP | GameFormer's 3-level predictions feed the DIPP optimizer. |

The authors add a second complaint: the usual benchmarks (Test14, Val14) are biased toward static or simple scenes, so IPP methods are mostly scored where interaction hardly matters.

The paper asks two questions.

1. Do these planners actually use predictions? If so, perfect predictions should help.
2. If prediction is not the limit, what is? The authors suspect the **proposal generator**.

## Key idea

Two controlled swaps, then one fix.

- **Swap the prediction, keep the planner.** Learned prediction vs. perfect prediction vs. no prediction.
- **Swap the proposal generator, keep the scorer.** Feed 15 proposals from each learned planner into the same PDM scoring function, and compare with PDM's own 15 rule-based proposals.
- **Fix the proposals.** Keep the scorer and add cheap rule-based proposals on other lanes (SPDM).

**An analogy.** A chess player who never considers the winning move is not saved by being told the opponent's reply. They first need better candidate moves on the table. Knowing the future only helps to *reject* bad candidates; it cannot add a good one.

| | The common belief | What this paper finds |
|---|---|---|
| Bottleneck | Prediction accuracy | The set of proposals |
| Role of prediction | Shapes the plan through tight coupling | Mainly a collision check on candidates |
| Best proposal generator | A learned, multi-modal model | A rule set that covers the needed maneuvers |

## How it works

This is an analysis paper, so the "pipeline" is a sequence of experiments that ends in a small method.

```flow
1. Pick the planners | DTPP, GameFormer, DIPP, GameFormer + DIPP, plus the rule-based PDM-Closed as a baseline.
2. Swap the predictions | For the 10 nearest agents: learned, perfect, or none. Score on Val14 and interPlan.
3. Swap the proposal generator | 15 proposals from each learned planner, all ranked by the same PDM scorer.
4. Count proposals | Vary PDM's own proposal count from 1 to 15 and see where the score stops rising.
5. Add SPDM proposals | Cubic-speed-profile trajectories on every route lane, tracked and scored the same way.
```

### Step 1: Pick the planners

To understand the swap in Step 2 you need to know *where* each planner consumes a prediction. All three start the same way: a Transformer encoder turns the agents' past motion and the map into a scene context C. After that they differ.

**DTPP (Differentiable Tree Policy Planning).** A tree of ego trajectories is grown in stages. At each stage k:

```
E(k) = the ego branches so far, each extended by rule-based proposals
Y(k) = Dec(C, E(k))          predicted futures of the other agents, one set per ego branch
s    = c(E(k), Y(k))         a learned cost scores every branch; the best ones are expanded again
```

In words: for every "what if I do this", the network predicts how the others respond, and a cost learned by inverse reinforcement learning decides which branches survive. There are two stages. The prediction Y feeds straight into the learned cost, so this is the tightest coupling of the four.

**GameFormer.** A stack of decoders plays a "level-k" game:

```
Y(0) = Dec0(C)                  level 0: everyone's future, ego included, from the scene context alone
Y(k) = Deck(C, Y(k−1))          level k: each agent re-predicted given the others' level k−1 futures
```

In words: first guess what everyone does, then let everyone react to that guess, three times over. Each agent attends to the others' trajectories with its own masked out. The ego's final trajectory is the plan.

**DIPP (Differentiable Integrated Prediction and Planning).** A network predicts the others and a first ego plan; then an optimizer improves the plan:

```
u* = argmin over u of  ½ · Σᵢ ‖ ωᵢ · cᵢ(u, Y) ‖²
```

Here u is the sequence of control inputs, each cᵢ is a cost term (speed limit, comfort, traffic rules, and safety as collision avoidance and distance to other vehicles), ωᵢ is its weight, and Y is the predicted motion of the others. In words: nudge the controls until the weighted costs are as small as possible, with the prediction fixed. In this paper the prediction and the initial plan come from a GameFormer with 0 interaction levels (a change from the original DIPP), and "GameFormer + DIPP" uses the full 3-level GameFormer in front of the same optimizer.

**PDM-Closed** is the baseline. It uses prediction in the classic sequential way: forecast (constant velocity), then plan against the forecast.

### Step 2: Swap the predictions

**In:** a trained planner, unchanged.

**What happens:** the prediction is a tensor Y of x, y positions for the Nₐ = 10 agents nearest to the ego, over the future horizon. Three versions of Y are plugged in.

| Condition | What the planner receives |
|---|---|
| Learned / rule-based | Whatever the method normally uses (Y = Ŷ) |
| Perfect | NR and open loop: the recorded future. Reactive: how the IDM agents really respond to the ego's plan. Pedestrians are not simulated by IDM, so their logged future is used. |
| None | All futures set to zero (Y = 0) |

The replacement is made where each model consumes predictions: at every tree stage in DTPP, in every decoder in GameFormer, and before the refinement step in DIPP.

**Out:** the nuPlan score of the same planner under three kinds of information.

**Why:** it isolates one question. If a planner truly reasons about the others' future, "perfect" must beat "learned", and "learned" must beat "none". Any other ordering says the planner is not using the information as intended. "Perfect" in reactive mode deserves a second look: the others' future depends on what the ego does, so the true future is "the actual responses of agents under the given plan". PDM-Closed cannot be tested this way in reactive mode, because it needs the forecast *before* it has a plan; the table shows N/A there.

### Step 3: Swap the proposal generator

**In:** seven learned planners, used only as generators of ego trajectories.

**What happens:** each one is asked for Nₚ = 15 ego proposals, and the PDM scorer (the same for all) picks one. Getting 15 different trajectories out of each model needs some care:

| Generator | How 15 proposals are obtained |
|---|---|
| GameFormer, GC-PGP | Retrained with 15 output modes |
| GameFormer + DIPP | Listed with 15 proposals; the paper does not describe how they are produced |
| Diffusion Planner | Sampled at temperature 1.5 for more diversity |
| AR GameFormer | An autoregressive GameFormer variant with trajectory tokens, sampled with nucleus sampling |
| Diffusion-ES\* | The original method, whose initial set is PDM's proposals |
| Diffusion-ES | The same without the PDM proposals, for a fair comparison |

All of these models were trained by imitation learning with motion-forecasting objectives.

**Out:** a score per generator with the scorer held fixed.

**Why:** a difference in score is now a difference in the candidates alone. Figure 2 shows what those candidates look like in one hard scene.

![Figure 2. Fifteen ego proposals (red, endpoints as dots) in a scene where the ego (red box, bottom right) must change several lanes to reach the goal lane (green dashed line on the left). (a)–(d) GameFormer, Diffusion Planner, GC-PGP and the autoregressive GameFormer all stay in the current lane and differ only in speed. (e) Only SPDM also proposes moving one lane to the left. (From the paper.)](fig2.jpg)

In Figure 2, count the distinct red lines, not the dots. In panels (a) to (d) there is one line: fifteen proposals that differ only in how far they get. That is the typical failure of a model trained to imitate: "diversity" from sampling or extra modes becomes diversity in speed, because staying in lane is what the data mostly shows. (An enlarged view of panels (d) and (e) is in the worked example.)

### Step 4: Count proposals

Before adding new kinds of proposals, the authors check whether *more of the same* helps. They reduce PDM's 15 proposals step by step.

![Figure 5, panel (a). Score of PDM against its number of proposals. Top curves: Val14, reactive (green) and non-reactive (orange); note the broken vertical axis. Bottom curve: interPlan. All three stop rising at about 6 proposals. (From the paper.)](fig3.jpg)

Read off Figure 5a (approximate): on interPlan the score is about 28 with 1 or 2 proposals, 39 with 3, and 42 from 6 onward. On Val14 it is about 82.5 with 1, 88 with 3, and 92 from 6 onward. Two conclusions. First, a few speed variants matter a lot (one proposal is about 10 to 14 points worse). Second, beyond 6 the curve is flat: more lane-following variants add nothing, because they are all the same maneuver.

### Step 5: Add SPDM proposals

SPDM (Spline-fitting PDM) keeps PDM's scorer and widens the proposal set. It has two stages of proposals and one scoring pass.

**Stage 1: PDM's proposals.** IDM along the current lane centerline, with target speeds of 20, 40, 60, 80 and 100% of the speed limit and lateral offsets of −1, 0 and +1 m. That is 5 × 3 = 15.

**Stage 2: proposals on every route lane.** Take all lanes along the route to the goal ("route lanes"), not only the current one, and generate proposals toward each with the same five target speeds. For each one the speed over time is a cubic polynomial:

```
v(t) = c0 + c1·t + c2·t² + c3·t³
v(0) = v0          v(T) = v_target
v̇(0) = a0          v̇(T) = 0
```

v0 and a0 are the ego's current speed and acceleration, T is the planning horizon and v_target is one of the five target speeds. In words: start from what the car is doing now and arrive smoothly at the target speed with zero acceleration. Four conditions fix the four coefficients; solving them (our algebra) gives

```
c0 = v0        c1 = a0
c2 = (3·(v_target − v0) − 2·a0·T) / T²
c3 = (a0·T − 2·(v_target − v0)) / T³
```

So a proposal costs a handful of multiplications. The paper says this "ensures smooth transitions in both velocity and acceleration" and that the trajectories "are not restricted to a single lane". It does not give T or describe the lateral shape of the move into the other lane.

**Track and score.** The proposals of both stages are merged. Each is then tracked with an LQR controller on a kinematic bicycle model, so what gets scored is a trajectory the car can really follow, not the raw proposal. The PDM score checks time-to-collision, collisions, progress, comfort, drivable area and driving direction, using the forecast of the other agents. The best proposal becomes the plan.

Note what SPDM does not do: it does not adapt proposals to predictions. Predictions enter only inside the scorer, as a collision check. PDM's IDM proposals, by contrast, depend on the predicted lead vehicle. The authors use this to explain the runtime: SPDM costs slightly more than PDM-Closed for few proposals (it has to process neighboring lanes) and about the same for many (its extra proposals are generated independently of the predictions).

## Worked example

**Part 1. One SPDM speed profile.** Toy numbers for illustration, not from the paper. The ego drives at 5 m/s with zero acceleration, the speed limit is 10 m/s, and we take a horizon of T = 8 s. For the 100% target, the formulas above give c0 = 5, c1 = 0, c2 = 15/64 ≈ 0.234 and c3 = −10/512 ≈ −0.0195.

| Time | Speed | Acceleration |
|---|---|---|
| 0 s | 5.0 m/s | 0 |
| 2 s | 5.8 m/s | 0.70 m/s² |
| 4 s | 7.5 m/s | 0.94 m/s² (peak) |
| 6 s | 9.2 m/s | 0.70 m/s² |
| 8 s | 10.0 m/s | 0 |

The acceleration rises, peaks in the middle and returns to zero: an S-shaped speed curve. Repeat this for the 20, 40, 60 and 80% targets and for each route lane. On a road with three route lanes that is 15 new proposals on top of PDM's 15. Some of them slide into the next lane slowly, some briskly, and the scorer discards the ones that would hit a neighbor.

**Part 2. The scene in Figure 2.** The ego is in the rightmost lane and the goal lane is several lanes to the left, with traffic all around.

![Figure 2, panels (d) and (e), enlarged. Left: all 15 proposals of the autoregressive GameFormer lie on one straight line ahead of the ego (red box). Right: SPDM has the same straight line plus a second line that moves one lane to the left right at the start. Blue boxes are other vehicles; the green dashed line far left is the goal lane. (From the paper.)](fig6.jpg)

| Generator | What its 15 proposals look like | Consequence |
|---|---|---|
| GameFormer | One short stub straight ahead | Nothing to choose from |
| Diffusion Planner, GC-PGP | Straight ahead at different speeds | The scorer can only pick "how fast to stay in the wrong lane" |
| AR GameFormer | Straight ahead, long | Same |
| SPDM | Straight ahead, plus a move into the left lane | The scorer can start the lane change when the gap is safe |

In the right panel of the enlarged figure, follow the second red line from the ego: it bends left immediately and then runs straight up the neighboring lane. That one extra line is the whole difference. No prediction, however accurate, can make the first four generators change lanes: the maneuver is simply not in the set. And SPDM only gets one lane closer here, not all the way; the next lane change has to come from a later planning cycle.

**Part 3. One planner under the three conditions.** Take DTPP on interPlan from the results below. With its own predictions it scores 37.27. Remove the predictions and it drops to 21.72, so it clearly depends on them. Give it the true future and it scores 25.12: barely above "no predictions" and 12 points below its own guess. The information got better and the driving got worse.

## Results

**Setup.** nuPlan closed-loop score, 0–100, higher is better. Val14 is reported non-reactive and reactive (NR / R), interPlan reactive only. Table I of the paper also has an open-loop column for Val14.

**Experiment 1: swapping the predictions (Val14 NR / R).**

| Planner | Learned | Perfect | None |
|---|---|---|---|
| PDM-Closed (constant velocity) | 92.84 / 92.28 | 93.80 / n/a | 41.07 / 40.33 |
| DTPP | 64.54 / 68.23 | 53.65 / 64.04 | 51.09 / 54.81 |
| GameFormer | 34.99 / 34.98 | 33.92 / 34.82 | 30.24 / 26.71 |
| GameFormer + DIPP | 79.83 / 80.95 | 81.04 / 81.15 | 58.14 / 51.14 |
| DIPP | 73.35 / 77.65 | 74.19 / 79.02 | 49.58 / 56.86 |

**Same experiment on interPlan (R).**

| Planner | Learned | Perfect | None |
|---|---|---|---|
| PDM-Closed | 41.88 | n/a | 30.63 |
| DTPP | 37.27 | 25.12 | 21.72 |
| GameFormer | 4.10 | 3.28 | 3.28 |
| GameFormer + DIPP | 21.26 | 19.00 | 13.19 |
| DIPP | 21.25 | 12.90 | 13.07 |

**Same experiment, Val14 open loop.**

| Planner | Learned | Perfect | None |
|---|---|---|---|
| PDM-Closed | 42.52 | 46.96 | 15.74 |
| DTPP | 67.05 | 32.52 | 56.49 |
| GameFormer | 76.33 | 76.31 | 76.26 |
| GameFormer + DIPP | 80.38 | 81.01 | 80.73 |
| DIPP | 37.21 | 37.67 | 37.25 |

![Figure 3. Sub-scores with learned predictions (vertical axis) against perfect predictions (horizontal axis), reactive simulation. Green: Val14. Purple: interPlan. A marker above the diagonal means the planner did better with its own predictions. Most markers sit on the diagonal. (From the paper.)](fig4.jpg)

Figure 3 breaks each score into its sub-scores. A marker on the dashed diagonal means "no difference between learned and perfect". For GameFormer and GameFormer + DIPP nearly everything is on the diagonal. The interesting panel is DTPP, enlarged here.

![Figure 3, DTPP panel, enlarged. Both axes run from 0.45 to 1.05. Purple (interPlan): the diamond (no collision) and triangle (time to collision) are below the diagonal, so perfect predictions make DTPP safer; the plus (progress), square (comfort) and circle (drivable area) are above it, so they get worse. (From the paper.)](fig7.jpg)

Read off the enlarged DTPP panel (approximate, interPlan): with perfect predictions the no-collision sub-score rises from about 0.53 to 0.69 and time-to-collision from about 0.48 to 0.69. But progress falls from about 1.0 to 0.84, comfort from 0.84 to 0.76 and drivable area from 0.94 to 0.88.

How to read these numbers:

- **Removing predictions hurts everyone**, PDM-Closed most of all (92.84 → 41.07). Predictions do carry information.
- **Perfect predictions add about a point on Val14 at best** (+1.2 for GameFormer + DIPP and +0.8 for DIPP in NR, +1.4 for DIPP in R) and **lower every interPlan score**. DIPP falls from 21.25 to 12.90, about the same as with no predictions at all (13.07).
- **DTPP gets clearly worse**: −10.9 on Val14 NR, −4.2 on Val14 R, −12.2 on interPlan. In open loop its score halves (67.05 → 32.52) and is even below "no predictions" (56.49). It is the only planner whose collision sub-scores improve with perfect predictions on interPlan, but it loses more in progress and comfort. Our reading: its learned cost was fitted to its own predictions, and the truth makes it over-cautious. The paper's text calls the Val14 drop "marginal", which fits the reactive column better than the non-reactive one.
- **The open-loop column shows who ignores predictions.** GameFormer's open-loop score is 76.3 whatever it is given, and DIPP's is 37.2–37.7. Their open-loop output hardly depends on the predictions (our reading of the table). GameFormer is also a reminder that open loop and closed loop measure different things: 76 in open loop, 35 in closed loop.
- **Is this just a simulation artifact?** The authors answer that the non-reactive case uses real logged futures, which are in-distribution, and shows no gain either.

**Experiment 2: learned planners as proposal generators (15 proposals each, PDM scorer).**

| Proposal generator | Val14 NR / R | interPlan R |
|---|---|---|
| PDM-Closed (rule-based) | **92.84 / 92.28** | 41.88 |
| Diffusion-ES\* (starts from PDM proposals) | 75.98 / 79.92 | **57.41** |
| Diffusion-ES | 72.77 / 75.80 | 35.18 |
| Diffusion Planner | 91.26 / 91.13 | 25.76 |
| GameFormer + DIPP | 82.98 / 83.39 | 19.09 |
| GC-PGP | 58.40 / 63.82 | 14.55 |
| GameFormer | 42.95 / 40.30 | 3.95 |
| AR GameFormer | 43.46 / 44.22 | 1.02 |

![Figure 4. interPlan sub-scores of PDM-Closed (vertical axis) against each learned proposal generator (horizontal axis), one panel per generator. Points above the diagonal are sub-scores where PDM is better. Green markers are "multiplier" metrics, purple ones "weighted" metrics. (From the paper.)](fig5.jpg)

![Figure 4, top-left two panels, enlarged. Left, Diffusion Planner: three markers sit far above the diagonal at about x = 0.5, y = 0.9 (time to collision, comfort, no collisions), while the thin diamond (progress) and the downward triangle (lane changes to goal) are below it. Right, Diffusion-ES without PDM proposals: only comfort (hexagon, x ≈ 0.43) is far off. (From the paper.)](fig8.jpg)

How to read these numbers:

- **Diffusion Planner nearly matches PDM on Val14 (91.26 vs. 92.84) and collapses on interPlan (25.76).** The enlarged Figure 4 shows where (read off the plot): its no-collision, time-to-collision and comfort sub-scores are about 0.5 against about 0.9 for PDM. Its progress (about 0.93 against 0.81) and lane-change (about 0.77 against 0.69) sub-scores are *higher* than PDM's. So on interPlan as a whole it does move, and it moves into conflicts. Because no-collision is a multiplier metric, that is enough to sink the score.
- **Adding the scorer helps weak planners but does not make them good.** GameFormer rises from 34.99 (its own plan, Experiment 1) to 42.95 on Val14 NR when it is retrained with 15 modes and PDM picks among them, and GameFormer + DIPP from 79.83 to 82.98. Both stay far below 92.84.
- **The only learned method that beats PDM on interPlan is the one that starts from PDM's proposals.** Without them Diffusion-ES drops from 57.41 to 35.18.
- **The paper's wording is "most", not "all".** It says PDM's proposals "significantly outperform most learning-based approaches". On Val14, Diffusion Planner is within 1.6 points.

**Experiment 3: how many proposals, and which kind.**

| Generator | Proposals | Val14 NR / R | interPlan R |
|---|---|---|---|
| PDM-Closed | 15 | 92.84 / 92.28 | 41.88 |
| PDM-Closed | 60 | 91.21 / 91.26 | 42.96 |
| SPDM | 15 | 92.84 / 92.28 | 42.00 |
| SPDM | 20 | 92.73 / 92.21 | 49.72 |
| SPDM | 25 | 92.45 / 92.04 | 52.77 |
| SPDM | 30 | 92.11 / 91.91 | 59.07 |
| SPDM | 45 | 91.75 / 91.85 | 62.37 |
| SPDM | 60 | 91.49 / 91.60 | **63.66** |

![Figure 5, panel (b). Runtime against the number of proposals, averaged over 10 scenarios. Diffusion-ES (orange) grows steeply; SPDM (blue) and PDM-Closed (green) stay close and converge at about 500 proposals. (From the paper.)](fig9.jpg)

How to read these numbers:

- **More of the same does not help.** PDM saturates at about 6 proposals (Figure 5a), and 60 PDM proposals give 42.96. Even 3 PDM proposals beat most learned planners.
- **A different kind of proposal does help, and the gain comes in steps.** The first 5 extra proposals already add almost 8 points (42.00 → 49.72). SPDM with 60 proposals reaches 63.66, +52% over PDM-Closed (the paper rounds to 50%) and above Diffusion-ES\* (57.41). The curve is flattening by then: 45 → 60 adds 1.3.
- **Val14 slips by about one point** as proposals are added (92.84 → 91.49 NR). The same happens to plain PDM with 60 proposals (91.21). The paper reports this without explaining it.
- **It stays cheap, relatively.** Read off Figure 5b: at about 60 proposals PDM-Closed takes roughly 0.7 s, SPDM 1.3 s and Diffusion-ES 2.4 s; at about 500, roughly 3.2 s, 3.5 s and 12.3 s. The paper does not say what one "runtime" covers (one planning step or more) or on what hardware, so only the ratios are safe to use.

## Limitations

- **A small hard set.** interPlan has 80 scenarios, so a handful of scenes moves the score by several points. No variance is reported.
- **"Perfect" in reactive mode means IDM.** The true future there is how a simple IDM agent reacts, a simulator artifact rather than human behavior.
- **The learned parts were not retrained.** DTPP's cost and DIPP's optimizer were tuned with their own predictions, so ground truth is unfamiliar input. The paper shows that current planners *do not* use better predictions; it does not show that a planner *could not* be built to use them. The authors deliberately avoid attributing the result to any one method's design.
- **The scorer is close to the metric.** The PDM score imitates the nuPlan score, so "generate many, pick with PDM" partly optimizes the test metric directly. SPDM's gain is on a benchmark whose score rewards lane changes.
- **SPDM needs lanes.** It relies on an HD map with route lanes and forward driving. The horizon, the lateral geometry of the lane change and how a proposal budget of 20 or 45 is split over lanes are not given.
- **A small cost on easy scenes.** More proposals lower Val14 slightly (92.84 → 91.49 NR).
- **Loose wording in places.** "50%" is 52%, and "marginal" hides a 10.9-point drop for DTPP on Val14 NR.
- **The learned generators are used off-design.** They are made to give 15 outputs in ways they were not built for (retrained modes, a raised temperature), and none is tested with more than 15.
- **Simulation only**, and no code link in the paper.

## Questions you might have

**Q. Does this mean prediction is useless for planning?**
No. Setting all predictions to zero costs every planner dearly: PDM-Closed falls from 92.84 to 41.07 on Val14. What the paper shows is narrower: going from today's learned (or even constant-velocity) predictions to perfect ones buys almost nothing with today's planners. The marginal value of *better* prediction is small; the value of *some* prediction is large.

**Q. How can a perfect prediction make a planner worse?**
The paper does not give a mechanism and says it avoids blaming individual designs. Our reading: the learned parts downstream of the prediction (DTPP's cost function, the optimizer weights in DIPP) were fitted while seeing the model's own predictions, with their typical shape and errors. Ground truth looks different, so those parts are pushed off the inputs they were tuned for. The DTPP sub-scores fit this: it gets safer and much less willing to make progress.

**Q. In reactive simulation the others react to the ego. What is a "perfect prediction" then?**
It is the IDM agents' actual response to the ego's plan: the simulator is asked what they will do given that plan. That works for planners that predict conditioned on a candidate plan. PDM-Closed predicts first and plans afterwards, so it cannot be given such a prediction, which is why its reactive "perfect" cells are N/A.

**Q. Why are learned planners such weak proposal generators?**
They are trained by imitation with forecasting-style losses, so they put their probability mass on what drivers usually do: keep the lane. Asking for 15 modes or sampling at a higher temperature spreads the outputs along that same behavior (different speeds), not across maneuvers, as Figure 2 shows. The paper also points to earlier work on the mismatch between forecasting objectives and planning. And diversity is not the only issue: Diffusion Planner's failure on interPlan is mostly collisions.

**Q. Is SPDM just tuned to the benchmark?**
Partly, and it is fair to say so. interPlan's score rewards lane changes toward the goal and SPDM adds exactly lane-change proposals; the PDM scorer imitates the nuPlan metric. But every generator in Experiment 2 gets the same scorer, so the *comparison between generators* is fair. The lesson that transfers is the structural one: coverage of maneuvers matters more than the number of candidates.

**Q. Why not simply ask a learned model for many more samples?**
Figure 5a answers this for PDM: more samples of the same maneuver saturate at about 6. Diffusion-ES without PDM proposals scores 35.18 on interPlan, below PDM's 41.88, and its runtime grows steeply with the number of proposals (Figure 5b). The paper does not test learned generators beyond 15 proposals, so how far sheer sample count could go is open.

**Q. What would I need to try SPDM myself?**
The nuPlan simulator, a PDM-Closed implementation (proposals, LQR + bicycle rollout, scorer), and a routine that lists the route lanes and builds the cubic speed profile along each. The missing pieces are the horizon T and the lateral path into the other lane; you would have to choose them. No code is linked.

## Practical lens

**Where it fits a parking stack.** This is the most direct support we have seen for the "learn where to sample" framing of learned-sampling parking planners: in a propose-then-score planner, the proposal set is the bottleneck, and better prediction cannot compensate for a missing maneuver. But there are two honest twists. The winning generator is **rule-based**, not learned; the learned ones, diffusion included, mostly reproduce common in-lane behavior. And the best learned result, Diffusion-ES\*, works because it starts from structured proposals. TargetTree-RRT\* already has this shape: the target tree is a set of hand-built, high-quality continuous-curvature proposals near the slot, and the search connects to it. In short: structured proposals where the geometry is known, learned bias where it is not, prediction used mainly as a collision check.

**What would break on a real car.**

- **No lanes.** SPDM leans on route lanes and forward motion. Parking aisles have weak lane structure, and parking maneuvers include reversing and cusps.
- **A learned sampler has the same risk.** If a sampling network is trained on typical parking runs, it will concentrate on the typical maneuver and miss the rare one, as the learned generators do in Figure 2. It needs a floor of uniform or structured samples. LA3T\* already lowers the share of learned samples when the network is unsure (the adaptive biasing ratio), and this paper is a reason to keep that mechanism.
- **Scoring cost.** Their scorer simulates each proposal with LQR and a bicycle model. With multi-point turns and a longer horizon, scoring hundreds of candidates may not fit an onboard budget.

**What you could try in a week.** Two cheap experiments in a parking simulator. (1) The prediction swap: give the planner the true future of a car moving in the aisle, a constant-velocity guess, and nothing, and measure success rate and time to park. (2) The parking version of Figure 5a: success rate against the number of samples for uniform, learned and target-tree samples, to see where each saturates.

**Paper opportunity.** A small "interPlan for parking": long-tail interactive parking scenes (a car backing out, a pedestrian between cars, a blocked aisle) used to compare proposal-centric and prediction-centric planners. Sampling-based parking planners and learned samplers are natural baselines, and the two-swap protocol is a ready-made experimental design.

## Key terms

- **IPP (integrated prediction and planning)**: planners where the predictions of other agents and the ego plan influence each other instead of running in sequence.
- **Proposal**: a candidate ego trajectory that a scorer may select.
- **Reactive / non-reactive simulation**: other agents respond to the ego through IDM / replay the log regardless of the ego.
- **Open loop**: the planner's output is compared with the human's trajectory and never executed.
- **PDM-Closed**: a rule-based nuPlan planner that rolls out IDM lane-following proposals and picks one with a metric-like score.
- **SPDM**: this paper's extension of PDM with cubic-speed-profile proposals on every route lane.
- **IDM (Intelligent Driver Model)**: a car-following rule that sets acceleration from the gap and speed difference to the leader.
- **interPlan**: an 80-scene nuPlan-based benchmark of long-tail, highly interactive situations.
