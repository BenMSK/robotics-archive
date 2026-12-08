> **TL;DR** CoPark trains one parking policy by self-play: every car in the lot runs the same network. Each car also gets a Hybrid A\* plan, computed once, that pulls the policy toward the planned steering and speed. When another car closes in, the pull on **speed** is almost switched off so the car can brake, wait or back out, while the pull on **steering** mostly stays, so the car remains lined up with its slot. Zero-shot on real parking-lot recordings it succeeds in 70–85% of episodes with 3–6% collisions, against roughly 37–51% for large-scale RL recipes without the plan.

| At a glance | |
|---|---|
| **Task** | Several cars park in one lot at the same time; each must end within 0.8 m and 10° of its own slot while reacting to the others all the way |
| **Input → output** | Ego state + the 8 nearest cars as boxes + lane and boundary polylines + 10 summary numbers (threat, slot error, planned command) → one of 91 (acceleration, steering) actions, 10 times a second |
| **Core idea** | Add a Hybrid A\* + Stanley plan to the policy's logits as a prior, and release it when a car approaches: 95% on acceleration, only 40% on steering |
| **Tested on** | Two real parking datasets (DLP, DSC3D) replayed in the PufferDrive simulator, never seen in training; other cars either react (IDM) or replay their log; 5 seeds |
| **Headline result** | 84.7% success with 4.1% collisions on DLP with reactive partners; the next best method reaches 58.5% (MA-MPC) |
| **Code** | No code link in the paper. The simulator it builds on (PufferDrive) is open source |

## Why this paper

Parking has two goals that pull against each other.

- **Precision.** The car must end inside the slot, straight, within a few decimeters.
- **Interaction.** When another car appears, the car must slow down, wait, back off or squeeze past, even in the middle of its own maneuver.

Classical planners such as Hybrid A\* or TargetTree-RRT\* (T-ASE 2022) are very good at the first. In this paper Hybrid A\* ends 0.1 m from the slot center whenever it succeeds. But it plans against static obstacles only and follows the plan blindly, and here it collides in more than half of the episodes. Learned policies are the opposite: they react well but rarely get the last half meter right.

CoPark keeps a classical plan as the backbone and lets reinforcement learning (RL) learn only the reactive part. Its design rule is useful far beyond this paper: **hold on to the plan where the tolerance is tight (steering), and let go where it is loose (speed).**

For a parking stack the paper is worth a careful read for three reasons. It is the cleanest recent example of "planner for geometry, learning for interaction". It comes with an ablation that tests the design rule directly, including the reversed version. And its appendix gives every constant of the mechanism, so the yielding rule can be copied onto a classical stack without training anything.

## Before you read

- **Hybrid A\*, Reeds–Shepp and Stanley.** Hybrid A\* searches a map using only motions a car can really drive. A Reeds–Shepp curve is the shortest path between two poses for a car that can go forward and backward; planners use it as an "analytic shot" to reach the goal pose exactly. The Stanley controller is a path tracker: it looks at how far the car is from the path sideways (cross-track error) and how much its heading differs from the path's, and turns the two into a command. Together they form the classical "plan, then track" stack. **Open-loop** here means the plan is made once from static obstacles and then tracked, whatever the other cars do.
- **Self-play and PPO.** In self-play every car in the simulation is driven by a copy of the policy being trained. As the policy improves, so do its partners, and nobody has to script their encounters. PPO is the standard RL algorithm used for the update: run the current policy, see which actions led to more reward than expected, and make those a little more likely, in small safe steps.
- **Logits, log-priors and residual policies.** The policy picks one of 91 discrete actions. The network outputs one score (a **logit**) per action and a softmax turns the scores into probabilities. Adding the *log* of another distribution to the logits is the same as multiplying the two distributions, so "add a log-prior" means "multiply the network's opinion by the planner's opinion". A **residual policy** is a learned policy that corrects a fixed controller instead of replacing it, so it only has to learn the difference.
- **Longitudinal and lateral.** The longitudinal channel is acceleration (go, brake, reverse); the lateral channel is steering. A car can wait for another car with the first alone, and stay on its path with the second alone. The whole paper rests on treating the two differently.
- **Closed-loop, zero-shot, log replay.** A **closed-loop** test lets the method drive in a simulator and scores what really happens, including crashes; nothing is compared with a recorded trajectory. **Zero-shot** means the test lots were never used in training. **Log replay** means the other cars simply repeat what they did in the recording. **IDM** (Intelligent Driver Model) is a simple car-following rule that slows a car down when something is in front of it.

## The problem

The paper defines **reactive parking**: several cars share one lot, each drives from a random start to its own assigned slot, and each must keep reacting to the others the whole way, in the aisle and during the final maneuver.

![Figure 1. Top: four cars (A–D) head for their own slots and their paths cross. Bottom: the three kinds of encounter. (1) both cars are driving, (2) one is parking while the other drives past, (3) both are parking. The three labels in the middle are the three demands: sub-meter final precision, awareness of the other cars, and reacting during the maneuver itself. (From the paper.)](fig1.jpg)

A car **succeeds** when three conditions hold together for 5 consecutive steps (0.5 s):

```
distance to the slot center        ≤ 0.8 m
heading error to the slot axis     ≤ 10°     (nose-in and tail-in both count)
speed                              ≤ 0.35 m/s
```

The heading is compared modulo 180°, which is why driving in forward and backing in are both accepted. The "5 consecutive steps" clause means the car has to actually come to rest there, not roll through the slot. An episode also ends on a collision (with another car or with something static), on leaving the drivable area, or on a timeout.

Why is this hard? Figure 1 shows encounter type (3), where both cars are in the middle of a parking maneuver. Neither can simply "follow the lane and keep a gap": each has a multi-step maneuver to finish in a tight space, and each is in the other's way.

| Approach | How it works | Where it fails here |
|---|---|---|
| Open-loop classical planning (Reeds–Shepp, Hybrid A\* + Stanley) | Plan against static obstacles, then track | Excellent final pose, but blind to moving cars: 57–78% collisions here |
| Classical planning with a reactive controller (MA-MPC) | An MPC tracks the same path and avoids predicted positions of the other cars | Collisions fall to 10–20%, but the reference path still ignores the others and success stays below 60% |
| Imitation learning, hand-written rules | Copy logged parking, or script each encounter | Interaction data is scarce, and encounters are too many to script |
| Large-scale RL for road driving (GigaFlow, CaRL) | Learn from reward at scale | A multi-step reverse-in is hard to discover from reward alone; final error stays at 0.5 m |
| A rigid plan with RL on top | The plan gives precision | The car cannot leave the plan, so it cannot yield |

The last row is the real tension. A plan gives precision *because* it is fixed, and yielding requires leaving it. The paper's question is how to leave the plan just enough.

## Key idea

Put a **residual policy** on top of a **fixed plan-based prior**, and let the policy escape that prior **unevenly**, depending on how threatening the neighbors are.

- With nobody near, the policy is pulled toward the Hybrid A\* + Stanley command on both channels.
- As a neighbor closes in, a continuous **threat signal** rises. The pull on **acceleration** fades almost completely, so the policy can brake, hold or reverse. The pull on **steering** fades only a little, so the car stays aligned with the slot.

![Figure 2, panel (c). The core mechanism. Left: the threat signal grows when another car approaches the ego. Middle: the reward for imitating the plan goes up when it is safe and down under threat. Right: under threat the acceleration prior is mostly released (short blue bar) while the steering prior is mostly retained (long yellow bar). (From the paper.)](fig4.jpg)

Figure 2(c) is the whole idea in one picture. Look at the two bars on the right: they are the "strength of the plan" on each channel when a car is approaching. The acceleration bar is short, the steering bar is long.

**An analogy.** A driving instructor keeps a firm hand on the steering wheel but leaves the pedals to the student. The student decides when to stop, creep or back up for other cars; the instructor keeps the car on the line into the slot. On an empty road the instructor also calls out the speed. When traffic appears, the instructor only holds the wheel.

Why this split and not the reverse? In an aisle the *sideways* tolerance is tight (a slot is barely wider than the car), while the *timing* tolerance is loose (arriving three seconds later costs nothing). Yielding is almost purely a timing decision. The paper states the rule in general form: a prior should be anchored where the task's tolerance is tight and relaxed where it is loose.

| | Rigid plan + RL | Pure RL | CoPark |
|---|---|---|---|
| Steering near the slot | Follows the plan | Learned | Pulled toward the plan |
| Speed when a car approaches | Follows the plan | Learned | Free: the policy decides |
| Result | Precise, collides | Reactive, imprecise | Reactive and sub-meter |

Two more pieces complete the method. Because yielding and a coarse action grid leave the car slightly off at the end of the plan, the same policy keeps correcting its pose for a few more seconds (**terminal refinement**). And everything is trained together by **self-play**, with no reward that names a behavior such as "yield" or "queue".

## How it works

```flow
1. Plan offline | Hybrid A\*, static obstacles only, once per car: a route to a preparation pose plus a maneuver into the slot.
2. Observe and navigate | The policy reads five blocks of features and drives to the preparation pose. The prior is off.
3. Inject the prior | In the maneuver, a Stanley controller turns the plan into a target command that is added to the policy's logits.
4. Measure threat | Closing speed × distance decay over the 8 nearest cars, squashed to ρ in [0, 1].
5. Release unevenly | Acceleration prior × (1 − 0.95ρ), steering prior × (1 − 0.40ρ).
6. Refine at the end | Outside the tolerance, the same policy keeps correcting for up to 80 steps.
7. Train by self-play | All cars share one network; PPO for 4 × 10⁹ steps on six lots, from sparse to dense.
```

![Figure 2. The whole system. (a) Hybrid A* and a Stanley tracker are computed in advance for every car. (b) The Stanley command becomes a log-prior added to the residual actor's logits, only in the parking phase. (c) The threat signal releases the acceleration prior. (d) After the plan ends, the same actor keeps correcting the pose. (e) Training is multi-agent self-play with PPO, from sparse to dense lots. (From the paper.)](fig2.jpg)

Figure 2 is dense, so the panels are shown again, enlarged, at the step where each one matters.

**The setting.** Cars follow a bicycle model (the usual simplified car: one steerable front wheel, one rear wheel) and measure 3.2 m × 1.4 m with a 2.1 m wheelbase. The simulator, PufferDrive, runs at 10 Hz. Each car's state is its position, heading and speed.

### Step 1: Plan offline

**In:** the static map (drivable area, slots, static obstacles, lane graph), one car's start pose and its assigned slot.
**Out:** a navigation route and a maneuver trajectory, fixed for the whole episode.

For each car, Hybrid A\* with a Reeds–Shepp shot is run **once**, checking collisions against **static obstacles only**. The result has two parts.

- A **navigation route** along the lane graph from the start to a **preparation pose** near the slot: the spot from which the parking maneuver begins. The route is cut at equal distances into **subgoals**, which later give the policy a small reward each time it reaches one.
- A **maneuver trajectory** from the preparation pose into the slot. This is the geometric reference that the rest of the method leans on.

![Figure 2, panels (a) and (b), enlarged. Left (a): the map and the scene go into Hybrid A*, once per (scene, agent); out come a navigation route and, through the Stanley controller, the "offline priors". Right (b): the network reads five feature blocks (Ego, Partner, Road, Reward Cond., Tail). Its residual actor output is added (+) to the Stanley logit-prior, which passes a "Park phase gate" first, and the sum becomes the action logits. (From the paper.)](fig7.jpg)

Why leave moving cars out of the plan on purpose? Because nobody can know at planning time where they will be. The paper's split is explicit: the plan holds the geometry of the slot, and the learned part handles everything that moves.

The car switches from the **navigation phase** to the **maneuver phase** when it enters a small neighborhood of the preparation pose. The switch is one-way: once in the maneuver phase, it stays there.

### Step 2: Observe and navigate

**In:** the simulator state. **Out:** an observation for the policy and, during navigation, an action chosen without any prior.

The policy reads five blocks (the stacked boxes on the right half of Figure 7).

| Block | What it contains |
|---|---|
| Ego | The car's own kinematic state |
| Partner | The 8 nearest cars as oriented boxes, in the ego's frame |
| Road | Short line segments (polylines) for lane centerlines and lot boundaries around the ego |
| Reward conditioning | Two weights (w_g, w_c) that say how much this car cares about reaching the goal and about collisions (Step 7) |
| Tail | 10 normalized numbers: the closing threat, the clearance to static obstacles, three slot errors (along the slot, across it, heading), the Stanley target (acceleration, steering), the car's cross-track and heading error to the plan, and its signed speed |

Why 8 neighbors? The paper reports that 8 covers the 99th percentile of the number of nearby cars within observation range in the training scenes, and that larger values brought no measurable gain in pilot runs.

The **action** is one cell of a 7 × 13 grid: 7 acceleration levels times 13 steering levels, 91 actions in total. The grid is fixed by the simulator. Reading the axis labels of the paper's Figure 4, the acceleration levels run from −4.0 to +4.0 in steps of about 1.3, and the steering levels from −1.00 to +1.00 in steps of about 0.17 (the units are not printed).

During navigation the slot errors and the Stanley target in the tail block are set to zero, and no prior is added. The policy drives on its own, guided by rewards for progress along the lane graph, for reaching subgoals and for keeping a target speed band. This is ordinary self-play driving, the part that large-scale RL already does well.

### Step 3: Inject the prior

**In:** the maneuver trajectory and the car's current pose. **Out:** a reshaped action distribution.

Once the maneuver phase starts, a Stanley controller reads the maneuver trajectory and outputs a target command: a target acceleration â and a target steering δ̂. Each target becomes a Gaussian bump over its axis of the action grid, and the policy becomes

```
log π(a | s)  ∝  z(s, a)  +  α_acc(s) · log p_acc(a)  +  α_steer(s) · log p_steer(a)
                              (the last two terms only in the maneuver phase)
```

Symbol by symbol:

- `z(s, a)` is the network's own score for action a. This is the **residual**: what the network adds on top of the plan.
- `p_acc(a)` is a bell curve over the 7 acceleration levels, centered on the Stanley target â. `p_steer(a)` is the same over the 13 steering levels, centered on δ̂.
- `α_acc` and `α_steer` are **reliance scalars**: how strongly each bell curve counts. Both come from one base value α(s) that the network itself outputs, limited to the range 1.0 to 4.0.

In words: the probability of an action is the network's opinion, multiplied by the planner's opinion about its acceleration raised to the power α_acc, multiplied by the planner's opinion about its steering raised to the power α_steer. A larger α makes the bell curve sharper, so the plan counts more.

**A small numeric example.** The paper does not give the width of the bell curves, so take a toy width of one grid cell (toy numbers for illustration, not from the paper). Then an action's log-prior is −(distance in cells)² / 2. Suppose the Stanley target falls 0.3 cells from the nearest steering level.

| Steering level | Distance from target | log p | × α = 4 | Probability multiplied by |
|---|---|---|---|---|
| Nearest | 0.3 cells | −0.045 | −0.18 | 0.84 |
| Next one | 0.7 cells | −0.245 | −0.98 | 0.38 |
| Two further | 1.7 cells | −1.445 | −5.78 | 0.003 |
| Far side | 4.7 cells | −11.05 | −44.2 | practically 0 |

So at full reliance the plan leaves the network a real choice between the two cells next to the target and almost nothing else. The network can still shift the choice, because its own score z is added, but z is **bounded**: the paper notes this is so that the prior keeps its effect. The network can nudge; it cannot shout the plan down. (The bound itself is not given.)

Two details are easy to miss.

- **The Stanley controller never drives the car.** It writes nothing to the simulator. It only reshapes the distribution the policy samples from. That is the difference from a classical residual controller, where the learned part adds a correction to the controller's command.
- **The two channels have separate weights.** The related work the paper cites uses one global reliance scalar. Splitting it per channel is what makes the next two steps possible.

### Step 4: Measure threat

**In:** the positions of the 8 nearest cars at this step and the previous one. **Out:** one number ρ between 0 and 1.

```
threat  =  Σ over the 8 nearest cars j of   max(0, closing speed_j) × exp(−d_j / 4.5 m)

ρ       =  1 − exp(−threat / 1.0 m/s)
```

- `d_j` is the straight-line distance from the ego to car j.
- The **closing speed** is how fast that distance is shrinking (the paper writes it as the negative time derivative of d_j). If the gap is growing or constant, the car contributes zero.
- `exp(−d_j / 4.5 m)` is a range weight: 1 at zero distance, 0.37 at 4.5 m, 0.14 at 9 m.
- The second line squashes the sum into [0, 1]: 0 in an empty lot, approaching 1 in sustained dense traffic.

Numeric examples (the constants are the paper's; the situations are ours):

| Situation | threat | ρ |
|---|---|---|
| A car 1 m away, gap not shrinking | 0 | 0 |
| A car 4.5 m away, closing at 1 m/s | 1 × 0.37 = 0.37 | 0.31 |
| A car 2 m away, closing at 2 m/s | 2 × 0.64 = 1.28 | 0.72 |
| Two cars: 3 m away closing at 0.5 m/s, and 6 m away closing at 1.5 m/s | 0.26 + 0.40 = 0.65 | 0.48 |

Why this form? It needs no prediction model and no intent estimate: two consecutive observations are enough. It is continuous, so the policy's behavior changes smoothly instead of switching between "plan mode" and "yield mode". And it is zero for a car that is close but not approaching, so squeezing past a waiting car does not count as a threat.

Note also what it does **not** see (our reading). It uses straight-line distance, so a car closing in from the next aisle, behind a row of parked cars, counts the same as one in the ego's path. And two cars standing nose to nose, both stopped, produce no threat at all.

The same number is used three times: as a small penalty in the reward (−0.10 × threat at every step, which teaches the policy that closing in on others is undesirable in general), in the imitation reward, and in the release of the prior. The last two are Step 5.

### Step 5: Release unevenly

**In:** ρ. **Out:** new reliance scalars and a rescaled imitation reward.

**The asymmetric release** is one line:

```
α_c  =  α · (1 − κ_c · ρ)        with   κ_acc = 0.95,   κ_steer = 0.40
```

Here c is the channel (acceleration or steering) and κ_c is its **release rate**. At full threat (ρ = 1) the acceleration prior keeps 5% of its strength and the steering prior keeps 60%. The paper calls κ_acc ≫ κ_steer "the only design asymmetry".

Continue the numeric example of Step 3 with α = 4 and an action 1.7 cells away from the target on one axis (toy width again):

| | No threat (ρ = 0) | Full threat (ρ = 1) |
|---|---|---|
| Steering: α_steer | 4.0 | 2.4 |
| Steering 1.7 cells off: probability multiplied by | 0.003 | 0.03 |
| Acceleration: α_acc | 4.0 | 0.2 |
| Acceleration 1.7 cells off: probability multiplied by | 0.003 | 0.75 |

Under full threat, choosing an acceleration far from the plan (for example braking hard, or reversing while the plan says go) costs almost nothing, so the network's own logits decide. Choosing a steering angle far from the plan is still about 30 times less likely than staying on it. That is "free pedals, firm wheel" in numbers.

**The imitation reward.** The plan enters a second time, as a reward for acting like the Stanley command:

```
r_imit  =  0.20 · (1 − ρ) · w_trust · exp(−‖u − û‖ / 0.50)
```

- `u` is the command the policy chose and `û` the Stanley command, both scaled to [−1, 1] per channel. `‖u − û‖` is the distance between them. A perfect match gives the full reward; a distance of 0.5 gives 37% of it.
- `(1 − ρ)` turns the reward down under threat. With ρ = 0.72 at most 28% of it is left, so a policy that brakes for another car loses very little. In the paper's words, the imitation signal "never penalizes legitimate safety deviations".
- `w_trust` is a second gate between 0 and 1, a product of three factors:

```
w_trust  =  exp(−cross-track error / 1.5 m)            the car has drifted off the plan
          × sigmoid(20 /m × (static clearance − 0.35 m))   a static obstacle is too close
          × max(0, 1 − plan progress)                  the plan is nearly finished
```

Example: 0.3 m off the plan gives 0.82; 1.0 m of clearance gives 1.00 (at exactly 0.35 m it would be 0.5, at 0.2 m only 0.05, so this factor is nearly an on/off switch); halfway along the plan gives 0.5. The product is 0.41. Each factor names a situation in which copying the planner is no longer good advice: the car is not on the path the command was computed for, something static is in the way, or the plan is ending and the refinement of Step 6 takes over.

Why both a logit prior and an imitation reward? The paper does not ablate them separately. Our reading: the prior shapes what the policy *samples* from the first training step, and the reward teaches the *network itself* to agree with the plan when that is safe, so the two do not fight.

No reward targets a specific behavior such as yielding or queuing.

### Step 6: Refine at the end

**In:** a car whose plan has ended but which is still outside the tolerance. **Out:** up to 80 more steps (8 s) of corrections.

One pass along the plan rarely lands within tolerance. The paper names two causes: the action grid is coarse, and yielding pushes the car off the plan. So when progress along the plan has stalled and the car is still outside the tolerance, the per-step reward switches to

```
r_ref  =  0.25 · η · tanh( (previous distance to slot − current distance to slot) / η )
        + 0.08   if the pose is inside the tolerance and the speed is ≤ 0.35 m/s

with η = 0.10 m
```

The first term pays for getting closer to the slot center. The tanh makes it saturate: it can never exceed ±0.25 × 0.10 = ±0.025 per step, so one big jump is not worth more than steady progress. Moving 2 cm closer in one step pays 0.025 × tanh(0.2) ≈ 0.005. The second term is a **hold bonus**: 0.08 for every step the car sits inside the tolerance at low speed. It is more than three times the maximum of the first term, so once inside, standing still pays better than creeping further (our reading of the numbers). That matches the success rule, which needs 5 consecutive steps inside.

![Figure 2, panel (d), enlarged. Left: the car has finished its plan but is "not within tolerance" (red arrow: the remaining offset to the slot outline). Middle and right: the same residual actor, now under a different reward ("reward shaping"), keeps adjusting until the car sits inside the slot. (From the paper.)](fig8.jpg)

In Figure 8, note that there is no second network and no second controller: the box says "Residual actor", the same one as before. Refinement ends in success when the success rule holds, and in failure when the 80 steps are used up. The imitation reward is silent here, because its plan-progress factor has reached zero.

### Step 7: Train by self-play

**One network for everything.** A single set of weights is shared by all cars and both phases. The phase enters only as an input flag and through the gate on the prior. Training uses PPO with V-trace (a correction that lets PPO learn from slightly stale data) through the PufferLib library.

**The reward** has four groups.

| Group | Terms | When |
|---|---|---|
| Sparse, at the end | Success bonus; collision penalty; a bonus for the hand-over from navigation to maneuver | Once, on the event |
| Dense safety | −0.10 × threat; a penalty when closer than a margin to a static edge | Every step, both phases |
| Navigation shaping | Progress along the lane graph; subgoal bonus; a reward for staying in a target speed band | Navigation only |
| Maneuver shaping | Progress along the plan; the imitation reward; the refinement reward | Maneuver only |

A collision ends the episode for that car and removes it from the scene, so there is no "still in contact" penalty.

**Reward conditioning.** At the start of every episode each car draws two weights: w_g between 0.5 and 2.0 scales the goal-related rewards, and w_c between 0.5 and 3.0 scales the collision-related ones. The car sees its own weights as input. One network therefore learns a whole range of styles, from cautious to pushy, and the style can be chosen at test time by setting the two numbers (see Results). This follows the GigaFlow recipe.

**Scenes and scale.**

| Item | Value |
|---|---|
| Training lots | 6 hand-made layouts, expanded into 1,024 scenes |
| Occupancy tiers | 25%, 50%, 75% of slots filled with static parked cars; the densest tier is 50% of the scenes |
| Controlled cars | Up to 32 per scene |
| Episode length | 400 steps (40 s) in training; 1,800 steps (180 s) in evaluation |
| Budget | 4 × 10⁹ environment steps on 2 NVIDIA RTX A6000 GPUs, at about 120,000 simulator steps per second |

At that rate the run takes roughly nine hours of simulation (our arithmetic: 4 × 10⁹ / 120,000 ≈ 33,000 s). Start poses and slot assignments are drawn in advance under a reachability check, and each car's plan from Step 1 is computed for them.

The paper calls the occupancy setup a "sparse-to-dense curriculum". What it actually specifies is the three tiers and the 50% weight on the densest one; the exact schedule over training time is not given.

## Worked example

**Part 1. One threat, traced through the mechanism.** The formulas and constants are the paper's. The situation is toy numbers for illustration, not from the paper.

The ego is in the maneuver phase, backing along its plan. Its base reliance is α = 4. A car comes down the aisle: 2 m away, closing at 2 m/s.

| Quantity | Calculation | Value |
|---|---|---|
| Range weight | exp(−2 / 4.5) | 0.64 |
| threat | 2 × 0.64 | 1.28 |
| ρ | 1 − exp(−1.28) | 0.72 |
| Acceleration reliance | 4 × (1 − 0.95 × 0.72) | 1.25 (31% left) |
| Steering reliance | 4 × (1 − 0.40 × 0.72) | 2.84 (71% left) |
| Threat penalty this step | −0.10 × 1.28 | −0.128 |
| Imitation reward ceiling | 0.20 × (1 − 0.72) × w_trust | at most 0.056 |

Read it from top to bottom. A car is coming fast and is already close. The planner's speed advice now carries under a third of its normal weight, so the network's own logits can easily move the choice to "brake" or "reverse". The steering advice still carries 71%, so whatever the pedals do, the wheels keep following the planned arc. Deviating from the plan now costs at most 0.056 of imitation reward per step, while closing in costs 0.128 per step: the reward, too, says "deal with the car first".

A moment later the other car has passed and the gap grows. Closing speed is negative, threat is 0, ρ is 0, and both priors are back at full strength. The ego continues along the same arc from wherever it stopped.

**Part 2. One real episode from the paper.** The appendix shows what the policy sees and outputs at three moments of one training episode (same car, same scene). Each picture has the same layout: the bird's-eye view on the left; the partner boxes and map tokens the policy sees (top); the phase flag and the 10 tail numbers as bars (bottom middle); and the probability over the 7 × 13 action grid (bottom right), with the sampled action outlined in red.

![Figure 4, top row. Navigation at t = 2.0 s. Left: bird's-eye view; the ego is red, other controlled cars are blue, the target slot is the dashed yellow box. Bottom right: the policy's probability over the 7 × 13 action grid. It is spread widely; the sampled action (red outline) has probability 0.02. (From the paper.)](fig5.jpg)

![Figure 4, middle row. The maneuver starts at t = 17.0 s. The ego (red) has reached the preparation pose (star); the yellow line is the planned maneuver into the dashed slot. Bottom middle: the slot errors are now large (slot_long +0.76, slot_lat −1.00) and the Stanley steering target is −0.28. Bottom right: the probability has collapsed onto a few cells in the zero-acceleration row, just left of center. (From the paper.)](fig9.jpg)

![Figure 4, bottom row. Late maneuver at t = 23.0 s, same car. The ego is almost in its slot. The action distribution has collapsed onto a few cells; the sampled action has probability 0.35. (From the paper.)](fig6.jpg)

| Time | Phase | What the observation says | Policy output |
|---|---|---|---|
| 2.0 s | Navigation | 4 of 31 other cars in range. Slot errors and Stanley target are exactly zero. | Broad. Sampled action (acceleration −1.3, steering 0.00) has p = 0.02. |
| 17.0 s | Maneuver starts | 1 of 31 cars in range. Large normalized slot errors: +0.76 along the slot, −1.00 across, −0.47 heading. Stanley target: acceleration +0.01, steering −0.28. Threat 0. | A compact peak. Sampled action (acceleration 0.0, steering −0.17) has p = 0.18. |
| 23.0 s | Late maneuver | Slot errors nearly gone: −0.03 along, +0.12 across, +0.01 heading. Stanley target: acceleration +0.33, steering 0.00. Threat +0.09. | A sharp peak. Sampled action (acceleration +1.3, steering 0.00) has p = 0.35. |

The middle row is the most instructive. The Stanley steering target is −0.28, and the two brightest cells of the grid are the steering levels −0.33 and −0.17, the two neighbors of that target (read off the plot). That is the two-cell choice from the numeric example in Step 3, visible in a real distribution. The Stanley acceleration target is +0.01, and the bright cells sit in the zero-acceleration row.

While the prior is off (top row), the policy keeps its options open because traffic is uncertain. Once the maneuver starts, the log-prior concentrates the probability around the planned command and the network only has to nudge it. The paper describes the bottom row as "a near-deterministic forward step". The bars there also show a small non-zero threat (+0.09): one other controlled car (blue in the bird's-eye view) is nearby.

## Results

**Setup.** CoPark never trains on real lots. For testing, the authors replay two recorded datasets, Dragon Lake Parking (DLP) and DeepScenario Open 3D (DSC3D), in the simulator. Every recorded parking maneuver becomes one episode: the tested method drives that car to the slot where the human ended. Each method controls **one** car; the others are scripted in one of two ways. **Reactive** partners follow their recorded route with IDM and slow down for the ego. **Non-reactive** partners replay the recording regardless of the ego, which is harder because they never yield. Learned methods are averaged over 5 training seeds; the classical planners are deterministic.

**Metrics.** Success (SR), collision (Coll) and off-road (Off) rates are computed over all episodes. Final position and heading error (PErr, HErr) are computed over each method's *successful* episodes only. Path length and maneuver count (Manv) are diagnostics, not rankings.

**Baselines and how they were adapted.**

| Baseline | What it is here |
|---|---|
| Reeds–Shepp (RS) | Re-plans a Reeds–Shepp curve from the current pose to the slot at every step |
| Hybrid A\* + Stanley | The same planner CoPark uses for its prior, tracked by Stanley with no learned part |
| MA-MPC | An MPC on the same Hybrid A\* path, with the other cars as obstacles predicted at constant velocity |
| HOPE | A parking RL policy combined with Reeds–Shepp curves by action masking; a released checkpoint, trained on DLP-derived scenes |
| GigaFlow, CaRL | Two large-scale RL recipes, retrained by the authors on the same six lots with the same compute as CoPark |
| Diffusion Planner | An imitation-learning planner trained directly on DLP and DSC3D human demonstrations, so it is *not* zero-shot |

All methods act through the same 91-action grid; continuous commands are snapped to the nearest cell.

**DLP, reactive partners**

| Method | Success | Collision / off-road | Final error |
|---|---|---|---|
| Reeds–Shepp | 5.8% | 64.9% / 5.6% | 0.1 m, 0.8° |
| Hybrid A\* + Stanley | 11.2% | 57.6% / 1.2% | 0.1 m, 1.0° |
| MA-MPC | 58.5% | 10.2% / 0.5% | 0.2 m, 1.5° |
| HOPE | 24.8% | 38.2% / 1.5% | 0.2 m, 2.2° |
| GigaFlow | 50.8% | **3.8%** / 0.8% | 0.5 m, 5.5° |
| CaRL | 45.0% | 4.5% / 1.0% | 0.5 m, 6.0° |
| Diffusion Planner (trained on DLP) | 54.6% | 10.5% / 0.5% | 0.3 m, 2.5° |
| **CoPark** | **84.7%** | 4.1% / 0.0% | 0.4 m, 3.9° |

**DLP, non-reactive partners**

| Method | Success | Collision / off-road | Final error |
|---|---|---|---|
| Reeds–Shepp | 3.9% | 77.8% / 6.2% | 0.1 m, 1.0° |
| Hybrid A\* + Stanley | 8.0% | 66.7% / 1.5% | 0.1 m, 1.2° |
| MA-MPC | 49.0% | 16.5% / 0.7% | 0.2 m, 1.6° |
| HOPE | 19.8% | 45.1% / 1.8% | 0.2 m, 2.5° |
| GigaFlow | 47.8% | **5.2%** / 1.1% | 0.5 m, 5.8° |
| CaRL | 42.0% | 6.2% / 1.3% | 0.5 m, 6.3° |
| Diffusion Planner (trained on DLP) | 60.3% | 5.8% / 0.6% | 0.3 m, 2.7° |
| **CoPark** | **79.7%** | 6.0% / 0.0% | 0.4 m, 4.0° |

**DSC3D, reactive partners**

| Method | Success | Collision / off-road | Final error |
|---|---|---|---|
| Reeds–Shepp | 7.9% | 64.8% / 6.4% | 0.1 m, 0.6° |
| Hybrid A\* + Stanley | 6.9% | 59.7% / 1.8% | 0.1 m, 0.8° |
| MA-MPC | 46.8% | 13.0% / 0.8% | 0.2 m, 1.7° |
| HOPE | 8.4% | 52.6% / 2.5% | 0.3 m, 3.8° |
| GigaFlow | 45.5% | **3.3%** / 1.2% | 0.5 m, 5.8° |
| CaRL | 40.0% | 4.0% / 1.5% | 0.5 m, 6.2° |
| Diffusion Planner (trained on DSC3D) | 48.9% | 13.2% / 0.8% | 0.3 m, 2.5° |
| **CoPark** | **75.8%** | 3.5% / 0.0% | 0.4 m, 3.3° |

**DSC3D, non-reactive partners**

| Method | Success | Collision / off-road | Final error |
|---|---|---|---|
| Reeds–Shepp | 5.5% | 71.7% / 6.9% | 0.1 m, 0.7° |
| Hybrid A\* + Stanley | 4.9% | 65.7% / 2.1% | 0.1 m, 0.9° |
| MA-MPC | 38.5% | 19.5% / 1.1% | 0.2 m, 1.8° |
| HOPE | 6.5% | 58.3% / 3.0% | 0.3 m, 4.2° |
| GigaFlow | 41.9% | **5.5%** / 1.5% | 0.5 m, 6.0° |
| CaRL | 36.5% | 6.3% / 1.8% | 0.5 m, 6.5° |
| Diffusion Planner (trained on DSC3D) | 53.7% | 7.4% / 1.0% | 0.3 m, 2.7° |
| **CoPark** | **69.8%** | 5.8% / 0.0% | 0.4 m, 3.5° |

How to read these four tables:

- **CoPark leads on success in all four settings**: 84.7% / 79.7% on DLP (reactive / non-reactive) and 75.8% / 69.8% on DSC3D, 16–27 points above the next best method each time. The runner-up is MA-MPC on DLP-reactive and otherwise Diffusion Planner (48.9–60.3%), which was trained on these very datasets.
- **CoPark is never the best on collisions.** GigaFlow has the lowest rate in all four settings. CoPark stays within one point of it (0.2–0.8 points higher), and with non-reactive partners on DLP Diffusion Planner (5.8%) is also slightly below CoPark (6.0%). CoPark is the only method with 0% off-road everywhere.
- **Classical planners remain the most precise** (0.1 m) but collide constantly. Note that the final error is measured on successes only, so 0.1 m describes the 4–11% of episodes they survive.
- **Success, collision and off-road do not add up to 100%.** The rest are timeouts (the horizon or the refinement budget). By our arithmetic that is about 45% of episodes for GigaFlow on DLP-reactive: it rarely crashes, it just does not get into the slot. For CoPark it is about 11%.
- **DSC3D is harder for CoPark than DLP.** The paper's explanation: DSC3D mixes through-road segments with parking areas, while the training lots are pure parking layouts.
- **Why each baseline fails, according to the paper.** MA-MPC's reference path ignores the other cars and it has no multi-step reverse-in. HOPE was trained single-agent on DLP and collapses on DSC3D (8.4% / 6.5%). GigaFlow and CaRL do not discover the multi-step reverse-in within the budget. Diffusion Planner imitates humans but does not handle the consequences of its own actions on the others. CoPark's own failures concentrate in overcrowded aisles that need centimeter-level accuracy.

**Does it drive like people do?** (mean ± standard deviation over episodes)

| Source | DLP: path, maneuvers | DSC3D: path, maneuvers |
|---|---|---|
| Human demonstrations | 46.2 ± 14.3 m, 1.8 ± 0.7 | 28.9 ± 9.6 m, 1.7 ± 0.6 |
| CoPark | 47.6 ± 11.8 m, 1.7 ± 0.5 | 29.6 ± 7.6 m, 1.7 ± 0.5 |
| Diffusion Planner | 25.8 ± 8.0 m, 1.7 ± 0.4 | 19.8 ± 6.0 m, 1.7 ± 0.4 |
| GigaFlow | 43.8 ± 11.0 m, 1.1 ± 0.3 | 27.5 ± 7.5 m, 1.2 ± 0.3 |

CoPark's path length and maneuver count are within 1.4 m and 0.1 of the human averages. GigaFlow uses about one maneuver per episode: the paper's reading is that pure self-play only finds slots reachable in a single drive-in arc, while CoPark learns to reverse in. (The paper does not define how a "maneuver" is counted.)

**What each component adds (DLP, reactive)**

| Variant | Success | Collision | Position error |
|---|---|---|---|
| GigaFlow self-play | 50.8% | 3.8% | 0.5 m |
| + offline prior | 68.7% | 13.3% | 0.2 m |
| + asymmetric release | 78.3% | 3.9% | 0.5 m |
| + refinement (full CoPark) | 84.7% | 4.1% | 0.4 m |

- **The prior alone is dangerous.** It lifts success by 18 points and sharpens the final pose to 0.2 m, but collisions jump from 3.8% to 13.3%, because the policy now follows a plan that knows nothing about other cars.
- **The asymmetric release brings collisions back** to 3.9% and adds another 10 points of success. But the position error returns to 0.5 m: yielding pulls the car off the plan.
- **Refinement repairs part of that** (0.4 m) and adds 6 more points, with a slight rise in collisions that the paper attributes to grazing neighbors while correcting.

**Which direction of asymmetry? (DLP, reactive)** V–V is car-to-car, V–Stat is car-to-static.

| (κ_acc, κ_steer) | Success | Collision: total (V–V / V–Stat) |
|---|---|---|
| Symmetric (0.40, 0.40) | 70.5% | 11.8% (8.4 / 3.4) |
| Symmetric (0.70, 0.70) | 76.3% | 8.9% (5.2 / 3.7) |
| Symmetric (0.95, 0.95) | 78.2% | 7.6% (2.1 / 5.5) |
| Reversed (0.40, 0.70) | 69.3% | 11.4% (7.5 / 3.9) |
| Reversed (0.40, 0.95) | 66.8% | 14.4% (8.6 / 5.8) |
| Reversed (0.70, 0.95) | 73.5% | 9.7% (4.6 / 5.1) |
| Correct (0.70, 0.40) | 80.5% | 6.5% (4.2 / 2.3) |
| Correct (0.95, 0.70) | 81.4% | 6.4% (2.6 / 3.8) |
| Correct (0.95, 0.40), default | **84.7%** | 4.1% (2.4 / 1.7) |

- **Read the symmetric rows first.** Releasing both channels more (0.40 → 0.95) cuts car-to-car hits from 8.4% to 2.1%, because the car can yield, but raises hits on static obstacles from 3.4% to 5.5%, because the steering drifts off the plan. It is a trade, and success levels off at 70–78%.
- **The reversed rows are the worst.** Holding the speed and freeing the steering blocks yielding *and* lets the car drift: 66.8% at (0.40, 0.95).
- **Every "correct" row beats every other row on success.** The default nearly matches the best car-to-car rate (2.4% vs 2.1%) and has the lowest static rate (1.7%). The paper's conclusion: the direction of the asymmetry matters, not the amount of release.

**Tighter success criteria** (same rollouts, only the final check changes)

| Tolerance | DLP-reactive | DSC3D-reactive |
|---|---|---|
| 0.8 m, 10° (default) | 84.7% | 75.8% |
| 0.6 m, 8° | 80.5% | 71.8% |
| 0.4 m, 6° | 62.3% | 54.2% |
| 0.2 m, 4° | 28.4% | 23.6% |

The mean final error is 0.4 m, so a 0.4 m tolerance cuts through the middle of the error distribution. The paper says the 0.2 m row approaches the limit of the 91-action grid. Because the same rollouts are re-scored, these numbers are a lower bound on what a policy *trained* for a tighter tolerance could do (our reading): the policy stopped trying once it was inside 0.8 m.

**Noisy detections of the other cars** (DLP-reactive; Gaussian noise on each partner box at test time)

| Noise (position, heading) | Success | Collision (V–V / V–Stat) |
|---|---|---|
| None | 84.7% | 4.1% (2.4 / 1.7) |
| 0.10 m, 2° | 83.5% | 4.4% (2.7 / 1.7) |
| 0.25 m, 5° | 81.2% | 5.3% (3.5 / 1.8) |
| 0.50 m, 10° | 75.6% | 7.8% (5.6 / 2.2) |

Car-to-car collisions more than double at the highest noise, because the threat is computed from the noisy boxes. Collisions with static obstacles hardly move (1.7% → 2.2%), because steering is tied to a plan made from the static map, which the noise does not touch.

**Other partners, other styles (DLP)**

| Setting | Success | Collision |
|---|---|---|
| Partners: IDM, reactive (default) | 84.7% | 4.1% |
| Partners: log replay | 79.7% | 6.0% |
| Partners: CoPark itself | 80.4% | 3.6% |
| Style: aggressive (w_c = 0.5, w_g = 2.0) | 89.1% | 8.7% |
| Style: default (training mean, w_g = 1.25, w_c = 1.75) | 84.7% | 4.1% |
| Style: safety (w_c = 3.0, w_g = 0.5) | 75.3% | 2.0% |

- When every other car also runs CoPark, success drops 4.3 points (the partners now compete for the aisle instead of only slowing down) but collisions are the lowest of the three modes, because both sides yield.
- The two reward-conditioning weights work as a run-time dial on the same checkpoint: from 75.3% success at 2.0% collisions to 89.1% at 8.7%.
- **Occupancy sampling matters.** Replacing the three-tier setup with equal weight on the tiers drops DLP-reactive success from 84.7% to about 70.2%.

**Behaviors that emerged.** The paper shows four, all from the held-out datasets and none rewarded by name. In these pictures the ego is the star; blue is its past, green its future; dark orange boxes are other cars now, with their past and future as light orange trails; grey boxes are static; the red box is the target slot.

![Figure 3, panels (a) and (b). Left, reverse-yielding: the ego (star) has backed out along its aisle (blue trail behind it) so that an outgoing car (orange trail curving up to the left) can pass. Right, mid-maneuver yielding: the ego pauses partway into its slot (red box) while another car (orange) crosses in front of it. (From the paper.)](fig3.jpg)

![Figure 3, panels (c) and (d). Left, tight-corridor passing: the ego (blue past, green future) and an oncoming car (orange) pass each other in a narrow aisle. Right, queuing: the ego waits in line behind a slow car (orange) at a junction instead of pushing past. (From the paper.)](fig10.jpg)

In Figure 3(a) and (b) the interaction happens *during the parking maneuver*, which is what the asymmetric release is for: the ego changes its speed (stops, or backs out) and keeps its line. Panels (c) and (d) show the same responsiveness in ordinary navigation, where no prior is active and self-play alone is at work.

## Limitations

The authors state these:

- **Compute.** At most 32 controlled cars per scene, and no broad hyperparameter sweeps.
- **It needs the offline prior**, and the 91-action grid limits precision. A continuous action space would tighten the final error.
- **Simulation only.** A real car would need a passive safety layer.

What we notice in addition:

- **"Parked" is defined loosely.** 0.8 m is more than half the width of the 1.4 m car. At 0.2 m and 4°, closer to what a real slot needs, success is 28.4%.
- **Small cars.** 3.2 m × 1.4 m is far smaller than a normal sedan, so slots are relatively roomy.
- **The prior is computed once, from static obstacles.** If a car blocks the planned maneuver for long, nothing replans. The paper's own failure analysis points at overcrowded aisles.
- **Perfect ego and slot pose.** The noise test perturbs only the partners. The static map, the slot pose and the ego pose are exact.
- **One ego against scripted partners.** The headline numbers control a single car per episode. The all-CoPark test exists only for DLP.
- **The threat is a simple formula.** Straight-line distance and closing speed, with no notion of who is in whose path (see Step 4).
- **The RL baselines are not at their original scale.** GigaFlow and CaRL are re-implemented on the same six maps with the same compute as CoPark, so "large-scale RL" means the recipe, not the original budget.
- **Missing details.** We found no code link, no number of evaluation episodes, no network size, no PPO hyperparameters, no width for the Gaussian priors and no bound for the residual logits. The six training layouts are not shown.

## Questions you might have

**Q. Why not simply replan Hybrid A\* whenever another car gets in the way?**
The paper's baselines come close to this and show the cost. Reeds–Shepp replanning at every step still collides in 65–78% of episodes, because each new plan again ignores moving cars. MA-MPC adds the other cars as predicted obstacles and reaches 58.5%, but the paper says its reference path is still blind to partners and it cannot do a multi-step reverse-in. A planner that searches in space and time against predicted trajectories is not among the baselines, so the paper does not answer that comparison.

**Q. How is this different from GigaFlow?**
CoPark *is* the GigaFlow recipe (self-play, PPO, per-agent reward conditioning) plus three additions, and the component table shows each one: the plan as a logit prior (+18 points of success, but collisions triple), the threat-based asymmetric release (collisions back to baseline, +10 points), and terminal refinement (+6 points). Without them, self-play in a parking lot plateaus near 50% and uses about one maneuver per episode.

**Q. Is the yielding learned or hand-coded?**
Both, in different places. The threat formula and the release rates (0.95, 0.40) are hand-set. What the car *does* with the released acceleration channel (brake, wait, back out, how long) is learned by self-play, and no reward names those behaviors. The base reliance α is also learned, within 1.0–4.0.

**Q. What happens when the other car is not approaching but simply sits in the way?**
Then the threat is zero and both priors stay at full strength (Step 4). The policy still sees the car's box and can use its bounded residual logits, and the static-clearance and collision terms still apply, but the mechanism that frees the acceleration channel is not triggered. The paper does not analyze this case. Our reading is that a long blockage is exactly where a fixed, never-replanned prior is weakest.

**Q. Does a policy trained against copies of itself work with other drivers?**
In this evaluation, yes. It is tested against IDM partners (84.7%), against log replay that never yields (79.7%) and against copies of itself (80.4%), and stays ahead of every baseline in all of them. None of these is a real human reacting in real time, though.

**Q. Where does the precision really come from?**
From the plan, not from the network. Adding the prior alone takes the position error from 0.5 m to 0.2 m. The asymmetric release gives some of that back (0.5 m) and refinement recovers part of it (0.4 m). The classical planners, when they do not crash, are at 0.1 m. So CoPark buys its reactivity with about 0.3 m of final error.

**Q. What would I need to run this myself?**
The PufferDrive simulator, a Hybrid A\* planner with Reeds–Shepp shots, a Stanley tracker, the constants in the appendix (all quoted in this post), and a budget of 4 × 10⁹ steps on two A6000-class GPUs. The DLP and DSC3D conversions and the code are not linked in the paper, and several training details are missing (see Limitations), so an exact reproduction would need guesses.

## Practical lens

**Where it fits a parking stack.** This is the learning paper closest to the philosophy of TargetTree-RRT\*: a geometric planner owns precision and something else handles the rest.

- CoPark's prior is Hybrid A\* with a Reeds–Shepp shot, so its curvature jumps, and Stanley tracks it on a coarse grid. A continuous-curvature path from a planner such as TargetTree-RRT\* is a natural replacement and may leave less terminal error to repair. That is a hypothesis, not a result of the paper.
- CoPark commits to one preparation pose and one maneuver. TargetTree-RRT\* replaces the goal with a tree of pre-built paths into the slot, which could offer alternative maneuvers when the first is blocked, exactly where a single fixed prior is weakest.

The bigger lesson is the **asymmetry**. "Keep the path, free the speed" is path–velocity decomposition, now backed by an ablation showing that the reverse choice is the worst. For a narrow-space planner (T-ASE 2025) it suggests a clean split: the planner fixes the path, and a separate layer, learned or rule-based, controls only the speed profile and the waiting.

**What would break on a real car.**

- **Tolerance.** A real slot needs something like 0.2 m and 4°, where CoPark succeeds 28% of the time. Geometric parking planners already produce that geometry; the open question is how to keep it while reacting.
- **State estimation.** Ego and slot pose are exact here. In an indoor garage the slot frame comes from AVM slot detection plus SLAM, and both drift. Steering is robust to partner noise because the plan is trusted; if the plan is built in a wrong frame, that trust becomes a liability.
- **Stale prior.** In a narrow aisle a blocking car can force a completely different maneuver. A real-time replanner would have to regenerate the prior.
- **Vehicle size and action grid.** The policy was trained for a 3.2 m × 1.4 m car and a 91-cell action grid. A full-size car with continuous steering is a different plant; the trained weights would not carry over, only the design.

**What you could try in a week.** Test the asymmetry with no RL at all. In a parking simulator, follow a TargetTree-RRT\* path with a standard path tracker, compute the paper's threat signal (4.5 m decay, 1.0 m/s squash), and scale only the speed command by (1 − ρ), allowing a stop or a short reverse along the same path. Compare success, collisions and final error against a fixed speed profile and against stop-and-replan. If most of CoPark's gain already shows up, the expensive self-play is optional.

**Paper opportunity.** "Precision-preserving reactive parking." A continuous-curvature planner owns the lateral channel and replans, or switches to another branch of the target tree, when the threat persists; a learned longitudinal policy handles yielding. Evaluate at a strict tolerance such as 0.2 m and 4° on the same DLP/DSC3D replay protocol, so the numbers are directly comparable. Adding ego and slot localization noise would connect it to robust SLAM.

## Key terms

- **Reactive parking**: several cars park in one lot at once and must respond to each other throughout.
- **Self-play**: training in which all other agents are copies of the policy being learned.
- **Residual policy**: a learned correction on top of a fixed controller or prior.
- **Logit prior**: a fixed log-probability added to the network's action scores, pulling the policy toward a reference action.
- **Reliance scalar (α)**: the weight of the logit prior; one per channel, reduced by the threat.
- **Partner threat (ρ)**: a number between 0 and 1 that grows when nearby cars approach quickly and closely; it sets how much of the prior is released.
- **Longitudinal / lateral channel**: the speed part and the steering part of an action.
- **Terminal refinement**: extra closed-loop steps after the plan ends, rewarded for closing the remaining distance to the slot and holding still inside the tolerance.
