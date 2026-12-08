> **TL;DR** SEG-Parking learns to park from a fixed log of 300 slightly noisy Hybrid A\* + LQR drives, with no trial and error during training. The policy maps LiDAR distances straight to pedal, steering and gear. With conservative offline RL it succeeds in 92–98% of CARLA trials, waits when an oncoming car has priority, and keeps working on slots it never trained on, where behavior cloning crashes in over 90% of runs.

| At a glance | |
|---|---|
| **Task** | Park a car in a lot where another car may be using the same aisle |
| **Input → output** | Last K LiDAR scans (as distance rings) + target pose + speed → acceleration, steering, gear |
| **Core idea** | Log a noisy classical planner, then train with Conservative Q-Learning so the policy never trusts actions the log does not contain |
| **Tested on** | CARLA Town04 parking lot, 3 interaction types, 48 episodes per setting |
| **Headline result** | 92–98% success on unseen slots, where BC gets 2–6% and TD3-BC 19–40% |
| **Code** | Promised "after the paper is accepted"; no link in the paper |

## Why this paper

Most parking planners, including TargetTree-RRT\* and Hybrid A\*, work in two steps: plan a geometric path, then hand it to a tracking controller. In a static lot this is hard to beat. It gets awkward when another car drives down the same aisle. You replan, wait, replan again, and the rule for "who goes first" lives in a separate piece of logic outside the planner.

This paper asks whether one learned policy can handle the path, the timing and the interaction together. It also tries to avoid the usual cost of reinforcement learning, where the car has to crash thousands of times in a narrow lot before it learns anything.

It is also a good first paper on offline RL for driving. The setup is small, the baselines are standard, and the results show clearly why "copy the expert" and "learn from a fixed dataset with rewards" are not the same thing.

## Before you read

Five ideas are enough to follow the paper.

- **The classical stack (Hybrid A\* + LQR).** Hybrid A\* is a search over the map that only expands motions a car can really drive (limited steering, forward and reverse). It returns a collision-free path. LQR is a feedback controller that turns "follow this path" into steering and pedal commands. In this paper the pair plays the role of the **expert**.
- **Reinforcement learning (RL) in one line.** At every step the agent sees a **state**, picks an **action** and receives a **reward**. The goal is to collect as much reward as possible over the whole episode, where later rewards are discounted by a factor γ per step (here γ = 0.95).
- **Q-value.** Q(s, a) answers "if I take action a in state s and behave well afterwards, how much total reward will I collect?" If Q is right, the best policy is simply "pick the action with the highest Q". Q is learned with the **temporal-difference (TD)** rule: the value now should equal the reward now plus the discounted value of the next state.
- **Behavior cloning (BC).** The simplest way to learn from demonstrations: supervised learning from the state to the expert's action. It never looks at the reward, so it cannot tell a good demonstration from a bad one.
- **Offline RL.** RL from a fixed log, with no new driving during training. The danger is this: for an action that never appears in the log, nothing corrects its Q-value. The network may guess far too high, and the policy then picks exactly that action. This is called **extrapolation error** (or overestimation). In online RL the agent would try the action, see the crash, and fix the estimate. Offline, it never gets the chance.

## The problem

There are three standard ways to learn parking, and each has a catch.

| Approach | How it learns | The catch in a parking lot |
|---|---|---|
| Imitation learning (BC) | Copies an expert | Only as good as the demonstrations. Once the car drifts into a state the expert never visited (covariate shift), small errors snowball. |
| Online RL | Trial and error with reward | In a narrow aisle almost every random action ends in a collision, and the big reward comes only when the car is parked. Training is slow and needs a huge number of samples. |
| Naive offline RL | Q-learning on a fixed log | Overestimates actions the log does not contain, then chooses them. In parking those are usually the ones that hit something. |

Earlier RL parking work has a second weakness the paper points out: many methods output waypoints, which still need a tracking controller, and the tracking error grows in tight maneuvers. This paper outputs the controls directly.

The paper then adds interaction on top. Besides the **ego vehicle (EV)**, an **opposite vehicle (OV)** may enter the same aisle from the other end. That gives three task types.

![Figure 3. The three task types, seen from above. Left (type i): the EV parks alone. Middle (type ii): the OV waits (dot) and the EV goes first (arrow). Right (type iii): the OV goes first and the EV has to wait. (From the paper.)](fig3.jpg)

- **Type i**: no OV. Plain parking.
- **Type ii**: the OV has low priority. It waits, and the EV parks first.
- **Type iii**: the OV has high priority. The EV must wait until the OV has parked.

One network has to handle all three, and its input has no flag saying which type it is in. It has to work that out from how the LiDAR scan changes over time.

## Key idea

Make a cheap dataset with a classical planner, then learn a policy that is **allowed to be better than the data but never far from it**.

1. **A noisy expert.** Drive with Hybrid A\* + LQR, but 20% of the time replace the expert action with a random one. The log now contains good maneuvers, mistakes, and what the expert did right after a mistake.
2. **Pretrained eyes.** Train the perception encoder first with plain behavior cloning, so it learns which obstacles matter for driving before any RL starts.
3. **Conservative Q-Learning (CQL).** Train the policy with an offline RL method that pushes *down* the value of actions the dataset does not support. The policy can stitch together the good parts of many noisy runs, but it is discouraged from inventing moves nobody has tried.

**An analogy.** Imagine learning to park from a driving instructor's dashcam archive, where the instructor sometimes fumbled.

| Student | What they do with the archive | Result |
|---|---|---|
| BC | Copies everything, fumbles included | Mediocre, and lost in any new situation |
| Naive offline RL | Daydreams about stunts the archive never showed | Crashes |
| CQL (this paper) | Keeps the good habits, skips the fumbles, distrusts every move that was never tested | Parks |

**Why add noise at all?** A perfect expert only shows the perfect line, so the log has no example of what to do when the car is 30 cm off. The paper wants a log that is "predominantly expert-driven but occasionally exploratory", and expects the agent to succeed by joining the successful segments together.

## How it works

The whole pipeline at a glance:

```flow
1. Define state and action | LiDAR distance rings + target pose + speed in; one of 242 discrete (acceleration, steering, gear) actions out.
2. Collect data | Hybrid A\* + LQR drives in CARLA, with 20% random actions. 100 episodes for each of 3 task types.
3. Encode the scene | A goal-conditioned encoder turns scans and target pose into one latent vector z.
4. Stage I: pretrain the encoder | Behavior cloning for 20 epochs: predict the logged action from the state.
5. Stage II: conservative Q-learning | CQL for 80 epochs trains two Q networks and the policy. The encoder keeps learning, but 10× slower.
6. Drive | At every control step the policy outputs one action. No planner and no expert at run time.
```

![Figure 1. Top left: the dataset comes from a noisy expert (Hybrid A* + LQR mixed with random actions by ε-greedy). Top right: Stage I pretrains the state encoder, Stage II trains the policy and value networks. Bottom left: the encoder turns LiDAR distances and the target pose into one latent state z. Bottom right: z and the ego motion feed the policy (top) and the two Q networks (bottom). (From the paper.)](fig1.jpg)

### Step 1: Define state and action

**State.** There are no camera images. The state has three parts.

- An **obstacle distance sequence**: the last K LiDAR scans, each reduced to a single vector d, where d[i] is the distance to the nearest obstacle along angle i·δψ around the car. Picture the bars of a parking-sensor display, but in a full 360° ring. The paper does not give K or the angular resolution δψ.
- The **target pose**: Δx, Δy and Δψ (heading difference) from the car to the slot, in the car's own frame.
- **Ego motion**: speed and acceleration.

**Action.** A triple (acceleration, steering, gear), each scaled to [−1, 1]. Acceleration and steering are each cut into 11 evenly spaced levels (−1, −0.8, …, 0.8, 1), and gear has 2 values (forward, reverse). That gives 11 × 11 × 2 = 242 discrete actions. Gear is part of the action, so the policy itself decides when to shift into reverse.

Why discrete? CQL needs to compare the logged action against "other candidate actions". With a finite grid, "other actions" is a concrete list.

### Step 2: Collect data with a noisy expert

At each step Hybrid A\* + LQR proposes a continuous command ã. The behavior policy then does this:

```
with probability 1 − ε:  take a* = the grid action closest to ã   (expert)
with probability ε:      take a′ = a uniformly random grid action (exploration)
```

Here ε = 0.2. So four steps out of five follow the expert, and one in five is a random jolt. After a jolt, the expert's next commands pull the car back toward the path, and those recovery moves are logged too.

Every step is stored as a transition (state, action, reward, next state, parked?). The last item is a flag that is 1 when the car has reached a correctly parked pose.

![Figure 2. The CARLA Town04 parking lot. The EV starts somewhere in the red box and parks in a red hatched slot (S15 or S16). The OV starts in the blue box and parks in a blue hatched slot (S17 or S18). All other slots are occupied. (From the paper.)](fig2.jpg)

In Figure 2, the two central rows have 16 slots each (S1–S32). The EV starts at a random position inside a 12.0 m × 2.5 m box at the west end of the aisle, facing east, and targets S15 or S16. The OV, when present, starts in a box of the same size at the east end, facing west, and targets S17 or S18. Every other slot holds a parked car. An episode ends when the EV is parked within tolerance or collides. There are 100 episodes per task type, 300 in total.

### Step 3: Encode the scene

The encoder (bottom left of Figure 1) has three branches.

- **Temporal branch.** The K scans are subtracted pairwise to give K − 1 difference vectors, which go through an MLP and an LSTM. Subtracting scans highlights what changed, which is how the network can notice that the other car is moving or standing still.
- **Spatial branch.** The current scan goes through another MLP. This is the layout right now.
- **Goal branch.** The target pose goes through a small projection layer.

A multi-head cross-attention block then uses the goal feature as the **query** and the temporal and spatial features as **key and value**. In attention, the query decides what to look for and the keys decide what is on offer. So in plain words the encoder answers "given where I want to go, which obstacles matter right now?" Its output is the latent state z.

The policy and Q networks are plain MLPs with ReLU. The policy takes z and the ego motion and outputs an action through a tanh, so each component lands in [−1, 1]. Two Q networks take z, the ego motion and an action, and each outputs one number.

### Step 4: Stage I, pretrain the encoder

A small action head f is attached to the encoder φ and the pair is trained with the behavior cloning loss:

```
L_BC = ‖ f(φ(s)) − a ‖²        averaged over logged (s, a)
```

In words: from the state alone, predict the action that was logged. The goal is not a good policy yet. It is an encoder that already "looks at" the things that drive decisions, which makes the later RL stage start from useful features instead of noise. This runs for 20 epochs with learning rate 1e-4. The action head is thrown away afterwards.

### Step 5: Stage II, conservative Q-learning

This is the heart of the method. Each Q network is trained with a loss that has two parts.

```
L_Q =  ( Q(s, a) − [ r + γ · min(Q₁, Q₂)(s′, Π(s′)) ] )²
     + α · ( τ · log Σ_a′ exp(Q(s, a′) / τ)  −  Q(s, a) )
```

**Part 1, the TD term (first line).** (s, a, r, s′) is one logged transition. The bracket is the target: the reward received, plus γ times the value of the next state. The value of the next state is evaluated at the action the current policy would take there, Π(s′), and the smaller of the two Q networks is used. Taking the minimum of two estimates is a standard guard against optimism. Π means the policy's continuous output snapped to the nearest of the 242 grid actions (as in Wolpertinger training).

**Part 2, the conservative term (second line).** The sum runs over a set of candidate actions a′: some random ones and some proposed by the current policy. `τ · log Σ exp(Q/τ)` is a "soft maximum": it is roughly the largest Q among the candidates. The term therefore says: *make the largest candidate Q small, and make the Q of the action that was really logged large.* α sets how strong this is. The paper uses α = τ = 1.

A two-line numeric example. Suppose three candidates have Q = 8, 5 and 11, and the logged action is the first one.

- Soft maximum = log(e⁸ + e⁵ + e¹¹) ≈ 11.05. Penalty = 11.05 − 8 = 3.05. The gradient pushes the 11 down and the 8 up.
- After training, say Q = 8, 5 and 2. Soft maximum ≈ 8.05, penalty ≈ 0.05. Nothing left to push: the logged action is already the best one.

So an action only keeps a high Q if the data backs it up, either directly or through the TD term from transitions that were really observed.

The policy π is then updated to pick actions with high Q:

```
maximise   min(Q₁, Q₂)(s, π(s))        averaged over logged states s
```

Stage II runs for 80 epochs with batches of 256 transitions and Adam. Learning rates are 1e-4 for the policy, 3e-4 for each Q network, and 1e-5 for the encoder, ten times smaller than in Stage I, so the pretrained features move slowly.

**The reward** that Q is built from has four terms, r = r_g + r_p + r_c + r_u.

| Term | Formula | What it is for |
|---|---|---|
| Goal r_g | +c_g when the car stops inside the pose tolerance, else 0 | Finishing the job |
| Progress r_p | exp(−λ · d / d_total), every step | A signal at every step, not only at the end |
| Collision r_c | −c_c on any collision, else 0 | Safety |
| Unsafe action r_u | −c_u when ‖a − a*‖ ≥ ε_a, else 0 | Staying near sensible behavior |

In the progress term d is the SE(2) distance (position and heading together) from the current pose to the target, and d_total is that distance at the start. So r_p starts at exp(−λ) and rises to 1 as the car arrives. The unsafe-action term compares the chosen action with the expert action a* for that state. The paper does not give the values of λ, c_g, c_c, c_u or ε_a.

### Step 6: Drive

At run time only the encoder and the policy are used. Each control step: build the distance vectors from LiDAR, compute the target pose in the car frame, run the network, snap the output to the grid, apply acceleration, steering and gear. The Q networks, the planner and the LQR are not needed.

## Worked example

**Part 1. Why conservatism matters.** Toy numbers for illustration, not from the paper. The car is beside its slot. In similar states the log contains two kinds of actions, and a third kind never appears.

| Action | In the log? | What really happens | Naive offline Q | Q with CQL |
|---|---|---|---|---|
| Reverse, steer right | Often | Parks | 8 | 8 |
| Forward, straight | Sometimes | Wastes time | 5 | 5 |
| Reverse, full left | Never | Hits the neighbor car | 11 (a blind guess) | 2 |

With naive Q-learning nothing in the data contradicts the guess of 11, so the policy picks the crash. Worse, the TD rule copies that 11 backwards into earlier states, so the error spreads. CQL lowers the values of actions the data does not back up, so "reverse, steer right" wins. This is the same arithmetic as the numeric example in Step 5. The real problem is the same thing with 242 actions and thousands of states.

**Part 2. A real episode from the paper.** Task type iii, target slot S11, which was never a target during training.

![Figure 5. A type iii episode on the unseen slot S11. Top: bird's-eye view with the EV path colored by speed (green forward, blue reverse). Bottom: third-person view. The EV waits until the OV has parked (13.5 s), drives to the turning point (29.7 s) and backs in (34.4 s). (From the paper.)](fig5.jpg)

Follow the five frames of Figure 5 from left to right.

| Time | What the EV does | Our reading of its input |
|---|---|---|
| 0.2 s | Stands at the west end. The OV is at the east end. | The scan differences show something moving ahead. |
| until 13.5 s | Stays still while the OV drives in and parks. | The aisle is not free yet, so acceleration stays near zero. |
| 13.5 s | Starts to move. | The OV has stopped. The scan differences go quiet. |
| 29.7 s | Reaches the turning point near the slot. | Δx, Δy, Δψ now call for a reverse maneuver. |
| 29.7 → 34.4 s | Shifts to reverse and backs in for 4.7 s. | Gear is just another output of the policy. |
| 34.4 s | Parked in S11. | |

The policy contains no rule like "if the OV has priority, wait". Waiting comes out of the same network that steers, learned from logged drives in which the expert waited.

## Results

All tests are closed-loop in CARLA. For each task type there are 24 episodes per target slot with different start positions, so each cell below covers 48 episodes and one episode is worth 2.1 points. The time limit is 45 s for types i and ii and 60 s for type iii.

The paper sorts every episode into one of four outcomes, which add up to 100%:

- **Success (TSR)**: final position error under 1.2 m and heading error under 15°, no collision, no timeout.
- **Target failure (TFR)**: the car stopped without colliding or timing out, but outside those tolerances.
- **Collision (CR)** and **timeout (TR)**.

The baselines: **SAC** is a standard online RL algorithm, here simply run on the fixed log (so it has no protection against overestimation). **SAC-N** uses 20 Q networks and penalizes actions on which they disagree. **BC** copies the log. **TD3-BC** is RL with an extra "stay close to the logged action" term in the policy loss.

**Slots used in training (S15, S16)**

| Method | Success % (i / ii / iii) | Collision % (i / ii / iii) |
|---|---|---|
| SAC, run offline | 2.1 / 0 / 0 | 33.3 / 33.3 / 93.8 |
| SAC-N | 37.5 / 45.8 / 45.8 | 18.8 / 4.2 / 45.8 |
| BC | 60.4 / 62.5 / 66.7 | 20.8 / 20.8 / 22.9 |
| TD3-BC | 75.0 / 85.4 / 72.9 | 2.1 / 0 / 22.9 |
| **SEG-Parking** | **97.9 / 91.7 / 97.9** | 0 / 4.2 / 0 |

**Slots never used in training (S11, S12)**

| Method | Success % (i / ii / iii) | Collision % (i / ii / iii) |
|---|---|---|
| SAC, run offline | 2.1 / 6.3 / 2.1 | 87.5 / 83.3 / 95.8 |
| SAC-N | 47.9 / 58.3 / 16.7 | 45.8 / 18.8 / 81.3 |
| BC | 2.1 / 4.2 / 6.3 | 97.9 / 93.8 / 93.8 |
| TD3-BC | 18.8 / 39.6 / 20.8 | 81.3 / 58.3 / 79.2 |
| **SEG-Parking** | **91.7 / 91.7 / 97.9** | 8.3 / 4.2 / 2.1 |

**Accuracy and time of SEG-Parking** (episodes without collision or timeout)

| Slots | Position error m (i / ii / iii) | Heading error ° (i / ii / iii) | Parking time s (i / ii / iii) |
|---|---|---|---|
| Training slots | 0.58 / 0.48 / 0.53 | 8.7 / 7.9 / 10.5 | 26.2 / 26.2 / 41.0 |
| Unseen slots | 0.30 / 0.27 / 0.36 | 6.5 / 4.2 / 7.2 | 22.1 / 24.2 / 36.3 |

How to read these tables:

- **Plain SAC run offline almost never succeeds (0–6%).** On the training slots, most of its non-colliding runs end as "target failure" (65% in types i and ii): the car stops somewhere, with a mean position error of 1.6–1.8 m. Overestimation is a real failure, not a textbook worry.
- **BC is mediocre even on the training slots**: 60–67% success, with 10–19% of runs timing out. It copies the random 20% of the log along with the good 80%, because it never sees the reward.
- **The unseen slots are the headline.** BC collapses to 2–6% success with 94–98% collisions, and TD3-BC drops to 19–40%. SEG-Parking stays at 92–98%. The paper attributes the collapse to distribution shift: the baselines reproduce the motion they saw rather than react to the geometry in front of them.
- **It waits when it should.** In type iii the EV stands still until the OV has parked (Figure 5). In type ii it drives straight to the turning point at 21.6 s, shifts to reverse and backs in within 4.9 s (Figure 4).
- **Aggressive is not better.** SAC and SAC-N finish faster on average but collide more and end further from the slot. The paper reads this as them choosing more aggressive actions.
- **Time.** SEG-Parking is close to TD3-BC (27–41 s on training slots) and much faster than BC (38–52 s).

![Figure 4. A type ii episode on slot S15. The OV (blue) waits. The EV (red) drives straight, reaches the turning point at 21.6 s, shifts to reverse and is parked at 26.5 s. The color bar on the right gives speed: green is forward, blue is reverse. (From the paper.)](fig4.jpg)

## Limitations

- **Simulation only.** One parking lot, one start region, and target slots from a set of four. "Generalization" here means a slot a few places further along the same aisle.
- **A loose success threshold.** 1.2 m and 15° is generous. A car 50 cm off the slot center with a 10° heading error is not parked in a real garage.
- **A small evaluation.** With 48 episodes per cell, the gap between 91.7% and 97.9% is three episodes.
- **The expert's own score is missing.** The paper does not report how often plain Hybrid A\* + LQR succeeds on the same tests, so we cannot tell whether the policy matches, beats or trails its teacher.
- **Perfect localization is assumed.** The state is a 2D distance vector from LiDAR plus an exact target pose. There is no camera, no AVM and no slot detection.
- **Scripted interaction.** The OV follows a fixed priority rule, so "interaction" means wait or go, not negotiation.
- **The expert is still needed for training.** The unsafe-action penalty compares against the expert action.
- **Missing details.** K, the scan resolution, the reward constants, network sizes and inference time are not given. There is no study of the noise rate ε or the CQL weight α, and no ablation of the encoder pretraining.

## Questions you might have

**Q. If Hybrid A\* + LQR can already park, why learn a policy at all?**
The classical stack plans a path and tracks it, and the "wait or go" logic for the other car sits outside the planner. The learned policy reacts at every control step from raw LiDAR distances and handles path, timing and yielding in one network. Whether it actually parks better than its teacher is unknown, because the paper does not report the expert's success rate.

**Q. Why not just train RL online in the simulator?**
In a narrow lot almost every exploratory action ends in a collision, and the main reward arrives only at the very end, so online RL needs a very large number of episodes. Offline RL reuses 300 logged drives. It is also closer to how real-world data arrives: you can record a planner or a human driving, but you cannot let a real car explore by crashing.

**Q. TD3-BC also "stays close to the data". Why does CQL do so much better here?**
They restrain different things. TD3-BC adds a term to the *policy* loss that pulls the chosen action toward the logged one, but its Q-function can still be wrong for unseen actions. CQL changes the *Q-function* itself, lowering the value of unsupported actions. The paper's results (19–40% vs 92–98% on unseen slots) say the second works better in this task; it does not analyze why, beyond saying TD3-BC "fails to strike an effective balance" between optimization and imitation.

**Q. BC copies an expert that does not crash. Why does BC crash 94–98% of the time on new slots?**
Two reasons. First, the log is 20% random actions and BC copies those too. Second, BC only learns "in states like this, do that". A new target slot produces states that look different from the training ones, and BC has no notion of reward or collision to fall back on. Our reading is that it reproduces the shape of the training maneuver in the wrong place.

**Q. Does the 20% noise make the data worse?**
For BC, yes. For offline RL it is useful: it adds states slightly off the expert's path, with the expert's recovery from them. The reward then tells the learner which pieces were good. The paper does not test other noise rates, so 20% is a choice, not a tuned optimum.

**Q. What would I need to run this on a real car?**
A 360° range measurement around the car, the slot pose relative to the car (from localization or slot detection), and wheel speed. Everything else is a small network. What the paper does not provide is any test with noisy localization, any timing on embedded hardware, or a safety layer.

## Practical lens

**Where it fits a parking stack.** This is close to the question behind the learned committed trajectory distribution planner (IROS 2023), but from the opposite side. That work kept a sampling-based planner and used learning to tell it *where to sample*. SEG-Parking drops the planner at run time and lets a network output the controls. The good news for a parking stack is the data recipe. Sampling-based parking planners such as TargetTree-RRT\* and narrow-space planners are exactly the kind of "expert" that can produce thousands of noisy demonstrations cheaply, including the multi-point turns that Hybrid A\* struggles with.

**What would break on a real car.**

- **Accuracy.** TargetTree-RRT\* uses continuous curvature precisely so that the car ends up *inside* the slot. A policy judged at a 1.2 m tolerance says nothing about the last 20 cm.
- **Localization.** The target pose Δx, Δy, Δψ is given without error. In an indoor garage it comes from SLAM or from slot detection on the AVM image, and both are noisy. AVM-based SLAM with weighted GICP is where this would really be tested.
- **Safety.** A pure policy gives no hard collision guarantee. In narrow spaces a safety filter or a fallback planner would be needed behind it.
- **Sensor format.** The policy reads a clean 2D distance ring. Low obstacles such as curbs and wheel stoppers, and open car doors, do not fit well in that format.

**What you could try in a week.** Keep a sampling-based planner as the front end and use an offline RL policy only for the *interaction* layer: wait, creep or go when another car enters the aisle. Generate data in CARLA with that planner plus ε-noise (ε = 0.2 as in the paper), train CQL with their reward, and compare against a rule-based waiting baseline. Report the expert's own success rate next to the policy's, which this paper does not.

**Paper opportunity.** Train the same policy with *realistic* localization noise (SLAM drift, slot-detection error) and measure the final parking error under a strict tolerance. "Offline RL parking that stays accurate under localization error" is a gap this paper leaves open, and it connects planning and robust SLAM.

## Key terms

- **Offline RL**: reinforcement learning from a fixed dataset, with no new interaction during training.
- **Q-value**: the total discounted reward expected after taking a given action in a given state.
- **Temporal-difference (TD) target**: reward now plus the discounted value of the next state; what Q is trained to match.
- **Extrapolation error**: a wrong (usually too high) Q-value for an action the dataset does not contain.
- **Conservative Q-Learning (CQL)**: an offline RL method that lowers the Q-value of actions the data does not contain, so the policy stays near supported behavior.
- **Behavior cloning (BC)**: supervised learning that copies the actions in the dataset.
- **Covariate shift**: the policy visits states the training data never covered, and its errors compound.
- **Ego vehicle (EV) / opposite vehicle (OV)**: the controlled car / the other car in the aisle.
