> **TL;DR** TreeIRL, from Motional, splits planning into two jobs. A cheap Monte Carlo tree search (MCTS) proposes 100 candidate trajectories that all sit around one sensible behavior (slow down, follow, stop), and a scorer trained on 1,360 hours of human driving picks the most human-like one. It was tested on 7,051 nuPlan scenarios, 717 full-stack simulations and 500+ miles of Las Vegas roads. In its 268 on-road miles the safety driver never had to take over for a car-following or cut-in failure.

| At a glance | |
|---|---|
| **Task** | Speed planning along the lane for urban driving: lane following, car following, cut-ins, traffic lights |
| **Input → output** | Scene context (ego, other agents, map, route) + one predicted future per agent → one 8 s trajectory along the lane centerline |
| **Core idea** | MCTS does not output one action. It outputs 100 scene-specific candidates, and a scorer learned from human driving chooses among them |
| **Tested on** | 7,051 nuPlan scenarios, 717 full-stack simulations, 500+ autonomous miles in Las Vegas on Hyundai IONIQ 5 cars |
| **Headline result** | 17.89 miles per safety takeover against 1.43 for DriveIRL; no car-following or cut-in takeover in 268.4 miles |
| **Code** | Not released. The paper gives no link, and the stack, data and scenarios are Motional's own |

## Why this paper

Picture a car in dense Las Vegas traffic. The vehicle ahead brakes, or someone squeezes in from the next lane. The planner has to decide *what to do* (brake, keep following, stop) and *how to do it* (gently now, or hard later). Get only the first right and the ride is safe but unpleasant. Get only the second right and it is pleasant until the safety driver grabs the wheel.

A planner that learns a committed trajectory distribution (IROS 2023) used learning to tell a sampling-based planner **where to look**. TreeIRL is the mirror image: a classical search **generates** the candidates and learning only **chooses** among them. Few papers take such a hybrid onto public roads, report what broke during deployment, and keep safety, progress and comfort as separate numbers.

Figure 1 is the paper's own map of the field, and it is a good way to see where TreeIRL sits before any detail.

![Figure 1. The paper's map of planner families. Top row: hand-written rules. Middle row: learned rules. Bottom: TreeIRL joins search (the tree) with classification (the network). The table is the authors' own summary of which planner has which property. (From the paper.)](fig4.jpg)

Read the table in Figure 1 as a claim, not a measurement: it is the authors' summary of their results. The rest of this post lets you check each tick yourself.

## Before you read

- **Longitudinal planning, ACC, cut-in, jerk.** The car stays on the lane centerline and only decides how fast to go. Adaptive cruise control (ACC) is following a lead vehicle at a safe gap. A cut-in is another car entering the lane just ahead. **Jerk** is the rate of change of acceleration (m/s³); passengers feel it as a jolt. A planner that commands jerk, not acceleration, can only change its braking gradually.
- **IDM (intelligent driver model).** A classic formula that turns your speed, the gap to the lead car and its speed into one acceleration that keeps a safe distance. Almost free (0.03 ms here), but crude: it reacts to the car in front and knows nothing else.
- **Markov decision process (MDP).** The small "game" a search or a learning method plays: a **state** (where everything is), a set of **actions**, a **transition** rule (what the next state is), and a **reward** (how good that step was). The goal is the action sequence with the largest total reward, where later rewards are multiplied by a discount γ per step.
- **MCTS (Monte Carlo tree search).** A search that grows a tree of "what if I do this, then this". Each iteration walks down the tree, tries one new action, estimates the future from there (often by simulating a simple policy to the end, a **rollout**), and writes that value back up the path. Good branches get visited more, so visit counts show what the search believes in.
- **Inverse reinforcement learning (IRL) as a scorer.** IRL assumes human driving follows a hidden reward and tries to recover it from demonstrations. Here that becomes a network that scores candidate trajectories, trained so that the candidate closest to what the human did scores highest. Planning turns into a classification problem: "which of these k options is the right one?"
- **Closed-loop simulation with log replay.** Closed loop means the planner's output is executed and the planner sees the result, step after step, so its own errors come back to it. In nuPlan the *other* cars are replayed from a recording and do not react to the ego. That is realistic as long as the ego stays close to what the recorded driver did, and misleading otherwise (a slower ego gets "hit" from behind by a car that cannot see it).

## The problem

Every planner family fails in its own way.

| Family | Strength | Where it fails |
|---|---|---|
| Classical rules, search, optimization (IDM, A\*, MCTS, MPC) | Explicit safety checks; finds a solution even in unusual scenes | Sometimes jerky or unnatural. Few parameters and not differentiable, so more data does not fix it. |
| Imitation learning (IL) | Human-like; improves with data | Unsafe in rare cases such as aggressive cut-ins. Errors compound in closed loop (distribution shift). |
| Reinforcement learning (RL) | Robust, because it has lived through its own mistakes | Needs a hand-designed reward and a simulator with human-like traffic, each about as hard as planning itself. |

Motional's earlier planner, **DriveIRL**, already split planning into "generate, then select". The paper explains why this split is attractive: the generator only needs good **coverage** (somewhere among its candidates there is a good one), and the scorer only needs to tell good from bad, which is easier than producing the best trajectory from nothing.

The weak point is the generator. In DriveIRL it is fixed: 143 jerk-optimal trajectories to a hand-picked set of target distances, the same for every scene.

- Most candidates are wrong for the scene (Figure 4, left). Sometimes **all** are wrong, and the scorer has nothing good to pick.
- A rule-based safety filter on top (**DriveIRL-Safe**) removes the dangerous ones, but what remains may have too little variety. The car then brakes too early and too hard.

![Figure 4. Candidate speed profiles for the same scene. Left: DriveIRL's fixed generator spreads from a full stop to 50 m/s (note the 0–50 axis). Right: the MCTS generator puts all 100 candidates in a narrow band of gentle deceleration (the axis is only 9–12.5 m/s). (From the paper.)](fig3.jpg)

Look at the vertical axes in Figure 4. On the left the 143 candidates fan out over the whole range a car could ever drive, so perhaps a handful are near the right answer. On the right all 100 candidates lie within about 3 m/s of each other. The scorer's job changes from "find the one sensible option" to "pick the nicest of many sensible options".

MCTS could generate scene-specific candidates, but it is slow: the iterations needed grow exponentially with the search space, and a neural network that guides the search must run inside every iteration. To the authors' knowledge, every earlier MCTS driving planner was evaluated only in simulation.

## Key idea

**MCTS does not have to find the best trajectory. It only has to find the right neighborhood.** If MCTS finds the right behavior mode ("slow down a little"), the learned scorer can pick the best variant inside it ("gradually, not abruptly"). Because the job is easier, MCTS can be cheap: no neural network in the loop, IDM rollouts, about 10 ms.

1. **MCTS returns a set, not an action.** After the search, read out the 100 most-visited branches as 100 full trajectories.
2. **The DriveIRL scorer picks among them.** Same network, but now every candidate it sees is plausible.

**An analogy.** The old way hands a diner the same 143-dish menu every day; the safety filter crosses out everything risky and may leave only plain rice. TreeIRL has a chef who looks at today's ingredients and prepares 100 variations of one dish that fits. The diner (the scorer, who knows what people like) chooses among good options.

| | DriveIRL / DriveIRL-Safe | TreeIRL |
|---|---|---|
| Candidates | 143, fixed for all scenes | 100, searched for this scene |
| Who handles safety | Nothing / a filter after generation | The search (collision and clearance costs, predicted traffic) |
| The scorer's job | Find a needle in a haystack | Pick the most human-like of similar good options |

The authors' summary: safety and progress go to MCTS, comfort to IRL, though in practice each helps the other.

## How it works

```flow
1. Encode and predict | A pretrained, frozen PBP network encodes the scene and predicts each agent's future (8 s at 2 Hz, top mode only).
2. Build the 1-D problem | Project the ego, the lead agent, the stop point and the speed limit onto the lane centerline; define actions, motion model and cost.
3. Search | 400 MCTS iterations over 5 jerk actions, with a uniform prior and IDM rollouts.
4. Read out 100 candidates | Depth-first walk, most-visited children first; extend each leaf to 8 s with IDM.
5. Score | The IRL scorer rates each candidate against the scene; the highest score wins.
6. Smooth and execute | A light MPC ("Smoother") makes small kinematic corrections; the controller tracks the result.
```

![Figure 3. The planner architecture. Middle row: PBP (B, D) gives a scene embedding and predictions, the generator G proposes candidates τ₁…τₖ, and the IRL scorer (E, S) scores each. Bottom: the four planners compared differ only in G: MCTS alone (k = 1), DriveIRL (k = 143), DriveIRL-Safe (k = 143 plus a filter), TreeIRL (MCTS, k = 100). (From the paper.)](fig1.jpg)

Figure 3 is worth a minute. The middle row is one fixed pipeline, and the bottom row shows that the four planners in every later table are the *same* pipeline with a different box G. That is why the comparison is fair: a difference in the results is a difference in the generator (plus the post-processor, see Step 6).

In one line, with c the scene context, B and D the PBP encoder and decoder, G the generator, E and S the scorer:

```
{τ₁ … τₖ} = G(c, D(c, B(c)))              candidates from the scene and the predictions
τ̂ = the τᵢ with the largest S(E(c, B(c), τᵢ))   the best-scoring candidate is driven
```

### Step 1: Encode and predict

**In:** the scene context c from perception: position, heading, speed, acceleration and size of the ego and of every other agent, plus the map and the route.

**What happens:** PBP (path-based trajectory prediction, a regression network from the motion-forecasting literature) does two things. Its encoder B turns the scene into an embedding h, which the scorer will reuse in Step 5. Its decoder D predicts each agent's future as waypoints for 8 s at 2 Hz, that is 16 points per agent. Only the single most likely future (the "top mode") is kept.

**Out:** h and one predicted trajectory per agent.

**Why:** the search in Step 3 needs to know where the other cars *will* be, not where they are. PBP is pretrained for prediction and then frozen, so the planner does not have to learn prediction again.

### Step 2: Build the 1-D problem

The planner only decides speed along a reference path, here the lane centerline. It assumes the ego is exactly on that path (lateral error 0) and leaves any lateral correction to the post-processing in Step 6. Everything is projected onto the path, and the search sees this small MDP.

| Part | Setting in the paper |
|---|---|
| State | Position x, speed v, acceleration a of the ego and of the lead agent; time t in the horizon; stop point x_max (the goal or the nearest red/yellow light, whichever is closer); speed limit v_max |
| Action | Jerk j ∈ {−2, −1, 0, 1, 2} m/s³ |
| Step / horizon | Δt = 0.5 s / H = 8 s, so the tree is at most 16 levels deep |
| Other agents | Non-reactive. The lead agent is the closest predicted agent ahead within 2 m of the path at that time |
| Discount | γ = 0.99 |

**The motion model.** Given the chosen jerk j, the next ego state is found by simple integration:

```
a′ = clip(a + j·Δt, −7, 2)                    new acceleration, limited to [−7, 2] m/s²
j′ = (a′ − a) / Δt                             the jerk that was really applied
v′ = max(0, v + a·Δt + ½·j′·Δt²)               new speed, never negative
x′ = max(x, x + v·Δt + ½·a·Δt² + ⅙·j′·Δt³)     new position, never backwards
```

In words: the jerk changes the acceleration, the acceleration changes the speed, the speed changes the position. The clip keeps braking and throttle inside what the car may do, and the two `max` operations forbid driving in reverse.

A two-line example. The ego drives at v = 11 m/s with a = 0 and picks j = −2 m/s³.

- a′ = 0 + (−2)(0.5) = −1 m/s². v′ = 11 + 0 + ½(−2)(0.25) = 10.75 m/s. The car moved 5.46 m.
- If the car were already braking at a = −6.5 m/s², the same action would ask for −7.5, the clip gives −7, and the jerk really applied is only −1 m/s³.

So one step of the hardest jerk only takes 0.25 m/s off the speed. Hard braking has to be built up over several steps, which is exactly why the search must look ahead (and why latency bookkeeping matters in Step 6).

**The lead agent comes from the predictions.** At every future time t′ the lead agent is looked up again: the closest agent in front of the ego that is predicted to be within 2 m of the reference path at t′. A car that is in the next lane now but predicted to merge becomes the lead agent a few steps into the tree. This is how the search anticipates a cut-in with a state that only ever contains one other vehicle. The world model is **non-reactive**: other agents follow their predicted path no matter what the ego does. The authors chose this for latency.

**The cost.** The reward is R = −α · cost(next state) with α = 1/30. The cost has ten terms in five groups (the paper's Eq. 2–11).

| Group | Cost term | Weight |
|---|---|---|
| Comfort | jerk² and acceleration² | 0.05 and 0.2 |
| Speed | distance from the speed limit; a bonus of 2 × 0.1 when within 0.5 m/s of it | 0.1 |
| Collision | (closing speed)² when the ego has reached the lead agent; (ego speed)² when it has passed the stop point | 10 |
| Clearance | (gap − δ)² when the gap to the lead agent is under δ; a similar term near the stop point | 10 |
| Stop distance | a term that is active only when the ego is stopped between δ and 3 m behind the lead agent, or within 2 m before the stop point | 0.1 |

δ is the clearance buffer: 1 m in training and 2 m in evaluation. If there is no lead agent, the terms that need one are zero.

What the weights mean in practice, using the paper's weights on numbers of our own:

- A step of gentle braking (jerk −2, acceleration −1, 2.25 m/s under the limit) costs 0.05·4 + 0.2·1 + 0.1·2.25 = 0.625.
- A step that leaves a 1 m gap when δ = 2 m costs 10·(1 − 2)² = 10.
- Reaching the lead agent with a closing speed of 5 m/s costs 10·5² = 250.

One collision at 5 m/s is worth 400 steps of gentle braking, so the search will always prefer to brake. But among the many ways to brake safely, the cost only knows "less jerk, less acceleration, close to the limit". That is a thin description of comfort, and it is the gap the learned scorer fills.

One oddity. The paper describes the stop-distance term as "a buffer reward when the ego vehicle stops at a desired distance", meant "to encourage the ego not to stop too far behind". As printed, Eq. 10–11 enter the cost with a plus sign, which would make stopping there *more* costly. With a minus sign the term would exactly cancel the speed-limit cost of a stopped car (both weights are 0.1). Our reading is that the sign is a typo; the paper does not comment.

### Step 3: Search

With 5 actions and 16 levels there are 5¹⁶ ≈ 1.5 × 10¹¹ possible jerk sequences (our arithmetic). MCTS looks at a tiny, well-chosen part of them. Each of the n = 400 iterations does four things, shown on the left of Figure 2.

![Figure 2. The MCTS trajectory generator. Left, repeated n times: selection, expansion, evaluation and backup. Right, done once at the end: a depth-first walk in decreasing visit count picks the top-k leaves (purple), and the padding policy extends each into a full trajectory. (From the paper.)](fig2.jpg)

**Selection.** Starting at the root (the current state), repeatedly take the action with the highest score

```
UCB(s, a) = Q(s, a) / Q_max  +  c_puct · P(s, a) · sqrt( (Σ_b N(s, b) + 1) / (N(s, a) + 1) )  +  ε
```

- `Q(s, a)`: the average return seen so far after taking action a in state s. High Q means "this has worked".
- `N(s, a)`: how many times a has been tried from s. The sum over b is the total number of visits to s.
- `P(s, a)`: a prior that says which actions look promising before any simulation. TreeIRL uses the uniform prior, 1/5 for every action.
- c_puct = 1 sets how much exploration counts, Q_max = 1 is a normalization, and ε is a tiny random number (uniform in 0 to 0.001) that only breaks ties.

In words: the first term prefers actions that have paid off, the second prefers actions that have been tried little compared with their siblings. This is the PUCT rule from AlphaGo.

A two-line example. A node has been visited 100 times. Action A has Q = −0.5 and N = 60; action B has Q = −0.6 and N = 5.

- A: −0.5 + 0.2 · sqrt(101 / 61) = −0.5 + 0.26 = −0.24.
- B: −0.6 + 0.2 · sqrt(101 / 6) = −0.6 + 0.82 = +0.22. B is tried next, although its average is worse, because it is still under-explored.

After a few more visits B's bonus shrinks, and if its Q stays lower the search returns to A. This is why visit counts end up measuring how good a branch is.

**Expansion.** When selection takes an action that has never been tried from that node (N = 0), the resulting state becomes a new node. One iteration adds one node, so after 400 iterations the tree has at most about 400.

**Evaluation.** How good is the new node? TreeIRL simulates from it to the 8 s horizon with the **IDM policy** and adds up the discounted rewards. IDM outputs an acceleration, not a jerk, so during rollouts the motion model integrates acceleration directly. This is the cheapest way to get "what happens if I drive sensibly from here on".

**Backup.** The value v is passed back up the path. At every edge on the way:

```
q = r + γ · v          reward of this step plus the discounted value below
N(s, a) ← N(s, a) + 1
Q(s, a) ← Q(s, a) + (q − Q(s, a)) / N(s, a)       running average
```

In words: Q is the plain average of all returns that ever passed through this edge.

**Why this cheap configuration.** The MCTS variant is the AlphaGo one, which can use a neural network f_θ in three places: as the prior P, as the rollout policy or value estimate, and as the padding policy of Step 4. The authors trained such a network with RL (an MLP with two hidden layers of 256 units, PPO, 40 million steps, on the same MDP with cut-ins, hard stops and stop-and-go traffic) and tried it in every slot. Latency was measured on a laptop Core i9-10885H limited to one CPU thread, "as on the car", with n = 400 and k = 100, over 100 scenarios.

| Prior / evaluation / padding | Latency (ms) |
|---|---|
| RL / RL rollout / RL | 911.79 ± 15.26 |
| RL / RL value / RL | 255.95 ± 4.97 |
| RL / IDM rollout / IDM | 45.67 ± 1.14 |
| RL / constant speed / IDM | 52.32 ± 2.69 |
| Uniform / RL rollout / RL | 691.72 ± 8.73 |
| Uniform / RL rollout / IDM | 569.49 ± 8.49 |
| Uniform / RL value / RL | 181.38 ± 2.73 |
| Uniform / RL value / IDM | 48.66 ± 0.65 |
| Uniform / IDM rollout / RL | 151.42 ± 4.03 |
| **Uniform / IDM rollout / IDM (chosen)** | **10.05 ± 2.79** |
| Uniform / IDM rollout / constant speed | 6.00 ± 0.14 |
| Uniform / constant speed / IDM | 4.88 ± 0.10 |
| Uniform / constant speed / constant speed | 4.93 ± 0.14 |
| RL policy alone (no search) | 2.21 ± 0.05 |
| IDM alone (no search) | 0.03 ± 0.001 |

The planner must run at 10 Hz or more, so anything above 100 ms is out. That removes every configuration with RL rollouts or RL padding. Latency is only half of the argument; Figure 5 gives the other half.

![Figure 5. Each dot is one MCTS configuration (prior, evaluation, padding) run as a standalone planner in nuPlan. Right is more progress, up is fewer collisions. Orange dots (RL prior) sit left: safe but slow. Blue dots (uniform prior) sit right, except the two that use the RL value estimate. The dot with the black ring is the chosen one. Green and purple are IDM and the RL policy without any search. (From the paper.)](fig7.jpg)

How to read Figure 5 (values read off the plot, so approximate):

- The chosen configuration sits at progress ≈ 0.96 and safety ≈ 0.9855. IDM alone is at about 0.90 and 0.985, the RL policy alone at about 0.87 and 0.984. Search beats both of its ingredients on both axes.
- Every orange dot (RL prior) is left of 0.87, and so are the two blue dots that use the RL value estimate (about 0.81). With the RL network in the loop the search becomes conservative: fewer collisions, much less progress.
- The whole vertical axis spans 0.984 to 0.990, a range of 0.6 percentage points. The differences in safety here are small; the differences in progress (0.81 to 0.96) are large.

Why is the RL policy so cautious? The paper's explanation: it is model-free and sees only the ego and the *current* lead car, so it is "blind" to a car that has not cut in yet. To avoid collisions it has to be careful everywhere. MCTS uses the same small state but queries the predictions at each future step, so it can go when a cut-in is unlikely and hold back when one is predicted. Constant-speed rollouts are faster still than IDM, but with a uniform prior the paper finds IDM rollouts strictly better.

**How many iterations.** Figure 6 varies n for the chosen configuration.

![Figure 6. Safety, progress and comfort in nuPlan against the number of MCTS iterations n (log scale). With n = 10 the planner is the safest but barely makes progress. From about n = 400 (black circle, the chosen value) the curves are flat. (From the paper.)](fig6.jpg)

With very few iterations the tree is too shallow to find anything better than "hold back", which is safe and useless. The curves flatten around n = 400, so more search would only add latency.

### Step 4: Read out 100 candidates

**In:** the finished tree with its visit counts.

**What happens:** a normal MCTS planner would now output the single best first action (highest Q or highest N at the root) and stop. TreeIRL instead walks the tree **depth-first, visiting children in decreasing N**, and takes the first k = 100 leaves it reaches (the purple nodes on the right of Figure 2). A leaf usually lies well short of the 8 s horizon, so each one is extended to the horizon by a **padding policy**, again IDM.

**Out:** 100 complete 8 s speed profiles. Each is turned into 2-D waypoints by taking the corresponding points along the reference path.

**Why:** the walk goes first into the branch the search trusted most, then into its most trusted child, and so on. The first leaves share the search's preferred beginning and differ in the later details; later leaves come from the next-best siblings. The set is therefore concentrated around one behavior mode but still has variety, the fan on the right of Figure 4. The paper does not say what happens if the tree has fewer than 100 leaves.

### Step 5: Score

**In:** the 100 candidates, the scene context c and the scene embedding h from PBP.

**What happens:** a scene-trajectory transformer E embeds each candidate together with the scene, and a scoring layer S outputs one number zᵢ per candidate. The candidate with the highest z is selected.

**Training.** PBP stays frozen. Only E and S are trained (the generator is not differentiable), on 1,360 hours of expert human driving. The paper calls this maximum-entropy IRL written as a classification problem. For each training sample the candidates are generated, one of them is labeled as "correct" (τ\*), and the network should give it the highest probability:

```
P(τ*) = exp(z*) / Σᵢ exp(zᵢ)                 softmax over the k candidates
loss  = −(1 − P(τ*))^γ · log P(τ*)           focal loss; γ is the focusing parameter
```

In words: the scores are turned into probabilities, and the loss is small when the correct candidate gets a high probability. The factor (1 − P)^γ shrinks the loss for samples the network already gets right, so training concentrates on the hard ones. This γ is not the MDP discount, and the paper does not give its value. For a feel of the effect, with γ = 2 (our choice for illustration): P = 0.9 gives 0.01 × 0.105 ≈ 0.001, while P = 0.2 gives 0.64 × 1.61 ≈ 1.03, a thousand times more.

**Which candidate is "correct"?** In DriveIRL it is the candidate closest to the recorded human trajectory in L2 distance over position and velocity, after excluding candidates that collide with other agents' future paths. TreeIRL keeps this and changes two things:

- **The error of far-future waypoints decays exponentially.** The paper gives four reasons: early waypoints matter most in closed loop, they correspond to actions MCTS explored most thoroughly, predictions are more accurate there, and the human's own behavior is more predictable in the short term. Without this, training can collapse on cases where the human reacts to something nobody could foresee at planning time, such as a light turning green or the lead car starting to move.
- **Velocity error counts 5×**, to match the human speed profile, which the paper says improves following behavior and comfort in this 1-D setting.

The decay rate, the transformer sizes and the training schedule are not given.

### Step 6: Smooth and execute

The chosen trajectory is kinematically feasible only along the lane (MCTS) or not at all (DriveIRL), and none of the planners guarantee dynamic feasibility. So a post-processor sits between planner and drive-by-wire. Two were tried:

- **Lab2Car**: turns the trajectory into a set of space-time constraints (a "maneuver") and solves a full MPC with vehicle dynamics and road geometry.
- **Smoother**: a light MPC with a kinematic bicycle model that applies minor corrections and keeps consecutive planning cycles continuous.

Latency of the whole system with DriveIRL, on the car's hardware:

| Statistic | With Lab2Car (ms) | With Smoother (ms) |
|---|---|---|
| Average | 73.09 | 14.63 |
| P50 | 60.23 | 14.29 |
| P99 | 208.81 | 20.95 |
| Max | 246.70 | 26.16 |

The surprise is in how each planner drove with each post-processor (605 simulations each, plus road miles).

| Metric | DriveIRL: Lab2Car / Smoother | MCTS: Lab2Car / Smoother |
|---|---|---|
| Sim: front collisions ↓ | 0.05 / 0.05 | 0.05 / 0.05 |
| Sim: brake taps ↓ | 0.18 / 0.29 | 0.29 / 0.27 |
| Sim: jerk violations ↓ | 0.12 / 0.17 | 0.29 / 0.23 |
| Sim: acceleration violations ↓ | 0.23 / 0.29 | 0.54 / 0.50 |
| Sim: min time gap (s) ↑ | 1.26 / 1.01 | 1.48 / 1.43 |
| Road: miles driven | 40.8 / 34.8 | 62.1 / 64.1 |
| Road: miles per harsh braking ↑ | 40.8 / 8.70 | 5.17 / 9.16 |
| Road: miles per mild braking ↑ | 40.8 / 11.60 | 5.17 / 8.01 |
| Road: miles per brake tap ↑ | 1.57 / 0.87 | 0.60 / 1.49 |

DriveIRL drove better with Lab2Car. MCTS drove *worse* with it on the road: one harsh-braking event every 5.17 miles against every 9.16 with the Smoother. The authors suspect bookkeeping, and the mechanism follows directly from the motion model of Step 2:

1. MCTS plans from the state it *assumes* its last command produced, not from the measured state.
2. Suppose it wants to brake from cruising speed and commands jerk −2 m/s³. The first deceleration is small, and Lab2Car turns it into a gentle brake.
3. Lab2Car is slow. While it is still solving, MCTS runs several more cycles, each adding jerk −2 on top of the assumed previous one. In its own bookkeeping it soon reaches the −7 m/s² limit.
4. When Lab2Car catches up, the trajectory it receives suddenly demands a hard brake.

DriveIRL plans from the measured pose, so it tolerates the delay (and, the paper adds, may be less reactive for the same reason). Hence the DriveIRL variants are deployed with Lab2Car, and MCTS and TreeIRL with the Smoother.

## Worked example

**Part 1. How the read-out produces candidates.** Toy numbers for illustration, not from the paper. The ego drives at 11 m/s and a car is predicted to merge ahead. After 400 iterations the root's children have these visit counts.

| First action (jerk) | Visits N | What the search found |
|---|---|---|
| −1 m/s³ | 230 | Gentle braking keeps the gap at low comfort cost |
| −2 m/s³ | 90 | Safe, but more jerk than needed |
| 0 | 60 | Clearance penalty a few seconds later |
| +1, +2 | 20 | Collision cost |

Standard MCTS would output "jerk −1" and stop. TreeIRL walks into the −1 child, then into *its* most-visited child, and so on down to a leaf: candidate 1. It backs up and takes the next most-visited sibling: candidate 2. Most of the 100 leaves come from under the −1 branch, and IDM extends each to 8 s. These share the same gentle start but differ in when the braking eases off, which is the fan on the right of Figure 4. The scorer then looks at all 100 against the scene and picks, say, the one that eases off a little earlier, because that is what the recorded humans tended to do.

**Part 2. Two real cases from the paper.** Figure 8 shows the high-fidelity simulator. Values are read off the plot and approximate.

![Figure 8 (two of the five scenarios). Top: the same moment for the four planners; the green box is the lead agent. Middle: speed over 6 s. Bottom: acceleration. Blue DriveIRL barely slows, red DriveIRL-Safe waits and then brakes at about −6 m/s², cyan MCTS and gray TreeIRL slow early and gently. (From the paper.)](fig5.jpg)

Right column of Figure 8: all four planners start at about 13.3 m/s behind a lead agent.

| Planner | What it does | Peak braking |
|---|---|---|
| DriveIRL | Holds about 13.4 m/s for the whole 6 s and reaches the lead agent | About 0 |
| DriveIRL-Safe | Holds speed for 2 s, then drops to about 3 m/s | About −6.5 m/s² |
| MCTS | Eases off from 1 s, bottoms out near 9.6 m/s, then recovers | About −2.5 m/s² |
| TreeIRL | Same shape as MCTS, slightly different timing | About −2.7 m/s² |

Left column: everyone starts near 10.5 m/s. MCTS and TreeIRL first speed up to about 12.7 m/s, then start slowing at about 1.5 s and settle near 7.5 m/s with a peak of about −2.5 m/s². DriveIRL keeps accelerating to about 12 m/s and barely brakes. DriveIRL-Safe follows DriveIRL until 3 s and then brakes at about −6 m/s² down to 5.5 m/s.

The pattern is the same in both. The fixed generator either offers nothing suitable (DriveIRL does not slow down) or, after filtering, only harsh options (DriveIRL-Safe brakes late and hard). The search finds "slow down early, a little". In the top snapshots the gray and cyan cars are behind the lead agent, the red one is furthest back, and the blue one is on top of it.

## Results

**Setup.** Three stages, each more realistic.

1. **nuPlan**: 7,051 scenarios from about 40 hours of Las Vegas logs (68% on the Strip), run for 20 s in closed loop at 10 Hz, other agents replayed from the log. About half are nominal driving; the rest include stationary starts, decelerations, cut-ins and lead-vehicle braking.
2. **Object Sim** (Applied Intuition): the full Motional stack with realistic vehicle dynamics, 717 hand-picked scenarios that had been hard on the road, 30 s each.
3. **Public roads** in Las Vegas with Hyundai IONIQ 5 cars, a safety driver and a test engineer.

Baselines in stage 1: **IDM**; **MCTS** (TreeIRL with k = 1, so the scorer has nothing to choose); **PBP** (the prediction network driven as an imitation planner); **DriveIRL**; **DriveIRL-Safe**; **Gigaflow** (an in-house re-implementation of a self-play RL planner, because no code or weights are public).

**nuPlan, all 7,051 scenarios.** Collisions count only at-fault ones (roughly, front collisions). Progress is distance along the route relative to the human driver. Comfort is the share of runs whose acceleration, jerk and yaw rate stay inside bounds taken from human data (for example longitudinal acceleration within [−4.05, 2.40] m/s² and absolute longitudinal jerk under 4.13 m/s³).

| Planner | Collisions ↓ | Progress ↑ | Comfort ↑ |
|---|---|---|---|
| IDM | 0.02 | 0.90 | 0.92 |
| MCTS | 0.01 | 0.96 | 0.98 |
| PBP | 0.05 | 0.92 | 0.97 |
| DriveIRL | 0.01 | 0.90 | 0.99 |
| Gigaflow | 0.01 | 0.89 | 0.38 |
| DriveIRL-Safe | 0.01 | 0.89 | 0.93 |
| **TreeIRL** | 0.01 | 0.92 | 0.98 |

| Planner | Drivable-area / traffic-light violations ↓ | Speed-limit violations ↓ | Time gap (s) ↑ |
|---|---|---|---|
| IDM | 0.01 / 0.02 | 0.09 | 3.73 |
| MCTS | 0.01 / 0.02 | 0.28 | 3.68 |
| PBP | 0.03 / 0.05 | 0.18 | 3.63 |
| DriveIRL | 0.01 / 0.02 | 0.12 | 3.85 |
| Gigaflow | 0.11 / 0.04 | 0.29 | 3.42 |
| DriveIRL-Safe | 0.01 / 0.02 | 0.12 | 3.97 |
| **TreeIRL** | 0.01 / 0.02 | 0.20 | 3.90 |

Human-likeness: L2 error is the average distance to the human's trajectory. Delay error is how much later than the human the planner starts to brake or accelerate (negative means earlier).

| Planner | L2 error (m) ↓ | Braking / accelerating delay (s) | Max speed error ↓ |
|---|---|---|---|
| IDM | 4.53 | 0.32 / 0.06 | 0.91 |
| MCTS | 3.82 | 0.31 / −0.23 | 0.27 |
| PBP | 3.86 | 0.42 / −0.56 | 0.45 |
| DriveIRL | 3.53 | 0.14 / 0.09 | 1.25 |
| Gigaflow | 8.44 | 0.78 / −0.41 | 0.43 |
| DriveIRL-Safe | 3.56 | 0.15 / 0.23 | 1.17 |
| **TreeIRL** | 3.75 | 0.43 / −0.11 | 0.45 |

IDM, PBP and Gigaflow were dropped after this stage: IDM and PBP for collisions, Gigaflow for leaving the drivable area and for comfort.

**nuPlan, the 134 challenging cut-ins** (an agent appears abruptly at short distance in front of the ego).

| Metric | MCTS / DriveIRL / DriveIRL-Safe | TreeIRL |
|---|---|---|
| Collisions ↓ | 0.31 / 0.34 / 0.16 | 0.19 |
| Time gap (s) ↑ | 0.72 / 0.67 / 1.02 | 1.01 |
| Progress ↑ | 0.99 / 0.98 / 0.98 | 0.98 |
| Comfort ↑ | 0.84 / 0.86 / 0.75 | **0.87** |
| Speed-limit violations ↓ | 0.17 / 0.16 / 0.14 | **0.13** |
| L2 error (m) ↓ | 6.60 / 5.50 / 3.30 | 5.28 |

Figure 7 shows three of these cases at the moment of closest approach.

![Figure 7. Three nuPlan scenarios (rows) at the same instant for the four planners (columns). The white car is the ego, green boxes are other agents. In the DriveIRL column the ego overlaps a green box in every row; in the TreeIRL column there is a gap. (From the paper.)](fig8.jpg)

In Figure 7, compare the second and fourth columns row by row: same scene, same time, and only the DriveIRL ego has reached the other vehicle. In rows 2 and 3 the DriveIRL-Safe ego also appears to touch the agent (our reading of the picture; the paper's caption only speaks of DriveIRL).

**Full-stack simulation, 717 runs.** A brake tap is a negative jerk beyond 4.25 m/s³. Rear collisions are read as "too slow for traffic", because the replayed car behind cannot react.

| Metric | MCTS / DriveIRL / DriveIRL-Safe | TreeIRL |
|---|---|---|
| Front collisions ↓ | 0.04 / 0.05 / 0.03 | 0.03 |
| Red-light violations ↓ | 0.01 / 0.04 / 0.04 | 0.01 |
| Stop-line violations ↓ | 0.01 / 0.06 / 0.04 | 0.01 |
| Speed-limit violation time (s) ↓ | 3.81 / 4.39 / 2.07 | 5.01 |
| Gap under 1.5 m ↓ | 0.17 / 0.20 / 0.24 | 0.19 |
| Min time gap (s) ↑ | 1.56 / 1.29 / 1.31 | 1.45 |
| Average speed (m/s) ↑ | 8.88 / 8.41 / 8.31 | 8.88 |
| Rear collisions ↓ | 0.17 / 0.16 / 0.28 | 0.19 |
| Brake taps ↓ | 0.27 / 0.18 / 0.32 | 0.22 |
| Jerk violations ↓ | 0.23 / 0.12 / 0.23 | 0.17 |
| Acceleration violations ↓ | 0.49 / 0.23 / 0.31 | 0.56 |

**Public roads.** Autonomous miles per event, so higher is better. ">" means no event in all the miles driven. "Discretionary" metrics are events tagged by the test team in the car; "objective" ones are computed afterwards from the logs.

| Metric | MCTS / DriveIRL / DriveIRL-Safe | TreeIRL |
|---|---|---|
| Miles driven | 115.8 / 64.3 / 87.9 | 268.4 |
| Safety takeovers | 7.68 / 1.43 / 6.76 | **17.89** |
| ACC failures | 57.9 / 2.57 / 87.9 | **>268.4** |
| Cut-in failures | >115.8 / 5.36 / 43.95 | **>268.4** |
| Traffic-light failures | 19.3 / 8.04 / 12.56 | **67.10** |
| Slow driving | >115.8 / 5.85 / 2.84 | 134.2 |
| Discomfort (any) | 1.40 / 1.74 / 1.05 | **2.42** |
| Jerky driving | 2.83 / 6.43 / 2.20 | **13.42** |
| Harsh braking, tagged | 6.09 / 4.95 / 3.66 | **8.95** |
| Mild braking, tagged | 2.83 / 3.22 / 3.26 | **12.78** |
| Harsh braking, objective | 8.91 / 4.29 / 4.88 | **9.59** |
| Mild braking, objective | 7.24 / 64.3 / 17.58 | 15.79 |
| Brake taps, objective | 1.08 / 0.43 / 1.03 | **1.11** |

Dividing miles by miles-per-event gives the approximate number of events behind each cell (our arithmetic, rounded):

| Events | MCTS / DriveIRL / DriveIRL-Safe | TreeIRL |
|---|---|---|
| Safety takeovers | 15 / 45 / 13 | 15 |
| of which ACC | 2 / 25 / 1 | 0 |
| of which cut-in | 0 / 12 / 2 | 0 |
| of which traffic light | 6 / 8 / 7 | 4 |

![Figure 9 (two of the four panels). Real cut-ins from the road tests. Each panel: front camera, the planner's view of the scene, and on the right the last seconds of speed and acceleration. Top, DriveIRL: the mode indicator reads MANUAL, because the safety driver has just taken over. Bottom, TreeIRL: still in AUTO, with the acceleration trace stepping down to about −1 m/s² and staying there. (From the paper.)](fig9.jpg)

In Figure 9, look at the small gray box at the bottom of each panel (MANUAL against AUTO) and then at the purple acceleration trace on the right. In the DriveIRL panel the speed is still near 12 m/s with a car filling the camera view, and the takeover has happened. In the TreeIRL panel the deceleration is a clean step of about 1 m/s² with no spike. The four panels of the paper's figure are different cut-ins at different speeds, so they illustrate the typical profile of each planner and are not a controlled comparison.

How to read these numbers:

- **The nuPlan collision metric is saturated.** Five of seven planners sit at 0.01. Only the hard cut-ins separate them. There DriveIRL-Safe and TreeIRL have about half the collisions of the other two, but DriveIRL-Safe pays for it with comfort (0.75 against 0.87).
- **TreeIRL is not the most human-like by the nuPlan numbers.** Its L2 error (3.75 m) is higher than DriveIRL's (3.53 m) and it starts braking 0.43 s later than the human, the largest delay apart from Gigaflow. On the cut-in subset DriveIRL-Safe is closer to the human (3.30 m against 5.28 m) and slightly safer (0.16 against 0.19). The authors say this themselves.
- **MCTS and TreeIRL drive faster.** Speed-limit violations are 0.28 and 0.20 in nuPlan against 0.12 for DriveIRL, and TreeIRL spends the most time above the limit in the full-stack simulation (5.01 s). The speed term in the cost rewards being within 0.5 m/s of the limit on either side, which may explain it (our reading).
- **What IRL adds to MCTS is mostly comfort.** In the full-stack simulation the two have similar collisions; brake taps drop from 0.27 to 0.22 and jerk violations from 0.23 to 0.17. TreeIRL is not best everywhere: its longitudinal-acceleration violations (0.56) are the highest of the four. On the road, jerky driving improves from one event per 2.83 miles to one per 13.42.
- **The road gap is far bigger than the simulation gap.** TreeIRL went 17.89 miles per safety takeover against 1.43 for DriveIRL (12.5×), and had no ACC failure in 268.4 miles against one every 2.57 miles (over 100×). The paper's "about two orders of magnitude" fits the ACC number, not the overall takeover number.
- **"Across all metrics" is nearly true, not exactly.** The paper says the road results favor TreeIRL on all metrics. In its own table DriveIRL has fewer objective mild-braking events (one in its 64.3 miles), and MCTS had no slow-driving event at all.
- **Zero ACC and cut-in failures is not zero takeovers.** TreeIRL still had about 15 safety takeovers, roughly 4 of them at traffic lights. The paper does not say what the others were.
- **Takeovers are a human judgment.** Re-simulation showed that a substantial number would not have ended in a collision. The authors still value the metric as a measure of how safe the ride feels. The sudden braking of a takeover also counts against comfort, which the authors give as the likely reason DriveIRL's comfort is worse on the road than in simulation.

## Limitations

- **1-D only.** No lane changes or any lateral decision. The authors expect 2-D search guided by IDM to need prohibitively many iterations, and suggest a stronger learned policy as the guide.
- **A non-reactive world with one predicted future.** Other cars do not respond to the ego, and only the top prediction mode is used. The authors propose averaging the reward over several modes as future work.
- **The road test is not a controlled experiment.** The planners drove different mileages (64 to 268 miles) on similar routes, the main metrics are discretionary tags, and there are no confidence intervals. One event more or less changes several cells a lot: DriveIRL-Safe's ACC number is a single event.
- **Different post-processors per planner.** DriveIRL runs with Lab2Car and TreeIRL with the Smoother, so whole systems are compared, not generators alone.
- **Safety is still hand-tuned.** Ten cost terms, six weights and a clearance buffer, with no sensitivity study. The IDM parameters used in rollouts and padding are not given, and one cost term appears to have a sign typo.
- **A data-hungry, in-house system.** 1,360 hours of human driving plus a pretrained prediction network, with no experiment on how little data would do. The scorer's architecture details, the focal parameter and the label decay rate are missing. No code.
- **No ablation of the two training changes.** The exponential decay and the 5× velocity weight are motivated but not tested separately.

## Questions you might have

**Q. Why not simply drive MCTS's own best trajectory?**
That is the "MCTS" baseline (k = 1). It is about as safe as TreeIRL in simulation, but its only idea of comfort is "less jerk, less acceleration" with hand-set weights. With the scorer on top, brake taps in simulation drop from 0.27 to 0.22, and on the road jerky-driving events go from one per 2.83 miles to one per 13.42. Safety takeovers also improve, from 7.68 to 17.89 miles per event.

**Q. AlphaGo guides its search with a neural network. Why does TreeIRL use a uniform prior and IDM?**
The authors tried it. With the RL network as rollout policy the generator takes 570–910 ms on one CPU thread, far over the 100 ms budget, and with RL as prior the search became too conservative (Figure 5). The trick of the paper is that the search does not need to be that good: it only has to land in the right neighborhood, and the scorer does the fine selection once, outside the loop.

**Q. How is this different from DriveIRL-Safe, which also combines rules with the learned scorer?**
A filter can only remove candidates; it cannot add better ones. If the fixed 143 candidates contain no gentle, early deceleration for this scene, filtering leaves either nothing or only hard stops, which matches the late, hard braking in Figure 8. MCTS builds the candidates for the scene, with the safety cost already inside the search.

**Q. If all 100 candidates are similar, does the choice still matter?**
Yes, and that is the point. They agree on the behavior (for example "slow down") and differ in timing and strength, which is what passengers feel. The measured gain of TreeIRL over MCTS is mainly in comfort metrics. The candidates are also not all siblings of one branch: the depth-first walk moves on to the next most-visited first action once a branch is used up.

**Q. What happens when the prediction is wrong, for example a cut-in that was not predicted?**
The search plans against one predicted future per agent and assumes agents do not react, so it will not prepare for a cut-in the predictor does not see. The planner re-plans every cycle (10 Hz or more), so it reacts as soon as the agent is within 2 m of the path. The paper does not measure sensitivity to prediction error. On the 134 hard cut-ins in nuPlan TreeIRL still collides in 0.19 of runs.

**Q. Could I reimplement this?**
The generator, yes: the state, actions, motion model, cost weights, PUCT constants, n = 400, k = 100 and the read-out are all given. You would have to choose IDM parameters yourself. The scorer is the hard part: it needs a pretrained prediction network, 1,360 hours of driving and architecture details that the paper only references (DriveIRL). A small scorer on far less data is an open experiment, not something the paper shows.

**Q. Why is the IRL scorer not used as the reward inside the search?**
The authors name this as an alternative: a learned reward could replace the hand-written cost in MCTS, or be used to train the RL network, and then a separate scorer might not be needed. They did not try it. A practical reason for the current design (our reading) is cost: the scorer runs once on 100 trajectories, where a learned reward would run at every one of the 400 iterations and their rollouts.

## Practical lens

**Where it fits a parking stack.** This is the learned-sampling design pattern seen from the other side. A target-tree planner such as TargetTree-RRT\* (T-ASE 2022) already builds a tree of feasible continuous-curvature paths to the goal, and a narrow-space planner produces many feasible candidates before it commits to one. TreeIRL says: do not hand over only the cost-minimal path. Export the top-k distinct branches and let a learned scorer pick the one a human would drive (fewer gear changes, a natural approach angle). Feasibility and collision checking stay in the search; style moves to learning. Ranking a handful of candidates is also far easier to learn than generating a trajectory from scratch.

**What would break on a real car.**

- **The generator.** Five jerk actions in 1-D give a small tree. In SE(2) with steering, gear changes and multi-point turns the tree explodes, and IDM has no parking equivalent. The generator has to be a sampling-based parking planner, not MCTS.
- **Data.** The scorer used 1,360 hours of driving. Whether a few hundred recorded human parking maneuvers can rank 20 candidates is an open question.
- **Latency bookkeeping.** The Lab2Car episode warns any planner that plans from its own predicted state. Planner and tracker must be tested together, on the onboard computer.
- **Predictions.** The search trusts one predicted future per agent. A pedestrian stepping out from behind a pillar has no reliable prediction.

**What you could try in a week.** From a narrow-space parking planner, export the top 20 distinct trajectories per query instead of one. Record a few dozen human parking maneuvers in the same lot. Train a small scorer with the same softmax-over-candidates loss, where the label is the candidate closest to the human, with early waypoints weighted more as in the paper. Compare the picked trajectory with the cost-minimal one on gear changes, curvature rate and final pose error, and measure latency on one CPU thread of the onboard computer as they do.

**Paper opportunity.** "Human-like parking with a sampling-based generator and an IRL scorer", evaluated on a real car. TreeIRL leaves the 2-D case open: MCTS is too expensive there, and a sampling-based planner with continuous-curvature primitives is the natural generator. A study of how much human data the scorer needs would strengthen it.

## Key terms

- **MCTS (Monte Carlo tree search)**: a search that grows a tree by repeatedly simulating futures and writing their returns back up the tree.
- **PUCT**: the selection rule inside MCTS; it adds an exploration bonus for rarely tried actions to the average return Q.
- **Rollout**: a quick simulation with a simple policy from a tree node to the horizon, used to estimate how good the node is.
- **Padding policy**: the simple policy (here IDM) that extends a partial tree branch into a full 8 s trajectory.
- **IDM**: a closed-form car-following law that returns an acceleration from speed and gap.
- **Inverse reinforcement learning (IRL)**: learning a reward or scoring function from expert demonstrations and using it to choose actions.
- **Focal loss**: a classification loss that down-weights examples the network already gets right.
- **Takeover**: the safety driver taking control; reported here as autonomous miles per event.
