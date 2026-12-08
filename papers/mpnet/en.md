> **TL;DR** MPNet learns to imitate RRT\*. Given a point cloud of the obstacles, the current state and the goal, a network predicts the next waypoint, and the planner grows a path from both ends until they meet. It reports paths within 10% of RRT\*'s cost at least 100× faster, in problems from 2D up to a 7-DOF Baxter arm. When the network cannot connect a segment, a classical planner is called for that segment only, so the method stays probabilistically complete.

> **Why it is a classic:** MPNet showed that a neural planner can be fast *and* keep worst-case guarantees by treating the classical planner as a fallback, not a competitor. Its two modes, "neural path with oracle repair" and "neural samples for RRT\*", are still the two standard ways to put learning into a sampling-based planner.

| At a glance | |
|---|---|
| **Task** | Find a collision-free, near-optimal path between two configurations in a cluttered workspace, in well under a second |
| **Input → output** | Obstacle point cloud + current configuration + goal configuration → the next configuration; repeated until a full path of waypoints exists |
| **Core idea** | A network trained on RRT\* solutions proposes waypoints, a collision checker verifies every segment, and RRT\* repairs only the segments the network cannot connect |
| **Tested on** | Point robots in 2D and 3D, rigid bodies in SE(2) and SE(3), and a 7-DOF Baxter arm, against RRT\*, Informed-RRT\* and BIT\* from OMPL |
| **Headline result** | Mean planning time 0.02–0.42 s where Informed-RRT\* needs 1.06–15.58 s to reach the same cost within 5%; 100% success with hybrid replanning |
| **Code** | The paper links a project page with implementation parameters and videos (sites.google.com/view/mpnet/home); it prints no repository link |

## Why this paper

Suppose a network has watched a parking planner solve a hundred thousand problems. Could it just *draw* the next path, the way an experienced driver sees the maneuver before starting it? And if it gets that right 95 times out of 100, what about the other five?

Ichter et al. (2018) let a network decide *where to sample* and left the planning to a classical planner. MPNet goes a step further: the network lays down the path itself, and the classical planner is called only where the network fails. That is the opposite end of the design space from learned-sampling parking planners such as the committed-trajectory-distribution planner (IROS 2023), which kept the sampling-based planner in charge and used learning to guide it.

The paper is honest about where the network needs help, and it shows a clean way to give that help without throwing away the speed. After reading this post you should be able to write the planning loop on a whiteboard, say where each guarantee comes from, and say what would have to change for a car.

## Before you read

- **Configuration space and collision checker.** A configuration is everything needed to place the robot: (x, y) for a point, (x, y, θ) for a rigid body in the plane, seven joint angles for a Baxter arm. The planner cannot see obstacles in that space directly. It can only ask a collision checker whether one configuration collides. The paper keeps this assumption: MPNet proposes, the collision checker decides.
- **RRT\* as the expert, and what its guarantees mean.** RRT\* grows a tree of random samples and keeps rewiring it. It is *probabilistically complete*: if a path exists, the chance of finding one goes to 1 as the number of samples grows. It is *asymptotically optimal*: with more samples the path approaches the best one. Slow but reliable, it makes a good teacher. Every training path here is an RRT\* solution, stored as a list of waypoints.
- **Imitation learning.** Supervised learning from demonstrations: the input is the situation, the label is what the expert did next. There is no reward and no trial and error.
- **Dropout.** A training trick that switches off a random subset of neurons on each forward pass. It is normally turned off at test time. MPNet leaves it *on*, so the same input gives a slightly different output on every call.
- **Bidirectional planning (RRT-Connect).** Grow one tree from the start and one from the goal, and after each step try to join them. Two short searches usually meet sooner than one long search finds the goal.

## The problem

The authors list what an ideal planner should offer: completeness and optimality guarantees, sub-second computation, and insensitivity to how cluttered the environment is. Every existing family gives up one of these.

| Family | What it does | Where it falls short |
|---|---|---|
| RRT\* | Uniform sampling plus rewiring | Asymptotically optimal, but an ε-optimal path in d dimensions needs on the order of 1/ε^d samples |
| Informed-RRT\*, BIT\* | Sample only inside an ellipsoid that can still improve the current path | Informed-RRT\* suffers when the first path is itself hard to find. Both still slow down with dimension |
| Lazy edge evaluation | Collision-check edges only along candidate paths | Depends on the edge selector; limited in clutter |
| Learned samplers (e.g. the CVAE of Ichter et al.) | A network proposes samples for a classical planner | Speeds up the search, but the output is still a set of samples, not a path |
| Value Iteration Networks, Universal Planning Networks | A network emulates a planner end to end | Discrete tasks only, or no generalization to new environments |
| L2RRT | RRT in a learned latent space | A latent path need not correspond to a real path, or the reverse |

The 1/ε^d line deserves a number. To halve the gap to the optimum (ε from 0.2 to 0.1), a 2D problem needs about 4 times the samples and a 7D arm about 128 times (our arithmetic from the formula). That is why RRT\* takes seconds in the plane and minutes for an arm.

The gap: no method was fast like a network *and* came with a guarantee like a sampling-based planner.

## Key idea

Split the planner into two networks, then wrap them in a classical skeleton that checks everything they produce.

- **Enet** (encoder network) compresses the obstacle point cloud into a latent vector Z.
- **Pnet** (planning network) takes Z, the current configuration c_t and the goal c_T, and outputs the next configuration ĉ_(t+1). Feeding its output back in as the new current state grows a path one waypoint at a time.
- **The skeleton** is ordinary planning code: a collision checker validates every straight segment, failed segments are replanned, and RRT\* is the last resort.

Because Pnet runs with Dropout on, it is a random function. That pays off twice: a failed segment can be retried and will come out differently, and repeated calls give a spread of plausible samples for RRT\*.

![Figure 1. The same problem solved four ways. (a) MPNet places two intermediate waypoints (green) and is done. (b) RRT*, (c) Informed-RRT* and (d) BIT* reach a similar red path only after growing the large pink trees around it. (From the paper.)](fig1.jpg)

Figure 1 is the whole pitch in one picture. The three classical planners find the red path by building the pink trees. MPNet has no tree at all, only a few green waypoints.

**An analogy.** An experienced delivery driver given an address does not search the map. They think "to the big junction, past the gas station, then left at the school": a handful of waypoints from memory. Then they check each leg. If one leg is closed for roadworks, they rethink that leg alone. Only if that fails do they open the navigation app, and only for that leg. The driver's memory is Pnet, checking each leg is the collision checker, and the navigation app is RRT\*.

| Question | Learned sampler (Ichter et al.) | MPNet |
|---|---|---|
| What the network outputs | Samples for the planner's graph | The next waypoint of the path itself |
| Who builds the path | The classical planner, always | The network; the classical planner only on failed segments |
| Guarantee comes from | The uniform share of samples | The classical fallback (path mode) or the later uniform samples (sampling mode) |

## How it works

MPNetPath, the mode in which the network produces the path:

```flow
1. Encode the obstacles | Enet turns the point cloud into a latent vector Z, once per problem.
2. Bidirectional neural planning | Pnet alternately extends a path from the start and a path from the goal, one waypoint per call. After every step a straight-line check tries to join the two ends.
3. Lazy states contraction | Waypoints that can be skipped by a direct collision-free connection are removed.
4. Feasibility check | Every remaining segment is walked in small steps with the collision checker.
5. Neural replanning | Each pair of waypoints that cannot be connected becomes a new start and goal for step 2, for a fixed number of attempts.
6. Hybrid replanning | If a pair still fails, RRT\* plans between those two waypoints only.
```

![Figure 2. Left: training. Enet embeds the obstacle point cloud x_obs into Z; Pnet takes Z, the current state c_t and the goal c_T and predicts the next state. The gray box is the continual-learning constraint: the loss on a stored memory M must not go up. Right: at run time, Pnet's output is fed back as its next input, with some units dropped at random (dotted circles). (From the paper.)](fig2.jpg)

The two networks are two function calls:

```
Z       = Enet(x_obs)                 once per problem
ĉ_(t+1) = Pnet(Z, c_t, c_goal)        once per waypoint
```

x_obs is the obstacle point cloud, Z its embedding, c_t the current configuration and c_goal the goal. The hat on ĉ_(t+1) marks it as a prediction. The right half of Figure 2 shows the loop: the prediction becomes the next c_t.

### Step 1: Encode the obstacles

**In:** a raw point cloud of the obstacles, or a voxel grid. **Out:** one vector Z.

Enet is a fully connected network for point clouds or a 3D CNN for voxels. It runs once per planning problem, so its cost is paid a single time however many waypoints follow.

How it is trained depends on the problem. For the point-robot and SE(2) problems Enet is pretrained on its own as a contractive autoencoder (CAE): an encoder squeezes the point cloud into Z, a decoder tries to rebuild the point cloud from Z, and the loss is

```
l_AE = (1 / N_obs) · Σ ‖x − x̂‖²  +  λ · Σ (θ_e)²
```

x is a point cloud, x̂ its reconstruction, N_obs the number of training workspaces, θ_e the encoder weights and λ a regularization weight (value not given in the paper). The first term says "Z must contain enough to redraw the obstacles". The second, as printed, penalizes large encoder weights, which keeps the embedding from reacting wildly to small changes of the input. The authors report that this kind of autoencoder gave better planning performance than the other encoders they tried. After training the decoder is thrown away.

For the Baxter and SE(3) problems there is no separate pretraining: Enet and Pnet are trained together, and the gradient of the planning loss flows back into the encoder.

### Step 2: Bidirectional neural planning

**In:** Z, start, goal. **Out:** a coarse path, or nothing.

Two partial paths are kept: σ_a starts at the start, σ_b at the goal. Algorithm 3 in the paper is short enough to write out:

```
σ_a = [start],  σ_b = [goal]
repeat up to N times:
    c_new = Pnet(Z, end of σ_a, end of σ_b)
    append c_new to σ_a
    if steerTo(end of σ_a, end of σ_b):     # straight line is free
        return σ_a joined with σ_b
    swap σ_a and σ_b
return failure
```

Two details matter. First, the "goal" given to Pnet is not the original goal. It is the current end of the *other* path, so the two paths chase each other. Second, the swap at the end of each iteration makes the extension alternate: one step from the start side, one step from the goal side.

A toy trace (our numbers, not from the paper), in a 10 × 10 map with a wall in the middle:

| Iteration | Extended side | New waypoint | Straight line between the two ends |
|---|---|---|---|
| 1 | Start side, from (1, 1) | (3, 4) | Blocked by the wall |
| 2 | Goal side, from (9, 9) | (7, 6) | Blocked by the wall |
| 3 | Start side, from (3, 4) | (5, 5), in the gap | Free: join and return |

The result is start → (3, 4) → (5, 5) → (7, 6) → goal: a coarse path made of a few "critical states".

`steerTo` is the only place where geometry is checked. It walks the straight line between two configurations c1 and c2,

```
σ(δ) = (1 − δ) · c1 + δ · c2,     δ from 0 to 1 in small steps
```

and asks the collision checker at every step. With c1 = (0, 0), c2 = (4, 2) and δ = 0.25, the checked point is (1, 0.5). The paper uses different step sizes for global planning, replanning and the final check. The values are in the supplementary material, not in the paper.

Note what the global pass does *not* guarantee. Each new waypoint is collision-checked as a state, but the segment between two consecutive waypoints is only checked later. That is what Steps 4 and 5 are for.

### Step 3: Lazy states contraction

**In:** a path of waypoints. **Out:** a shorter list of waypoints.

This is what is usually called shortcutting or smoothing. For each waypoint c_i, try to connect it straight to a later waypoint that is not its neighbor. If `steerTo` says the line is free, delete everything in between. The paper implements it as a recursive function that leaves no redundant state.

It does two jobs. The path gets shorter, which is why MPNet's costs end up close to RRT\*'s although Pnet only imitates. And there are fewer segments left for the more expensive checks that follow.

### Step 4: Feasibility check

**In:** the contracted path. **Out:** "feasible", or the list of bad segments.

`isFeasible` runs `steerTo` on every consecutive pair. If all segments are free, the path is returned and the planner is done. Two consecutive waypoints whose segment hits an obstacle are called **beacon states**. The name fits: both are valid configurations, and they mark the two ends of a gap that still has to be bridged.

### Step 5: Neural replanning

**In:** the path with beacon pairs. **Out:** a refined path.

Each beacon pair is handed back to the bidirectional planner of Step 2 as a smaller problem: one beacon is the start, the other the goal. This is divide and conquer. The global problem was "cross the map", and the sub-problem is "get around this one corner".

Because Pnet is stochastic, the second attempt is not a repeat of the first. After each replanning pass the path is contracted again (Step 3) and checked again (Step 4). The loop runs at most N_r times, and each pass goes "deeper and finer" between the remaining beacons. N_r is in the supplementary material.

![Figure 3. One problem, start and goal in blue. (a) The coarse path from the bidirectional planner; yellow dots are beacon states whose connecting segment crosses an obstacle. (b, c) Neural replanning inserts new states (green) between the beacons until the segments are free. (d) Lazy states contraction skips the states that are no longer needed. (e) The final path. (From the paper.)](fig4.jpg)

How much does this step matter? The paper gives the number: without replanning, MPNet succeeds in only about 60–70% of problems. With neural replanning the batch-trained model reaches 94–99%.

### Step 6: Hybrid replanning

**In:** beacon pairs that survived N_r neural attempts. **Out:** a path, if one exists.

Any pair that is still unconnected goes to an oracle planner, RRT\* in the experiments. The oracle solves a short local problem, not the original one, so most of the speed is kept: in Table I hybrid replanning costs 0.04–0.42 s on average against 0.02–0.38 s for neural replanning alone.

**Why this is complete.** Every state MPNet keeps has passed the collision checker, so every beacon state is a valid start or goal for RRT\*. If a path exists between them, RRT\* finds one with probability approaching one. MPNetPath therefore inherits probabilistic completeness from its oracle. The paper states this as Theorem 1 with a proof sketch, under two assumptions: start and goal are collision-free, and at least one path exists. In the worst case MPNetPath also inherits the oracle's complexity, O(n log n) in the number of samples n.

Optimality is a different matter. MPNetPath has no optimality guarantee. Its path is as good as what Pnet learned from RRT\*, tidied by shortcutting.

### The other mode: MPNetSMP

Here RRT\* is in charge and the network only chooses where it samples (Algorithm 6):

```
c_rand = start
for i = 1 … n:
    if i < N_smp:  c_rand = Pnet(Z, c_rand, goal)      # informed sample
    else:          c_rand = uniform random sample
    give c_rand to RRT* as its next sample
    if c_rand reached the goal:  c_rand = start         # walk the route again
```

For the first N_smp iterations the "random" sample is Pnet's next state, stepping from the start toward the goal and starting over once the goal is reached. Thanks to Dropout each walk is a little different, so the samples form a band around the likely solution. After N_smp iterations RRT\* samples uniformly, as usual.

![Figure 5, top row. MPNetSMP feeding samples to RRT* in simple 2D (a, b) and complex 2D (c, d) problems. The pink tree stays in a narrow band around the red solution and does not spread over the map. Under each panel: time t and path cost c. (From the paper.)](fig3.jpg)

Compare the pink trees in Figure 5 with those in Figure 1 (b–d): the tree no longer fills the map. RRT\* itself is not modified, so its completeness and asymptotic optimality proofs apply unchanged (Proposition 2). The cost is speed: MPNetSMP is several times slower than MPNetPath in 2D and 3D, but the authors observe that its paths are the best of all methods.

### Training: three ways to feed the network

```flow
1. Generate expert paths | RRT\* solves many start–goal problems in each training workspace.
2. Cut paths into examples | Every waypoint c_t of a path, together with the path's goal c_T and the obstacle cloud, is an input. The next waypoint c_(t+1) is the label.
3. Fit Pnet (and Enet) | Minimize the squared error between predicted and expert next waypoint, in batch or as a stream.
```

**The loss.** One-step look-ahead, mean squared error:

```
l_Pnet = (1 / N_p) · Σ over paths j · Σ over steps i · ‖ĉ_(j, i+1) − c_(j, i+1)‖²
```

ĉ is Pnet's prediction, c the expert's waypoint, and N_p just averages. A path with five waypoints gives four training examples, all with the same goal. For SE(3), position and rotation are separated: l = l_p + β · l_q, where the predicted quaternion is divided by its norm before it is compared with the expert's, because a rotation must be a unit quaternion.

**Offline batch learning (B).** All data is available up front and the network is trained for about 100 epochs.

**Continual learning (C).** Data arrives as a stream of demonstrations, and the network takes a gradient step on each. The danger is catastrophic forgetting: a step that fits the new example can undo what was learned before. MPNet uses Gradient Episodic Memory (GEM). A small memory M of past examples is kept, and every update must satisfy

```
loss on M after the update  ≤  loss on M before the update
```

In practice this is checked with gradients. Let g be the gradient on the new example and g_M the gradient on the memory. If their inner product ⟨g, g_M⟩ is ≥ 0, the step also helps (or does not hurt) the memory and is taken as it is. If it is negative, g is replaced by the nearest vector g′ that satisfies ⟨g′, g_M⟩ ≥ 0, found with a small quadratic program.

A two-dimensional example (ours): g = (1, −2) and g_M = (0, 1). The inner product is −2, so the raw step would raise the memory loss. The nearest vector with a non-negative inner product is g′ = (1, 0): the part of g that fights the memory is cut off and the rest is kept.

Which examples go into M? The paper uses reservoir sampling, called global distribution matching: the i-th example of the stream replaces a random memory entry with probability |M| / i. With a memory of 1,000 and the 10,000th example, that is 10%. Every example of the stream ends up equally likely to be in the memory, so M mirrors the whole stream.

![Figure 13, upper panel. Success rate on seen environments (simple 2D) during continual learning, for four ways of choosing the memory. Blue: distribution matching (reservoir sampling). Green and red: reward and coverage maximization. Orange: "surprise", which keeps the examples with the largest errors and falls to about 82%. (From the paper.)](fig9.jpg)

Figure 13 compares four memory rules. Keeping the hardest examples ("surprise") sounds clever and is the worst: it settles near 82% while the others stay around 92–95% (read off the plot). The paper's explanation is that a memory full of high-loss examples makes the "do not increase the memory loss" constraint nearly impossible to satisfy.

A second memory, the replay buffer B\*, stores all demonstrations. Every r steps a batch from it is replayed with the same projected update. The authors found that this rehearsal reduces forgetting further.

**Active continual learning (AC).** The same stream, with one change: after a warm-up of N_c demonstrations, MPNet first tries to solve each incoming problem itself. The expert is called only when MPNet fails, and only that demonstration is used for training.

![Figure 8. Number of expert paths used for training, in thousands. Blue: batch and plain continual learning use all 400,000. Red: active continual learning asks the expert far less often, most clearly in simple 2D and complex 3D. (From the paper.)](fig8.jpg)

In Figure 8 active continual learning uses roughly 6,000 paths in simple 2D, 66,000 in complex 2D, 7,000 in complex 3D and 94,000 for the rigid body, against 400,000 for the other two modes (read off the bar chart).

| Training mode | How the data arrives | Success, neural replanning only (simple 2D / complex 2D / complex 3D / SE(2)) |
|---|---|---|
| Offline batch (B) | All paths at once, about 100 epochs | 99.30 / 99.71 / 99.11 / 94.21% |
| Continual (C) | As a stream, about 10 epochs | 93.33 / 83.44 / 89.88 / 83.77% |
| Active continual (AC) | As a stream; the expert is asked only when MPNet fails | 96.70 / 84.36 / 96.60 / 87.08% |

The authors add that the three modes reach similar success rates when given the same number of epochs. That statement comes without a table.

## Worked example

**Part 1. The pipeline on Figure 3.** Follow the five panels of Figure 3 from left to right.

| Panel | What MPNet does | State of the path |
|---|---|---|
| (a) Global planning | The two half-paths grow from start and goal and meet | A coarse chain of waypoints. Two segments cut through obstacle corners, and their endpoints are marked yellow |
| (b) Neural replanning | Each yellow pair is given to the bidirectional planner as a new start and goal | New green states appear in the gaps |
| (c) Steering | `steerTo` checks the new, shorter segments | All segments are collision-free now, but the path has many waypoints |
| (d) Lazy states contraction | Direct connections between non-neighbors are tried | Most intermediate states are skipped |
| (e) Result | | Start, two intermediate waypoints, goal |

No classical planner was needed in this example. If panel (b) had failed repeatedly, RRT\* would have been run between the two yellow states only.

**Part 2. Numbers for eight test cases.** Figure 4 overlays MPNet's path (red) on the RRT\* path (blue) for individual problems and prints the time t and cost c of each.

![Figure 4, top row. MPNetPath (red) against its teacher RRT* (blue) in two simple 2D problems (a, b) and two complex 2D problems (c, d). Under each panel, t_R and c_R are the time and path cost of RRT*, and t_MP and c_MP those of MPNet. (From the paper.)](fig5.jpg)

![Figure 4, bottom row. The same comparison in complex 3D (e, f) and for a rigid body in SE(2) (g, h), where the rectangles show the body's pose along the path. Red is MPNet, blue is RRT*. (From the paper.)](fig7.jpg)

| Case | RRT\* time / cost | MPNet time / cost | Speedup, cost change |
|---|---|---|---|
| (a) simple 2D | 4.96 s / 38.23 | 0.02 s / 39.17 | About 250×, 2.5% longer |
| (b) simple 2D | 5.35 s / 34.09 | 0.02 s / 34.31 | About 270×, 0.6% longer |
| (c) complex 2D | 6.83 s / 45.52 | 0.03 s / 44.31 | About 230×, 2.7% shorter |
| (d) complex 2D | 6.22 s / 40.93 | 0.04 s / 41.79 | About 160×, 2.1% longer |
| (e) complex 3D | 8.37 s / 49.38 | 0.07 s / 51.37 | About 120×, 4.0% longer |
| (f) complex 3D | 9.70 s / 43.35 | 0.08 s / 43.12 | About 120×, 0.5% shorter |
| (g) rigid body SE(2) | 26.61 s / 42.98 | 0.38 s / 43.69 | About 70×, 1.7% longer |
| (h) rigid body SE(2) | 27.81 s / 39.08 | 0.37 s / 39.71 | About 75×, 1.6% longer |

The last column is our arithmetic. Three things stand out. In (c) and (f) the two paths take different routes and MPNet's happens to be shorter: RRT\* stopped at a finite time is not optimal either. The speedup shrinks as the problem gets harder, from about 250× for a point in 2D to about 70× for the rigid body. And in (g) and (h) of the bottom row the red and blue rectangles follow nearly the same corridor, so the network has learned the teacher's route, not just its endpoints.

## Results

Classical planners are the OMPL implementations, on a 3.4 GHz Core i7 with 32 GB RAM and a GTX 1080. MPNet's networks are trained in PyTorch and exported with TorchScript so that they run inside OMPL. Four settings share one protocol: simple 2D, complex 2D and complex 3D with a point robot, and a rigid body in SE(2). Each is trained on 100 workspaces with 4,000 RRT\* paths each. The **seen** test set uses the same 100 workspaces with 200 new start–goal pairs each. The **unseen** set uses 10 new workspaces with 2,000 pairs each.

Metrics: mean planning time, path cost (Euclidean length) and success rate (share of test problems solved). NP means neural replanning only, HP hybrid replanning. B, C and AC are the three training modes.

**Mean planning time in seconds, seen workspaces** (Table I). Informed-RRT\* and BIT\* are run until their path is within 5% of the cost of MPNetPath's path. Means over five trials.

| Planner | 2D simple / complex | 3D complex | SE(2) |
|---|---|---|---|
| Informed-RRT\* | 1.06 / 1.60 | 2.99 | 15.58 |
| BIT\* | 0.59 / 1.79 | 0.19 | 7.16 |
| MPNetSMP with RRT\* (B) | 0.13 / 0.29 | 0.25 | 0.49 |
| MPNetPath NP (C) | 0.02 / 0.05 | 0.07 | 0.41 |
| MPNetPath NP (AC) | 0.03 / 0.06 | 0.08 | 0.53 |
| MPNetPath NP (B) | 0.02 / 0.04 | 0.06 | 0.38 |
| MPNetPath HP (B) | 0.04 / 0.13 | 0.09 | 0.42 |

**Mean planning time in seconds, unseen workspaces** (Table I, values in brackets)

| Planner | 2D simple / complex | 3D complex | SE(2) |
|---|---|---|---|
| Informed-RRT\* | 1.10 / 1.49 | 2.76 | 14.80 |
| BIT\* | 0.65 / 1.61 | 0.20 | 6.52 |
| MPNetSMP with RRT\* (B) | 0.13 / 0.23 | 0.23 | 0.39 |
| MPNetPath NP (C) | 0.02 / 0.05 | 0.08 | 0.39 |
| MPNetPath NP (AC) | 0.03 / 0.06 | 0.08 | 0.42 |
| MPNetPath NP (B) | 0.02 / 0.04 | 0.07 | 0.37 |
| MPNetPath HP (B) | 0.07 / 0.14 | 0.12 | 0.41 |

**Success rate in %, seen (unseen)** (Table II)

| Planner | 2D simple / complex | 3D complex | SE(2) |
|---|---|---|---|
| MPNetPath NP (C) | 93.33 (93.18) / 83.44 (83.78) | 89.88 (90.86) | 83.77 (86.18) |
| MPNetPath NP (AC) | 96.70 (97.83) / 84.36 (84.08) | 96.60 (95.28) | 87.08 (87.64) |
| MPNetPath NP (B) | 99.30 (98.30) / 99.71 (98.80) | 99.11 (97.76) | 94.21 (95.18) |
| MPNetPath HP (B) | 100 (100) / 100 (100) | 100 (100) | 100 (100) |
| MPNetSMP | 100 (100) / 100 (100) | 100 (100) | 100 (100) |

**7-DOF Baxter** (Table III). Ten cluttered tabletop scenes, each an L-shaped table with five everyday objects. Training uses 900 paths per scene, and the test uses 100 new start–goal pairs per scene.

| Method | Time (s) | Path cost | Success % |
|---|---|---|---|
| BIT\*, first path | 0.94 | 13.91 | 83.0 |
| BIT\*, run until within 40% of MPNet's cost | 9.20 | 10.78 | 56.0 |
| MPNetPath, continual training | 0.81 | 6.98 | 78.6 |
| MPNetPath, batch training | 0.59 | 7.86 | 87.8 |

![Figure 9, lower half. Two of the ten Baxter test scenes. Each row runs from the start configuration (left) to the goal configuration (right), where the arm reaches the blue duck among the other objects on the table. (From the paper.)](fig6.jpg)

**Rigid body in SE(3)**, OMPL's home-like scene with narrow passages: 2,000 training paths, 500 test pairs.

| Method | Time to first path (s) | Mean path cost |
|---|---|---|
| BIT\* | 2.84 | 836.85 |
| MPNet, continual training | 1.61 | 512.73 |
| MPNet, batch training | 0.96 | 457.80 |

![Figure 12 (one of the two cases shown). A rigid body, drawn in red at each waypoint, is moved through a home-like scene with walls, doorways and pillars. The red trail is one MPNet path, passing through the doorways between rooms. (From the paper.)](fig10.jpg)

How to read these numbers:

- **The yardstick is MPNet's own path.** The time tables ask how long the classical planners take to match MPNet's cost within 5%. Against its teacher, MPNetPath is reported as at least 100× faster with cost within 10%. The rigid-body cases in Figure 4 show about 70×, so read "at least" as "typically".
- **Text and table do not fully agree.** For simple 2D the text says MPNetPath is at least 80× faster than BIT\* and 30× faster than Informed-RRT\*. The table gives 0.59 / 0.02 ≈ 30× and 1.06 / 0.02 ≈ 53×. The same sentence gives 8× and 5× for MPNetSMP, and the table gives about 4.5× against BIT\* and 8× against Informed-RRT\*. The two planner names look swapped in the text (our reading).
- **BIT\* is not always behind.** In complex 3D it takes 0.19 s, faster than MPNetSMP (0.25 s).
- **Neural-only success is high but not 100%.** With batch training it is 94–99%. Hybrid replanning and MPNetSMP reach 100% in all four settings. Unseen workspaces give nearly the same rates (95–99% for batch training).
- **The oracle is cheap on average but not always.** Hybrid replanning adds 0.02–0.09 s to the mean. Its standard deviation in SE(2) is 0.30 s on a mean of 0.42 s, against 0.04 s for neural replanning: when RRT\* is called, that problem takes much longer.
- **Replanning carries much of the load.** Without it, success is only about 60–70%.
- **Baxter.** MPNet's paths cost a little over half of BIT\*'s first paths. When BIT\* is given more time, only 56% of the problems reach a cost within 40% of MPNet's. In a separate pick-and-place task, BIT\* needed about 3 minutes to get within 10% of MPNet's cost.
- **SE(3).** About 85% success. MPNet's first solutions are both faster and far shorter than BIT\*'s first solutions. The authors add that BIT\* needs up to several minutes to reach a similar cost.

## Limitations

- **Straight-line steering only.** `steerTo` interpolates linearly in configuration space. All experiments are geometric. There is no kinodynamic or nonholonomic system; kinodynamic planning appears only under future work.
- **Completeness is borrowed.** The pure network solves 94–99% at best. The guarantee comes from RRT\*, and so does the worst-case run time.
- **The teacher sets the level.** The paper says path quality "relies on the quality of its training data". MPNetPath has no optimality guarantee. Only MPNetSMP does, through RRT\*.
- **"Unseen" still means similar.** New workspaces are drawn from the same generator. The Baxter test uses the same ten scenes as training, with new start–goal pairs, and the SE(3) test uses the one scene it was trained in.
- **Not everything is under a second.** The paper claims a mean time below 1 s in all experiments, but the continual-learning model takes 1.61 s in SE(3).
- **The Baxter result is neural replanning only**, at 78.6–87.8% success. No hybrid result is given there, although that is where it would matter most.
- **Small inconsistencies.** The complexity section says the network succeeds without the oracle in "up to 90%" of cases, while Table II reports 94–99% for the batch model. The speedup sentence and Table I disagree, as noted above.
- **Details are outside the paper.** Network sizes, the Dropout rate, N, N_r, N_smp, step sizes and memory sizes are in the supplementary material on the project page.
- **Environment encoding is unsolved** by the authors' own account. It is their first item of future work.

## Questions you might have

**Q. Why does the network predict one waypoint at a time and not the whole path?**
A one-step predictor has a fixed input and output size whatever the path length, and it can be called from any state toward any target. That is exactly what the rest of the algorithm needs: the bidirectional planner calls it from both ends, and replanning calls it between two beacon states in the middle of the map. A network that output a whole path could not be reused on a sub-problem so easily. The paper calls this the one-step look-ahead strategy and does not compare it with whole-path prediction.

**Q. Dropout at test time sounds like adding noise. Why does it help?**
A deterministic Pnet would give the same waypoint every time for the same input, so retrying a failed segment would fail the same way. With Dropout each call uses a slightly different sub-network, and the outputs spread over nearby plausible waypoints. The paper uses that spread twice: as the retry mechanism in neural replanning, and as the sample generator in MPNetSMP. It does not study how the Dropout rate affects success.

**Q. If RRT\* is the fallback, where does the speed-up come from?**
From three places. Most problems never reach the fallback (94–99% with the batch model). When it is reached, RRT\* gets a short segment between two beacon states, not the whole problem. And everything before it is a handful of network calls and collision checks. Table I shows the result: the mean time with the fallback enabled is 0.04–0.42 s.

**Q. How is MPNetSMP different from Informed-RRT\*?**
Both focus the samples of RRT\*. Informed-RRT\* needs a first solution, then samples inside the ellipse that could contain a shorter one, so it does nothing for the search for the first path. MPNetSMP needs no first solution: the network proposes where the path probably goes from the first iteration, based on what similar environments looked like in training. It needs training data, which Informed-RRT\* does not.

**Q. Does it work in an environment it has never seen?**
In the paper's sense, yes: on 10 new workspaces the batch model keeps 95–99% success with neural replanning alone, about the same as on seen workspaces. But the new workspaces come from the same generator as the training ones (same kinds of obstacles, different placement). The Baxter and SE(3) tests change only start and goal. How it behaves in a truly different kind of scene is not tested. Our reading: expect more beacon states and more oracle calls, but not wrong answers, because the collision checker still verifies everything.

**Q. Mean squared error averages. What if there are two good ways around an obstacle?**
Then the MSE-optimal prediction lies between them, which may be inside the obstacle. The paper does not discuss this. It mentions that other losses such as an adversarial loss could be used. In MPNet a bad waypoint is not fatal: an invalid segment is caught by `steerTo` and replanned with a different Dropout mask. Our reading is that this is a large part of why replanning is needed in 30–40% of problems.

**Q. What would I need to reproduce this for my own robot?**
A planner that can produce thousands of expert paths per workspace (the paper uses 4,000 per workspace for 100 workspaces, 400,000 in total), a point cloud or voxel grid of each workspace, a collision checker, and a straight-line (or other) steering function. The networks are small enough to run inside OMPL through TorchScript. The exact layer sizes and hyperparameters are on the project page, not in the paper.

## Practical lens

**Where it fits a parking stack.** MPNetSMP is close to learned-sampling parking planners: a network proposes where the trajectory goes and RRT\* stays in charge. MPNetPath is the bolder option that those planners have not taken. The bidirectional neural planner also connects to prior work on learning-based sampling (JKRS 2026) with bidirectional planning characteristics. Parking is bidirectional by nature, and TargetTree-RRT\* already builds the goal side as a tree of continuous-curvature paths.

**What would break on a real car.**

- **`steerTo` is no longer a straight line.** It has to become a continuous-curvature or Reeds–Shepp connection with gear changes. Two collision-free poses may have no short feasible connection at all, so beacon states will be far more common than in their 2D maps.
- **Shortcutting is not free.** Skipping a waypoint requires a feasible curve between the remaining ones, and near a slot that curve may not fit.
- **Predicting poses with MSE.** Heading wraps around, and parking has several valid maneuvers for one slot. An average of two good maneuvers is not a good maneuver. Dropout noise may not be enough to separate the modes.
- **The encoder sees a fixed workspace.** In a garage the input is a local LiDAR or AVM occupancy that changes as the car moves.

**What you could try in a week.** Train a small Pnet on (x, y, cos θ, sin θ) waypoints from an existing sampling-based planner's parking solutions, conditioned on a local occupancy grid and the slot pose. Use it in MPNetSMP mode only, with the existing steering and collision check. Compare time to first solution and final cost against uniform sampling and against a learned committed-trajectory sampler. Also log how often a predicted pose cannot be connected at all: that number tells you whether MPNetPath is worth attempting.

**Paper opportunity.** "Hybrid replanning with a nonholonomic oracle." The network proposes coarse poses for the whole maneuver, and TargetTree-RRT\* is run only on the segments that fail to connect. MPNet's completeness argument carries over as long as the oracle is probabilistically complete. The question nobody has answered is how many beacon pairs a car-like system produces, and whether the oracle calls eat the speedup.

**What a 2026 reader should take from it.** The lasting idea is the division of labor: a network for the common case, a classical planner on the *failing segment only*, and a proof that inherits the classical guarantee. The paper also reports the uncomfortable number: without replanning a pure network succeeds 60–70% of the time. Any newer neural planner, whatever its architecture, should be asked the same two questions. What is the success rate with no fallback, and what is the fallback?

## Key terms

- **Enet / Pnet**: the encoder that embeds the obstacles into Z, and the network that predicts the next configuration from Z, the current state and the goal.
- **MPNetPath / MPNetSMP**: the mode in which the network outputs the path, and the mode in which it only supplies samples to RRT\*.
- **steerTo**: the function that walks a straight line between two configurations in small steps and collision-checks each one.
- **Beacon states**: two consecutive waypoints whose straight connection is in collision; MPNet replans between them.
- **Lazy states contraction**: shortcutting; removing waypoints that a direct connection can skip.
- **Hybrid replanning**: calling a classical "oracle" planner (RRT\* here) only between beacon states that neural replanning could not connect.
- **Gradient Episodic Memory (GEM)**: a continual-learning rule that projects each gradient so the loss on a stored memory of old examples does not increase.
- **Active continual learning**: learning from a stream in which the expert is asked for a demonstration only when the current network fails.
