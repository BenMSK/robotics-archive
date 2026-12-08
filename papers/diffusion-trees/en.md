> **TL;DR** DiTree keeps the kinodynamic RRT loop and changes one line: instead of trying a random control, it asks a diffusion-style policy (one-step flow matching) for a short action sequence, given the node's state, a target and a crop of the map around the node. Every edge is still simulated through the dynamics and collision-checked, so the tree stays feasible, and RRT's completeness proof carries over. Trained on a single maze, it solves 73.3% of trials on 15 unseen car scenarios within 120 s, against 45.0% for RRT, 47.3% for SST and 46.0% for the same policy used alone.

| At a glance | |
|---|---|
| **Task** | Kinodynamic motion planning: a collision-free trajectory that also obeys the robot's dynamics, in maps never seen in training |
| **Input → output** | Start state, goal region, full 2D occupancy map, dynamics model → a tree whose edges are simulated action sequences, and a trajectory from start to goal |
| **Core idea** | Use a diffusion / flow-matching policy conditioned on a local map crop as the action sampler of RRT; keep propagation and collision checking classical |
| **Tested on** | 15 queries on 7 unseen maze maps, a 6D dynamic car (CarMaze) and a 29D ant (AntMaze), 20 trials each, 120 s limit; one real corner-turning test with a small car |
| **Headline result** | CarMaze success 73.3% vs 47.3% for the best baseline (SST); AntMaze 35.7% vs 7.3% for the policy alone and 0% for RRT and SST |
| **Code** | A project page is given (sites.google.com/view/ditree); the paper itself does not say whether code is released |

## Why this paper

Sampling-based planners are trusted on real cars for one reason: whatever they return has been simulated and collision-checked. Their weakness is equally well known. A kinodynamic planner that picks controls at random spends most of its time on motions no driver would ever try.

Learned-sampling parking planners attack this from the state side. In a learned committed trajectory distribution planner (IROS 2023) and in LA3T\* (T-ASE 2025), a network says *where* good trajectories lie, and the planner draws its state samples there. This paper attacks the other half of the loop: *which controls to apply* from a chosen node. That matters for systems where no steering function exists, so "connect node A to sample B" is not available and the only way to grow the tree is to push controls through the dynamics.

Two more things make it worth a careful read. The policy is trained on **one** maze and then tested on warehouses, corridors and larger mazes, and the paper explains which design choices make that possible. And it reports its failures openly: there is one easy-looking corridor where the learned sampler does far worse than plain RRT.

## Before you read

- **Kinodynamic motion planning (KMP).** The robot's state x includes more than its pose (for a car: speed, steering angle), and it changes according to a differential equation ẋ = f(x, u), where u is the control. A valid plan is a control signal whose resulting trajectory starts at the start, ends in the goal region and never leaves free space. There is generally no closed-form solution.
- **Steering function vs. forward propagation.** Geometric planners such as RRT\* join two states with a straight line or, for a car, a Dubins / Reeds-Shepp / continuous-curvature curve. That connector is a steering function, and it exists only for a few simple systems. Without one, a planner can only pick a control, integrate f forward for a short time and see where the robot lands. This is forward propagation.
- **Kinodynamic RRT.** Repeat: draw a random state, find the tree node nearest to it, pick a random control, forward-propagate it from that node, and keep the new branch if it is collision-free. SST (Stable Sparse RRT) is a relative that also prunes nodes and converges to the optimal cost.
- **Diffusion policy and flow matching.** A diffusion policy is a network that turns random noise into a sequence of actions, conditioned on what the robot observes. A diffusion model does this by removing noise in many small steps. A flow matching (FM) model learns a velocity field that says in which direction to move the noisy sample, and it usually needs fewer steps. Both can produce several different good answers for the same input (go left around the pillar, or right).
- **Probabilistic completeness (PC) and full support.** A planner is PC if, when a solution with some clearance exists, the chance of finding it goes to 1 as the number of iterations grows. RRT's proof needs the control sampler to have **full support**: every small ball of controls must have a non-zero chance of being drawn.
- **Out-of-distribution (OOD).** Test situations that differ from the training data. Here: a policy trained in one maze, tested in others.

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| Kinodynamic sampling-based planners (RRT, SST) | Random controls, forward propagation, collision check | Exploration is uninformed. On the car they need most of a 120 s budget; on the 29D ant they never succeed. |
| Diffusion planners that output a whole trajectory | Denoise a fixed-length trajectory | No collision guarantee, even with obstacle guidance and refinement. Fixed horizon chosen in advance. Models that predict states (not actions) may violate the dynamics. |
| Diffusion policy alone (DP) | Roll the policy forward step by step | Fails sharply in maps unlike the training map. A rollout that goes wrong can only be thrown away. |
| Earlier learned policy + tree search (e.g. RL-RRT) | A learned local controller inside a tree | The policy gets no obstacle information, or only simulated LiDAR, which the RL-RRT authors themselves found weak in unseen mazes. |

The four weaknesses of pure diffusion planning that the paper lists are worth remembering, because DiTree is built to remove each one:

1. **No collision guarantee** → DiTree collision-checks every edge.
2. **Poor OOD behaviour** → the tree does the global search; the policy is only asked local questions.
3. **Fixed horizon** → the tree keeps adding edges until the goal is reached.
4. **No differential constraints** → the policy outputs actions, which are passed through the dynamics model.

## Key idea

Keep the planner's skeleton, replace its dice. In the generic tree planner (the paper's Algorithm 1) there is a line "pick an action". RRT fills it with a uniform random control. DiTree fills it with a sample from a learned conditional distribution:

```
u_1:N  ~  p( u_1:N | x_near, x_target, X_obs_near )
```

In words: draw a sequence of N actions from a distribution that depends on the tree node being expanded (`x_near`), on where we want to go (`x_target`), and on the obstacles close to the node (`X_obs_near`).

![Figure 1. A DiTree search tree for the ant robot in a maze that was not in the training data. Each curved segment is one tree edge, produced by the diffusion policy and then simulated. Notice that branches leave the same node in different directions. (From the paper.)](fig1.jpg)

**An analogy.** You are finding your way through an unfamiliar building. A careful surveyor (RRT) keeps a perfect sketch of every corridor he has walked, but at each junction he chooses a direction by rolling dice. A courier who has worked in a *different* building (the policy alone) walks fast and confidently, but when her instinct is wrong she ends up in a dead end and has to start again from the entrance. DiTree is the surveyor who, at every point on his sketch, asks the courier "which way would you go from here?", walks that stretch to check that it is really passable, and adds it to the sketch only if it is. A wrong tip costs one stretch, not the whole trip.

| | Kinodynamic RRT | Diffusion policy alone | DiTree |
|---|---|---|---|
| Who picks the control | Uniform random | The policy | The policy |
| Memory of explored states | Tree | None (restart from the start) | Tree |
| Collision-free result | Yes, by construction | Only if a rollout happens to be | Yes, by construction |
| Completeness guarantee | Yes | No | Yes (Theorem 1) |

## How it works

```flow
1. Collect expert data | One maze only. Car: A\* paths tracked with a PD controller. Ant: the existing D4RL dataset.
2. Train the policy | A UNet flow-matching model learns action sequences given state, relative goal and a local occupancy crop.
3. Select a node | As in RRT: draw a random state, take the nearest tree node x_near.
4. Sample actions | Target is the goal (85%) or the random state (15%). One denoising step gives an action sequence.
5. Propagate and re-sample | Simulate the actions, refresh the local crop, ask the policy again, until the edge is 64 steps long.
6. Check and add | The edge joins the tree only if it is collision-free. Repeat from step 3 until the goal is reached or time runs out.
```

![Figure 2. One DiTree iteration. Left: a tree node is chosen for expansion (blue glow) and the map around it is cropped. Centre: the crop is encoded and, together with the node's state and the goal, conditions the denoising network (a UNet), which turns Gaussian noise into an action sequence; the sequence then goes through the dynamic model and collision checking. Right: the new edge is added. Green dot: start. Red dot: goal. (From the paper.)](fig2.jpg)

### Step 1: Collect expert data

Each robot gets its own dataset, and both come from the same single map, D4RL's "Large" AntMaze.

- **Ant.** The D4RL benchmark already ships expert trajectories.
- **Car.** CarMaze is the authors' own environment, so they build the data: plan a path with A\* on a discretised grid, drive it with a PD controller through the car dynamics, and keep only the collision-free runs.

States close to obstacles are filtered out of the training data "to encourage relevant planning behaviors". The practical effect, which shows up later on the real car, is that the policy learns to keep a margin from walls. The paper does not give the dataset size.

### Step 2: Train the policy

The policy is a flow-matching model with a UNet backbone. Training takes 2 hours on one RTX 3090. Three inputs condition it:

1. the current state of the robot (`x_near`),
2. the target state, which during training is always the scenario's goal,
3. a local occupancy grid around the robot.

Two choices here are the reason "train once, plan anywhere" is plausible:

- **The target is expressed relative to the robot.** The policy never sees global coordinates, so its behaviour does not depend on where in the map the robot is or which way the map is rotated.
- **Only nearby obstacles are shown, in the robot's own frame.** Learning to react to *all* obstacles of an arbitrary scene would need a huge and varied dataset. A local crop of walls looks much the same in any maze, a warehouse or a corridor. The price is that the policy is short-sighted, and the tree has to supply the long-range reasoning.

The paper does not give the crop size, the grid resolution, the length of one predicted action chunk or the network size. A Transformer backbone is left for future work because it is sensitive to hyperparameters.

### Step 3: Select a node

Nothing new here, on purpose. DiTree uses RRT's rule: sample a random state `x_rand` in the state space and pick the nearest tree node `x_near` (nearest-neighbour search with SciPy's KD-tree). For the ant, the distance uses only the (x, y) position, so that the other 27 state dimensions do not drown out "where the robot is".

Why keep this step random? It is what makes the tree spread into unexplored regions (the Voronoi bias of RRT), and it is one of the three ingredients of the completeness proof below.

### Step 4: Sample an action sequence

**Choosing the target.** At test time the policy is not always conditioned on the true goal. With some probability the target is replaced by a randomly sampled state `x_rand` (the paper uses the same symbol as for the random state of Step 3). The paper calls the mixing knob the **diffusion goal bias (DGB)** and uses 85%: reading the ablation, that means 85% of expansions are conditioned on the real goal and 15% on the random state. A policy that is always told "go to the goal" proposes similar actions again and again; telling it "go over there" now and then produces different branches.

**Generating the actions.** A flow-matching model defines a velocity field v_θ(u, t). Starting from Gaussian noise u_0 at time t = 0, you follow the field to t = 1 and arrive at a sample u_1. Numerically this is done in Euler steps (the paper's Eq. 1):

```
u_(t+Δt) = u_t + v_θ(u_t, t) · Δt
```

In words: move the current sample a small step in the direction the network points. With ℓ steps, Δt = 1/ℓ.

DiTree uses **one** step, so Δt = 1 and the whole generation is `u_1 = u_0 + v_θ(u_0, 0)`: one network call. A one-number illustration (toy numbers, not from the paper): the noise for some steering-rate entry is u_0 = 0.3, the network outputs v = 0.5, and the action is 0.8. With 16 steps the network would be called 16 times, each time moving the sample by one sixteenth of the predicted velocity, for a more accurate sample at 16 times the cost.

### Step 5: Propagate, and re-sample along the way

The sampled actions are applied one after another to the dynamics model, each held for a time step dt. Because the policy only sees a local crop, DiTree uses it as a **model predictive control (MPC) policy inside the edge**: after some actions have been executed, the crop is taken again at the new position and the policy is asked again. An edge can therefore be much longer than the policy's field of view. Propagation stops at a preset **propagation duration**, 64 action steps in the main experiments.

The car's dynamics model, a single-track dynamic model, shows why "random controls" is such a poor strategy here. The state is (x, y, ψ, v, D, δ): position, heading, speed, throttle and steering angle. The controls are the *rates* of throttle and steering, (Ḋ, δ̇).

```
ẋ = v · cos(ψ + c1·δ)        ẏ = v · sin(ψ + c1·δ)
ψ̇ = v · c2 · δ               v̇ = (F_x / m) · cos(c1·δ)
F_x = (c_m1 − c_m2·v)·D − c_r2·v² − c_r0·tanh(c_r3·v)
```

In words: the car moves in the direction of its heading plus a slip term proportional to steering; the heading turns faster at higher speed and larger steering angle; the speed changes with the drive force F_x, which is throttle times a motor gain that fades with speed, minus quadratic and static rolling resistance. Because the planner only controls how fast throttle and steering change, the steering wheel cannot jump. A random δ̇ applied for a moment barely changes anything, and a coherent turn needs a consistent sequence of rates, which is exactly what a policy trained on driving data produces. The constants c1, c2, c_m1 and so on are not listed; the paper uses the defaults of the reference implementation it borrows.

### Step 6: Check and add, and why this is still complete

Collision checking models the robot as a set of spheres and tests them against nearby occupancy cells. If any state along the edge collides, the whole edge is discarded. Otherwise the end state becomes a new node. The loop ends when a node lands in the goal region.

**Theorem 1 (completeness).** If the dynamics are Lipschitz-continuous and the action sampler has full support, then RRT-based DiTree finds a solution to any robust problem with probability at least

```
1 − a · e^(−b·k)
```

where k is the number of iterations and a, b > 0 are constants. In words: the chance of *not* having a solution shrinks exponentially with the number of iterations. A toy reading (numbers ours, not from the paper): with a = 1 and b = 0.01, after k = 500 iterations the bound is 1 − e^(−5) ≈ 0.993.

**How the proof goes.** It reuses the known proof for kinodynamic RRT. Take any solution trajectory with clearance, place landmark states x_0 … x_m along it at equal time spacing, and put a small ball around each. The tree must hop from ball i to ball i+1. One hop succeeds in one iteration with probability at least

```
ρ_i = p_x · p_t · p_u
```

- p_x: the node chosen for expansion lies in ball i. This depends only on node selection, which DiTree did not change.
- p_t: the propagation duration falls in a suitable window. Also unchanged.
- p_u: the sampled control is close enough to the nominal control of the solution. For RRT this is the chance that a uniform sample lands in a small ball of controls. For DiTree, all N actions of the sequence must land in that ball, so p_u is the product of N such chances. It is positive if, and only as long as, the policy has full support.

**Why a diffusion model has full support.** The sample is u_1 = T(u_0), where u_0 is Gaussian noise and T is the map obtained by integrating the velocity field. A Gaussian puts positive probability on every open set, and for a Lipschitz, smooth field T is a continuous invertible map onto its image, so the set of noise values that end up in any given ball of outputs is open and has positive probability. In the stochastic (SDE) sampler the last step adds Gaussian noise, which gives the same conclusion directly. If a model does not strictly satisfy this, the paper notes that adding a little Gaussian noise to the output restores it.

What this buys is "eventually", not "quickly". Our reading: in an out-of-distribution scene the policy may put a very small probability on the control the solution needs, the constant b then becomes tiny, and the guarantee says little about a 120 s budget. The Corridor result below is a concrete case.

**Asymptotic optimality.** RRT gives no guarantee on path quality. The paper sketches how to get one: run DiTree on top of AO-RRT, which adds the accumulated cost as an extra state dimension and is otherwise RRT, so the same argument applies. SST would need its own proof, left for future work. Neither is implemented or tested.

## Worked example

**Part 1. One iteration in a parking aisle.** Toy numbers for illustration, not from the paper. The map is a garage: the car is in an aisle, the goal is around a corner 25 m away.

| Stage | What happens |
|---|---|
| Select | `x_rand` falls in the next aisle. The nearest tree node is x_near = (x 12.0 m, y 3.0 m, ψ 0°, v 1.5 m/s, D 0.2, δ 0). |
| Target | A random draw gives 0.41, below 0.85, so the policy is conditioned on the true goal, expressed in the car frame: 20 m ahead, 15 m to the left. |
| Observe | The occupancy grid around the car is cropped and rotated into the car frame: pillars on the right, an opening ahead on the left. |
| Sample | Gaussian noise goes through one network call and becomes a sequence of (Ḋ, δ̇) pairs: steering rate positive for a while, then negative, with a slight lift of the throttle. |
| Propagate | The single-track model integrates the actions. Part-way, the crop is refreshed and the policy is asked again. After 64 steps the car is at x_new, 6 m further on, heading 35° into the opening. |
| Check | Every state on the edge is tested against the grid. No collision: x_new and the edge join the tree. |

If the same node is expanded again while conditioned on a random state on its right, the policy returns a different sequence and the tree gets a second branch from the same place. RRT would have applied one random pair (Ḋ, δ̇) for the whole edge, most likely a gentle drift into a pillar.

**Part 2. Two real scenarios from the paper: one win, one loss.** In *Warehouse 1* (car), RRT succeeds in 50% of trials and SST in 55%, taking about 90 s when they do. The policy alone never succeeds. DiTree succeeds in 95% with a mean time of 21.7 s, and its trajectories are shorter (30.80 vs 37.31 for RRT). The tree and the policy each fail alone and work together.

*Corridor* goes the other way.

![Appendix D.1.2, Corridor panel (the paper gives it no figure number). Results for the Corridor scenario (car). Top left: share of trials solved by a given search time; the orange DiTree curve stays near 10% while RRT, SST and DP all reach 100%. Bottom left: the map, a zig-zag passage with the car in white and the goal in red. The table shows that DiTree's rare solutions are as short as DP's (8.47 vs 8.42) and much shorter than RRT's (14.77). (From the paper, appendix D.1.2.)](fig8.jpg)

In the Corridor panel above, the map is a short zig-zag passage. RRT, SST and the policy alone all reach 100%. DiTree reaches 10%. The authors looked at the search tree and found that most nodes had reached configurations from which the car cannot get to the goal without hitting something. Every time such a node is selected, the iteration is wasted. Our reading: the policy drives fast and committed toward the goal, the 64-step edges end in states that are collision-free but doomed, and RRT's nearest-node rule keeps picking them because they are the closest to the goal side. RRT has no pruning, so nothing removes these traps.

## Results

**Setup.** Seven unseen maps (Race, Warehouse, Corridor, Huge, Large, XL, Smiley) give 15 start-goal queries. Each method runs 20 trials per query with a 120 s limit, so one trial is worth 5 points. **Success rate (SR)** is the share of trials that return a collision-free path. **Runtime (RT)** is the mean planning time over the successful trials only. Baselines: RRT and SST from OMPL (C++), and **DP**, the same policy checkpoint used alone, which repeatedly rolls out from the start until one rollout reaches the goal without collision. DiTree itself is written in Python. Everything runs on an RTX 3090.

![Figure 3. Top left: the single training map (D4RL Large). The rest are the unseen test maps, from the dense Huge maze to the open Warehouse and the short Corridor, plus the real-car track on the bottom right. The white rectangle is the car, the red dot the goal. (From the paper.)](fig3.jpg)

**CarMaze, success rate (%)**

| Scenario | RRT / SST | DP | DiTree |
|---|---|---|---|
| Race | 0 / 0 | 5 | **45** |
| Warehouse 1 | 50 / 55 | 0 | **95** |
| Warehouse 2 | 20 / 65 | 100 | 100 |
| Warehouse 3 | 95 / 90 | 70 | **100** |
| Corridor | **100 / 100** | **100** | 10 |
| Huge 1 | 35 / **50** | 0 | 5 |
| Huge 2 | 50 / 50 | 100 | 100 |
| Huge 3 | 95 / 85 | 0 | **100** |
| Large 1 | 65 / 50 | 100 | 100 |
| Large 2 | 0 / 0 | 5 | **45** |
| XL 1 | 50 / 55 | 30 | **75** |
| XL 2 | 0 / 0 | 0 | **65** |
| XL 3 | 0 / 0 | 0 | **60** |
| Smiley 1 | 15 / 10 | 80 | **100** |
| Smiley 2 | 100 / 100 | 100 | 100 |
| **Average** | 45.0 / 47.3 | 46.0 | **73.3** |

**CarMaze, mean runtime of successful trials (s)**

| Scenario | RRT / SST | DP | DiTree |
|---|---|---|---|
| Race | – / – | 93.5 | 40.3 |
| Warehouse 1 | 90.2 / 95.1 | – | 21.7 |
| Warehouse 2 | 91.2 / 98.4 | 23.2 | 9.3 |
| Warehouse 3 | 65.5 / 68.3 | 51.0 | 31.3 |
| Corridor | 66.8 / 57.1 | 24.2 | 44.2 |
| Huge 1 | 88.2 / 70.5 | – | 115.2 |
| Huge 2 | 58.6 / 56.7 | 0.5 | 4.0 |
| Huge 3 | 61.0 / 50.5 | – | 14.0 |
| Large 1 | 91.2 / 95.6 | 2.1 | 19.9 |
| Large 2 | – / – | 12.9 | 41.7 |
| XL 1 | 79.0 / 79.9 | 33.2 | 50.7 |
| XL 2 | – / – | – | 43.0 |
| XL 3 | – / – | – | 51.0 |
| Smiley 1 | 95.4 / 71.7 | 51.4 | 8.6 |
| Smiley 2 | 31.0 / 29.6 | 0.7 | 5.1 |
| **Average** | 67.3 / 66.2 | 20.7 | 23.3 |

**AntMaze, success rate % (mean runtime s).** RRT and SST failed in every trial of every scenario.

| Scenario | DP | DiTree |
|---|---|---|
| Race | 0 | **30** (87.7) |
| Warehouse 1 | 0 | **45** (87.2) |
| Warehouse 2 | 0 | **25** (94.3) |
| Warehouse 3 | 0 | **10** (106.3) |
| Corridor | 60 (47.4) | **100** (19.1) |
| Huge 1 | 0 | **50** (62.2) |
| Huge 2 | **35** (66.0) | 20 (20.3) |
| Huge 3 | 5 (19.6) | **80** (51.6) |
| Large 1 | 10 (74.4) | **50** (66.6) |
| Large 2 | 0 | **20** (63.2) |
| XL 1 | 0 | **60** (66.2) |
| XL 2 | 0 | 0 |
| XL 3 | 0 | 0 |
| Smiley 1 | 0 | **15** (97.3) |
| Smiley 2 | 0 | **30** (74.9) |
| **Average** | 7.3 (54.5) | **35.7** (59.4) |

![Figure 4, left and middle. Share of all trials solved by a given search time, averaged over the 15 scenarios. Left (car): DiTree (orange) passes 50% within about 15 s (plot reading) and ends at 73%; DP (brown) starts fast but flattens near 46%; RRT and SST climb slowly to about the same level. Middle (ant): RRT and SST stay at zero. (From the paper.)](fig4.jpg)

How to read these numbers:

- **The gain is in the hard maps.** In Race, Large 2, XL 2 and XL 3 the classical planners solve nothing and the policy alone solves 0–5%. DiTree solves 45–65%. These are the long, winding queries where a rollout needs many correct decisions in a row and random controls need too many iterations.
- **The policy alone is all-or-nothing.** DP scores 100% in five car scenarios and 0–5% in seven. Where it works it is the fastest method by far (0.5 s in Huge 2 against 4.0 s for DiTree). The tree costs time in easy cases and pays off in the others.
- **DiTree loses twice on the car.** Corridor (10% vs 100%) and Huge 1 (5% vs 50% for SST). On the ant it loses Huge 2 to DP (20% vs 35%) and solves nothing in XL 2 and XL 3.
- **The paper's summary numbers do not match its own table exactly.** The abstract says "on average a 30% higher success rate". The text says 26% on the car and 28% on the ant. The table gives 73.3 − 47.3 = 26.0 points over the best car baseline and 35.7 − 7.3 = 28.4 points on the ant. The text also says DiTree is "4× faster than classical SBPs"; the table's averages give 67.3 / 23.3 ≈ 2.9×. And because runtime is averaged over successes only, methods that solve different trials are not being timed on the same problems.
- **Paths are shorter than RRT's.** The paper says 25–50% shorter. In Figure 4 (right) the mean ratio to RRT's length is a bit above 60% for DiTree and DP and above 90% for SST (plot reading). Shorter here comes from the expert data, not from any optimisation in the tree.

![Figure 4, right. Average trajectory length as a percentage of RRT's length in the same scenario (car). The y-axis runs from 0 to 100% with grid lines every 25%. SST is close to RRT; DP and DiTree are clearly shorter. (From the paper.)](fig5.jpg)

**Ablations** (on separate validation scenarios, which the paper does not list).

![Figure 5, left panel. Diffusion goal bias. DGB 0 (red, always conditioned on a random state) and DGB 85 (purple) end highest, around 75–78%; the values in between and DGB 1 (orange, always the goal) end near 50–56%. Plot reading. (From the paper.)](fig6.jpg)

- **Diffusion goal bias.** 0% and 85% give the highest success. The paper explains that complex scenarios benefit from 0% because of the extra exploration, while in simple ones it gives much longer trajectories, so 85% is used. The paper's one-sentence definition of DGB reads as the share of conditioning on `x_rand`, but the discussion ("85% promoting rapid expansion toward the goal") only makes sense if DGB is the share of goal conditioning, and the legend's "DGB 1" is then 100% goal. We follow that reading.

![Figure 5, middle panel. Number of denoising iterations per sample. The y-axis is the same success rate as in the left panel (0–100%, grid lines every 25%). One iteration (red) is best over the whole time range; 16 iterations (orange) is clearly worst. (From the paper.)](fig7.jpg)

- **Denoising iterations.** One step is best, 16 is worst. This is the opposite of ordinary diffusion policies, where more steps give better actions. Inside a tree, a rough suggestion that arrives quickly is worth more than a polished one, because the tree can try several.
- **Propagation duration.** Fixed 32, 64 or 128 steps, a random value in 32–128, and a schedule that shortens the edge (128 → 96 → 64) when a node is revisited were compared. Fixed 64 was best "by a slight margin".
- **Where the time goes.** RRT and SST issue about 798.6k collision checks per minute of planning in a typical scenario; DiTree issues 10.5k. DiTree spends 94.34% of its runtime on policy inference. The bottleneck has moved from geometry to the network.

**Real car.** A small car turns a sharp corner on a track (bottom right of Figure 3). Ten trajectories are planned with DiTree and ten with RRT, using the default model parameters with no system identification. Each is smoothed with a cubic spline and tracked by a pure-pursuit controller, with OptiTrack motion capture for state estimation.

![Figure 7 (first six of ten runs). DiTree on the real car. Red: planned path. Blue: executed path. The plans are smooth single curves through the middle of the track and the car follows them without touching the walls. Axes in metres. (From the paper.)](fig9.jpg)

![Figure 8 (first six of ten runs). RRT on the same track. The planned paths (red) wiggle and loop, the executed paths (blue) cannot follow, and yellow X marks are collisions. Only trajectories 1 and 6 finish without a collision. (From the paper.)](fig10.jpg)

| | RRT | DiTree |
|---|---|---|
| Runs with at least one collision (of 10) | 8 | 0 |
| Mean deviation from the planned path | 0.5 m | 0.28 m |

Both planners return collision-free plans, so this is a test of how trackable the plans are. RRT's random-control edges produce paths that a simple controller cannot follow near walls; DiTree's edges inherit the smoothness and wall margin of the expert data.

## Limitations

What the authors state:

- **Full map knowledge.** All obstacles and their geometry are assumed known at planning time. No dynamic or partially observed scenes.
- **Approximate dynamics.** The planner's guarantees hold for the model, not for the real robot.
- **2D occupancy grids only.**
- **Needs expert demonstrations.**
- **A bare-bones, unparallelised Python implementation** that does not exploit batched inference.

What we notice:

- **Far from real time.** Successful car plans take 4–51 s on average on an RTX 3090 (115 s in Huge 1), with a 120 s limit. The time-versus-success curve is what matters for a vehicle, and in Figure 4 DiTree needs about 15 s to solve half of the car trials (plot reading).
- **Success tops out well below 100%.** 73% on the car and 36% on the ant. For the ant, two scenarios stay at 0%.
- **Learned sampling can be worse than random.** Corridor and Huge 1. There is no fallback to uniform controls and no pruning of trapped nodes; the authors name pruning and better node selection as possible fixes but do not test them.
- **The guarantee is weak in practice.** Probabilistic completeness only says the solution comes eventually. Also, the full-support argument is made for the continuous flow; the implementation uses a single Euler step and presumably bounded actions, and the paper does not discuss whether every needed control stays reachable there, apart from the remark about adding output noise. This is our reading.
- **Small evaluation.** 20 trials per query (one trial = 5 points), and the real test is one corner with motion capture.
- **Unequal implementations.** OMPL's C++ planners are driven through Python bindings and the environments' `step()` function; how much that slows them is not measured.
- **Missing details.** Dataset size, crop size, grid resolution, time step, action-chunk length, network size, goal tolerance and the validation scenarios are not given. No optimal planner (AO-RRT, SST backbone) is tested, although the theory section discusses it.

## Questions you might have

**Q. The policy can already drive. Why wrap a tree around it?**
Because alone it has no memory and no guarantee. The DP baseline uses the same checkpoint, the same dynamics and the same collision check, but each rollout starts from the start state; one wrong turn wastes the whole rollout. It scores 100% in five car scenarios and at most 5% in seven. The tree lets the search resume from any state reached so far, and the 15% of expansions aimed at random states produce branches the goal-directed policy would never try.

**Q. Why is one denoising step better than sixteen?**
The planner is judged on success within a time budget, and 94% of that budget goes to inference. Sixteen steps make each sample roughly sixteen times more expensive, so the tree gets far fewer edges. Each edge is also verified by simulation and collision checking, so a coarse sample cannot produce an invalid result, only a wasted iteration. The paper puts it as using the model "not to execute entire trajectories, but to prioritize promising search directions".

**Q. How can a policy trained in one maze work in a warehouse?**
It is never asked a global question. It sees a crop of nearby obstacles in its own frame and a target relative to itself, and both look similar in any 2D map made of walls and free space. Long-range routing is done by the tree: RRT's random node selection spreads nodes over the map, and the policy only has to produce a sensible next stretch from each. Note the test maps are all 2D grid worlds for the same two robots; the claim is about new layouts, not new robots or sensors.

**Q. What does "provably safe" mean here?**
That any returned trajectory has been simulated with the dynamics model and collision-checked against the known map, exactly as in RRT. It does not cover model error, unknown obstacles or tracking error. The real-car test makes the point: RRT's plans were also "provably" collision-free, and eight of ten runs hit a wall while being tracked.

**Q. How is this different from learned state sampling such as Neural RRT\*?**
Neural RRT\* and similar methods learn *where* in the state space to put samples, and still need a steering function or straight lines to connect them. That works for geometric planning. DiTree learns the *edge itself*: the controls that leave a node. It needs no steering function, so it applies to a car with throttle and steering-rate dynamics or to a legged robot. Node selection stays uniform, as in RRT.

**Q. What would I need to run this myself?**
A dynamics model you can step, a 2D occupancy map and a collision checker, expert trajectories from at least one map, a GPU for training (2 hours in the paper) and for planning, and a kinodynamic RRT loop. The paper leaves out several numbers you would have to choose yourself, including the crop size and the length of one action chunk.

## Practical lens

**Where it fits a parking stack.** This is the action-space twin of state-space learned-sampling planners. In those planners, the network proposes states and a steering function with continuous curvature connects them. DiTree proposes controls and has no connector at all. For low-speed parking a good steering function does exist, so state sampling is the natural approach there. DiTree's home is where dynamics matter and steering functions run out: faster driving on campus roads, or any platform with real dynamics, such as legged robots. Two ideas transfer directly even without adopting the method. First, conditioning on an ego-frame local crop and a relative target is what makes one training map enough; the same choice could be tested on a state-sampling network. Second, the diffusion goal bias is a fixed 85 / 15 mix, and the ablation shows the best value depends on how hard the scene is (0% for complex scenes, 85% for simple ones). That is the situation an adaptive biasing ratio, as in LA3T\*, is designed for.

**What would break on a real car.**

- **Time.** Mean planning times of 4–51 s on an RTX 3090, with 94% of the time in inference, does not fit an onboard real-time budget.
- **The final pose.** Forward propagation ends "somewhere in the goal region". Parking needs an exact pose inside the slot. A target-tree parking planner handles this by growing pre-built continuous-curvature paths out of the goal and connecting to them; a propagation-only tree has no way to connect exactly.
- **Narrow dead ends.** The Corridor failure is a narrow-passage failure: edges that end in collision-free but hopeless states. A parking lot is full of such states (nose against a wall at speed).
- **Reversing.** The car data comes from A\* paths tracked by a PD controller. Whether any reverse driving or direction switching is in the data is not stated; multi-point turns would need it.
- **Known static map.** Other cars and pedestrians moving in the aisle are outside the method.

**What you could try in a week.** Build the smallest version on a parking-lot grid: a kinodynamic RRT with a kinematic or single-track car model, and a one-step flow-matching policy trained on trajectories from a state-sampling parking planner in one lot, conditioned on an ego-frame crop and the relative goal. Test in two other lots. Report the success-versus-time curve against that state-sampling planner, and add one arm DiTree does not have: mix in uniform controls at a ratio that follows the policy's confidence, and see whether the Corridor-style failure disappears.

**Paper opportunity.** Two gaps are visible. (1) *Adaptive mixing for action samplers*: DiTree has no fallback when the policy is confidently wrong; carrying an adaptive biasing ratio over to action sampling, with pruning of trapped nodes, targets exactly the two scenarios where DiTree loses to RRT. (2) *A goal-side structure for kinodynamic trees*: combine learned forward edges with a target tree of exact paths near the goal, so the dynamic approach is learned and the final pose is exact. Bidirectional search is what bidirectional learning-based sampling exploits, and DiTree is strictly one-directional.

## Key terms

- **Kinodynamic motion planning (KMP)**: planning a trajectory that is collision-free and also satisfies the robot's dynamics ẋ = f(x, u).
- **Forward propagation**: integrating the dynamics from a state under chosen controls to get a new state and the trajectory between them.
- **Steering function**: a routine that computes a feasible trajectory between two given states; available only for simple systems.
- **Diffusion policy (DP)**: a generative model that maps noise to an action sequence, conditioned on observations.
- **Flow matching (FM)**: a generative model that learns a velocity field carrying noise samples to data samples; here sampled with a single Euler step.
- **Diffusion goal bias (DGB)**: the share of expansions in which the policy is conditioned on the true goal instead of a random state (85% in the paper, by our reading of the ablation).
- **Propagation duration**: the number of action steps that form one tree edge (64 in the paper).
- **Probabilistic completeness (PC)**: the probability of finding an existing solution tends to 1 as iterations grow.
- **Full support**: every open set of actions has non-zero probability under the sampler; the condition that lets RRT's completeness proof carry over.
