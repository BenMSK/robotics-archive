> **TL;DR** PAKR is a kinodynamic RRT written in plain JAX that tries thousands of control inputs per step on the GPU. It does not rewire like RRT\*. It throws the tree away and plans again under a tighter cost bound (the AO-x scheme), so rough millisecond plans converge toward optimal ones. On a unicycle among obstacles it finds a first solution in 1.3 ms, where iDb-A\* needs 254 ms and SST\* 600 ms, and its final cost is on par with or better than theirs on three of four benchmark systems.

| At a glance | |
|---|---|
| **Task** | Find a low-cost trajectory that obeys the robot's equations of motion, in milliseconds |
| **Input → output** | Dynamics function, start state, goal region, obstacles, cost → a sequence of constant-control segments reaching the goal, improved until the time budget ends |
| **Core idea** | A batched forward-propagation RRT compiled into one GPU kernel, restarted again and again under a falling cost bound (AO-x) instead of rewiring |
| **Tested on** | Kino-PAX's three 3D environments, four DynoBench problems, three simulator-in-the-loop tasks; RTX 4090; simulation only |
| **Headline result** | Unicycle 2: first solution in 1.4 ms (SST\* 398 ms), final cost 4.75 s (SST\* 6.95 s), 100% success |
| **Code** | Open source: github.com/CoMMALab/pakr |

## Why this paper

A car is a kinodynamic system. It cannot slide sideways, and its steering angle cannot jump. For the simplest car model, Reeds-Shepp curves join any two poses exactly, and that exact connection is what lets RRT\* rewire in a parking lot and lets TargetTree-RRT\* (T-ASE 2022) attach continuous-curvature segments. Add speed, acceleration or steering rate to the state and the closed-form connection is gone. Rewiring goes with it.

PAKR shows another way to reach optimality: no connection between states at all, only forward simulation, made fast by brute force on a GPU. It comes from the same lab as pRRTC and is its kinodynamic sibling. It is also short, readable Python instead of hand-written CUDA, so it is realistic to try on one's own vehicle models.

## Before you read

- **Kinodynamic planning.** The planner must respect the equations of motion ẋ = f(x, u), where x is the state and u the control input, not only avoid obstacles. A path that looks fine geometrically may be impossible to drive. Example: a unicycle with state (x, y, θ) and control (v, ω) moves by ẋ = v·cos θ, ẏ = v·sin θ, θ̇ = ω. It can only move along its heading.
- **The boundary value problem (BVP).** "Find the control that takes the system exactly from state A to state B" is a two-point BVP. Geometric planners solve it with a straight line. For most nonlinear systems there is no formula, and solving it numerically is slow.
- **Forward propagation.** Kinodynamic RRT avoids the BVP. It picks a tree node, applies a control for a short time, simulates, and adds the state where the system ends up. The new edge is feasible by construction, but you do not get to choose where it lands.
- **Probabilistically complete vs. asymptotically optimal (AO).** Complete means a solution is found with probability approaching 1 if one exists. AO is stronger: the cost of the returned solution approaches the optimum as planning continues. RRT is complete; RRT\* is AO.
- **JAX and XLA.** JAX is a Python library for array programs. Its compiler, XLA, turns a whole function into optimized GPU code. If the entire planning loop is one such function, it runs as a single GPU kernel with no round trips to the CPU. The price is that array sizes must be fixed before compiling.

## The problem

The paper states the task formally, and the pieces are worth naming because the method uses each of them.

- A **state space** X and a **control space** U, with dynamics ẋ(t) = f(x(t), u(t)). f is assumed Lipschitz continuous, which roughly means that a small change in state or control cannot produce an arbitrarily large change in motion.
- A **feasible trajectory** follows the dynamics for some control signal and stays in the collision-free set at all times.
- A **cost** J for each trajectory. The two examples the paper uses are path length, J = ∫‖σ̇(t)‖ dt (how far the state travels), and time, J = T (how long the trajectory lasts).
- A start state and a **goal region**, not a goal point. The goal is "end anywhere inside this set", which matters because forward propagation cannot hit an exact state.

The aim is the trajectory with the lowest cost, J\*, and an algorithm is asymptotically optimal if its solution cost converges to J\* as computation time grows.

Fast planners and optimal planners for this task have been two separate groups.

| Approach | How it gets good paths | Where it fails |
|---|---|---|
| Kinodynamic RRT\* | Rewires: a new node becomes the parent of neighbors it can reach more cheaply | Every rewire needs a BVP solution, so it is practical only for linear dynamics |
| SST\* | Keeps only the cheapest node inside each small "witness" region | Sequential, and slow to a first solution (398 ms to 85 s in this paper's tests) |
| iDb-A\* | Searches over motion pieces that may leave small gaps, then repairs the gaps by trajectory optimization | Hundreds of ms to seconds; the optimization can fail (12% success on one problem) |
| Kino-PAX | Parallel tree expansion on the GPU | Milliseconds, but not asymptotically optimal, and written in CUDA |

Why not simply run RRT\* or SST\* on a GPU? Because both depend on **order**. Each new node is placed by looking at the tree as it is at that moment. On a GPU thousands of nodes arrive in one batch, and nodes in the same batch cannot see each other. A node may attach to a poor parent because the good parent is still being computed next to it. The paper calls this the **staleness problem**. It leads to redundant exploration and sub-optimal decisions, and fixing it requires synchronization, which eats the speedup.

## Key idea

Do not fight staleness. Accept fast, sub-optimal plans and obtain optimality from the outside, with **AO-x**. AO-x is a meta-algorithm from earlier work (Hauser and Zhou, 2016): it wraps any probabilistically complete planner and makes it asymptotically optimal.

1. Run the planner until it finds any solution. Call its cost `c_best`.
2. Start again from an empty tree, but refuse every node that can no longer beat `c_best`.
3. The next solution is therefore cheaper. Update `c_best` and repeat until time runs out.

AO-x is only as good as the inner planner is fast. With seconds per round you get a handful of rounds. With milliseconds per round you get many rounds in the same time. In the authors' words, the faster a feasible solution is found, the more it can be improved.

![Figure 1. What the restarts buy. Top row: ten first solutions (green) in the three test environments, Tree, Narrow and House. Bottom row: ten final solutions in the same environments. The start is the small blue dot, the goal the green sphere. Compare top and bottom: the final paths are straighter and bundle together. Each column is shown enlarged later in the post. (From the paper.)](fig1.jpg)

**An analogy.** A courier company wants the quickest route across town. It sends out thousands of couriers at once in random directions, and the first to arrive sets the record. Then it sends a fresh wave with one rule: any courier who can no longer beat the record turns around immediately. Each wave is cheap, each record is better than the last, and nobody ever has to compare notes mid-route.

| | RRT\* / SST\* | PAKR |
|---|---|---|
| Source of optimality | Reorganizing one tree | Restarting with a lower cost bound |
| Needs a BVP solver | RRT\*: yes | No |
| Sensitive to insertion order | Yes | No |
| One planning round | One long run | Milliseconds, repeated |

## How it works

```flow
1. Start a round | The tree holds only the start state. The bound `c_best` is infinite in the first round.
2. Sample targets, pick parents | Draw B/A random states and find the nearest tree node for each.
3. Sample controls | Draw A random controls for every parent: B candidates in total.
4. Propagate | Simulate all B candidates in parallel and collision-check every step.
5. Prune and insert | Keep a new node only if it is collision-free and g + h < `c_best`.
6. Goal reached | Save the path, set `c_best` to its cost, drop the tree and go back to step 1.
```

The algorithm has two nested loops (Algorithm 1 in the paper). The **outer loop** is AO-x: steps 1 and 6. The **inner loop** is one batched kinodynamic RRT: steps 2 to 5, repeated until some node lands in the goal region. Two numbers control the inner loop: the **batch size B**, the number of new edges tried per iteration (thousands), and the **branching factor A**, the number of controls tried from each selected parent.

### Step 1: Start a round

**In:** the start state `x_init`, the goal region, and the best cost so far, `c_best` (infinite in the first round). **Out:** a tree with one node.

```
T = { (x_init, no action, cost 0) }
```

In words: every round starts from an empty tree that contains only the start, with zero cost-to-come.

**How the tree is stored.** This is where the "one GPU kernel" claim comes from. The tree is a structure of arrays: four flat buffers of fixed length N, the maximum tree size.

| Buffer | Shape | Holds |
|---|---|---|
| `states` | N × d | The state vector of each node (d = state dimension) |
| `actions` | N × m | The control that led to the node (m = control dimension) |
| `parents` | N | The index of the parent, for reading the path back |
| `costs` | N | The cost-to-come g of each node |

A single counter says how many entries are valid. New nodes are written as one block at the current end of the arrays (the "frontier"), and everything behind the counter is padding that is masked out.

Why so rigid? XLA can only fuse the whole planning loop into one kernel if all array shapes are known at compile time. So N and B are fixed before the program runs. The benefit is that the loop never leaves the GPU. The paper contrasts this with CUDA planners that rely on dynamic branching and bookkeeping on the CPU side, which costs transfers between CPU and GPU.

### Step 2: Sample targets and pick parents

**In:** the tree. **Out:** K = B/A parent nodes.

```
X_rand = SampleStates(B / A)                random states
X_near = NearestNeighbor(T, X_rand)         the closest tree node to each
```

In words: as in ordinary RRT, a random state pulls the tree toward unexplored space by selecting the node nearest to it. The difference is that B/A of these selections are done at once.

**Why B/A and not B.** For large trees the nearest-neighbor (NN) search is the bottleneck. Its distance computations vectorize well, but every query still has to look at the whole tree. So PAKR does not pay one search per edge. It selects only K = B/A parents and reuses each of them A times in Step 3. With B = 8,000 and A = 16 that is 500 searches for 8,000 edges.

**Tiered kernels.** The arrays have length N, but early in a round the tree has a handful of nodes, and scanning N mostly empty slots would be wasteful. The paper defines memory tiers at tree sizes 4⁶ to 4¹⁰, that is 4,096, 16,384, 65,536, 262,144 and 1,048,576 nodes (our expansion of the powers), and compiles a specialized NN kernel for each tier that processes only the active part of the tree. A small tree uses the small kernel.

**A frozen snapshot.** All B/A queries of one iteration see the same tree: the one that existed before the iteration started. Nodes added in this batch become visible only in the next one. This is the staleness of the introduction, accepted on purpose. Step 6 explains why it does no harm.

### Step 3: Sample controls

**In:** K parents. **Out:** B (parent, control) pairs.

```
U = SampleControls(B / A, A)                A random controls for each parent
```

In words: every selected parent gets A independent random controls from the control space. For a unicycle a control is a pair (v, ω); for the quadcopter it is thrust and three torques.

The controls are random, not steered toward the sampled target. The target state was used only to choose the parent. Among A random controls from one parent, some will happen to go the right way and many will not. This is the classic random-control variant of kinodynamic RRT, and it is what lets the method work with dynamics for which no steering function exists.

A is a trade-off, and the paper measures it (see Results). A small A means many NN searches. A large A means many edges fan out from few parents, so the batch explores fewer distinct places.

### Step 4: Propagate

**In:** B (parent, control) pairs. **Out:** B candidate states `X_new` with their costs `C_new`, and a collision flag for each.

```
X_new, C_new = Propagate(X_near, U, Δt)
```

Each candidate holds its control constant for a fixed number of time steps of length Δt and integrates the dynamics with fourth-order Runge-Kutta (RK4). The paper only names the integrator; the standard RK4 step is

```
k1 = f(x, u)
k2 = f(x + Δt/2 · k1, u)
k3 = f(x + Δt/2 · k2, u)
k4 = f(x + Δt · k3, u)
x_next = x + Δt/6 · (k1 + 2·k2 + 2·k3 + k4)
```

In words: instead of using the slope at the start of the step only (Euler integration), RK4 samples the slope four times across the step and takes a weighted average. That keeps the simulated motion accurate at a larger Δt, at the price of four evaluations of f per step.

A small example (toy numbers for illustration, not from the paper). A unicycle node sits at (x, y, θ) = (0, 0, 0). The sampled control is v = 1 m/s, ω = 0.5 rad/s, held for 1 s. The robot drives a circular arc of radius v/ω = 2 m and ends at x = 2·sin(0.5) ≈ 0.96 m, y = 2·(1 − cos 0.5) ≈ 0.24 m, θ = 0.5 rad. That end state is the candidate node. If cost is time, its cost-to-come is the parent's cost plus 1 s.

Three points about this step.

- **Collision checking happens inside the rollout.** Validity is checked at every time step with batched collision queries, so an edge that cuts through an obstacle between its endpoints is caught.
- **The whole rollout is vectorized.** All B candidates advance together, step by step, as array operations.
- **The dynamics are a plug-in.** The propagator is a function the user supplies. It can be an analytical formula (unicycle, quadcopter) or a full physics simulator: the paper plugs in MuJoCo-XLA (MJX) and plans directly on the simulator's state.

The paper does not give Δt or the number of steps per propagation.

![Figure 5. A PAKR search tree for a soft growing vine robot. Every branch is a simulated motion from the start (green star, bottom right); the dots are tree nodes, and the red dashed circle at the top left is presumably the goal. The fan shape is what forward propagation looks like: many random controls leave each parent, and the tree only contains motions the robot can really make. (From the paper.)](fig4.jpg)

Figure 5 shows what steps 2 to 4 produce. Look at how the branches fan out from the star and from each cluster of dots: that is A controls per parent. Note also the empty areas behind the grey obstacles, where every candidate failed its collision check.

### Step 5: Prune and insert

**In:** B candidates with costs and collision flags. **Out:** the surviving nodes, appended to the tree.

A candidate is inserted only if it passes two tests:

```
g(n) + h(n) < c_best          where h(n) = ‖x_n − x_goal‖₂
CollisionFree(x_near ⇝ x_new)
```

Here g(n) is the cost-to-come: the cost of the path from the start to node n. h(n) is a heuristic: the Euclidean distance from the node to the goal, a guess at the cost still to go. Their sum f(n) = g(n) + h(n) estimates the cost of the best complete solution that passes through n. In words: if even a straight shot from here to the goal would not beat the best known solution, the node is not worth keeping.

A two-line example (toy numbers). With `c_best` = 12.0: a node with g = 5.0 and h = 6.0 has f = 11.0 and is kept. A node with g = 7.0 and h = 6.0 has f = 13.0 and is thrown away, although it is collision-free.

In the first round `c_best` is infinite, so the first test always passes and the planner is a plain kinodynamic RRT. From the second round on, the bound cuts away more and more of the state space, and computation concentrates on the region that can still improve the solution. This is the only mechanism by which later rounds differ from the first.

Survivors are written into the four buffers at the frontier in one indexed slice update, and the counter moves forward.

### Step 6: Goal reached, restart

**In:** a new node inside the goal region. **Out:** a better `c_best` and an empty tree.

```
if x_new ∈ X_goal:
    c_best = c_new
    σ* = ExtractPath(T, x_new)
    leave the inner loop
```

In words: the moment any node lands in the goal region, its cost becomes the new bound, the solution is read out by following the `parents` buffer back to the start, and the round ends. The outer loop then begins a new round at Step 1 with the tighter bound, until the time budget runs out. The last σ\* is returned.

Because every inserted node had g + h < `c_best`, a node that reaches the goal in a later round has a cost below the previous best. So the sequence of solution costs can only go down.

**Why this is still correct.** The paper gives an argument in three parts.

- **Batching.** Take A = 1. All NN queries inside a batch see a frozen snapshot, so a new node becomes usable at most one batch late. Completeness of forward-propagation RRT rests on a finite chain of successful extensions from start to goal, each with non-zero probability. Batching only forces successive links of that chain into different batches. It delays the chain; it does not change the probability of each link. The paper puts it this way: parallelization affects the rate of sampling, not the distribution of samples.
- **Branching.** With A > 1 the planner picks the same parents a planner with batch size K = B/A would pick, and gives each of them A − 1 extra random controls. Every propagation the A = 1 planner could try is still tried, so no opportunity is lost.
- **Fixed time step.** A fixed Δt is consistent with completeness results for discrete-time kinodynamic planners, provided Δt is small enough.

With a complete inner planner and a bound that only decreases, the assumptions of AO-x hold, and under Lipschitz-continuous dynamics and cost the solution costs converge almost surely to the optimum. This is an argument by reduction to earlier theorems, not a new proof.

**Settings the paper gives.**

| Item | Value |
|---|---|
| GPU (PAKR, Kino-PAX) | NVIDIA GeForce RTX 4090, 16,384 CUDA cores, 24 GB VRAM |
| CPU (iDb-A\*, SST\*) | 24-core AMD Ryzen Threadripper PRO 5965WX, 32 GB RAM |
| Batch size B | 4k to 32k tested; 8k is fastest on the 12D quadcopter |
| Branching factor A | 2 to 128 tested; the method section recommends 32–128, the quadcopter study favors 16 |
| NN tiers | Tree sizes 4⁶ to 4¹⁰ |
| Integrator | RK4, constant control per propagation |
| Heuristic | Euclidean distance to the goal |
| Δt, steps per propagation, N, and the B and A used for the main tables | Not stated |

## Worked example

**Part 1. One iteration and one pruning decision.** Toy numbers for illustration, not from the paper. A car-like robot drives through an aisle; cost is travel time. An earlier round found a path of 12.0 s, so `c_best` = 12.0.

| Step | What happens |
|---|---|
| 1 | B = 8,000, A = 16. The planner draws 500 random states and finds the nearest tree node for each. |
| 2 | Each of the 500 parents gets 16 random (speed, turn rate) controls. |
| 3 | All 8,000 motions are simulated at once. 3,100 hit a pillar or wall and are dropped. |
| 4 | Node P: reached after g = 5.0 s, straight-line estimate to the goal h = 6.0. 5.0 + 6.0 = 11.0 < 12.0, so P is kept. |
| 5 | Node Q: g = 7.0, h = 6.0. 13.0 ≥ 12.0, so Q is discarded, although it is collision-free. |
| 6 | Several iterations later a node enters the goal region with g = 10.4 s. `c_best` becomes 10.4, the tree is dropped, and the next round starts. |

Node Q is the important one. In the first round it would have been kept. Now it is thrown out, and with it the whole subtree it would have grown.

**Part 2. A real run from the paper.** A 6D double integrator (a point mass with position and velocity in 3D, controlled by acceleration) flies through environment A, a forest of pillars the paper calls "Tree". Cost is distance travelled.

| Moment (median of 100 runs) | Time | Cost |
|---|---|---|
| First solution | 2.3 ms | 1.76 |
| Final solution reported in Table II | 28.0 ms | 1.51 |

The cost falls by 14% in about 26 ms of extra planning.

![Figure 1, panels (a) and (d). The Tree environment with the double integrator. Top: ten first solutions, which loop widely around and between the pillars. Bottom: ten final solutions, which run almost straight from the blue start dot on the left to the green goal sphere on the right. (From the paper.)](fig6.jpg)

In the top panel of this figure several green paths swing far out to the sides before coming back. Those detours are what a first, random solution looks like. In the bottom panel they are gone: once the bound is tight, any node on such a detour fails g + h < `c_best` and is never inserted.

![Figure 2. Convergence for the double integrator in environment A, median and interquartile range over 100 runs. Top: best cost after each restart (iteration 0 is the first solution); it crosses the red target line (1.49) after three to four restarts and then flattens. Bottom: the same against time; most of the improvement happens in the first 100 ms. (From the paper.)](fig3.jpg)

Figure 2 shows the outer loop at work. In the top plot each step on the x-axis is one restart. The first three restarts each remove a visible slice of cost (roughly 1.73 → 1.61 → 1.54 → 1.50, read off the plot), and after about six the curve is flat near 1.47. The shaded band also narrows: runs that started with a bad first solution catch up.

One caveat, as our reading: the curve keeps falling to about 1.47 over a few hundred milliseconds, while Table II lists 1.51 at 28 ms as "final". The paper does not say how the final time in the table is chosen.

## Results

**Setup.** PAKR and Kino-PAX run on an NVIDIA RTX 4090. The CPU planners iDb-A\* and SST\* (the OMPL implementation) run on a 24-core AMD Threadripper and get a budget of 300 s. Every number is a median over 100 trials.

**The systems.** Three come from the Kino-PAX paper and four from DynoBench.

| System | State (dimension) | Control |
|---|---|---|
| Double integrator | 3D position and velocity (6) | 3D acceleration |
| Dubins airplane | 3D position, yaw, pitch, forward speed (6) | Yaw rate, pitch rate, forward acceleration |
| Quadcopter | Position, three angles, body-frame linear and angular velocities (12) | Thrust and three torques |
| Unicycle 1 | x, y, θ (3) | Linear and angular velocity |
| Unicycle 2 | x, y, θ, v, ω (5) | Linear and angular acceleration |
| Acrobot | Two joint angles and their velocities (4) | Torque at the elbow joint |

**Against Kino-PAX: one round, no AO-x** (Kino-PAX's own environments A = Tree, B = Narrow, C = House; 100% success everywhere). Kino-PAX is not asymptotically optimal, so for fairness PAKR runs a single round here.

| Dynamics, planner | Time A / B / C (ms) | Tree nodes A / B / C |
|---|---|---|
| Double integrator, Kino-PAX | 5.0 / 3.5 / 6.3 | 164k / 144k / 193k |
| Double integrator, **PAKR** | **2.5 / 1.8 / 5.5** | **9k / 21k / 19k** |
| Dubins airplane, Kino-PAX | **4.4 / 3.7 / 7.6** | 63k / 72k / 107k |
| Dubins airplane, **PAKR** | 5.4 / 5.9 / 14.9 | **19k / 32k / 57k** |
| Quadcopter (12D), Kino-PAX | 17.8 / 17.8 / **24.6** | 285k / 285k / 333k |
| Quadcopter (12D), **PAKR** | **14.9 / 17.1** / 51.4 | **71k / 147k / 173k** |

**Convergence with AO-x on the same problems** (Table II; cost = distance travelled)

| Dynamics, environment | First solution: time, cost | "Final": time, cost |
|---|---|---|
| Double integrator, A | 2.3 ms, 1.76 | 28.0 ms, 1.51 |
| Double integrator, B | 1.8 ms, 2.03 | 20.0 ms, 1.54 |
| Double integrator, C | 4.9 ms, 3.11 | 45.0 ms, 2.33 |
| Dubins airplane, A | 4.8 ms, 1.71 | 22.0 ms, 1.56 |
| Dubins airplane, B | 5.9 ms, 1.69 | 6.0 ms, 1.66 |
| Dubins airplane, C | 14.8 ms, 3.42 | 32.0 ms, 2.98 |
| Quadcopter, A | 13.1 ms, 2.16 | 20.1 ms, 1.98 |
| Quadcopter, B | 17.1 ms, 2.42 | 31.0 ms, 2.11 |
| Quadcopter, C | 55.6 ms, 3.98 | 165.4 ms, 3.62 |

![Figure 1, panels (b) and (e). The Narrow environment: two large blocks with a thin gap between them. Top: first solutions reach the gap along wide, different arcs. Bottom: final solutions head almost straight for the gap and through it. (From the paper.)](fig7.jpg)

![Figure 1, panels (c) and (f). The House environment, the hardest of the three: floors, walls and furniture. Top: first solutions wander through the upper floor. Bottom: final solutions are tighter, but still more spread out than in the other two environments. (From the paper.)](fig8.jpg)

The two figures above are the B and C columns of the table. In Narrow, the first solutions already find the gap, and the restarts mainly remove the wide arcs on the way to it. In House the bundle stays loose even at the end, which fits the smaller relative gain for the harder dynamics there (quadcopter C: 3.98 → 3.62, about 9%, our arithmetic).

**Against AO planners on DynoBench** (cost = trajectory duration in seconds)

| Problem, planner | Success | First solution: time, cost | Final cost |
|---|---|---|---|
| Unicycle 1, iDb-A\* | 100% | 254 ms, 5.80 | 5.10 |
| Unicycle 1, SST\* | 100% | 600 ms, 8.34 | **4.41** |
| Unicycle 1, **PAKR** | 100% | **1.3 ms, 4.62** | 4.46 |
| Unicycle 2, iDb-A\* | 12% | 4,637 ms, 8.70 | 8.70 |
| Unicycle 2, SST\* | 100% | 398 ms, 14.15 | 6.95 |
| Unicycle 2, **PAKR** | 100% | **1.4 ms, 5.40** | **4.75** |
| Acrobot, iDb-A\* | 100% | 1,450 ms, 5.24 | 4.96 |
| Acrobot, SST\* | 74% | 3,298 ms, 4.36 | 3.39 |
| Acrobot, **PAKR** | 100% | **13 ms, 3.87** | **3.22** |
| Quadcopter, iDb-A\* | 100% | 1,387 ms, **2.56** | **2.21** |
| Quadcopter, SST\* | 41% | 85,457 ms, 9.64 | 9.42 |
| Quadcopter, **PAKR** | 100% | **175 ms**, 7.54 | 6.23 |

Unicycle 1 has state (x, y, θ) and is driven by velocity commands. Unicycle 2 adds speed and turn rate to the state and is driven by accelerations, which is closer to a real vehicle. Both run on a custom problem with random square obstacles. The acrobot problem is the swing-up task and the quadcopter problem is the "window" task from DynoBench. SST\* received some help: its goal bias, selection radius and pruning radius were tuned per problem, and for the acrobot and the quadcopter its goal region was enlarged, with an extra trajectory optimization step to reach the exact goal.

![Figure 3. One hundred PAKR solutions for Unicycle 1 among 40 random square obstacles, from the start (blue dot, bottom left) to the goal region (green, top right). The runs take many different routes; the darker bundle is where most of them go. (From the paper.)](fig2.jpg)

Figure 3 is a reminder of what "100 trials" means for a randomized planner. Individual runs go left, right and through the middle of the obstacle field. The dark diagonal bundle is the route most runs converge to. A single PAKR result is one of these thin lines, not the bundle.

How to read these numbers:

- **Against Kino-PAX the fair summary is "comparable time, much smaller trees".** PAKR is faster on the double integrator and on two of three quadcopter cases. Kino-PAX is faster on the Dubins airplane everywhere and on the hardest quadcopter case (24.6 vs 51.4 ms). PAKR's tree is always smaller, by roughly 2× to 18×.
- **A small tree is the point of the comparison.** Both planners run on the same GPU. A planner that reaches the goal with 9k nodes where the other needs 164k has spent its samples better. The paper reads it as PAKR exploring the state space more efficiently.
- **The first solution arrives far sooner than with the CPU planners**: about 8× sooner in the closest case (quadcopter, iDb-A\*) and hundreds of times sooner on the unicycles (our division). It is also the cheapest first solution on three of four problems.
- **Final cost is best or close to best on three of four problems.** On Unicycle 1, SST\* ends slightly lower (4.41 vs 4.46).
- **The quadcopter is the exception.** iDb-A\* ends at 2.21 and PAKR at 6.23, almost 3× worse. "Superior solution quality" in the abstract does not hold for every system.
- **Success rate matters as much as cost.** PAKR solves 100% of trials everywhere. iDb-A\* drops to 12% on Unicycle 2 and SST\* to 41% on the quadcopter. The authors believe iDb-A\* fails on Unicycle 2 because it relies on a trajectory optimization step that breaks down under the complex dynamics and clutter.
- **"Final" in the convergence table is not "converged".** Dubins airplane B lists its final solution 0.1 ms after the first one, and Figure 2 shows cost still falling well after the listed 28 ms. Read the table as "what a few tens of milliseconds buy", typically 8–25% lower cost (our arithmetic).

**Batch size and branching factor** (12D quadcopter, environment A)

| Batch | Time (ms) at A = 2 / 16 / 64 / 128 | Success (%) at A = 2 / 16 / 64 / 128 |
|---|---|---|
| 4k | 19.5 / 16.1 / 26.7 / 41.9 | 100 / 100 / 99 / 94 |
| 8k | 24.5 / **13.1** / 19.0 / 26.7 | 100 / 100 / 97 / 93 |
| 16k | 47.2 / 14.3 / 17.1 / 14.3 | 100 / 100 / 97 / 87 |
| 32k | 115.3 / 26.9 / 20.1 / 19.9 | 100 / 100 / 99 / 86 |

| Batch | Iterations at A = 2 / 16 / 64 / 128 | Tree nodes at A = 2 / 16 / 64 / 128 |
|---|---|---|
| 4k | 22 / 36 / 69 / 104 | **37.6k** / 57.7k / 107.5k / 168.1k |
| 8k | 15 / 21 / 39 / 57 | 54.3k / 70.9k / 124.9k / 181.9k |
| 16k | 12 / 14 / 25 / 25 | 89.9k / 103.8k / 162.7k / 163.3k |
| 32k | **10** / 12 / 17 / 20 | 154.6k / 175.5k / 232.3k / 277.0k |

How to read the two tables together:

- **A = 16 is the sweet spot here.** The fastest setting is B = 8k, A = 16 at 13.1 ms.
- **Small A is slow because of the NN search.** With A = 2, a 32k batch needs 16,000 searches per iteration (our division), and the time is 115.3 ms even though only 10 iterations are needed, the fewest of all.
- **Large A is cheap per iteration but explores badly.** At B = 4k, going from A = 2 to A = 128 raises the iteration count from 22 to 104 and the tree from 37.6k to 168.1k nodes. More edges come out of fewer parents, many of them redundant. Success drops to 86–94%. The paper attributes this to the high dimension of the quadcopter.
- **This contradicts the method section's advice** (A between 32 and 128). The right A depends on the system.

**Heavy simulation.** With MuJoCo-XLA as the dynamics, the median time to a solution is 22.82 ms for a cartpole (4D state, the cart's acceleration as control) and 283.65 ms for a block-pushing task. For the soft vine robot of Figure 5, using that robot's own simulator, it is 360.25 ms; the paper says the original vine planner took on the order of seconds. The time is now dominated by the simulator, not the planner.

![Figure 4. A PAKR solution for the block-push task, several frames overlaid, earlier frames more transparent. The teal sphere is the end effector; it comes in from the right and pushes the orange block to the left (our reading of the frames). (From the paper.)](fig5.jpg)

The block-push task in Figure 4 has a 10D state: the planar position of the end effector, the planar position and rotation of the block, and their velocities. The controls are forces on the end effector. The block only moves when the end effector touches it, so the dynamics are discontinuous contact dynamics. No steering function exists for that, and forward propagation through a simulator does not need one.

## Limitations

- **Every restart discards the tree.** If the hard part is a narrow passage, each round has to find it again. The paper does not measure how much work is repeated.
- **The heuristic is a plain Euclidean distance in state space.** When cost is time, as on DynoBench, the units do not match, and the paper does not discuss whether h can overestimate the remaining cost. If it does, good nodes get pruned. This is our observation.
- **Random, piecewise-constant controls.** Smoothness of the result is not evaluated. A real controller would probably need the trajectory smoothed.
- **Tuning is problem-dependent.** The method section recommends A between 32 and 128, yet on the quadcopter those values lower the success rate. Tree size and batch size are fixed at compile time, so changing them means recompiling.
- **Not better everywhere.** Kino-PAX is faster in four of nine cases, and iDb-A\* wins clearly on the quadcopter. Kino-PAX+, the near-optimal extension, is not compared because its code is not public.
- **Missing parameters.** Δt, the number of steps per propagation, the maximum tree size N, and the B and A behind Tables I to III are not given. (The quadcopter numbers in Table I, 14.9 ms and 71k nodes, are close to the B = 8k, A = 16 cell of the sensitivity table, 13.1 ms and 70.9k, so that is probably the setting there. This is our inference.)
- **"Final" is undefined.** The convergence table does not say when a run is stopped, and its first-solution times differ slightly from the single-round table (for example 2.3 vs 2.5 ms for the double integrator in A), presumably because they are separate runs.
- **The theory is a sketch.** Completeness and optimality are argued by reduction to earlier results, without a formal proof and without a convergence rate.
- **Simulation only**, on a desktop RTX 4090. Goals are regions, not exact poses.

## Questions you might have

**Q. Why throw the whole tree away? Could it not keep the tree and just prune?**
The paper follows AO-x as published: each round is a fresh run of the inner planner under a tighter bound. Our reading of why this is natural here: an old tree's nodes carry costs and parents that were decided by stale, random choices, and without rewiring there is no way to lower them. A fresh tree under the bound cannot contain those bad branches at all. The price is that hard parts of the problem are rediscovered every round. The paper does not test a keep-the-tree variant.

**Q. How is this different from Kino-PAX, which is also a GPU kinodynamic planner?**
Two differences. Kino-PAX is not asymptotically optimal; PAKR is, through AO-x. And Kino-PAX is written in CUDA C, while PAKR is ordinary JAX that XLA compiles into one kernel. In single-round speed the two are comparable (PAKR wins five of nine cases), and PAKR's trees are 2× to 18× smaller. The near-optimal Kino-PAX+ exists but could not be compared.

**Q. What exactly do B and A do, and how would I set them?**
B is how many candidate edges are simulated per iteration; A is how many of them share one parent. B/A is the number of nearest-neighbor searches. If the NN search dominates (large tree, large batch), raise A. If success rate drops or iteration counts climb, A is too high. On the 12D quadcopter B = 8k with A = 16 was best, and the paper suggests larger A for other problems. Both are compile-time constants, so a sweep means recompiling.

**Q. Is the Euclidean heuristic safe to prune with?**
Pruning with g + h is safe only if h never overestimates the true remaining cost. For a path-length cost measured in the same space, the straight-line distance cannot overestimate. For a time cost it depends on speeds and units, and the paper does not address this. Our reading: on the time-optimal DynoBench problems the guarantee depends on details the paper leaves out, although the measured results there are good.

**Q. Does the one-batch delay not hurt in practice, even if the theory survives?**
It costs some efficiency: a node inserted in this batch cannot be extended until the next. In the sensitivity study a round at A ≤ 16 takes 10 to 36 iterations, so the solution it finds is at most that many edges deep. The planner compensates for the few "generations" with breadth: thousands of candidates per generation. The paper's evidence that this works is the node count: PAKR reaches the goal with fewer nodes than Kino-PAX in all nine cases.

**Q. What would I need to run this on my own system?**
A JAX function for your dynamics f(x, u) (or a JAX-compatible simulator step), a batched collision check, a cost, a goal region, and bounds for sampling states and controls. Then choose N, B and A and compile. The code is at github.com/CoMMALab/pakr. All reported timings are from an RTX 4090.

## Practical lens

**Where it fits a parking stack.** Of the GPU planning papers on this list, this one is closest to a car. Unicycle 2 is nearly a car state with speed and turn rate, and its first solution comes in 1.4 ms against 398 ms for SST\*. A kinematic bicycle model with state (x, y, θ, steering angle) and steering rate as the control would give continuous curvature by construction, the property TargetTree-RRT\* obtains from continuous-curvature paths, and it is a few lines of JAX. The natural place for PAKR is the part of a target-tree planner that connects the current pose to the target tree. If "the goal" is defined as any state that reaches a target-tree node, PAKR supplies the fast search and the target tree supplies the precise final approach.

**What would break on a real car.**

- **Exact goal poses.** Random forward propagation almost never ends within a few centimetres and degrees of a slot pose. Without the target tree as the goal, parking accuracy is lost.
- **Narrow entries.** Thousands of random controls help where most motions collide, but each AO-x restart must rediscover the narrow entry. Keeping the tree and only tightening the bound might suit anytime use, as in anytime narrow-space parking planners, better.
- **Reverse and heuristic.** Gear must be part of the sampled control. With path length as the cost, the Euclidean heuristic should become a Reeds-Shepp length, which never overestimates the path of a kinematic car.
- **Deployment.** JAX compiles at start-up, shapes are static, and the numbers come from an RTX 4090, not an in-car computer.

**What you could try in a week.** Clone the code. Write a bicycle-model propagator with gear and steering-rate controls, check the footprint as a few circles against a parking occupancy grid, and use the target tree as the goal set. Measure time to first solution, and cost after 50 ms and 100 ms, against a CPU parking planner on narrow-slot scenes.

**Paper opportunity.** The authors name "learned action proposals rather than random sampling" as future work. That is the line of learned-sampling parking planners (for example IROS 2023): a network that proposes where good trajectories lie, here used to propose controls for each parent. A car-specific addition: a kinematic car's motion can be run backwards in time, so a backward tree grown from the slot by propagation is as easy as the forward one. A bidirectional, learned-proposal GPU kinodynamic planner for parking is open ground.

## Key terms

- **Kinodynamic planning**: planning that obeys the system's equations of motion as well as avoiding collisions.
- **Two-point BVP**: finding the controls that drive a system exactly from one given state to another.
- **Forward propagation**: growing a tree by applying a control to an existing node and simulating the result.
- **Asymptotically optimal (AO)**: the solution cost converges to the optimum as planning time grows.
- **AO-x**: a wrapper that makes any probabilistically complete planner AO by replanning under a decreasing cost bound.
- **Cost-to-come g / heuristic h**: the cost from the start to a node / an estimate of the cost from the node to the goal.
- **Staleness**: in a parallel batch, new nodes cannot see each other, so decisions use an outdated tree.
- **Branching factor (A)**: the number of random controls tried from each selected parent node.
