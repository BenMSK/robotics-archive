> **TL;DR** Vec-QMDP takes a POMDP driving planner, which reasons over many possible futures of the other road users, and rewrites it so that an ordinary CPU runs those futures side by side: 8 cores, and 8 futures per core with SIMD instructions. Tree building becomes 227–1073× faster than the serial version, and the planner tops the nuPlan benchmark with 9–14 ms of planning time and no GPU.

| At a glance | |
|---|---|
| **Task** | Real-time decision making for a self-driving car when the other road users' intentions are uncertain |
| **Input → output** | Current scene + a multi-modal trajectory prediction (QCNet) → best macro-action sequence and a refined ego trajectory |
| **Core idea** | The QMDP approximation splits the belief tree into 64 independent scenario trees after the first action; flat arrays (Structure of Arrays) let 8 cores × 8 SIMD lanes run them in lockstep |
| **Tested on** | nuPlan closed-loop: Val14 (1,118 scenes), Test14-random (268), Test14-hard (272), reactive and non-reactive; Intel Xeon Gold 6530, AVX2 |
| **Headline result** | 1683 tree edges/ms against 10.88 for HyP-DESPOT; best nuPlan scores (e.g. 84.23 on Test14-hard reactive) in 14 ms, against 503 ms for the serial Hi-Drive |
| **Code** | Not released in the paper; a project page is linked (sii-boluomonster.github.io/VecQMDP-website) |

## Why this paper

A car approaches a busy junction. The vehicle in the next lane will probably stay there, but it might cut in. A planner that only considers the most likely future is fine until the unlikely one happens. A planner that checks thousands of futures catches it, but until now that took half a second per plan.

![Figure 1. The paper's teaser. Top: the ego vehicle faces several agents, each with a multi-modal distribution over what it will do next (yellow curves); green lines are the futures being explored. Bottom: the belief tree is split into sub-trees that run on CPU threads (blue arrow) and SIMD lanes (purple), covering 10,000+ futures in 14 ms. Most futures are safe, and one ends in a collision that the planner must not miss. (From the paper.)](fig4.jpg)

Real-time limits on an onboard computer are a constant pain for parking planners (see, for example, the narrow-environment planner LA3T\*, T-ASE 2025). This paper is a lesson in the other half of speed: not a smarter algorithm, but laying out data so that the CPU you already have does 8 things per instruction. A parking lot full of pedestrians and cars backing out is exactly the kind of place where cheap planning under uncertainty would pay off, and the collision-checking tricks apply to any sampling-based planner.

## Before you read

- **POMDP and belief.** An MDP (Markov decision process) is a planning problem in which you know the full state. A POMDP (partially observable MDP) is the version in which part of the state is hidden. Here the hidden part is what the other road users intend. The planner keeps a **belief**: a probability distribution over the hidden part. In this paper the belief comes from a multi-modal trajectory predictor (QCNet), which outputs several possible future trajectories per agent with probabilities.
- **Tree search with UCB.** The planner grows a tree: "if I take action A, then B, …". Each round **selects** a promising node, **expands** it by simulating one more action, **rolls out** (keeps simulating) to the horizon to estimate the value, and **backs up** the result to the root. UCB (upper confidence bound) is the selection rule; in its standard form it scores an action by Q(s, a) + c·√(ln N(s) / N(s, a)), "average value so far plus a bonus for being rarely tried".
- **SIMD.** Single instruction, multiple data: one CPU instruction applied to several numbers at once. With AVX2 that is 8 floats, called 8 **lanes**. All lanes do the same operation at the same time; a lane that should not take part is **masked** (it computes but its result is thrown away).
- **Array of Structures vs. Structure of Arrays.** AoS stores `x1 y1 x2 y2 …`; SoA stores `x1 x2 … y1 y2 …`. SIMD needs the same field of 8 items sitting next to each other in memory, so that one load fills a register. That requires SoA. Pointer-linked objects (a typical tree in C++) scatter data around memory and are the worst case.
- **Two-phase collision checking.** A cheap **broad phase** throws out objects that are obviously far, using axis-aligned bounding boxes (AABBs) in a spatial tree. An exact **narrow phase** tests the few that remain, here with the Separating Axis Theorem (SAT): two convex shapes do not collide if some axis exists on which their projections do not overlap.

## The problem

Even a strong serial POMDP planner (Hi-Drive) needs about 500 ms per plan on nuPlan (503 ms in Table I), five times a typical 100 ms planning cycle. Parallel hardware should help, but each option had a catch.

| Approach | How it parallelizes | Where it fails |
|---|---|---|
| CPU multi-threaded tree search | Threads share or split one tree (root, tree or leaf parallelism) | Simulation costs differ between branches, so threads get uneven loads and must synchronize. Scaling is sub-linear. |
| Hybrid CPU–GPU (HyP-DESPOT) | Search logic on the CPU, batched simulations on the GPU | Time is lost moving data between host and device and waiting for batches. |
| GPU-only (VOPP) | Everything on the GPU | GPU threads run in lockstep groups (warps). When one future says "yield" and another "overtake", the two paths run one after the other (branch divergence). |
| CPU SIMD (VAMP) | 8 samples per instruction | Up to 500× for sampling-based planning in mostly static scenes, but not designed for many trees and moving agents. |

Carrying SIMD over to POMDP planning is hard for three reasons the paper lists:

1. There are many scenario trees, not one, and their outcomes together decide the plan.
2. Multi-agent dynamics are full of if-then logic, which does not vectorize well *inside* one simulation.
3. The agents move, so the spatial tree used for collision checking differs per scenario and per time step and cannot be precompiled, as VAMP does for static obstacles.

## Key idea

**Use the QMDP approximation to cut the problem into independent pieces, then lay out the data so each piece fits one SIMD lane.**

**QMDP** assumes that all uncertainty is resolved after the first action. Sample K = 64 futures ("scenarios") from the belief. Inside one scenario every other agent follows one fixed predicted trajectory, so the problem becomes an ordinary, fully observable search. Search each scenario tree on its own, then average the values per first action.

After the first action the 64 trees never talk to each other. That is exactly what parallel hardware wants: 8 threads × 8 SIMD lanes = 64 scenarios at once, with no locks.

The remaining logic that does not vectorize inside one simulation is handled by vectorizing **across** simulations instead. The paper calls this **global vectorization** (8 scenario trees in lockstep). Where the work does factor cleanly, such as checking the ego against many independent agents, it vectorizes **inside** one node: **local vectorization**.

**An analogy.** One chess master plays 64 simultaneous games by walking from board to board. Vec-QMDP instead seats 64 players in 8 rows of 8, and a caller gives each row the same instruction at the same moment: "everyone, make your next move now". It only works if every board in a row is at the same stage of the game, which is what the load-balancing part of the method arranges.

| | Serial POMDP planner (Hi-Drive) | Vec-QMDP |
|---|---|---|
| Futures | One belief tree over all scenarios | 64 independent scenario trees |
| Memory | Pointer-linked node objects | Flat pre-allocated arrays, SoA |
| Hardware use | One core, one value per instruction | 8 cores × 8 lanes |
| Planning time on nuPlan | 503 ms | 9–14 ms |

## How it works

```flow
1. Sample scenarios | Draw K = 64 futures from the predictor's belief, store them as SoA, give 8 to each of 8 threads.
2. Lay out flat trees | Pre-allocated, pointer-less scenario trees and per-time-step STR-trees, one disjoint set per thread, no locks.
3. Select | In each of a thread's 8 trees, pick a node with load-balancing UCB so all lanes work at a similar depth.
4. Expand and roll out | Simulate the 8 chosen nodes in lockstep (global vectorization): one 2 s macro-action, then on to the 8 s horizon.
5. Check collisions | Inside each node, test 8 boxes or 8 ego-agent pairs per instruction (local vectorization).
6. Back up and choose | Update Q-values and visit counts; average root values over all 64 scenarios and pick the best first action.
7. Optimize the trajectory | Resample risky scenarios, test each candidate trajectory against the others in its minibatch, output the best.
```

![Figure 2. Overview. (a) Scenarios are sampled from the belief and converted from AoS to SoA, one minibatch per CPU core. (b) After the first action, scenario trees run on separate threads; inside a thread, global vectorization batches the dynamics of 8 scenarios and local vectorization batches the collision checks of one node. (c) Trajectory optimization evaluates candidates against other scenarios only inside diagonal blocks. (From the paper.)](fig1.jpg)

### Step 1: Sample scenarios

**The model.** The paper writes driving as a POMDP ⟨S, A, O, T, Z, R, b0, γ⟩:

- **State s**: positions, speeds, headings and shapes of the ego and of every other ("exogenous") agent.
- **Hidden part**: the other agents' intentions, represented as their future trajectories ξ = {ξ_i} over the horizon. The belief b(ξ | s) comes from QCNet.
- **Actions A**: 9 macro-actions. Three reference paths (keep lane, change to an adjacent lane) × three lateral nudges (−1 m, 0 m, +1 m). Each lasts Δt = 2 s, and the horizon is T = 8 s, so a tree is 4 levels deep.
- **Transition T**: advance the whole scene by simulation, given the sampled ξ.
- **Observation model Z**, **reward R** (safety, efficiency, comfort, with safety dominating) and **discount γ**. The paper does not give the reward weights or γ.

**What happens.** Draw K scenarios ϕ = (s, ξ). Each fixes a sampled initial state and one trajectory for every other agent. In the paper's runs K = M × N = 8 threads × 8 lanes = 64.

![Figure 2, panel (a). Scenario sampling. The belief (middle) is sampled into scenarios (green boxes), which are batched into one column per CPU core. Inset: the same data stored as Array of Structures (x1 y1 x2 y2 …) and converted to Structure of Arrays (x1 x2 x3 … y1 y2 y3 …). The right half is the same process again for the re-sampling used in trajectory optimization (Step 7). (From the paper.)](fig8.jpg)

**The QMDP value.** Once scenarios are fixed, each one is a fully observable MDP, and the value of a first action under the belief is approximated by

```
Q_QMDP(b, a) ≈ (1/K) · Σ_k [ R(s, a) + γ · V_ϕk(s′_k) ]        (1)
a* = argmax over a of Q_QMDP(b, a)                               (2)
```

- b: the current belief; a: a first macro-action.
- s′_k: the state reached after action a in scenario k (deterministic, because ξ_k is fixed).
- V_ϕk: the best value obtainable from there in scenario k, found by searching that scenario's tree.

In words: the value of a first action is its average outcome over the sampled futures, where each future is solved as if it were known. The best action sequence is then read off by following the highest-value branches inside the scenario trees.

Why this is the key to speed: the sum in (1) is over K terms that share nothing. Each term can be computed by its own lane with no communication until the final average.

### Step 2: Lay out flat trees (Data-Oriented Design)

**What goes in.** Two structures that are normally pointer-based: the scenario search trees and the spatial index of the agents' boxes.

**Scenario trees as arrays.** Both depth and branching are fixed, so the maximum tree size is known in advance: N_sc = Σ (d = 0 … H) |A|^d. Our arithmetic for |A| = 9 and depth 4: 1 + 9 + 81 + 729 + 6,561 = 7,381 node slots per tree. All slots are pre-allocated, with padding for nodes never created. Topology needs no pointers:

```
child i of node v  =  |A| · v + i,     i ∈ {1, …, 9}
```

A two-line example: the root is node 0, so its children are nodes 1–9. Node 1's children are 9·1 + 1 … 9·1 + 9 = nodes 10–18; node 2's children are 19–27. Every node's position is pure arithmetic.

Per-node statistics (Q-values, visit counts, immediate reward, terminal and expanded flags) are stored as SoA, one array per field. So is the **ego state reached at each node** (x, y, heading, speed), cached so that expanding a node does not require re-simulating the path from the root. The other agents' trajectories are fixed per scenario, so they are stored once per scenario, time step by time step, with SoA over agents.

**STR-trees as arrays.** An STR-tree (Sort-Tile-Recursive) is a balanced tree of bounding boxes: leaves hold agents, inner nodes hold boxes that enclose their children. One is built from the predicted agent shapes **at each time step** and reused for the whole search, which is possible because ξ is fixed at the root. It is stored the same way: fixed branching, pre-allocated, with the four box limits `min_s, max_s, min_d, max_d` in separate arrays. Here s and d are Frenet coordinates: s along the road, d across it.

**No locks.** Each thread owns a disjoint set of scenarios and their STR-trees, so nothing is shared and nothing is locked.

### Step 3: Select with load-balancing UCB

**The problem.** In each SIMD round, a thread takes one node to expand from each of its 8 trees. All 8 lanes then run until the **slowest** one is done. If one tree expands a node at depth 1 (followed by a 3-level rollout to the horizon) and another expands one at depth 3 (a 1-level rollout), the second lane sits idle most of the time.

**The fix.** Each node s keeps an **expansion-depth range** D(s) = [d_min(s), d_max(s)]: the shallowest and deepest unexpanded nodes in its subtree. It is updated during backup by taking the union with the children's ranges, stopping early when nothing changes. Selection then runs in two stages.

1. Run standard UCB in each of the 8 trees to get a tentative node, and record its depth. A majority vote over the 8 depths gives the reference depth d_ref.
2. Re-run selection with a penalty:

```
U(s, a) = UCB(s, a) − λ · | clamp(d_ref, D(s′)) − d_ref |
```

- s′: the child reached by action a.
- clamp(d_ref, D(s′)): d_ref pushed into the interval D(s′). If d_ref is already inside, it is unchanged and the penalty is 0; otherwise it lands on the nearest end of the interval.
- λ: the strength of the bias. The paper does not give its value.

In words: prefer branches that still have unexpanded nodes near the depth most other lanes are working at. A small example with d_ref = 2: a child whose subtree has open nodes only at depth 1 (D = [1, 1]) gets clamp = 1 and a penalty of λ·1; a child with D = [2, 3] gets clamp = 2 and no penalty.

### Step 4: Expand and roll out (global vectorization)

**What goes in.** The 8 selected nodes, one from each of the thread's trees.

**What happens.** The thread gathers the 8 cached ego states from the SoA arrays into SIMD registers (all 8 x-values in one register, all 8 y-values in another, and so on), together with each node's depth, flags and macro-action ID. One step-synchronous kernel then advances all 8 lanes in lockstep:

- **Ego motion.** The ego follows its macro-action's reference path. Speed comes from IDM (Intelligent Driver Model, a car-following rule), steering from a Stanley path-tracking controller.
- **Lane changes.** A macro-action that changes lane must pass a MOBIL feasibility check (Minimizing Overall Braking Induced by Lane changes). This is the one place where lanes diverge: only lanes whose macro-action changes lane run MOBIL; the others are masked.
- **Other agents.** They replay their sampled trajectory, read time step by time step from their per-scenario arrays.

The **expansion** simulates one macro-action (2 s) and writes the new ego state back into the child's slot. The **rollout** reuses the same kernel and continues to the horizon. A lane is masked once it reaches the horizon or a terminal event such as a collision, and the group runs until the last lane finishes, which is why Step 3 matters.

Why "global": the dynamics logic is too branchy to vectorize *inside* one scenario, but 8 different scenarios executing the same macro-action logic follow almost the same control flow. So the parallelism is taken across trees.

![Figure 2, panel (b). Vectorized QMDP planning. Top: the root splits into scenario trees, grouped per thread (blue stack, multi-threading). Left inside: global vectorization, where 8 scenario trees are expanded together and their transition dynamics run in SIMD lanes (purple stack). Right inside: local vectorization, where the agents around one node are packed into one SIMD register for collision checking. (From the paper.)](fig9.jpg)

### Step 5: Check collisions (local vectorization)

Rewards are dominated by safety, and computing them is dominated by collision checking. This is the one computation that factors cleanly, ego against each agent independently, so it is vectorized **within** a node.

![Figure 3. Two-stage SIMD collision checking. (a) Broad phase: the ego box (red car) queries a pointer-less STR-tree; several child boxes are loaded and tested at once in the Frenet frame, and the hits (yellow) become candidates. (b) Narrow phase: the candidates' x, y, θ are loaded in SoA form and each SIMD lane runs the separating-axis test for one ego–agent pair. (From the paper.)](fig2.jpg)

- **Broad phase (Figure 3a).** Walk down the STR-tree for the current time step. At each inner node, load the boxes of up to 8 children from the SoA arrays and test them all against the ego box in one go. Two Frenet boxes overlap when their s-ranges overlap and their d-ranges overlap: four comparisons per pair, done in 8 lanes at once. Descend only into children that overlap. Leaf hits return a short list of candidate agent indices. Frenet boxes follow the road direction, so on a curve they hug the cars more tightly than boxes in x-y, which gives fewer false alarms.
- **Narrow phase (Figure 3b).** Gather the candidates' Cartesian states (x, y, heading, size) into registers and run the SAT test, one ego–agent pair per lane. For two rectangles the candidate axes are the edge normals of both boxes. If the projections fail to overlap on any one axis, the pair is separated. Each lane stops as soon as it finds such an axis (masked early exit), and the kernel ends when all lanes have exited or all axes are tested. Outputs are collision flags and contact outcomes for the reward and for terminating the rollout.

### Step 6: Back up and choose the action

After each simulation, the values flow back up: Q(v, a) and N(v, a) are updated along the path, together with the depth ranges D(·) used in Step 3. The loop of Steps 3–6 repeats until the root Q-values converge or the time budget runs out. Then the root values of all 64 scenario trees are averaged by Eq. (1), the best first action is chosen by Eq. (2), and the action sequence π\* is extracted by following the best branches.

### Step 7: Optimize the trajectory in belief space

The best macro-action sequence is still a sequence of 2 s blocks. The last stage turns it into a continuous trajectory that holds up across scenarios.

**Importance sampling of risky futures.** K new scenarios are drawn, but not from the plain belief b. The **risk-relevant agents**, those whose predicted paths intersect the ego's reference path according to the map, are sampled from a proposal q that puts more probability on their hazardous intentions. Other agents keep the nominal belief. A weight corrects the bias:

```
w_i = Π_j  b(ξ_ij) / q(ξ_ij)        (product over agents j in scenario i)
```

A two-line example (toy numbers, not from the paper): if a cut-in has prior probability 0.1 but is sampled with probability 0.5, every scenario containing it gets weight 0.1 / 0.5 = 0.2. The "stays in lane" intention, with prior 0.9 sampled at 0.5, gets weight 1.8. Dangerous futures are seen often but counted at their true probability.

**Cross-scenario evaluation.** Each scenario produces one candidate ego trajectory τ_k by simulating the action sequence in it. A robust choice must check how τ_k does in the *other* worlds. For each pair (τ_k, ϕ_i), simulate the world with the ego driving τ_k and score it with the same reward, giving V(τ_k | ϕ_i). Then

```
E[V(τ_k)] = Σ_i w_i · V(τ_k | ϕ_i)  /  Σ_i w_i
τ* = argmax over k of E[V(τ_k)]
```

In words: the expected value of a trajectory is its weighted average score across scenarios (self-normalized importance sampling), and the trajectory with the best expected score wins.

**Block-diagonal evaluation.** All pairs would be K² = 64² = 4,096 simulations (our arithmetic), too many for real time. So each thread evaluates only the pairs inside its own minibatch of N = 8: 8 × 8 = 64 per thread, 512 in total, O(N²) per thread instead of O(K²). Inside a thread, 8 trajectories are evaluated in SIMD lanes against each scenario; each time step's 8 ego boxes form one query region for that scenario's STR-tree, and each narrow-phase check compares several ego trajectories with one candidate agent.

![Figure 2, panel (c). Vectorized trajectory optimization. The big square is the full trajectory-by-scenario matrix; only the white diagonal blocks are evaluated, one block per thread (blue arrow, multi-threading). Inset: within one block, N trajectories (rows) are evaluated against N worlds (columns), with the trajectories in SIMD lanes (purple). The output is the optimal trajectory τ\*. (From the paper.)](fig10.jpg)

Our reading: the price of the block-diagonal shortcut is that each trajectory is judged by only 8 of the 64 futures. The paper does not measure what this costs in score.

## Worked example

**Part 1. Why average over futures.** Toy numbers for illustration, not from the paper. A car drives beside the ego car in the next lane. Four scenarios are sampled: in three it stays, in one it cuts in sharply. For each first action, each scenario's tree returns R + γ·V, the value of that action followed by the best continuation in that world.

| First action | Value in the 3 "stays" scenarios | Value in the "cuts in" scenario | Average (Eq. 1) |
|---|---|---|---|
| Keep lane, no nudge | 10 | −50 (collision) | −5 |
| Keep lane, nudge 1 m away | 8 | 4 | **7** |
| Change lane toward it | 9 | −20 | 1.75 |

A planner that only looked at the most likely future would pick "no nudge" (10). The QMDP average picks the nudge. Each of the four columns of futures is searched in its own tree, and the trees only meet in the final average, which is why they can sit in separate SIMD lanes. Note what QMDP cannot do here: if a fourth action "slow down a little to see what the car does" would reveal the intention, QMDP does not value that information, because in each scenario the intention is already known.

**Part 2. One real planning cycle.** The paper gives the time breakdown at the 14 ms budget.

| Step | Time | What happens |
|---|---|---|
| Scenario sampling | 0.86 ms | 64 futures drawn from the belief |
| STR-tree construction | 0.99 ms | Spatial index of agent boxes per time step |
| Selection | 0.28 ms | Load-balancing UCB in every tree |
| Expansion | 3.23 ms | One macro-action (2 s) simulated, 8 trees per thread in lockstep |
| Rollout | 4.05 ms | Simulate on to the 8 s horizon |
| Backup | 0.17 ms | Update Q, N and depth ranges |
| Trajectory optimization | 4.68 ms | Block-diagonal cross-scenario evaluation |

How to read the cycle (our arithmetic where marked):

- Expansion, rollout and trajectory optimization, the three parts that simulate and collision-check, take 11.96 of the 14 ms. The listed parts add up to 14.26 ms, slightly above the nominal budget.
- One tree edge costs 0.038 ms on average (std. 0.013 ms) in one lane. With 64 lanes working at once, that is 64 / 0.038 ≈ 1,684 edges per millisecond, which matches the reported throughput of 1683.49 edges/ms (our check).
- Over 14 ms that is roughly 23,000 edge simulations. Figure 7 shows the tree plateauing at about 13,500 (read off the plot). Our reading of the difference: edges are counted as futures (an edge at depth d counts H − d), not as stored nodes.
- The serial Hi-Drive needs 503 ms for one plan, about 36 times this whole cycle.

## Results

**Setup.** nuPlan closed-loop simulation, 15 s per scene, on three sets: Val14 (1,118 regular scenes), Test14-random (268 random scenes) and Test14-hard (272 complex scenes). Each is run non-reactive (NR: the other agents replay the log) and reactive (R: they react to the ego). Scenes are taken from nuPlan unmodified.

- **Driving score (DS)**: nuPlan's 0–100 aggregate of safety, progress and rule compliance.
- **Safety Score (SS)**: the not-at-fault collision score. **TTC score**: whether the minimum time-to-collision stays within the safety bound. **Drivable area (DACS)**: whether the ego stays on the mapped drivable area.
- **Tree construction throughput**: tree edges built per millisecond of planning. For Hi-Drive and HyP-DESPOT, which use the same QCNet predictions, edges are weighted by the number of scenarios that visit them.
- **Baselines**: PLUTO (contrastive imitation learning), Diffusion Planner, PDM-Hybrid (hybrid optimization), versions of PLUTO and Diffusion Planner with a rule-based refinement, the serial POMDP planner Hi-Drive, and HyP-DESPOT, which here is a CPU multi-threaded parallel variant of Hi-Drive.
- **Fairness settings**: the three POMDP planners use the same K = 64 scenarios; HyP-DESPOT and Vec-QMDP use 8 threads. CPU: Intel Xeon Gold 6530, AVX2 (8 lanes). Planning time excludes perception and prediction. Entries without ± were copied from the original papers.

**Driving score, Val14 and Test14-random (R / NR).**

| Planner | Val14 | Test14-random |
|---|---|---|
| Log-replay (expert) | 80.32 / 93.53 | 75.86 / 94.03 |
| PLUTO | 78.11 / 88.89 | 78.62 / 89.90 |
| Diffusion Planner | 82.86 / 89.67 | 84.60 / 89.71 |
| PDM-Hybrid | 92.14 / 92.77 | 91.79 / 94.56 |
| PLUTO w/ refine | 76.88 / 92.88 | 90.29 / 92.23 |
| Diffusion Planner w/ refine | 92.90 / 94.26 | 91.75 / 94.80 |
| Hi-Drive | 93.01 / 93.22 | 91.95 / 93.46 |
| HyP-DESPOT | 93.07 / 93.26 | 91.83 / 93.69 |
| **Vec-QMDP (match, 9 ms)** | 93.15 / 94.16 | 92.51 / 95.21 |
| **Vec-QMDP (best, 14 ms)** | **93.22 / 94.36** | **93.04 / 95.21** |

**Driving score, Test14-hard (R / NR), and planning time.**

| Planner | Test14-hard | Time |
|---|---|---|
| Log-replay (expert) | 68.80 / 85.96 | – |
| PLUTO | 59.74 / 70.03 | – |
| Diffusion Planner | 68.77 / 75.30 | 80 ms |
| PDM-Hybrid | 76.12 / 66.09 | 171 ms |
| PLUTO w/ refine | 76.88 / 80.08 | – |
| Diffusion Planner w/ refine | 82.00 / 78.87 | >80 ms |
| Hi-Drive | 83.07 / 81.22 | 503 ms |
| HyP-DESPOT | 82.83 / 81.82 | 259 ms |
| **Vec-QMDP (match)** | 84.23 / 82.30 | **9 ms** |
| **Vec-QMDP (best)** | **84.23 / 82.84** | 14 ms |

The reported ± intervals are small (for Vec-QMDP between 0.00 and 0.48). One oddity: PLUTO w/ refine shows exactly 76.88 for both Val14 R and Test14-hard R, which may be a copying error in the table.

**Safety metrics (non-reactive).**

| Metric | HyP-DESPOT | Vec-QMDP |
|---|---|---|
| Safety (collision) score, Val14 / Test14-hard | 98.74 / 96.32 | 99.36 / 96.76 |
| TTC score, Val14 / Test14-hard | 90.79 / 83.46 | 93.91 / 83.79 |
| Drivable-area score, Val14 / Test14-hard | 100.00 / 98.90 | 100.00 / 98.16 |

**Throughput against Hi-Drive (Figure 5).**

![Figure 5. Left: tree construction throughput (edges/ms, log scale) against the number of agents in the scene. The serial Hi-Drive (red) falls from about 10 to about 1.4 as traffic gets denser; Vec-QMDP (blue) stays between about 2,200 and 1,500. Right: the resulting speedup grows from 227× to 1073×. (From the paper.)](fig3.jpg)

**Ablation: multi-threading (Figure 4).** The full planner (8 threads) against a single-threaded version with the same SIMD kernels and data layout.

![Figure 4. Multi-threading ablation. Left: throughput of the full planner (blue) and the single-threaded version (red, "ST") against agent density, log scale. Right: the speedup from 8 threads stays between about 7.6× and 8.2×. (From the paper.)](fig7.jpg)

**Ablation: load-balancing UCB (Figure 6, Table III).** Load imbalance is measured in the version without load balancing, as the fraction of simulations in which the 8 lanes' expansion depths differ (Δd = max d − min d ≥ 1).

![Figure 6. Load-balancing UCB ablation. Left: throughput with (blue) and without (red) load balancing against load imbalance. Right: the gain stays under about 1.06× until imbalance passes 90%, where it jumps to 1.24×. (From the paper.)](fig6.jpg)

| Variant | Val14 NR: DS / SS | Test14-hard NR: DS / SS |
|---|---|---|
| Without load balancing | 94.32 / 99.31 | 82.83 / 96.98 |
| With load balancing | 94.36 / 99.36 | 82.84 / 96.76 |

**Planning-time budget (Figure 7).**

![Figure 7. Driving score (top) and tree size (bottom) against the planning-time budget. Both rise steeply and flatten by about 14 ms; the tree stops growing at roughly 13,500 edges. Beyond that, more time buys nothing. Error bars are 95% confidence intervals; the dashed line marks a reference score near 81.2. (From the paper.)](fig5.jpg)

How to read these numbers:

- **The win is speed, not score.** Against Hi-Drive the driving score rises by about one point (Test14-hard R: 83.07 → 84.23) while planning time falls from 503 ms to 14 ms. Even the 9 ms "match" setting beats every baseline in every column except one: on Val14 NR, Diffusion Planner w/ refine scores 94.26 against its 94.16.
- **Throughput.** 227× over Hi-Drive in sparse traffic and 1073× with 100+ agents. Against HyP-DESPOT it is 1683.49 vs. 10.88 edges/ms, a 154.73× average speedup. Hi-Drive's throughput falls about 7× from sparse to dense traffic, Vec-QMDP's only about 1.5× (read off Figure 5), so the gap grows exactly where many futures matter.
- **Where the factor comes from.** Threads give a near-linear 7.6–8.2× (Figure 4). Our reading of Figures 4 and 5 together: the single-threaded vectorized planner already builds about 290 edges/ms in sparse traffic and 180 in dense traffic, against about 10 and 1.4 for Hi-Drive, roughly 29× and 130×. Multiplied by about 8 for threads, that reproduces 227× and 1073×. So the data layout, SIMD and the QMDP split contribute more than the core count, and their share grows with traffic.
- **QMDP did not cost safety here.** Collision and TTC scores are a little higher than HyP-DESPOT's. The drivable-area score on Test14-hard is slightly lower (98.16 vs. 98.90). The paper reads this as QMDP preserving safety relative to full POMDP planning.
- **Load balancing is a small extra.** Up to 1.24× more throughput in badly imbalanced scenes, with nearly the same driving score (Val14 NR 94.36 vs. 94.32). Its Test14-hard safety score is in fact slightly lower (96.76 vs. 96.98), which the paper calls "comparable".
- **14 ms is enough.** In Figure 7 the score rises from about 81.2 at the smallest budget to its peak near 82.8 at 14 ms and then wanders between about 82.5 and 82.8. Our reading: the curve's values match Test14-hard NR in Table I (82.84 at 14 ms, 82.30 at 9 ms), and the dashed line sits near Hi-Drive's 81.22, although the caption does not say which split is plotted.
- **End to end.** With the QCNet predictor the loop takes 65 ms, still below the Diffusion Planner's 80 ms.
- **Gains are largest on Test14-hard.** The paper attributes this to catching low-probability, high-risk interactions such as aggressive cut-ins, which lower-throughput planners miss.

## Limitations

- **QMDP cannot plan to gather information** (admitted). It assumes the future becomes known after the first step, so it never picks an action *because* it would reveal something, such as creeping forward to see around a parked truck. The authors argue this fits driving pipelines where a fixed set of predictions is made before planning. They add an entropy-reduction reward (following POMDP-lite) on a toy benchmark, RockSample(15,15), and beat DESPOT there (16.824 vs. 13.356 cumulative reward, 4.2 ms vs. 660.7 ms, a 157× speedup), but they do not test it on driving.
- **SIMD needs uniform work** (admitted). If scenario trees behave very differently, lanes idle.
- **Lane-based design.** Nine macro-actions built from reference lanes, Frenet boxes, IDM and MOBIL all assume a road with lanes and forward driving.
- **The belief is only as good as the predictor.** All uncertainty is a fixed set of QCNet trajectories; agents do not react to the ego inside a scenario, even in nuPlan's reactive mode.
- **Unreported settings.** The reward weights, γ, the UCB constant and λ are not given.
- **No real vehicle.** Everything is nuPlan on a server-class Xeon. The claim about NVIDIA Orin is extrapolated from another paper's SIMD numbers (about 2.2× slower than AVX2), not measured.
- **Score gains are small**, about one point over the other POMDP planners. The component ablations report throughput, and only load balancing is also checked for driving score. The block-diagonal shortcut in Step 7 is not compared with full cross-evaluation.

## Questions you might have

**Q. Why not just use a GPU, which has thousands of lanes instead of 64?**
The paper's argument is twofold. Hybrid CPU–GPU planners lose time shipping data to the GPU and waiting for batches. GPU-only planners suffer branch divergence: when different futures need different logic ("yield" vs. "overtake"), a warp executes both paths one after the other. On a CPU, 8-wide SIMD with masking keeps divergence cheap, and there is no transfer at all. The practical point for a car is that the CPU is always there, while the GPU is usually busy with perception.

**Q. Is QMDP not a crude approximation of a POMDP?**
It is, in one specific way: it never values learning something. Within each scenario the future is known, so an action that would reveal another driver's intention earns no credit for that. What it keeps is the averaging over many futures, which is what catches the rare cut-in. On nuPlan it scored slightly better than the full POMDP planners, partly, our reading, because 64 scenarios searched deeply beat a fuller model searched shallowly in the same time. Where information gathering matters (blind corners), it would be weaker.

**Q. Where does the 1000× really come from?**
From two multipliers. Threads give about 8×. The rest, about 29× in sparse traffic and 130× in dense traffic (our reading of Figures 4 and 5), comes from the single-threaded design: flat arrays instead of pointers, SIMD in two forms, and the QMDP split that makes 8 trees run the same code. The serial planner slows down sharply as agents are added; the vectorized one barely does, because 8 agents are checked per instruction.

**Q. Why must all 8 lanes work at the same depth?**
Because a SIMD group finishes only when its slowest lane does. A lane that expands a node near the leaves finishes its rollout quickly and then sits masked while a lane that started near the root keeps simulating. Load-balancing UCB nudges all 8 trees toward the same depth. The measured benefit is modest: under 1.06× in most scenes, 1.24× when more than 90% of rounds are imbalanced.

**Q. Why does 50–100× more search buy only about one point of driving score?**
The score saturates. Figure 7 shows the tree reaching its full size at about 14 ms and the score flattening at the same time; the earlier planners already reached similar scores with 259–503 ms. The value of the speed is mainly that the same quality now fits in a 100 ms cycle with room to spare, and that the gain shows up on the hard set, where rare dangerous futures matter.

**Q. Would it run on a car's onboard computer?**
Not measured. The authors say the code also supports AVX-512 and ARM NEON and cite a roughly 2.2× slowdown of SIMD code on a Jetson AGX Orin relative to their AVX2 server. Taking that at face value, 14 ms would become about 30 ms, if 8 cores were free. On a real car they are shared with perception, prediction and SLAM, and the 65 ms end-to-end figure implies about 50 ms of QCNet prediction on the server (65 − 14, our arithmetic).

## Practical lens

**Where it fits a parking stack.** There are two separate lessons. The first is engineering. Sampling-based parking planners spend most of their time in collision checking and edge evaluation. The recipe here (SoA layout, flat pointer-less trees indexed by arithmetic, an AVX2 broad phase and a SAT narrow phase on 8 candidates per instruction) applies directly to RRT\*-style planners, as VAMP already showed for manipulators. LA3T\*'s target tree and its many short connection attempts are exactly the kind of uniform, repetitive work that fills 8 lanes. The second is interaction. In a parking lot the uncertainty is "will that car back out?" or "will that pedestrian cross?". A QMDP over sampled futures with macro-actions like wait, creep and go is a principled replacement for hand-written waiting rules. A scenario also contains a sampled initial state, so localization uncertainty from SLAM could enter the belief.

**What would break on a real car.**

- **No lanes.** Frenet frames, lane-change macro-actions and IDM do not describe a parking maneuver with reverse gear. The macro-actions would have to be candidate paths from a sampling-based parking planner, and the broad phase would need x-y or path-aligned boxes.
- **Occlusion.** QMDP's blind spot is the parking lot's main problem: parked cars and pillars hide things. A planner that never values "creep to see" will be too timid or too bold at blind corners.
- **Prediction.** Models like QCNet are trained on roads, not on cars leaving parking slots.
- **Hardware.** Their numbers are from a server CPU with 8 free threads. A car's onboard computer shares its cores with perception and SLAM.

**What you could try in a week.** Port the collision checker of a narrow-space parking planner to SoA + AVX2: 8 vehicle footprints against obstacle boxes per instruction, with a flat-array STR-tree as broad phase and SAT as narrow phase. Measure edges per millisecond before and after on real parking scenarios. It is low-risk and speeds up every planner that uses the checker.

**Paper opportunity.** Vectorized QMDP for parking-lot interaction, where scenarios include both the other agents' intentions and the ego car's pose uncertainty from SLAM, and macro-actions are continuous-curvature paths from a target-tree parking planner. Adding a cheap information-gathering term (the entropy bonus they mention) for occluded corners would address the main limitation the authors admit.

## Key terms

- **POMDP**: a planning model in which the robot does not know the full state and reasons over a belief, a distribution of possible states.
- **QMDP**: an approximation that assumes uncertainty disappears after the first action, so each sampled future becomes a separate, fully known problem.
- **Scenario**: one sampled future, a start state plus one fixed trajectory for every other agent.
- **SIMD lane**: one of the slots (8 with AVX2) that a single CPU instruction processes at once.
- **Global / local vectorization**: batching the same step of 8 different scenario trees / batching the agents inside one node's collision check.
- **Data-Oriented Design / Structure of Arrays (SoA)**: storing each field contiguously across many items so the CPU can load them into SIMD registers in one go.
- **STR-tree**: a balanced spatial index of bounding boxes, used for the broad phase of collision checking.
- **Tree construction throughput**: tree edges built per millisecond of planning, the paper's speed metric.
