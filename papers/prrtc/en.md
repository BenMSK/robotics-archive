> **TL;DR** pRRTC rewrites RRT-Connect for the GPU. Hundreds of GPU blocks grow the start tree and the goal tree at the same time, and inside each block every point along a new edge is collision-checked at once. It solves every MotionBenchMaker problem, is 5× faster on average than the best CPU planner on the 8-DoF Fetch and 3.9× on the 14-DoF Baxter, and its slow cases shrink even more: the worst Fetch query drops from 369 ms to 57 ms. That steadiness is what a real-time system needs.

| At a glance | |
|---|---|
| **Task** | Find a collision-free joint-space path for a robot arm, fast and with a predictable planning time |
| **Input → output** | Start and goal configuration + obstacles (primitives or a distance field) → the first collision-free path |
| **Core idea** | Use two levels of GPU parallelism together: one RRT-Connect loop per block on two shared trees, and all points of an edge collision-checked at once inside each block |
| **Tested on** | MotionBenchMaker: Panda (7 DoF), Fetch (8 DoF), Baxter (14 DoF), 2,900 problems (our sum); one RTX 4090; a dual-Panda hardware demo |
| **Headline result** | Fetch: mean 2.32 ms vs 11.93 ms for VAMP-RRTC, worst case 57 ms vs 369 ms, 100% solved |
| **Code** | Open source: github.com/CoMMALab/pRRTC |

## Why this paper

Many parking planners, TargetTree-RRT\* among them, are sampling-based. On a real car the average planning time is rarely the problem. The problem is the tail: a narrow slot that is usually solved quickly sometimes takes many times longer, and the control loop cannot wait for it.

pRRTC is about exactly that tail, although it is written for robot arms. Its headline is a speedup, but the more useful result is consistency: on the Fetch robot the standard deviation of planning time is 8.4× smaller than with the fastest CPU planner. A clean ablation also says which engineering choice buys how much, which makes the paper a good map for moving any sampling-based planner onto a GPU.

The paper is short and has almost no math. What it has instead is a set of engineering decisions, and each one only makes sense once you know how a GPU is organized. This post therefore spends more time than the paper on the GPU side.

## Before you read

- **Configuration and collision check.** A robot arm's state is its vector of joint angles, called a configuration. To know whether one configuration collides, you first compute where every link is in space (**forward kinematics**, FK: a chain of 4×4 matrix products, one per joint), then test the links against the obstacles and against each other (self-collision).
- **An edge is many checks.** A planner connects two configurations with a straight line in joint space. To validate that edge it cuts the line into many intermediate configurations and checks each one. An edge with 32 intermediate points costs 32 FK computations and 32 collision tests, which is why collision checking is the main bottleneck of motion planning.
- **RRT-Connect.** RRT grows a tree from the start by repeatedly sampling a random configuration and stepping from the nearest tree node toward it by at most a fixed range δ. RRT-Connect grows two trees, one from the start and one from the goal. After each successful step it runs a **connect** move: keep stepping greedily toward the other tree until something is hit or the trees meet. It returns the first path it finds, so it is fast but not optimal.
- **How a GPU is organized.** A GPU program (a kernel) runs as many **blocks**, and each block holds many **threads**. Threads in one block run on the same physical processor (a **streaming multiprocessor**, SM) and share a small, fast memory, so they can coordinate cheaply. Different blocks barely talk to each other. Threads execute in groups of 32 called **warps**, which run in lockstep. The model is called **SIMT** (single instruction, multiple threads): many threads run the same code on different data. The CPU counterpart, **SIMD**, does this inside one core but only a few values wide.
- **Reading a tail.** A planner's speed is a distribution, not a number. Q1, the median and Q3 are the times within which 25%, 50% and 75% of the problems are solved; the 95th percentile and the maximum ("100%") describe the slow cases. An **ECDF** plot draws the whole distribution: for every time on the x-axis, the curve gives the share of problems solved by then. A curve further left is faster; a steeper curve is more consistent.

## The problem

RRT-Connect is fast in large open spaces. It is slow in narrow passages, for example when an arm reaches into a box: many samples have to be tried, and every try pays for an edge check.

Collision checks along an edge do not depend on each other, and neither do different samples. So parallel hardware is the natural fix, and people have tried it at three levels. The paper sorts earlier parallel planners accordingly.

| Level | What runs in parallel | Where it stops |
|---|---|---|
| High | Many isolated planners, each with its own trees | The planners do not share progress with each other |
| Mid | Many sample-and-extend iterations on the same trees | Each iteration still checks its edge with unparallelized primitives |
| Low | Primitive operations, mainly collision checks along an edge | Only one edge is being tried at a time |

The strongest baseline is a low-level one. **VAMP** uses CPU SIMD instructions to check several configurations of an edge in one go, and it plans in well under a millisecond on easy problems. But a CPU has few cores and narrow SIMD registers, so there is a ceiling. GPU planners existed too (cuRobo's RRT-like planner, GTMP), but on this benchmark they are either much slower or do not solve every problem.

A GPU has thousands of cores, but it does not reward a naive port. The fast memory inside a block is small, synchronizing threads costs time, and moving data between the levels of memory is expensive. The paper's diagnosis: existing parallel planners use **one level only**, and none is designed around these hardware limits.

## Key idea

Map the algorithm onto the GPU's own hierarchy, so that two levels of parallelism run at once and do not get in each other's way.

- **Block level (mid).** Every GPU block runs its own RRT-Connect loop. Hundreds of blocks extend the same two shared trees, asynchronously.
- **Thread-group level (low).** Inside a block, all intermediate configurations of one edge are checked at the same time, with four threads per configuration.
- **Thread level (low).** Those four threads split the 4×4 matrix work of FK. Threads also split the nearest-neighbor search.

![Figure 1. The three levels of GPU parallelism. (a) Each colored GPU block adds its own dashed node to the start or goal tree at the same time. (b) Inside one block, every intermediate configuration of the new edge (the column of circles) is checked at once. (c) Inside one group, four threads share the matrix products of forward kinematics. The panels are shown enlarged in "How it works". (From the paper.)](fig1.jpg)

The match is not arbitrary. Independent planning iterations need almost no coordination, and blocks are the unit that barely coordinates. Checking the points of one edge needs tight coordination (all results are combined into one yes or no, and one collision should stop the rest), and threads inside a block are the unit that coordinates cheaply.

**An analogy.** Think of a road-building company. The old way is one crew that lays a segment and then walks along it looking for potholes, metre by metre. pRRTC sends out hundreds of crews in different directions. Each crew has enough inspectors to look at every metre of its new segment at the same instant, and the moment one finds a pothole the segment is dropped. All crews draw on one shared map, so each builds on the roads the others have finished.

| | CPU RRT-Connect (VAMP style) | pRRTC |
|---|---|---|
| Extensions tried at once | One | One per block, hundreds in total |
| Points of an edge checked at once | A few (SIMD width) | All of them, e.g. 32 |
| FK for one configuration | One core | Four threads |
| Nearest-neighbor search | One scan | Split over all threads of the block |

The authors call this **co-design**: each choice, down to how memory is reused, leaves room for more blocks.

## How it works

```flow
1. Launch | Put the start in tree A and the goal in tree B. Start N blocks, each with its threads allocated once.
2. Pick a tree and sample | The block's lead thread chooses the smaller tree and draws a random configuration.
3. Nearest neighbor | All threads of the block scan slices of that tree, then a reduction picks the closest node.
4. Extend and check | Step at most δ toward the sample. Every intermediate configuration is collision-checked at once.
5. Connect | If the edge is free, add the node, then step greedily toward the nearest node of the other tree.
6. Return | The first block whose connect reaches the other tree returns the path.
```

Steps 2 to 5 are one iteration of the loop that every block repeats (Algorithm 1 in the paper). Step 4 is the routine the paper calls `pEXTEND` (Algorithm 2).

### Step 1: Launch

**In:** the start configuration `c_start`, the goal configuration `c_goal`, the extension range δ and the obstacles. **Out:** two trees with one node each, and N blocks running.

Tree `T_a` is rooted at the start and tree `T_b` at the goal. Both live in global GPU memory, so every block can read and write them. The kernel is launched once with N blocks. In the paper's best setting N = 256 (see the block-count experiment in Results).

![Figure 1, panel (a). Block-level parallelism. Left: the GPU as a grid of blocks, each with its own threads (small squares). Right: black nodes are the two trees already built from Start and Goal; each dashed, colored node is the extension that the block of the same color is trying right now. Several blocks work on each tree at once. (From the paper.)](fig7.jpg)

In panel (a), follow the colors: the yellow dashed node near the obstacle belongs to yellow Block 5, the blue one near the goal to Block 6, and so on. Nine blocks mean nine extensions tried in the time one planner would try one.

Three design points make this cheap.

- **Asynchronous blocks.** A block never waits for the others. It reads the global trees when it needs a nearest neighbor and writes to them when it has a valid new node. So a block benefits from nodes other blocks have added, at its own pace.
- **Atomic writes.** Two blocks may try to add a node at the same moment (a race condition). pRRTC uses atomic primitives, operations the hardware guarantees to complete without interruption, so that new configurations are written safely without a lock that would make blocks queue.
- **One lead thread.** A few steps are serial by nature: choosing the tree, drawing the sample, updating the global tree. Each block gives these to one designated lead thread, `t1`. The other threads only join for the parallel parts.

The threads of a block are allocated once, at launch. This works because the amount of work per iteration has a fixed upper bound (Step 4). Allocating threads at every iteration would add overhead to the innermost loop.

### Step 2: Pick a tree and sample

**In:** the current sizes of the two trees. **Out:** the tree to extend, `T_s`, the opposite tree, `T_o`, and a random configuration `c_rand`.

```
T_s = the smaller of (T_a, T_b)      T_o = the larger one
c_rand = RANDOM_CONFIG()
```

In words: always grow the tree that has fewer nodes. This is the **balanced** variant of RRT-Connect. Without it, when one end of the problem is harder (the goal is deep inside a box, the start is in free space), the easy tree would grow huge while the hard one starved. The paper says balancing is more efficient exactly when the difficulty around start and goal is unequal.

Two details about sampling.

- **Halton sequences.** Samples come from a multi-dimensional Halton sequence, a deterministic sequence that fills the space more evenly than pseudo-random numbers. pRRTC, VAMP-RRTC and OMPL-RRTC use identical sequences in the experiments, so differences in planning time are not due to sampling luck.
- **Dynamic-domain sampling.** pRRTC also uses the heuristic of Yershova et al., which the paper names but leaves out of its pseudo-code. The paper does not describe it; the standard idea is that a tree node whose extension has just failed is next to an obstacle, so it gets a limited sampling radius, and samples that would be matched to that node from far away are rejected before any collision check is spent on them. In the ablation it is worth 1.3×.

### Step 3: Nearest neighbor

**In:** `c_rand` and the tree `T_s`. **Out:** `c_nn`, the node of `T_s` closest to `c_rand`.

A serial search compares `c_rand` with every node, T comparisons for a tree of T nodes. pRRTC uses divide and conquer over the n threads of the block. Each thread scans its own disjoint slice of the tree and keeps a local winner. Then a tree-shaped parallel reduction merges the local winners: pairs are compared, then pairs of winners, until one is left. The paper gives the cost:

```
serial:    T comparisons
parallel:  ⌈ T/n + log(n/2) ⌉ comparisons
```

In words: the scan is divided by the number of threads, plus a small logarithmic cost to merge the answers. Two examples (our arithmetic, reading the log as base 2):

- T = 1,024 nodes, n = 128 threads: 1,024/128 + log₂(64) = 8 + 6 = 14 instead of 1,024.
- T = 100 nodes, n = 128 threads: ⌈0.78 + 6⌉ = 7 instead of 100. Even for a small tree the parallel version is not worse, which is the paper's point when it says the approach "remains competitive with serial approaches even with low total node counts".

Why a plain scan and not a k-d tree? The paper does not discuss it. Our reading: a tree structure that hundreds of blocks modify at the same time would need locking, while an array that is only appended to can be scanned by anyone at any time.

### Step 4: Extend and check (pEXTEND)

**In:** `c_nn`, `c_rand`, δ. **Out:** a new configuration `c_new` and a flag `valid`.

This is where most of the time goes, and where most of the paper's engineering is.

**The edge.** `c_new` is placed on the straight line from `c_nn` toward `c_rand`, at most δ away. The edge from `c_nn` to `c_new` is then cut into `Ncc` check points, where `Ncc` is the collision-checking resolution:

```
c_check(i) = the point at distance (i / Ncc) · δ along the edge,   i = 1 … Ncc
valid = free(c_check(1)) AND free(c_check(2)) AND … AND free(c_check(Ncc))
```

In words: the edge is valid only if every one of its `Ncc` sample points is collision-free. The loop over i runs "in parallel thread-groups": all `Ncc` points are checked at the same time, not one after another.

A two-joint toy example (toy numbers for illustration, not from the paper): `c_nn` = (0, 0), `c_rand` = (3, 4) rad, δ = 1. The distance is 5, so `c_new` = (0.6, 0.8). With `Ncc` = 4 the check points are (0.15, 0.2), (0.3, 0.4), (0.45, 0.6) and (0.6, 0.8), checked together.

(The argument order in the paper's pseudo-code is not consistent between Algorithm 1 and Algorithm 2. The text above is the standard RRT reading, which matches the paper's description.)

![Figure 1, panels (b) and (c). Left: thread-group parallelism. The four circles on the dashed yellow line are intermediate configurations of one edge; each row of four threads in Block 5 (same color as its circle) checks one of them. Right: thread-level parallelism. Threads 4–7 form one group and share the 4×4 matrix product that chains the joint transforms from base to hand. (From the paper.)](fig8.jpg)

**Four threads per configuration.** In panel (b) of the figure above, the block is drawn with 16 threads: four rows, one row per check point. In panel (c), one such row (threads 4–7) computes forward kinematics. FK multiplies one 4×4 transform per joint, `T_base→hand = T_jointN→hand × … × T_base→joint1`, and a 4×4 product has four rows or columns that can be computed independently. So four threads fit the job exactly. This follows cuRobo's GPU design. The paper's example: an edge cut into 32 configurations needs a block of 32 × 4 = 128 threads. With 256 such blocks, about 32,768 threads would be busy at once (our multiplication; the paper does not state the `Ncc` used in the benchmark).

**Why threads can be allocated once.** An extension is never longer than δ, so the number of check points per edge has a fixed upper bound. The block's thread count is therefore known when the kernel starts.

**Overwrite, do not store.** FK produces a chain of intermediate matrices, one per link. Other implementations store all of them. pRRTC overwrites intermediate results whenever possible. For Baxter this cuts shared-memory use by up to 7×. Why it matters: shared memory is a per-SM resource, so the less each block needs, the more blocks fit on each SM at the same time. Memory saved at the lowest level is what makes hundreds of blocks possible at the middle level. This is the clearest instance of the "co-design" the title refers to.

**Two-stage sphere check.** The robot is approximated offline by bounding spheres (computed with a tool called foam). At run time there are two passes. A low-resolution FK and collision pass with a few large spheres flags the links that might be in collision. Only those links are re-checked with a finer sphere model. Most links are far from any obstacle most of the time, so most of the fine checks are skipped while accuracy is kept.

**Early exit.** When one check point collides, the edge is invalid and all other checks for it are wasted work. Stopping them sounds trivial, but telling every thread in a block to stop requires block-wide synchronization, which is slow. pRRTC coordinates inside warps instead. A warp is 32 threads that the hardware already runs in lockstep, so sharing a flag among them is nearly free. With four threads per check, one warp covers eight check points. Two cases are handled differently:

| Check | Workload | How threads coordinate |
|---|---|---|
| Against the environment | Balanced: every check does the same work | Threads assume all peers are still active |
| Self-collision | Unbalanced: links have different numbers of spheres | Threads use a single-cycle active mask to find which peers are still running, and share results only among them |

In the ablation, early exit is the smallest gain (1.1×).

**Obstacles.** In the benchmark the obstacles are a few geometric primitives. Because there are so few, the whole set stays cached in low- or mid-level GPU memory for most of the planning process, with low-latency access for all threads of a block. On the real robot the check queries a distance field instead (see Results).

### Step 5: Connect

**In:** a valid `c_new` just added to `T_s`. **Out:** either the two trees joined, or a few more nodes in `T_s`.

If Step 4 fails, the block goes back to Step 2. If it succeeds, `c_new` is added to `T_s` (the atomic write), and the block tries to reach the other tree in a straight line (Algorithm 1, lines 9–19):

```
c_nno = nearest node to c_new in the opposite tree T_o
n_ext = distance(c_new, c_nno) / δ          number of steps of length δ
repeat n_ext times:
    c_ext = c_new + one step of length δ toward c_nno
    c_new, valid = pEXTEND(c_new → c_ext)
    if valid: add c_new to T_s      else: stop
if all n_ext steps succeeded: the trees are joined
```

In words: walk from the new node toward the closest node of the other tree in steps of δ, validating each step with the same parallel edge check, and stop at the first collision. Each successful step leaves a node in `T_s`, so even a failed connect extends the tree toward the other side.

Example: if `c_nno` is 4δ away, the block tries four steps. If the third hits something, two new nodes stay in `T_s` and the block returns to Step 2.

Two remarks on the pseudo-code. First, line 13 prints the step vector as `(c_nno − c_new) / δ`, which is not a vector of length δ; a step of length δ would be `(c_nno − c_new) / n_ext`. We read it as shorthand. Second, the paper does not say what happens when the distance is not a whole multiple of δ.

Connect is why RRT-Connect is fast in open space: one lucky extension is followed by a long straight run. It is also the part that is useless in a narrow passage, where the run stops after a step or two. That is where the many blocks of Step 1 take over.

### Step 6: Return

When a block finishes all its connect steps, the start tree and the goal tree share a meeting point, and `PATH(T_a, T_b)` returns the path: from the meeting node back to the start through one tree, and on to the goal through the other. A block that runs out of iterations (`max_iters`) returns "Failed".

The planner stops at this first path. There is no smoothing or optimization step in the paper, and it does not describe how the other blocks are told to stop.

**Settings the paper gives and does not give.**

| Item | Value |
|---|---|
| CPU / GPU | AMD Ryzen Threadripper PRO 5965WX (24 cores) / NVIDIA GeForce RTX 4090 |
| Blocks | Best at 256; tested 8 to 640 |
| Threads per configuration | 4 |
| Threads per block | `Ncc` × 4 (example: 32 × 4 = 128) |
| Warp | 32 threads = 8 checks |
| Sampler | Halton sequence + dynamic-domain heuristic |
| δ, `Ncc`, `max_iters`, number of spheres | Not stated (δ and the resolution are "identical" across planners) |

## Worked example

**Part 1. One iteration of one block.** Toy numbers for illustration, not from the paper; only the 32 × 4 layout is the paper's example. An arm has to reach into a box. Block 57 is one of 256 blocks.

| Step | What block 57 does |
|---|---|
| 1 | The start tree has 300 nodes, the goal tree 420. The lead thread picks the smaller start tree and draws a sample `c_rand`. |
| 2 | 128 threads each scan 2 or 3 of the 300 nodes, and a short reduction returns the nearest node `c_nn`. By the formula: ⌈300/128 + 6⌉ = 9 comparisons instead of 300. |
| 3 | `c_new` is placed at most δ from `c_nn` toward `c_rand`. The edge is cut into 32 configurations. |
| 4 | 32 groups of four threads run FK and the sphere checks for all 32 at once. |
| 5a | If configuration 19 touches the box wall, the seven other checks in its warp see it at once and the edge is dropped. Back to step 1. |
| 5b | If all 32 are free, `c_new` is written to the start tree with an atomic write. |
| 6 | Connect: the nearest goal-tree node is 4δ away, so the block tries 4 steps toward it, each checked as in step 4. |
| 7 | All 4 steps are free: the trees are joined and the path is returned. Had one failed, the block would start again at step 1. |

Meanwhile 255 other blocks do the same with different samples. In a cluttered scene most of them end at step 5a. That is fine: only one block has to reach step 7. And every block that reaches 5b leaves a node that the other 255 can use as a nearest neighbor in their next iteration.

**Part 2. What the real numbers mean for a control loop.** These are the paper's planning times on the 8-DoF Fetch, over 700 problems (Table I).

| Fetch planning time | VAMP-RRTC (CPU) | pRRTC |
|---|---|---|
| 25% of queries finish within (Q1) | 0.52 ms | 0.85 ms |
| Median | 1.90 ms | 1.15 ms |
| 75% finish within (Q3) | 8.52 ms | 2.18 ms |
| 95th percentile | 56.48 ms | 6.90 ms |
| Worst case | 368.69 ms | 56.67 ms |

Suppose a robot replans at 10 Hz, so each plan has 100 ms (our budget for this example, not the paper's). With the CPU planner the typical query is fine, but the worst one takes 369 ms, more than three times the budget. With pRRTC even the worst of the 700 queries finishes in 57 ms. Notice also the top row: on the easiest quarter of problems the CPU is still faster. The GPU does not speed up easy problems. It makes hard problems behave more like easy ones.

Read the rows as ratios (our division) and the pattern is clear: 0.6× at Q1, 1.7× at the median, 3.9× at Q3, 8.2× at the 95th percentile, 6.5× at the worst case. The further into the tail, the more the GPU helps.

## Results

**Setup.** The benchmark is MotionBenchMaker. The 7-DoF Panda and the 8-DoF Fetch each have 7 scenes with 100 problems: picking on a table, reaching into bookshelves and a box, and a tight "cage". The 14-DoF Baxter has 3 bookshelf scenes with 500 problems each. Everything runs on one desktop with a 24-core AMD Threadripper CPU and an NVIDIA RTX 4090, and every planner uses all the parallelism it supports. Collision-checking resolution and extension range are identical across planners, and pRRTC, VAMP-RRTC and OMPL-RRTC use the same Halton sampling sequences. Planning time excludes environment setup. Cost is path length in configuration space.

![Figure 2. The MotionBenchMaker scenes. White arm: Panda (7 DoF). Blue robot: Fetch (8 DoF). Black and red robot, bottom right: Baxter (14 DoF). The scenes are table tops, bookshelves, boxes and cages. (From the paper.)](fig3.jpg)

**Baselines.** OMPL-RRTC is the RRT-Connect of the Open Motion Planning Library, here built with VAMP's fast motion validation so that it is not handicapped. VAMP-RRTC is VAMP's own SIMD RRT-Connect. cuRobo and GTMP (with straight-line or Akima-spline interpolation) are GPU planners. cuRobo and GTMP do not support Fetch and Baxter, and OMPL-RRTC is dropped there because it is far slower than VAMP, so beyond 7 DoF the comparison is pRRTC against VAMP-RRTC.

**Panda (7 DoF): planning time in ms**

| Planner | Mean | Q1 / median / Q3 | 95% / worst |
|---|---|---|---|
| cuRobo (GPU) | 62.63 | 25.92 / 30.08 / 34.38 | 281.63 / 1537.75 |
| OMPL-RRTC (CPU) | 2.54 | 1.11 / 1.13 / 1.17 | 6.42 / 257.99 |
| GTMP Akima (GPU) | 0.34 | 0.29 / 0.34 / 0.52 | — / — |
| GTMP Straight (GPU) | 0.35 | 0.30 / 0.33 / 0.43 | — / — |
| VAMP-RRTC (CPU) | **0.17** | **0.03 / 0.06 / 0.13** | 0.81 / 3.08 |
| **pRRTC** (GPU) | 0.49 | 0.42 / 0.48 / 0.53 | **0.65 / 2.32** |

**Panda (7 DoF): path cost and success**

| Planner | Mean cost | Q1 / median / Q3 / 95% | Solved |
|---|---|---|---|
| cuRobo | 7.52 | **5.45** / 6.89 / 8.96 / 14.09 | 100% |
| OMPL-RRTC | 9.87 | 6.36 / 8.98 / 11.87 / 18.48 | 100% |
| GTMP Akima | 7.71 | 6.41 / 8.35 / 10.90 / — | 79.11% |
| GTMP Straight | 10.29 | 9.22 / 10.07 / 12.12 / — | 89.41% |
| VAMP-RRTC | 8.05 | 5.80 / 7.04 / 9.46 / 14.84 | 100% |
| **pRRTC** | **6.46** | 5.50 / **6.23 / 7.17 / 9.17** | 100% |

![Figure 3, panel (a). Panda, all planners. Top: share of problems solved within a given planning time (log axis). Bottom: share solved with at most a given path cost. Orange VAMP-RRTC starts earliest (10 microseconds) but takes until a few milliseconds to finish; teal pRRTC rises almost vertically around 0.5 ms and reaches 100% first. The two GTMP curves flatten at 79% and 89%. In the cost plot, pRRTC is the leftmost curve. (From the paper.)](fig9.jpg)

In the top plot of this figure, look at the shape as well as the position. VAMP's orange curve is a long ramp spread over two orders of magnitude: its time depends strongly on the problem. pRRTC's teal curve is close to a vertical line: almost every Panda problem takes about half a millisecond, whatever the scene.

**Fetch (8 DoF) and Baxter (14 DoF): planning time in ms**

| Robot, planner | Mean | Q1 / median / Q3 | 95% / worst |
|---|---|---|---|
| Fetch, VAMP-RRTC | 11.93 | **0.52** / 1.90 / 8.52 | 56.48 / 368.69 |
| Fetch, **pRRTC** | **2.32** | 0.85 / **1.15 / 2.18** | **6.90 / 56.67** |
| Baxter, VAMP-RRTC | 18.53 | 4.47 / 8.67 / 18.25 | 66.53 / 398.39 |
| Baxter, **pRRTC** | **4.82** | **2.44 / 3.23 / 4.59** | **12.49 / 95.46** |

**Fetch and Baxter: path cost** (both planners solve 100%)

| Robot, planner | Mean cost | Q1 / median / Q3 / 95% |
|---|---|---|
| Fetch, VAMP-RRTC | 21.34 | 16.20 / 20.49 / 25.19 / 34.54 |
| Fetch, **pRRTC** | **15.26** | **11.28 / 13.88 / 18.00 / 25.82** |
| Baxter, VAMP-RRTC | 19.47 | 14.44 / 18.05 / 23.32 / 32.75 |
| Baxter, **pRRTC** | **13.12** | **10.00 / 12.12 / 15.22 / 21.57** |

![Figure 3, panel (b). pRRTC (teal) against VAMP-RRTC (orange) on all three robots: dotted Panda, dash-dotted Fetch, solid Baxter. Top: planning time. For Panda the orange curve is left of the teal one; for Fetch the two cross at roughly 35–40% of problems (read off the plot); for Baxter teal is left almost everywhere. Bottom: path cost, where teal is left of orange for every robot. (From the paper.)](fig10.jpg)

How to read these numbers:

- **On easy 7-DoF problems the CPU still wins on average.** VAMP is about 3× faster than pRRTC (0.17 vs 0.49 ms), and GTMP is 1.4× faster but leaves 11–21% of problems unsolved. Even pRRTC's fastest quarter of runs takes 0.42 ms. Our reading: a floor of about 0.4 ms is the fixed cost of starting work on the GPU.
- **pRRTC has the best worst case on Panda** (2.32 ms), and on average it is 128× faster than cuRobo and 5× faster than OMPL-RRTC.
- **The gain grows with difficulty.** The mean speedup over VAMP is 5× on Fetch and 3.9× on Baxter, where pRRTC is faster on 93% of problems. On the Fetch cage scene it is 10×. The crossing point in the figure above moves down as the robot gets harder: VAMP wins nearly everywhere on Panda, on the easiest third or so on Fetch, and almost nowhere on Baxter (read off the plot).
- **The tail shrinks more than the mean.** On Fetch the 95th percentile drops about 8× and the worst case about 6.5× (our division). On Baxter the same ratios are about 5.3× and 4.2×. The paper reports an 8.4× smaller standard deviation of planning time on Fetch.
- **First paths are shorter.** Mean cost on Fetch is 1.4× lower than VAMP's, with a 1.3× smaller spread. On Baxter it is about 1.5× lower and on Panda about 1.25× (our division). The paper credits the mid-level parallelism: many simultaneous extensions explore the space faster and find better paths.
- **cuRobo's time is not a like-for-like RRT-Connect time.** The table compares it as a planner, but cuRobo is a different pipeline and uses its default sampler, as does GTMP. The cleanest comparison in the table is pRRTC against VAMP-RRTC and OMPL-RRTC, which share sampler, resolution and range.

![Figure 4. Planning time (top, log scale) and path cost (bottom) for each Fetch scene, easy on the left, hard on the right. Green is pRRTC, orange is VAMP-RRTC. On the two table scenes orange is lower, and on Box the two medians are close. From the bookshelves on, green is lower and its boxes are much shorter, which means less variation. (From the paper.)](fig2.jpg)

Figure 4 is the per-scene view of the Fetch row. Each box spans Q1 to Q3 and the line inside is the median. The green medians stay between roughly 0.7 ms and 3 ms from the easiest scene to the cage (read off the plot), and the green boxes are thin; the orange boxes climb and stretch as the scene gets tighter. In the cost panel green is lower in all seven scenes, including the easy ones where it is slower.

**Ablation on Baxter: which trick buys what**

| Design choice | Average speedup from it |
|---|---|
| Check the points of an edge in parallel, not one after another | 9.4× |
| GPU-specific FK and collision kernels instead of VAMP's CPU routines | 3.3× |
| Four threads per configuration instead of one | 1.8× |
| Dynamic-domain sampling | 1.3× |
| Early exit on the first collision | 1.1× |
| Everything together, against a naive parallel RRT-Connect | 41× |

![Figure 5. Ablation on the 14-DoF Baxter. Each curve shows the share of problems solved within a given planning time (log scale); further left is faster. The full planner is the leftmost teal curve. From left to right the curves are: no early exit, no dynamic domain, single-thread CC, VAMP's CC routines, sequential CC, and the naive parallel RRT-Connect on the far right. (From the paper.)](fig4.jpg)

In Figure 5, from left to right, each curve removes one choice of the table, from the smallest gain to the largest. The three leftmost curves nearly overlap: early exit and dynamic-domain sampling are refinements. The big jumps are the three collision-checking choices. Their medians, read off the plot, are roughly 3 ms for the full planner, 6 ms with one thread per configuration, 13 ms with VAMP's routines, 35 ms with sequential checking and 170 ms for the naive baseline.

**How many blocks?** Planning time falls as the block count rises from 8 to 256, a 14× speedup. Beyond 256 the GPU is saturated and the overhead of managing blocks makes planning slower again.

![Figure 6. The effect of the number of blocks on Baxter. The yellow curve (8 blocks) is far to the right. 256 blocks (blue) is the leftmost curve; 512 (orange) is close to it, and 640 (teal) is clearly to the right, most of all between the median and 90%. (From the paper.)](fig5.jpg)

Figure 6 shows the mid-level parallelism in isolation. Going from 8 to 64 blocks moves the curve a long way; from 64 to 128 and 256 the steps get smaller. The 640-block curve is instructive: it is no better than 128 blocks, and it loses most on the harder half of the problems. More blocks than the GPU can run at once only add waiting.

**Real robot.** Two 7-DoF Franka Panda arms form a 14-DoF system. An overhead RealSense camera streams depth at 90 fps, and nvblox keeps integrating it into an **ESDF**, a grid that stores the distance to the nearest obstacle. Collision checks query that grid instead of geometric primitives. While the arms sweep back and forth, pool noodles are moved into their path. The perception-plus-planning pipeline runs at 7.7 Hz.

![Figure 7. Several video frames overlaid: the two Panda arms change their motion to avoid a pool noodle (the grey foam tube at the bottom). (From the paper.)](fig6.jpg)

## Limitations

- **Geometric planning only.** Edges are straight lines in joint space. There is no steering function, no nonholonomic constraint and no dynamics.
- **Not asymptotically optimal.** The planner returns the first path and stops. Turning it into an optimizing planner is listed as future work.
- **One desktop GPU.** All timings are on an RTX 4090 and exclude environment setup. There are no numbers for an embedded GPU, and none for GPU memory or power.
- **One baseline beyond 7 DoF.** cuRobo and GTMP do not support Fetch and Baxter, so there the comparison is against VAMP alone.
- **The hardware test is a demonstration.** One pipeline rate (7.7 Hz) is reported, with no success rate and no latency breakdown between perception and planning.
- **Two consistency numbers.** The abstract says 5.4× lower standard deviation across all problems; the Fetch section says 8.4×. The standard deviations themselves are not in the table.
- **Key parameters are not printed.** The extension range δ, the collision-checking resolution `Ncc`, the block count used for Table I, the iteration limit and the number of collision spheres are not in the paper. They are presumably in the released code.
- **The ablation gains are not independent.** Multiplying the five individual factors gives about 80× (our arithmetic), while the reported combined gain is 41×. The paper does not say how each factor was measured, so the single numbers should be read as "removing this alone costs about this much".
- **Pseudo-code details.** The step vector in the connect loop and the argument order of `INTERPOLATE` and `pEXTEND` are not consistent as printed, and the paper does not describe how the remaining blocks stop after one finds a path.

## Questions you might have

**Q. Why not simply run 256 independent RRT-Connect planners and take the first one that finishes?**
That is the "high-level" parallelism of the paper's taxonomy, and its weakness is that the planners do not share progress. In pRRTC all blocks extend the same two trees, so a node that one block managed to place inside a narrow passage is immediately available to every other block as a nearest neighbor. The paper has no experiment that compares the two directly; the block-count study (14× from 8 to 256 blocks) shows the benefit of more blocks on shared trees.

**Q. Why does parallelism give shorter paths and not only faster ones?**
The paper's explanation is that many concurrent extensions explore the configuration space faster and so find higher-quality paths. Our reading of the mechanism: with hundreds of blocks adding nodes, the trees are denser and more evenly spread at the moment they connect, so the connecting branch is more direct than the first lucky branch of a single sparse tree. The effect is consistent across robots (1.25× to 1.5× lower mean cost, our division), but the planner still does no optimization.

**Q. Two blocks write to the same tree at the same time. Is that safe?**
Writes use atomic primitives, so two blocks adding nodes cannot corrupt the tree. What can happen is that a block searches for a nearest neighbor a moment before another block adds a better one, and so extends from a slightly worse node. The paper does not discuss this; our reading is that it is harmless, because RRT does not need the exact nearest neighbor to make progress and the next iteration will see the new node.

**Q. Why is pRRTC slower than VAMP on the easy Panda problems?**
VAMP's Q1 on Panda is 0.03 ms, while pRRTC's is 0.42 ms and its 95th percentile is only 0.65 ms. The nearly constant time across problems suggests a fixed cost of running on the GPU, which is our reading; the paper only reports the 3× slower average. For a problem that a CPU solves in tens of microseconds, there is nothing left for parallelism to remove.

**Q. Where does the speed-up really come from?**
Mostly from collision checking. In the ablation, checking the points of an edge in parallel is worth 9.4×, GPU-specific FK and collision kernels 3.3×, and four threads per configuration 1.8×. On top of that the block count gives 14× between 8 and 256 blocks. Sampling tricks and early exit are small (1.3× and 1.1×).

**Q. What would I need to run this myself?**
An NVIDIA GPU (the code uses CUDA concepts such as blocks, warps and SMs), the open-source planner, a sphere approximation of your robot (the authors generate theirs with foam), and obstacles either as geometric primitives or as an nvblox ESDF. Expect to tune the block count for your GPU: 256 was best on an RTX 4090, and more was worse.

## Practical lens

**Where it fits a parking stack.** It would sit in the inner loop of a sampling-based parking planner, not replace it. For a car in SE(2), FK is trivial (rotate and shift a footprint), so the four-threads-per-FK trick gives nothing. The expensive part for a car is the edge: a Reeds-Shepp or continuous-curvature curve has to be sampled into poses, and the footprint at every pose tested against the map. That is exactly the thread-group pattern, and in the ablation it was the largest single gain (9.4×). A footprint of three or four circles tested against an ESDF or an occupancy grid suits a GPU well, and the paper already runs the ESDF variant on hardware. The block level matters for narrow slots: when most extensions are rejected, trying hundreds at once is what tightened the cage scene. A bounded worst case is also what narrow-environment planners such as LA3T\* (T-ASE 2025) are after.

**What would break on a real car.**

- **Exact connection.** RRT-Connect must join the two trees exactly. A Reeds-Shepp curve can do that. A continuous-curvature connection, which TargetTree-RRT\* depends on, is harder, and its length is not bounded by a fixed δ, so the "allocate threads once" assumption fails.
- **Optimality and rewiring.** Parking planners of this kind are usually RRT\*-style and anytime. Rewiring needs a consistent view of the tree, and asynchronous blocks writing at the same time break that. pRRTC itself stops at the first path.
- **Hardware.** The gain needs a CUDA GPU with headroom next to perception. RTX 4090 numbers say nothing about an in-car computer, and easy open-lot queries would get slower, as on Panda.

**What you could try in a week.** The code is open. Replace the arm with a car: state (x, y, θ), footprint as a few circles, obstacles from real parking-lot maps as a distance grid. First keep straight-line interpolation in (x, y, θ), which is not drivable but measures the raw speed. Then swap in Reeds-Shepp edges with a fixed number of sample poses. On narrow-slot scenes, report mean, 95th-percentile and worst-case time against an existing CPU planner, the same columns as Table I.

**Paper opportunity.** Every pRRTC block draws from the same uniform sampler. Learned-sampling work points to the next step: a learned committed-trajectory distribution and bidirectional learned samplers could feed different blocks. Some blocks sample from a learned start-side distribution, some from a goal-side one, and the rest uniformly as a safety net. "GPU-parallel bidirectional planning with learned per-tree samplers for nonholonomic parking", evaluated with this paper's tail metrics, is a gap the paper leaves open.

## Key terms

- **RRT-Connect**: a bidirectional RRT that grows one tree from the start and one from the goal and greedily tries to join them.
- **Forward kinematics (FK)**: computing where each link is in space from the joint angles, as a chain of 4×4 matrix products.
- **SIMT**: single instruction, multiple threads; many GPU threads run the same code on different data.
- **Block / warp**: a block is a group of GPU threads that share fast memory; a warp is 32 threads that execute in lockstep.
- **Streaming multiprocessor (SM)**: the physical processing unit of a GPU; its shared memory limits how many blocks it can run at once.
- **Atomic operation**: a memory operation that cannot be interrupted halfway, used so that several blocks can write to the shared trees safely.
- **Dynamic-domain sampling**: a heuristic that limits sampling around tree nodes near obstacles.
- **ESDF**: Euclidean signed distance field, a grid storing the distance to the nearest obstacle.
