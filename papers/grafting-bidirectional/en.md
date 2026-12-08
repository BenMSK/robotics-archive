> **TL;DR** Bidirectional sampling-based planners grow one tree from the start and one from the goal and try to join them. When the joining edge turns out to cross an obstacle, the usual fix is to throw away the reverse tree and rebuild it, which is slow. G3T* instead "grafts" a short detour around the bad edge using a node both endpoints already share, so the search never restarts. With two more tricks (a shrunk sampling region and a sampling schedule that keeps optimality), it finds its first path up to 33% faster than the previous best planner FIT* on R²–R⁸ benchmarks, and on a real 8-DoF arm reaching into a cluttered kitchen it hits 80% success at lower cost than EIT* (33%) and FIT* (70%).

| At a glance | |
|---|---|
| **Task** | Single-query optimal motion planning: one collision-free, short path from start to goal |
| **Input → output** | Start state, goal region, obstacle map → a collision-free path, improved over time toward optimal |
| **Core idea** | When the forward and reverse trees fail to connect through an edge that hits an obstacle, graft a two-edge detour through a shared neighbor instead of restarting the reverse search |
| **Tested on** | OMPL benchmarks R² to R⁸ (two obstacle layouts, 100 runs each) and a real DARKO 8-DoF manipulator in a kitchen model |
| **Headline result** | Up to 33.15% faster median initial time than FIT*; 80% real-world success vs 70% (FIT*) and 33% (EIT*) |
| **Code** | Released as an OMPL planner: github.com/Liding-Zhang/ompl_g3t |

## Why this paper

This is directly relevant to parking. Target-tree parking planners such as TargetTree-RRT\* (T-ASE 2022) and narrow-space parking planners are exactly the family of sampling-based, informed planners this paper competes with, and the pain it attacks (narrow passages where the two search trees struggle to meet) is the pain of parking a car into a tight slot. The paper is from the group behind FIT\*, AIT\* and EIT\*, the current state of the art in the "informed trees" line, so it is a clean window onto where that line is in 2025.

What you get from it: a concrete trick (grafting) for a very specific, common failure in bidirectional search, plus a tour of the modern informed-planning toolbox (informed sets, GuILD subsets, lazy reverse search) explained by how G3T\* uses each piece. Even if you never run G3T\*, the paper is a good map of the AIT\*/EIT\*/FIT\* world.

## Before you read

- **Sampling-based planning.** Instead of discretizing the whole space, these planners scatter random sample states in the free space and connect nearby ones into a graph or tree, then search that graph for a path. RRT and PRM are the originals. They scale to high dimensions where grid search cannot.
- **RRT\* and asymptotic optimality.** RRT\* keeps improving the path as it runs, and in the limit of infinite samples it converges to the optimal path. "Anytime" means you can stop at any moment and take the best path so far. "Asymptotically optimal" means it gets to the true optimum eventually.
- **Informed set.** Once you have a path of cost c, the optimal path can only lie inside an ellipse (in n-D, a prolate hyperellipsoid) with the start and goal as foci and c as the long diameter. Sampling only inside that ellipse, the **informed set**, wastes no samples on regions that cannot help. Informed RRT\* introduced this.
- **Bidirectional and lazy-reverse search.** Growing one tree from the start and one from the goal and meeting in the middle is usually faster than one tree. Modern planners (AIT\*, EIT\*, FIT\*) make the reverse tree **lazy**: it skips expensive collision checks and only estimates a heuristic "cost-to-go", used to guide the forward tree. The forward tree does the real collision checking. The reverse tree is a cheap scout.
- **Lebesgue measure.** Just the geometric volume of a region (area in 2D, volume in 3D, hypervolume in n-D). The paper uses it to compare how big two candidate sampling regions are, and prefers the smaller one.

## The problem

Bidirectional search is fast until the two trees try to shake hands. The handshake is an edge from a forward-tree node v_s to a reverse-tree node v_t. The reverse tree was built lazily, without full collision checks, so that edge might actually cross an obstacle. When the forward search finally does the real check and the edge fails, what happens next is the bottleneck.

| Approach | How it handles a failed connecting edge | Where it fails |
|---|---|---|
| Classic asymmetric bidirectional (AIT\*, EIT\*, FIT\*) | Increase the lazy-check resolution and **restart the reverse search** from the goal | The rebuilt reverse tree can have a different shape, and keeps trying to reach the same v_s; repeated restarts make narrow-passage planning slow |
| Greedy informed set / GuILD subsets | Shrink the sampling region to speed up optimization | Not asymptotically optimal on their own; GuILD needs a hand-tuned "beacon" point and can get stuck in a local optimum |

So there are two separate weaknesses. One is structural: a single bad edge throws away a whole tree. The other is about optimization quality: the tricks that make convergence fast can cost you the guarantee of reaching the true optimum. G3T\* proposes one fix for each, plus a third that stitches them together safely.

![Figure 1. The grafting idea, in three panels. Left: the lazy reverse tree (green) grows from the goal without full collision checks. Middle: the forward tree (orange) grows from the start; where it tries to connect, one candidate shared node is an invalid common neighbor (blue, its detour still hits an obstacle) and another is a valid common neighbor (yellow, its detour clears the obstacle). Right: the grafted forward tree threads through the valid neighbors to the solution path (red) without rebuilding the reverse tree. (From the paper.)](fig1.jpg)

## Key idea

Three moves, each fixing one weakness above.

1. **Grafting.** When the connecting edge (v_s, v_t) fails, do not restart. Look at the samples that are neighbors of *both* v_s and v_t (their "common neighbors"). Each such node v′ offers a two-edge detour v_s → v′ → v_t. Pick the best valid one and splice it in. The search continues.
2. **Greedy GuILD subsets.** After a path exists, shrink the region you sample in. Pick one node on the path (the **beacon**) that splits the problem into two smaller ellipses whose combined volume is smallest, and sample mostly inside those.
3. **Historical distributed sampling.** Shrinking the region speeds things up but can trap you in a local optimum. So split each batch of samples between the small greedy region and the full informed set, and shift the balance based on how much recent batches actually improved the path. This restores the guarantee of reaching the optimum.

**An analogy.** You and a friend each dig a tunnel toward each other. You meet, but there is a boulder exactly on the planned junction. The old way: your friend fills in their whole tunnel and starts over from their end. The grafting way: you both already have side branches a few metres back; you connect through a pair of those branches that happen to miss the boulder, and keep going. The second idea is then about where to dig next (concentrate near the current route, but keep some digging elsewhere so you do not miss a shorter tunnel).

| | Classic asymmetric bidirectional | G3T\* |
|---|---|---|
| Failed connecting edge | Restart the reverse tree | Graft a detour through a shared neighbor |
| Sampling region after first path | Informed set | Mostly the smaller greedy GuILD subsets |
| Optimality when shrinking the region | GuILD alone: not guaranteed | Restored by the historical sampling schedule |

## How it works

```flow
1. Sample | historicalSampling() draws a batch; uniform over free space until the first path exists.
2. Build the RGG | getRadius() sets the connection radius r(m); nearby samples form the graph.
3. Lazy reverse search | grow a cheap reverse tree from the goal, heuristic only, no full checks.
4. Forward search | grow the real, collision-checked forward tree toward the reverse tree.
5. On a bad edge, graft | find a common neighbor of the edge's endpoints, splice a valid detour; else update the lazy reverse search.
6. Greedy GuILD subsets | once a path exists, pick a beacon and shrink the sampling region to two small ellipses.
7. Historical sampling | split each batch between the greedy region and the full informed set, by recent cost improvement, for optimality.
```

The outer loop is Algorithm 1 in the paper: sample, set the radius, run the lazy reverse search, then run forward search that either adds valid edges or grafts around bad ones, and prune. Steps 5-7 are the three contributions.

![Figure 2. The GuILD idea. The outer yellow ellipse is the informed set (everything that could beat the current path). A beacon point (green) is chosen on the solution path (orange), splitting the problem into a front ellipse X_G2f (start to beacon) and a back ellipse X_G2b (beacon to goal). The greedy points (yellow, v_f and v_b) set the size of those two smaller ellipses, which together are much smaller than the informed set, so samples concentrate where they help. The gray block is an obstacle X_obs. (From the paper.)](fig2.jpg)

### Step 1-2: Sample and build the random geometric graph

Samples in the free space are connected to every other sample within a radius r(m), forming a random geometric graph (RGG). The radius shrinks as the sample count m grows, keeping the graph connected but not needlessly dense:

```
r(m) = γ · ( log m / m )^(1/n)
```

m is the number of samples, n the dimension, and γ a constant tied to the volume of the region to be covered. The key property: more samples → smaller radius → a finer graph. The neighborhood of a node v is every sample within r(m):

```
N(v) = { v′ in X_sample : ‖v − v′‖₂ ≤ r(m) }
```

This neighborhood is what makes grafting possible, as the next step uses it.

### Step 3-4: Lazy reverse, real forward

The reverse tree grows from the goal using only heuristic estimates and cheap "lazy" checks, so it is fast but may contain edges that secretly cross obstacles. It exists to give the forward tree a good cost-to-go estimate. The forward tree grows from the start and does the full, expensive collision checks, so its edges are trustworthy. This asymmetric split (cheap scout, careful builder) is inherited from FIT\*/EIT\*; G3T\* changes only what happens when the two meet at a bad edge.

### Step 5: Grafting, the main contribution

This is the heart of the paper (Algorithm 2). The forward tree reaches a node v_s and wants to connect to reverse-tree node v_t through edge E(v_s, v_t), but the full collision check says that edge hits an obstacle.

A **common neighbor** is a sample v′ that lies within radius r of *both* v_s and v_t:

```
Q_comNeigh(v_s, v_t) = { v′ in X_sample : v′ in N(v_s) ∩ N(v_t) }
```

Each such v′ offers an **edge-pair**: the two edges (v_s, v′) and (v′, v_t). Together they form a detour from v_s to v_t that goes *around* the point where the direct edge failed. The planner gathers all edge-pairs and sorts them by a two-part key:

```
key(v′) = ( c(v_s, v′) + c(v′, v_t) ,          ← total cost of the detour
            e(v_s, v′) + e(v′, v_t) )           ← effort to validate it
```

c is the edge cost (path length), e is the heuristic effort (roughly, how expensive the collision check will be). The pairs are ordered first by cost, then by effort, so the cheapest short detour that is also cheap to verify comes first. The best pair is:

```
b_EP = argmin over edge-pairs of key(v′)
```

The planner takes the top candidate, runs a cheap **lazy check** first, and only if that passes does it run the expensive **full check** (Algorithm 2, lines 8-10). If the pair is valid, v′ is inserted into the forward tree and the search continues; no reverse-tree restart. If no common neighbor yields a valid pair, only then does it fall back to updating the lazy reverse search.

A concrete trace. Toy numbers for illustration, not from the paper. The direct edge (v_s, v_t) has length 1.0 but crosses a wall. Three common neighbors exist:

| Detour via | c(v_s,v′) + c(v′,v_t) | Valid? | Picked? |
|---|---|---|---|
| v′₁ (just above the wall) | 1.15 | yes | yes, lowest valid cost |
| v′₂ (far around) | 1.9 | yes | no, longer |
| v′₃ (below the wall) | 1.2 | no (still clips the wall) | no |

The planner sorts by cost, tries v′₁ first, its lazy and full checks pass, and it splices v_s → v′₁ → v_t. The direct edge was length 1.0; the detour is 1.15, a small price to avoid rebuilding the reverse tree.

### Step 6: Greedy GuILD subsets

Once there is a path of cost c(ξ), the informed set (the ellipse that could contain a better path) is defined, but it can still be huge if the first path was long. GuILD shrinks it. Pick one node on the path, the **beacon** v_beacon, and split the path into a front part (start → beacon) and a back part (beacon → goal). Each part gets its own small ellipse. The beacon is chosen to make the *sum of the two ellipse volumes* as small as possible (Algorithm 3):

```
v_beacon = argmin over nodes v on the path of [ λ(X_GuILDf) + λ(X_GuILDb) ]
```

λ is the Lebesgue measure (volume). In words: of all the points on the current path, pick the one that, used as a waypoint, carves the search space into the two smallest ellipses. The paper then goes one step further ("greedy"): inside each half it finds the vertex that *maximizes* a start-to-vertex-to-beacon distance, and uses that to size the final greedy ellipses X_G2f and X_G2b. These greedy subsets are smaller than the plain informed set, so samples land where they most improve the path.

Why bother? The informed set's volume depends on the current cost; a bad first path gives an ellipse "comparable to or larger than the full state space", which barely focuses the search at all. Splitting into two smaller ellipses is what makes informed sampling actually pay off in cluttered scenes.

### Step 7: Historical distributed sampling

Sampling only in the greedy subsets is fast but risky: a shorter path might live *outside* those small ellipses, and you would never sample there, so you could get stuck in a local optimum. The fix (Algorithm 4) is to split each batch between the greedy region X_G2 and the rest of the informed set, and to decide the split from how much the path is still improving.

Two ratios drive it. The **current cost improvement** compares the newest path to the previous one:

```
Υ_CCI = ( c(ξ_prev) − c(ξ_curr) ) / c(ξ_prev)
```

The **historical cost improvement** is the average of all the CCI values seen so far:

```
Υ_HCI = (1 / N_imp) · Σ Υ_CCI,i          over the N_imp improvements so far
```

The logic:

- No path yet → sample uniformly over the whole free space.
- First path found → sample inside the greedy region X_G2 to converge fast.
- Afterwards, each time the path improves, compare Υ_CCI with Υ_HCI.
  - **Marginal improvement (Υ_CCI < Υ_HCI):** the greedy region is drying up. Raise a "level" and pour *more* of the batch into the greedy region (up to a threshold θ_thold = 3), squeezing out the last gains.
  - **Substantial improvement (Υ_CCI ≥ Υ_HCI):** things are still improving; reset the level and put the leftover batch M − M_XG2 into the wider informed set, so a better far-away path can still be found.

Because the historical average Υ_HCI drifts toward zero as improvements pile up, the condition Υ_CCI ≥ Υ_HCI eventually triggers, forcing samples back into the full informed set. That is what restores asymptotic optimality: the planner can never permanently ignore the rest of the space.

![Figure 3. The G3T\* control loop. Path search with grafting (top left) feeds the current path ξ_curr to the greedy GuILD beacon selector, which builds the greedy region X_G2. Each improvement updates the cost-improvement ratio (CCI, bottom left) and its historical average (HCI). The "cost improvement analysis" (right) decides: a marginal gain (Υ_CCI < Υ_HCI) pushes more samples into X_G2 and raises the level; a substantial gain (Υ_CCI ≥ Υ_HCI) resets the level and samples the wider informed set X_f. (From the paper.)](fig3.jpg)

### Guarantees

Because uniform sampling is always mixed back in, every part of the space is eventually explored, so if a path exists G3T\* finds it (probabilistic completeness), and in the limit of infinite samples it reaches the optimal cost (asymptotic optimality). The paper states both and ties them to the historical sampling schedule.

## Worked example

**A real task from the paper.** The kitchen-pepper problem on the DARKO 8-DoF mobile manipulator (Figure 4). The arm must pull a pepper box from the narrow bottom shelf of a kitchen model and bring it up to the cooking area, a confined pull-out-and-reach move in a cluttered 8-dimensional configuration space.

![Figure 4. Left: the real DARKO arm at the start configuration (reaching into the low shelf) and the goal configuration (up at the cooking area), with a 1.0 s planning-time budget. Middle: solution-cost box plots over 30 runs for EIT\*, FIT\* and G3T\*; each dot is a run, the box is the spread, and lower is better. Right: success rate bars. G3T\* has the lowest median cost and the tallest success bar. (From the paper.)](fig4.jpg)

Trace one planning call:

| Stage | What happens |
|---|---|
| Start | The arm's joint configuration deep in the low shelf; goal is the cooking-area configuration. |
| First samples | Uniform over the 8-D free space until any path from shelf to cooking area is found. |
| Connect attempt | A forward-tree config tries to join a reverse-tree config; the straight joint-space edge collides with the shelf frame. |
| Graft | A common-neighbor config that clears the frame gives a valid detour; spliced in, no restart. |
| Shrink | With a first path in hand, a beacon near the shelf lip splits the problem; samples concentrate in the two tight ellipses around the pull-out move. |
| Refine | Each improvement is scored; while gains stay large, some samples still go to the full informed set, so the arm's path keeps shortening. |
| Result | Within 1.0 s, a valid, short path. Over 30 runs: G3T\* 80% success, median cost 17.94. |

The numbers for all three planners, over 30 runs with a 1.0 s budget:

| Planner | Success rate | Median solution cost |
|---|---|---|
| EIT\* | 33.33% | 20.79 |
| FIT\* | 70% | 22.69 |
| **G3T\*** | **80%** | **17.94** |

G3T\* both succeeds more often and, when it succeeds, finds a shorter path. The grafting is what lifts success in this narrow pull-out, and the greedy subsets are what lower the cost.

## Results

**Setup.** Benchmarked in OMPL with the Planner-Arena / PDT tooling against RRT-Connect, Informed RRT\*, BIT\*, AIT\*, EIT\* and FIT\*. Two 2D-style obstacle layouts, scaled up to higher dimensions: **Dividing Wall-gaps (DW)**, corridors of walls with small gaps (a multi-narrow-passage test), and **Random Rectangles (RR)**, randomly placed axis-aligned boxes. Each tested in R², R⁴ and R⁸, 100 runs each, measuring success rate, median initial-solution time, and median path cost. Shared settings: RGG constant η = 1.001, rewire factor 1.2, goal bias 5% for RRT-based planners, max edge lengths 0.5 / 1.25 / 3.0 for R² / R⁴ / R⁸, level-up threshold θ_thold = 3. The headline comparison is against FIT\*, the previous best in this family.

![Figure 5. The two benchmark layouts, drawn in 2D. (a) Dividing Wall-gaps: vertical walls with narrow gaps the path must thread, start at (0.1, 0.5) and goal at (0.9, 0.5) in a unit square. (b) Random Rectangles: arbitrarily placed boxes between start and goal. Both were run in ten variations and scaled from R² to R⁸. (From the paper.)](fig5.jpg)

**Median initial time and cost, G3T\* vs FIT\*** (Table I; t in seconds, c in path-length units, 100 runs; "init ⇑" is the reduction in median initial time)

| Scenario | FIT\* t_init | FIT\* c_init | FIT\* c_final | G3T\* t_init | G3T\* c_init | G3T\* c_final | init ⇑ |
|---|---|---|---|---|---|---|---|
| DW − R² | 0.0193 | 1.3932 | 1.1244 | 0.0157 | 1.1541 | 1.0670 | 18.65% |
| DW − R⁴ | 0.0280 | 2.1506 | 1.5960 | 0.0190 | 1.8604 | 1.2844 | 32.14% |
| DW − R⁸ | 0.0374 | 3.4391 | 2.5419 | 0.0250 | 3.0613 | 2.1880 | 33.15% |
| RR − R² | 0.0398 | 0.8950 | 0.8401 | 0.0319 | 0.8822 | 0.8191 | 19.85% |
| RR − R⁴ | 0.0923 | 1.9647 | 1.6257 | 0.0721 | 2.0197 | 1.5579 | 21.88% |
| RR − R⁸ | 0.1471 | 3.4760 | 2.3011 | 0.1104 | 3.3030 | 2.2335 | 24.95% |

How to read these numbers:

- **The win is speed to the first path.** Across all six scenarios G3T\* reaches an initial solution faster, by 18.65% (DW-R²) up to 33.15% (DW-R⁸). The gain grows with dimension and with how narrow the passages are (DW beats RR), which is exactly where restarting the reverse tree hurt most, so it points at grafting as the cause.
- **Final cost is also lower, in every row.** G3T\*'s converged cost (c_final) is below FIT\*'s in all six, e.g. 1.2844 vs 1.5960 in DW-R⁴. The greedy GuILD subsets are the likely reason.
- **One honest wrinkle: a worse initial cost sometimes.** In RR-R⁴, G3T\*'s *initial* cost is 2.0197, higher than FIT\*'s 1.9647, and in RR-R⁸ the two are close. G3T\* gets a path sooner but not always a shorter first path; it then optimizes down to a lower final cost. The grafted detour is a small-cost compromise taken to avoid a restart (as in the Step 5 trace), consistent with this.
- **Success and cost over time (Figure 6).** The paper's cost-vs-time plots show G3T\* reaching high success rates earliest and settling at the lowest median cost within the allotted MaxTime (0.06 s for DW-R² up to 1.0 s for RR-R⁸). The gap over RRT-Connect, Informed RRT\* and BIT\* is large; the gap over AIT\*/EIT\*/FIT\* is the meaningful one, and G3T\* leads it.
- **Real-world (Table, above).** On the DARKO arm G3T\* beats both baselines on success (80% vs 70% and 33%) and on median cost (17.94 vs 22.69 and 20.79) at a 1.0 s budget.

## Limitations

- **Mostly geometric benchmarks.** DW and RR are abstract obstacle fields scaled from 2D; only the kitchen-pepper task is a real robot, and that is one task, one arm, 30 runs.
- **The improvements are incremental.** The gains over FIT\* are tens of percent in time and fractions in cost, not an order of magnitude. This is a refinement of the informed-trees line, not a new paradigm.
- **Grafting can raise the initial cost.** The detour is longer than the failed direct edge, which shows up as a worse initial cost in some scenarios (RR-R⁴). The paper does not quantify how often grafting fires or its average cost penalty.
- **No kinodynamic or nonholonomic constraints.** Everything is path length in a configuration space with straight-line edges. A car's curvature limits (the setting of target-tree parking planners) are not addressed.
- **Hand-set schedule parameters.** The level-up threshold θ_thold = 3 and the batch-split levels are fixed constants; the paper does not study sensitivity to them.
- **Grafting depends on graph density.** A common neighbor only exists if samples are dense enough near the bad edge. In a very sparse graph (early, few samples) grafting may find nothing and fall back to the reverse-search update anyway; the paper does not measure this fall-back rate.
- **Reproducibility of the real task.** Success rates (33%, 70%, 80%) come from 30 runs, so each percentage point is less than a third of a run; the confidence intervals on the real task are wide.

## Questions you might have

**Q. What exactly is a "common neighbor" and why does grafting through one avoid the obstacle?**
It is a sample point within the connection radius of both endpoints of the failed edge. The direct edge v_s → v_t crosses an obstacle; a common neighbor v′ sits off to the side, so the two-edge path v_s → v′ → v_t can go around the obstacle. The planner checks several common neighbors and keeps the cheapest valid detour, so grafting works whenever at least one nearby sample offers a clear way around.

**Q. Why is restarting the reverse tree so expensive that avoiding it is the whole paper?**
Because a restart rebuilds the lazy reverse tree from the goal at a finer check resolution, and the new tree can have a different structure yet still has to reach the same forward node that caused the failure. In a corridor with many narrow gaps this happens repeatedly, so the planner spends its time rebuilding scouts instead of extending the real path. Grafting turns a tree rebuild into a local two-edge splice.

**Q. How is G3T\* different from FIT\*, which it is built on?**
FIT\* already does asymmetric lazy-reverse / full-forward search with adaptive batch sizes. G3T\* keeps all of that and adds three things: grafting instead of reverse-tree restart, greedy GuILD subsets instead of the plain informed set, and the historical sampling schedule to keep optimality. The benchmark gains (up to 33% faster initial time, lower final cost) are what these three add on top of FIT\*.

**Q. Doesn't sampling mostly in the small greedy region break the optimality guarantee?**
It would, on its own, which is why the historical sampling exists. The schedule always keeps feeding some samples to the full informed set, and because the historical improvement average drifts to zero, the planner is eventually forced to sample the wider set whenever the greedy region stops paying off. That mix is what the paper's completeness and optimality statements rest on.

**Q. Where does the speed-up actually come from, grafting or the subsets?**
The paper's own split suggests grafting drives the faster *initial* time (the gain is largest exactly where restarts hurt, in narrow DW passages and high dimensions), while the greedy subsets drive the lower *final* cost. They do not run an ablation isolating each, so this reading comes from which metric moves in which scenario, not from a controlled test.

**Q. Could this help a nonholonomic parking planner like a target-tree RRT\*?**
The grafting idea is about graph connectivity, not vehicle dynamics, so in principle yes, but the detour edges here are straight lines. For a car you would need the two edges of the detour to be drivable (continuous-curvature) arcs, and the "common neighbor" test would have to respect the car's reachable set. That adaptation is not in the paper and is a real piece of work.

## Practical lens

**Where it fits a parking stack.** This is the same planner family as target-tree parking planners, Informed RRT\* and narrow-space parking planners, aimed at the same bottleneck: getting a first feasible path quickly in tight spaces, then optimizing it. The grafting trick targets the exact moment a bidirectional parking planner struggles, when the path from the entry sweep and the path from the final slot pose fail to connect because the joining maneuver clips a neighboring car or pillar. The greedy GuILD subsets map naturally onto structured parking geometry, where a good beacon is obvious (the turning point between the forward approach and the reverse back-in).

**What would break on a real car.** The edges here are straight lines in a configuration space; a car cannot drive straight lines in (x, y, θ). A grafted detour v_s → v′ → v_t would have to be two continuous-curvature segments the car can actually follow, and checking a common neighbor would mean checking a reachable, collision-free arc, not a segment. The benchmarks are also purely geometric, with perfect state knowledge; a parking planner on a real car runs against AVM/SLAM pose error and moving obstacles, neither of which this paper touches. And the win is a first path tens of percent faster, which matters for parking only if it survives the move to curvature-constrained edges.

**What you could try in a week.** The code is a released OMPL planner, so the cheapest experiment is a drop-in comparison: run G3T\*, FIT\* and a target-tree parking planner on the same OMPL parking scenes (a slot flanked by two cars, a narrow aisle) and measure time-to-first-path and final cost. That tells you whether grafting helps in parking-shaped obstacle fields before investing in a nonholonomic version. If it does, the next step is to prototype grafting inside that planner with continuous-curvature detour arcs.

**Paper opportunity.** The clear gap is kinodynamic grafting: "grafting for nonholonomic bidirectional planning", where the detour through a common neighbor is a pair of drivable arcs. That sits squarely between this paper and TargetTree-RRT\* and is directly useful for AVP. A second opening is grafting under pose uncertainty: when the reverse tree is built on a noisy SLAM map, as in a garage, the "invalid edge" problem is even more common, and a robust version of the common-neighbor test (accepting a detour only if it clears the obstacle under the pose covariance) would connect this planning trick to robust SLAM.

## Key terms

- **Bidirectional search**: growing two trees, one from the start and one from the goal, and joining them.
- **Lazy reverse search**: a reverse tree built with cheap heuristic checks (no full collision checks) to guide the forward tree.
- **Informed set**: the ellipse (hyperellipsoid) with start and goal as foci and the current path cost as the long axis; the only region that can hold a better path.
- **Grafting**: replacing a failed connecting edge with a two-edge detour through a shared neighbor, instead of restarting the reverse tree.
- **Common neighbor**: a sample within the connection radius of both endpoints of a failed edge.
- **GuILD subset**: a smaller sampling region made by splitting the path at a beacon into two ellipses; "greedy" sizes them to be as small as useful.
- **Lebesgue measure**: the geometric volume of a region, used to pick the beacon that minimizes the combined ellipse size.
- **Asymptotic optimality**: converging to the true optimal path cost in the limit of infinite samples.
