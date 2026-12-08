> **TL;DR** An off-road robot's cost map flickers: a cell is an obstacle in one planning cycle and free in the next, so a planner that trusts only the latest map keeps switching between passing left and passing right. This paper keeps the last two or three maps as "hypotheses" and lets a lattice search drive through cells that are free in at least one of them, but charges each route the average of what it would cost if the vanished obstacle were real and the robot had to detour. On 221 recorded planning problems with three maps, the final method (GEGRH) gives paths 18.7% shorter in time than avoiding every obstacle in all three maps, and plans in 0.29 s instead of 0.41 s.

| At a glance | |
|---|---|
| **Task** | Plan a drivable path when successive cost maps disagree about where the obstacles are |
| **Input → output** | The last 2–3 cost maps, start state and goal → one kinodynamically feasible trajectory that is collision-free in the latest map |
| **Core idea** | Expand an edge if it is free in any map, then price each candidate route by averaging its cost over the maps, using a sub-search to find the detour in the maps where it collides |
| **Tested on** | 221 planning problems replayed from a field test of a Clearpath Warthog UGV in an unstructured, off-road environment, with 2 and 3 maps |
| **Headline result** | With 3 maps: path duration 36.47 s vs 44.87 s for the avoid-everything baseline (−18.72%), planning time 0.29 s vs 0.41 s (−29.27%); the latest-map-only planner gets 33.55 s in 0.12 s |
| **Code** | Not stated |

## Why this paper

A car creeps through an indoor garage. In one perception frame a pillar's shadow is classified as an obstacle, in the next frame it is free, then it is back. The planner replans every cycle with the newest map, so the path jumps to the left of the "obstacle", then straight through, then to the right. The steering wheel twitches, the tracking controller never settles, and the passengers lose trust.

The usual fixes sit on one of two extremes. Trust the newest map, and the plan flips with every flicker. Keep every obstacle ever seen, and the free space fills with ghosts until the robot crawls along a huge detour or finds no path at all.

This paper explores the middle ground inside a deterministic graph search, with no probabilities to tune and no model to train. It is a short, honest engineering paper. It walks through three attempts, says clearly why the first two were too slow, and includes a case where its final method loses to the baseline. The idea transfers to any replanning stack that sees flickering occupancy, including a parking planner.

## Before you read

- **Cost map and lethal cells.** The perception system turns sensor data into a 2D grid around the robot. Each cell carries a cost, and cells marked *lethal* are obstacles the robot must not touch. The planner sees the world only through this grid.
- **State lattice and motion primitives.** Instead of searching over grid cells, a lattice planner searches over vehicle states connected by short pre-computed motions the vehicle can really execute (*motion primitives*). KEASL, the Kinodynamic Efficiently Adaptive State Lattice from the same lab, is such a planner. "Kinodynamic" means it also respects velocity constraints, and its edge cost is travel time.
- **A\* in four terms.** Each node has a g-cost (here, the time to reach it from the start), a heuristic h (an estimate of the remaining time to the goal), and f = g + h. The OPEN list holds nodes waiting to be expanded, and the search always expands the one with the lowest f. The CLOSED list holds nodes already expanded. Each node stores a *backpointer* to its parent, so the path can be read back from the goal.
- **ARA\* (Anytime Repairing A\*).** A\* with the heuristic multiplied by an inflation factor greater than 1. That makes the search greedy: it reaches the goal quickly with a path that may be suboptimal. If time remains, the factor is lowered ("deflated") and the search continues to improve the path. Here the factor starts at 2.0 and the time limit is 1 second.
- **Topologically distinct paths.** Passing an obstacle on the left and passing it on the right are two different classes of path: one cannot be smoothly deformed into the other without crossing the obstacle. When two such paths have almost the same cost, a tiny change in the map makes the planner jump from one class to the other. That jump is the oscillation the paper is about.
- **Lazy search.** Postpone an expensive check until you have a candidate solution, then check only that candidate. Two of the paper's variants are lazy about the older maps.

## The problem

The map that reaches the planner is noisy. The paper lists sensor noise, occlusions, state estimation errors and incomplete observations as causes. Its own field maps (Figure 2 below) show cells flipping between lethal and free even close to the robot, where sensing should be most reliable. State estimation error alone makes obstacles appear slightly shifted or rotated from one map to the next.

A deterministic planner gives the same output for the same input. The flip side is that a noisy input gives a noisy output.

![Figure 2. Three successive planning cycles from the field test. Each panel shows the newest cost map in colour (blue at t = 0, red at t = 1, green at t = 2) over faded copies of the earlier ones. The yellow ellipse marks a cluster of obstacles. The magenta path, planned on the newest map only, passes on a different side of the cluster from one cycle to the next. The blue path, from the multi-hypothesis planner, stays on the same side. At t = 0 the two paths coincide because only one map exists. (From the paper.)](fig2.jpg)

| Approach | How it works | Where it fails |
|---|---|---|
| Single hypothesis (SH): plan on the newest map | Standard KEASL with ARA\* | Alternates between topologically distinct paths when the map flickers (magenta path in Figure 2) |
| POMDP or belief-space planning | Keep a probability distribution over world states and compute a policy | Too expensive for long-range kinodynamic planning in the field, needs a model of the uncertainty, and the policy must be updated with each new map |
| Fix it in perception: hysteresis, or a learned model that fills in the map | Keep high-cost cells for a while, or predict the unobserved structure | Removes the symptom upstream, but an over-confident model can itself classify hazards inconsistently |
| Plan separately on several map samples and pick the path with the lowest aggregate cost | One path per sample, then a vote | The paper notes it is optimal relative to only one world, because the maps are not considered together during the search |
| Valid in Every Hypothesis (VEH): avoid every obstacle in every stored map | Collision-check each edge against all maps | Over-conservative. With three maps the free space is so cluttered that the paths get long and the search often runs out of time |

VEH is the paper's baseline, so it is worth seeing what it does. Figure 3 shows one problem with three maps.

![Figure 3. One planning problem with three stored maps (green = newest, with the two older ones faded behind it). The red path is SH: it uses only the green map and goes almost straight. The blue path is VEH: it must avoid every obstacle in all three maps and takes a long loop over the top. (From the paper.)](fig3.jpg)

The gap the paper aims at: a planner that remembers the older maps but treats a disagreement as a **risk with a price**, not as a wall.

## Key idea

Call each stored map a **world hypothesis**. The newest map is the *primary* hypothesis; the one or two before it are *secondary* and *tertiary*. Two rules follow.

1. **The final path must be collision-free in the primary hypothesis.** The newest map still has the last word on what the robot may drive through.
2. **The older hypotheses change the cost, not the feasibility.** If a route is free in the newest map but blocked in an older one, the planner asks: "if the older map turns out to be right, how long is the detour from the point where the two maps start to disagree?" The route is then charged the **average** of its cost in each hypothesis.

A route through the middle of a region that used to be an obstacle has an expensive detour, so its average is high. A route that brushes the edge of that region has a cheap detour, so its average is low. A route through a region that all maps agree on pays nothing extra. The planner therefore drifts toward routes that are either undisputed or cheap to bail out of. Those routes also change less when the next map flickers again.

**An analogy.** Your navigation app keeps toggling a "road closed" sign on your usual shortcut.

| Driver | Rule | Result |
|---|---|---|
| SH | Believes whatever the app shows right now | Turns toward the shortcut, away from it, toward it again |
| VEH | Never uses any road that was ever shown closed | A long, safe trip around town |
| This paper | Takes the shortcut only if (time if open + time if closed and I must turn back) / 2 beats the sure route, and prefers a shortcut with a side street to escape through | Usually a steady route with a cheap plan B |

| | Before (VEH) | This paper (GEGRH) |
|---|---|---|
| An edge may be expanded if | it is free in every map | it is free in at least one map |
| Older obstacles act as | hard walls | a cost: the price of the detour they would force |
| Final path guaranteed free in | all maps | the newest map |
| Extra work | more collision checks | a sub-search (the *Rerouter*) per disagreeing map, plus a graph revision |

## How it works

The paper develops the idea in three iterations: PEH, GEH and GEGRH. The pipeline below is the final one, GEGRH. The two earlier ones are explained inside the steps where they differ, because the reasons they fail explain the final design.

```flow
1. Stack the recent cost maps | The newest map is the primary hypothesis; the one or two before it are secondary and tertiary.
2. Search the lattice optimistically | KEASL with ARA\* expands an edge if it is free in at least one hypothesis; every node keeps one history per hypothesis.
3. Check the candidate in every world | When an edge reaches the goal, test the candidate path against each hypothesis and find the first divergence point.
4. Reroute and average the cost | In each world where the path collides, a sub-search plans from the divergence point to the goal; the goal-edge cost becomes the average.
5. Revise the graph | Collapse the candidate into one edge, delete what grew out of the divergence node, and put the candidate back on OPEN.
6. Finish in the primary world | When the candidate is the cheapest node on OPEN, read the path from its primary-hypothesis history.
```

### Step 1: Stack the recent cost maps

At every planning cycle the planner receives the newest cost map and keeps the previous one or two. The experiments test exactly two settings: two successive maps and three successive maps. With a single map every variant reduces to plain SH planning.

Each map is treated as "an evolving hypothesis about the true state of the environment". A region where the hypotheses disagree is where perception changed its mind. The first node of a path after which the hypotheses no longer agree about that path is called a **divergence point**.

Only lethal-or-free disagreements are handled. The paper leaves non-binary differences, such as ground height or semantics, to future work.

### Step 2: Search the lattice optimistically

The underlying search is unchanged KEASL: motion primitives generate candidate expansions, each expansion is collision-checked and then given velocity constraints, valid ones enter the graph, and ARA\* orders the work by f-cost.

Two things change.

**The expansion rule.** For comparison, the baseline VEH inserts a new node only under this test (Algorithm 1 in the paper):

```
if n′ is valid in every hypothesis:   UpdateCost(n, n′);  OPEN.insert(n′)
```

The three new variants use the opposite test:

```
if n′ is valid in any hypothesis:     UpdateCost(n, n′);  OPEN.insert(n′)
```

In words: VEH searches on the union of the obstacles in all stored maps; the new variants search on their intersection, so nothing that might be free is ruled out early.

**The node history.** In KEASL each node stores a backpointer to its parent and a list of the expansions that lead back to the start. Here the backpointer is kept, but the history is stored **once per hypothesis**. That lets a path run through a cell that is lethal in one map and free in another, while recording for each world where that world stopped agreeing with the path. This bookkeeping is what later makes it possible to find the divergence point and to reconnect a path around a disputed region.

### Step 3: Check the candidate in every world

Here is where the three iterations differ: **when** do the older maps get consulted?

**First attempt, PEH (Per-Edge Hypothesis): at every edge.** Whenever an expansion n → n′ is invalid in some hypothesis, a sub-search called the **Rerouter** immediately plans a way from n to n′ in that hypothesis. The Rerouter is the normal planner run between two given states, and its result is stored as an edge. The cost of n′ becomes the average of the expansions in the different hypotheses. Figure 4 shows the simple case.

![Figure 4. PEH, case 1. The checkerboard is an obstacle that exists only in the secondary hypothesis and fits inside one edge. Solid line: the direct edge from n(0,0) to n(1,0), valid in the primary hypothesis. Dashed arc: the Rerouter's edge around the obstacle in the secondary hypothesis. The cost of n(1,0) is the average of the two. (From the paper.)](fig4.jpg)

The harder case is an obstacle that spans several nodes (Figure 5). In the secondary hypothesis no edge can be built from n(1,3) to n(2,3) or n(3,3), because those nodes lie inside the obstacle. Only when the search expands to n(4,3), on the far side, can the Rerouter look back through the per-hypothesis history, find the last node the secondary world agreed with, n(1,3), and connect n(1,3) to n(4,3) around the obstacle.

![Figure 5. PEH, case 2. The checkerboard obstacle (secondary hypothesis only) covers nodes n(2,3), n(3,3), n(2,2), n(3,2) and the top row. Solid line: the primary-hypothesis trajectory straight from n(0,3) to n(5,3). Dashed line: the secondary-hypothesis trajectory, which leaves at n(1,3), runs along the bottom row and rejoins at n(4,3). (From the paper.)](fig5.jpg)

PEH is the most thorough version. The paper notes that its solutions cost no more than VEH's, assuming an optimal sub-search and unlimited time. But a sub-search for every disputed edge is far too slow, and the paper states that this made PEH impractical for the field experiments.

**Second attempt, GEH (Goal-Edge Hypothesis): only when the goal is reached.** This is the lazy version. The search runs as if only "free in any hypothesis" mattered. When an edge finally expands into the goal, there is a complete candidate path. Only now is that path checked against each hypothesis. GEGRH keeps this timing.

So at the end of Step 3 the planner holds a candidate path and, for each hypothesis in which the candidate collides, the divergence point: the last node before that hypothesis and the candidate part ways.

### Step 4: Reroute and average the cost

For each hypothesis in which the candidate is invalid, the Rerouter plans from the divergence point to the goal inside that hypothesis. Then the cost of the edge that entered the goal is replaced:

```
goal-edge cost  ←  average over hypotheses of ( cost to reach the goal in that hypothesis )
```

In words: the candidate's cost is no longer "time if the newest map is right". It is the mean of "time if the newest map is right" and "time if the older map is right and I must detour from the divergence point". The paper gives no formula beyond the word "average", and all hypotheses are weighted equally.

A two-line numeric example, with our own numbers. From the divergence point the direct way to the goal takes 20 s in the primary map. In the secondary map the Rerouter needs 36 s. The averaged cost is (20 + 36) / 2 = 28 s, so the candidate now looks 8 s worse than before, and any other route that reaches the goal with less than that penalty will beat it.

Figure 6 shows the effect on the grid from Figure 5.

![Figure 6. GEH on the same grid. Solid: the primary-hypothesis path straight through the disputed block. Dashed: the secondary-hypothesis reroute from the divergence node n(1,3) along the bottom row to the goal n(5,3). Dotted: the final trajectory, n(0,3) → n(1,2) → n(2,2) → n(3,2) → n(4,2) → n(5,3), which runs along the lower edge of the block instead of through its centre. (From the paper.)](fig6.jpg)

Why does the dotted path win? Our reading: its own reroute is short, because it travels along the edge of the disputed block and can drop to the bottom row at once. Its averaged cost is therefore lower than that of the straight path, whose reroute is long. The paper describes the outcome in these words: the final trajectory "balances between going through the center of the uncertain area and completely avoiding it", and such paths "may not fully avoid obstacles in non-primary hypotheses".

Rerouting can also be needed in the **primary** hypothesis. An edge may have been expanded because it was free only in an older map. Since the final path must be valid in the newest map, the primary history is then completed by a reroute around the newer obstacle. Case study two in the Results shows what this looks like when it goes badly.

### Step 5: Revise the graph

This step is the difference between GEH and GEGRH.

**What goes wrong in GEH.** After the goal-edge cost is updated, GEH simply puts the goal node back on OPEN and continues. But only that one edge, the last one, now carries the reroute penalty. Every other node near the goal still has its optimistic cost. The search therefore keeps finding slightly different ways into the goal, reroutes each of them, reinserts, and repeats. With the inflated heuristic of ARA\*, nodes near the goal are favoured even more. Figure 7 shows the result on field data.

![Figure 7. GEH on a field problem. Left: primary hypothesis. Right: secondary hypothesis. Black marks are node expansions: they pile up in a dense blob at the goal (top), far from where the maps disagree. Green: GEH's final solution. Red: the primary-hypothesis solution. Magenta (right panel): the secondary-hypothesis reroute. (From the paper.)](fig7.jpg)

The paper concludes that GEH is only likely to work when the divergence points are near the goal or the goal is near the robot.

**The revision.** GEGRH moves the search effort back to where the disagreement is. After the reroute and the cost update, it walks back through the node history, finds the node at the **first** divergence point over all hypotheses, and applies Algorithm 4:

```
n_e = goal-expanded node          n_d = divergence node
n_e.backPointer = n_d.backPointer
n_d.RemoveNodeDescendents(OPEN, CLOSED)
OPEN ← n_e
n_d.MarkInvalid()
```

Line by line, in our words:

- `n_e.backPointer = n_d.backPointer`: the candidate's goal node is attached directly to the parent of the divergence node. The whole stretch from there to the goal becomes one long edge that carries the averaged cost.
- `RemoveNodeDescendents`: every node that was reached through the divergence node is deleted from OPEN and CLOSED. Those nodes all carried optimistic costs that ignored the older map.
- `OPEN ← n_e`: the candidate goes back on the list and competes with everything else.
- `MarkInvalid`: the divergence node itself is not expanded again.

The paper's summary of the effect: the graph "retain[s] prior candidate solutions as independent edges" and focuses "expansions at the divergence points of the hypotheses". Our reading of why: with the optimistic subtree gone, the cheapest nodes left on OPEN are the ones around the divergence point, so that is where alternatives are explored next. Figure 8 shows the difference.

![Figure 8. GEGRH on a field problem, same layout as Figure 7. The black expansions now spread around the middle of the map, where the two hypotheses disagree, and not at the goal. Green: GEGRH's final solution. Red: the primary-hypothesis solution. Magenta (right panel): the secondary-hypothesis reroute. (From the paper.)](fig8.jpg)

### Step 6: Finish in the primary world

The loop of Steps 2–5 continues (Algorithm 5 in the paper):

```
while OPEN is not empty:
    n ← OPEN.pop();  CLOSED ← n
    if n is goal:
        for each hypothesis in which the path is invalid:
            reroute from the divergence point to the goal;  update the goal-edge cost
        perform the graph revision;  continue
    for each n′ in Expand(n):
        if n′ is valid in any hypothesis:  UpdateCost(n, n′);  OPEN.insert(n′)
```

The stopping rule is that of A\*: when the reinserted candidate has the lowest f-cost on OPEN, nothing cheaper remains and the search is complete. Under ARA\* the heuristic is then deflated and the search resumes while time remains within the 1-second limit.

The executed trajectory is read from the node history of the **primary** hypothesis, which is how rule 1 of the Key idea is met. The older maps have shaped which route was chosen. They do not appear in the path itself.

## Worked example

**Part 1. Three routes through a disputed gap.** Toy numbers for illustration, not from the paper. A robot must cross a field of trees. The newest map shows a gap between two trunks. The previous map showed a third trunk in the middle of that gap.

| Route | Time if the newest map is right | Time if the older map is right | Average |
|---|---|---|---|
| A: straight through the middle of the gap | 30 s | 50 s (drive in, find it blocked, long way round from the divergence point) | 40 s |
| B: along the edge of the gap | 33 s | 39 s (a short sidestep) | 36 s |
| C: around the whole cluster | 42 s | 42 s | 42 s |

| Planner | Picks | Why |
|---|---|---|
| SH | A | It sees only the first column |
| VEH | C | A and B touch a cell that was lethal in some map, so they are forbidden |
| GEGRH | B | Lowest average |

Now suppose the next map shows the third trunk again. SH jumps from A to a completely different route. GEGRH is already on B, whose plan B is a 6-second sidestep. That is the mechanism behind the steadier blue path in Figure 2.

**Part 2. Two real problems from the paper.** Both use two hypotheses. The primary map is drawn in blue and the secondary in red.

![Figure 11. Case study one. Cyan: GEGRH. Magenta: VEH. The green ellipse marks a choke point that is open in the primary map (blue) but blocked by an obstacle in the secondary map (red). GEGRH goes through it, almost straight to the goal. VEH may not, and winds through the lower half of the map. (From the paper.)](fig11.jpg)

| Step | What happens in case study one (Figure 11) |
|---|---|
| Search | The optimistic search finds a short path through the choke point, which is free in the primary map. |
| Check | In the secondary map an obstacle sits in the choke point, so the candidate is invalid there. |
| Reroute and average | The Rerouter finds the detour in the secondary map, and the candidate is charged the average. |
| Decision | Even with that penalty the choke-point route is cheaper than the alternatives. In the paper's words, the risk of needing to reroute "is worth exploring because of the potential decrease in path duration". |
| VEH | Cannot expand through the choke point at all and finds a much longer route that no map disputes. |

![Figure 12. Case study two. Cyan: GEGRH. Magenta: VEH. Here VEH wins: it swings wide through open space on the right and reaches the goal directly. GEGRH threads the cluttered left side, and inside the green ellipse it makes a small back-and-forth wiggle. (From the paper.)](fig12.jpg)

| Step | What happens in case study two (Figure 12) |
|---|---|
| Search | GEGRH's optimistic search heads into the cluttered region, where some cells are free in only one of the two maps. |
| Reroute | An obstacle is shifted between the secondary and the primary map. The path found through the secondary map is blocked in the primary, so the Rerouter must "abruptly turn back and find a path around the obstacle" in the primary hypothesis. That is the wiggle in the green ellipse. |
| Time limit | The reroutes use up the 1-second budget. GEGRH only finishes a first, suboptimal solution with the inflated heuristic, and that is what it returns. |
| VEH | Being forbidden from the cluttered area, it is pushed into the open space, which happens to be a direct route. It has time left to deflate the heuristic and improve. |

## Results

**Setup.** A Clearpath Robotics Warthog UGV was driven in an unstructured, off-road environment while its perception system built cost maps online. Those maps, with the recorded start and goal states, became 221 planning problems. Each problem was then solved with SH, VEH and GEGRH, once with two successive maps and once with three. All runs use ARA\* with an initial inflation factor of 2.0 and a 1-second limit. PEH and GEH are not in the tables: the paper says PEH was too slow for field use and GEH was superseded by GEGRH.

**Metrics.** *Planning time* is how long the search ran. *Path duration* is the travel time of the returned trajectory, which is also the cost the search minimises. Values are means with a 95% confidence interval.

**Two hypotheses**

| | SH | VEH | GEGRH |
|---|---|---|---|
| Planning time (s) | 0.12 ± 0.01 | 0.26 ± 0.03 | 0.22 ± 0.02 |
| Path duration (s) | 33.55 ± 1.70 | 38.56 ± 2.06 | 36.00 ± 1.87 |

**Three hypotheses**

| | SH | VEH | GEGRH |
|---|---|---|---|
| Planning time (s) | 0.12 ± 0.01 | 0.41 ± 0.04 | 0.29 ± 0.03 |
| Path duration (s) | 33.55 ± 1.70 | 44.87 ± 2.91 | 36.47 ± 1.98 |

**GEGRH relative to VEH** (as stated in the paper)

| | Two hypotheses | Three hypotheses |
|---|---|---|
| Planning time | −15.4% (0.04 s) | −29.27% (0.12 s) |
| Path duration | −6.64% (2.6 s) | −18.72% (8.4 s) |

![Figure 10. Box plots over the 221 problems. Left: path duration. Right: planning time. Dark boxes are GEGRH, light boxes VEH, red lines are medians, boxes span the 25th to 75th percentile. With one map both are identical (plain SH). The gap opens at two maps and widens at three, where VEH's planning-time whisker reaches the 1-second limit. (From the paper.)](fig10.jpg)

How to read these numbers:

- **The comparison that matters is GEGRH against VEH**, because both look at the same maps. GEGRH is better on both metrics, and the advantage grows from two maps to three.
- **VEH degrades quickly with more maps.** From two to three hypotheses its mean path duration rises from 38.56 s to 44.87 s and its planning time from 0.26 s to 0.41 s. GEGRH barely moves: 36.00 s to 36.47 s. The paper's explanation is that VEH "must plan through the sum of all environment maps", which gets harder to navigate with each added world.
- **Why GEGRH is faster despite its sub-searches.** The paper says this is "likely" because allowing the search through disputed areas lets it reach the goal sooner. Figure 10 adds that VEH's planning times extend all the way to one second, meaning many VEH runs used the entire budget.
- **Against SH, GEGRH costs something.** Its paths are 2.45 s longer with two maps and 2.92 s longer with three (about 7% and 9%, our arithmetic). The paper reads the longer paths as "more conservative trajectory generation". Planning time rises from 0.12 s to 0.22 s and 0.29 s. The abstract calls this "a small increase"; in relative terms it is roughly double (our arithmetic).
- **With two maps the margins are thin.** The 95% intervals of GEGRH and VEH overlap for both metrics (path duration 36.00 ± 1.87 against 38.56 ± 2.06). With three maps they do not. A paired comparison over the same 221 problems would be sharper, and the paper does not report one.
- **Medians agree with the means.** Read off Figure 10, the median path duration with three maps is about 40 s for GEGRH and about 45 s for VEH, and the median planning time about 0.25 s against about 0.32 s.
- **GEGRH is not always better.** Case study two is a problem where VEH returns the shorter path.

## Limitations

- **The motivating problem is not measured.** The paper is motivated by oscillating plans, but no metric counts how often successive plans switch sides or how far they differ. The only evidence is the qualitative Figure 2. The authors themselves write that the approach "does not completely eliminate this behavior".
- **Offline replay only.** The 221 problems are replanned on recorded maps. The robot never drove GEGRH's plans, so there is no closed-loop result and no data on whether the "more conservative" paths were actually safer.
- **Safety is with respect to the newest map only.** The final path may pass through cells that an older map marked lethal. If the older map was right, the robot depends on perception correcting itself before it gets there.
- **Equal weights.** Every hypothesis counts the same, whether it is one cycle old or three, confident or not. The authors list weighting by hypothesis certainty and other cost functions as future work.
- **Binary disagreement only**, and only two or three maps. What happens with more is left open.
- **The time limit bites.** Sub-searches are expensive in clutter. Case study two shows GEGRH returning a wiggly, suboptimal path because it ran out of its one second.
- **No numbers for PEH or GEH.** The claim that they cannot plan in under one second is stated without data.
- **Missing details.** The paper does not give the map size or resolution, the lattice and primitive set, the planning distance, the computer, or how the averaged cost is computed exactly. Reimplementing Step 4 and Step 5 requires some guessing.
- **Old maps can be wrong for a good reason.** If something really moved away, the older map is simply outdated, and the method still charges for it (our observation; the paper's environment is static).

## Questions you might have

**Q. Why not just smooth the map over time in perception?**
The paper mentions hysteresis, where the highest-cost cells are removed from the map only after a certain time, as one perception-level approach. That makes the map stable, but every remembered obstacle is again a wall, which is the VEH end of the spectrum. The paper's stated distinction is between "modeling uncertain regions as hazards and assigning them costs that reflect the potential risk of incorrect assumptions". Our reading of the practical difference: the price of a disputed cell here depends on geometry. A disputed cell with an easy way around is cheap, and one inside a choke point is expensive. A per-cell filter cannot express that.

**Q. How is this different from a POMDP or belief-space planner?**
There is no probability model, no belief update and no policy. The uncertainty is represented by two or three concrete maps, and the output is one ordinary path from a deterministic graph search. The paper argues that POMDP methods are too costly for long-range kinodynamic planning in the field and need predictions of the world's uncertainty. The price of the simpler approach is the crude equal-weight average.

**Q. Does it actually stop the oscillation?**
It reduces it in the example of Figure 2, and the mechanism is plausible: routes with cheap detours are preferred, and those change less when a cell flips. But the paper reports no oscillation statistics, and it says the behaviour is not completely eliminated.

**Q. Why not always use VEH, since it is the safest?**
Because its cost grows fast. With three maps VEH's paths are 23% longer in time than GEGRH's (44.87 s against 36.47 s, our arithmetic) and its search hits the time limit in many runs. In dense clutter the union of several noisy maps can close gaps that really are open, as at the choke point of Figure 11.

**Q. What happens if the older map was right and the obstacle is real?**
The robot starts along a path that is free in the newest map. When perception shows the obstacle again, the planner replans, and the detour it now needs is roughly the one the Rerouter already priced in. The method does not prevent that situation. It only prefers routes where the detour is cheap.

**Q. What would I need to implement this?**
An A\*-style planner with backpointers; a node history that can be stored separately per map; the ability to call the same planner between two arbitrary states (the Rerouter); the last two or three cost maps in a common frame; and the five-line revision of Algorithm 4. Nothing is learned and the paper mentions no tuning parameters beyond those of ARA\*.

## Practical lens

**Where it fits a parking stack.** This sits at the interface between perception and the path planner, and it addresses a problem any replanning stack can have: occupancy that flickers between replanning cycles. In a garage the sources could be AVM distortion at the image edge, thin structures such as pillars and wheel stoppers, and localization jitter that shifts the whole map by a few centimetres. The paper itself names state estimation error as a cause of obstacles appearing "slightly shifted or rotated", which ties planning quality directly to SLAM quality. Most parking planners are sampling-based, not lattice-based, but the two rules carry over: collision-check the final path against the newest map, and let older maps add cost instead of removing edges.

**What would break on a real car.**

- **The Rerouter in a narrow lot.** A sub-search between two states is cheap in an open forest. In a parking aisle with a nonholonomic car it may itself need a multi-point turn, and several of them per planning cycle would not fit a real-time budget. Case study two already shows the budget running out off-road.
- **Dynamic objects.** A car that drove away is not a perception flicker. Averaging with the old map would make the planner avoid an empty slot for two more cycles. The hypotheses would have to be restricted to static structure.
- **Centimetre-level shifts.** If the whole map shifts by 5 cm, nearly every obstacle boundary becomes a "disagreement". In an aisle with 30 cm of clearance that could flag most edges as divergent.
- **No guarantee in old maps.** For a pedestrian detected once and then missed, "priced as a detour" is not acceptable. Some classes of obstacle should stay hard constraints, as in VEH.

**What you could try in a week.** Replay logged occupancy grids from a garage run through a sampling-based parking planner in three modes: newest map only, union of the last three maps (VEH needs no new code beyond stacking the maps), and a crude version of the cost idea in which cells that were occupied in an older map but are free now get a soft penalty. Then measure what this paper does not: how often successive plans switch homotopy class, and the distance between successive paths. That gives a number for the oscillation problem on real data.

**Paper opportunity.** Two gaps are open. One is the missing metric: a plan-consistency benchmark over replayed maps with a clear definition of an oscillation. The other is the weighting, which the authors name as future work. Learned-sampling parking planners such as LA3T\* (T-ASE 2025) already adapt their sampling ratio to the network's confidence, and the same principle fits here: weight each hypothesis by perception confidence or by the localization covariance at the time the map was built, so that a map built under poor localization counts less. "Confidence-weighted multi-hypothesis planning for parking under SLAM uncertainty" would connect planning and SLAM.

## Key terms

- **World hypothesis**: one stored cost map; the newest is the primary hypothesis, earlier ones are secondary and tertiary.
- **Divergence point**: the first node along a path after which the hypotheses disagree about whether the path is free.
- **SH (Single Hypothesis)**: ordinary planning on the newest map only.
- **VEH (Valid in Every Hypothesis)**: an edge is allowed only if it is collision-free in all stored maps; the conservative baseline.
- **Rerouter**: a sub-search that plans between two given states inside one hypothesis and returns the result as an edge.
- **PEH / GEH**: the first two iterations, rerouting at every disputed edge and rerouting only when the goal is reached.
- **GEGRH (Goal-Edge Graph Revision Hypothesis)**: GEH plus a graph revision that collapses the candidate into one edge and refocuses the search at the divergence point.
- **KEASL**: Kinodynamic Efficiently Adaptive State Lattice, the lattice search space all the methods are built on.
