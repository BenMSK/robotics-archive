> **TL;DR** Karaman and Frazzoli prove that RRT and the usual PRM variants settle on a path worse than the best one, however long they run. They then give PRM\*, RRG and RRT\*, which do converge to the optimum: connect each new sample to the neighbors inside a ball whose radius shrinks like (log n / n)^(1/d), pick the cheapest parent, and rewire the neighbors through the new node. On the paper's obstacle map the same 20,000 samples give a path cost of 21.02 with RRT and 14.51 with RRT\*.

> **Why it is a classic:** It defined asymptotic optimality for sampling-based planning and gave the connection-radius law that later planners (Informed RRT\*, FMT\*, BIT\*, and parking planners such as TargetTree-RRT\*) still inherit.

| At a glance | |
|---|---|
| **Task** | Path planning whose answer keeps improving: find a collision-free path whose cost converges to the optimal cost as samples are added |
| **Input → output** | A collision checker, a start point, a goal region, a cost function and n random samples → a tree (RRT\*) or graph (PRM\*, RRG) that contains the best path found so far |
| **Core idea** | Give every new sample about log n neighbors (a ball of radius γ·(log n / n)^(1/d)), let it choose the cheapest parent, and rewire the neighbors through it |
| **Tested on** | Simulations only: a 2-D square with and without obstacles (500 runs × 20,000 iterations), a map with cheap and expensive regions, and 5-D and 10-D spaces |
| **Headline result** | Same 20,000 samples: cost 21.02 (RRT) vs 14.51 (RRT\*). Without obstacles RRT levels off near √2 × the optimum; RRT\* converges to it |
| **Code** | The paper says an open-source library by the authors is available at ares.lids.mit.edu/software |

## Why this paper

Picture a car at the entrance of a parking aisle. The planner finds a first path in a few milliseconds, but the path swings wide around a pillar. There are 200 ms left before the car must move. Will the path get better if the planner keeps sampling?

With RRT the answer is no; with RRT\* it is yes. This paper proves both, and the two algorithms differ by about ten lines of pseudocode.

Most sampling-based parking planners are an RRT\* with something changed. The guarantees rest on specific assumptions: straight-line edges, a Euclidean ball of a specific radius, a sampling density that is never zero. Each such change keeps some of these and breaks others, and this post shows which.

The paper is 76 pages, and most of that is proof. This post follows the proofs far enough to answer the two questions a planning researcher actually needs: **why does RRT freeze**, and **why is the radius exactly (log n / n)^(1/d)** and not something simpler.

## Before you read

- **PRM and RRT.** Both draw random points and ask a collision checker whether a point, or the segment between two points, is free. Neither ever builds an explicit model of the obstacles. PRM builds a whole roadmap first and answers many queries with it. RRT grows one tree from the start, for one query.
- **One RRT step.** Draw a random point `x_rand`. Find the nearest tree node. Move from it toward `x_rand` by at most a step length η to get `x_new` (**steering**). If the segment is free, add `x_new` with the nearest node as its parent. The parent never changes afterwards.
- **Cost-to-come.** The cost of a node is the length of the path from the root to it *through the tree*, which can be much longer than the straight-line distance.
- **Two kinds of guarantee.** **Probabilistic completeness**: if a solution exists, the probability of finding one goes to 1 as the number of samples n grows. **Asymptotic optimality**: the cost of the best solution found converges to the optimal cost c\* with probability one. PRM and RRT were known to have the first. Nobody had checked the second.
- **"With probability one" (almost surely).** The statement is about a whole infinite run, not about an average. "RRT\* converges with probability one" means: apart from a set of runs that has zero probability, *every single run* ends up at c\*. The paper also shows there is no middle ground (Lemma 25): an algorithm either converges in almost all runs or in almost none.
- **Random geometric graphs.** Scatter n points uniformly and join every pair closer than r. Such a graph stays connected when the ball volume ζ_d · r^d is larger than log(n)/n and falls apart when it is smaller (ζ_d is the volume of the unit ball in d dimensions; ζ_2 = π). At that threshold each point has on the order of log n neighbors. Without obstacles, PRM and RRT build exactly these graphs, which is why the paper can borrow decades of results about them.
- **Two probability tools.** The **union bound**: the chance that at least one of M bad events happens is at most the sum of their chances. The **Borel–Cantelli lemma**: if the chances of a sequence of bad events add up to a finite number, then with probability one only finitely many of them ever happen. Every positive proof in the paper is "bound the bad event at step n, show the bounds add up".

## The problem

The setting is **path planning**: find a collision-free path from `x_init` to a goal region in the unit cube (0, 1)^d, with d ≥ 2. Edges are straight segments. The cost can be any function that never decreases when a path is extended and is at most a constant times the path length; path length itself is the standard example. There are no differential constraints, so the "robot" can move in any direction.

The paper asks of each existing algorithm: does the cost of its best path converge to c\*?

| Algorithm | How it connects samples | What the paper proves |
|---|---|---|
| RRT | New node to its nearest node, once | Not optimal (Theorem 33) |
| PRM (original) | Fixed radius, skipping nodes already in the same component | Not optimal (Theorem 29) |
| sPRM, fixed radius | Every pair within the radius | Optimal (Theorem 30), but O(n²) time and memory |
| k-nearest sPRM | Each node to its k nearest, k fixed | Not optimal for any k (Theorem 31). Not even complete for k = 1 (Theorem 17) |
| sPRM, radius γ·n^(−1/d) | Neighbor count stays constant | Not optimal for any γ (Theorem 32). For some γ not even complete (Theorem 20) |

Running RRT many times and keeping the best path does not help either: each run draws one more sample of the same random, suboptimal limit.

### Why RRT gets stuck

The cost of RRT's best path does converge, but to a random value strictly above c\*, with probability one. The short reason is that an edge, once added, is permanent. The proof (Appendix B) shows *which* edges do the damage. It is worth following, because it tells you what any fix must do.

The proof takes the simplest world: no obstacles, and a step length η larger than the whole space, so every sample becomes a node and is tied to its nearest existing node.

1. **Call the k-th child of the root, with all its descendants, "branch k".** Any path from the root to the goal leaves the root through exactly one branch.
2. **Each branch has a price floor.** The best path that passes through the k-th child costs strictly more than c\*, because that child lies exactly on an optimal path with probability zero. The floors of the first few branches are fixed numbers above c\*.
3. **So optimality would need infinitely many branches that reach far.** If only branches 1 to K ever reach the goal's distance, the best cost can never drop below the smallest of K floors, each above c\* (Lemma 44).
4. **But later branches stay tiny.** When the tree already has i nodes, a new sample attaches to any given node with probability 1/i, and the new edge is about i^(−1/d) long (Lemma 45). Follow one chain of first children: its expected length is

```
E[L_1] = Σ_i  (1/i) · i^(−1/d)  =  Zeta(1 + 1/d)        (finite for every d)
```

In words: the chance of being extended falls like 1/i, the step length falls like i^(−1/d), and their product adds up to a finite number. For branch k the same sum starts later, at some i ≥ k, so it is the *tail* of a convergent series and goes to zero as k grows (Lemma 46). A branch born late lives in a crowded neighborhood: its steps are tiny from the first day and it never gets far.

5. **Conclusion.** The probability that any branch from the k-th on reaches beyond a fixed radius goes to zero (Corollary 49). With probability one only finitely many branches ever leave the neighborhood of the root, the condition in step 3 fails, and RRT is not optimal.

In plain words: all long-distance traffic in an RRT is routed forever through the first handful of edges at the root, and those were drawn when the tree knew nothing. Figure 12 shows this directly.

![Figure 12, panels (a)–(h). The same sample sequence fed to RRT (top row) and RRT* (bottom row) in an empty square, at 250, 500, 2,500 and 10,000 vertices from left to right. Start: yellow square in the center. Goal: magenta square. Top row: the red best path does not change at all after the first panel. Bottom row: the same nodes, but the path is already straighter at 500 vertices and nearly straight at 10,000. (From the paper.)](fig7.jpg)

![Figure 12, panels (i) and (j). The end of the same run at 20,000 vertices. Left (i): RRT. The best path (red) keeps its early zigzags forever. Right (j): RRT*. Same nodes, but rewiring has turned the tree into near-straight rays from the start. (From the paper.)](fig1.jpg)

### Why the PRM shortcuts fail too

- **Original PRM** skips a connection when the two nodes are already in the same connected component. In a convex empty space with a large radius, this leaves each new sample with exactly one edge, to its nearest node. The result is the same tree RRT builds, so it inherits RRT's failure (Theorem 29).
- **k-nearest with a fixed k.** The paper tiles the optimal path with tiny cubes of side 2·n^(−1/d). In each tile there is a fixed chance, independent of n, that the center is empty while the surrounding cells each hold more than k samples. Those surrounding samples then spend all k connections on each other, and no edge crosses the center. A fixed fraction of tiles is blocked at every n, so the detour never vanishes (Theorem 31). The value k = 15 that the paper quotes as typical practice is therefore not optimal either, only closer.
- **k = 1** is worse: the graph breaks into a number of pieces proportional to n, and the piece containing the start shrinks to nothing (Theorem 17).

![Figure 10. Best-path cost of k-nearest sPRM (blue, k = 5 to 15) and PRM* (red crosses), divided by the optimal cost, against the number of samples (log scale, up to one million). Every fixed k flattens out above 1. Only PRM* sits next to 1. Curves stop where the query phase ran out of memory (about 4 GB). (From the paper.)](fig5.jpg)

Read off Figure 10 (our reading of the plot, not numbers printed in the paper):

| Method | Cost ÷ optimal cost at the end of its curve |
|---|---|
| k-nearest sPRM, k = 5 | about 1.095 |
| k = 7 | about 1.05 |
| k = 10 | about 1.03 |
| k = 13 | about 1.017 |
| k = 15 | about 1.014 |
| PRM\* | about 1.002 |

A larger k helps, but each curve is flat: adding samples does not close the gap.

## Key idea

**Let the neighborhood shrink, but at exactly the right speed.** Connect each new node to the nodes inside a ball of radius

```
r(n) = γ · (log n / n)^(1/d)
```

In words: the *volume* of the ball shrinks like log(n)/n, so however dense the tree gets, each new node still sees about log n neighbors. This is the connectivity threshold of random geometric graphs. If the ball shrinks faster (a constant number of neighbors), optimality is lost (the last row of the table above). If it does not shrink, every node must look at a constant fraction of the whole tree.

Inside that ball RRT\* does two things RRT never does. The new node **chooses the cheapest parent**, not the nearest. And old nodes **switch their parent** to the new node when that makes them cheaper (**rewiring**). Rewiring is what breaks the freeze described above: an early bad edge at the root is no longer permanent.

**An analogy.** Each sample is a new village. RRT builds one road to the nearest village and never touches the network again. RRT\* asks every village within a short drive, "who has the shortest trip to the capital?", and builds its road to that one. Then it asks the same neighbors, "would your trip be shorter through me?" Whoever says yes swaps the old road for one to the new village. The "short drive" gets shorter as the country fills up, but never so short that a village has fewer than about log n neighbors to ask.

| What | RRT | RRT\* |
|---|---|---|
| Parent of the new node | The nearest node | The cheapest node within r |
| Old edges | Permanent | Replaced when a cheaper route appears |
| Collision checks per iteration | 1 | About log n |
| Limit of the best cost | A random value above c\* | c\*, with probability one |

The paper builds three algorithms on this idea.

| Algorithm | What it is | When you would use it |
|---|---|---|
| **PRM\*** | sPRM with the shrinking radius. Batch: n is fixed in advance. | Many queries in one static map |
| **RRG** | Adds nodes like RRT and keeps every collision-free edge to the neighbors in the ball. A graph with cycles. | One query, anytime, when you can afford O(n log n) memory |
| **RRT\*** | RRG with the redundant edges removed, so it stays a tree. | One query, anytime, O(n) memory. Easier to extend to systems with differential constraints |

## How it works

One RRT\* iteration (Algorithm 6 in the paper):

```flow
1. Sample | Draw a random point x_rand from the free space.
2. Nearest and steer | From the nearest tree node, move toward x_rand by at most η to get x_new. Drop it if the segment hits an obstacle.
3. Find the near set | All tree nodes within r = min{γ (log n / n)^(1/d), η} of x_new, where n is the current number of nodes.
4. Choose the parent | Among near nodes with a free segment to x_new, take the one that gives x_new the lowest cost-to-come.
5. Rewire | For every near node, if going through x_new is cheaper and the segment is free, make x_new its parent.
6. Repeat, then read out | After n iterations, follow the parent links back from the cheapest node inside the goal region.
```

The whole algorithm, lightly condensed from the paper's Algorithm 6:

```
V ← {x_init};  E ← ∅
for i = 1 … n:
    x_rand    ← SampleFree
    x_nearest ← Nearest(V, x_rand)
    x_new     ← Steer(x_nearest, x_rand)
    if CollisionFree(x_nearest, x_new):
        X_near ← Near(V, x_new, min{γ (log|V| / |V|)^(1/d), η})
        V ← V ∪ {x_new}
        x_min ← x_nearest;  c_min ← Cost(x_nearest) + c(Line(x_nearest, x_new))
        for x_near in X_near:                               # choose the parent
            if CollisionFree(x_near, x_new) and Cost(x_near) + c(Line(x_near, x_new)) < c_min:
                x_min ← x_near;  c_min ← that sum
        E ← E ∪ {(x_min, x_new)}
        for x_near in X_near:                               # rewire
            if CollisionFree(x_new, x_near) and Cost(x_new) + c(Line(x_new, x_near)) < Cost(x_near):
                E ← (E minus {(Parent(x_near), x_near)}) ∪ {(x_new, x_near)}
```

Delete the two inner loops and you have RRT. Keep every collision-free edge to `X_near` instead of choosing one, and you have RRG.

### Step 1: Sample

**In:** nothing. **Out:** a point `x_rand` in the free space.

The paper uses uniform samples "for simplicity" and notes that the results hold for any distribution whose density is **bounded away from zero** on the whole space. That one sentence is the licence for every biased or learned sampler: you may put more probability where you like, as long as no region gets none.

Why it matters: the optimality proof needs samples to keep landing in every small ball along the optimal path. A region with zero density would leave some balls empty forever.

### Step 2: Nearest and steer

**In:** `x_rand` and the tree. **Out:** a candidate node `x_new`, or nothing.

```
x_nearest = the tree node closest to x_rand        (Euclidean distance)
x_new     = Steer(x_nearest, x_rand)
          = the point closest to x_rand among all points within η of x_nearest
```

In words: go straight from the nearest node toward the sample, and stop after η if the sample is further than that. Example: `x_nearest` = (3, 0), `x_rand` = (3, 9), η = 3 gives `x_new` = (3, 3). If the sample is only 2 m away, `x_new` is the sample itself.

If the segment from `x_nearest` to `x_new` hits an obstacle, the iteration ends and nothing is added.

**This step is RRT, unchanged, and that is deliberate.** For the same samples, RRT, RRG and RRT\* end up with *exactly the same nodes*; only the edges differ. Probabilistic completeness therefore carries over from RRT in one line (Theorem 23), including the known exponential rate: the chance of having no node in the goal after n iterations is below e^(−a·n) for some constant a. And if RRT has found a path by iteration n, so has RRT\*.

### Step 3: Find the near set

**In:** `x_new` and the tree with n nodes. **Out:** `X_near`, every tree node within distance r of `x_new`.

```
r = min{ γ · (log n / n)^(1/d),  η }
```

Here n is the number of nodes already in the tree, d is the dimension of the space, γ is a constant chosen by the user (see below), and η is the steering length. While the tree is small the first term is large, so the cap η decides. Later the shrinking law takes over.

A feel for the numbers. Toy numbers for illustration, not from the paper: a 10 m × 10 m empty floor (d = 2) with γ = 9.8, which is just above the theoretical minimum for that floor.

| Nodes n | Radius γ·√(ln n / n) | Expected neighbors in the ball |
|---|---|---|
| 10 | 4.69 m | 6.9 |
| 100 | 2.10 m | 13.8 |
| 1,000 | 0.81 m | 20.7 |
| 10,000 | 0.30 m | 27.6 |
| 100,000 | 0.10 m | 34.5 |

The radius falls by a factor of 45 while the neighbor count only grows from 7 to 35: it is 3 · ln n at every row. Compare the two alternatives on the same floor at n = 10,000. A **fixed** radius of 3 m would contain about 2,800 nodes, each needing a collision check. A radius shrinking like n^(−1/2) would contain 3 nodes forever, which Theorem 32 shows is not enough.

**How big must γ be?** For RRT\* the theorem (Theorem 38) needs

```
γ > ( 2 · (1 + 1/d) )^(1/d) · ( μ(X_free) / ζ_d )^(1/d)
```

μ(X_free) is the volume of the free space and ζ_d the volume of the unit ball. In words: the constant grows with the size of the free space, so that the expected number of neighbors, ζ_d·γ^d / μ(X_free) · log n, is more than 2(1 + 1/d) · log n. For d = 2 that is "more than 3 · ln n neighbors". For the 10 m × 10 m floor: √3 · √(100/π) ≈ 9.77 (our arithmetic).

The catch is that μ(X_free) is rarely known. The **k-nearest version** avoids it: take the k·log n nearest nodes as the near set instead of a ball. Its theorem (Theorem 39) needs only

```
k > 2^(d+1) · e · (1 + 1/d)
```

which depends on the dimension alone. For d = 2 that is about 32.6 (our arithmetic), so about 320 neighbors at n = 20,000. It is a sufficient bound from a proof, not a tuned value. For PRM\* and RRG the corresponding bound is much smaller, k > e·(1 + 1/d), and the paper notes that k = 2e ≈ 5.4 works for them in every problem.

The paper does not say which γ, k or η its own experiments used.

### Step 4: Choose the parent

**In:** `x_new` and `X_near`. **Out:** one new edge into `x_new`.

The cost-to-come of any node is defined through its parent:

```
Cost(v) = Cost(Parent(v)) + c(Line(Parent(v), v))          Cost(root) = 0
```

In words: my cost is my parent's cost plus the cost of the straight segment from my parent to me. (The algorithm is written for an additive cost like this; the proofs do not need additivity.)

The nearest node is the first candidate, exactly as in RRT. Every other near node is then tried:

```
candidate cost = Cost(x_near) + c(Line(x_near, x_new))
```

If the segment from `x_near` to `x_new` is free and its candidate cost is lower than the best so far, it becomes the best. One edge is added, from the winner to `x_new`.

Why it is needed: the nearest node is often reached by a long detour. A node slightly further away may be much closer to the root along the tree. In the worked example below, the nearest node would give the new node a cost of 7.41; the cheapest parent gives 2.83.

### Step 5: Rewire

**In:** `x_new` (now with a cost) and `X_near`. **Out:** some near nodes get a new parent.

Now the question is reversed. For each near node:

```
if  Cost(x_new) + c(Line(x_new, x_near))  <  Cost(x_near)   and the segment is free:
        delete the edge (Parent(x_near), x_near)
        add    the edge (x_new, x_near)
```

In words: would root → `x_new` → you be cheaper than your current route? If so, drop your old parent and take `x_new`. Deleting the old edge keeps the graph a tree, so memory stays O(n).

Why it is needed: choosing the parent only helps the *new* node. Without rewiring, old nodes would keep the routes they were born with, and the freeze of "Why RRT gets stuck" would return one level down. With rewiring, a good new node improves everyone around it, and all their descendants improve with them, because every descendant's cost is defined through its ancestors.

An implementation note that is ours, not the paper's: the paper defines `Cost(v)` as "the cost of the unique path from the root to v", so it is always current by definition. In code you either push the saving down to the descendants after a rewire, or compute costs by walking up the tree when needed.

### Step 6: Repeat, then read out

The loop runs n times. The algorithm returns the tree; the paper says the solution "can be easily computed from such a graph, e.g., using standard shortest-path algorithms". For a tree this is just the cheapest node inside the goal region and its chain of parents. Because the loop can stop at any time and the best cost never goes up, RRT\* is an **anytime** algorithm: a first path as early as RRT, then steady improvement.

### Why the radius must shrink like (log n / n)^(1/d)

This is the heart of the paper. The proof for PRM\* (Appendix C) is the cleanest version, and the proofs for RRG and RRT\* reuse its skeleton.

```flow
1. Slide the optimal path off the walls | Weak δ-clearance gives a nearby path σ_n that stays δ_n away from obstacles, with δ_n shrinking in step with r(n).
2. Cover it with small balls | Balls of radius proportional to r(n), placed so that two points in neighboring balls are within r(n) of each other and the segment between them is free.
3. Every ball catches a sample | One ball is empty with probability about n^(−a). There are about (n / log n)^(1/d) balls. The total is small enough to add up over all n.
4. Chain the samples | One sample per ball, joined ball to ball, is a path in the graph that hugs σ_n.
5. Let n grow | σ_n tends to the optimal path, the graph path tends to σ_n, and so its cost tends to c\*.
```

![Figure 7. The optimal path σ* (thick line) from x_init to the goal, squeezing between two obstacles (dark gray), covered by a chain of small balls (light gray circles). The dashed outline is the region at least δ away from obstacles. The whole argument is about whether each little ball contains a sample. (From the paper.)](fig8.jpg)

![Figure 24. Two neighboring covering balls B(n,m) and B(n,m+1) of radius q_n on the path σ_n, with centers θ₁·q_n apart. Any sample x in one ball is within the connection radius r_n (largest circle) of every point in the other, and the δ_n circle (middle) is guaranteed obstacle-free, so the straight segment between two such samples is collision-free. (From the paper.)](fig9.jpg)

**Move 3 is where log n comes from.** Take one ball B. A single uniform sample misses it with probability 1 − μ(B)/μ(X_free), so

```
P(ball empty after n samples) = (1 − μ(B)/μ(X_free))^n  ≈  e^(−n · μ(B)/μ(X_free))
```

Now try the two candidate laws.

*Ball volume proportional to 1/n* (radius γ·n^(−1/d)). Then n·μ(B)/μ(X_free) is a constant, say 3, and every ball is empty with probability e^(−3) ≈ 5%, **no matter how large n is**. More samples make the balls smaller exactly as fast as they fill them. The number of balls along the path grows like n^(1/d), so about 5% of an ever-growing chain is broken, and each break costs a detour of about one ball. Theorem 32 turns this into a bound: the best graph path stays at an average distance of at least

```
(s̄ / 2) · e^(−ζ_d · γ^d / μ(X_free))
```

from the optimal path, however large n gets. Here s̄ is the length of the part of the optimal path that has clearance, and distance is measured in the paper's path norm. With the exponent equal to 3 and s̄ = 1 this is 0.5 × e^(−3) ≈ 0.025: small, positive, and it never shrinks. Toy numbers for illustration, not from the paper.

*Ball volume proportional to log n / n* (radius γ·(log n / n)^(1/d)). Now n·μ(B)/μ(X_free) = a·log n for a constant a, and

```
P(ball empty) ≤ e^(−a · log n) = n^(−a)
```

The extra log n turns a constant failure rate into one that falls like a power of n. With a = 3 and n = 10,000 it is 10^(−12) per ball instead of 5%.

**Then count the balls.** The chain has about (n / log n)^(1/d) balls, and the union bound adds their failure probabilities:

```
P(some ball is empty at n)  ≤  constant · n^(1/d) · n^(−a)  /  (log n)^(1/d)
```

For Borel–Cantelli these must add up over n = 1, 2, 3, …, and a sum of n^(−s) is finite only when s > 1. So the proof needs a − 1/d > 1, that is

```
a > 1 + 1/d
```

That is the whole origin of the constant. In PRM\* each covering ball has a bit less than half the connection radius (two samples in neighboring balls can be two ball-radii apart, plus the gap between centers, and must still be within r), so a = (ζ_d / μ(X_free)) · (γ / 2)^d in the limit, and a > 1 + 1/d becomes the paper's γ > 2·(1 + 1/d)^(1/d)·(μ(X_free)/ζ_d)^(1/d) (Theorem 34).

A way to remember it, which is our framing and not the paper's: this is the coupon-collector effect. To get at least one sample in *every one* of M boxes you need about log M samples per box, not one. The number of boxes along the path is a power of n, so log M is proportional to log n.

The paper adds an independent sanity check. The largest empty ball among n uniform random points (the **dispersion**) is known to shrink like (log n / n)^(1/d). A connection radius of the same order is just big enough to reach across the largest hole in the sample set.

**What changes for RRT\*.** PRM\* connects every close pair. RRT\* is incremental: a new node only connects to nodes that already exist. So besides "each ball has a sample", the proof (Appendix G) needs the samples in consecutive balls to have arrived in a usable order. Each ball holds about α·log n samples, with α = ζ_d·γ^d / μ(X_free), and the chance that the arrival order is wrong for every pair falls like n^(−α/2). Adding up over the chain needs α/2 − 1/d > 1, that is α > 2(1 + 1/d), which is the γ of Theorem 38 quoted in Step 3. The factor 2 is the price of being incremental.

### What the proofs assume

- The optimal path has **weak δ-clearance**: it can be deformed continuously, without touching obstacles on the way, into a path that keeps a distance δ from all obstacles (Figure 2). It may touch obstacles, but it cannot pass through a gap that closes to zero width.
- The cost is **continuous** near the optimal path: paths that converge to the optimal path have costs that converge to c\*. Together with weak clearance the paper calls this a **robustly optimal** solution.
- The set of points on optimal paths has zero volume (Assumption 27), which only rules out trivial problems that a finite number of samples could solve exactly.
- Samples may come from any distribution whose density is bounded away from zero over the whole space.

![Figure 2. Weak δ-clearance. Dark gray: obstacles. Light gray: the region at least δ away from them. The path σ touches an obstacle, but it can be slid into σ′, which stays inside the light-gray region, so the proofs allow it. (From the paper.)](fig6.jpg)

### What it costs

Table 1 of the paper, for n samples in a fixed environment. First the guarantees:

| Algorithm | Complete | Optimal in the limit | Cost never goes up |
|---|---|---|---|
| PRM | Yes | No | Yes |
| sPRM | Yes | Yes | Yes |
| k-nearest sPRM | Depends on k | No | No |
| RRT | Yes | No | Yes |
| PRM\* (and k-nearest PRM\*) | Yes | Yes | No |
| RRG (and k-nearest RRG) | Yes | Yes | Yes |
| RRT\* (and k-nearest RRT\*) | Yes | Yes | Yes |

Then the price:

| Algorithm | Build time | Query time | Memory |
|---|---|---|---|
| PRM | O(n log n) | O(n log n) | O(n) |
| sPRM | O(n²) | O(n²) | O(n²) |
| k-nearest sPRM | O(n log n) | O(n log n) | O(n) |
| RRT | O(n log n) | O(n) | O(n) |
| PRM\*, RRG | O(n log n) | O(n log n) | O(n log n) |
| RRT\* | O(n log n) | O(n) | O(n) |

Where the O(n log n) comes from: per iteration, RRT spends about log n on the nearest-neighbor search and makes 1 collision check. RRT\* adds a range search, which also takes about log n expected time with an approximate tree structure, and about log n collision checks (Lemma 42). With m obstacles each collision check costs about log^d m, so the paper's full statement is O(n · log n · log^d m) for the new algorithms. The order in n is the same as RRT; the constant is not, as the experiments show.

"Cost never goes up" is "No" for PRM\* because it is a batch algorithm: the paper notes that its best cost at n + 1 samples is not guaranteed to be below the cost at n. Our explanation: a larger n means a smaller radius, so some edges that were made at the smaller n are no longer made.

## Worked example

**Part 1. Four iterations by hand.** Toy numbers for illustration, not from the paper. A point robot stands at A = (0, 0) on an empty 10 m × 10 m floor. The step length is η = 3 m and γ is at its bound, 9.8. Cost is path length.

- **Iteration 1.** `x_rand` = (8, 0). The nearest node is A, 8 m away, so steering stops after 3 m at B = (3, 0). The tree has one node, and log 1 = 0, so the formula gives r = 0 and the near set is empty. That is harmless: the nearest node is always the default parent. Cost(B) = 3.
- **Iteration 2.** `x_rand` = (3, 9). From now on the shrinking law gives more than 5 m with so few nodes, so the cap applies and r = 3 m. The nearest node is B, and steering gives C = (3, 3). Near set: only B, because A is 4.24 m away. Parent B, Cost(C) = 6. The straight line from A to C is 4.24 m, but A is outside the ball, so RRT\* cannot use it yet.
- **Iteration 3.** `x_rand` = (4, 5). The nearest node is C at 2.24 m, closer than η, so `x_new` is the sample itself: E = (4, 5). Near set: {C}. Cost(E) = 6 + 2.24 = 8.24.
- **Iteration 4.** `x_rand` = (2, 2). The nearest node is C again (1.41 m), and `x_new` is D = (2, 2). Now the near set has three nodes: A (2.83 m), B (2.24 m) and C (1.41 m). E is 3.61 m away and stays outside.

Choosing the parent of D:

| Candidate parent | Its cost | Edge to D | Cost of D |
|---|---|---|---|
| C (nearest; RRT's choice) | 6.00 | 1.41 | 7.41 |
| B | 3.00 | 2.24 | 5.24 |
| A | 0 | 2.83 | **2.83** |

D takes A as its parent. The rewiring pass then asks B and C whether they would be better off through D:

| Near node | Current cost | Cost through D | Rewire? |
|---|---|---|---|
| B | 3.00 | 2.83 + 2.24 = 5.07 | No |
| C | 6.00 | 2.83 + 1.41 = 4.24 | Yes: parent B → D |

C drops from 6.00 to 4.24, the straight-line distance from A. E was never touched, but its path runs through C, so its cost drops too, from 8.24 to 6.48.

The same four samples under both algorithms:

| Node | RRT cost | RRT\* cost | Straight line from A |
|---|---|---|---|
| B (3, 0) | 3.00 | 3.00 | 3.00 |
| C (3, 3) | 6.00 | 4.24 | 4.24 |
| E (4, 5) | 8.24 | 6.48 | 6.40 |
| D (2, 2) | 7.41 | 2.83 | 2.83 |

The nodes are identical; only the edges differ. Under RRT, D inherits C's detour forever. Under RRT\*, E is still 8 cm longer than the straight line, and it will improve only when a later sample lands near the segment A–E. That is what "asymptotic" means in practice.

With γ at its bound, the radius drops below 3 m at about 39 nodes. At 20,000 nodes it would be about 0.22 m, with about 30 neighbors per new node (3 · ln 20,000).

**Part 2. A real run from the paper.** Figure 15 shows one RRT\* run on the obstacle map, with the start in the center and the goal in the upper-right corner.

![Figure 15. One RRT* run after 500 (a), 1,500 (b), 2,500 (c), 5,000 (d), 10,000 (e) and 15,000 (f) iterations. Red blocks are obstacles, the thick red line is the current best path. Watch it jump from the bottom route (b, c) to the top route (d). (From the paper.)](fig4.jpg)

| Iterations | What the tree shows |
|---|---|
| 500 (a) | A sparse tree. No path into the goal is drawn yet. |
| 1,500 (b) | First solution: under the tall obstacle and up the right-hand side. |
| 2,500 (c) | Same route, slightly tighter. |
| 5,000 (d) | The best path has jumped to the route over the top. |
| 10,000–15,000 (e, f) | Same route, straightened into two almost straight segments. |

The jump between (c) and (d) is the key moment. The two routes lie in different **homotopy classes**: one cannot be slid into the other without crossing an obstacle, so no smoothing of the bottom route would ever find the top one. RRT\* keeps every node's cost-to-come up to date, so the best path switches the moment the tree reaches the goal more cheaply from the other side. The paper describes the run in the same terms: RRT\* "first rapidly explores the state space just like the RRT" and "eventually discovers a path in a different homotopy class".

## Results

All experiments are simulations (C code, a 2.66 GHz machine with 4 GB of memory). The main comparison runs RRT and RRT\* side by side in a square with a point robot and records the cost of the best path in the tree at each iteration. The plots show a 20 × 20 square with the start in the center. Unless noted, cost is path length.

**The main numbers stated in the paper**

| Experiment | RRT | RRT\* |
|---|---|---|
| No obstacles, mean of 500 runs, 20,000 iterations | Levels off very close to √2 × the optimum | Converges to the optimum |
| Same, variance over the runs | Approaches 2.5: runs end at different costs | Approaches 0 |
| Obstacle map, one run, same 20,000 samples | 21.02 | 14.51 |
| Cluttered map, mean of 500 runs, 20,000 iterations | About 1.5 × the optimum | All runs converge to the optimum |

![Figure 13(a). Cost of the best path against iterations, averaged over 500 runs without obstacles. Red: RRT flattens out near 12.9. Blue: RRT* keeps dropping toward the optimal cost (dashed black, about 9.2). (From the paper.)](fig3.jpg)

![Figure 14. The same 20,000 samples on the obstacle map. Left (a): RRT goes under the tall obstacle; cost 21.02. Right (b): RRT* goes over the top; cost 14.51. (From the paper.)](fig2.jpg)

**Higher dimensions and the other plots** (values read off the plots by us; the paper's text gives none of them)

| Experiment | RRT | RRT\* |
|---|---|---|
| Cluttered 2-D map (Figure 16), at 20,000 iterations | About 22, flat | About 14.6; optimum about 14.4 |
| Same, variance | About 12 | Reaches 0 by about 6,000 iterations |
| 5-D, no obstacles, 100 runs, 100,000 iterations (Figure 20) | About 20.1, flat | About 13.6 |
| 10-D with obstacles, 25 runs, 50,000 iterations (Figure 22) | About 30.8, flat | Falls from about 24 to about 19.6 and is still falling |

**Running time of RRT\* divided by running time of RRT** (read off the plots)

| Setting | Ratio where the curve flattens |
|---|---|
| 2-D, no obstacles, up to 1 million iterations, 50 runs (Figure 18) | About 37 |
| 2-D with obstacles, up to 1 million iterations (Figure 19) | About 33 |
| 5-D, up to 100,000 iterations (Figure 21) | About 32 |

![Figure 18. Running time of RRT* divided by running time of RRT, against the number of iterations in millions (2-D, no obstacles, 50 runs). The ratio climbs quickly and then stays flat near 37: RRT* costs a constant factor more per iteration, not a growing one. (From the paper.)](fig10.jpg)

**Two side experiments.** PRM\* alone was run in 2 to 5 dimensions with a cube obstacle of volume 0.5 in the middle of the unit cube (Figure 11); its cost falls steadily with the number of samples, for example from about 1.317 at 100 samples to about 1.279 at about 50,000 in 2-D (axis labels of the plot). And RRT\* was run with a cost that is 2 per unit length in one rectangle, 1/2 in another and 1 elsewhere (Figure 17): the tree avoids or quickly crosses the expensive region and lingers in the cheap one, bending like light under the Snell–Descartes law of refraction.

How to read these numbers:

- **RRT's plateau is not noise.** In Figure 13 the red curve sits near 12.9 against an optimum near 9.2 (read off the plot), a ratio of 1.4. The paper calls it "very close to a √2 factor". The variance tells the same story from another side: RRT runs end at *different* wrong answers (variance 2.5), RRT\* runs all end at the same one (variance 0).
- **Homotopy is where RRT loses most.** The cluttered map has two classes of paths to the goal. RRT often commits to the worse one first, and its final cost is then around twice the optimum.
- **"Per iteration" hides the price.** Every cost plot has iterations on the horizontal axis. Figure 18 says one RRT\* iteration costs about as much as 37 RRT iterations in 2-D. At equal wall-clock time RRT\* has far fewer nodes. Whether it is still ahead then is not shown.
- **The constant is constant.** The ratio stops growing, which is the experimental face of "same O(n log n) order".
- **Higher dimensions converge more slowly.** In 10-D the RRT\* curve has not flattened after 50,000 iterations, and Figure 22 has no optimal-cost line, so we cannot say how far from optimal it still is.
- **One inconsistency in the paper.** The caption of Figure 14 gives 14.51 as the cost "in the RRG", while the figure and the text are about RRT\*. We read it as a typo.

## Limitations

- **Path planning only.** Straight segments, Euclidean distance, a point that moves in any direction. The authors defer differential constraints to future work. A car needs a steering function that connects two poses exactly and a matching notion of "near". These proofs cover neither.
- **A limit, not a rate.** The theorems say where the cost ends up, not how many samples it takes.
- **The constant factor is real.** In the paper's own plots it is in the thirties (our reading of Figures 18, 19 and 21). The paper plots cost per iteration, not cost per second.
- **γ depends on something you do not know.** The radius constant needs the volume of the free space. The k-nearest variant removes that, but its proven constant (about 33·log n neighbors in 2-D) is far above what anyone would run.
- **Experimental settings are missing.** γ, k, η, the size of the goal region and the obstacle coordinates are not given.
- **Only simulations**, almost all two-dimensional, with large goal regions and a point robot.
- **The RRT\* proof is the thinnest part** (our reading). Appendix G assumes η is larger than the whole space, omits the final convergence lemma as "similar", and states Lemma 71 with the constant 4·(μ(X_free)/ζ_d)^(1/d), which is not the constant of Theorem 38 that the same lemma's proof ends with. It also covers the path with balls of radius r(n) whose centers are 2·r(n) apart, and two samples in such balls can be up to 4·r(n) apart, further than the connection radius. Outside this PDF, and from our memory of the later literature (check before citing): Solovey et al., "Revisiting the asymptotic optimality of RRT\*" (ICRA 2020), report a gap in this argument and prove optimality with a slightly larger radius, exponent 1/(d+1) instead of 1/d.

## Questions you might have

**Q. Why exactly log n neighbors? Why not a constant number, or a fixed radius?**
A constant number means the ball volume shrinks like 1/n, and then every small ball along the optimal path is empty with a fixed probability however many samples you draw, so a fixed fraction of the path is always blocked (Theorem 32). The extra factor log n makes that probability fall like a power of n, fast enough that with probability one all balls are eventually filled. A fixed radius also works (sPRM is optimal), but then each new node must check a constant fraction of the whole tree, which is O(n²) in total. log n is the smallest neighborhood that is still enough.

**Q. RRT is probabilistically complete. Why can't more samples fix its path?**
Completeness only says a node will land in the goal. More samples add more nodes, but each is tied to its nearest node once and for all, and the proof shows that all far-reaching routes go through the first few edges at the root. Later samples refine the tips of the tree, not its trunk. Restarting RRT or keeping the best of many runs just draws again from the same distribution of suboptimal limits.

**Q. Why not run RRT and then smooth the path?**
Smoothing shortens a path inside its own homotopy class. If RRT went under the obstacle and the best route goes over it, as in Figure 14, no local smoothing will find it. RRT\* switches class by itself in Figure 15 because it compares cost-to-come across the whole tree. This comparison with smoothing is our reading; the paper does not run a smoothing baseline.

**Q. What γ should I actually use?**
The paper gives the bound in Step 3 and nothing else; it does not report the value used in its experiments. The bound needs the volume of the free space. Our suggestion for an unknown map: use the volume of the whole space, which is larger and therefore on the safe side. A larger γ keeps the guarantee and costs more collision checks. Anything smaller than the bound is outside the theorem, although it may work well in practice.

**Q. When would I pick RRG or PRM\* instead of RRT\*?**
PRM\* when the map is fixed and there are many start–goal pairs: build once, query often. RRG when you want the full graph, for example to answer queries from several roots, and can pay O(n log n) memory. RRT\* when there is one start, memory matters, or you plan to add differential constraints later: the paper notes that a tree extends to such systems more easily than a graph.

**Q. Does this work for a car?**
Not as proven. The paper is explicit that no differential constraints are considered and that the extension is future work, pointing to a preliminary result by the same authors (Karaman and Frazzoli, 2010a). Everything that says "ball", "segment" or "Euclidean distance" would have to be restated for a steering function.

**Q. Can I bias the sampling without losing optimality?**
Yes, within one condition: the density must stay bounded away from zero everywhere in the space. The paper states this in one sentence when it introduces the sampling procedure. A sampler that mixes a learned distribution with a small uniform share satisfies it; a sampler that never visits some region does not.

## Practical lens

**Where it fits a parking stack.** This is the foundation under TargetTree-RRT\* (T-ASE 2022) and its successors. They keep three things from the paper: a tree grown incrementally from the start pose, choose-parent and rewire, and anytime improvement while time remains. As long as new nodes still come from the same sample–nearest–steer step, "a first solution as early as RRT" carries over too.

**What would break on a real car.** These are the places where common parking-planner changes leave the assumptions of the proofs (our reading).

- **Goal region → target tree.** Reaching any branch of a large pre-built tree is far easier than hitting a small goal set, so the first solution comes quickly. But the final maneuver now comes from a fixed set of paths. The planner converges at best to the best path *that ends on a target-tree branch*, unless the target tree itself is refined as samples grow.
- **Straight segments → continuous-curvature edges.** The near set is a Euclidean ball in the paper. With car-like edges the right "ball" is defined by the steering cost, choose-parent and rewiring need an exact pose-to-pose connection, and the radius law has to be re-argued. The covering-ball argument of Figure 24 needs "any two points in neighboring balls can be joined by a collision-free edge", which a minimum turning radius does not give for free.
- **Uniform → biased or learned sampling.** Optimality survives only if the sampling density is bounded away from zero everywhere. A network that puts zero probability on some region loses the guarantee. Mixing in a small uniform fraction ε restores it.
- **Narrow spaces.** A slot barely wider than the car means a very small δ. The theorem still holds, but the covering balls must fit inside the clearance, so the regime where the theorem helps starts very late.

**What you could try in a week.** Reproduce Figure 13 on real parking scenarios: best cost against iterations *and* against wall-clock time, for TargetTree-RRT\* with and without rewiring, and with the learned sampler at ε = 0, 0.05 and 0.2. If the ε = 0 curve flattens above the others, the missing uniform floor is costing path quality. Also measure a parking version of Figure 18, the time ratio with and without rewiring, and see whether rewiring pays off within the planning time budget.

**Paper opportunity.** A parking planner that is fast in practice and asymptotically optimal on paper: learned sampling with an ε-uniform floor, plus a target tree refined online so that the set of final maneuvers also becomes dense. The proof needs the radius law in the continuous-curvature steering metric, which is the hard and publishable part.

**What a 2026 reader should take from it.** Each guarantee hangs on one design choice. Keeping RRT's node set gives completeness. A neighborhood of about log n nodes plus rewiring gives optimality. A sampling density that never reaches zero lets you bias the sampler without losing either. Check these three whenever the planner changes. And read the appendix of a classic before leaning on its constants: the idea has held up, but the exact radius exponent of RRT\* was revisited years later.

## Key terms

- **Probabilistic completeness**: if a solution exists, the probability of finding one goes to 1 as the number of samples grows.
- **Asymptotic optimality**: the cost of the best solution found converges to the optimal cost with probability one.
- **Cost-to-come**: the cost of the path from the root to a node through the tree.
- **Connection radius r(n)**: the size of the ball in which a new node looks for a parent and for nodes to rewire; here γ·(log n / n)^(1/d), capped by η.
- **Rewiring**: giving a near node the new node as its parent when that lowers its cost-to-come.
- **Random geometric graph**: n random points with an edge between every pair closer than r; the mathematical model behind PRM and RRT without obstacles.
- **Weak δ-clearance**: a path that can be deformed, without crossing obstacles, into one that stays δ away from them.
- **Homotopy class**: paths that can be deformed into each other without crossing obstacles, e.g. left or right of a pillar.
