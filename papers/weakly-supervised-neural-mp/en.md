> **TL;DR** H-NTFields trains a neural network to output a travel time T(start, goal) for any two configurations in a scene. Planning then means moving in the direction that lowers T fastest. Earlier physics-informed versions learned T from the Eikonal equation alone and got lost in multi-room buildings. This paper adds loose labels from a sparse roadmap, an upper and a lower bound on each travel time. Success on 18 three-floor Gibson houses rises from 76.8% to 90.8% with a quarter of the training pairs, at about 0.1 s per query.

| At a glance | |
|---|---|
| **Task** | Plan collision-free paths in one known, large, multi-room scene, many times, fast |
| **Input → output** | Start and goal configuration → predicted travel time T(start, goal); a sampling-based MPC follows T downhill to produce the path |
| **Core idea** | Physics (Eikonal) losses teach the local shape of T; a hinge loss keeps T between an upper and a lower bound read off a sparse roadmap, which fixes the global structure |
| **Tested on** | 18 Gibson houses (three floors each, 1,800 queries), a UR5e arm in a cabinet, a Unitree B1 quadruped with a Z1 arm in a kitchen |
| **Headline result** | 90.8% success with 50k training pairs, against 76.8% for TD-NTFields with 200k pairs; 0.115 s per query |
| **Code** | Not stated; the paper gives no link |

## Why this paper

Learned-sampling planners (for example IROS 2023) teach a network where to sample, so that a sampling-based planner finds a path sooner. This paper learns something different: a **cost-to-go** between every pair of configurations in a known scene. A good cost-to-go is exactly what a planner wants as a heuristic or as a sampling bias, and once trained it answers in milliseconds for thousands of queries at once.

The more general lesson is in the training recipe. The authors do not ask a classical planner for exact answers. They ask it only for cheap **bounds**, and they let a physics equation fill in the detail. That trick does not depend on robot arms or houses, and it carries over to cars.

## Before you read

- **Cost-to-go (value function).** A function that tells you the cost of the best path from where you are to the goal. If you have it, planning is easy: at every step, move in the direction where the value drops fastest. A\* heuristics are rough cost-to-go estimates; this paper learns an accurate one.
- **The Eikonal equation.** Imagine a wave spreading from the start through free space. T(q) is the time at which the wave reaches point q. The Eikonal equation says ‖∇T‖ = 1/S(q): where the local speed S is low, the arrival time rises steeply. With S = 1, moving the goal 1 m further away adds 1 unit of time; with S = 0.1 it adds 10. If S is set low near obstacles, the fastest routes automatically keep their distance from walls.
- **Fast marching method (FMM).** The classical solver for the Eikonal equation. It works on a grid, so it is accurate but must be re-run for every new start and gets expensive in many dimensions. In this paper it serves as ground truth.
- **Physics-informed learning.** Instead of fitting labeled examples, a network is trained to violate a known equation as little as possible at randomly sampled points. No expert data is needed. **NTFields** (neural time fields) and its successors P-NTFields and TD-NTFields apply this to the Eikonal equation.
- **Roadmap.** A graph whose nodes are collision-free configurations and whose edges are collision-free straight lines (as in PRM). The shortest path in the graph approximates how far apart two places really are.

## The problem

| Approach | How it learns or plans | Where it fails |
|---|---|---|
| Supervised neural planners | Imitate paths made by a classical planner | Producing enough expert paths in complex spaces is expensive |
| Physics-informed fields (NTFields family) | Minimize the Eikonal equation error at sampled points | In multi-room scenes the field falls into local minima or underestimates long travel times |
| Dense roadmap or grid (PRM, FMM) | Explicit graph or grid search | Reliable, but slow per query, and dense coverage is costly in high dimensions |
| Sparse roadmap alone | Small graph of the free space | Gets the topology right, but has no fine obstacle geometry |

The second row is the paper's target. The Eikonal loss is **local**: it only checks that the slope of T is right at each sampled point. In a house with many rooms a network can satisfy that almost everywhere and still be globally wrong. It may show a short travel time between two rooms that are separated by a wall, because nothing in the loss tells it that the only door is at the other end of the corridor. The authors stress that simply adding more samples does not cure this.

![Figure 2, panel "PDE only". The time field of a network trained with the physics losses alone, on one floor of a Gibson house. Thin lines are travel-time contours around a goal in the middle; colors show the speed field recovered from the network. On the right half the contours wrap sensibly around the rooms. On the left, and especially at the lower left, they are distorted and close in on themselves: the field has a false minimum there. (From the paper.)](fig5.jpg)

The figure above is what that failure looks like. Contour lines should be rings of equal travel time that grow outward from the goal, like ripples that bend around walls. In the lower-left rooms the rings do not continue the pattern from the middle of the house. A robot there that follows the field downhill does not reach the goal.

Earlier fixes stayed inside the physics. P-NTFields added a curriculum and a viscosity term. TD-NTFields added a temporal-difference loss for better global consistency. Both help, and both still fail on many multi-room queries.

## Key idea

Give the network a skeleton. A sparse roadmap says, for any two regions, "the trip takes at least this long and at most that long". The network is penalized only when its prediction leaves that corridor. Inside the corridor, the physics losses decide the exact value.

- The **roadmap** fixes global topology: which room connects to which, and roughly how far.
- The **PDE losses** fix local geometry: how the field bends around a table leg or a door frame.

This is why the title says **weakly supervised**. Ordinary supervision gives one exact target per example. Here the label is only an interval.

**An analogy.** Suppose you estimate door-to-door travel times in a city. A subway map tells you that any trip from district A to district B takes between 20 and 30 minutes. That is rough, but it can never be absurdly wrong. Local walking rules (you cannot pass through buildings, you slow down in a crowded alley) give street-level detail, but on their own they might convince you that two streets on opposite banks of a river are neighbors. Use the subway map to keep the big picture honest and the walking rules to fill in the rest.

![Figure 2. The learned field in one Gibson floor, four versions. Color is the speed field (yellow: free space, dark: near obstacles); the lines are travel-time contours around a goal in the middle. Top left, the full method: close to the ground truth from FMM (top right). Bottom left, PDE only: the lower-left region collapses into a wrong minimum. Bottom right, roadmap only: the overall contours are right, but the obstacle detail is gone. (From the paper.)](fig1.jpg)

Compare the four panels in pairs. "Ours" against "FMM": the same rooms, the same dark bands along walls, contours of the same shape. "PDE only" against "Roadmap only": each has exactly what the other lacks.

| Training signal | Global connectivity | Obstacle detail | Success (50k pairs) |
|---|---|---|---|
| PDE losses only | Breaks over long distances | Good | 60.0% |
| Roadmap bounds only | Good | Poor | 68.5% |
| Both (H-NTFields) | Good | Good | 90.8% |

## How it works

```flow
1. Define the speed field | Speed is 1 in open space and drops toward a small minimum next to obstacles.
2. Build a sparse roadmap | Pack free space with spheres: 5,000 nodes per scene, joined by collision-free straight edges.
3. Make training pairs | Pick two nodes, move each to a random point inside its sphere, and read off an upper and a lower bound.
4. Train the time field | Eikonal, temporal-difference and normal-alignment losses plus the roadmap bound loss, short trips first.
5. Plan with MPC | Sample actions, score them with the learned travel time, and move toward the lowest.
```

Steps 1 to 4 happen once per scene, offline. Step 5 is what runs for every query.

### Step 1: Define the speed field

**In:** the scene geometry. **Out:** a function S\*(q) that gives the allowed speed at every configuration q.

The Eikonal equation needs a speed at every point. The paper defines the ground-truth speed from the distance to the nearest obstacle:

```
S*(q) = clip( d_obs(q) / d_max ,  d_min / d_max ,  1 )
```

`d_obs(q)` is the smallest distance between the robot at configuration q and any obstacle. `d_max` and `d_min` are thresholds chosen by the user. `clip(x, lo, hi)` limits x to the range from lo to hi. In words: farther than `d_max` from everything, the speed is 1. Closer than that, the speed falls in proportion to the distance. It never goes below the floor `d_min / d_max`.

A numeric example (toy numbers for illustration, not from the paper): with `d_max` = 0.5 m and `d_min` = 0.05 m, a point 1 m from the nearest wall has S\* = 1, a point 0.25 m away has S\* = 0.5, and a point 1 cm away has S\* = 0.1. Crossing 1 m of space at S\* = 0.5 costs 2 units of time.

With this speed, the travel time T(q_s, q_g) is defined by the Eikonal equation

```
‖ ∇ T(q_s, q_g) ‖  =  1 / S(q_g)        (gradient taken with respect to q_g)
```

In words: move the goal a tiny step and the travel time changes by at most step / speed. T behaves like an optimal value function: its negative gradient points along the fastest route, and its overall shape encodes which regions are connected. Because slow zones hug the obstacles, the fastest route is not the shortest one. It gives up a little length to stay clear of walls. That is how collision avoidance is built into T without any explicit constraint.

The paper does not give the values of `d_min` and `d_max`.

### Step 2: Build a sparse roadmap

**In:** the free space. **Out:** a graph of 5,000 nodes, each with a free sphere, connected by collision-free straight edges.

- **Nodes by sphere packing.** Sample a random collision-free configuration and attach to it the largest sphere that contains no obstacle (a "maximized free sphere"). Accept the next sample only if it lies outside the union of all existing spheres. Nodes therefore spread over the free space without redundancy: big spheres in open rooms, small ones in tight spots.
- **Edges.** Two nodes are connected when the straight line between them passes a collision check.

The graph is deliberately sparse. A classical PRM wants dense coverage so that it can plan directly. This roadmap only has to capture the passages between rooms and the separations that obstacles create. The fine geometry is left to the physics losses.

Cost: the paper's Table II lists 14.3 to 18.4 s per scene for roadmap construction and queries.

### Step 3: Make training pairs with bounds

**In:** the roadmap. **Out:** M training samples (q_s, q_g, `T_lb`, `T_ub`).

Two nodes are chosen as a provisional start and goal, and each is moved to a random point inside its own free sphere. This perturbation does two jobs.

- It puts samples **near obstacles**, where the speed field changes and the physics losses have the most to learn. A sphere touches an obstacle at its edge by construction, so points near the sphere's rim are close to a wall.
- It produces pairs at **every range**, short and long, which exposes the global layout.

For a perturbed pair, the roadmap gives two numbers:

```
T_ub = (shortest path length along the roadmap) + (perturbation radius of q_s) + (perturbation radius of q_g)
T_lb = (shortest path length along the roadmap) − (perturbation radius of q_s) − (perturbation radius of q_g)
```

In words: the roadmap knows how far apart the two node centres are. The two points were moved away from those centres by at most a radius each, so the true value should lie within "roadmap distance, give or take the two radii".

The logic of the upper bound is easy to see. One valid route is: go back from q_s to its node centre, follow the roadmap, then go from the other centre to q_g. That route is no longer than `T_ub`, so the best route cannot be longer. The lower bound is the same argument run backwards (see Limitations for why neither is strict).

Example (toy numbers): the roadmap path between two nodes is 12.0 long and the radii are 0.4 and 0.3. Then `T_ub` = 12.7 and `T_lb` = 11.3.

The paper uses M = 50k pairs for its main results. Generating them takes well under a second (0.32 s for 50k in Table II).

### Step 4: Train the time field

**In:** the training pairs and the speed field. **Out:** a network T(q_s, q_g), one per scene.

The network takes a start and a goal configuration and outputs one number. From it, two more quantities are computed by automatic differentiation: the predicted speed S(q) = 1/‖∇T‖ (from the Eikonal relation) and the optimal directions u\*_s and u\*_g, which come from the gradients of T at the start and at the goal.

There are four loss terms. The first three come from TD-NTFields; the fourth is new.

**Loss 1: Eikonal, L_E.**

```
L_E = ( √( S*(q_s) / S(q_s) ) − 1 )²  +  ( √( S*(q_g) / S(q_g) ) − 1 )²
```

In words: at the start and at the goal, the speed implied by the network's slope must equal the true speed. The ratio is 1 when they agree, and the loss is the squared distance of its square root from 1.

Example (toy numbers): the true speed is S\* = 0.5. If the network's gradient has length 1.6, its implied speed is 0.625, the ratio is 0.8, and that end contributes (0.894 − 1)² ≈ 0.011. If the gradient has length 0.5, the field is too flat: the implied speed is 2, the ratio is 0.25, and the contribution is (0.5 − 1)² = 0.25. A field that is too flat is a field that underestimates travel time, the failure the paper is fighting.

This loss is an infinitesimal constraint. It says nothing about the value of T, only about its slope at single points.

**Loss 2: temporal difference, L_TD.**

```
L_TD = [ T(q_s, q_g) − Δt / S*(q_g) − T(q_s, q_g + u*_g · Δt) ]²
     + [ T(q_s, q_g) − Δt / S*(q_s) − T(q_s + u*_s · Δt, q_g) ]²
```

In words: move the goal one short step Δt along the optimal direction. The travel time must change by exactly what that step costs, Δt / S\*. The second line says the same for the start. This is the Bellman principle of optimality from dynamic programming: the value here equals the cost of one step plus the value at the place the step leads to. (The paper calls Δt a time step. Since it is divided by the speed, it acts as a short step length in the formula. This is our reading.)

Example (toy numbers): T(q_s, q_g) = 10.0, S\* at the goal is 0.5, Δt = 0.1. The step costs 0.2, so the network should say 9.8 at the shifted goal. If it says 9.5, the residual is 10.0 − 0.2 − 9.5 = 0.3 and the term is 0.09.

Why it is needed: L_E checks a tangent at a point. L_TD compares the values of T at two different points a finite distance apart, so it ties neighboring configurations together and prevents the network from fitting slopes locally while the values drift.

**Loss 3: normal alignment, L_N.**

```
L_N = (1 − S*(q_s)) · ‖ S*(q_s) · ∇T + ∇S*(q_s) / ‖∇S*(q_s)‖ ‖²     (gradients with respect to q_s)
    + the same term at q_g
```

Three pieces. ∇S\* / ‖∇S\*‖ is a unit vector pointing in the direction in which speed increases, that is, straight away from the nearest obstacle: the surface normal. S\* · ∇T is the gradient of T rescaled to unit length (when the Eikonal equation holds, ‖∇T‖ = 1/S\*). The loss is zero when the two unit vectors are exactly opposite. In words: next to an obstacle, travel time must rise straight into the wall, so that going downhill on T leads straight out of it.

The factor (1 − S\*) switches the term off in open space, where S\* = 1 and there is no nearby surface to align with. At S\* = 0.2 the weight is 0.8; at S\* = 1 it is 0.

**Loss 4: roadmap bounds, L_R.**

```
L_R = max(0, T(q_s, q_g) − T_ub)  +  max(0, T_lb − T(q_s, q_g))
```

In words: zero while the prediction stays between the bounds, and growing linearly once it leaves. With `T_lb` = 11.3 and `T_ub` = 12.7: a prediction of 12.2 costs nothing, 3.0 costs 8.3, and 15.0 costs 2.3. This is the only term that looks at the value of T over a long distance.

**The causality weight, L_C.**

```
L_C = exp( −λ_C · T(q_s, q_g) )
```

This is a weight, not a loss. It multiplies the others. Pairs with a small predicted travel time get a weight near 1; pairs with a large one get a weight near 0. Example (toy numbers): with λ_C = 0.5, a pair with T = 1 has weight 0.61 and a pair with T = 10 has weight 0.007.

Why: the true solution of the Eikonal equation spreads outward from the start in one direction, like a wave. The value at a far point depends on the values at nearer points and never the other way round. If the network tried to fit far pairs before the near ones are right, it would be fitting on top of wrong foundations. As the near field becomes right, T for mid-range pairs is reliable and their losses start to matter, and so on outward. This is a curriculum that emerges from the weight.

**The total loss.**

```
L = ( λ_E · L_E  +  λ_TD · L_TD  +  λ_N · L_N  +  λ_R · L_R ) · L_C
```

The four λ are balancing weights; the paper does not give their values. The authors point out that the bound loss and the causality weight fit together well, because both follow the principle of "learning smaller values before larger ones". A bound on a short trip is tight in relative terms and is learned first; bounds on long trips are enforced once the short ones hold.

| Loss | What it enforces | Scale |
|---|---|---|
| Eikonal L_E | The slope of T at start and goal matches 1/S\* | A single point |
| Temporal difference L_TD | T drops by the right amount over one short step | A short step |
| Normal alignment L_N | Near obstacles, T rises straight into the surface | A single point near a wall |
| Roadmap L_R | T stays between `T_lb` and `T_ub` | The whole scene |

**Network and training settings.**

| Item | Value |
|---|---|
| Architecture | TD-NTFields, with start and goal encoded into PirateNets blocks |
| Optimizer | AdamW |
| Epochs / batch size | 2,000 / 2,000; each epoch draws only one mini-batch from the dataset |
| Training pairs | 50k for the main results (10k to 200k tested) |
| Roadmap | 5,000 nodes per scene |
| Hardware | RTX 3090 GPU, Intel Core i9 (3.50 GHz × 8), 32 GB RAM |
| Loss weights, λ_C, Δt, `d_min`, `d_max`, layer sizes | Not stated |

### Step 5: Plan with sampling-based MPC

**In:** a start and a goal in the trained scene. **Out:** a path.

The simplest way to use T is gradient descent: step along −∇T until the goal is reached. The paper uses a sturdier scheme, sampling-based model predictive control (it cites MPPI and a cross-entropy variant). At each step:

1. Sample candidate actions from a Gaussian distribution.
2. Roll each candidate out and score it by the predicted travel time to the goal.
3. Weight the candidates with a softmax so that low-cost ones count most.
4. Execute the start of the best trajectory, then repeat from the new configuration (receding horizon).

Two reasons are given. A learned field is never perfect, and pure gradient descent can stall in a small dip; sampling many candidates looks past such dips. And the cost in step 2 can include other terms, such as a collision penalty or dynamics constraints, so the same loop fits into a larger control pipeline.

The paper does not give the number of samples, the horizon or the softmax temperature.

## Worked example

**Part 1. What the bound loss does.** Toy numbers for illustration, not from the paper. Two bedrooms share a wall. The only way between them is through the corridor, and the roadmap path between node A (sphere radius 0.4) and node B (radius 0.3) has length 12.0. A training pair is made by moving both points inside their spheres. We take the sphere radius as the perturbation radius.

| Quantity | Value |
|---|---|
| Upper bound `T_ub` | 12.0 + 0.4 + 0.3 = 12.7 |
| Lower bound `T_lb` | 12.0 − 0.4 − 0.3 = 11.3 |
| Prediction that leaks through the wall | T = 3.0, so L_R = 11.3 − 3.0 = 8.3 |
| Prediction inside the corridor | T = 12.2, so L_R = 0 |
| Prediction that is too pessimistic | T = 15.0, so L_R = 15.0 − 12.7 = 2.3 |

A PDE-only network can settle on T = 3.0, because the slope of T may still look right at both ends. With the bound loss that answer costs 8.3 and is pushed up toward the corridor distance. Inside the band from 11.3 to 12.7 the roadmap says nothing, and the Eikonal terms choose the value.

Now add the causality weight (λ_C = 0.1, also a toy value). Early in training the network predicts T = 3.0 for this pair, so its weight is exp(−0.3) ≈ 0.74 and the large bound violation is felt strongly. Once the prediction has risen to about 12, the weight is exp(−1.2) ≈ 0.30, and this long pair matters less than the short pairs around it. A far-apart pair that the network wrongly believes to be close is therefore corrected early and then left alone (our reading of how the two terms combine).

**Part 2. A real query from the paper.** One start–goal pair in a Gibson house, from the first floor to the third, across stairs, doors and narrow passages.

| Planner | Result | Planning time |
|---|---|---|
| NTFields, P-NTFields, TD-NTFields | No viable path | — |
| **H-NTFields** | Smooth path | 0.22 s |
| FMM (grid) | Path with some sharp turns | 0.98 s |
| RRT-Connect | Valid path | 3.33 s |
| LazyPRM | Valid path | 3.99 s |

![Figure 3. The query from the table in a three-floor house, cut open. Orange: H-NTFields. Yellow: RRT-Connect. Cyan: LazyPRM. Green: FMM. All four climb from the bottom floor to the top floor; the earlier neural fields produce no path here. (From the paper.)](fig2.jpg)

In Figure 3, follow the colored tubes from the lower left: they cross the ground-floor room, turn up the staircase in the middle, loop through the kitchen level, and climb again to the attic. The four paths stay close together, which says the learned field found the same route as the classical planners. Where they differ is time.

This is the case the method was built for. The start and goal are many rooms apart, so the three PDE-only fields fail, and the classical planners need seconds because the path is long.

## Results

**Setup.** The benchmark is 18 Gibson indoor scenes. Each has three floors, up to 19 rooms and about 700 m², with long corridors and narrow passages. Every scene gets 100 random start–goal pairs, 1,800 queries in total. Metrics are success rate (SR), path length and planning time; time and length are reported only for successful queries. Sampling-based planners have a 10 s limit. Neural fields run on an RTX 3090 GPU and classical planners on the CPU, all with the same KD-tree collision checker.

**Ablation: which signal does what** (all three trained on the same 50k pairs; mean ± standard deviation)

| Variant | SR | Time (s) | Path length |
|---|---|---|---|
| **Full H-NTFields** | **90.8%** | 0.115 ± 0.071 | 0.72 ± 0.46 |
| Roadmap only | 68.5% | 0.105 ± 0.071 | 0.77 ± 0.52 |
| PDE only | 60.0% | 0.089 ± 0.053 | 0.68 ± 0.46 |

![Figure 2, panel "Roadmap only". The field of a network trained with the bound loss alone. The contours are smooth rings around the goal (white dot) and their overall layout is right, but the color map is blurry: the dark bands that mark walls in the other panels are missing. (From the paper.)](fig6.jpg)

The roadmap-only panel above explains its 68.5%. The network knows roughly how far everything is from the goal, so the rings are in the right places. But it has no speed field, so nothing tells it where exactly the walls are, and a path that follows this field cuts corners into obstacles. Its paths are also the longest of the three (0.77).

**Against other planners** (mean ± standard deviation)

| Method | SR | Time (s) | Path length |
|---|---|---|---|
| NTFields | 27.2% | 0.076 ± 0.053 | 0.75 ± 0.94 |
| P-NTFields | 37.2% | 0.076 ± 0.064 | 0.74 ± 0.85 |
| TD-NTFields | 76.8% | 0.081 ± 0.051 | 0.72 ± 0.46 |
| **H-NTFields** | **90.8%** | 0.115 ± 0.071 | 0.72 ± 0.46 |
| RRT-Connect | 98.8% | 1.165 ± 1.876 | 0.71 ± 0.41 |
| LazyPRM | 99.7% | 0.496 ± 1.343 | 0.68 ± 0.38 |
| FMM | 99.0% | 0.822 ± 0.028 | 0.70 ± 0.46 |

**How many training pairs are needed** (roadmap fixed at 5,000 nodes)

| Training pairs | SR, H-NTFields | SR, PDE only | Data cost: sampling / roadmap (s) |
|---|---|---|---|
| 10k | 61.4% | 20.0% | 0.23 / 14.3 |
| 20k | 82.5% | 26.6% | 0.26 / 16.3 |
| 50k | 90.8% | 59.8% | 0.32 / 17.6 |
| 100k | 92.7% | 75.1% | 0.42 / 18.1 |
| 200k | 92.0% | 76.8% | 0.63 / 18.4 |

How to read these numbers:

- **Among neural fields the gain is large.** H-NTFields with 50k pairs beats TD-NTFields with 200k pairs by 14 points (90.8% vs 76.8%), and its success rate is 3.3× that of NTFields and 2.4× that of P-NTFields (the paper rounds both to 3×).
- **Classical planners are still more reliable.** RRT-Connect, LazyPRM and FMM solve 98.8–99.7%. H-NTFields fails on about one query in eleven; they fail on about one in a hundred.
- **The speed advantage is 4× to 10×** on average (0.115 s against 0.496–1.165 s), with the caveat that GPU and CPU are being compared.
- **Look at the ± column too.** RRT-Connect's time is 1.165 ± 1.876 s and LazyPRM's 0.496 ± 1.343 s: the spread is larger than the mean, so some queries take many seconds. H-NTFields varies by 0.071 s. FMM is the steadiest of all (± 0.028 s) because it always sweeps the same grid.
- **Why H-NTFields is slower than the older fields.** The authors' explanation: it succeeds on the hard multi-room queries that the others fail, and only successes are timed.
- **Data saturates early.** With 10k pairs H-NTFields (61.4%) already matches the PDE-only model at 50k (59.8%), and with 20k it exceeds the PDE-only model at 200k. Beyond 50k there is little gain; 200k is even slightly below 100k.
- **The supervision is cheap.** The roadmap costs 14–18 s per scene and sampling the pairs less than a second. The expensive part is training the network, as before.
- **Path lengths are about the same for everyone** (0.68–0.75), so the roadmap bounds do not make paths longer. The paper does not state the unit of length.

**Real robots.** A UR5e arm starts between a screwdriver and a can of chips in a packed cabinet and reaches the second shelf without touching anything; the path is generated in 0.07 s.

![Figure 5, first two frames. The cabinet task. Left (start): the gripper is deep in the upper shelf, between the orange screwdriver and the can of chips. Right: the arm has pulled back toward the front of the shelf. (From the paper.)](fig4.jpg)

![Figure 5, last two frames. The arm re-enters on the lower shelf and stops next to the red box (goal, right). (From the paper.)](fig8.jpg)

The cabinet is a narrow-passage problem in joint space: the arm must retract almost fully before it can go to another shelf, and a straight line between start and goal in joint space would sweep through the shelf board.

A Unitree B1 quadruped carrying a Z1 arm picks up a can from one table and places it on another, moving body and arm together to avoid chairs; the whole plan takes 0.15 s. The paper describes this system as a 10-DoF mobile manipulator.

![Figure 1, first two frames. The kitchen task. Left (start): the arm holds the can at the first table. Right: the robot walks between chairs with the arm raised. (From the paper.)](fig3.jpg)

![Figure 1, last two frames. The robot approaches the round target table past more chairs and sets the can down (goal, right). (From the paper.)](fig7.jpg)

Both are single demonstrations. They show that the same recipe works beyond a point moving through a house, in 6 or more joint dimensions, but they are not an evaluation.

## Limitations

- **One network per scene.** The authors state that cross-scene generalization is open. A new building means a new roadmap and a new training run.
- **Training cost is unclear.** The paper gives 2.7 minutes per epoch and 2,000 epochs. Taken literally that is about 90 hours per scene, so one of the two figures may mean something else. This is our arithmetic.
- **No guarantee.** There is no completeness property, and 9% of queries fail. The paper itself says the method complements classical planners and does not replace them.
- **Holonomic, static, geometric.** The Eikonal model assumes the robot can move in any direction from any configuration at the local speed. There are no dynamics and no moving obstacles, and the field is fixed once trained.
- **The bounds are heuristic.** A sparse roadmap overestimates true distances, so "roadmap distance minus radii" is not a strict lower bound, and near obstacles the speed is below 1, so travel time can exceed a distance-based upper bound. The paper does not discuss this. Our reading: it works because the loss is soft.
- **Many hyperparameters are missing.** The loss weights, λ_C, Δt, the speed thresholds, the network size and all MPC settings are not in the paper, and no code link is given. The paper also does not say what robot model moves through the Gibson houses.
- **No study of the roadmap itself.** The roadmap is fixed at 5,000 nodes. How sparse it can be before the bounds stop helping is not tested.
- **Loose ends in the text.** The UR5e is called 6-DOF in one place and 7-DOF in another. Roadmap overhead is "a few seconds" in the text but 14.3–18.4 s in Table II. The PDE-only result at 50k is 60.0% in one table and 59.8% in another. The paper has no Figure 4. The real-robot tests are single demonstrations without success rates.

## Questions you might have

**Q. If a roadmap already exists, why not simply plan on it?**
The roadmap is deliberately too sparse to be a good planner: its edges are long straight lines between sphere centres, and it knows nothing about clearance from walls. LazyPRM in the comparison is the "plan on a graph" option, and it is reliable but takes 0.5 s on average with a spread of 1.3 s. The learned field answers in about 0.1 s, gives a smooth continuous path, and can be queried for thousands of start–goal pairs in parallel on a GPU. The paper positions it as an amortized cost-to-go for repeated queries, not as a replacement for classical planners.

**Q. Why bounds? Why not use the roadmap distance as an exact label?**
Because the roadmap distance is not the right answer. It is a length along a coarse graph, while the target is an obstacle-aware travel time that slows down near walls. Regressing onto it would teach the network the roadmap's errors. A band leaves the exact value to the Eikonal losses. The roadmap-only ablation (68.5%, with the blurry field shown above) is what you get when the physics is missing.

**Q. The Eikonal equation is exact. Why does training on it alone fail in a big house?**
The equation is exact, but the loss only samples it at points, and it constrains slopes, not values. Many wrong fields have nearly correct slopes almost everywhere, for example a field that is right inside each room but inconsistent between rooms. The paper says PDE supervision cannot reliably propagate information over long horizons, and that denser sampling does not fix it: PDE-only training reaches 76.8% with 200k pairs and has flattened out by then.

**Q. How do the roadmap loss and the causality weight interact?**
The causality weight makes the network learn short trips first. The bound on a short trip is a narrow band, so it pins down the near field quickly. Longer trips get weight only as their predicted T becomes meaningful, and by then their bounds stop the field from collapsing. The authors report that the two together give a natural curriculum that stabilizes training; they do not show an ablation without the causality weight.

**Q. What does it cost to use this in a new scene?**
One roadmap (about 14–18 s), 50k sampled pairs (under a second), and one training run of 2,000 epochs. The training time is the open question (see Limitations). After that every query is a few network evaluations inside an MPC loop: 0.115 s on average in the Gibson houses on an RTX 3090.

**Q. Can T be used without the MPC planner?**
Yes in principle. T is a cost-to-go, so it can be followed by plain gradient descent, or used as a heuristic or sampling bias inside another planner. The paper only evaluates the MPC variant and says it is more robust than gradient descent. It gives no numbers for the alternatives.

## Practical lens

**Where it fits a parking stack.** Not in the slot maneuver, but one level above it. A multi-level indoor garage resembles a Gibson house: ramps instead of stairs, aisles instead of corridors, and one fixed map that is queried again and again. At garage scale an obstacle-aware travel time over (x, y) is a sensible global guide, much like the 2D grid heuristic that Hybrid A\* computes. A learned field answers any start–goal pair in a batch on the GPU. One concrete use is a Rural Postman global planner for parking roads (ITSC 2019), which needs travel costs between many points on the parking roads.

**What would break on a real car.**

- **Isotropy.** The Eikonal model lets the robot leave in any direction. To such a field a slot 50 cm to the side is "0.5 m away", while a car needs a multi-point maneuver. In narrow parking that gap is the whole difficulty, so the field would mislead the planner exactly where help is needed.
- **One network per map.** Every garage needs its own training, and a field trained on an empty garage knows nothing about today's parked cars.
- **Failure rate.** One failure in eleven is far from what a parking stack can accept, so a classical planner must stay in the loop.

**What you could try in a week.** Borrow the training trick, not the Eikonal model. For a car, both bounds are cheap. The Reeds-Shepp length ignores obstacles, so it can only underestimate: a lower bound. The cost of any path that a sampling-based parking planner actually found is an upper bound. In one parking map, sample a few thousand (start pose, slot) pairs, compute both bounds, and train a small MLP T(x, y, θ, slot) with the hinge loss L_R. Use it as the cost-to-go heuristic or to bias sampling toward low-T regions, and measure time to first solution against the plain Reeds-Shepp heuristic.

**Paper opportunity.** "A learned nonholonomic cost-to-go for parking, weakly supervised by Reeds-Shepp lower bounds and planner upper bounds." It extends the learned-sampling line from "where to sample" to "how far is it really", and it fills the gap this paper leaves for cars. Unlike the paper's bounds, both of these are strict, which would make the claim cleaner.

## Key terms

- **Eikonal equation**: ‖∇T‖ = 1/S; arrival time rises at a rate set by the local speed, like a spreading wavefront.
- **Travel-time field / cost-to-go**: a function giving the minimum time or cost from one configuration to another.
- **NTFields**: neural time fields, networks trained to satisfy the Eikonal equation without expert paths.
- **Physics-informed learning**: training a network by penalizing violations of a known equation instead of fitting labels.
- **Weak supervision**: training with loose information, here upper and lower bounds, instead of exact targets.
- **Sparse roadmap**: a small graph of collision-free nodes and edges that captures how regions of free space connect.
- **Causality weight**: a factor exp(−λ·T) that makes the network learn short travel times before long ones.
- **Sampling-based MPC**: control that samples many action sequences, scores them and executes the start of the best one.
