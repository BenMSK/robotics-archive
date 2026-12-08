> **TL;DR** RRT\*former replaces the random sampler of RRT\* with a small Transformer that reads the map (through a CNN) and the nodes sampled so far, and outputs the next sample point. Half of the samples stay uniform. On 500 random 2D maps it finds a first path with 79.7 tree nodes instead of 286.0 for RRT\*, and that first path is 12% shorter. Two things to keep in mind: plain RRT\* is still faster in wall-clock time (0.15 s vs 0.40 s), and after 18 s of optimisation RRT\* has the shorter path.

| At a glance | |
|---|---|
| **Task** | Shortest collision-free path for a point robot in 2D and 3D maps with obstacles |
| **Input → output** | Occupancy / cost map + the nodes sampled so far → the next sample point for RRT\* |
| **Core idea** | Treat sampling as next-token prediction: a Transformer encoder takes the sample history as its sequence and CNN map features as positional encoding, and regresses the next sample; mix with uniform sampling at ratio α |
| **Tested on** | About 500 random 2D maps (100 × 100, circular obstacles) and 500 random 3D maps (50 × 50 × 50, spheres); one TurtleBot3 run in Gazebo with a moving obstacle |
| **Headline result** | 2D: 79.70 nodes to the first path vs 286.04 (RRT\*) and 164.56 (NIRRT\*); initial cost 139.45 vs 159.00 (RRT\*) |
| **Code** | Released: github.com/fengmingyang666/RRTformer |

## Why this paper

This is the closest paper in this batch to learned-sampling parking planners. The question is the same as in the committed-trajectory distribution planner (IROS 2023) and LA3T\* (T-ASE 2025): a sampling-based planner wastes most of its samples, so let a network say where to sample, and keep the planner around it for safety and completeness.

What is different is *what the network looks at*. Most learned samplers look at the map once and paint a "promising region". This one also looks at the tree it has built so far, and it is asked again at every iteration. If a neighbour's car pulls into the aisle halfway through planning, the next query already sees it.

The paper is short and the experiments are simple (a point robot among circles), so it is an easy read. Its tables also contain two results that the text passes over, and both matter for anyone who wants to build on it.

## Before you read

- **RRT\*.** A tree grows from the start. Each iteration: sample a point, find the nearest tree node, step from that node toward the sample by a fixed step size, and add the new node if the short segment is collision-free. RRT\* then *rewires*: it checks whether nearby nodes would get a shorter path through the new node and reconnects them. With enough samples the path converges to the shortest one.
- **Uniform sampling and why it is wasteful.** Plain RRT\* draws samples uniformly over the whole map. Most of them land in places that cannot be on a good path. All "learned sampling" work tries to move samples toward the useful places.
- **Transformer encoder and attention.** A Transformer takes a sequence of items (tokens). Each layer lets every token look at all the others and take a weighted average of them; the weights are computed by the *attention* formula from how well tokens match. It was built for sentences, where a word's meaning depends on distant words.
- **Positional encoding.** Attention by itself has no notion of order or location. A positional encoding is an extra vector added to each token that says where it is. In a language model it is the word's index; here it carries spatial and map information.
- **NRRT\* and NIRRT\*.** The two learned baselines. Neural RRT\* uses a CNN on the map image to predict a region where the optimal path probably lies, before planning starts. Neural Informed RRT\* uses PointNet on a point cloud of the free space and combines the predicted region with the informed-set ellipse of Informed RRT\*.

## The problem

| Approach | How it guides sampling | Where it falls short (according to the paper) |
|---|---|---|
| Uniform (RRT\*) | Not at all | Many useless samples in cluttered maps |
| Hand-made heuristics (Informed RRT\*, potential fields) | An ellipse, or attraction to the goal and repulsion from obstacles | Have to be designed by hand; hard to adapt to new or complex environments |
| Region predictors (NRRT\* with CNN, NIRRT\* with PointNet, Motion Planning Transformers) | Predict a sampling region from the map | The region is set before sampling begins and is not updated as sampling proceeds |
| MPNet | An MLP takes the encoded environment and earlier points and predicts the next point | MLPs handle long sequences poorly, so long paths are hard |
| NEXT | Reinforcement learning of exploration directions | Needs a grid encoding of the whole workspace and learns to perceive it instead of reading it directly |
| Sampling dictionaries with a Transformer (Johnson et al.) | Predicts a distribution region for each sample | Adjusts the distribution only; does not give the exact sample point |

The paper's formal problem is ordinary shortest-path planning. A path P = {x_0, …, x_n} must have every node and every straight segment between consecutive nodes in free space, with x_0 the start and x_n the goal. Its cost is the summed Euclidean length:

```
Cost_P = Σ_{i=1..n}  sqrt( Σ_{j=1..d} ( x_i(j) − x_{i−1}(j) )² )
```

In words: add up the straight-line lengths of the segments; d is 2 or 3. For the path (0,0) → (3,4) → (6,8) the cost is 5 + 5 = 10.

Two more definitions set up the method. The obstacle set may change at every step, `ΔX_obs = f(Env(t), t, x_t)`, where f stands for whatever the sensors report at time t from the robot's position; in a static map the change is zero. And the thing to design is a sampler that uses both the current map and the tree so far:

```
x_next = Sampler( f, X_tree(t) )
```

In words: the next sample is a function of the latest obstacle information and of all nodes sampled before time t.

## Key idea

A language model predicts the next word from the words so far. RRT\*former predicts **the next sample from the samples so far**, with the map as context. The nodes already in the tree are the "sentence", the CNN features of the map tell the model what the world looks like around each node, and the output is one point in space. RRT\* then does what it always does with a sample: nearest node, steer, collision check, rewire.

**An analogy.** Think of the autocomplete on a phone keyboard. It looks at what you have typed and at the context and suggests the next word, which is usually what you wanted. But if you only ever tap the suggestion you can end up going round in circles, so now and then you type a word yourself. In RRT\*former the suggestion is the Transformer's sample, typing a word yourself is a uniform random sample, and α is how often you do that.

| | Region predictors (NRRT\*, NIRRT\*) | RRT\*former |
|---|---|---|
| Network input | The map (image or point cloud), start, goal | The map **and** the nodes sampled so far |
| Network output | A region to sample from | One point: the next sample |
| When it is called | Before sampling begins (as the paper describes them) | At every non-uniform sampling step |
| Reaction to map changes | Only if the region is recomputed | Built in: each call uses the current map |

## How it works

```flow
1. Build training data | 8,000 random maps, each solved with A\*. Every prefix of a path becomes one example: first n nodes → node n+1.
2. Extract map features | Three 3×3 convolutions turn the cost map into a 64-channel feature map of the same size.
3. Encode the history | Past sample nodes are padded, embedded to 64 dimensions and combined with the map features as positional encoding.
4. Predict the next sample | Six Transformer encoder layers output one point in 2D or 3D.
5. Mix with uniform sampling | With probability α = 0.5 ignore the network and sample uniformly.
6. Run RRT\* | Nearest, steer by step size 4, collision check, rewire. Stop when a sample lands close enough to the goal.
```

![Figure 1. The sampler. Top: the feature extractor, three convolutions (16, 32, 64 channels) applied to the 2D map or 3D voxel map, producing a feature map of the same size. Bottom right to left: the previous samples (blue dots, start in green) are combined with the map features through positional encoding, pass through N Transformer encoder layers, and a new sample (red dot) comes out. Bottom left: the condition validator checks whether the new sample is close to the goal; if not, the sample is appended to the history and the loop repeats. (From the paper.)](fig1.jpg)

### Step 1: Build training data

The authors generate 8,000 random environments and compute the optimal path in each with A\*. From each path they cut training examples of the form

```
( first n nodes of the A* path,  node n+1 of the A* path,  map at step n )
```

In words: given the beginning of an optimal path and the map, the label is the next point of that path. A path with 20 nodes gives up to 19 such examples.

The loss is the mean squared error between the predicted and the true next node:

```
L_MSE = (1/N) · Σ_i ( x_new_i − x̂_new_i )²
```

N is the batch size. If the model predicts (52, 40) and the A\* path continues at (50, 44), that example contributes 2² + 4² = 20 before averaging. The CNN and the Transformer are trained together, end to end, so that the CNN learns to extract the features the Transformer needs.

Settings: Adam with learning rate 0.0001 (constant), batch size 256 in 2D and 128 in 3D, one RTX 3090. The number of epochs and the training time are not given.

Notice what the model sees in training: a clean, ordered prefix of an optimal path. At run time it will see the nodes of a growing *tree*, including branches from uniform samples that are nowhere near a good path. The paper does not discuss this gap.

### Step 2: Extract map features

The environment is a 2D or 3D cost map. It goes through three convolution layers (2D CNN or 3D CNN) with 3 × 3 kernels and padding 1, so the spatial size never changes. Figure 1 labels them Conv3-16, Conv3-32 and Conv3-64 with ReLU in between: the channel count grows 1 → 16 → 32 → 64. For a 2D map of size (1, height, width) the output is (d_model, height, width) with d_model = 64. Every cell of the map now has a 64-number description of its neighbourhood (three 3 × 3 layers see a 7 × 7 window): free space, an obstacle edge, a gap.

### Step 3: Encode the history

**Tokens.** The previous sampling nodes `X_tree` are the input sequence. Their number grows over time, so the sequence is padded to a fixed maximum length (the value is not given). Each node, 2 or 3 coordinates, is mapped by one linear layer to a 64-dimensional vector.

**Positional encoding.** This is where the map enters. The paper says the CNN features are used as the input of the positional encoding and are "encoded using sine and cosine functions with different frequencies", and gives for 2D:

```
PE(x, y, 2i)   = sin( x / 10000^(2i / d_model) )
PE(x, y, 2i+1) = cos( y / 10000^(2i / d_model) )
```

Here (x, y) is the position and i indexes pairs of the 64 dimensions. In words: even dimensions carry sine waves of the x coordinate and odd dimensions cosine waves of the y coordinate, with wavelengths that get longer as i grows, so nearby positions get similar codes and distant ones different codes. For a node at (30, 70): at i = 0 the pair is sin(30) ≈ −0.99 and cos(70) ≈ 0.63; at i = 16 the divisor is 10000^0.5 = 100 and the pair is sin(0.3) ≈ 0.30 and cos(0.7) ≈ 0.76.

As printed, the formula depends only on the coordinates, and the paper does not show how the CNN feature values are combined with it. Our reading of the text and Figure 1 is that each node token receives a code that reflects both where it is and what the CNN found there, and that this sum is what the encoder sees. The released code would settle it.

### Step 4: Predict the next sample

Only the encoder half of the Transformer is used: 6 layers, d_model = 64, 6 attention heads. The model has 0.52M parameters in 2D and 0.56M in 3D, which is small. (A side remark of ours: 64 is not divisible by 6, which a standard multi-head attention layer requires, so the code must differ from the stated numbers in some detail.)

The core operation is attention:

```
Attention(Q, K, V) = softmax( Q · Kᵀ / sqrt(d_k) ) · V
```

Q (queries), K (keys) and V (values) are three linear transformations of the token vectors, and d_k is the key dimension. In words: every node asks a question (its query), every node offers a label (its key), the dot product scores how well they match, the softmax turns the scores into weights that sum to 1, and each node's output is the weighted average of the others' values. A two-token example: if the scores from one node to two others are 2 and 0, the weights are about 0.88 and 0.12, so its output is 88% of the first node's value and 12% of the second's.

This is how one node can take into account where *all* earlier nodes are and what the map looks like around them, however long the sequence is. After the attention and fully connected layers, the output is a single vector of size 2 (or 3): the new sample. The paper does not say how the sequence of token outputs is reduced to that one point, or how the goal position is given to the model.

The output is a point, not a distribution. Given the same map and the same tree, the model proposes the same sample.

### Step 5: Mix with uniform sampling

The mixed sampler (the paper's Algorithm 3) is three lines:

```
draw r uniformly in [0, 1]
if r ≤ α:  x_rand = uniform sample over the space
else:      x_rand = Transformer( X_tree, Conv(Env) )
```

α is the probability of a uniform sample. α = 1 is plain uniform sampling, α = 0 uses only the network, and the experiments use α = 0.5. The paper gives two reasons for keeping uniform samples: they preserve probabilistic completeness (stated, not proved), and they keep the search exploring regions the model overlooks.

![Figure 2. Trees for three values of α on the same 2D map (top) and 3D map (bottom). Left, α = 1 (uniform only): blue nodes everywhere. Middle, α = 0.5: far fewer nodes, a mix of blue (uniform) and orange (network) by our reading of the legend. Right, α = 0 (network only): the nodes lie almost exactly on the green path. Start is green, goal is purple, obstacles are red. (From the paper.)](fig2.jpg)

### Step 6: Run RRT\*

The rest is the paper's Algorithm 1, standard RRT\*:

1. Update the obstacle set with what the sensors report: `X_obs ← X_obs ∪ ΔX_obs`.
2. Get `x_rand` from the mixed sampler.
3. Find the nearest tree node and steer from it toward `x_rand` by at most the step size ε to get `x_next`.
4. If the segment is collision-free, add `x_next` and rewire the nearby nodes.
5. Repeat until the goal is in the tree; then read off the path.

The network's output is therefore only a *direction to extend toward*. A bad proposal costs one collision check and can never put an invalid node into the tree.

**Condition validator.** A sequence model needs a rule for when to stop generating; a language model uses a stop token or a length limit. Here the rule is geometric: if the new sample is within a threshold distance of the goal, sampling stops and the path is output. The threshold is not given.

**Experimental settings.** Step size 4 on the 100 × 100 map (and the same in 3D). The paper lists the "rewire radius" as 0, which taken literally would switch rewiring off; yet the reported path cost does improve during 18 s of optimisation, so the value must mean something else in the code. The paper does not explain it.

## Worked example

**Part 1. Two iterations on a 100 × 100 map.** Toy numbers for illustration, not from the paper. Step size 4 and α = 0.5 as in the paper.

| Iteration | What happens |
|---|---|
| State | The tree holds the start (5, 5) and two nodes, (8.2, 7.4) and (11.5, 9.7). The goal is at (90, 90). |
| 1: draw | r = 0.73 > 0.5, so the Transformer is used. The map goes through the CNN, the three nodes become three tokens, and the model outputs x_rand = (15.0, 12.0). |
| 1: steer | The nearest node is (11.5, 9.7), 4.19 away. Stepping 4 units toward the sample gives x_next = (14.84, 11.90). |
| 1: check | The segment is free. The node is added, and the history now has four nodes. |
| 2: draw | r = 0.21 ≤ 0.5, so a uniform sample is drawn: (62, 80). |
| 2: steer | The nearest node is (14.84, 11.90). A 4-unit step toward (62, 80) gives a new node off to the side of the main branch. |
| Later | The next Transformer call sees five nodes, including the side one. If a circle blocks the direct line, the map features around the newest nodes are what lets the model propose a point that goes around it. |

**Part 2. What α does, from the paper.** Figure 2 and Table I show the same story on real runs. The numbers are averages over the 500 random 2D maps.

| α | Average nodes | Success rate (%) |
|---|---|---|
| 0 (network only) | 47.02 | 84.14 |
| 0.5 (mixed) | 79.70 | 100.00 |
| 1 (uniform only) | 275.14 | 100.00 |

With the network alone the tree is tiny, 47 nodes, but one planning problem in six is not solved. With uniform sampling alone everything is solved at almost six times the nodes. The 50 / 50 mix solves everything with 79.70 nodes, 71% fewer than uniform.

The paper explains the failures at α = 0 by "reduced randomness": focusing on the current map and prior nodes, the model may overlook regions. Our reading goes one step further. The model is deterministic, so if its proposed extension collides, the tree does not change and the next call gets the same input and returns the same blocked proposal. Without a uniform sample to add a new node somewhere, the search cannot move on. The paper does not say how many iterations are allowed before a run counts as a failure.

## Results

**Setup.** About 500 random 2D scenes (100 × 100, 16–20 circular obstacles, radii from 0 to 12) and about 500 random 3D scenes (50 × 50 × 50, 6–10 spherical obstacles). Baselines: RRT\*, NRRT\* and NIRRT\*; for the two learned baselines the authors use the PointNet model provided with the NIRRT\* paper. Metrics, all averaged over the scenes: **Time** to find the first path, **Nodes** in the tree at that moment, **Iterations** needed, **Initial cost** (length of the first path) and **Final cost** (length after 18 s of further optimisation).

**Effort to find the first path (2D / 3D)**

| Method | Time (s) | Nodes | Iterations |
|---|---|---|---|
| RRT\* | **0.15 / 0.04** | 286.04 / 86.45 | 335.19 / 98.09 |
| NRRT\* | 0.80 / 0.72 | 202.45 / 35.99 | 314.91 / 54.19 |
| NIRRT\* | 1.37 / 1.44 | 164.56 / 35.49 | 211.96 / 53.12 |
| RRT\*former | 0.40 / 0.29 | **79.70 / 16.65** | **159.22 / 36.81** |

**Path length (2D / 3D)**

| Method | Initial cost | Final cost after 18 s |
|---|---|---|
| RRT\* | 159.00 / 105.26 | **128.67 / 77.71** |
| NRRT\* | 151.53 / 98.49 | 132.47 / 79.16 |
| NIRRT\* | 147.13 / 97.67 | 132.10 / 80.26 |
| RRT\*former | **139.45 / 94.82** | 129.36 / 78.27 |

![Figure 3 (a) and (b), 2D. Left: each dot is one map; x is the initial path length of NRRT\*, y that of RRT\*former. Most dots lie below the diagonal, so RRT\*former's first path is usually shorter. Right: average path cost against time after the first path is found. Orange (RRT\*former) starts lowest and flattens early; black (RRT\*) starts highest, drops fast and meets orange near the end; gray (NRRT\*) and blue (NIRRT\*) stay above. (From the paper.)](fig3.jpg)

![Figure 3 (c) and (d), 2D. One value per test map. Left: number of nodes when the first path is found; orange (RRT\*former) forms a low band under black (RRT\*), gray (NRRT\*) and blue (NIRRT\*). Right: time to the first path; here black (RRT\*) is the lowest band, orange sits above it with spikes of several seconds, and blue is highest. (From the paper.)](fig4.jpg)

How to read these numbers:

- **Sample efficiency is the real win.** To get a first path RRT\*former needs 72% fewer nodes than RRT\* in 2D (79.70 vs 286.04) and 81% fewer in 3D (16.65 vs 86.45). Against the best learned baseline, NIRRT\*, it needs about half the nodes (52% and 53% fewer).
- **Wall-clock time: faster than the learned baselines, slower than RRT\*.** 0.40 s against 0.80 s and 1.37 s in 2D. But plain RRT\* takes 0.15 s in 2D and 0.04 s in 3D. The paper's text says the method "significantly shortens the time" compared with RRT\* as well; its own table and Figure 3 (d) and (h) say the opposite. Dividing time by iterations (our arithmetic) gives about 2.5 ms per iteration for RRT\*former against 0.45 ms for RRT\* in 2D, and 7.9 ms against 0.41 ms in 3D. A network call costs more than the samples it saves, at least for a point robot where a collision check is nearly free.
- **The first path is shorter.** 139.45 against 159.00 for RRT\* in 2D (12% shorter) and 94.82 against 105.26 in 3D (10% shorter). The model was trained on A\* paths, so its samples lie near short routes.
- **After 18 s, plain RRT\* is best.** Final cost 128.67 against 129.36 in 2D and 77.71 against 78.27 in 3D. The paper acknowledges the final cost is "slightly higher" than RRT\*'s. NRRT\* and NIRRT\* end clearly worse (about 132 in 2D). So the abstract's "improvements in optimality" is true of the initial path, not of the converged one.
- **No spread is reported in the table.** Figure 3 (c) and (d) show that per-map values vary a lot; RRT\*former's time has spikes above 4 s on a few maps (plot reading).

![Figure 3 (e) and (f), 3D. Same plots as (a) and (b) for the 3D maps. Left: initial path length, NRRT\* on x and RRT\*former on y. Right: cost against time; orange (RRT\*former) starts lowest, but black (RRT\*) drops below the learned baselines within about 2.5 s and joins orange (plot reading). (From the paper.)](fig5.jpg)

![Figure 3 (g) and (h), 3D. Left: nodes to the first path per map; orange is the lowest band. Right: time to the first path per map; black (RRT\*) is lowest, orange slightly above, and the two learned baselines sit around 1.0–1.5 s. (From the paper.)](fig6.jpg)

One more mismatch, from reading the plot: in Figure 3 (h) the gray NRRT\* curve lies *above* the blue NIRRT\* curve, at roughly 1.2–1.5 s against 1.0 s, while the table gives NRRT\* 0.72 s and NIRRT\* 1.44 s in 3D. One of the two is mislabelled or the table entry is wrong; we cannot tell which.

**Gazebo demonstration.** The model trained on random 2D maps with circular obstacles is used, without retraining, for a TurtleBot3 Burger in a 5 m × 5 m room with four static 1 m × 1 m obstacles and one moving 0.4 m × 0.4 m obstacle. The room is mapped to a 100 × 100 cost map (5 cm per cell), the path is generated in pixel space, mapped back to metres and sent to the robot through ROS. The robot goes from (−1 m, 0 m) to (−5 m, 3 m).

![Figure 4. Gazebo run at 1 s, 6 s and 9 s. Top row: the SLAM map with the planned path in red and the robot's sensing region in purple. Bottom row: the simulated room, with four brown static boxes and the white moving obstacle. The red path differs from one snapshot to the next while the white obstacle moves. (From the paper.)](fig7.jpg)

The robot reaches the goal without collision. There are no numbers for this experiment: no replanning time, no comparison with another planner.

## Limitations

The authors name only future work: higher-dimensional spaces and robot kinematics. What we notice:

- **A point robot with straight-line steering.** No heading, no curvature limit, no robot shape. Obstacles are circles and spheres on small maps. There is no narrow-passage or maze test, which is where sampling guidance matters most.
- **Slower than RRT\* in time.** See above. The advantage is in nodes and iterations, which only turns into time when each iteration is expensive.
- **No better at convergence.** RRT\* has the lowest final cost in both 2D and 3D.
- **No ablation of the main idea.** The claim is that the *history of samples* helps. There is no run with the history removed (map only) or the map removed (history only), so the tables cannot say which part earns the gain.
- **Training and run-time inputs differ.** Trained on ordered prefixes of A\* paths, used on unordered tree nodes that include uniform samples.
- **Deterministic output.** A regression to one point gives no measure of confidence and no diversity. The 84.14% success at α = 0 is the visible symptom.
- **Completeness and optimality are asserted, not shown.** The α-mixture argument is standard but the paper gives no proof, and the "rewire radius 0" setting is unexplained.
- **Baseline fairness.** The learned baselines use a PointNet model "as provided" by another paper; whether it was retrained on these maps is not stated.
- **The dynamic claim rests on one qualitative run.** The title and abstract say "dynamic environments"; the evidence is three snapshots in Gazebo.
- **Missing details.** Maximum sequence length, goal threshold, how the goal is given to the model, the hardware used for timing, training time, and the project website URL (the sentence that should contain it ends in a blank).
- **Venue.** The PDF carries no conference name; "IROS" comes from the arXiv comment "Accepted to IROS".

## Questions you might have

**Q. It needs a quarter of the nodes. Why is it slower than RRT\*?**
Because each learned sample is expensive and each RRT\* iteration here is cheap. A uniform sample costs almost nothing, and a collision check against a handful of circles is a few distance computations. Half of RRT\*former's iterations run a CNN over the whole map and a 6-layer Transformer over the node sequence. By our arithmetic from the table, an average iteration costs about 2.5 ms in 2D against 0.45 ms for RRT\*. The trade would look different with a costly collision check or steering function, but the paper does not test that.

**Q. Why does the network alone fail in 16% of the maps?**
The paper's answer is that without randomness the model can overlook regions that the solution needs. Our reading adds a mechanism: the output is a single deterministic point, so a proposal that collides will be proposed again, since nothing in the input has changed. A uniform sample adds a node somewhere else, the input changes, and the model gets unstuck. This is why α = 0.5 restores 100% success.

**Q. How is this different from NRRT\* and NIRRT\*?**
Those networks answer "which part of the map is promising?" and RRT\* then samples inside that region. Their input is the map with start and goal. RRT\*former answers "given the map and every node sampled so far, what is the next point?" It is called at each sampling step and outputs a point, not a region. In the experiments this shows up as roughly half the nodes of NIRRT\* and a shorter first path.

**Q. Does looking at previous samples really help?**
The paper argues that it should, and the overall numbers are good, but it never isolates the effect. A model that saw only the map and the latest node might do as well; there is no such ablation. This is the first thing we would check with the released code.

**Q. Is the planner still complete and asymptotically optimal?**
The paper says the uniform share α is there "to ensure the probabilistic completeness", and gives no proof. Our informal reading: with α > 0 every region still receives uniform samples at a fixed rate, so the usual RRT\* arguments are not broken, only slowed by a constant factor. The cost-versus-time curves in Figure 3 are consistent with continued convergence.

**Q. How does it handle a moving obstacle?**
There is no special mechanism. The obstacle set is updated from the sensors at each iteration, the CNN is run on the current map inside each learned sampling step, and so each new sample is conditioned on the latest map. The paper demonstrates this once in Gazebo and reports no timing, so how fast it reacts is unknown.

**Q. What would I need to run this myself?**
The code is on GitHub. The model is small (about 0.5M parameters) and was trained on one RTX 3090 with A\* paths from 8,000 random maps, which are cheap to generate. For your own maps you would need to regenerate that dataset at your map size and choose the values the paper leaves out.

## Practical lens

**Where it fits a parking stack.** It sits in the same slot as the sampler of those learned-sampling parking planners: a network proposes samples, the sampling-based planner validates them, and a share of uniform samples keeps the guarantees. Two points of comparison are concrete. First, their α is a fixed 0.5 for every map and every moment. LA3T\* makes that share follow the network's confidence, and Table I here is a small, clean illustration of why a fixed value is a compromise: α = 0 is the most efficient setting whenever it works (47 nodes) and fails in 16% of maps. Second, their network conditions on the tree built so far and is asked again at every step, instead of predicting once where good trajectories lie. That is the new idea worth testing.

**What would break on a real car.**

- **State space.** Samples are (x, y) points joined by straight lines. Parking planners work with poses and continuous-curvature connections. A sample without a heading is of limited use for a parking manoeuvre, and A\* shortest paths as labels would teach the model to hug obstacle corners, which a car cannot do.
- **Per-sample cost.** A CNN over the full map at every learned sample is affordable at 100 × 100. A parking lot at a useful resolution is far larger. On the other hand, an iteration with continuous-curvature steering and a vehicle-footprint collision check costs much more than a point-robot step, so saving nodes would be worth more than it is in this paper. Which effect wins has to be measured.
- **Deterministic proposals in narrow spaces.** In a narrow aisle most extensions collide. A model that repeats its proposal after a collision would lean entirely on the uniform half.
- **One goal point.** The stop rule is "a sample near the goal". With a target tree the thing to reach is a set of pre-built paths, not a point.

**What you could try in a week.** Use their released code as is on 2D occupancy maps of real parking lots, with (x, y) labels taken from an existing parking planner's paths instead of A\*. Then run the two experiments the paper lacks: (1) an ablation with the history cut down to the latest node, to see whether the tree history matters; (2) three mixing rules, fixed α = 0.5, α = 0, and a ratio that rises after consecutive collisions, to see how much of the 84% → 100% gap a simple adaptive rule recovers at fewer nodes. Report time as well as nodes.

**Paper opportunity.** A history-conditioned sampler that outputs a *distribution* instead of a point would give the confidence signal that an adaptive biasing ratio needs, and would remove the repeated-proposal failure. Combined with pose samples and a target tree (the sequence could include the target-tree nodes, so the model learns where the two structures can meet, which is the bidirectional structure that learned bidirectional samplers exploit), that is a natural next step from LA3T\* that this paper does not take. The evaluation should be in narrow, nonholonomic scenes, where this paper has no results at all.

## Key terms

- **RRT\***: a sampling-based planner that grows a tree toward random samples and rewires it so that the path converges to the optimum.
- **Rewiring**: reconnecting nearby nodes through a newly added node when that shortens their path from the start.
- **Transformer encoder**: a stack of self-attention and feed-forward layers that lets every item of a sequence use information from all the others.
- **Attention**: a weighted average over tokens whose weights come from how well a query matches each key.
- **Positional encoding**: a vector added to each token to tell the model where it is; here it carries spatial and map-feature information.
- **Randomization ratio α**: the probability that a sample is drawn uniformly instead of from the Transformer (0.5 in the paper).
- **Condition validator**: the stop rule; sampling ends when a new sample is within a threshold distance of the goal.
- **Initial cost / final cost**: the length of the first path found, and the length after 18 s of further optimisation.
