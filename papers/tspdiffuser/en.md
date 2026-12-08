> **TL;DR** TSPDiffuser plans a collision-free tour that visits many destinations on an obstacle map. A diffusion model, trained on about 100,000 solved synthetic maps, draws 5–30 rough candidate tours. Their points become a small roadmap around the likely solution, which is enough to compute the travel cost between every pair of destinations and solve the visiting order as a classic TSP. On five map types, including real city and indoor maps it never trained on, it reaches SPL of about 0.96–0.99 roughly 2–4× faster than a probabilistic roadmap (PRM) of similar quality.

| At a glance | |
|---|---|
| **Task** | Traveling salesperson path planning: visit all destinations on a 2D obstacle map in one closed, collision-free loop, as short as possible |
| **Input → output** | Obstacle map + destination set (128×128) → order of destinations and the stitched collision-free tour |
| **Core idea** | Use a diffusion model not as the planner but as a learned sampler: several generated tours become the nodes of a sparse roadmap |
| **Tested on** | 3 synthetic layouts, 30 city/street maps, 15 indoor maps; 100 instances each, 10 destinations (also 20, 50, 100) |
| **Headline result** | 100 destinations: SPL above 0.98 in about 10 s, where PRM needs nearly 50 s for the same level |
| **Code** | Not stated in the paper |

## Why this paper

Picture a robot that has to visit several places in one trip: a delivery robot dropping parcels at five desks in a cluttered office, a security robot checking ten points on a patrol, or a car that has to drive past a list of parking aisles. Two questions are tangled together. In what **order** should it visit the places? And what **collision-free path** connects each place to the next?

The order is a traveling salesperson problem (TSP), and fast TSP solvers exist off the shelf. But a TSP solver needs to know the cost of travelling between every pair of places, and in a map full of obstacles that cost is a path-planning problem in its own right. With 10 destinations there are 45 pairs; with 100 there are 4,950. If the obstacles change (a parked car moves, a pallet appears), all of those costs have to be recomputed. The paper argues that this all-pairs path planning, not the TSP itself, is the real bottleneck.

TSPDiffuser attacks exactly that bottleneck. It is also a clean example of an idea that matters for parking planning beyond the TSP: using a learned generative model to tell a sampling-based planner **where to put its samples**, while the classical graph search still guarantees that the final path is collision-free.

## Before you read

- **Traveling salesperson problem (TSP).** Given N places and the cost between every pair, find the shortest loop that visits each place exactly once and returns to the start. It is NP-hard in general, but practical solvers (the paper uses Google OR-Tools) give excellent answers for tens or hundreds of places in a fraction of a second. The catch: they need the full N×N cost table as input.
- **Probabilistic roadmap (PRM).** A sampling-based planner that scatters random points (nodes) over the free space, connects nearby pairs with straight edges whenever the segment is collision-free, and then answers queries with a graph search such as Dijkstra. Its big advantage here is that it is **multi-query**: build the roadmap once, then ask for the shortest path between any two destinations. Its weakness is that it must cover the whole free space, so good quality needs many nodes and many collision checks.
- **Single-query vs. multi-query planners.** RRT-style planners and most learned planners solve one start-goal pair at a time and explore the map again for every pair. For a TSP with N destinations that means about N²/2 separate runs. A multi-query planner builds one structure that serves all pairs.
- **Diffusion model at inference time.** A diffusion model generates data by starting from pure Gaussian noise and removing noise step by step with a learned network, until a clean sample appears. For trajectories, the "data" is a sequence of positions. The same trained model, run several times from different noise, gives several different plausible samples. That diversity is what this paper exploits.
- **SPL (success weighted by path length).** A navigation metric that folds success and path optimality into one number between 0 and 1. A failed instance scores 0; a solved one scores (reference length / your length), capped at 1. An SPL of 0.98 averaged over 100 instances means almost every instance was solved with a path almost as short as the reference.

## The problem

The task is called a **traveling salesperson path planning problem (TSPPP)**. The map is the square Ω = [−1, 1]², with a free region Ω_free. The destinations Ω_dst are points in Ω_free. A solution is a closed path that visits every destination, never enters an obstacle, and returns to its start. Quality has two parts: feasibility (no collision) and optimality (how close the length is to the shortest possible). The paper's goal is the best **trade-off between quality and computation time**, not raw scalability to thousands of destinations. It argues that a mobile robot rarely has hundreds of stops on one battery, but it may face a changed obstacle layout many times a day.

Existing options and where each falls short:

| Approach | How it handles a TSPPP | Where it fails |
|---|---|---|
| PRM + TSP solver | One roadmap over the whole free space, all-pairs shortest paths, then TSP | Quality needs many nodes; building the roadmap (collision checks) dominates the time |
| Learned single-query planners (e.g. neural planners, learned RRT samplers) | One learned query per destination pair | About N²/2 runs per map, each exploring again |
| Critical PRM (CPRM) | A network predicts "critical" regions; the roadmap samples there more often | Still a general-purpose roadmap; the learned map of critical regions is not specific to the tour |
| Diffuser (one generated path) | A diffusion model outputs one full tour directly | No guarantee the sample visits every destination or avoids every obstacle; one bad sample means failure |
| Learned TSP solvers | Learn the visiting order | Assume the cost table is already given, so they skip the hard part here |

The last row explains why the paper has no direct prior-work baseline: learned TSP solvers start where TSPDiffuser stops.

## Key idea

Train a diffusion model to sketch **whole tours** on a map. Do not trust any single sketch. Instead, draw several sketches, pour all their points into a roadmap, add the destinations and a few nodes hugging the obstacles that the sketches bumped into, connect each node to its K nearest neighbours when the segment is free, and run the ordinary pipeline (all-pairs shortest paths, then a TSP solver) on that small graph.

The diffusion model does what learning is good at: guessing where good tours tend to go. The graph search does what classical planning is good at: making sure the final path is actually collision-free and as short as the graph allows.

**An analogy.** You need to plan a delivery round through an unfamiliar town. Instead of surveying every street (PRM), you ask five local couriers to sketch, from memory, the route they would take. None of the sketches is perfect: one cuts through a building, another skips a stop. But overlaid on one map, they mark the handful of streets that matter, and you can plan precisely on just those streets.

| | Before (PRM + TSP) | Before (Diffuser) | TSPDiffuser |
|---|---|---|---|
| Where nodes go | Uniformly over all free space | Along one generated tour | Along M generated tours + destinations + obstacle boundaries |
| Who guarantees feasibility | Graph search | Nobody | Graph search |
| Main cost | Roadmap construction | Almost none | A few denoising passes + a small roadmap |
| Typical failure | Slow at high quality | Misses a destination or clips an obstacle | Falls back on K-NN and boundary nodes when sketches are wrong |

## How it works

```flow
1. Train on solved instances | About 100,000 synthetic Standard maps with near-optimal tours from PRM (3,000 nodes) + OR-Tools, each tour resampled to 256 steps.
2. Encode the instance | Binary and distance images of obstacles and destinations go through a U-Net into a 256-channel feature map.
3. Sample M tours | A 1D U-Net denoiser, conditioned on features read along the path, turns noise into M candidate tours in 5 denoising steps with distance-image guidance.
4. Build the roadmap | All tour points become nodes; destinations and obstacle-boundary nodes are added; edges join consecutive points and K nearest neighbours when collision-free.
5. All-pairs travel costs | Shortest paths on the roadmap between every pair of destinations fill the cost table.
6. Solve the TSP and stitch | OR-Tools picks the visiting order; the pairwise shortest paths are joined into the final tour.
```

![Figure 2. The whole pipeline on one instance with five destinations. (a) The problem: blue obstacles, red destinations. (b) Several tours generated by the diffusion model, one colour each; note how they all follow roughly the same corridors. (c) The roadmap built from those tours plus K-nearest-neighbour edges and nodes along obstacle outlines. (d) The final tour (black) found on that roadmap. (From the paper.)](fig2.jpg)

Figure 2 is the best single picture of the method. Panels (a) to (d) map onto Steps 2–6 below. Step 1 happens once, offline.

### Step 1: Train on solved instances

**What goes in.** The training set is about 100,000 instances of the **Standard** synthetic environment: 128×128 maps with twenty random 20×20 square obstacles and ten random destinations drawn from the largest obstacle-free area. All other environments in the paper are test-only, including the real-world city and indoor maps.

**Where the labels come from.** The "ground-truth" tour for each instance is (pseudo-)optimal, not truly optimal: the paper builds a PRM with 3,000 nodes (using the adaptive connection radius from Karaman and Frazzoli's PRM\*), computes all destination-to-destination costs on it, and solves the TSP with OR-Tools. So the model learns to imitate a strong but slow classical planner.

**Fixed length.** Each tour is a closed loop of varying length. To stack tours into mini-batches, the paper repeats each ground-truth path (goes around the loop again) until it has more than 256 steps, then trims it to exactly 256. A training sample is therefore τ = (p_1, …, p_256), a sequence of 256 positions in [−1, 1]².

**Training.** The encoder (Step 2) and the denoiser (Step 3) are trained end-to-end with the standard DDPM recipe for 300 epochs, batch size 32, AdamW optimizer, cosine-annealed learning rate. Training uses I = 500 noise levels.

The standard DDPM recipe, in words: take a clean tour τ⁰, pick a random noise level i, mix in Gaussian noise to get τⁱ, and train the network ε_θ to predict the noise that was added. The loss is the squared error between the true noise and the predicted noise. The paper refers to Ho et al. for this and does not restate the loss; it is the textbook version.

### Step 2: Encode the instance

![Figure 3. The model. Left: the instance is turned into four images (obstacle and destination masks, and their distance transforms) and encoded by a U-Net into a feature map. Middle: for each point p_t of the noisy path, the feature vector F(p_t) at that location, the denoising step i and the position itself are concatenated. Right: the denoising network turns the noisy path into a less noisy one, p_t^(i−1). (From the paper.)](fig3.jpg)

**What goes in.** Four 128×128 images (left of Figure 3):

- a binary obstacle mask and a binary destination mask,
- the **distance transform** of each: an image whose pixel value is the distance to the nearest obstacle (or nearest destination).

Why distance images? A binary mask says "obstacle here or not". A distance image tells every pixel how far away the nearest obstacle or destination is, which gives a smooth signal the network can use even when a path point is not exactly on an obstacle edge. The same distance images are reused for guidance in Step 3.

**What happens.** The four images are stacked and passed through a fully convolutional U-Net built from four encoding and four decoding layers of a VGG backbone. The output is a feature map F with d = 256 channels at every location.

**What comes out.** For any position p, F(p) ∈ ℝ²⁵⁶ is a local description of "what is around here": is there an obstacle nearby, a destination nearby, a gap between two blocks. Reading F at a point is a lookup, so it costs almost nothing per denoising step. The encoder runs once per instance.

### Step 3: Sample M tours with the diffusion model

**The denoiser.** The noise estimator is a 1D U-Net (convolution along the path, as in Diffuser) with residual blocks and self-attention. At step i, its input is a sequence of 256 rows, one per path point. Row t is the concatenation of:

- the current noisy position pₜⁱ (2 numbers),
- the denoising step i, turned into a 16-dimensional vector by a Fourier (sinusoidal) encoding,
- the feature vector F(pₜⁱ) read from the map at that position (256 numbers).

So each row has 2 + 16 + 256 = 274 numbers. The important design choice is that the map features are read **at the current position of each point** and re-read at every step. As a point moves during denoising, it "sees" what is around its new location. This is how the network is conditioned on the map without a separate image-to-sequence attention module.

**One denoising step (Eq. 1 and 2).** Each step draws the next, cleaner path from a Gaussian:

```
p_θ(τ^(i−1) | τ^i) = N( τ^(i−1) ; μ_θ(τ^i, i), Σ^i )

μ_θ(τ^i, i) = (1 / √α_i) · ( τ^i − β_i / √(1 − ᾱ_i) · ε_θ(τ^i, i, F(τ^i)) )
```

- τⁱ is the whole noisy path at step i; τ⁰ is the clean path.
- ε_θ is the network's guess of the noise inside τⁱ.
- α_i, β_i = 1 − α_i and ᾱ_i (the product of all α up to i) come from the fixed noise schedule; Σⁱ is the fixed variance of that step.

In words: subtract the predicted noise (scaled by the schedule), rescale, and add a little fresh noise. Repeat until i = 0.

A tiny numeric example (toy numbers for illustration, not from the paper). Take one coordinate of one path point, x = 0.30, at a step with α_i = 0.9, β_i = 0.1, ᾱ_i = 0.5, and suppose the network predicts noise ε = 0.5 for it. Then β_i/√(1 − ᾱ_i) = 0.1/0.707 = 0.141, so μ = (1/0.949)·(0.30 − 0.141·0.5) = 1.054·0.229 ≈ 0.242. The point moves from 0.30 toward 0.24, then a small random jitter of size √Σⁱ is added.

**Guidance (Eq. 3).** On top of the learned step, TSPDiffuser nudges each step with the gradient of a hand-made score J:

```
τ^(i−1) ~ N( μ + α · Σ · ∇J(μ),  Σ^i ),   with μ = μ_θ(τ^i, i)
```

Here α is a scale (not the schedule α_i) and ∇J(μ) is the gradient of J at the denoised mean. The paper sets J to "the sum of distance images from obstacles and destinations", and says it guides points to avoid obstacles and approach destinations. In words: after the network proposes a cleaner path, every point is pushed a little uphill on the obstacle-distance image (away from walls) and toward destinations. The paper gives neither the value of α nor the exact sign convention for the destination term; the stated intent is clear, the formula is not.

**Few steps on purpose.** Training uses I = 500 noise levels, but sampling uses only **I = 5** denoising steps. That makes each sample cheap and, the paper notes, lower quality. This is a deliberate trade: the samples only need to be good enough to mark the right corridors, because Step 4 repairs their errors. How the 500-level model is evaluated with 5 steps (which levels are skipped) is not described.

**M samples.** The model is run M times from different random noise, with M ∈ {5, 10, 20, 30}. In Figure 2(b) the coloured tours differ in detail (one hugs a block, another cuts a corner) but share the same corridors. That agreement is the signal; the disagreement is the diversity that gives the roadmap alternative routes.

Why not one high-quality sample instead? The paper names two limits of diffusion planners. First, quality costs time: more denoising steps, slower sampling. Second, even guided samples have **no guarantee** of visiting every destination in one loop without touching any obstacle. A TSPPP fails if a single segment clips a single obstacle. Many cheap samples plus a repair step is more robust than one expensive sample with no repair.

### Step 4: Build the roadmap (Algorithm 1)

Input: the M generated paths {τ₁, …, τ_M}, the destinations Ω_dst, and a validity check isvalid(v, w; Ω_free) that returns true when the straight segment from v to w touches no obstacle. Output: a roadmap G = (V, E).

1. **Path nodes (Alg. 1, lines 2–3).** Every position of every generated path is added to V.
2. **Path edges (lines 4–7).** Consecutive positions on the same path, p_(m,t) and p_(m,t+1), are joined by an edge if isvalid says the segment is free. Where a sketch clips an obstacle, that edge is simply dropped.
3. **Destinations and boundary nodes (line 9).** The destinations are added to V (the sketches pass near them but not necessarily exactly through them). Then N **boundary nodes** b₁, …, b_N are added around the outlines of the obstacles that the generated paths collided with. N is set adaptively by detecting the boundary pixels of those obstacles.
4. **Neighbour edges (lines 10–15).** Every node v is connected to each of its K nearest neighbours w if isvalid(v, w) holds. K = 5 by default.

Every edge costs its Euclidean length. Edges are straight segments, so the roadmap models a point robot that can move in any direction.

**Why each piece is there.**

- Without the **path edges**, the sketches would be just a cloud of points; with them, every sketch that happens to be valid is already a usable route.
- Without **destination nodes**, the graph might pass 2 pixels from a destination but never reach it.
- Without **boundary nodes**, a place where all sketches cut through an obstacle corner would leave a gap with nothing to route around it. The nodes along that obstacle's outline give the graph a detour. The ablation (Results) shows this is the single most important piece: removing it drops SPL from about 0.98 to about 0.86 (read off the plot).
- Without **K-NN edges**, the sketches could not be combined: the graph could not leave sketch 2 halfway and continue on sketch 4. K-NN edges are what let the roadmap stitch the best parts of different samples.

The roadmap is small in the sense that matters: its nodes sit near likely tours instead of over the whole free space, so most of the collision checks are spent where the answer is. The paper does not report node or edge counts.

### Step 5: All-pairs travel costs

On G, the paper runs a shortest-path search between every pair of destinations; the length of each shortest path is the travel cost between that pair. This fills the N×N cost table a TSP solver needs. The paper does not name the graph search; running Dijkstra once from each destination is the usual way, so N searches give all N(N − 1)/2 costs. As Figure 4(b) will show, this search takes a small slice of the time; building the roadmap is what costs.

### Step 6: Solve the TSP and stitch

OR-Tools solves the TSP on the cost table and returns the visiting order with the smallest total cost. The final tour is the concatenation of the stored shortest paths between consecutive destinations in that order. Since every edge passed isvalid, the stitched tour is collision-free by construction. If two destinations are not connected in G, the instance fails and contributes 0 to SPL (our reading; the paper does not describe a fallback).

![Figure 1. The same instance solved by a PRM (left) and by TSPDiffuser (right). Grey lines are roadmap edges, black is the final tour. PRM covers the whole free space with edges; TSPDiffuser's roadmap is a thin band around the tour. (From the paper.)](fig1.jpg)

Figure 1 makes the efficiency argument visually. Left: the grey mesh of a PRM fills every gap between the blue obstacles, and almost all of those edges are irrelevant to the tour. Right: TSPDiffuser's grey edges form a narrow band along the black tour, with a thin outline around the obstacles. Both find essentially the same tour.

## Worked example

**Part 1. One instance through the pipeline (Figure 2).** The instance in Figure 2(a) has five destinations on a Standard-style map: one top right, one on the left side, two on the right side, one bottom left.

| Stage | What happens on this instance |
|---|---|
| Encode | The obstacle and destination masks and their distance images go through the U-Net once. Every pixel now has a 256-number description. |
| Sample (Figure 2b) | Several tours, one colour each, come out after 5 denoising steps. All run up the left side, across the top, down the right side through the two right destinations, and back along the bottom. Near the bottom centre some tours squeeze past the obstacles differently. |
| Roadmap (Figure 2c) | All tour points become nodes. K-NN edges knit neighbouring tours into a mesh-like band. Grey outlines appear around the obstacles, which are the boundary nodes and their edges, added for obstacles some sketch touched. |
| Costs | Shortest paths on this band between all 10 pairs of the 5 destinations. |
| TSP (Figure 2d) | The visiting order follows the loop the sketches suggested. The black tour runs through the band and keeps clear of the obstacles. |

**Part 2. Why many cheap samples beat one good one.** Toy numbers for illustration, not from the paper. Suppose a single 5-step sample is fully valid (visits every destination, clips no obstacle) with probability 0.7, and samples are independent. Then:

| Samples M | P(at least one fully valid sketch) |
|---|---|
| 1 (Diffuser) | 0.70 |
| 5 | 1 − 0.3⁵ ≈ 0.998 |
| 10 | 1 − 0.3¹⁰ ≈ 0.999994 |

The real gain is larger than this table suggests, because the roadmap does not need any single sketch to be fully valid: K-NN edges can take the valid half of one sketch and the valid half of another. Real samples from one model are not independent either, so treat this as intuition only.

**Part 3. What SPL rewards.** Toy numbers again. Over 100 instances, say 97 are solved with paths 1% longer than the reference and 3 fail. SPL = (97 × 1/1.01 + 3 × 0)/100 ≈ 0.960. If instead all 100 are solved but each is 3% longer, SPL = 1/1.03 ≈ 0.971. A failure costs a full point on one instance, so methods that sometimes fail (Diffuser) lose heavily, while small detours cost little.

**Part 4. Counting the queries.** With 10 destinations, a single-query planner would run 45 times per map; with 100 destinations, 4,950 times. TSPDiffuser builds one roadmap and runs one search per destination (10 or 100). This is why the paper insists on a multi-query structure.

## Results

**Setup.** Five environments, all 128×128, with 100 test instances each and 10 destinations per instance:

- **Standard**: twenty random 20×20 square obstacles (the training distribution).
- **More Obstacles**: forty random 10×10 squares.
- **Larger Obstacles**: ten random 40×40 squares.
- **City/Street Map**: random crops from 30 real city maps (Berlin, London, New York, …) from a grid-pathfinding benchmark.
- **Indoor Navigation**: random crops from 15 indoor office/living environments derived from the Gibson database.

The last two have irregular real building and furniture shapes, and the model never saw them in training. **Metric**: SPL over the 100 instances, with the PRM-3000 tour as the reference length. Each method is run at several settings that trade quality for time (PRM nodes, CPRM nodes, TSPDiffuser M), so each method gives a curve of SPL vs. computation time. All methods share one Python codebase and the same isvalid function and run on an Intel Xeon CPU at 2.20 GHz; the reported times include model loading and inference on the CPU.

**Baselines.**

- **PRM**: 200, 500, 1000 or 2000 uniformly sampled nodes, r-neighbour connection with the adaptive radius of PRM\*.
- **CPRM** (Critical PRM): a U-Net trained to predict regions around ground-truth tours as "critical"; 100–400 nodes sampled with priority there, r-neighbour connection. (The original connects non-critical nodes to all critical ones; the paper uses r-neighbours because full connection was slow without better quality.)
- **Diffuser**: the same diffusion architecture, but one generated tour (M = 1), connected with destinations and boundary nodes into a roadmap. This is TSPDiffuser with M = 1.

### Quality vs. time on 10 destinations

![Figure 4, panels (a1) Standard and (a2) More Obstacles. SPL (up) against computation time (right). Purple squares: TSPDiffuser with M = 5, 10, 20, 30. Red circles: PRM with 200 to 2000 nodes. Stars: CPRM. Green triangle: Diffuser. TSPDiffuser sits in the top-left corner, high quality at low time. (From the paper.)](fig4.jpg)

![Figure 4, panels (a4) City/Street Map and (a5) Indoor Navigation, real-world maps never seen in training. TSPDiffuser still starts high, but PRM with 1000–2000 nodes ends slightly higher. (From the paper.)](fig5.jpg)

The paper gives these results only as plots. The values below are **read off Figure 4 by us**, so treat them as approximate (±0.01 in SPL, ±0.3 s in time).

| Environment | TSPDiffuser, M = 5 → 30 | PRM, 200 → 2000 nodes | Diffuser |
|---|---|---|---|
| Standard | ≈0.98 at ≈0.9 s → ≈0.99 at ≈2.5 s | ≈0.85 at ≈1.1 s → ≈0.99 at ≈8.8 s | ≈0.77 |
| More Obstacles | ≈0.97 at ≈0.8 s → ≈0.99 at ≈2.2 s | ≈0.87 at ≈1.0 s → ≈0.99 at ≈7.2 s | ≈0.63 |
| Larger Obstacles | ≈0.96 at ≈0.6 s → ≈0.98 at ≈2 s | ≈0.84 at ≈1.3 s → ≈0.99 at ≈12 s | ≈0.84 |
| City/Street Map | ≈0.96 at ≈0.9 s → ≈0.98 at ≈2.6 s | ≈0.87 at ≈0.9 s → ≈0.99 at ≈7.2 s | ≈0.70 |
| Indoor Navigation | ≈0.95 at ≈0.9 s → ≈0.98 at ≈2.6 s | ≈0.92 at ≈1.1 s → ≈0.99 at ≈8.4 s | ≈0.81 |

CPRM sits between Diffuser and PRM: roughly 0.70–0.89 on Standard and 0.75–0.92 on City/Street (read off the plot), and close to the PRM curve at low node counts.

### Where the time goes

![Figure 4, panels (b) and (c). Left (b): time breakdown for TSPDiffuser (M = 5 to 30, top four bars) and PRM (200 to 2000 nodes, bottom four bars); blue is roadmap construction, orange path planning, green TSP. Right (c): ablation; red line varies K (3, 5, 9, 15), blue line varies the number of denoising steps I (5, 20, 50), and the lone purple dot removes the boundary nodes. (From the paper.)](fig6.jpg)

In Figure 4(b), roadmap construction (blue) is almost the whole bar for both methods; path planning (orange) is a thin slice and the TSP (green) is invisible. Read off the plot: TSPDiffuser takes about 0.9 s (M = 5) to 2.4 s (M = 30) in total; PRM takes about 1.1 s (200 nodes) to 8.7 s (2000 nodes). The paper's conclusion: the roadmap is the bottleneck, and TSPDiffuser wins by putting fewer, better-placed nodes and edges into it.

### Ablation

From Figure 4(c), read off the plot (the paper does not state the environment or M used; the K = 5 default point matches TSPDiffuser M = 10 on Standard, which is our guess):

| Variant | SPL | Time |
|---|---|---|
| K = 3 | ≈0.954 | ≈1.0 s |
| K = 5 (default, I = 5) | ≈0.983 | ≈1.25 s |
| K = 9 | ≈0.993 | ≈1.7 s |
| K = 15 | ≈0.997 | ≈2.5 s |
| I = 20 denoising steps | ≈0.991 | ≈2.0 s |
| I = 50 denoising steps | ≈0.992 | ≈3.6 s |
| No boundary nodes | ≈0.857 | ≈1.3 s |

The text says I was varied over {5, 20, 50, 100}, but the plot shows only 20 and 50 besides the default 5; the I = 100 point does not appear.

### More destinations

![Figure 4, panels (d2) 50 destinations and (d3) 100 destinations on the Standard environment, with TSPDiffuser using K = 15. At 100 destinations TSPDiffuser is already near 0.98–0.99 at about 10 s; PRM needs about 48 s to get there. (From the paper.)](fig7.jpg)

For 20, 50 and 100 destinations on Standard, the paper uses K = 15 (the ablation's best). The text states the headline: with 100 destinations TSPDiffuser reaches **SPL above 0.98 in around 10 s, while PRM needs nearly 50 s** for the same level. Read off the plot for 50 destinations: TSPDiffuser ≈0.965 at ≈3.5 s, PRM ≈0.77 at about the same time and ≈0.985 only at ≈20 s. Diffuser stays around 0.71–0.72 in both.

### Qualitative results

![Figure 5, left half. Synthetic maps (rows: Standard, More Obstacles, Larger Obstacles) solved by PRM (1000 nodes), CPRM (200 nodes), Diffuser and TSPDiffuser (10 paths). Grey: roadmap; black: final tour; red: destinations. Look at the Diffuser column: in the More Obstacles row it leaves several destinations unconnected. (From the paper.)](fig8.jpg)

![Figure 5, right half. City/Street Map, Indoor Navigation and a 50-destination Standard instance. TSPDiffuser's roadmap (right column) is a band around the tour that follows real building outlines; PRM (left column) fills the whole free space. (From the paper.)](fig9.jpg)

In Figure 5, PRM's grey roadmap covers the whole map, while CPRM, Diffuser and TSPDiffuser concentrate nodes near the reference tours. Diffuser sometimes fails to connect all destinations without collision (left half, More Obstacles row: its tour is missing). TSPDiffuser's band of 10 sketches gives enough alternatives to find a complete tour.

**How to read these numbers.**

- **TSPDiffuser owns the low-time corner.** At about 1 s it is at SPL 0.95–0.98 in every environment, where PRM at the same time is at 0.84–0.92 (plot readings). The paper's claim is "almost 2× to 4× faster" for high SPL.
- **Sim-to-real transfer of the map encoder works.** The model was trained only on square obstacles, yet on real city and indoor maps the curves keep the same shape, with no retraining or tuning. The paper reports this as transferability to real-robot use but does not analyse why.
- **But the ceiling is a bit lower on real maps.** On City/Street and Indoor, TSPDiffuser tops out around 0.98, while PRM with 2000 nodes reaches about 0.99. If you can afford 7–8 s, PRM is slightly better there. Note also that the reference tour itself comes from a PRM (3,000 nodes), which favours PRM as its node count grows.
- **One sample is not enough.** Diffuser is fastest but its SPL (0.63–0.84) is far lower, because a single sample is often infeasible. Since Diffuser is exactly TSPDiffuser with M = 1, this isolates the value of drawing several samples.
- **The repair parts matter more than better samples.** More denoising steps (I = 20 or 50) add time for almost no gain over K = 9 at the default I = 5. Boundary nodes are worth about 0.13 SPL.
- **Scaling.** The advantage grows with the number of destinations: at 100 destinations, roughly 10 s vs. 50 s for SPL ≈0.98.

## Limitations

What the paper admits:

- **2D only.** Positions are (x, y). Higher-dimensional states (heading, joint angles) would need a denoiser over longer state vectors, and 3D maps would need a 3D encoder; sampling boundary nodes around obstacles becomes hard in high dimensions.
- **Many destinations favour simpler edges.** With 100 destinations, most connections are short straight lines, and a cheaper edge check such as a visibility roadmap would help.

What we notice:

- **Point robot, straight edges.** Every edge is a straight segment; there is no heading, curvature or turning-radius constraint. For a car, the K-NN edges would need a steering function such as Reeds-Shepp or continuous-curvature curves.
- **Results only as plots.** There is no table, so exact numbers, variance across instances and success rates (separately from SPL) are not available.
- **The reference is a PRM.** SPL is measured against PRM with 3,000 nodes, not a true optimum. TSPDiffuser is trained to imitate that same reference.
- **Fixed scale.** All maps are 128×128 with 10 destinations at training time. The 256-step tour length is fixed by training; how it behaves on much larger maps or when 256 points are too few for a long tour is not tested.
- **No node/edge counts.** The paper says the roadmap has "a small number of nodes and edges" but never reports the numbers. If sampling also produces 256-point tours, M = 10 already gives about 2,560 path nodes, so the saving likely comes from where edges go and how often they pass the collision check, not from a tiny node count (our reading).
- **Under-specified details.** The guidance scale α, the exact sign of the destination term in J, how 5 sampling steps are taken from a 500-step model, and the environment used for the ablation are not given.
- **Static maps only.** The paper motivates the method with layouts that "change regularly", but each instance is static; there are no moving obstacles and no replanning loop.
- **No code release** is mentioned.

## Questions you might have

**Q. Why not just generate one good tour with more denoising steps?**
Two reasons, both from the paper. More steps cost more time, and even a perfect-looking sample has no guarantee of visiting every destination without clipping an obstacle. The ablation shows that going from I = 5 to I = 20 or 50 steps adds time for almost no SPL gain, while Diffuser (one sample) is about 0.1–0.35 SPL below TSPDiffuser depending on the map (plot readings). Several cheap samples plus a graph repair is the better use of the time budget.

**Q. How is this different from Critical PRM or other learned sampling distributions?**
CPRM learns a map of "important regions" and samples roadmap nodes there, one node at a time. TSPDiffuser generates entire tours, so its samples are not just in the right regions but already connected in the right order, and the path edges between consecutive points are often valid routes on their own. It is also specific to the destination set: the sketches are tours through these destinations, not a general picture of the map's bottlenecks. The results show the difference: CPRM's curve stays near PRM's, while TSPDiffuser sits well above both at low time.

**Q. The model only saw square obstacles. Why does it work on real buildings?**
The paper reports that it does, without retraining or tuning, but does not analyse why. Our reading: two parts of the design help. The denoiser reads local features F(p) at each path point, which describe nearby obstacles and destinations rather than the global layout, and the roadmap step repairs whatever the samples get wrong. The real maps are also still 2D occupancy grids of the same size with a similar sense of "corridor between blocks". The slightly lower ceiling on real maps (≈0.98 vs. PRM's ≈0.99) is where the shift shows.

**Q. What happens if every sample cuts through the same obstacle?**
Those path edges fail isvalid and are dropped. The boundary nodes around that obstacle, plus K-NN edges, then give the graph a way around it. Removing the boundary nodes drops SPL to about 0.86, which tells you how often this happens. If an entire region is missed by every sample (for example a narrow passage the model never uses), there are no nodes there and the graph cannot find that route. Unlike PRM, TSPDiffuser has no uniform samples to fall back on, so in our reading it loses PRM's probabilistic completeness; the paper does not discuss completeness.

**Q. Where does the speed-up really come from?**
From roadmap construction, which is nearly all of the time for both methods (Figure 4b). PRM must check edges among nodes spread across the whole free space; TSPDiffuser checks edges only in a band around likely tours, and many of its path edges pass. The neural network itself, including model loading on a CPU, is part of TSPDiffuser's reported time and still leaves it 2–4× faster.

**Q. What would I need to run this myself?**
A large set of solved instances in your own map distribution (the paper used about 100,000, labelled with a 3,000-node PRM and OR-Tools), a 2D U-Net encoder and a 1D U-Net denoiser trained for 300 epochs, a collision checker for segments, a K-NN structure and a TSP solver. At run time everything ran on a CPU. No code link is given in the paper, so you would rebuild it from the description.

## Practical lens

**Where it fits a parking stack.** Two lines of parking-planning work meet here. An ITSC 2019 paper planned a global route that visits parking roads using the Rural Postman Problem: that is the "which order" half of a multi-goal problem, on a road graph. TSPDiffuser is about the other half, getting accurate travel costs between goals on a free-form obstacle map quickly. And learned-sampling parking planners use a network to tell a sampling-based planner where to sample. TSPDiffuser is the same philosophy in a multi-query setting: the learned model places the samples, the classical graph search guarantees feasibility. A natural use is a parking garage where the robot or car must visit several points (inspection spots, candidate empty slots, pickup points) and the layout of parked cars changes every day.

**What would break on a real car.**

- **No kinematics.** Straight K-NN edges in (x, y) are fine for a delivery robot, not for a car with a minimum turning radius that must sometimes reverse. Edges would need Reeds-Shepp or continuous-curvature connections like those in target-tree parking planners, and the denoiser would need to output heading as well.
- **No fallback samples.** If the model misses a narrow passage, the roadmap cannot find it. LA3T\* (T-ASE 2025) handles this with an adaptive biasing ratio that mixes learned and uniform samples according to the network's confidence. TSPDiffuser has nothing similar.
- **Map scale and type.** A garage map at useful resolution is larger than 128×128, with thin pillars and parking lines that look nothing like random squares. The paper's sim-to-real result is encouraging, but it was tested on 2D building outlines, not on noisy occupancy grids from a real SLAM system.
- **Reference quality.** The labels come from PRM. For a car the labels would have to come from a kinematically feasible planner, which is far slower to generate 100,000 times.

**What you could try in a week.** Generate synthetic garage maps (rows of slots with random occupancy, pillars on a grid) and 5–20 goal points per map. Label them with PRM + OR-Tools as the paper does, train the encoder and denoiser on a few thousand maps, and compare SPL vs. time against an existing multi-goal routing baseline. Then add a cheap second check: run each stitched tour segment through a Reeds-Shepp feasibility test and count how many would fail for a real car. That number tells whether the 2D version is usable as a global route layer or only as a sampling bias.

**Paper opportunity.** A kinematic TSPDiffuser for parking garages: the diffusion model generates SE(2) tours (x, y, θ), the roadmap connects nodes with continuous-curvature steering functions, and a LA3T\*-style adaptive ratio adds uniform samples when the model is unsure. Evaluated on real garage maps built by SLAM, this would turn the paper's 2D point-robot result into a planner for multi-goal car missions, which the paper explicitly leaves open as "higher dimensional state spaces".

## Key terms

- **TSPPP (traveling salesperson path planning problem)**: visit all destinations on an obstacle map in one closed, collision-free loop of minimum length.
- **Roadmap**: a graph of free-space nodes joined by collision-free edges, reused for many shortest-path queries.
- **Multi-query planner**: a planner that builds one structure and then answers queries between any pair of points.
- **Learned sampler**: a model that proposes where a sampling-based planner should place its nodes.
- **DDPM**: a diffusion model that generates data by repeatedly removing predicted Gaussian noise, starting from pure noise.
- **Guided sampling**: adding the gradient of a score J to each denoising step to push samples toward desired properties.
- **Boundary nodes**: roadmap nodes placed along the outlines of obstacles that generated tours collided with, giving the graph a way around them.
- **SPL**: success weighted by path length; 0 for a failure, reference length ÷ found length (capped at 1) for a success, averaged over instances.
