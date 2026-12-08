> **TL;DR** FAST-LIO2 skips feature extraction and registers raw LiDAR points straight to the map, fused with the IMU in an iterated Kalman filter. A new incremental k-d tree, the ikd-Tree, keeps a large map searchable while it is updated at every scan. On a 100 Hz handheld run the whole pipeline takes 1.82 ms per scan, and in a benchmark of 19 sequences it is more accurate than LIO-SAM, LILI-OM and LINS on most of them while running 6 to 10 times faster.

> **Why it is a classic:** It showed that "fast" and "use every point" are not a trade-off if the map data structure is right. It works out of the box on spinning and solid-state LiDARs and became one of the most common LiDAR-inertial front ends that later systems build on or compare against.

| At a glance | |
|---|---|
| **Task** | Real-time LiDAR-inertial odometry and mapping on a small onboard computer, for spinning and solid-state LiDARs |
| **Input → output** | Raw LiDAR points with per-point timestamps + IMU → 24-D state (pose, velocity, IMU biases, gravity, LiDAR–IMU extrinsic) at 10–100 Hz, plus a dense point map |
| **Core idea** | Register every raw point (no features) to a large map stored in an incremental k-d tree, inside an iterated Kalman filter whose gain only needs a 24×24 inverse |
| **Tested on** | 19 sequences from 5 public datasets (lili, utbm, ulhk, nclt, liosam), plus own UAV flip, fast handheld and aerial mapping runs; Intel i7 and ARM boards |
| **Headline result** | 1.82 ms per scan at 100 Hz on Intel (5.23 ms on ARM); best accuracy on most sequences; about 6–10× faster than LINS, LILI-OM and LIO-SAM |
| **Code** | Open source: github.com/hku-mars/FAST_LIO (system) and github.com/hku-mars/ikd-Tree (data structure) |

## Why this paper

A car's onboard computer has to run localization, perception and planning at once. LiDAR-inertial odometry should therefore cost a few milliseconds, not a whole CPU core, and it should not need re-tuning when the LiDAR model changes.

LIO-SAM solves fusion with a factor graph and LOAM-style features. FAST-LIO2 takes the opposite route in both respects: a **filter** instead of a graph, and **raw points** instead of features. It still wins on speed and, on most sequences, on accuracy. For LiDAR-inertial odometry on an embedded computer, this is the reference design.

It is also a paper where the systems engineering is the contribution. The filter mathematics mostly comes from the predecessor FAST-LIO. What is new is a data structure that makes "register everything to a big map, every 10 ms" affordable. After reading this post you should be able to explain each block of Figure 1, write down the filter update, and say why a k-d tree that never rebuilds itself fully is the reason the whole thing works.

## Before you read

- **Kalman filter, iterated.** A Kalman filter alternates two steps. *Predict*: push the state forward with a motion model, here driven by the IMU. *Update*: correct the prediction with a measurement, here the LiDAR scan. The LiDAR measurement is nonlinear in the pose, so one linearized update is inaccurate. An **iterated** Kalman filter repeats the update, re-linearizing at each new estimate, until the estimate stops changing. This is the same as running Gauss–Newton on a small least-squares problem whose first term is "stay near the prediction".
- **States on a manifold and the ⊞ operator.** A rotation is not a vector: you cannot add two rotation matrices. The paper writes x ⊞ δ for "apply a small change δ to the state": for the rotation parts this means R · Exp(δθ) (rotate by the small angle vector δθ), for the vector parts plain addition. x₁ ⊟ x₂ is the reverse, "the small change that takes x₂ to x₁". The filter works on these small changes, so it never has to re-normalize a rotation.
- **k-d tree and kNN search.** A k-d tree stores points in a binary tree. Each node cuts space in two along one axis. If the tree is balanced, finding the k nearest neighbors (kNN) of a point takes about log n steps. Inserting and deleting points makes the tree lopsided, and then it must be rebuilt.
- **Feature-based vs. direct, and point-to-plane.** Feature-based LiDAR odometry (the LOAM family) first picks edge and plane points by local smoothness and registers only those. A **direct** method registers the raw points. FAST-LIO2 uses a **point-to-plane** residual: fit a small plane to a few map points near the new point, and measure how far the new point sits from that plane.
- **Solid-state LiDAR and motion distortion.** A solid-state LiDAR has no spinning head, such as the Livox models. It has a small field of view (FoV) and often a scan pattern that never repeats, so feature extractors written for spinning LiDARs do not apply. Any LiDAR measures its points one after another while it moves, so a "scan" is smeared over 10–100 ms. Correcting this smear is called **deskewing**.

## The problem

A LiDAR produces hundreds of thousands to millions of points per second, measured one after another while the sensor moves. The map they are registered to must be large, dense, searchable and updated, all at once. Existing designs give up something.

| Approach | How it works | Where it fails |
|---|---|---|
| LOAM-style features | Keep only edge and plane points to cut the load | Few features survive in scenes without large planes or long edges, and with a small FoV. Every new scan pattern needs new hand-tuned extraction. |
| Small local map (LIO-SAM, LILI-OM, LINS) | Register to a few recent scans or keyframes | The odometry drifts quickly, so a slower mapping back end is needed on top. |
| FAST-LIO (the predecessor) | Scan-to-map registration, with a new static k-d tree built at every step | Building time grows with the map. It works only in small environments of a few hundred metres. |
| Existing dynamic structures | Octree, R\*-tree, nanoflann k-d tree | Slow search (octree, R\*-tree), downsampling must happen outside the structure, or rare but huge insertion delays (nanoflann). |

The paper lists four concrete difficulties: the sheer number of points; feature extraction that depends on the scene and on the LiDAR model; motion distortion inside a scan; and the sparsity of LiDAR points at long range, which forces a large, dense map that must be searched and updated in real time. The last one is the real bottleneck. Registering every raw point is affordable only if the map can be searched and updated within a few milliseconds.

## Key idea

Two pieces make "register every raw point to a big map" cheap.

1. **ikd-Tree.** A k-d tree that accepts insertions and deletions one by one, downsamples the map as it inserts, and repairs only the sub-trees that have become lopsided. Large repairs run in a second thread while the main thread keeps searching the old copy.
2. **A Kalman gain of the size of the state.** The filter inverts a 24×24 matrix, not a matrix as large as the number of points. This formula comes from FAST-LIO and is mathematically equivalent to the usual one.

With both, there is no reason to throw points away. The subtle structure that a feature extractor would delete, such as tree crowns and far buildings, still helps the registration.

**An analogy.** Think of the map as a card index in drawers. The old way: each time new cards arrive, empty all drawers and sort every card again. The ikd-Tree way: slide each new card into its place. When one drawer becomes messy, re-sort only that drawer. When the messy drawer is very large, an assistant sorts a copy in the back room while you keep using the old one, notes every card you add meanwhile, and then swaps the drawers.

| | FAST-LIO | FAST-LIO2 |
|---|---|---|
| Points used | Extracted features | Raw points (1 in 4 kept in time) |
| Map structure | Static k-d tree of the points in the current FoV, rebuilt every scan | ikd-Tree of a 1,000 m cube, updated incrementally |
| Map downsampling | Outside the tree | On the tree, 0.5 m cubes |
| LiDAR–IMU extrinsic | Fixed | Estimated online in the state |
| Mapping time per scan (100 Hz test) | 13.81 ms | 0.13 ms |

## How it works

```flow
1. Accumulate points | Raw points are collected for 10 ms (100 Hz) to 100 ms (10 Hz) and form one scan; 1 in 4 points is kept.
2. Forward propagation | Every IMU sample pushes the 24-D state and its covariance forward to the scan end time.
3. Backward propagation | Each point is moved to the scan end time using its own timestamp (deskewing).
4. Residuals | Each point finds its 5 nearest map points in the ikd-Tree; they define a plane; the point-to-plane distance is the residual.
5. Iterated update | The filter combines the IMU prediction and all residuals, re-linearizes and repeats until converged.
6. Map update | The registered scan is inserted into the ikd-Tree with on-tree downsampling; old regions are deleted; lopsided sub-trees are rebuilt.
```

![Figure 1. System overview. Red dashed box: state estimation, with the loop Residual Computation → State Update → "Converged?" that repeats until the answer is Y. Blue dashed box: mapping on the ikd-Tree, with point-wise insert (with on-tree downsampling), box-wise delete when the map moves, and tree rebuild when a sub-tree is unbalanced. The arrow "kNN Search" is the only link from the map to the filter. Both boxes run at 10 to 100 Hz. (From the paper.)](fig1.jpg)

**The state.** It has 24 dimensions and lives on the manifold SO(3) × R¹⁵ × SO(3) × R³:

```
x = [ R_I, p_I, v_I, b_ω, b_a, g, R_L, p_L ]
      3    3    3    3    3    3   3    3   = 24
```

R_I, p_I and v_I are the attitude, position and velocity of the IMU in the global frame. b_ω and b_a are the gyroscope and accelerometer biases. g is the gravity vector. R_L and p_L are the LiDAR-to-IMU extrinsic (rotation and translation). The global frame is simply the first IMU frame, so the direction of gravity in it is unknown at start; that is why g is estimated. The extrinsic is in the state, so it is calibrated online, which is new compared with FAST-LIO.

### Step 1: Accumulate points

The LiDAR delivers points as a stream. FAST-LIO2 cuts the stream into "scans" of 10 ms (for 100 Hz output) to 100 ms (for 10 Hz output). The scan period is a free choice, not fixed by the sensor rotation; this is how a Livox Avia can be run at 100 Hz in the paper's own experiments. By default only 1 point in 4 is kept (a temporal downsampling), and the kept points go straight to the filter. There is no feature extraction and no other preprocessing beyond data reception, which costs about 0.03 ms per scan on Intel (Table VII of the paper).

Why so short a scan? A shorter scan means less motion inside it, a better IMU prediction, and a lower latency for the controller that uses the pose. The price is fewer points per scan. Feature-based methods suffer badly from this: the paper notes that LILI-OM fails on its 100 Hz Avia sequence because its feature extractor finds too few features per scan.

### Step 2: Forward propagation

The IMU drives the prediction. The continuous-time model is:

```
d/dt R_I = R_I ⌊ω_m − b_ω − n_ω⌋∧         (attitude follows the measured rate)
d/dt p_I = v_I                            (position follows velocity)
d/dt v_I = R_I (a_m − b_a − n_a) + g      (velocity follows rotated acceleration + gravity)
d/dt b_ω = n_bω,  d/dt b_a = n_ba         (biases are slow random walks)
d/dt g = 0,  d/dt R_L = 0,  d/dt p_L = 0  (gravity and extrinsic are constant)
```

ω_m and a_m are the gyroscope and accelerometer readings, n_ω and n_a their noise, and ⌊·⌋∧ turns a 3-vector into the skew-symmetric matrix of the cross product. In words: subtract the bias from each reading, rotate the acceleration into the global frame, add gravity, integrate.

Discretized at the IMU period Δt this becomes x_{i+1} = x_i ⊞ (Δt · f(x_i, u_i, w_i)), where u = (ω_m, a_m) is the input and w the noise. At each IMU sample the filter applies it with the noise set to zero, and grows the covariance:

```
x̂_{i+1} = x̂_i ⊞ ( Δt · f(x̂_i, u_i, 0) )
P̂_{i+1} = F_x P̂_i F_xᵀ + F_w Q_i F_wᵀ
```

F_x and F_w are the Jacobians of the error state with respect to the previous error and to the noise; Q_i is the IMU noise covariance. The first line moves the best guess; the second says how much less sure we are after one more step of dead reckoning. Propagation starts from the last update (x̄_{k−1}, P̄_{k−1}) and stops at the end time of the new scan, giving the prediction (x̂_k, P̂_k).

A small example (toy numbers, not from the paper): with a 200 Hz IMU (Δt = 5 ms) and a car at 2 m/s, each step moves the predicted position by 1 cm, and a 100 ms scan takes 20 steps. The IMU rates in the paper's data range from 50 Hz (nclt) through 100 Hz (utbm, ulhk) and 200 Hz (lili) to 1,000 Hz (liosam).

### Step 3: Backward propagation (deskewing)

The same IMU samples are now used in reverse. Every point carries its own sampling time inside the scan. Starting at the scan end and integrating the IMU backwards, the filter knows the sensor pose at the time of each point, relative to the pose at the scan end. Each point is moved with that relative pose to where it would have been seen at the scan end. Afterwards, the scan can be treated as if all points were sampled at one instant. The exact equations are in the FAST-LIO paper; FAST-LIO2 reuses them unchanged.

Why it matters, in toy numbers (ours, not the paper's): a point measured 60 ms before the scan end, while the car turns at 30°/s, was seen from a sensor rotated by 1.8° relative to the scan end. At 20 m range that is a sideways error of about 20 × tan(1.8°) ≈ 0.63 m, larger than the 0.5 m map resolution. Without deskewing, the plane matches of Step 4 would be wrong by that much.

### Step 4: Residuals, the point-to-plane measurement

Each deskewed point p_j (in the LiDAR frame) is transformed into the map with the current estimate of the pose and extrinsic. The ikd-Tree returns its 5 nearest map points, and a small plane is fitted to them, with normal u_j and centroid q_j. The model: a noise-free point lies exactly on that plane.

```
0 = u_jᵀ ( T_I · T_L · (p_j + n_j) − q_j )
```

T_I = (R_I, p_I) is the IMU pose at the scan end, T_L = (R_L, p_L) the extrinsic, and n_j the LiDAR's ranging and beam-direction noise. In words: move the point into the map, measure its distance from the plane along the normal, and that distance should be zero apart from noise.

![Figure 2. The measurement model. The red dot is a point of the new scan. The blue and cyan dots are its nearest neighbors in the map; they define the "corresponding plane" with normal u_j, and q_j is a point on that plane. The residual is the length of the red dashed arrow: the distance from the red point to the plane, measured along u_j. (From the paper.)](fig2.jpg)

Linearized around the current estimate x̂^κ (κ counts the iterations of Step 5), each point contributes one scalar equation:

```
0 ≈ z_j + H_j · x̃ + v_j        with   z_j = u_jᵀ ( T̂_I · T̂_L · p_j − q_j )
```

z_j is the **residual**: the signed distance of the point from its plane under the current estimate. H_j is a 1×24 row, the derivative of that distance with respect to a small state correction x̃. Since the distance depends only on the pose and the extrinsic, only those 12 entries of H_j are non-zero; velocity, biases and gravity are corrected through their correlation with the pose in the covariance. v_j ~ N(0, R_j) is the measurement noise.

The neighbor search is a **ranged** kNN: neighbors farther than a threshold do not count, which both rejects bad matches and speeds up the search (the paper does not state the threshold). The neighbors and the plane are recomputed at every iteration of Step 5, because a better pose finds better neighbors.

### Step 5: Iterated update

The prediction from Step 2 is a prior. Written around the current iterate it reads:

```
x ⊟ x̂ = (x̂^κ ⊟ x̂) + J^κ · x̃   ~  N(0, P̂)
```

J^κ is a correction for the fact that the error x̃ is measured from x̂^κ, not from the prediction x̂. It differs from the identity only in the two rotation blocks (attitude and extrinsic rotation), and on the first iteration it is exactly the identity.

Combining prior and measurements gives a maximum a posteriori (MAP) problem:

```
minimize over x̃:   ‖ x ⊟ x̂ ‖²  (weighted by P̂⁻¹)   +   Σ_j ‖ z_j + H_j x̃ ‖²  (weighted by R_j⁻¹)
```

In words: stay close to what the IMU predicted, unless the planes in the scan say otherwise, and weigh each side by how much you trust it. The iterated Kalman filter solves it with (stacking all rows: H is m×24, R = diag(R_1, …, R_m), z the m residuals, P = (J^κ)⁻¹ P̂ (J^κ)⁻ᵀ):

```
K       = ( Hᵀ R⁻¹ H + P⁻¹ )⁻¹ Hᵀ R⁻¹
x̂^(κ+1) = x̂^κ ⊞ ( −K z − (I − K H) (J^κ)⁻¹ (x̂^κ ⊟ x̂) )
```

The first term, −K z, moves the state to shrink the residuals. The second term pulls back toward the IMU prediction in the directions the scan does not constrain; on the first iteration it is zero because x̂^κ = x̂. The loop (residuals, then update) repeats until the change ‖x̂^(κ+1) ⊟ x̂^κ‖ is below a small ε (value not given). Then:

```
x̄_k = x̂^(κ+1),        P̄_k = (I − K H) P
```

The posterior covariance shrinks in the directions the planes measured and stays large in the others.

**Why this gain formula is the speed trick.** The textbook gain is K = P Hᵀ (H P Hᵀ + R)⁻¹, which inverts an m×m matrix, one row per point. The form above inverts Hᵀ R⁻¹ H + P⁻¹, which is 24×24 whatever m is, and R is diagonal so R⁻¹ is free. The two forms are algebraically equal. In the paper's 100 Hz test m = 756 points per scan. Inverting a 756×756 matrix costs on the order of 756³ ≈ 4.3 × 10⁸ operations, against 24³ ≈ 1.4 × 10⁴ for the 24×24 one (our arithmetic). Building Hᵀ R⁻¹ H still costs one small outer product per point, which is linear in m.

**A 1-D picture of the fusion** (toy numbers, not from the paper). Look only at the position x along a parking aisle. The IMU prediction says x̂ = 10.00 m with variance 0.04 m² (σ = 20 cm). The scan sees 100 points on the end wall, whose normal points along the aisle, so each has H = 1, noise σ = 2 cm (R = 0.0004 m²), and together they say "you are 5 cm short".

- Information from the prior: 1 / 0.04 = 25. From the points: 100 / 0.0004 = 250,000. The gain on the scan is 250,000 / 250,025 ≈ 0.9999, so the estimate moves by almost exactly 5 cm, and the new variance is 1 / 250,025 ≈ 4 × 10⁻⁶ m² (σ ≈ 2 mm).
- Now remove the end wall. All remaining planes (side walls, floor, ceiling) have normals perpendicular to the aisle, so H = 0 along x. The scan adds no information, the gain is 0, and the estimate along the aisle is pure IMU dead reckoning. FAST-LIO2 has no special handling for this case. We come back to it in the practical lens.

After convergence every point is transformed with the final pose, p_global = T̄_I · T̄_L · p_j, and handed to the map.

### Step 6: Map update on the ikd-Tree

**Map region.** The tree holds only the points inside a cube of side L around the sensor (L = 1,000 m by default). The LiDAR's reach is modeled as a ball of radius r = γR, where R is the LiDAR range and γ > 1 a margin. When the ball touches a face of the cube, the cube moves by d = (γ − 1)R away from that face, and the slab left behind is removed with one box-wise delete. The paper does not give R or γ; with a toy R = 100 m and γ = 1.5, the ball has radius 150 m and the cube jumps 50 m at a time.

![Figure 3. Map region management in 2D. Left: the initial map region (blue square of side L) and the detection area of the LiDAR (red circle of radius r) around the start p₀. Right: the sensor has moved to p′ and its detection circle touches the border, so the region moves by d in both directions (green square). The orange L-shaped strip that is no longer inside the region is deleted from the ikd-Tree in one box-wise operation. (From the paper.)](fig3.jpg)

**The tree node.** Unlike most k-d tree libraries, which keep "buckets" of points only in the leaves, every node of the ikd-Tree, internal or leaf, stores one point. Each node also stores: its split axis; `treesize`, the number of nodes in its sub-tree; `invalidnum`, how many of them are marked deleted; two lazy flags, `deleted` (this point) and `treedeleted` (the whole sub-tree); and `range`, the axis-aligned bounding box of all points in its sub-tree. A new tree is built like a static one: split at the median along the longest dimension, recursively, until one point remains.

**Insert with on-tree downsampling** (Algorithm 2). Space is divided into cubes of side l = 0.5 m. For a new point p:

1. Find the cube C_D that contains p and its center.
2. Box-search the tree for all points already in C_D, and add p to that list.
3. Keep only the point nearest to the cube center; box-delete C_D; insert the survivor.
4. Insertion walks down from the root, comparing p with each node along that node's axis, until it reaches an empty child. On the way back up it updates `treesize` and `range` and checks the balance of each visited sub-tree.

Toy example: a cube already holds a point 0.20 m from its center. A new point arrives 0.10 m from the center. The old point is deleted and the new one inserted, so the cube still has exactly one point, now a more representative one. The map stays at one point per 0.5 m cube however long the robot stays. Other structures have to do this downsampling outside the tree before inserting.

**Box-wise delete with lazy labels** (Algorithm 3). To delete everything inside a box C_O, the tree walks down and compares C_O with each node's `range`:

- no overlap: stop, nothing below can be inside;
- `range` entirely inside C_O: set both lazy flags on this node and stop, the whole sub-tree is gone in O(1);
- partial overlap: mark this node's own point if it is inside, then recurse into both children.

Nothing is freed yet. Marked nodes are skipped by searches and physically dropped at the next rebuild. Compared with "radius-search the points, then delete them one by one", which other libraries need, this avoids touching each deleted point.

**When to rebuild.** After every insert or delete, each visited sub-tree rooted at T is checked against two criteria, where S(T) is its size and I(T) its number of deleted nodes:

```
α-balanced:  S(T.left) < α_bal · (S(T) − 1)   and   S(T.right) < α_bal · (S(T) − 1)
α-deleted:   I(T) < α_del · S(T)
```

with α_bal = 0.6 and α_del = 0.5 in the paper. The first keeps the tree shallow: an α-balanced tree has height at most log_{1/α_bal}(n). The second keeps dead nodes from piling up. Toy numbers: a sub-tree of 100 nodes is unbalanced as soon as one child holds 60 or more nodes (the limit is 0.6 × 99 = 59.4), and it is flagged for cleanup when 50 or more of its nodes are marked deleted. For a map of n = 10⁶ points, the height bound is log(10⁶) / log(1/0.6) ≈ 27 levels, against about 20 for a perfectly balanced tree.

![Figure 4. Re-building an unbalanced sub-tree. Left: the blue sub-tree 𝒯 is lopsided (labelled α = 0.75: one child holds about three quarters of its nodes). Middle: it is flattened into the point array V, dropping nodes marked deleted. Right: a new, perfectly balanced sub-tree 𝒯′ (α = 0.5) is built from V and put in its place; the orange part of the tree is untouched. (From the paper.)](fig4.jpg)

**Rebuilding, and doing it in parallel** (Algorithm 4). A rebuild flattens the sub-tree into an array (Figure 4), drops the deleted points and builds a perfectly balanced sub-tree. Small sub-trees, below N_max = 1,500 nodes, are rebuilt at once in the main thread. A large one would stall the odometry, so it goes to a second thread:

1. Lock updates (not queries) on the sub-tree, copy its valid points into an array, unlock. The main thread keeps searching the old sub-tree.
2. The second thread builds the new sub-tree. Meanwhile, every insert or delete the main thread makes on that region is applied to the old sub-tree and also written to an **operation logger**.
3. The second thread replays the logged operations on the new sub-tree, so it holds exactly the same points.
4. Lock everything for one pointer swap, replace the old sub-tree, free it.

Searches therefore never see a stale or half-built map, and the main thread never waits for a large rebuild. The only cost is that, until the swap, it searches a less balanced tree.

**kNN search.** A standard k-d tree search with two prunings: a sub-tree is skipped when the distance from the query to its `range` box is already larger than the current k-th best distance, or larger than the ranged-search threshold. The search supports several threads in parallel.

**Time complexity (proved in the paper).** Insertion with on-tree downsampling: O(log n), because the 0.5 m downsampling box is tiny compared with the map, which puts box-search and box-delete in their O(log n) regime. kNN search: O(log n), from the height bound. Rebuild: O(n log n) in a single thread; seen from the main thread, a parallel rebuild costs only the O(n) flattening plus an O(1) swap. The two panels of Figure 5 in Results confirm this empirically: insertion and search times stay nearly flat while the map grows from 10⁴ to several million points.

The whole system is written in C++ on ROS, with the filter built on the authors' IKFOM toolbox. Default settings: L = 1,000 m, 1:4 temporal downsampling, l = 0.5 m, α_bal = 0.6, α_del = 0.5, N_max = 1,500, 5 neighbors per point.

## Worked example

**Part 1. One scan in a garage.** Toy numbers for illustration, not from the paper. A car drives at 2 m/s through an underground garage. The LiDAR delivers a scan every 100 ms, the IMU a sample every 5 ms.

| Step | What happens |
|---|---|
| Accumulate | 24,000 raw points arrive. The default 1-in-4 temporal downsampling leaves 6,000. |
| Forward propagation | 20 IMU samples give 20 prediction steps. The predicted pose at the scan end is 20 cm ahead of the last one; the position variance has grown a little. |
| Backward propagation | The first point of the scan was measured 20 cm earlier along the path, so it is shifted by that motion. The last point is not moved. |
| Residuals | 6,000 kNN searches, 5 neighbors each. A point on a pillar lies 3 cm in front of its fitted plane: residual 0.03 m. Each point gives one row of H (12 non-zero numbers). |
| Iterated update | The filter inverts a 24×24 matrix, not a 6,000×6,000 one. The floor fixes height, roll and pitch, the pillars fix the sideways position and yaw, and the end wall fixes the position along the aisle. After a few rounds the pose settles. |
| Map update | Most 0.5 m cubes nearby already hold a point. Only points in new cubes, or nearer to a cube center than the stored one, change the tree. No sub-tree is rebuilt this time. |

**Part 2. The paper's 100 Hz handheld run.** A Livox Avia (70.4° × 77.2° FoV, built-in IMU) is carried for about 650 m through a large mixed outdoor-indoor scene on a university campus and returned to the start. At 100 Hz the budget is 10 ms per scan.

![Figure 7. The large-scale handheld run. Top: the map built in real time (red) laid over a satellite image of the campus; the outlines match. Middle: the map seen from the side, colored by height. Bottom: a 3D view with the trajectory (cyan line); the inset at the lower right zooms into the area where the run starts and ends. (From the paper; panel descriptions are our reading, the caption only says "Large-scale scene experiment".)](fig5.jpg)

Figure 7 shows the result: the map overlays the satellite image, and the end point lies 0.14 m from the start. LILI-OM, the other method that supports this kind of LiDAR, fails on this sequence because it finds too few features at 100 Hz. The table shows the mean time of each component.

| Component | FAST-LIO (Intel) | FAST-LIO2 (Intel) | FAST-LIO2 (ARM) |
|---|---|---|---|
| Preprocessing | 0.03 ms | 0.03 ms | 0.05 ms |
| Feature extraction | 0.90 ms | 0 ms | 0 ms |
| State estimation | 0.99 ms | 1.66 ms | 4.75 ms |
| Mapping | 13.81 ms | 0.13 ms | 0.43 ms |
| Total | 15.83 ms | 1.82 ms | 5.23 ms |
| Points used per scan | 447 | 756 | 756 |
| Threads | 4 | 4 | 2 |

(The FAST-LIO rows add up to 15.73 ms, and the paper prints 15.83 ms.)

Read the table column by column. Dropping feature extraction saves 0.9 ms, but more points go into the filter (756 instead of 447), so state estimation costs more. The odometry part ends up nearly equal: 1.92 ms for FAST-LIO against 1.69 ms for FAST-LIO2. The whole difference is the mapping row. FAST-LIO retrieves the map points in the current FoV and builds a new static k-d tree at every step, which costs 13.81 ms on average, more than the 10 ms budget. FAST-LIO2's insert, box-delete and rebalancing cost 0.13 ms.

![Figure 8. Top: time per scan over the 350 s run, on a log scale. FAST-LIO on Intel (green raw, blue average) climbs from a few ms to around 40 ms as the map grows. FAST-LIO2 on Intel (cyan raw, black average) stays flat at a few ms, and on ARM (purple raw, red average) at roughly 5 ms. Bottom: number of map points. FAST-LIO2 (orange dashed) holds more points, about 2.2 × 10⁵ at the end, and is still faster; FAST-LIO (blue) keeps only the points in its FoV, so its count jumps up and down. (From the paper; values read off the plot.)](fig6.jpg)

Figure 8 shows why the average hides the real problem. FAST-LIO's time follows its map size, because building a k-d tree is O(n log n) in the number of map points in view. FAST-LIO2's time hardly moves, although its map is larger, because each update is O(log n). On ARM the time occasionally exceeds the 10 ms period; the paper says this is rare and harmless because the controller can use the IMU-propagated state for that short gap. On Intel it always stays below.

## Results

**Setup.** The data structure is tested on 18 sequences and the full system on 19 sequences, from 5 public datasets:

| Dataset | LiDAR | IMU |
|---|---|---|
| lili (from LILI-OM) | Livox Horizon, solid-state, 81.7° × 25.1° FoV, 10 Hz | 6-axis, 200 Hz |
| utbm | Velodyne HDL-32E (left one used), car up to 50 km/h | 6-axis, 100 Hz |
| ulhk | Velodyne HDL-32E, urban, many moving cars | 9-axis, 100 Hz |
| nclt | Velodyne HDL-32E, campus robot, very long runs | 9-axis, 50 Hz (interpolated to 100 Hz so LIO-SAM can run) |
| liosam (from LIO-SAM) | Velodyne VLP-16 | 9-axis, 1,000 Hz |

The nclt sequences are long: up to 111 minutes and 6.6 km. The computer is a DJI Manifold 2-C UAV board with a 1.8 GHz quad-core Intel i7-8550U and 8 GB RAM. FAST-LIO2 is also run on a Khadas VIM3 ARM board (2.2 GHz quad-core Cortex-A73, 4 GB RAM). Baselines are LILI-OM, LIO-SAM and LINS, with loop closure switched off, since FAST-LIO2 has none; their other back-end optimizations stay on. Metrics: **RMSE** of the absolute translational error (the root-mean-square position error against ground truth) on the 12 sequences with good ground truth, and **end-to-end error** (distance between start and end estimates) on the 7 sequences that return to their start. Two ablations run alongside: map sizes L of 600, 800, 1,000 and 2,000 m, and a "Feature" variant that adds FAST-LIO's (solid-state) or BALM's (spinning) feature extractor in front of FAST-LIO2.

**The data structure.** All four structures were plugged into FAST-LIO2 and timed with 5 neighbors per query. The paper's Figure 5 has two panels, shown separately below.

![Figure 5, top panel. kNN search time per point against the number of points in the tree (log scale). The ikd-Tree (dark red) stays near 5 µs up to several million points; nanoflann (yellow) is close but slightly higher at large sizes; the R*-tree (green) slows from about 5 to over 10 µs as the tree grows; the octree (blue) sits near 14–15 µs, about three times slower. (From the paper; values read off the plot.)](fig7.jpg)

![Figure 5, bottom panel. Insertion time per point (with downsampling) against tree size. All four are within a few µs on average, and the octree is the fastest. The yellow nanoflann curve has tall spikes, up to about 30 µs here, caused by its scheme of merging a series of k-d trees. Note also that nanoflann's tree grows past 10⁷ points because deleted points are only masked. (From the paper; values read off the plot.)](fig8.jpg)

**Average time per scan, all of kNN search and incremental updates (ms)**, three sequences of the 18:

| Structure | utbm 1 | nclt 1 | lili 1 |
|---|---|---|---|
| **ikd-Tree** | **18.42** | **15.64** | **10.61** |
| nanoflann | 19.22 | 20.41 | 11.13 |
| Octree | 45.00 | 42.57 | 27.15 |
| R\*-tree | 26.50 | 30.14 | 14.44 |

**Breakdown on nclt 1 (ms per scan)**

| Structure | Incremental update | kNN search | Total |
|---|---|---|---|
| **ikd-Tree** | 1.14 | **14.50** | **15.64** |
| nanoflann | 1.59 | 18.83 | 20.41 |
| Octree | **0.99** | 41.58 | 42.57 |
| R\*-tree | 2.07 | 28.07 | 30.14 |

- **Search dominates.** On every sequence the kNN search costs 4 to 14 times more than the updates, so the structure with the fastest search wins overall. The ikd-Tree has the lowest search time and the lowest total on all 18 sequences of the paper's Table III. The octree has the fastest updates on 16 of the 18 (our count), which does not help it.
- **The worst case is the point.** nanoflann looks close on average, but it never really deletes points, so its tree grew past 6 × 10⁶ points on utbm and 10⁷ on nclt, against 2 × 10⁶ and 3.6 × 10⁶ for the ikd-Tree. Its longest single update exceeded 3 s on seven utbm sequences and 7 s on three nclt sequences. The ikd-Tree's longest was 214.4 ms (nclt 2) and under 150 ms on the other 17. For a robot under feedback control, one 3-second freeze is a crash.

**Accuracy: absolute translational error (RMSE, m), part 1.** "—" means the method cannot run on that dataset (LIO-SAM needs attitude data that utbm lacks); "×" means it failed completely.

| Sequence | FAST-LIO2 | FAST-LIO2 (Feature) | LILI-OM |
|---|---|---|---|
| utbm 8 | 27.29 | 27.21 | 59.48 |
| utbm 9 | 51.6 | 53.81 | 782.11 |
| utbm 10 | 16.8 | 22.59 | 17.59 |
| ulhk 4 | 2.57 | 2.61 | **2.29** |
| nclt 4 | 8.71 | 8.5 | 317.77 |
| nclt 5 | 6.68 | 7.82 | 12.42 |
| nclt 6 | 20.96 | 20.57 | 260.76 |
| nclt 7 | 6.58 | 6.77 | 12.17 |
| nclt 8 | 30.08 | 31.17 | 276.74 |
| nclt 9 | 5.56 | 6.09 | 7.39 |
| nclt 10 | 16.29 | 16.61 | 328.87 |
| liosam 1 | 4.58 | 7.85 | 18.78 |

**RMSE (m), part 2**

| Sequence | LIO-SAM | LINS |
|---|---|---|
| utbm 8 / 9 / 10 | — / — / — | 48.17 / 54.35 / 60.48 |
| ulhk 4 | 3.52 | 3.11 |
| nclt 4 | 9461 | 65.95 |
| nclt 5 | 7.15 | 1051 |
| nclt 6 | × | 243.87 |
| nclt 7 | 22.26 | 378.99 |
| nclt 8 | 44.83 | 106.03 |
| nclt 9 | 7.43 | 11.13 |
| nclt 10 | 1077.5 | 2995.9 |
| liosam 1 | 4.75 | 880.92 |

(FAST-LIO2 here is the default 1,000 m map. The 2,000 m variant is best on utbm 8 with 25.3 m.)

**End-to-end error (m)**

| Sequence | FAST-LIO2 | FAST-LIO2 (Feature) | Others: LILI-OM / LIO-SAM / LINS |
|---|---|---|---|
| lili 6 | < 0.1 | 0.20 | 0.80 / — / — |
| lili 7 | 1.63 | 3.89 | 4.13 / — / — |
| lili 8 | 17.39 | 21.99 | **15.60** / — / — |
| ulhk 5 | 0.39 | **0.32** | 1.84 / 0.83 / 0.90 |
| ulhk 6 | < 0.1 | < 0.1 | 7.89 / 2.88 / 6.92 |
| liosam 2 | < 0.1 | < 0.1 | 1.95 / < 0.1 / × |
| liosam 3 | 9.50 | 12.11 | 13.79 / **8.61** / 29.90 |

(On lili 7 the 600 m variant does best, 1.37 m.)

**Processing time per scan (ms): FAST-LIO2**

| Sequence | 1,000 m (Intel) | Feature (Intel) | 1,000 m (ARM) |
|---|---|---|---|
| lili 6 | 12.56 | 15.35 | 45.58 |
| lili 7 | 17.61 | 21.13 | 65.89 |
| lili 8 | 15.31 | 18.37 | 57.29 |
| utbm 8 | 22.05 | 21.16 | 100.00 |
| utbm 9 | 25.44 | 17.46 | 91.05 |
| utbm 10 | 22.48 | 15.30 | 94.62 |
| ulhk 4 | 20.14 | 29.35 | 91.12 |
| ulhk 5 | 23.90 | 28.70 | 68.04 |
| ulhk 6 | 31.56 | 31.94 | 92.38 |
| nclt 4 | 15.72 | 19.98 | 69.09 |
| nclt 5 | 16.60 | 13.54 | 68.95 |
| nclt 6 | 15.84 | 14.72 | 66.64 |
| nclt 7 | 16.87 | 15.16 | 70.24 |
| nclt 8 | 14.25 | 7.94 | 57.03 |
| nclt 9 | 13.65 | 10.30 | 54.82 |
| nclt 10 | 21.79 | 20.62 | 89.65 |
| liosam 1 | 14.77 | 15.93 | 60.60 |
| liosam 2 | 11.47 | 19.68 | 45.27 |
| liosam 3 | 16.64 | 12.37 | 44.26 |

**Processing time per scan (ms): baselines, odometry + mapping**

| Sequence | LILI-OM | LIO-SAM | LINS |
|---|---|---|---|
| lili 6 | 68.95 + 58.46 | — | — |
| lili 7 | 40.01 + 83.71 | — | — |
| lili 8 | 61.80 + 79.11 | — | — |
| utbm 8 | 65.29 + 84.76 | — | 37.44 + 153.92 |
| utbm 9 | 68.94 + 97.90 | — | 38.82 + 154.06 |
| utbm 10 | 66.10 + 97.29 | — | 33.61 + 166.12 |
| ulhk 4 | 52.40 + 74.80 | 39.50 + 95.29 | 34.72 + 93.70 |
| ulhk 5 | 53.56 + 47.68 | 25.68 + 127.63 | 28.01 + 99.13 |
| ulhk 6 | 64.46 + 70.43 | 15.16 + 164.36 | 41.54 + 199.96 |
| nclt 4 | 62.49 + 98.46 | 13.38 + 184.03 | 46.43 + 188.40 |
| nclt 5 | 67.64 + 83.34 | 19.09 + 184.46 | 47.83 + 198.88 |
| nclt 6 | 76.10 + 133.25 | × | 54.48 + 195.31 |
| nclt 7 | 67.65 + 81.69 | 29.50 + 211.18 | 56.94 + 197.71 |
| nclt 8 | 53.54 + 57.54 | 16.30 + 163.09 | 53.53 + 144.95 |
| nclt 9 | 42.84 + 68.86 | 12.79 + 118.35 | 46.12 + 149.45 |
| nclt 10 | 82.92 + 130.96 | 23.13 + 324.62 | 83.12 + 252.68 |
| liosam 1 | 48.45 + 84.28 | 13.47 + 135.39 | 24.13 + 179.44 |
| liosam 2 | 42.58 + 99.01 | 13.09 + 154.69 | 20.71 + 160.66 |
| liosam 3 | 38.42 + 64.02 | 11.32 + 124.35 | 40.47 + 117.25 |

How to read these numbers:

- **How often is it the best?** The text of the paper says FAST-LIO2 or one of its variants is best on 18 of the 19 sequences. Counting the paper's own tables gives 11 of 12 for RMSE (ulhk 4 goes to LILI-OM) and 5 of 7 for end-to-end error (lili 8 to LILI-OM, liosam 3 to LIO-SAM), so 16 of 19. Either way it is clearly ahead, and it never collapses.
- **Long runs break the others.** On the long nclt sequences LILI-OM, LIO-SAM and LINS show errors of hundreds or thousands of metres on several runs. The authors attribute this to failures of the back-end optimization (sliding window or factor graph) on very long data, after which the drifting front end is all that is left. LINS also fails on liosam 2, which has fast rotations and few features.
- **Home advantage does not save LIO-SAM.** liosam 1 comes from the LIO-SAM paper, where that method is well tuned, and FAST-LIO2 is still slightly better (4.58 vs 4.75 m). Similarly LILI-OM was tuned per sequence on its own lili data, while FAST-LIO2 used one setting everywhere.
- **Direct beats features, mostly.** The paper says the direct method beats the feature variant on all RMSE sequences except nclt 4 and nclt 6, where the gap is tiny. Against the 1,000 m default, utbm 8 is a third tiny exception (27.29 vs 27.21 m). The clearest wins are liosam 1 (4.58 vs 7.85 m), utbm 10 (16.8 vs 22.59 m) and lili 7 (1.63 vs 3.89 m end-to-end), a scene with trees and open areas where feature extraction throws away useful points.
- **Map size hardly matters.** With L from 600 m to 2,000 m, accuracy and time change little. The paper says a bigger map helps when a place is revisited, but beyond 2,000 m the gain is not consistent, because drifted old points can produce false matches. Our reading of the table: the 1,000 m default is best or tied on 9 of the 12 RMSE sequences, so "bigger is better" is weak in this data.
- **Speed.** The paper's summary: 8 times faster than LILI-OM, 10 times faster than LIO-SAM and 6 times faster than LINS, counting their odometry plus mapping. FAST-LIO2's whole pipeline costs about as much as LIO-SAM's odometry alone. The paper says FAST-LIO2 is faster than the others' odometry part "except for four" sequences; by our count of the table, LIO-SAM's odometry alone is faster on five (ulhk 6, nclt 4, nclt 9, liosam 1, liosam 3).
- **Feature variant timing.** Feature extraction costs time but leaves fewer points for kNN search and the filter, so the two variants end up with similar totals, sometimes one faster, sometimes the other.
- **ARM.** The totals are 44 to 100 ms per scan, which is 10 Hz real time, in one case (utbm 8, 100.00 ms) only just. The paper says no earlier LIO system had shown 10 Hz on an ARM board.

**Real-world robustness.** All runs below use the Livox Avia at 100 Hz on the Manifold 2-C, with default settings.

![Figure 9. The flip test. (a) A 280 mm quadrotor with a forward-facing Livox Avia and an FPV camera. (b) The onboard camera image during the flip, blurred by the rotation. (c) Third-person view of the flip, with the vehicle drawn at several moments. (d) The pose estimated by FAST-LIO2 (white path and axes), which the flight controller used as feedback. (From the paper.)](fig9.jpg)

- **Aggressive flight (Figure 9).** The quadrotor hovers at 1.2 m, flips and returns to hover, under a model predictive controller that takes FAST-LIO2's state as feedback. Between 50.8 s and 51.2 s the angular velocity averages 912°/s and peaks at 1,198°/s. FAST-LIO2 needs 2.01 ms per scan on average.
- **Fast handheld motion.** The sensor is carried while running back and forth on a footbridge, at up to 7 m/s and with angular velocity around ±100°/s. After 81 m the end-to-end error is under 0.06 m.
- **Aerial mapping (Figure 14).** A larger UAV with a down-facing Avia flies over a wetland park at 30 m and 50 m, with the LiDAR at 10 Hz. Only the LiDAR and its built-in IMU are used. Average times are 19.6, 23.9 and 23.7 ms per scan for the three flights. LILI-OM fails on all three because a LiDAR facing the ground gives it too few features. The trajectories were only compared visually with the UAV's GPS/IMU navigation, because the GPS log was not available.

![Figure 14. Airborne mapping in the Hong Kong Wetland Park, built in real time; the white lines are the flight paths estimated by FAST-LIO2. (a), (b) flights at 30 m, (c) at 50 m. The red inset in (c) zooms into a road: lane marks and curbs are visible in the point cloud, the kind of fine structure a feature extractor would discard. (From the paper.)](fig10.jpg)

## Limitations

- **Odometry only.** There is no loop closure and no global optimization. RMSE values of 2.6 to 52 m on these long runs (up to 6.4 km for utbm) are normal for odometry, and they are not localization accuracy.
- **The comparison disables loop closure.** That is fair to an odometry method, but LIO-SAM and LILI-OM are designed to be used with it. For LIO-SAM the IMU data of nclt also had to be interpolated from 50 to 100 Hz, which may hurt it.
- **A filter never revises the past.** A bad update, for example from wrong plane matches, is baked into the state and the map. A smoother or factor graph can correct it later. (Our observation.)
- **Everything is a plane.** Each residual is a point-to-plane distance from 5 neighbors. There is no check for degenerate scenes such as long corridors, and the paper does not test one. (Our observation.)
- **A static world.** Moving and parked objects are inserted into the map like walls. The ulhk data contains many moving cars and FAST-LIO2 still does well there, but there is no mechanism that removes them.
- **An IMU is required, and so are per-point timestamps.** There is no LiDAR-only fallback, and deskewing needs the sampling time of every point.
- **Missing details and evaluations.** The kNN distance threshold, the convergence threshold ε, the number of iterations, the noise covariances and the map-move parameters γ and R are not given in the paper. The online extrinsic calibration is part of the state but its accuracy is never evaluated. The aerial runs have no quantitative ground truth.

## Questions you might have

**Q. Why a Kalman filter rather than a factor graph like LIO-SAM?**
A filter keeps only the current state, so each update costs the same no matter how long the robot has driven. That predictability is what makes 100 Hz on a UAV board possible. The iterated update already re-linearizes like Gauss–Newton, so within one scan it is as accurate as an optimizer. What it loses is the ability to revise earlier states, for example after a loop closure. The paper's answer is to make the odometry so good that, for many uses, no back end is needed.

**Q. If it uses raw points, why is it not slower than feature-based methods?**
Three reasons from the paper. It keeps only 1 point in 4 in time and stores the map at one point per 0.5 m cube, so the numbers stay moderate (756 points per scan in the 100 Hz test versus 447 features for FAST-LIO). The gain formula makes the filter cost linear in the number of points. And it saves the 0.9 ms of feature extraction. In the 100 Hz test, the odometry ended up at 1.69 ms for FAST-LIO2 against 1.92 ms for feature-based FAST-LIO.

**Q. Why 1.82 ms per scan on the handheld run but 12–32 ms per scan on the benchmark?**
Different scans. The handheld test uses 10 ms scans of a Livox Avia, while the benchmark uses 100 ms scans (10 Hz) of 16- and 32-line spinning LiDARs, which contain far more points. The paper does not print the number of points per scan for the benchmark, so this is our reading. Both numbers are well inside their own scan period (10 ms and 100 ms).

**Q. What happens in a long featureless corridor or parking aisle?**
The paper does not test it. From the update equation, the answer is clear: if every plane's normal is perpendicular to the corridor, no residual changes when the pose slides along it, the gain in that direction is zero, and the position along the corridor comes from IMU integration alone. That drifts quadratically with time through the accelerometer bias. There is no degeneracy detection, and nothing else (wheel speed, for instance) enters the state. Later systems added exactly these pieces.

**Q. Why not simply rebuild an ordinary k-d tree in a background thread?**
That is roughly what FAST-LIO did in the foreground, and its mapping time grew to tens of milliseconds as the map grew (Figure 8). Moving it to the background does not remove the O(n log n) cost, and while the new tree is being built, the scans being added are missing from it, so registration would use a stale map. The ikd-Tree rebuilds only the lopsided sub-tree, and its operation logger replays the missed updates so that searches always see every point.

**Q. Is the online LiDAR–IMU extrinsic calibration trustworthy?**
It is in the state and updated by the filter, so it adapts to small errors. But the paper never reports the estimated extrinsic or how fast it converges, and it says nothing about when it is observable (it needs rotation in several directions). On a car that mostly drives flat, we would treat it as a fine adjustment around a good offline calibration, not a replacement for one. (Our reading.)

**Q. What would I need to run this myself?**
A LiDAR driver that gives per-point timestamps, an IMU (the built-in IMU of a Livox sensor is enough), an initial extrinsic, and the open-source code from the hku-mars GitHub. The paper's settings are the defaults listed at the end of Step 6. On a quad-core laptop-class CPU expect a few ms per scan for a small solid-state LiDAR and around 15–30 ms for a 32-line spinning one at 10 Hz, judging from the paper's numbers.

## Practical lens

**Where it fits a parking stack.** This is the LiDAR-inertial front end to try first on a car's onboard computer. Garages are full of planes (floor, ceiling, pillars, walls), which is what the measurement model wants. The load is low enough to leave the CPU to planning, and a real-time sampling-based planner like LA3T\* (T-ASE 2025) benefits from every millisecond left in the cycle. The map is simply an ikd-Tree, so loading a pre-built garage map and localizing in it looks like a modest change (our reading; the paper does not do this), which is attractive for automated valet parking.

**What would break on a real car.**

- **No wheel odometry.** The state has no wheel input. A wheel-speed measurement of the body velocity, plus a nonholonomic pseudo-measurement (no sideways or vertical body velocity), would fit into the iterated update as extra rows of H.
- **Degenerate aisles.** In a long aisle the point-to-plane residuals say nothing about the position along the aisle (the 1-D example in Step 5). The only other information is the IMU prediction, which drifts within seconds. This is exactly where the wheel update is needed.
- **Map resolution.** With l = 0.5 m the map keeps one point per half-metre cube. A plane fitted to 5 such points spans more than a metre. Pillars, curbs and wheel stoppers are smaller than that, so an indoor setup needs a smaller l (our reading).
- **Parked cars.** They enter the map as static geometry. On the next visit, an empty slot that used to hold a car is a mismatch the filter cannot explain.
- **Ramps and multi-level garages.** The map is a single 1,000 m cube with no notion of floors; a spiral ramp with near-identical levels invites wrong plane matches between floors if drift is large. (Our concern, not tested in the paper.)

**What you could try in a week.** On one garage recording, run FAST-LIO2, KISS-ICP and LIO-SAM (loop closure off) on the onboard computer. Compare the end-point drift and the time per scan. Then add a wheel-speed velocity update to FAST-LIO2's filter and measure how the drift changes in straight aisles and on ramps. Log the eigenvalues of HᵀR⁻¹H per scan: a small one flags the degenerate aisles directly.

**Paper opportunity.** Long-term garage maps. The ikd-Tree already has a box-wise delete. Combined with a free-space check, it could remove cars that have left and keep a prior map valid across days. "Change-aware LiDAR-inertial localization for repeated indoor parking" is a concrete topic with an obvious test on a real car.

**What a 2026 reader should take from it.** The bottleneck is often the data structure, not the mathematics. A well-built iterated Kalman filter can match graph-based odometry at a fraction of the cost. Removing a hand-tuned module, here feature extraction, can improve accuracy and portability at the same time. And worst-case latency, not average latency, is what a robot in a control loop feels. Many current LIO systems descend from FAST-LIO2, so its internals are worth knowing.

## Key terms

- **Direct registration**: matching raw points to the map without extracting edge or plane features first.
- **Point-to-plane residual**: the distance from a scan point to a small plane fitted to its nearest map points.
- **Iterated Kalman filter**: a Kalman update repeated with re-linearization until convergence; equivalent to Gauss–Newton with a prior.
- **ikd-Tree**: an incremental k-d tree with point insertion, box-wise delete, on-tree downsampling and partial re-balancing in a second thread.
- **Lazy delete**: marking a point or sub-tree as deleted and removing it only at the next rebuild.
- **Backward propagation**: using IMU data to move each point of a scan to the scan end time (deskewing).
- **Solid-state LiDAR**: a LiDAR with no spinning head, usually with a small FoV and a non-repetitive scan pattern.
- **End-to-end error**: the gap between start and end estimates on a route that returns to its start.
