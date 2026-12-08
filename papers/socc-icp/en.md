> **TL;DR** SOCC-ICP does LiDAR odometry directly on a 3D semantic occupancy grid, the kind of map a planner already uses, instead of keeping a separate point-cloud map for localization. Each voxel stores a mean, a covariance, one fixed anchor point, an occupancy probability and a class distribution, and ICP uses a plane residual where the voxel is flat and a point residual elsewhere. On KITTI it drifts 0.51% without semantic labels and 0.49% with them (KISS-ICP: 0.50%), and in two indoor corridor sequences it cuts the mean position error of GenZ-ICP from 0.18–0.19 m to 0.07–0.08 m.

| At a glance | |
|---|---|
| **Task** | LiDAR-only odometry (no IMU, no loop closure) whose only map is a semantic occupancy grid |
| **Input → output** | LiDAR scan with per-point timestamps, optionally with a class label per point → 6-DoF sensor pose and a 3D semantic occupancy grid |
| **Core idea** | Keep per-voxel statistics in the occupancy grid and run ICP against them: plane residual on flat voxels, point residual elsewhere; rays that pass through a voxel erase moving objects |
| **Tested on** | KITTI (11 sequences), MulRan, Newer College, and three corridor sequences (Ground-Challenge, SubT-MRS) |
| **Headline result** | KITTI average RTE 0.51% without and 0.49% with semantics (KISS-ICP 0.50%, SAGE-ICP 0.49%); best on all four MulRan sequences |
| **Code** | Released: github.com/josch14/socc_icp, including the Radix mapping library |

## Why this paper

A self-driving stack usually carries two maps of the same place. The odometry module keeps a local point cloud so it can match the next scan against it. The planner keeps an occupancy grid so it knows where the car may drive. Both are built from the same LiDAR points, both cost memory, and they can disagree: a car that drove past may be gone from one and still be a ghost in the other.

This paper asks a simple question. If the planner's occupancy grid is already there, can the odometry be computed on it directly? The answer it gives is yes, with accuracy on par with the best ICP pipelines, and with a side effect that matters in a parking lot: an occupancy grid knows about **free space**, so objects that move away are erased from the map without any "is this a car?" rule.

For a parking and SLAM team the paper is useful in two ways. It is a compact, readable design for LiDAR odometry that reuses ideas from KISS-ICP and GenZ-ICP, so it doubles as a tour of the current ICP toolbox. And it shows what one would need to store in a planner's grid to make it good enough for localization.

## Before you read

- **ICP and scan-to-map odometry.** Iterative Closest Point (ICP) aligns a new LiDAR scan to a reference. It repeats two steps: for every scan point find the nearest reference point (a *correspondence*), then find the small rigid motion that shrinks the distances between all pairs. LiDAR odometry runs this for every scan against a map built from earlier scans (scan-to-map) and chains the motions into a trajectory. There is no loop closure, so errors accumulate as *drift*.
- **Point-to-point vs point-to-plane.** A point-to-point residual is the full 3D vector between a scan point and its map point. A point-to-plane residual only measures the distance along the surface normal, so the point may slide freely along the surface. Plane residuals are more accurate on walls and floors. Point residuals are the only option on clutter such as bushes, where there is no meaningful normal.
- **Degeneracy.** In a long corridor, every wall, floor and ceiling normal is perpendicular to the corridor. Plane residuals then say nothing about motion *along* the corridor, and the optimizer is free to slide the scan forward or backward. Point residuals on walls have the opposite fault: they pull each point to the nearest stored point and resist real sliding motion. GenZ-ICP showed that mixing both types, weighted by how planar the scene is, handles such scenes better than either alone.
- **Occupancy grid and log-odds.** Space is cut into cubes (voxels). Each voxel holds a probability that it is occupied. Each LiDAR beam gives two kinds of evidence: the voxel where the beam ends was *hit* (more likely occupied), and every voxel the beam flew through on the way was a *miss* (more likely free). Walking along the beam to find those voxels is *raycasting*. The probability is stored as log-odds, log(p / (1 − p)), because then each observation is just an addition.
- **LiDAR semantic segmentation.** A neural network gives every LiDAR point a class label such as road, building, car or pole. The paper uses an existing network, LSK3DNet, which scores 75.6% mIoU on the SemanticKITTI test set with 19 classes. SOCC-ICP treats the labels as an optional input.

## The problem

Modern LiDAR odometry is accurate, but the map it localizes against is built for registration only. The paper lists the common choices and what they lack.

| Map used for odometry | Examples | What is missing |
|---|---|---|
| Downsampled points in a voxel hash | KISS-ICP, GenZ-ICP | No notion of free space. A moving car leaves a trail of points that stays in the map. A separate grid is still needed for planning. |
| Surfels, features, Gaussians per voxel | SuMa, LOAM, NDT-LOAM, VoxelMap | Same: a model of surfaces only. The paper notes that NDT methods have Gaussian voxels but no probabilistic occupancy and so no explicit free space. |
| Any of the above plus class-based filtering | SuMa++, SA-LOAM, SAGE-ICP | Points of "dynamic" classes are suppressed by label. But a parked car has the same label as a moving one, so the filter either keeps moving cars or throws away good static geometry. The paper cites SuMa++ for the observation that class-level filtering can hurt accuracy. |
| Occupancy grid | 2D methods; localization on a pre-built 3D grid; KISS-SLAM builds a grid after pose estimation | In 3D the grid has been an output of odometry or a fixed prior map, not the map that online odometry registers against. |

Figure 2 of the paper shows the ghost-trail problem. A car drives past the sensor over 4.5 seconds.

![Figure 2, left two columns. Rows are t = 0.5, 2.0, 3.5 and 5.0 s. Left: the input scan, with the moving car circled in red. Right: the local map of KISS-ICP at the same time. Look at the faint blue streak that grows from row to row: every past position of the car is still in the map. (From the paper.)](fig3.jpg)

In the right column of the figure above, the streak across the road is the car at all its earlier positions. The next scan can latch onto those stale points. The paper says such traces "can degrade odometry accuracy".

## Key idea

Use one data structure for both jobs. The map is a 3D occupancy grid, and each voxel stores a little more than "occupied or not": enough geometry to act as an ICP target, and enough semantics to tell how much to trust it.

Three things follow from that choice.

1. **The voxel statistics choose the residual.** From the covariance of the points in a voxel one can tell whether the surface inside is flat. Flat voxels get a point-to-plane residual, the rest get point-to-point, and the two groups are blended by their share of the correspondences (the GenZ-ICP recipe).
2. **Free space cleans the map.** Every beam lowers the occupancy of the voxels it passes through. A voxel that held a car a second ago is now crossed by beams that reach the road behind it, so its occupancy falls and it leaves the set of ICP targets. No class rule is needed, and a parked car stays in the map for as long as it stays parked.
3. **Semantics is optional fine-tuning.** If labels exist, they adjust how densely each class is sampled, how fast each class fades under misses, and how much a correspondence counts when the labels of point and voxel disagree. Without labels everything still runs.

**An analogy.** Think of a parking attendant with a paper chart of the lot, one box per bay. In each box he notes how sure he is that the bay is taken, what is in it, and a pin at the spot where he first saw something there. When he can see straight through a bay to the wall behind, he lowers his confidence that the bay is taken. To work out where he is standing, he compares what he sees with the pins in the boxes he is sure about, and he trusts long flat things (walls) for sideways distance and odd-shaped things (a pillar, a trolley) for position along the aisle. He never needs a second notebook just for finding his way.

| | Usual ICP odometry | SOCC-ICP |
|---|---|---|
| Map | Points in a voxel hash, for registration only | 3D occupancy grid with statistics, also usable for planning |
| Moving objects | Stay as ghost points, or are removed by class label | Erased when beams pass through their voxels |
| Residual type | One type, or planarity computed from map points | Chosen per voxel from its stored covariance |
| Correspondence weight | Robust kernel | Robust kernel × occupancy × semantic agreement |
| Semantics | Required, or not used | Optional |

## How it works

```flow
1. Label and deskew the scan | An optional network labels every point; a constant-velocity guess undoes the motion distortion of the scan.
2. Downsample per class | Voxel downsampling with a class-dependent voxel size keeps poles and ground dense and drops people.
3. Find correspondences | Each point is matched to the nearest anchor point among occupied voxels, within an adaptive distance.
4. Choose the residual | Flat voxels (τ < 0.1) get point-to-plane, the others point-to-point; the two groups are blended by their counts.
5. Weight and solve | Each pair is weighted by robust kernel × occupancy × semantic agreement, then steps 3–5 repeat until convergence.
6. Update the grid | The full labelled scan is inserted at the new pose: hits raise occupancy, rays lower it, statistics and class distributions are refreshed.
```

![Figure 1, top half. Left: one labelled LiDAR scan (colour = class). Right: the semantic occupancy grid it is aligned to, drawn as coloured cubes of 0.5 m. The three circles on the grid mark the voxels that are enlarged in the next figure. (From the paper.)](fig1.jpg)

Before the steps, here is what the map holds, because every step reads or writes it.

**What one voxel stores.** The grid is maintained by Radix, the authors' open-source library built on Bonxai, a sparse voxel grid that stores only the regions that contain data and gives near-constant-time access. The paper calls the grid "rolling" but does not give its extent. Each voxel i holds seven things:

```
V_i = ( μ_i, Σ_i, q_i⁽¹⁾, n_i, p_occ_i, p_i, c_i )
```

| Symbol | What it is | What it is used for |
|---|---|---|
| μ_i | Mean of all points ever inserted into the voxel | Geometry summary |
| Σ_i | 3×3 covariance of those points | Flatness test and surface normal |
| q_i⁽¹⁾ | The **first** point inserted into the voxel, never changed | The ICP target (the "anchor") |
| n_i | Number of accumulated points | The flatness test needs at least five |
| p_occ_i | Occupancy probability, 0 to 1 | Which voxels are ICP targets, and their weight |
| p_i | Probability for each of the K + 1 classes, summing to 1 | Semantic weight |
| c_i | The most probable class | Label matching |

Class 0 means "unlabelled". When no segmentation network is used, every point is class 0 and the method becomes purely geometric.

### Step 1: Label and deskew the scan

The raw scan Q is passed through the segmentation network, which gives the labelled scan S: pairs (q_j, c_j) of a 3D point and a class.

A spinning LiDAR takes about a tenth of a second per revolution, and the car moves during that time, so the scan is slightly smeared. As in KISS-ICP, a **constant-velocity model** assumes the sensor keeps moving as it did between the last two scans. That prediction does two jobs: it moves each point to where it would have been at one common instant, using the point's timestamp (deskewing), and it gives ICP its starting pose.

### Step 2: Downsample per class

ICP does not need every point. Voxel downsampling lays a temporary grid over the scan and keeps one point per cell. SOCC-ICP does this separately for each class c with its own cell size:

```
v_c = α_c · v_adapt
```

v_adapt is the adaptive voxel size inherited from KISS-ICP (this paper does not restate how it is set), and α_c is a factor per class. A smaller α_c means smaller cells, so more points of that class survive.

| Class group | α_c | Effect |
|---|---|---|
| person, bicyclist, motorcyclist | 0.0 | Removed entirely: they "rarely provide stable geometric constraints" |
| pole, traffic-sign | 0.75 | Kept denser: small but distinctive |
| road, parking, sidewalk, terrain | 0.8 | Kept denser: ground returns are sparse compared with vertical structures |
| everything else | 1.0 | Default |

A quick numeric feel: cutting the cell edge to 0.75 of the default gives up to 1 / 0.75³ ≈ 2.4 times as many cells in a volume, and up to 1 / 0.75² ≈ 1.8 times as many on a surface (our arithmetic). So poles get roughly twice the say they would otherwise have.

Two details differ from earlier work. Cars are **not** removed here; moving ones are handled later by free space. And each cell keeps the **mean** of its points rather than one of the original points, which the authors found to work better than the single-point choice of KISS-ICP. The class-wise results are merged into the downsampled scan S\*.

### Step 3: Find correspondences

Only voxels with p_occ ≥ 0.5 are candidates. For each point of S\*, a nearest-neighbour search finds the closest **anchor** q⁽¹⁾ among those voxels. A pair is kept only if its distance is below an adaptive threshold, taken from KISS-ICP, that grows when the recent motion was hard to predict and shrinks when it was smooth.

Why match to the first-inserted point and not to the voxel centre or the running mean? The centre of a 0.5 m cube has nothing to do with where the surface actually is inside it. The running mean is on the surface, but it moves every time new points arrive, so the target that ICP aims at keeps shifting. The first point is a real measurement and never moves. The paper calls this a "stable geometric scaffold", and the ablation backs it: on KITTI the error is 0.491% with the first point, 0.508% with the running mean, and 0.985% with the voxel centre.

### Step 4: Choose the residual

For each matched voxel with at least five points, the three eigenvalues λ1 > λ2 > λ3 of its covariance Σ are computed. They are the variances of the points along the three principal directions of the cloud inside the voxel. The paper then uses the **surface variation**

```
τ = λ3 / (λ1 + λ2 + λ3)
```

This is the share of the total spread that lies along the thinnest direction. A perfect plane has no thickness, so τ = 0. A round blob spreads equally in all directions, so τ = 1/3, the largest possible value. The voxel counts as planar when τ < τ_planar = 0.1.

A toy calculation (toy numbers for illustration, not from the paper). A piece of wall that fills a 0.5 m voxel has variance of about 0.5² / 12 ≈ 0.021 m² in each of its two in-plane directions. With 2 cm of range noise the variance across the wall is 0.0004 m². Then τ = 0.0004 / (0.021 + 0.021 + 0.0004) ≈ 0.01: clearly planar. A bush with variances 0.020, 0.015 and 0.010 gives τ = 0.010 / 0.045 ≈ 0.22: not planar.

![Figure 1, bottom half: three real voxels of 0.5 m. Dots are the labelled points in the voxel, the red dot is the mean, the pink ellipsoid is the covariance and the red arrows are its eigenvectors. Left: scattered green points, τ = 0.216 > 0.1, not planar. Middle: a vertical sheet of yellow points, τ = 0.037, planar. Right: a nearly horizontal sheet of purple and magenta points, τ = 0.023, planar. (From the paper.)](fig2.jpg)

Figure 1 (bottom half, above) shows the test on three voxels of the real map. The left voxel is a cloud of scattered points with a nearly round ellipsoid, and it fails the test with τ = 0.216. The middle and right voxels are thin sheets, one vertical and one almost horizontal, and pass with τ = 0.037 and 0.023. Our reading of the colours, which follow the usual SemanticKITTI palette, is vegetation, building and road or sidewalk; the paper gives no legend.

The residual then depends on the result. The paper refers to GenZ-ICP for the formulas; in their standard form they are:

```
planar voxel:      e_pl = n · (T s − q⁽¹⁾)       one number
non-planar voxel:  e_po = T s − q⁽¹⁾             a 3D vector
```

Here s is the scan point, T the pose being estimated, q⁽¹⁾ the anchor, and n the unit normal of the voxel: the eigenvector of Σ that belongs to the smallest eigenvalue λ3. The plane residual says "the point should lie on the plane through the anchor with normal n; where on the plane does not matter". The point residual says "the point should be at the anchor". The paper does not say what happens to voxels with fewer than five points; our reading is that they are treated as non-planar.

This is where storing Σ pays off. One anchor per 0.5 m voxel is a very sparse target for point-to-point matching, but on a flat voxel the anchor only has to fix the plane's offset, and the normal comes from all the points the voxel has ever seen.

The two groups are blended in one cost:

```
J(ΔT) = α · Σ_planar ‖e_pl‖²  +  (1 − α) · Σ_non-planar ‖e_po‖²
α = N_pl / (N_pl + N_po)
```

N_pl and N_po are the numbers of planar and non-planar pairs, and ΔT is the pose increment of this ICP iteration. If 900 pairs are planar and 100 are not, α = 0.9, so the plane terms count with 0.9 and the point terms with 0.1. In a forest most pairs are non-planar, α is small, and the method behaves like point-to-point ICP. In a street with facades and road, α is large and it behaves like point-to-plane ICP. In between it moves smoothly, with no switch to tune.

A warning about notation: the paper uses the letter α for three different things, the blend weight here, the class factor α_c in Step 2, and the smoothing rate of the class distribution in Step 6. They are unrelated.

### Step 5: Weight and solve

Every pair gets a weight between 0 and 1 that is the product of three factors:

```
w = w_gm · w_occ · w_sem
```

**w_gm, the robust kernel.** A Geman–McClure kernel, as in KISS-ICP. A pair with a small residual keeps a weight near 1; a pair with a large residual, most likely a wrong match, is pushed toward 0. The paper does not print the kernel or its scale and points to KISS-ICP for both.

**w_occ, the occupancy weight.**

```
w_occ = (p_occ)^γ        with γ = 1.5
```

A voxel that has been hit many times and rarely seen through has p_occ near 1 and full weight. A voxel that barely counts as occupied gets less. With γ = 1.5: p_occ = 0.9 gives 0.85, p_occ = 0.55 (a voxel hit exactly once, see Step 6) gives 0.41, and p_occ = 0.5, the lowest value still admitted, gives 0.35. So a brand-new voxel has about half the pull of an established one.

**w_sem, the semantic weight.** First a match test: the labels of the scan point (c) and of the voxel (c_i) match if they are equal or if either one is "unlabelled". Then

```
w_sem = w_lower + match · (1 − w_lower) · p_i        with w_lower = 0.25
```

where match is 1 or 0 and p_i here is the probability of the voxel's most likely class. Three cases:

| Case | w_sem |
|---|---|
| Labels match, voxel is 90% sure of its class | 0.25 + 0.75 × 0.9 = 0.925 |
| Labels match, voxel is only 60% sure | 0.25 + 0.75 × 0.6 = 0.70 |
| Labels disagree | 0.25 |

A mismatch is never thrown away, only cut to a quarter. The paper only calls w_lower "a fixed weight for non-matching labels"; our reading of the reason is that a segmentation network is wrong often enough that a hard rejection would discard good geometry. Without a segmentation network every label is 0, every pair matches, and, on our reading, the class distribution sits entirely on class 0 so that w_sem = 1.

The final cost of one ICP iteration is the blend from Step 4 with the weights inside the sums:

```
J(ΔT) = α · Σ_planar w_i ‖e_pl,i‖²  +  (1 − α) · Σ_non-planar w_i ‖e_po,i‖²
```

Minimizing J gives the increment ΔT. It is applied, correspondences are searched again, and the loop repeats until convergence.

### Step 6: Update the grid

With the pose known, the **full** labelled scan (not the downsampled one) is transformed into the map frame and inserted. Three things are updated.

**Geometry.** μ_i, Σ_i and n_i are updated incrementally with the new points. If the voxel is new, its first point becomes the anchor q⁽¹⁾.

**Occupancy**, with the log-odds rule of OctoMap. Write L = log(p_occ / (1 − p_occ)). A voxel starts at p_occ = 0.5, so L = 0. Then

```
hit:   L ← L + ℓ(p_hit)        ℓ(p) = log(p / (1 − p))
miss:  L ← L + ℓ(p_miss)       negative, because p_miss < 0.5
```

A hit means a point of the scan fell inside the voxel. A miss means a ray from the sensor to some farther point passed through it. The settings are p_hit = 0.55 and p_miss = 0.49 by default, and with semantics p_miss = 0.498 for static classes (such as building) and 0.475 for potentially moving classes (such as car).

What these numbers mean, in natural-log units (our arithmetic):

| Event | Change of L | Misses needed to undo one hit |
|---|---|---|
| Hit, p_hit = 0.55 | +0.20 | |
| Miss, default 0.49 | −0.040 | about 5 |
| Miss, moving class 0.475 | −0.10 | about 2 |
| Miss, static class 0.498 | −0.008 | about 25 |

So a hit is strong evidence and a single miss is weak, which protects thin or grazing surfaces from being erased by rays that clip their voxel. A voxel labelled as a car fades more than twice as fast as an unlabelled one, and a building voxel is five times harder to erase. This is how semantics helps with dynamic objects here: not by deleting cars, but by trusting evidence of emptiness sooner where the content could move. The paper does not say whether a voxel is updated once per scan or once per ray.

**Semantics.** For the N_i new points that fell into voxel i, count the share of each class, p̂_i,k. Then blend with the old distribution by an exponential moving average (EMA):

```
p′_i,k = α · p_i,k + (1 − α) · p̂_i,k        with α = 0.8
```

Each scan contributes 20% and the past keeps 80%. Example: a voxel is 100% "vegetation" and from now on all new points say "fence". The fence share goes 0.20, 0.36, 0.49, 0.59, so the label c_i flips at the fourth scan. The authors chose an EMA over Bayesian accumulation because it has bounded memory: a voxel that was vegetation for 500 scans would take very long to flip under pure counting. They admit it is "not strictly Bayesian optimal".

The grid after this step is both the target for the next scan and the map a planner would read.

**Settings.** Voxel size 0.5 m, τ_planar = 0.1, γ = 1.5, w_lower = 0.25, EMA α = 0.8, p_hit = 0.55. These were chosen for driving and "verified on the KITTI dataset". Two exceptions for the runs without semantics: p_miss = 0.475 on MulRan, and voxel size 0.2 m with p_miss = 0.485 on the corridor sequences. The system runs on ROS 2 Humble, with Radix as a separate node and the registration written in Python.

## Worked example

**Part 1. One voxel as a car drives through it.** Toy numbers for illustration, not from the paper; the update rule and the probabilities are the paper's. Assume one update per scan and a 10 Hz LiDAR. A car crosses the aisle of a parking garage and is inside voxel A only during scan 1. Voxel B is on the wall behind and is hit in every scan.

| Scan | Voxel A (labelled car, miss = −0.10) | Voxel B (wall, hit = +0.20) |
|---|---|---|
| 1 | Hit: L = 0.20, p_occ = 0.55, w_occ = 0.41 | L = 0.20, p_occ = 0.55 |
| 2 | Ray to the wall passes through: L = 0.10, p_occ = 0.525 | L = 0.40, p_occ = 0.60 |
| 3 | Miss: L ≈ 0.00, p_occ ≈ 0.50, still just a target | L = 0.60, p_occ = 0.65 |
| 4 | Miss: L = −0.10, p_occ = 0.475. No longer a target | L = 0.80, p_occ = 0.69 |
| 10 | Free | L = 2.0, p_occ = 0.88, w_occ = 0.83 |

The car's trace is out of the map 0.3 s after the car left, and even while it was in the map it had half the weight of a mature wall voxel. Without labels the miss is −0.04, and the same voxel needs six scans (0.6 s) to drop out. Now suppose the car had parked in voxel A instead: it would be hit in every scan, its occupancy would climb exactly like the wall's, and it would serve as a perfectly good landmark until the day it leaves.

**Part 2. The weight of two pairs.** Toy numbers again. A scan point labelled "building" is matched to the wall voxel B, whose top class is "building" with probability 0.9, with a small residual (w_gm = 0.95). A second point labelled "vegetation" is matched to the fresh car voxel A.

| | Wall pair | Stale-car pair |
|---|---|---|
| Residual type | τ small, so point-to-plane | Point-to-point |
| w_gm | 0.95 | 0.95 |
| w_occ | 0.88^1.5 = 0.83 | 0.55^1.5 = 0.41 |
| w_sem | 0.25 + 0.75 × 0.9 = 0.925 | 0.25 (labels disagree) |
| **w** | **0.73** | **0.10** |

The second pair counts seven times less, before the robust kernel has even noticed anything wrong.

**Part 3. The real case in Figure 2.** The paper shows the same scene as in the earlier figure, now in SOCC-ICP's own map with and without free-space updates. The table below is our description of what the figure shows.

![Figure 2, right two columns. Rows are again t = 0.5, 2.0, 3.5 and 5.0 s. Left: SOCC-ICP with free-space updates switched off. A row of blue (car) voxels grows across the magenta road as the car drives through. Right: the full method. The road stays clean in every row, while the separate blue clusters (cars that do not move) remain. (From the paper.)](fig4.jpg)

| Time | Without free-space updates | With free-space updates |
|---|---|---|
| 0.5 s | The car has just entered the scene; the map shows only a few separate blue (car) clusters | Same |
| 2.0 s | A blue bar of "car" voxels lies along the first half of the crossing | No bar |
| 3.5 s | The bar spans the road and a second segment appears at the lower left | No bar |
| 5.0 s | The whole path of the car is frozen into the map as a wall of voxels | The road is clear; the separate car clusters are unchanged |

On the whole KITTI benchmark, switching the free-space updates off raises the average translational error from 0.491% to 0.501%. The effect on the drift number is small. The effect on the map is not: a planner would read the frozen bar as a blocked road (our reading).

## Results

**Setup.** Four groups of data: KITTI odometry (11 driving sequences), MulRan (driving in Korea with a different LiDAR, each sequence recorded three times and averaged), Newer College (handheld LiDAR on a campus), and three corridor sequences that GenZ-ICP used to test degeneracy. Semantic labels are used only on KITTI. The paper's table marks MULLS, CT-ICP, SuMa and SuMa++ as SLAM systems (they include loop closure) and lists KISS-ICP, GenZ-ICP, LOAM, SA-LOAM and SAGE-ICP as odometry. SOCC-ICP is pure scan registration, like KISS-ICP and GenZ-ICP. Most baseline numbers are copied from the original papers; the authors re-ran KISS-ICP on KITTI.

**Metrics.** RTE (relative translational error, %) is the KITTI drift measure: the position error over sub-sequences of 100–800 m, divided by their length. 0.5% means half a metre of drift per 100 m. RRE is the same for rotation, in degrees per 100 m. For the corridors the paper reports APE (absolute pose error: how far each estimated position is from ground truth over the whole run) and RPE (relative pose error: the error of the motion between nearby poses), translation part only, in metres.

**KITTI, averages over the 11 sequences.** A star marks methods that use semantic labels.

| Method | Marked as SLAM | Avg RTE % | Avg RRE °/100 m |
|---|---|---|---|
| MULLS | yes | 0.52 | 0.13 |
| CT-ICP | yes | 0.53 | not given |
| SuMa | yes | 0.83 | 0.36 |
| SuMa++ \* | yes | 0.70 | 0.29 |
| LOAM | no | 0.84 | not given |
| SA-LOAM \* | no | 0.76 | 0.31 |
| KISS-ICP | no | 0.50 | 0.15 |
| GenZ-ICP | no | 0.51 | not given |
| SAGE-ICP \* | no | 0.49 | 0.15 |
| SOCC-ICP, no semantics | no | 0.51 | 0.15 |
| **SOCC-ICP \*** | no | **0.49** | **0.14** |

**KITTI per sequence, geometric methods** (RTE % / RRE; GenZ-ICP reports RTE only).

| Sequence | KISS-ICP | GenZ-ICP | SOCC-ICP, no semantics |
|---|---|---|---|
| 00 urban | 0.51 / 0.19 | 0.56 | 0.51 / 0.20 |
| 01 highway | 0.72 / 0.11 | 0.80 | 0.86 / 0.12 |
| 02 urban | 0.52 / 0.15 | 0.50 | 0.55 / 0.16 |
| 03 country | 0.66 / 0.16 | 0.68 | 0.56 / 0.21 |
| 04 country | 0.35 / 0.14 | 0.40 | 0.39 / 0.10 |
| 05 country | 0.30 / 0.14 | 0.28 | 0.29 / 0.15 |
| 06 urban | 0.26 / 0.08 | 0.28 | 0.27 / 0.08 |
| 07 urban | 0.32 / 0.16 | 0.35 | 0.30 / 0.15 |
| 08 urban | 0.82 / 0.18 | 0.81 | 0.79 / 0.21 |
| 09 urban | 0.49 / 0.13 | 0.49 | 0.42 / 0.13 |
| 10 country | 0.54 / 0.19 | 0.50 | 0.62 / 0.19 |

**KITTI per sequence, with semantics** (RTE % / RRE).

| Sequence | SAGE-ICP \* | SOCC-ICP \* | RTE change from adding semantics to SOCC-ICP |
|---|---|---|---|
| 00 | 0.51 / 0.19 | 0.50 / 0.20 | −0.01 |
| 01 | 0.67 / 0.11 | 0.71 / 0.09 | −0.15 |
| 02 | 0.51 / 0.16 | 0.51 / 0.15 | −0.04 |
| 03 | 0.64 / 0.17 | 0.65 / 0.19 | +0.09 |
| 04 | 0.33 / 0.13 | 0.37 / 0.10 | −0.02 |
| 05 | 0.29 / 0.14 | 0.26 / 0.13 | −0.03 |
| 06 | 0.26 / 0.09 | 0.27 / 0.09 | 0 |
| 07 | 0.32 / 0.15 | 0.30 / 0.16 | 0 |
| 08 | 0.81 / 0.18 | 0.80 / 0.20 | +0.01 |
| 09 | 0.47 / 0.14 | 0.45 / 0.12 | +0.03 |
| 10 | 0.55 / 0.17 | 0.56 / 0.17 | −0.06 |

The last column is our subtraction of the two SOCC-ICP rows of the paper's Table I.

**MulRan** (RTE %, no semantics).

| Method | KAIST | DCC | Riverside | Sejong |
|---|---|---|---|---|
| MULLS (SLAM) | 2.94 | 2.96 | 5.42 | 5.93 |
| KISS-ICP | 2.28 | 2.34 | 2.89 | 4.69 |
| GenZ-ICP | 2.27 | 2.39 | 3.01 | 4.62 |
| **SOCC-ICP** | **2.17** | **2.11** | **2.74** | **4.25** |

**Newer College** (RTE %, no semantics).

| Method | Short experiment | Long experiment |
|---|---|---|
| MULLS (SLAM) | 0.82 | 1.23 |
| CT-ICP (SLAM) | 0.48 | 0.58 |
| KISS-ICP | 0.51 | 0.96 |
| GenZ-ICP | 0.46 | 0.94 |
| **SOCC-ICP** | **0.45** | 0.94 |

**Corridors** (translation errors in metres, no semantics). APE is given as mean / max / RMSE, RPE as mean / RMSE.

| Ground-Challenge Corridor1 (zigzag) | APE | RPE |
|---|---|---|
| CT-ICP | 0.44 / 1.05 / 0.54 | 0.05 / 0.06 |
| KISS-ICP | 1.70 / 4.76 / 2.17 | 0.12 / 0.15 |
| GenZ-ICP | 0.19 / 0.49 / 0.24 | 0.04 / 0.06 |
| **SOCC-ICP** | **0.08 / 0.22 / 0.09** | **0.02 / 0.04** |

| Ground-Challenge Corridor2 (straight) | APE | RPE |
|---|---|---|
| CT-ICP | 1.04 / 2.36 / 1.30 | 0.12 / 0.14 |
| KISS-ICP | 0.54 / 1.34 / 0.68 | 0.14 / 0.16 |
| GenZ-ICP | 0.18 / 0.41 / 0.20 | 0.12 / 0.14 |
| **SOCC-ICP** | **0.07 / 0.21 / 0.08** | **0.02 / 0.03** |

| SubT-MRS Long Corridor | APE | RPE |
|---|---|---|
| CT-ICP | 44.18 / 60.14 / 45.66 | 0.19 / 0.68 |
| KISS-ICP | 6.83 / 19.05 / 8.72 | 0.10 / 0.14 |
| **GenZ-ICP** | **1.69 / 4.32 / 1.99** | **0.06 / 0.09** |
| SOCC-ICP | 1.72 / 4.41 / 2.00 | 0.07 / 0.10 |

**Ablation on KITTI** (average RTE % / RRE, all with semantics).

| Variant | RTE / RRE |
|---|---|
| Full SOCC-ICP | 0.491 / 0.144 |
| Anchor = voxel centre | 0.985 / 0.480 |
| Anchor = running mean | 0.508 / 0.151 |
| Anchor = mean, with exponential decay of mean and covariance | 0.494 / 0.148 |
| No free-space updates | 0.501 / 0.145 |
| No occupancy weight w_occ | 0.494 / 0.144 |
| No semantic weight w_sem | 0.495 / 0.142 |
| Downsampling without semantics | 0.498 / 0.149 |

How to read these numbers:

- **The main claim holds: a grid is enough.** Without any labels SOCC-ICP averages 0.51% on KITTI, between KISS-ICP (0.50%) and GenZ-ICP (0.51%). It is not better there; it is equal while delivering a planner-ready map. Per sequence it beats both on 03, 07, 08 and 09 and loses to both on 01 (highway, 0.86 vs 0.72 for KISS-ICP) and 10 (country, 0.62 vs 0.54).
- **Semantics gives a small gain, mostly from two sequences.** The average moves from 0.51% to 0.49%. Six sequences improve, three get worse and two are unchanged, as the paper says. The paper calls the three losses "minor", but sequence 03 goes from 0.56 to 0.65. The largest gains are on the highway (01, −0.15) and on 10 (−0.06), the two sequences where the geometric version trailed KISS-ICP the most.
- **MulRan is the clearest win**: roughly 5–10% lower RTE than KISS-ICP on every sequence (for example DCC 2.11 vs 2.34). Note that p_miss was changed to 0.475 for this dataset.
- **Corridors.** In the two Ground-Challenge corridors the mean absolute error drops to less than half of GenZ-ICP's (0.08 vs 0.19 m and 0.07 vs 0.18 m). In the long SubT-MRS corridor the two are equal within 2% (1.72 vs 1.69 m), and both are four times better than KISS-ICP (6.83 m). The paper is careful here: it says SOCC-ICP "inherits" the robustness of GenZ-ICP's adaptive residuals.
- **Only one ablation is large.** Using the voxel centre as anchor doubles the error (0.985%). Every other switch moves the average by 0.003–0.017 percentage points. The components are individually modest, which the paper states itself.

Finally, the map. On KITTI sequence 07 the paper compares the grid built by SOCC-ICP (estimated poses, predicted labels) with one built from ground-truth poses and ground-truth SemanticKITTI labels.

![Figure 3, panels (a) and (b). Left: satellite image of the KITTI 07 area. Right: the road voxels of both maps overlaid, ground truth in white drawn on top of SOCC-ICP in pink. Where pink shows at the edges of the white roads, the two maps differ; it is a thin fringe. (From the paper.)](fig5.jpg)

![Figure 3, panels (c) and (d). Left: the semantic grid from ground-truth poses and labels. Right: the grid from SOCC-ICP alone, without loop closure. Magenta is road, yellow buildings, green vegetation. The road network closes on itself in both. (From the paper.)](fig6.jpg)

In panel (b) the pink fringe is thin and the loop of streets closes without a visible double road, even though no loop closure is used. This is one sequence and a visual check, not a metric.

## Limitations

- **No runtime numbers.** The registration is in Python and the authors call the system "a proof of concept and not optimized for efficiency". Real-time operation is stated as "achievable with a native implementation", not measured. For an odometry paper this is the largest gap.
- **The memory argument is not measured either.** Removing the duplicate map is the motivation, but there is no table of memory use against KISS-ICP plus a separate grid.
- **Semantic gains are small and tested in one place.** Only KITTI has labels. The segmentation network is trained on SemanticKITTI, whose training split is made of the same KITTI sequences 00–10 that are evaluated here (sequence 08 is its validation split). So the labels are likely better than they would be in a new city. This is our observation; the paper does not discuss it.
- **Differences of 0.01–0.02 percentage points, without repeated runs.** The ablations other than the anchor choice are within 0.017 of each other, on the dataset the parameters were verified on. No variance is reported.
- **No ablation of the adaptive residual.** The corridor claim rests on the point/plane blend, but there is no "point-to-point only" or "point-to-plane only" run of SOCC-ICP itself.
- **Parameters did change between datasets.** p_miss on MulRan, and voxel size and p_miss on the corridors. The corridor baselines come from the GenZ-ICP paper, where all methods were tuned per sequence.
- **Free-space updates need a line of sight.** A voxel is cleared only when a beam passes through it and returns from something behind. A trace hidden behind another object, or under open sky with nothing behind it, stays (our reading of how raycasting works; the paper shows only the success case).
- **Missing details.** The extent of the rolling grid, the adaptive voxel size, the kernel scale, and what happens to the anchor when a voxel is freed and later occupied again are not given. The code is public, so these can be looked up.
- **No IMU and no loop closure.** Both are named as future work.

## Questions you might have

**Q. NDT and VoxelMap also keep a Gaussian per voxel. What is new here?**
Those maps describe surfaces only. They have no occupancy probability and no free space, so they cannot erase something that left, and a planner cannot use them directly. SOCC-ICP also does not maximize a Gaussian likelihood as NDT does. It extracts an ordinary point (the anchor) and an ordinary normal from the voxel and runs standard ICP residuals on them.

**Q. How is this different from GenZ-ICP?**
The blend of point-to-plane and point-to-point residuals with α = N_pl / (N_pl + N_po) is taken from GenZ-ICP, and the paper says so. What differs is the map: GenZ-ICP keeps a point-cloud local map, while SOCC-ICP reads planarity from the covariance stored in each grid voxel, adds occupancy and semantic weights, and gets dynamic-object removal from raycasting.

**Q. Why is the anchor the first point? Is that not an arbitrary, noisy point?**
It is one noisy measurement, yes. But it is on the real surface and it never moves, and on planar voxels its noise only matters along the normal. The alternatives were tested: the voxel centre gives 0.985% RTE, the running mean 0.508%, the first point 0.491%. The authors' explanation is that a target that shifts as measurements arrive makes scan registration less consistent.

**Q. Are parked cars removed from the map?**
No. Only people, bicyclists and motorcyclists are dropped, and only from the downsampled scan used for registration. A parked car keeps getting hit, so its voxels stay occupied and it is used for alignment. Its label only makes it fade faster (p_miss 0.475 instead of 0.498) once beams start passing through where it stood.

**Q. What exactly happens when I have no segmentation network?**
All points get class 0. Every α_c is 1.0, the default p_miss = 0.49 is used for every voxel, and every pair counts as a semantic match. This is the "Ours (w/o sem.)" row: 0.51% on KITTI, and it is the only version tested on MulRan, Newer College and the corridors.

**Q. Why do the labels help so little?**
The paper does not analyze it. Our reading: the geometric pipeline already handles the two things labels are usually used for. Moving objects are removed by free space, and outliers by the robust kernel. What remains for semantics is better sampling of poles and ground and a mild down-weighting of mixed voxels, which matters most where geometry is poor, such as the highway of sequence 01.

**Q. Can I run it on my robot today?**
The code and the Radix library are public and run on ROS 2 Humble. You need a LiDAR with per-point timestamps for deskewing; labels are optional. It is likely slower than KISS-ICP, since registration is in Python, but the paper gives no timing.

## Practical lens

**Where it fits a parking stack.** Sampling-based parking planners (for example TargetTree-RRT\*, T-ASE 2022, and its successors) need an occupancy map, and localization needs a registration target. This paper says those can be one structure. Its weighting is also close in spirit to AVM SLAM that weights GICP to cope with AVM distortion error (Sensors 2023); here the map itself says how reliable each cell is, through w_occ and w_sem. The dynamic-object handling matches a garage well. A car that is parked is a good landmark, and a car that pulls out should vanish, and that is exactly the behaviour of free-space updates. The corridor results are the relevant ones for long garage aisles.

**What would break on a real car.**

- **Speed.** A Python registration loop with ROS 2 service calls to another node is not something that can go on an onboard computer as is, and there is no timing to plan around.
- **Resolution.** 0.5 m voxels are fine for 0.5% drift on a road but too coarse for a map a parking planner reads, where clearances are tens of centimetres. The authors used 0.2 m in the corridors; the cost in memory and time at that size is not reported.
- **Labels.** The semantic part depends on a network trained on outdoor driving classes. A garage has pillars, walls, ramps and parked cars, and the paper's class table (road, sidewalk, terrain, traffic-sign) does not carry over. Running without semantics first is the safer start.
- **Slow and stopped cars.** A car waiting in the aisle for 30 seconds becomes a confident voxel cluster. That is correct for planning, but when it finally drives off it takes many misses to clear. The paper tests no such case.
- **No IMU, no loop closure.** On ramps between floors and in repetitive pillar rows, LiDAR-only scan matching is where trouble should be expected, and nothing in the method addresses repetitive structure.

**What you could try in a week.** Run the released code without semantics on a LiDAR log from a parking garage with the paper's corridor settings (0.2 m voxels, p_miss = 0.485), next to KISS-ICP and GenZ-ICP. Check three things: drift along a long aisle, how many scans a passing car's trace survives in the grid, and whether the resulting grid is clean enough to hand to a parking planner unchanged. Measure the time per scan, since the paper does not.

**Paper opportunity.** The paper stops at "the grid is suitable for downstream tasks" and never closes the loop with a planner. A parking-specific version could: classes that matter in a garage (pillar, wall, parked car, moving car) with their own p_miss, occupancy confidence passed on to the planner as a cost instead of a hard threshold, and an evaluation of parking success with a shared map against the usual two-map stack. Another gap is repetitive structure: the weights here express how reliable a voxel is, not how *distinctive* it is, and a weight that discounts the tenth identical pillar would be new.

## Key terms

- **Occupancy grid**: a map of cubes (voxels), each with a probability of being occupied; the standard input of a planner.
- **Log-odds update**: storing log(p / (1 − p)) so that each hit adds a fixed amount and each miss subtracts one.
- **Raycasting / free-space update**: walking along each LiDAR beam and lowering the occupancy of every voxel it passed through.
- **Anchor (first-inserted point, q⁽¹⁾)**: the first measured point that fell into a voxel, kept fixed and used as the ICP target.
- **Surface variation τ**: λ3 / (λ1 + λ2 + λ3), the smallest eigenvalue of a voxel's covariance over the sum; 0 for a plane, 1/3 for a blob.
- **Point-to-plane / point-to-point residual**: distance to the map along the surface normal only / full 3D distance to the map point.
- **Geman–McClure kernel**: a robust weight that tends to 0 for large residuals, so wrong matches do not dominate.
- **RTE / RRE**: drift in translation (% of distance) and rotation (degrees per 100 m), averaged over 100–800 m sub-sequences.
