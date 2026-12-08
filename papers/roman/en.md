> **TL;DR** ROMAN finds where a robot is inside an earlier map by matching *objects* instead of image features. Each object is a 3D point plus a few shape numbers and a CLIP vector, found by FastSAM with no fixed class list. A graph solver picks the largest mutually consistent set of object matches, and the paper's contribution is how it feeds gravity direction, shape and semantics into that solver. It still works when the two maps were recorded driving in opposite directions, and as a loop-closure module it lowers trajectory error by 35% on the hardest multi-robot runs.

| At a glance | |
|---|---|
| **Task** | Global localization: find the relative pose between two maps with no initial guess, even across large viewpoint changes |
| **Input → output** | RGB-D images + VIO poses (with gravity direction) → sparse object submaps → relative pose between two submaps |
| **Core idea** | Put gravity-aware pairwise consistency, shape similarity and CLIP similarity inside the CLIPPER affinity matrix, fused by a geometric mean |
| **Tested on** | Kimera-Multi (MIT campus, 6–8 robots), an off-road Jackal dataset, an indoor ground-vs-aerial test |
| **Headline result** | Opposite-direction pose success 0.189 vs 0.108 for the best segment baseline; RMS ATE 8.86 m → 5.79 m on hard multi-robot runs |
| **Code** | "Code and videos" at https://acl.mit.edu/roman |

## Why this paper

Drive down a parking-garage aisle, turn around at the end, and drive back. For a human this is obviously the same aisle. For a visual SLAM system it is close to a new place: every image now shows the back side of what it saw before, so the feature descriptors stored on the first pass do not match anything. No loop closure is found, and the drift stays.

ROMAN (Robust Object Map Alignment Anywhere) attacks exactly this case. Figure 1 shows the kind of match it makes: two robots drive the same off-road track in opposite directions, and the method still links the same tree trunks and parts of the buildings in both maps.

![Figure 1. Two submaps built by robots driving in opposite directions. Top: the 3D object maps, with matched objects in the same color and joined by lines; grey points are background. Bottom: the same matches drawn on the two camera images. The images look nothing alike, but the objects and their layout are the same. (From the paper.)](fig1.jpg)

The reason to read it closely is not the pipeline, which is assembled from existing parts (FastSAM, CLIP, CLIPPER). It is one small, reusable piece of engineering: how to push extra knowledge (gravity, object shape, object meaning) into a graph-based outlier rejection solver without breaking it. That piece applies to any registration problem with few, noisy points.

## Before you read

- **Global localization and loop closure.** Odometry drifts. To remove drift, the robot must recognise a place it (or another robot) has mapped before and compute the relative pose between "then" and "now", with no initial guess. Inside one trajectory this is called loop closure; between robots it is an inter-robot loop closure. The classical visual recipe is bag-of-words retrieval of similar images, then feature matching and geometric verification.
- **Data association with outliers.** If map A has 40 objects and map B has 40, there are 1,600 possible "object i in A is object j in B" pairs, and at most 40 can be right. Finding the right ones is the data association problem. RANSAC does it by guessing small random subsets, and the chance of guessing only correct pairs drops exponentially as outliers grow.
- **Consistency graph (the CLIPPER idea).** Rigid motion keeps distances. If A₁↔B₁ and A₂↔B₂ are both correct, then the distance A₁–A₂ must equal the distance B₁–B₂. Make every candidate match a node, connect two nodes when they pass this test, and the correct matches form a large, tightly connected group. CLIPPER is a solver that finds the densest such group.
- **Open-set segmentation and CLIP.** FastSAM cuts an image into regions that look like "things" without a list of classes, so it works on trees, bins and rocks alike. CLIP turns an image crop into a vector (here 768 numbers) such that crops with similar content get similar vectors. Similarity is measured by the cosine of the angle between two vectors.
- **Geometric mean.** The geometric mean of n numbers is the n-th root of their product: GM(0.9, 0.4) = √0.36 = 0.6. Two properties matter here: if any input is 0 the result is 0, and unlike a plain product the result does not shrink just because more factors are multiplied.

## The problem

The paper targets four conditions at once: an environment not seen in training, noisy segmentation, extreme viewpoint change, and RGB-D sensing only (no LiDAR).

| Approach | How it works | Where it fails |
|---|---|---|
| Visual features (ORB + bag-of-words, as in Kimera-Multi and ORB-SLAM3) | Retrieve a similar image, match keypoints | Appearance changes with viewpoint; from the opposite direction almost nothing matches |
| Learned matching (SuperGlue, MASt3R) | A network matches or reconstructs from two images | Much better in the same direction, but still collapses in opposite views; MASt3R takes about 3 s per pair and its metric scale is unreliable |
| RANSAC on object centroids | Sample a few matches, fit a pose, count inliers | Too many outliers: with 1 million iterations it takes 488 ms and still fails mostly |
| CLIPPER on centroids only | Densest consistent set using distances between centroids | With few, noisy objects many wrong sets look consistent by accident |
| Prune before / reject after | Throw away candidate matches with dissimilar size or semantics first, and reject results that violate gravity afterwards | Hard decisions discard information the solver could have weighed |

The last two rows are the real starting point. Centroids of segmented objects are much noisier than LiDAR points, because the robot often sees only part of an object. And two submaps usually share only a handful of objects. With so little geometric evidence, distance preservation alone is ambiguous, especially in scenes with repeated structure.

## Key idea

Keep the consistency-graph solver, but change what goes into its scores. ROMAN makes three changes to the affinity matrix M (the table of scores the solver works on), all visible in Figure 2:

1. **Gravity.** An IMU tells every robot which way is down. So the vertical offset between two objects, with its sign, must be the same in both maps, not only their distance.
2. **Shape and semantics.** A candidate match between a bush and a bin should count for less than one between two bushes.
3. **Geometric-mean fusion.** These object-similarity scores are mixed into *every* pairwise entry of M with a geometric mean, not placed on the diagonal and not multiplied in.

![Figure 2. What each new score does. Left column (green): pairs of matches the score promotes. Right column (red): pairs it penalizes. Top row, gravity: two objects stacked vertically may only match two objects stacked the same way. Middle row, shape: a bush may not match a long hedge. Bottom row, semantics: a bin may match the same bin seen from another side, but not an unrelated region. (From the paper.)](fig4.jpg)

**An analogy.** You are trying to recognise a living room from a photo taken from the opposite doorway. Classical CLIPPER only uses a tape measure: "the lamp is 2 m from the sofa in both photos". ROMAN also notes that the lamp hangs 1.5 m *above* the sofa and not beside it (gravity), that the sofa is big and the lamp is small (shape), and that one is a sofa and the other a lamp (semantics). None of these depends on which doorway you stood in.

| | Before (CLIPPER, SOS-Match style) | ROMAN |
|---|---|---|
| Geometric test | 3D distance between centroids preserved | Horizontal distance preserved **and** signed vertical offset preserved |
| Object similarity | Used to prune candidates beforehand, or on the diagonal of M | Inside every entry of M |
| Fusion of scores | Product, or diagonal only | Geometric mean |
| Gravity | Reject the final pose if it tilts | Guides the solver while it chooses matches |

## How it works

```flow
1. Segment each frame | FastSAM on the color image, remove people and large planes, compute a CLIP descriptor per segment.
2. Track and merge objects | Associate segments across frames by 3D voxel overlap and merge duplicates of the same object.
3. Cut gravity-aligned submaps | Every 10 m, collect up to 40 objects within 15 m; each object becomes a centroid, 4 shape numbers and a CLIP vector.
4. Score pairs of matches | Gravity-aware consistency: horizontal distance and signed height difference must both be preserved.
5. Score single matches | Shape similarity and rescaled CLIP similarity for each candidate object pair.
6. Fuse and solve | Geometric mean builds the affinity matrix M; the CLIPPER solver extracts the densest consistent set of matches.
7. Compute the pose | Arun's closed-form alignment on the matched centroids; accept if enough objects matched.
```

Steps 1–3 are the mapping front end and run on each robot. Steps 4–7 are the data association back end and run on a pair of submaps.

![Figure 3, left half (mapping). RGB-D images go through FastSAM and CLIP; VIO supplies the camera pose. Unwanted segments are rejected, the rest are tracked from frame to frame (green lines), duplicate segments of one object are merged (the two overlapping outlines), and nearby objects are grouped into a submap. (From the paper.)](fig2.jpg)

### Step 1: Segment each frame

**In:** an RGB-D image and the robot pose from visual-inertial odometry (Kimera-VIO in the experiments). **Out:** a set of observations, each a small 3D voxel cloud plus a CLIP embedding.

FastSAM segments the color image. The default input size for which ROMAN is tuned is 256 pixels, which gives 11.3 segments per image on average. Then the segments are filtered, because only distinct, stationary things are segmented consistently from different views:

- Segments containing people are removed with a YOLO-V7 detector.
- Each segment is lifted to 3D with the depth image, and large planar segments are removed. These are usually ground or walls, which have no meaningful "centre".

Each surviving segment is passed to CLIP to get its semantic descriptor.

### Step 2: Track and merge objects

The same object is seen in many frames, so observations must be merged into tracks. For each new observation and each existing 3D track, ROMAN computes the voxel IoU (intersection over union on a common voxel grid), and assigns observations to tracks with a global nearest neighbor method. Unassigned observations start new tracks. The CLIP descriptor of a track is a weighted average of the old descriptor and the new one.

FastSAM may cut the same thing differently from different views (a whole car in one frame, a door in the next). To limit duplicates, two 3D segments are merged when their voxel IoU is high, or when their projections onto the image plane have a high 2D IoU. The paper does not give the IoU thresholds or the voxel size.

Why dense voxels now, if the final map is sparse? Because overlap tests need extent. Once the robot has moved on, each object is reduced to its centroid, four shape numbers and its mean CLIP vector.

### Step 3: Cut gravity-aligned submaps

A new submap starts each time the odometry has moved more than c_d = 10 m from the previous submap pose. The submap frame is the robot pose at that moment **with roll and pitch removed**, using the IMU's gravity estimate, so the z axis of every submap points up. All objects within r = 15 m of the centre are added, until the robot is more than r away. If there are more than N = 40 objects, the farthest ones are dropped. That cap bounds the cost of the matching step.

Storage is small. One object is 3 + 4 + 768 numbers, a submap is at most 40 objects, and the paper states a submap packet is "strictly less than 250 KB", so 1 km of trajectory fits in under 25 MB. Almost all of it is the CLIP vector: dropping CLIP shrinks the map by 100 times.

### Step 4: Score pairs of matches (pairwise consistency with gravity)

![Figure 3, right half (data association). Two submaps, each carrying semantics and shape attributes for its objects, enter the alignment block together with the gravity direction. The output is the relative transformation; the green lines join associated objects of the red and blue submaps. (From the paper.)](fig3.jpg)

Take two submaps M_i and M_j. A **putative association** a_p = (p_i, p_j) says "object p_i in M_i is object p_j in M_j". Every such candidate is a node in the consistency graph. For two candidates a_p = (p_i, p_j) and a_q = (q_i, q_j), plain CLIPPER measures how well they agree by

```
d(a_p, a_q) = | ‖c(p_i) − c(q_i)‖ − ‖c(p_j) − c(q_j)‖ |
s_a(a_p, a_q) = exp( −½ · d² / σ² )      if d < ε, otherwise no edge (score 0)
```

Here c(·) is the 3D centroid. d is the difference between "how far apart the two objects are in map i" and "how far apart they are in map j". If both matches are right, d is only noise. s_a turns d into a score between 0 and 1. The paper uses σ = 0.4 m and ε = 0.6 m. For example d = 0.3 m gives exp(−0.5 · 0.09 / 0.16) ≈ 0.75, and d = 0.7 m gives no edge at all.

The weakness: a distance has no direction. An object 3 m *above* another and an object 3 m *beside* another give the same d = 0. But the robots know which way is up, so the true transform between two gravity-aligned submaps has only four unknowns (x, y, z, yaw), not six. ROMAN builds this into the score by treating the horizontal plane and the vertical axis separately:

```
d_xy = | ‖c_xy(p_i) − c_xy(q_i)‖ − ‖c_xy(p_j) − c_xy(q_j)‖ |
d_z  = | (c_z(p_i) − c_z(q_i)) − (c_z(p_j) − c_z(q_j)) |
s_a(a_p, a_q) = exp( −½ · ( d_xy² / (⅔ σ²) + d_z² / (⅓ σ²) ) )
```

d_xy is the old test restricted to the ground plane: horizontal *distance* must match (direction in the plane is unknown because yaw is unknown). d_z compares the **signed height difference**, with no norm around it, so "p is 1.4 m above q" can only pair with "p is 1.4 m above q". The noise budget σ² is split as two thirds for the two horizontal axes and one third for the vertical axis.

A two-line example with σ = 0.4 m, so ⅔σ² = 0.107 and ⅓σ² = 0.053. In map i a sign hangs 1.4 m straight above a box. In map j a hose reel sits 1.4 m to the side of a box at the same height.

- Old score: both 3D distances are 1.4 m, d = 0, s_a = 1. A perfect, and wrong, agreement.
- New score: d_xy = |0 − 1.4| = 1.4 and d_z = |−1.4 − 0| = 1.4, so the exponent is −½ · (18.4 + 36.8) = −27.6 and s_a ≈ 10⁻¹². The pair is dead.

The paper does not say how the hard threshold ε is applied to the split distances.

### Step 5: Score single matches (shape and semantics)

Each candidate a_p = (p_i, p_j) also gets its own score s_o(a_p) ∈ [0, 1] saying how alike the two objects are.

**Semantic score.** Start from the cosine similarity of the two CLIP descriptors. The authors observe that CLIP similarity between image crops is "usually higher than 0.7", so the raw value barely separates right from wrong. They stretch it:

```
s_semantic = 0                      if cos < φ_min
           = (cos − φ_min) / (φ_max − φ_min)   in between
           = 1                      if cos > φ_max        with φ_min = 0.85, φ_max = 0.95
```

So a cosine of 0.90 becomes 0.5, anything below 0.85 becomes 0, and anything above 0.95 counts as a perfect match.

**Shape score.** Each object has a shape vector f(p) with four entries: the volume of its bounding box, and three numbers from principal component analysis (PCA) of its points: linearity, planarity and scattering. (The paper cites Weinmann et al. for these and does not print the formulas. In that reference they come from the three PCA eigenvalues λ₁ ≥ λ₂ ≥ λ₃: (λ₁ − λ₂)/λ₁, (λ₂ − λ₃)/λ₁ and λ₃/λ₁. A pole scores high on linearity, a signboard on planarity, a bush on scattering.) The score is

```
ratio(x, y) = min(x / y, y / x)          element by element
s_shape(a_p) = GM( ratio( f(p_i), f(p_j) ) )
```

ratio is 1 when two values are equal and near 0 when one is much larger. Example: volumes 2.0 and 1.0 m³ (ratio 0.5), linearity 0.6 and 0.5 (0.83), planarity 0.3 and 0.3 (1.0), scattering 0.1 and 0.2 (0.5). The geometric mean of 0.5, 0.83, 1.0 and 0.5 is about 0.68.

**Combined.** s_o(a_p) = GM(s_shape, s_semantic). With the two examples above, GM(0.68, 0.5) ≈ 0.58.

### Step 6: Fuse and solve

Now there is a pairwise score s_a(a_p, a_q) and two single scores s_o(a_p), s_o(a_q). How should they be combined into M? The paper compares four options and gives the reasoning for each.

| Fusion | Formula for M_pq | Problem |
|---|---|---|
| Diagonal | M_pp = s_o(a_p), off-diagonal unchanged | Almost no effect (see below) |
| Product | s_a · s_o(a_p) · s_o(a_q) | Entries become very small, so far fewer matches are accepted |
| Arithmetic mean | (s_a + s_o(a_p) + s_o(a_q)) / 3 | A geometrically impossible pair (s_a = 0) still gets a positive score |
| **Geometric mean (ROMAN)** | (s_a · s_o(a_p) · s_o(a_q))^(1/3) | None of the above |

```
M_pq = GM( s_a(a_p, a_q), s_o(a_p), s_o(a_q) )       M_pp = 1
```

Numbers make the difference clear. Take s_a = 0.9 and s_o = 0.6 for both matches: the product is 0.32, the geometric mean 0.69. Now take a pair that fails the geometric test, s_a = 0, between two very similar-looking objects, s_o = 0.9 each: the arithmetic mean is 0.6 (an edge that should not exist), the geometric mean is 0. So the geometric mean keeps the hard "zero means incompatible" rule and keeps the scores at a usable size. The paper also cites results from operations research that, under reasonable assumptions, the geometric mean is the only correct way to merge scores on different scales.

Why is the diagonal not enough? The solver maximises (next block) a sum that contains n diagonal terms and n(n − 1) off-diagonal terms for n selected matches. With 10 selected matches that is 10 terms against 90. The object-similarity information on the diagonal is simply outvoted.

**The solver.** With M built, ROMAN calls CLIPPER unchanged:

```
maximise over u ∈ {0,1}ⁿ :   (uᵀ M u) / (uᵀ u)
subject to :   u_p · u_q = 0   whenever M_pq = 0
```

u_p = 1 means candidate a_p is accepted. The numerator adds up all scores among accepted candidates. The denominator is the number of accepted candidates. So the objective is "total agreement per selected match", a density. The constraint forbids selecting two candidates that are incompatible. Example: four candidates that all agree with score 0.8 give (4 · 1 + 12 · 0.8) / 4 = 3.4. Adding a fifth that agrees only 0.2 with each of them gives (13.6 + 1 + 8 · 0.2) / 5 = 3.24, which is lower, so it stays out. The ROMAN paper says the problem is solved "approximately" and refers to the CLIPPER paper for the solver (there, a continuous relaxation solved by projected gradient ascent).

### Step 7: Compute the pose

Given the accepted matches, the transform between the two submap frames comes from Arun's method: a closed-form least-squares fit of a rotation and translation to matched 3D points, using a singular value decomposition. The pose between the two robot frames follows by chaining:

```
T̂(i → j) = T(i → M_i) · T̂(M_i → M_j) · T(j → M_j)⁻¹
```

In words: go from robot frame i to its gravity-aligned submap frame, across the estimated submap-to-submap transform, and back out of submap j's frame.

The result is used only if enough objects were matched. The threshold is τ = 4. (Section V-B says "greater than" τ and Section VI-C says "at least" τ.) τ is also the knob that trades precision against recall. For SLAM, each new submap is registered against **all** existing submaps of the same robot and of the other robots, and accepted results enter the robust pose graph optimization of Kimera-Multi as loop closures, with standard deviations of 1.0 m and 2.0° (odometry edges use 0.1 m and 0.5°).

**Settings in one place.** σ = 0.4 m, ε = 0.6 m, r = 15 m, c_d = 10 m, φ_min = 0.85, φ_max = 0.95, τ = 4, N = 40. Two larger variants: ROMAN-L (r = 25, N = 60) and ROMAN-XL (r = 30, N = 80). Everything ran on a laptop with a 4090 Mobile GPU and a 32-thread i9. The mapping pipeline runs at 9.6 Hz with CLIP and 17.9 Hz without it.

## Worked example

**Part 1. A garage aisle driven both ways.** Toy numbers for illustration, not from the paper. Earlier, the car drove north along an aisle and stored a submap with three objects: a traffic cone C on the floor, a fire-extinguisher box F on a pillar at height 1.2 m, and an exit sign E 1.4 m straight above F. Now it drives south and its current submap has a cone C′, a box F′, an exit sign E′, and also a hose reel H′ on the wall 1.4 m beside F′ at the same height.

There are 3 × 4 = 12 candidate matches. Look at two pairs of candidates:

| Pair of candidates | Centroid-only CLIPPER | ROMAN |
|---|---|---|
| (F↔F′, C↔C′), both correct. Distances 4.1 m and 4.0 m | d = 0.1, s_a = 0.97 | d_xy = 0.1, d_z = 0: s_a = 0.95. With s_o = 0.8 for both, M = GM(0.95, 0.8, 0.8) = 0.85 |
| (F↔F′, E↔H′), second one wrong. Distances 1.4 m and 1.4 m | d = 0, s_a = 1.0 | d_xy = 1.4, d_z = 1.4: s_a ≈ 0. Also "sign vs hose reel" has CLIP cosine below 0.85, so s_o = 0. M = 0 |

In the centroid-only graph the wrong candidate E↔H′ is connected to F↔F′ as strongly as a correct one. In a submap with only three shared objects, one such accident is enough to tip the densest set. In ROMAN's graph that edge is zero for two independent reasons, and the constraint in the solver then forbids selecting both. The solver returns {C↔C′, F↔F′, E↔E′}. That is three matches, which is below τ = 4, so a real system would need at least one more shared object before it accepted this loop closure. With a fourth match, Arun's method on the matched centroids gives the relative pose, here with a yaw of about 180° between the two passes.

**Part 2. A real case from the paper.** The off-road experiment in Figure 4 uses a Clearpath Jackal with a RealSense D455, teleoperated over four runs.

![Figure 4. Off-road pose graphs. Top row: ROMAN loop closures. Bottom row: Kimera-Multi (ORB features). Columns: easy (same direction), medium (opposite directions except a short neck), hard (opposite directions only). Cyan segments are loop closures within one robot, green segments are loop closures between robots; small arrows show driving direction. In the hard column the bottom plot has no green at all and the two trajectories do not line up. (From the paper.)](fig5.jpg)

| Case | What the two runs do | Kimera-Multi | ROMAN |
|---|---|---|---|
| Easy | Same loop, same direction | Finds inter-robot loop closures | Finds them |
| Medium | Opposite directions, except a short neck where both look the same way | Loop closures only in the neck | Loop closures along the shared path |
| Hard | One large loop, opposite directions | No inter-robot loop closure; the two trajectories stay misaligned | Loop closures found; trajectories overlap |

There is no ground truth for this dataset, so the evidence is the picture. On Kimera-Multi data, where ground truth exists, the same effect shows up as a number: for the two-robot combination "Hybrid 4, 5" (1,896 m in total) RMS ATE drops from 6.11 m with Kimera-Multi loop closures to 2.80 m with ROMAN.

## Results

**Setup.** The main test uses the outdoor Kimera-Multi dataset recorded on the MIT campus. Three things are measured:

- **Place recognition (AUC).** A query submap is registered against every submap from the other robots; the one with the most matched objects is returned and counts as correct if it overlaps the query. Sweeping τ gives a precision-recall curve, and the area under it is reported.
- **Pose estimation success rate.** For pairs of submaps whose centres are within 10 m and whose camera fields of view overlap, a method succeeds if its relative pose is within 1 m and 5° of ground truth. Results are binned by the true heading difference θ: 0–60° (same direction), 60–120° (perpendicular), 120–180° (opposite). Image-based methods get the two images taken at the submap centres.
- **RMS ATE** of the final multi-robot trajectory when the method is used for loop closures.

Baselines on the same object submaps: **RANSAC** with 100K or 1M iterations; **CLIPPER** on centroids; **CLIPPER/Prune** and **TEASER++/Prune**, which get the same extra information as ROMAN but use it to prune candidates beforehand and reject gravity-violating results afterwards; **Binary Top-K**, which mimics SegMap by keeping the k most similar candidates in a 0/1 affinity matrix. Image baselines: **SuperGlue** and **MASt3R**, with "GT Scale" meaning the ground-truth translation length is handed to them.

**Segment-based methods (Kimera-Multi outdoor)**

| Method | Place recog. AUC | Success 0–60° / 60–120° / 120–180° | Mean / runtime ms |
|---|---|---|---|
| RANSAC-100K | 0.106 | 0.141 / 0.000 / 0.000 | 0.047 / 75.9 |
| RANSAC-1M | 0.160 | 0.341 / 0.065 / 0.054 | 0.153 / 488 |
| CLIPPER | 0.145 | 0.235 / 0.043 / 0.000 | 0.093 / 48.2 |
| CLIPPER/Prune | 0.531 | 0.429 / 0.109 / 0.108 | 0.215 / 23.9 |
| TEASER++/Prune | 0.426 | 0.441 / 0.125 / 0.083 | 0.216 / 498.6 |
| Binary Top-K | 0.307 | 0.377 / 0.130 / 0.054 | 0.187 / 21.3 |
| **ROMAN** | 0.552 | 0.521 / 0.152 / 0.189 | 0.287 / 28.9 |
| **ROMAN-L** | 0.663 | 0.723 / 0.370 / 0.432 | 0.508 / 92.9 |
| **ROMAN-XL** | 0.654 | 0.745 / 0.457 / 0.405 | 0.536 / 213 |

**Image-based methods (same pairs)**

| Method | Success 0–60° / 60–120° / 120–180° | Mean / runtime ms |
|---|---|---|
| SuperGlue (GT scale) | 0.685 / 0.043 / 0.000 | 0.243 / 87.4 |
| MASt3R (GT scale) | 0.775 / 0.152 / 0.297 | 0.408 / 2950 |
| MASt3R (own scale) | 0.211 / 0.043 / 0.000 | 0.085 / 2950 |

**SLAM with different loop closures (RMS ATE in m, Kimera-Multi data)**

| Sequence (robots, total distance) | ORB-SLAM3 | Kimera-Multi | ROMAN |
|---|---|---|---|
| Tunnel 0 (1, 635 m) | 2.08 | 4.20 | 4.16 |
| Tunnel 1 (1, 780 m) | 26.19 | 1.61 | 2.15 |
| Tunnel 2 (1, 854 m) | 9.53 | 5.29 | 6.12 |
| Tunnel 3 (1, 845 m) | 16.61 | 5.29 | 3.90 |
| **Easy mean** | 13.60 | 4.10 | 4.08 |
| Tunnel All (8, 6,753 m) | – | 4.38 | 4.20 |
| Hybrid All (8, 7,785 m) | – | 5.83 | 5.12 |
| Outdoor All (6, 6,044 m) | – | 9.38 | 8.77 |
| **Medium mean** | – | 6.53 | 6.03 |
| Hybrid 1, 2, 3 (3, 3,551 m) | – | 10.34 | 6.91 |
| Hybrid 4, 5 (2, 1,896 m) | 28.09 | 6.11 | 2.80 |
| Outdoor 1, 2 (2, 2,011 m) | 11.93 | 10.12 | 7.67 |
| **Difficult mean** | – | 8.86 | 5.79 |

A dash means ORB-SLAM3 did not produce a reasonable trajectory.

**Ablations (same test as the first table; default ROMAN is the first row)**

| Variant | Place recog. AUC | Success 0–60° / 60–120° / 120–180° | Mean |
|---|---|---|---|
| ROMAN | 0.552 | 0.521 / 0.152 / 0.189 | 0.287 |
| without gravity | 0.522 | 0.474 / 0.109 / 0.081 | 0.221 |
| without semantics | 0.497 | 0.500 / 0.146 / 0.167 | 0.271 |
| without shape | 0.530 | 0.532 / 0.152 / 0.108 | 0.264 |
| fusion: arithmetic mean | 0.517 | 0.199 / 0.000 / 0.054 | 0.085 |
| fusion: product | 0.505 | 0.388 / 0.087 / 0.027 | 0.167 |
| fusion: diagonal only | 0.336 | 0.388 / 0.109 / 0.027 | 0.175 |
| (σ, ε) = (0.2, 0.3) | 0.504 | 0.433 / 0.229 / 0.028 | 0.230 |
| (σ, ε) = (0.6, 0.9) | 0.543 | 0.522 / 0.104 / 0.139 | 0.255 |
| (σ, ε) = (0.8, 1.2) | 0.535 | 0.548 / 0.125 / 0.194 | 0.289 |
| image size 128 (4.0 segments per image) | 0.378 | 0.296 / 0.149 / 0.108 | 0.184 |
| image size 512 (18.7 segments per image) | 0.525 | 0.535 / 0.085 / 0.135 | 0.252 |

With the pedestrian filter switched off, the mean success rate is 0.251.

**Ground vs. aerial (indoor, 20 pairs of traverses, recall).** RANSAC-100K 0.25, CLIPPER 0.3, CLIPPER/Prune 0.35, RANSAC-1M 0.45, TEASER++/Prune 0.55, ROMAN 0.60. Figure 5 shows how different the two views are.

![Figure 5. The indoor ground-aerial test. Left: what the ground robot sees (cones, poles, mats seen from the side). Right: what the aerial camera sees (the same objects from straight above). Matching these two views with image features is hopeless; matching object layouts is possible. (From the paper.)](fig6.jpg)

How to read these numbers:

- **The absolute rates are low.** Default ROMAN aligns 19% of opposite-direction pairs and 29% on average. "Works from the opposite direction" means "sometimes, where everything else almost never does". For loop closure that can be enough: a few correct closures fix a trajectory, as long as wrong ones are rare.
- **The formulation matters more than the information.** CLIPPER/Prune and TEASER++/Prune see the same gravity, shape and semantic cues but use them as hard filters. They reach 0.215 and 0.216 mean success; ROMAN reaches 0.287 at a similar runtime (28.9 ms against 23.9 ms).
- **The paper's "75% higher"** is 0.189 against 0.108 in the opposite-direction bin. **Its "35%"** is the difficult-mean ATE, 8.86 → 5.79 m. **Its "8%"** is the medium mean, 6.53 → 6.03 m.
- **Bigger submaps help a lot.** ROMAN-L more than doubles the opposite-direction rate (0.432) for 92.9 ms. ROMAN-XL has the best mean (0.536) at 213 ms, still about 14 times faster than MASt3R.
- **A mismatch in the text.** The paper says ROMAN-XL is "45% better than MASt3R (GT Scale)" in opposite directions. From the table, ROMAN-XL gives 0.405 / 0.297 = 1.36, and it is ROMAN-L that gives 0.432 / 0.297 = 1.45. The "31% better on average" (0.536 against 0.408) does match ROMAN-XL.
- **MASt3R is the strongest same-direction method** (0.775 with ground-truth scale, above ROMAN-XL's 0.745), but with its own scale it drops to 0.085. A method that must output a metric pose cannot borrow the scale.
- **Fusion ablation.** Arithmetic mean is a disaster (0.085). Product and diagonal are both worse than default ROMAN (0.167 and 0.175). This is the cleanest evidence for the geometric mean.
- **Component ablation.** Removing gravity hurts alignment most (0.287 → 0.221; opposite-direction 0.189 → 0.081). Removing semantics hurts alignment least (0.271) but hurts place recognition most (AUC 0.497). Removing shape slightly *improves* the same-direction bin (0.532 against 0.521), so not every cell favours the full method.
- **Another mismatch.** The Scalability paragraph says the alignment success rate "only drops 12%" without CLIP. The table gives 0.287 → 0.271, a 5.6% drop. A 12% drop is what the table shows for image size 512 (0.252).
- **SLAM gains depend on difficulty.** On single-robot tunnels ROMAN ties Kimera-Multi on average (4.08 against 4.10 m) and is worse on Tunnel 1 and Tunnel 2. The authors explain that most overlap in the full datasets is same-direction travel, where visual features already work.

## Limitations

What the authors state:

- **What is an object?** FastSAM has no fixed notion of it. Even after filtering and merging, a car and each of its doors can end up as separate map objects.
- **Non-objects are thrown away.** Ground, walls, roads and buildings do not fit a centroid representation, so their information is unused.
- **Centroids only.** The pose comes from a few noisy points. A coarse-to-fine step using more precise geometry is left as future work.
- **Scaling.** Every new submap is registered against all others. This was fine for up to eight trajectories of about 1,000 m; beyond that a faster place-recognition stage is needed.

What we notice:

- **Small test sets (our inference).** The paper gives no pair counts, but the decimals in the two hard columns are all multiples of about 1/46 and 1/37 (0.152 ≈ 7/46, 0.189 ≈ 7/37, 0.108 ≈ 4/37). If that reading is right, "75% higher in opposite directions" is 7 pairs against 4. The ground-aerial result, 0.60 against 0.55 over 20 pairs, is one pair.
- **Loose success threshold.** 1 m and 5° is fine as a loop-closure constraint with a 1.0 m standard deviation. It is not a parking-grade pose.
- **False positives are not reported directly.** Precision appears only inside the AUC. The SLAM experiments rely on Kimera-Multi's robust pose graph optimization to absorb wrong closures.
- **Hardware.** The reported rates are from a laptop with a 4090 Mobile GPU. No embedded timing is given.
- **Depth is required.** Objects get their 3D position from an RGB-D camera; a D455 is noisy at long range, which feeds straight into centroid noise.
- **Static-world assumption over time.** Only pedestrians are filtered. Parked cars that leave between sessions are objects in one map and missing in the other; the solver treats them as outliers, but nothing tests how many it tolerates.
- **Default parameters are not the best ones tested.** (σ, ε) = (0.8, 1.2) has a slightly higher mean (0.289) than the default (0.287).

## Questions you might have

**Q. Why not simply prune candidate matches with CLIP and shape first, then run CLIPPER?**
That is the CLIPPER/Prune baseline, and it is clearly better than plain CLIPPER (mean 0.215 against 0.093). But pruning is a yes/no decision made before any geometry is considered: a correct match with a mediocre CLIP score is deleted and cannot be recovered. ROMAN keeps it as a weak node and lets strong geometric agreement with other matches rescue it. With the same information, ROMAN reaches 0.287.

**Q. Where does the gain really come from: gravity, shape or CLIP?**
For pose estimation, mostly gravity: removing it takes the opposite-direction success from 0.189 to 0.081, while removing semantics only takes it to 0.167. For place recognition (choosing which submap to align with), semantics matters most. And none of them helps unless fused correctly: with an arithmetic mean the same three cues give 0.085.

**Q. How is this different from MASt3R or other learned image matchers?**
Those work from two images and must find pixel correspondences, which do not exist when the cameras look at opposite sides of a scene. ROMAN matches the 3D layout of objects accumulated within a 15 m radius, which does not depend on the viewing direction. It also returns a metric pose by construction, because the object positions come from depth and VIO. In the same direction, though, MASt3R with ground-truth scale is still better (0.775 against 0.745 for ROMAN-XL).

**Q. What if the gravity direction is wrong?**
The paper assumes it is "well-defined" by the onboard IMU and does not test errors. Our reading: roll and pitch from visual-inertial odometry are usually good to a fraction of a degree, and a 1° tilt over a 15 m submap radius moves a height by about 0.26 m, which is comparable to the vertical noise allowance (√(⅓ · 0.16) ≈ 0.23 m). So a badly calibrated IMU would start to cut correct matches. The gravity term is optional in the formulation ("when gravity direction is known").

**Q. Does it need CLIP? That is the expensive part.**
Not strictly. Without the semantic score, alignment success goes from 0.287 to 0.271, the mapping rate rises from 9.6 Hz to 17.9 Hz, and the map becomes 100 times smaller. The price is place recognition (AUC 0.552 → 0.497). The authors suggest this configuration for compute-limited platforms.

**Q. How many matches does the solver have to consider, and is that why N is capped?**
The paper does not say how the candidate set is formed for ROMAN. Our reading is that every object pair is a candidate, so two full submaps give 40 × 40 = 1,600 nodes and an affinity matrix of 1,600 × 1,600. That fits the runtimes: 28.9 ms at N = 40, 92.9 ms at N = 60, 213 ms at N = 80, growing much faster than N.

**Q. What would I need to run this myself?**
An RGB-D camera, an odometry source that also gives gravity (the paper uses Kimera-VIO), a GPU for FastSAM and CLIP, and a pose graph back end with outlier rejection. The code is linked from the project page. The eight parameters in the settings paragraph above are the ones to tune; the ablation suggests σ and ε tolerate a factor of two.

## Practical lens

**Where it fits a parking stack.** This is a loop-closure and relocalization module, and its target case is one that parking meets daily: the same garage aisle or campus road driven in the opposite direction, or the same slot approached from the other side. It sits beside the odometry, not in place of it. The part most worth reusing is not FastSAM or CLIP but Steps 4–6: a way to give a consistency-graph solver soft knowledge about each candidate. A ground vehicle has an even stronger prior than a gravity-aligned drone: on a flat garage floor the unknown transform is (x, y, yaw) only.

**What would break on a real car.**

- **Repetition.** A garage is rows of identical pillars at a fixed pitch, with identical cars between them. Distances, heights, shapes and CLIP vectors all repeat. ROMAN's cues separate a bush from a bin; they do not separate pillar B12 from pillar B13. The paper's test environments (campus, forest) have far more variety.
- **Objects that move between sessions.** Parked cars are the most "object-like" things in a garage and they are gone tomorrow. Only people are filtered.
- **Sensors.** AVM gives a ground-plane image with no depth, and its segments are exactly the large planar ones ROMAN removes. A forward RGB-D or LiDAR-plus-camera setup would be needed to get 3D segments.
- **Accuracy.** Success is 1 m and 5°. For AVP the relocalization result needs a refinement step before a planner such as TargetTree-RRT\* can trust the slot pose.
- **Compute.** FastSAM plus CLIP at 9.6 Hz on a 4090 Mobile is not a typical onboard computer.

**What you could try in a week.** Take one garage log where an aisle is driven in both directions. Build "object" submaps from what is already detected reliably (pillars, wall signs, slot-number markings, fire-fighting boxes), each with a centroid and a size. Run plain CLIPPER on centroids, then add the decoupled xy / z score and a size-ratio score fused by geometric mean, exactly as in Steps 4–6, without CLIP. Count correct and wrong alignments in the opposite-direction pairs. This tests the paper's core claim on real garage data with no foundation model at all.

**Paper opportunity.** Two gaps stand out. First, the coarse-to-fine step the authors leave open: use object-level alignment as the initial guess and refine with dense registration, which is where AVM-based visual SLAM with weighted GICP (Sensors 2023) already lives. "Opposite-direction relocalization in a garage, object alignment plus weighted GICP refinement" is a concrete system paper. Second, repetitive structure: an affinity term that uses what *is* unique in a garage (painted slot numbers, signage text) on top of the geometric-mean fusion would address the case this paper does not test.

## Key terms

- **Global localization**: finding the robot's pose in an existing map with no initial guess.
- **Putative association**: a candidate match "object p_i in map i is object p_j in map j", before it is known to be right.
- **Consistency graph**: a graph whose nodes are candidate matches and whose edges join pairs of matches that could both be true under one rigid motion.
- **Affinity matrix M**: the table of edge scores between all pairs of candidates; the solver's only input.
- **CLIPPER**: a solver that finds the densest mutually consistent subset of a consistency graph.
- **Open-set segmentation**: segmenting objects without a fixed list of classes (here FastSAM).
- **Geometric mean (GM)**: the n-th root of the product of n numbers; zero if any input is zero.
- **Submap**: a local group of objects (here up to 40 within 15 m) in a gravity-aligned frame.
- **ATE (absolute trajectory error)**: the RMS distance between the estimated and true trajectories after alignment.
