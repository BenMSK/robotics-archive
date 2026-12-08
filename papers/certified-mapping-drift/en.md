> **TL;DR** Obstacle maps are built as if the robot's pose were exact, so when odometry drifts, places the map calls "free" can really contain a wall. This paper shrinks ("deflates") the free region at every frame by an amount computed from the uncertainty of that frame's odometry step, and proves that what remains marked free is truly free, relative to the robot. On the Replica dataset the share of obstacle points wrongly inside free space drops from 6–62% to at most 2.4%, and a real rover that crashes with the normal map stops 15 cm before the obstacle with the certified one.

| At a glance | |
|---|---|
| **Task** | Keep the "free space" of an obstacle map correct for collision checking even though the pose estimate drifts |
| **Input → output** | Depth images + per-frame relative odometry with its 6×6 covariance → a free-space map (polytopes or a signed distance field) that never claims an obstacle point is free, under the paper's error-bound assumption |
| **Core idea** | Do not inflate obstacles; shrink the remembered free space a little at every frame, by exactly the distance an old map point could have moved because of that frame's odometry error |
| **Tested on** | 8 Replica rooms with simulated drift (1–3% ATE), and a real AION R1 rover with a RealSense D455 and a Jetson Orin NX |
| **Headline result** | Violation rate 6.85–62.03% (baselines) → 0.0002–2.43% (certified); the rover stops 15 cm before an obstacle it hits with the baseline map |
| **Code** | Released: https://github.com/dasc-lab/certifiably-correct-mapping (video: https://youtu.be/qMlDK7Iou48) |

## Why this paper

A car drives past a parking slot, sees with its front camera that the slot is empty, drives a little further, and reverses in. During the reverse the camera no longer sees the slot. The planner checks collisions against the map made a few seconds ago, and the car's position inside that map comes from odometry. If odometry has drifted by 10 cm, the pillar in the map is 10 cm away from where the pillar really is, and a path with a 10 cm margin touches it.

Planning and control papers, including the safety-filter literature this group comes from, prove that a robot stays inside the "safe set". All of those proofs assume the safe set is correct. This paper works on that missing link: it makes the map itself come with a guarantee, so the safety proof of the planner rests on something.

The idea is small enough to implement in an afternoon (one extra subtraction per voxel per frame) and the real-robot demo is exactly the blind-reversing case above. It is also an honest paper about cost: the guaranteed-free region is much smaller than the usual map, and the tables say by how much.

## Before you read

- **Odometry drift and frames.** Odometry estimates the robot's motion step by step, and small errors in each step add up. The paper uses three frames: the true inertial frame I (where obstacles stand still), the mapping frame M (where the map is stored; it starts equal to I but drifts away from it), and the body frame B_k of the robot at frame k. What matters for a collision is where obstacles are **relative to the body**, not where they are in M.
- **Pose uncertainty with a covariance.** A relative transform T between two frames is written as "estimate times a small random perturbation": T = T̂ · Exp(τ), where τ is a 6-vector (3 for translation, 3 for rotation) drawn from a Gaussian with a 6×6 covariance Σ. Larger Σ means the step is less certain.
- **ESDF (Euclidean signed distance field).** A 3D grid in which each voxel stores the distance to the nearest obstacle surface, positive outside obstacles. A planner asks "is d(p) larger than my robot radius?". The ESDF is usually computed from a TSDF (a truncated version fused directly from depth images).
- **SFC (safe flight corridor).** Free space represented as a union of convex polytopes. A polytope is the set of points p with A·p ≤ b: each row of A is the normal of one face and the matching entry of b says how far out the face sits. This is the half-space or **H-representation**. The same polytope can be given by its corner points, the **V-representation**.
- **Safety filter.** A small module between the commanded motion and the motors. It simulates the command a short time ahead and lets it through only if the predicted motion stays inside the safe set; otherwise it replaces the command with a safe one (here: stop).

## The problem

The paper splits the map into three parts: S (claimed free, "safe"), U (unknown) and R (recognised obstacles). The true world is F (free) plus O (obstacles). The only requirement is in Definition 1:

```
the map at frame k is correct  if   every point of S_k, expressed in body frame B_k, lies in F
```

In words: whatever the map calls free must really be free, as seen from the robot now. The map may be pessimistic (call free space unknown) but never optimistic.

![Figure 1. (a) The real world: free space (teal) and obstacles (orange); the robot went from B_0 to B_k along the grey line. (b) The map we would like: free (green), unknown (white), recognised obstacle (red). (c) What drift does to a normal map: the green region is shifted and rotated, and now covers part of a real obstacle (red crosses). (d) The certified map: the green region is smaller, but all of it lies in real free space. (From the paper.)](fig1.jpg)

Drift breaks this in two places, and the paper names both:

- **(A) Errors when writing into the map.** The robot sees an obstacle point p in its body frame and stores it at T̂·p in the map frame. The estimate T̂ is used because the true transform is unknown, so the point lands in the wrong place. Worse, the whole ray from the camera to the point is marked free, so wrong places get marked free.
- **(B) Errors when reading from the map.** To check a point p near the robot, every implementation the authors know of looks up T̂·p in the map. Again the estimate is used. The mismatch is worst for obstacles that were inserted many frames ago.

A footnote adds an important detail: time is not the only factor. A rotation error moves far-away points more than near ones (a longer lever arm). This is why the usual fixes are not guarantees:

| Approach | How it works | Where it fails |
|---|---|---|
| Baseline map (nvblox ESDF, polytope SFCs) | Fuse every depth image into one map using the estimated pose | Assumes the pose is exact; old parts of the map slide relative to the robot |
| Forget by time | Keep only the last N frames (here 60 frames, 2 s) | The right N depends on the noise level and on distance; it is tuned by hand, independent of the real drift |
| Forget by distance | Drop voxels more than a radius away (here 3 m) | Same problem; nearby but old voxels are kept although they may be wrong |
| Inflate obstacles by the accumulated error | Grow every obstacle as drift grows | Obstacles only ever grow and can end up filling the whole world |
| Fuse only after checking consistency (C-blox, manifold maps) | Keep overlapping submaps apart until they are verified to agree | A different strategy; the paper notes that drift still causes errors inside a single submap |

## Key idea

Keep the map correct **relative to the robot**, one frame at a time. Every time the robot moves from frame k to frame k+1:

1. Move the stored free region by the estimated motion, as usual.
2. Ask: how far could any stored point really have moved, given the uncertainty of this one odometry step? That is an ellipsoid around the estimated position.
3. Shrink the free region by that much. Points near its border fall out and become "unknown".
4. Add the free space seen in the new depth image, which is correct in the current body frame by construction.

Because every step preserves "S is inside F", correctness follows by induction for all time. Only the **incremental** error of each step is used. The total drift relative to the world may grow without bound and the map stays correct near the robot.

**Why deflate free space and not inflate obstacles?** The paper is explicit about this. Inflated obstacles can only grow and "might eventually occupy the entire domain". A deflated free region shrinks, eventually becomes empty, and is then deleted from memory; it simply becomes unknown space. When the sensor sees the place again, it is added back at full size. This costs less memory, and the planner already knows how to treat unknown space.

**An analogy.** Look around a room, then close your eyes and walk. With every step you are a little less sure where you are, so the floor area you would bet is clear shrinks away from the furniture you remember. The spots you remember as far away become doubtful first, because a small error in how much you turned moves them the most. Open your eyes, and everything in view is certain again. The paper turns "a little less sure" into a number of millimetres per frame.

| | Usual mapping | This paper |
|---|---|---|
| Pose used to build and read the map | Treated as exact | Treated as uncertain, per frame |
| Old free space | Kept forever, or forgotten by a hand-tuned rule | Shrinks at a rate set by the odometry covariance |
| What "free" means | "Was seen free at some time, if the pose was right" | "Is free now relative to the robot, if the error bound holds" |
| Cost | None | Much smaller free region |

## How it works

```flow
1. Get the odometry step and its covariance | For each new frame: the relative transform between the last and the current body frame, and a 6×6 covariance of that step.
2. Bound how far a point can move | Assumption 1: a stored point lies inside an ellipsoid around its estimated new position; the ellipsoid grows with distance from the robot.
3. Deflate the corridors (Approach 1) | Move each polytope by the estimated step, then push every face inwards by ρ_i computed at the face's corners.
4. Deflate the distance field (Approach 2) | Subtract the ellipsoid's longest radius from the stored distance in every voxel, in parallel on the GPU.
5. Add what the camera sees now | Insert the free space from the current depth image; delete polytopes with no volume and voxels with negative distance.
6. Use both maps | Plan with the normal map, check collisions and run the safety filter on the certified map.
```

Figure 2 shows the two map types that the method is applied to.

![Figure 2. Top: what the RGB-D camera gives, (a) the colour image and (b) the depth point cloud. Bottom left (c): Approach 1, one convex polytope (red) carved out of the free space in front of the camera; the map is the union of such polytopes. Bottom right: Approach 2, (d) a 2D slice of the ESDF, green where the distance is positive (free) and red otherwise, and (e) the obstacle surface extracted from the same field. (From the paper.)](fig2.jpg)

### Step 1: Get the odometry step and its covariance

The method needs, at every frame, the estimated relative transform between consecutive body frames and the covariance Σ_k of **that step**. The paper's problem statement simply assumes the odometry module provides both.

In practice it does not. The authors write that, to their knowledge, no state-of-the-art odometry reports this; systems such as NVIDIA's visual SLAM report only the covariance of the pose relative to the start frame, which grows without bound. So for the rover they reconstruct the step covariance from two consecutive absolute covariances (Appendix D):

```
Σ_step = A · Σ_k · A^T + Σ_k+1 − A · Σ_× − Σ_×^T · A^T
Σ_×    = ρ · ( Σ_k · Σ_k+1^T )^(1/2)          with ρ = 0.99
```

Σ_k and Σ_k+1 are the covariances of the poses at frames k and k+1 relative to the start. A is the adjoint matrix of the inverse step, which only re-expresses a perturbation in the other frame. Σ_× is the cross-covariance between the two poses, which the odometry does not report, so the authors **assume** the two errors are 99% correlated.

In words: the uncertainty of a difference is the sum of the two uncertainties minus twice their shared part. A scalar version makes it concrete. If both poses have variance v and correlation 0.99, the variance of their difference is v + v − 2·0.99·v = 0.02·v. So with this choice the step covariance is about 2% of the absolute one (our scalar simplification with A = identity). The value 0.99 is chosen by the authors, not measured. Note that the symbol ρ here is a correlation coefficient and has nothing to do with the deflation vector ρ in Step 3.

### Step 2: Bound how far a point can move

Take a point p known in frame A and a transform to frame B with estimate T̂ = (R, t) and covariance Σ. To first order, the transformed point is Gaussian with mean T̂·p and covariance J·Σ·J^T, where

```
J = [ R    −R·[p]× ]        (3 × 6)
```

[p]× is the 3×3 cross-product matrix of p. The left block passes the translation error straight through. The right block turns a rotation error into a displacement, multiplied by the point's position: this is the lever arm.

**Assumption 1** then replaces the Gaussian by a hard bound: the true point lies inside the ellipsoid

```
E = { q :  ‖ Σ_p^(−1/2) · (q − T̂·p) ‖ ≤ 1 },      Σ_p = κ · J · Σ · J^T
```

κ > 0 sets how many "sigmas" the ellipsoid covers. Everything that follows is exact **given** this assumption. The assumption itself is a truncation: a Gaussian has tails, so a small fraction of cases falls outside. The paper says so and this is why the measured violation rates are small but not zero.

A numeric example with the paper's simulation value Σ = σ²·I, σ² = 1e-6 (a standard deviation of 1 mm in translation and 0.001 rad in rotation per frame), and κ = 3 as in Table VII. For this isotropic Σ the longest radius of the ellipsoid works out to

```
√λmax(Σ_p) = σ · √κ · √(1 + ‖p‖²)
```

(our simplification of the paper's formula). For a point 2 m from the robot: 0.001 × 1.73 × √5 = 3.9 mm. For a point 5 m away: 0.001 × 1.73 × √26 = 8.8 mm. The far point is more than twice as uncertain after the same step.

A note on κ. The footnote defines κ as the chi-squared quantile and says κ = 2 corresponds to 97% for 3D points; Table VII says κ = 3 was used. By our calculation with three degrees of freedom, 97% corresponds to κ ≈ 9 under the stated definition, which would match "3 sigma" if the 3 is read as a number of standard deviations. The paper does not say which κ the main simulations used.

### Step 3: Deflate the corridors (Approach 1)

A free polytope at frame k is P_k = { p : A_k·p ≤ b_k }, stored in the body frame. Without drift, moving it into the next body frame with T̂ = (R, t) is a change of coordinates:

```
A_k+1 = A_k · R^T
b_k+1 = b_k + A_k · R^T · t
```

With an uncertain transform this is not enough, and the paper notes a difficulty: an uncertain perturbation of a half-space is not a half-space, so the H-representation alone does not give a clean rule. The trick is to go through the corners. For face i with normal a_i (row i of A) and corners v_i,1 … v_i,m:

```
Σ_i,j = κ · J_i,j · Σ_k · J_i,j^T       with J_i,j = [ R   −R·[v_i,j]× ]
ρ_i   = max over corners j of  √( a_i^T · Σ_i,j · a_i )
b_k+1 = b_k + A_k · R^T · t − ρ
```

In words: for each corner of the face, compute the ellipsoid of Step 2. The quantity √(a^T Σ a) is how far that ellipsoid reaches along the face normal. Take the largest reach over the face's corners, and move the face inwards by that amount. The only change from the drift-free update is the "− ρ".

**Why the corners are enough (Lemma 1, proved in Appendix B).** Imagine an obstacle touching face i from outside at some point of the face. After the uncertain motion it is somewhere inside its ellipsoid. If the face is pulled in by the ellipsoid's reach along the normal, the obstacle cannot be inside the new polytope. The reach is a convex function of the position on the face, and every point of a face is a convex combination of its corners, so the largest reach is attained at a corner. Theorem 1 then applies the lemma to every polytope: if the map was correct at frame k, it is correct at frame k+1.

A numeric example (ours, with the simulation values σ² = 1e-6, κ = 3). For a unit normal and isotropic Σ the reach simplifies to σ·√κ·√(1 + ‖a × v‖²), where ‖a × v‖ is the corner's sideways offset from the robot as seen along the normal. Take a face 3 m ahead with normal (1, 0, 0) and two corners:

- corner (3, 0.5, 0.5): a × v = (0, −0.5, 0.5), so the reach is 0.001 × 1.73 × √1.5 = 2.1 mm
- corner (3, 2, 1): a × v = (0, −1, 2), so the reach is 0.001 × 1.73 × √6 = 4.2 mm

The face moves in by 4.2 mm this frame. Wide faces lose more than narrow ones, because their corners sit further off-axis.

Two remarks from the paper. The shrink is **tight**: polytopes are built so that an obstacle does touch each face, so no smaller shift would be safe. And computing corners from faces scales exponentially with the number of faces in general, but the polytopes here have "on the order of 10–20 faces" and are handled in real time. A polytope that has shrunk to zero volume is deleted.

One detail (our reading): the lemma's formula writes the normal of frame k inside the square root, while the proof in the appendix uses the rotated normal of frame k+1, which is the consistent choice because Σ_i,j lives in frame k+1. Between consecutive frames the difference is tiny.

### Step 4: Deflate the distance field (Approach 2)

The ESDF is stored in the map frame as d_M. The usual query is "transform the body point into the map with the estimated pose and read the value": d(p) ≈ d_M(T̂·p). The paper's Definition 2 changes the "≈" into "≥": a **Certified ESDF** is one whose stored value never exceeds the true distance,

```
true distance at body point p   ≥   d_M( T̂ · p )
```

In words: the map may say an obstacle is closer than it really is, never further. Theorem 2 gives the update that keeps this true:

```
d_k+1(p) = d_k(p) − √λmax(Σ_p)        for every voxel p
Σ_p = κ · J · Σ_k · J^T,   J = [ R   −R·[p_body]× ]
```

where p_body is the voxel's position in the new body frame and λmax is the largest eigenvalue of Σ_p, so √λmax is the longest radius of the ellipsoid from Step 2.

**Why this works (Appendix C).** A point that the map places at p could, because of the step error, really correspond to any point inside the ellipsoid around it. So its true distance is at least the smallest stored distance inside that ellipsoid. A distance field cannot change faster than 1 metre per metre (its Lipschitz constant is one), so the smallest value inside a ball of radius r is at least the centre value minus r. Bounding the ellipsoid by the ball of its longest radius gives the formula.

Unlike the SFC rule, this one is not called tight: replacing the ellipsoid by its bounding sphere gives away some free space in exchange for a formula that is one line per voxel. The paper stresses how simple this is to implement: one extra "deflation integrator" added to nvblox, run in parallel on the GPU whenever a new odometry step arrives.

Using the example of Step 2, a voxel 2 m from the robot loses 3.9 mm of clearance per frame, which at 30 frames per second is about 116 mm per second (our arithmetic). Voxels whose value drops below zero are removed from memory.

### Step 5: Add what the camera sees now

After the deflation, the current depth image is fused in as in the baseline: a new polytope is extracted from the current point cloud (Approach 1), or the TSDF and ESDF are updated (Approach 2). This new information is expressed directly in the current body frame, so no odometry error is involved yet. It starts to deflate from the next frame on.

The order in the implementation is: receive the frame, compute the odometry step and its covariance, deflate, then add the new free space. Free space that the robot keeps looking at is refreshed every frame and stays. Free space behind the robot, or hidden by an obstacle, only shrinks.

The paper also assumes that any obstacle inside the camera's field of view is detected. Glass and textureless surfaces, where stereo depth fails, are declared out of scope.

### Step 6: Use both maps

The authors recommend keeping the normal and the certified map side by side. The normal map is larger and good enough for deciding where to go (exploration, a route to a goal). The certified map is used for the question "may I execute this motion now?". This matches safety-filter schemes such as the authors' earlier gatekeeper: plan a nominal trajectory freely, and accept it only if a backup manoeuvre that stops the robot stays inside the certified region.

On the rover the filter is simple. It rolls the commanded linear and angular velocity forward over a 0.5 s horizon and checks that the predicted path lies strictly inside S. If yes, the command goes to the motors. If not, the linear velocity is set to zero and a reduced angular velocity is sent, so the robot can still turn on the spot to look around and re-map. The filter was tuned so that, without drift, the rover stops within 15 cm of an obstacle, forwards or backwards.

## Worked example

**Part 1. How fast free space melts.** Toy numbers for illustration, not from the paper, except σ² and κ, which are the paper's simulation settings (σ² = 1e-6, κ = 3, 30 frames per second). A robot stands still in a garage aisle and no longer looks at a pillar. A voxel has 0.50 m of clearance from that pillar.

| Voxel distance from robot | Deflation per frame | Clearance after 1 s | Time until it is no longer "free" |
|---|---|---|---|
| 2 m | 3.9 mm | 0.38 m | 4.3 s (129 frames) |
| 5 m | 8.8 mm | 0.24 m | 1.9 s (57 frames) |
| 2 m, with 10× better odometry (σ² = 1e-8) | 0.39 mm | 0.49 m | 43 s |

Three things follow. Far regions disappear first. With the simulation's noise level, unobserved free space lives for only a few seconds, which is why the certified volumes in the results are close to those of the "keep the last 2 s" heuristic. And the lifetime scales with one over the odometry standard deviation, so odometry quality converts directly into usable map.

**Part 2. The rover in the tunnel (Figures 5 and 6).** A human drives the rover by joystick, seeing only the camera image and the live map. The task: drive forward through a narrow tunnel made of foam blocks, explore the corridor behind it, then come back through the tunnel **in reverse**, so the camera never sees the tunnel again and the rover must rely on the map it made earlier.

![Figure 5. (a) The system: visual odometry gives a pose with covariance; the mapper builds either the normal ESDF or the Certified ESDF (C-ESDF); the human sends velocity commands; the safety filter passes or blocks them. (b) The test area with the foam-block tunnel, the rover and the teleoperation station. (c) The rover: an AION R1 with a RealSense D455 camera and an NVIDIA Orin NX computer. (From the paper.)](fig6.jpg)

| Stage | Baseline ESDF | Certified ESDF |
|---|---|---|
| Drive in through the tunnel | Tunnel walls mapped, corridor green | Same |
| Explore beyond the tunnel | Map keeps growing; the tunnel stays green | Green area behind the rover starts to turn red as it deflates |
| Reverse towards the tunnel | Map shows the rover centred in a green tunnel | The tunnel region is now red: it can no longer be certified |
| Outcome | The safety filter sees no problem; the rover hits a block | The filter zeroes the linear command at the green/red border; the rover stops 15 cm before the block |

![Figure 6, panels (a) and (c). Baseline ESDF. Left: four snapshots of the map shown to the operator (green = claimed safe, red = unknown or obstacle, the two black squares mark where the tunnel blocks really are). In the last snapshot the rover appears to be in the middle of the green tunnel. Right: the real scene at that moment; the rover has hit the green block. (From the paper.)](fig7.jpg)

![Figure 6, panels (b) and (d). Certified ESDF, same run. Between the second and fourth snapshots the green area at the bottom, around the tunnel, turns red. The rover (right) stops before the tunnel. The labels in the photo read 0.70 m across the tunnel opening and 0.42 m across the rover. (From the paper.)](fig8.jpg)

The telling detail is in the baseline's last snapshot: nothing looks wrong. The map is internally consistent; it is only wrong relative to the real robot. With 0.70 m of opening and a 0.42 m rover (labels in Figure 6), there are 14 cm of clearance per side when perfectly centred (our arithmetic), so a drift of that size is enough. The paper reports that the behaviour was the same over several trials, shown in the video.

## Results

**Simulation setup.** Eight rooms of the Replica dataset, with camera trajectories generated as in NICE-SLAM, 2,000 frames each at 30 frames per second. The "estimated" trajectory is made by multiplying every true frame-to-frame transform by a random perturbation Exp(τ), τ ~ N(0, Σ), with Σ = 1e-5·I or 1e-6·I. The resulting trajectories have 1–3% absolute translation error, which the authors call in line with state-of-the-art VIO. The ESDF voxel size is 20 mm.

Six methods: Baseline SFC (keep every polytope), Heuristic SFC (keep the last 60 frames = 2 s), Certified SFC; Baseline ESDF (nvblox), Heuristic ESDF (forget voxels more than 3 m from the camera), Certified ESDF.

Three metrics:

- **Violation rate**: the percentage of ground-truth mesh points that lie inside the claimed free space. Should be 0.
- **Maximum violation distance**: how deep the worst such point sits inside the claimed free space. Should be 0 mm.
- **Free-space volume**: how much space the map claims as free at the end. Larger is more useful, as long as it is correct.

Each cell below is "Baseline / Heuristic / Certified". The paper's captions say these tables use Σ = 1e-6·I.

**Table I: violation rate (%)**

| Room | SFC | ESDF |
|---|---|---|
| office0 | 18.60 / 0.11 / 0.0002 | 48.15 / 31.55 / 0.5443 |
| office1 | 12.76 / 0.57 / 0.0047 | 35.31 / 34.39 / 0.0610 |
| office2 | 10.13 / 0.09 / 0.0008 | 51.51 / 7.63 / 0.0809 |
| office3 | 12.74 / 0.10 / 0.0005 | 54.66 / 4.66 / 0.0227 |
| office4 | 14.44 / 0.27 / 0.0014 | 48.35 / 10.08 / 0.0538 |
| room0 | 10.74 / 0.02 / 0.0002 | 62.03 / 9.25 / 2.4259 |
| room1 | 19.17 / 0.39 / 0.0009 | 48.15 / 20.88 / 0.0149 |
| room2 | 6.85 / 0.92 / 0.0012 | 47.49 / 16.32 / 0.0519 |

**Table II: maximum violation distance (mm)**

| Room | SFC | ESDF |
|---|---|---|
| office0 | 102.7 / 22.1 / 0.0 | 604.3 / 563.6 / 109.5 |
| office1 | 95.3 / 14.5 / 0.9 | 406.9 / 379.5 / 82.5 |
| office2 | 159.7 / 18.4 / 0.4 | 520.0 / 311.8 / 141.4 |
| office3 | 177.6 / 11.6 / 0.9 | 671.1 / 429.4 / 100.0 |
| office4 | 125.5 / 8.9 / 1.7 | 636.9 / 366.6 / 66.3 |
| room0 | 117.1 / 11.0 / 0.9 | 990.8 / 428.5 / 120.0 |
| room1 | 191.4 / 14.2 / 0.7 | 604.6 / 384.7 / 100.0 |
| room2 | 85.0 / 12.8 / 0.7 | 594.0 / 435.4 / 82.5 |

**Table III: claimed free-space volume (m³)**

| Room | SFC | ESDF |
|---|---|---|
| office0 | 34.8 / 6.7 / 5.7 | 46.1 / 39.5 / 10.7 |
| office1 | 17.6 / 3.6 / 2.6 | 23.2 / 23.0 / 3.8 |
| office2 | 40.8 / 4.3 / 3.6 | 77.5 / 31.3 / 6.2 |
| office3 | 56.6 / 4.6 / 3.0 | 110.9 / 42.0 / 5.0 |
| office4 | 63.3 / 15.7 / 12.5 | 99.7 / 51.5 / 14.3 |
| room0 | 53.0 / 12.3 / 9.1 | 105.4 / 28.6 / 31.5 |
| room1 | 38.7 / 6.9 / 5.8 | 53.8 / 34.5 / 6.6 |
| room2 | 29.4 / 7.5 / 4.4 | 63.6 / 38.7 / 4.5 |

Figures 3 and 4 show what these numbers look like.

![Figure 3. Room office0 after 500 frames, seen from outside (top) and inside (bottom). Left: the real room. Middle: the Baseline SFC free region in red; it pokes through walls and through the table and chairs (arrows). Right: the Certified SFC free region in green; smaller, and it touches nothing. (From the paper.)](fig3.jpg)

![Figure 4, panels (a)–(c). Room office3 after 500 frames. (a) The real room. (b) Baseline ESDF: the red free region cuts into the sofa, table and wall panels (black arrows). (c) Certified ESDF: the green free region stays clear of the furniture. (From the paper.)](fig4.jpg)

![Figure 4, panels (e) and (f). A horizontal slice of the free region (green) over time in office3, at frames 1, 500, 1000 and 2000. Top row, Baseline ESDF: the green area grows and slides outside the walls (arrows). Bottom row, Certified ESDF: the green area follows the robot; older parts have been dropped, and by frame 2000 only a small patch around the camera's current view is left. (From the paper.)](fig5.jpg)

How to read these numbers:

- **Baselines are badly wrong even with 1–3% drift.** Between 6.85% and 62.03% of obstacle points end up inside "free" space, by up to 191 mm (SFC) and 991 mm (ESDF).
- **Certified maps are nearly clean, not perfectly clean.** 0.0002–0.0047% for SFC and 0.015–2.43% for ESDF. The paper's explanation for the remainder: the truncated noise model (Assumption 1) does not cover the Gaussian tails.
- **The heuristics are unpredictable.** The 2 s memory works well for SFC (0.02–0.92%), the 3 m radius works poorly for ESDF (4.66–34.39%). The paper's point is that a forgetting rule tuned independently of the true noise level gives no control over the result.
- **SFC vs. ESDF.** Certified SFC violations are at most 1.7 mm deep. The text calls them "sub-millimeter", which holds for seven rooms; office4 is 1.7 mm in Table II. Certified ESDF violations are 66–141 mm, i.e. a few 20 mm voxels. The authors checked the offending voxels and say they sit near thin or non-manifold geometry in Replica (plant leaves, chair and table legs), where the raw data is inconsistent.
- **The price is volume.** Certified maps keep roughly 5–30% of the baseline volume (office0 SFC: 5.7 of 34.8 m³; office3 ESDF: 5.0 of 110.9 m³). Certified SFC ends close to Heuristic SFC (5.7 vs 6.7 m³ in office0). room0 is the odd one: its Certified ESDF volume (31.5 m³) is larger than the heuristic's, and it also has the worst violation rate (2.43%).
- **SFC is cleaner, ESDF is more practical.** The paper's own comparison: SFC has fewer and shallower violations, but unions of convex polytopes can become very small in clutter, and ESDF implementations are more mature and GPU-friendly.

**More noise (Appendix F).** With Σ ten times larger (1e-5·I), Baseline SFC gets worse (office0: 18.6% → 32.5%, maximum violation 102.74 → 397.89 mm). Certified SFC stays at 0.0% in every room with a maximum violation of at most 1.69 mm, and pays in volume (office0: 5.7 → 4.8 m³; office3: 3.0 → 0.9 m³; room2: 4.4 → 1.8 m³). The 2 s heuristic degrades in places (office4: 0.3% → 4.7%, 8.91 → 82.75 mm), which is the "hard to control" argument in numbers.

**Sweeping the covariance (Appendix G, Table VII, office0, ESDF, κ = 3).**

| σ² | Violation % (B / H / C) | Free volume m³ (B / H / C) |
|---|---|---|
| 1e-4 | 61.09 / 43.46 / 0.19 | 63.87 / 45.37 / 10.68 |
| 1e-5 | 48.15 / 31.55 / 0.50 | 46.14 / 39.46 / 10.74 |
| 1e-6 | 21.16 / 11.79 / 0.49 | 42.33 / 38.11 / 10.94 |
| 1e-7 | 5.17 / 2.75 / 0.49 | 41.79 / 37.93 / 11.59 |
| 1e-8 | 2.04 / 1.72 / 0.54 | 41.70 / 37.86 / 16.54 |
| 1e-9 | 1.94 / 1.54 / 0.62 | 41.69 / 37.85 / 31.52 |
| 1e-10 | 1.91 / 1.51 / 0.77 | 41.69 / 37.85 / 37.18 |
| 1e-11 | 1.93 / 1.53 / 1.21 | 41.69 / 37.86 / 41.20 |
| 1e-12 | 1.93 / 1.53 / 1.35 | 41.69 / 37.86 / 41.59 |

![Figure 9. The same sweep as plots. Left: violation rate against odometry covariance; baseline (blue) and heuristic (orange) climb steeply above 1e-7, certified (green) stays near zero. Right: claimed free volume; the true free volume of the room is about 42 m³. The uncertified maps claim more than 42 m³ as noise grows, which is impossible; the certified map claims less and less. (From the paper.)](fig10.jpg)

- As odometry gets better, the certified volume approaches the baseline's (41.59 vs 41.69 m³ at 1e-12). The guarantee costs nothing when there is nothing to guard against.
- As odometry gets worse, the uncertified maps claim **more** free volume than the room has (63.87 m³ vs about 42 m³): drift smears free space through walls.
- The certified volume only starts to recover below σ² = 1e-8. This agrees with the toy table in the worked example: at 1e-8 unobserved space survives for tens of seconds, comparable to the 67 s length of a run (our reading).
- Even with almost no noise, all methods show 1.4–1.9% violations, and the certified rate rises from 0.19% to 1.35% as the noise falls, simply because its free region grows back. Our reading: this floor comes from the map resolution and the dataset's thin geometry, not from drift.

**Two inconsistencies in the tables.** First, the office0 ESDF row that Tables I–III and Table VI label σ² = 1e-6 (48.15%, 31.55%, 46.1 m³) appears in Table VII under 1e-5, and Table VI's "1e-5" row (21.2%, 11.8%, 42.3 m³) appears in Table VII under 1e-6. In Table VI, more noise gives fewer violations in every room, which is implausible, so our reading is that the two labels are swapped in Table VI and the ESDF halves of Tables I–III were run at 1e-5. Second, Table VII's "Max Violation (mm)" column holds values such as 0.60 and 0.11, which match the other tables only if read in metres (604 mm, 110 mm).

**Larger room (Figure 8).** The rover was driven around a room of about 40 × 20 m. The camera has a 75° horizontal field of view and depth is integrated up to 8 m, so the heuristic here forgets everything beyond 8 m.

![Figure 8, panels (a) and (b). Left: area of the claimed safe region on a 2D slice at robot height over about 500 s. The baseline (blue) keeps growing; heuristic (orange) and certified (green) stay at a similar level; the dashed line is the area of one camera view. Right: distance from the robot to the furthest claimed-safe point. The heuristic is clipped at the 8 m sensor range (dashed); the certified map often reaches further. (From the paper.)](fig9.jpg)

In Figure 8 the certified map's furthest safe voxel is "approximately 12 m away, and up to 18 m", more than the 8 m of a single view, while the heuristic is clipped at 8 m. The claimed safe area of the certified and heuristic methods is similar (reading the plot, both mostly between 50 and 170 m², against a baseline that climbs past 450 m²). The authors add that the baseline's large area is erroneous and the heuristic's is "often incorrect"; the map slices in the paper show the baseline map shifting visibly when a corridor is seen a second time. No ground truth is available for this experiment, so correctness is argued qualitatively.

## Limitations

The authors' own list:

- **Assumption 1 is a truncation.** The proofs hold if the true point is inside the ellipsoid. A Gaussian has tails, and real odometry errors are not Gaussian, "especially with outliers".
- **Nobody reports the covariance the method needs.** The rover uses a reconstruction with an assumed correlation of 0.99. The authors call for odometry that reports incremental covariance directly.
- **The free region is much smaller**, and how much smaller is hard to predict before a mission: it depends on geometry, on the odometry's features and on the robot's speed.
- **No re-inflation.** After a loop closure the drift is known to be smaller, but deflated regions are not recovered. This is future work.
- **Other error sources are ignored**: depth failures on glass or blank walls, and communication or computation latency.

What we add:

- **The real-world guarantee rests on the 0.99.** With the scalar reading in Step 1, the step covariance is a fixed 2% of the absolute covariance. A different correlation would deflate at a different rate, and nothing in the experiment validates the value. The rover result shows that deflation helps, not that the bound is calibrated.
- **Static world only.** The problem statement assumes static obstacles. A car that parks in a previously free spot is outside the guarantee until it is seen.
- **Perfect depth is assumed.** Depth noise grows with range on stereo cameras; new free space is inserted as if exact.
- **Conservative for the ESDF.** The bounding sphere and the per-voxel worst case are applied every frame and add up linearly, although independent random errors would add up more slowly. The paper does not quantify this looseness.
- **Small-scale evidence.** Rooms of about 6 × 6 × 3 m, one rover, one tunnel scenario, and no run time or memory numbers for the deflation step.
- **The tables have labelling problems** (see Results), and the value of κ in the main simulations is not stated.

## Questions you might have

**Q. Why not just add a safety margin around obstacles?**
A fixed margin is right for one amount of drift and wrong for all others. Too small and the robot hits something, as the rover did; too large and narrow passages close for no reason. A margin that grows with accumulated drift makes obstacles grow forever. Deflating free space gives a margin that depends on how long ago and how far away each piece of free space was seen, and it resets when the place is seen again.

**Q. The total drift grows without bound. How can the map stay correct?**
Because correctness is defined relative to the robot's current body frame, not relative to the world. The map only has to follow the robot's own motion, and that is described by the per-frame steps. Each step's uncertainty is bounded, and the deflation absorbs it immediately. Where the map sits in the world may be wrong by metres; where obstacles are relative to the robot is still safe.

**Q. Is this a hard guarantee or a probabilistic one?**
It is a hard guarantee under Assumption 1, and Assumption 1 holds with a probability set by κ. So in practice it is "correct unless a step error falls outside the κ-ellipsoid". The measured violation rates of 0.0002–2.43% reflect that, together with voxel-resolution effects.

**Q. Why does time-based forgetting do almost as well as Certified SFC in Table I?**
Because with the simulated noise, the certified map also ends up remembering only a few seconds (see the toy table). The difference is that the 2 s was a lucky choice for this noise level. With ten times more noise the same heuristic reaches 4.7% violations and 82.75 mm in office4, while the certified map shrinks automatically and stays at 0.0%.

**Q. Where do I get the per-frame covariance?**
That is the open problem. Options named in the paper: reconstruct it from absolute covariances with an assumed correlation (what the rover does), take the relative covariance between keyframes from a pose-graph solution, or use a registration method that estimates its own uncertainty such as Stein ICP. None of these is validated in the paper.

**Q. What happens after a loop closure?**
Nothing, in this version. The method only shrinks. The authors suggest that regions could be re-inflated when correctness can be guaranteed again, but say it needs an analysis of loop-closure guarantees and new data structures.

**Q. What would I need to run this myself?**
An RGB-D or stereo depth camera, an odometry source with some covariance output, a GPU for the nvblox-based ESDF version (the rover runs everything on an Orin NX 16GB), and the released code. The deflation itself is one subtraction per voxel per frame.

## Practical lens

**Where it fits a parking stack.** Between localization and planning, as the map that collision checks are run on. The rover experiment is the parking problem in miniature: map a narrow gap while driving past, then reverse into it without seeing it. Sampling-based parking planners (for example TargetTree-RRT\*, or LA3T\* for narrow environments) take the obstacle map as given and work with small clearances, so a map that has slid by 10 cm relative to the car cancels the margin the planner fought for. The paper's recipe of "plan on the normal map, verify on the certified map" can be bolted on without touching the planner: the certified map acts as a last check on the committed part of the trajectory.

**What would break on a real car.**

- **No step covariance.** Wheel odometry and scan-matching pipelines usually do not output a calibrated per-step covariance. With AVM-based SLAM the dominant error is a bias from image distortion, which is the subject of weighted-GICP AVM SLAM (Sensors 2023); a zero-mean Gaussian ellipsoid does not cover a bias.
- **Too conservative for parking times.** A reverse-parking manoeuvre takes tens of seconds. With the paper's simulated noise, unobserved free space vanishes in a few seconds, so the slot would turn "unknown" in the middle of the manoeuvre unless rear sensors keep observing it or the odometry is much better than σ² = 1e-6 per frame.
- **Dynamic objects.** Garages have moving cars and pedestrians. The guarantee covers static obstacles only.
- **Isotropic thinking.** A car's motion error is not the same in all directions: with nonholonomic wheels, lateral slip is small and heading error dominates. The ESDF rule uses the worst direction for every voxel.

**What you could try in a week.** Take a logged parking run with a LiDAR-based ground-truth pose. Build a 2D ESDF from the onboard sensors with the estimated pose, plus a second copy with the one-line deflation of Theorem 2 in SE(2). Use a simple step covariance from a wheel-odometry noise model. Replay the planned reversing path and record (1) whether the normal map ever calls a truly occupied cell free, (2) when the certified map stops covering the remaining path. Sweep the covariance scale to find the odometry quality at which a slot stays certified for the whole manoeuvre.

**Paper opportunity.** Two directions look open. (1) A vehicle-specific version: SE(2), an anisotropic step covariance from the kinematic model, and a tight bound instead of the bounding sphere, to make the certified region large enough for parking. (2) Planning that is aware of deflation: a sampling-based parking planner that prefers manoeuvres whose remaining path stays inside the region that will still be certified when the car gets there, or that inserts a "look again" motion when the certificate is about to expire. That would connect certified mapping to anytime replanning such as that of LA3T\* (T-ASE 2025).

## Key terms

- **Odometry drift**: the slow growth of pose error when motion is estimated step by step.
- **Correct map (Definition 1)**: a map whose claimed free region, expressed in the current body frame, contains no obstacle point.
- **Deflation**: shrinking the claimed free region at each frame by the possible displacement due to that frame's odometry error.
- **Assumption 1**: a transformed point lies within an ellipsoid of covariance κ·J·Σ·J^T around its estimated position.
- **Safe flight corridor (SFC)**: free space represented as a union of convex polytopes.
- **ESDF / Certified ESDF**: a grid storing distance to the nearest obstacle / one whose stored distance never exceeds the true distance.
- **H- and V-representation**: a polytope described by its faces (A·p ≤ b) or by its corner points.
- **Safety filter**: a module that passes a command only if the predicted motion stays inside the safe region.
- **Violation rate**: the percentage of true obstacle points that lie inside the claimed free space.
