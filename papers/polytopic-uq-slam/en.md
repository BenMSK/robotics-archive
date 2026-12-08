> **TL;DR** A covariance ellipse says where the pose probably is. This paper computes polytopes (shapes with flat faces) that provably contain the true poses and landmarks of a 3D-3D landmark SLAM, as long as the per-point measurement bounds hold. Conformal prediction sets those bounds from data with a chosen probability. In simulation every ground-truth pose and landmark stayed inside its set, while a 99% Gaussian baseline missed 9 of 20 poses. It is slow (seconds per frame in MATLAB) and the sets grow fast without loop closure, but it extends guaranteed sets from a single pose to a whole SLAM pipeline.

| At a glance | |
|---|---|
| **Task** | Give every pose and every landmark of a SLAM run a region that is proven to contain the truth, not a covariance that probably does |
| **Input → output** | Matched 3D points per frame (stereo, RGB-D or LiDAR) + a calibration set with ground truth → one polytope per pose (over the 12 numbers of R and t) and one polytope per landmark |
| **Core idea** | Bound each measured point with conformal prediction, then push the bounds through three set operations (forward UQ, backward UQ, pose compound), each of which keeps the truth inside if its inputs did |
| **Tested on** | Random trials of each operation, a synthetic SLAM run on a circular trajectory, and one rendered indoor dataset (Replica) without loop closure |
| **Headline result** | All ground-truth poses and landmarks inside their sets; a 99% Gaussian baseline missed 9 of 20 poses and 26 of 120 map points |
| **Code** | Released (MATLAB research prototype): github.com/LIAS-CUHKSZ/Polytopic-SLAM-Uncertainty-Quantification |

## Why this paper

Before the final parking maneuver, a planner wants to know one thing from localization: is the car really within, say, 10 cm and 1° of where SLAM says it is? Standard SLAM answers with a covariance taken from the Hessian at the optimum. That is an approximation, it is often too confident, and nothing proves the truth is inside the ellipse.

This paper gives a different kind of answer: a region with a proof attached. If each measured point is within its stated bound, the true pose is inside the region.

It is also a good first paper on two tools that are spreading through robotics: set-membership estimation and conformal prediction. After this post you should be able to explain how a bound on a measured point becomes a bound on a pose, why an SDP shows up, and where the guarantee stops.

## Before you read

- **Covariance, and why it is not a guarantee.** Say localization reports x = 10.00 m with standard deviation σ = 0.05 m. That describes a bell curve: x should lie in [9.85, 10.15] (±3σ) about 99.7% of the time. In 3D the same idea gives an ellipsoid. In SLAM, σ usually comes from the inverse Hessian (or Fisher information) at the estimate, which assumes Gaussian errors and has no formal containment guarantee.
- **Set-membership estimation (SME).** Assume only that each measurement error is bounded, and compute the set of all states consistent with the measurements. Two readings of x, 10.10 ± 0.20 and 9.95 ± 0.20, give [9.90, 10.30] and [9.75, 10.15]. The truth must be in both, so it is in [9.90, 10.15]. No distribution is needed, and if the bounds are right the result is certain.
- **Conformal prediction (CP).** A recipe for getting such bounds from data. Collect L calibration errors with ground truth, sort them, and take the ⌈(1−δ)(L+1)⌉-th smallest as the bound. With L = 99 and δ = 0.1 that is the 90th smallest. If calibration and test data are **exchangeable** (roughly: produced by the same process), the next error is below the bound with probability at least 1−δ. No Gaussian assumption is made.
- **Polytope.** The set of points x with Ax ≤ b: a region cut out by flat faces, like a cut gem. Each row of A is the direction of one face (a unit vector pointing outward) and the matching entry of b says how far out that face sits. A box is the simplest example, with 6 faces. Linear maps, sums, intersections and projections of polytopes are again polytopes.
- **A pose as a rigid transformation.** A pose T = (R, t) moves a point p from the robot frame to the world frame: q = R·p + t, with R a 3×3 rotation matrix and t a translation. Two poses chain by multiplication, T₃ = T₁·T₂. The "distance" between two rotations is the angle of the rotation that takes one to the other.
- **SDP relaxation as a safe over-estimate.** Some maximization problems here are non-convex. A semidefinite program (SDP) relaxation is a convex problem that is easier to solve and whose answer is never below the true maximum. For an outer bound that is exactly the safe direction: a face placed slightly too far out still contains the truth.

## The problem

The exact set of poses consistent with bounded measurements is easy to write down and hard to compute, because rotations make it non-convex. In the paper's notation it is "all T such that every residual yᵢ − f(T, xᵢ) lies in its allowed set" (Eq. 1). Earlier guaranteed methods handle one pose. SLAM chains everything: points determine a pose, the pose places new landmarks, those landmarks determine the next pose, and poses multiply along the trajectory.

| Approach | How it works | Where it fails |
|---|---|---|
| Probabilistic UQ (covariance from Hessian or Fisher information) | Gaussian noise model, ellipsoid around the estimate | Noise is often not Gaussian, uncertainty is underestimated, no containment guarantee |
| Interval-based set-membership SLAM | Bounds every quantity by an interval (a box) | Guaranteed, but boxes cannot express how rotation and translation errors depend on each other (our reading; the paper only notes that many works favour intervals) |
| CP + pose set, inner approximation (CLOSURE) | Samples a region inside the true pose set | Can miss part of the true set, and covers pose estimation only |
| CP + pose set, outer approximation (GRCC) | A ball for translation and a separate ball for rotation | Guaranteed but pose-only; rotation and translation are bounded separately |

## Key idea

Represent every uncertainty set as a polytope, and build SLAM from three operations on polytopes. Each operation is designed so that **if its input sets contain the truth, its output set contains the truth**. Chain them and the guarantee carries through the whole pipeline.

1. **Forward UQ (mapping).** Pose set + local point set → world point set.
2. **Backward UQ (pose tracking).** Local point set + world point set → pose set.
3. **Pose compound.** Two pose sets → the set of their product.

A pose is written as 12 numbers, the 9 entries of R and the 3 of t, and one polytope over those 12 numbers bounds the pose. This keeps rotation and translation errors coupled, where a ball for each would treat them as independent.

**An analogy.** Mechanical drawings give every part a tolerance, such as 50 ± 0.1 mm. When parts are stacked, the worst-case tolerance of the assembly is computed from the parts, and it is guaranteed as long as each part is within its own tolerance. This paper does tolerance stack-up for SLAM. The catch is the same as in a workshop: stacked worst-case tolerances grow quickly.

| | Covariance from the Hessian | This paper |
|---|---|---|
| Assumption | Gaussian noise | Each point error within a bound |
| Shape | Ellipsoid | Polytope |
| Meaning | "Probably inside" (approximate) | "Inside, if the point bounds hold" |
| Cost | Nearly free | Many SDPs per frame |

The framework is modular about where the point bounds come from. With CP the bounds hold with probability 1−δ and so does the result. If you have hard bounds from a sensor specification instead, plug those in and the result is deterministic. The three operations do not care.

## How it works

```flow
1. Bound each local point | Conformal prediction turns calibration errors into an ellipsoid with coverage 1−δ, then wraps it in a polytope.
2. Map landmarks: forward UQ | Pose set + local point set → world point set. For each face direction, an SDP finds how far the world point can reach.
3. Track the pose: backward UQ | Matched points give linear constraints on the 12 pose numbers, between two frames (relative) or against the map (global).
4. Chain poses: pose compound | Relative framework only. The new global pose set is the product of the previous pose set and the relative pose set.
5. Repeat for every frame | Localize with step 3 (and 4), then map the newly seen landmarks with step 2.
6. Smooth at loop closure | Alternate forward and backward UQ for at most three rounds. Sets can only shrink.
```

![Figure 1. The pipeline. Bottom left: local points with their sets (green). Purple dashed path: relative pose tracking by backward UQ, then pose compound. Orange dashed path: global pose tracking by backward UQ against the map. Centre: pose sets (blue) along the trajectory and map point sets (green). Right: at a loop closure, poses and map points are refined together. (From the paper.)](fig1.jpg)

In Figure 1, the two dashed paths are the two ways to localize a new frame. Everything else (mapping on top, smoothing on the right) is shared.

Notation used below: a pose T is flattened into x(T) = (the 9 entries of R, then the 3 of t), a vector of 12 numbers. A pose set is written {T : H·x(T) ≤ d}, a polytope in those 12 numbers intersected with "R is a rotation".

### Step 1: Bound each local point

**In:** a measured 3D point p̂ in the robot frame, and a calibration set. **Out:** a polytope that contains the true point with probability at least 1−δ. **Why:** every later step needs a bounded input set, and nothing else in the pipeline looks at data.

The CP rule (Eq. 2) is one line:

```
C = the p-th smallest calibration score,   p = ⌈(1 − δ)(L + 1)⌉
Prob( next score ≤ C ) ≥ 1 − δ
```

L is the number of calibration samples and a score is "how wrong was the measurement" for one sample with known truth. A small example: with L = 19 scores and δ = 0.1, p = ⌈0.9·20⌉ = 18, so C is the 18th smallest of the 19. For δ = 0.01, the value used on Replica, you need at least 99 calibration samples, otherwise p would exceed L and the bound would be infinite.

For a stereo camera the paper works the scores out in detail. Each calibration sample is a matched feature pair (left and right image) with the true 3D point. The point is triangulated, and a scaled covariance Σ = J·Jᵀ is computed from the Jacobian J of the triangulated point with respect to the four image coordinates. The score is the error measured against that covariance (Eq. 36):

```
s = ‖ p̂ − p_true ‖_Σ
```

In words: the error in units of the point's own expected spread. Scaling matters because the error of a triangulated point depends strongly on depth; far points are much noisier than near ones. Dividing by the expected spread makes the scores comparable, which is what exchangeability needs (the paper's Remark 1).

CP then says each new point lies in the ellipsoid ‖p̂ − p‖_Σ ≤ C with probability at least 1−δ. The ellipsoid is wrapped in the smallest polytope with pre-chosen face directions a₁ … a_M. For direction a_m the face sits at

```
b_m = a_mᵀ·p̂  +  C·√( a_mᵀ·Σ·a_m )
```

In words: start at the measured point and move outward by C times the point's standard deviation in that direction. Toy numbers for illustration, not from the paper: with C = 3, a spread of 0.10 m along the viewing ray and 0.01 m sideways, the faces sit 0.30 m away in depth and 0.03 m sideways. The polytope is a thin slab pointing away from the camera, which is how stereo errors really look.

For points measured directly by LiDAR or RGB-D the paper refers to the CLOSURE paper, which derives ellipsoids with CP; the same wrapping turns them into polytopes.

### Step 2: Map landmarks with forward UQ

**In:** a pose set {T : H·x(T) ≤ d} and a local point polytope {p : A₁p ≤ b₁}. **Out:** a polytope containing every possible world point q = R·p + t. **Why:** this is how a landmark enters the map with an honest bound, one that includes the uncertainty of the pose it was seen from.

The exact set of world points (Eq. 8) is hard to describe: the product R·p is bilinear (unknown times unknown) and "R is a rotation" is a non-convex constraint. So the paper fixes the face directions a₁ … a_M of the output polytope in advance and asks, for each direction, **how far can q reach?** (Eq. 9):

```
b_m = max over T and p of   a_mᵀ·(R·p + t)
      subject to            H·x(T) ≤ d,   A₁·p ≤ b₁,   T is a rigid transformation
```

Two moves make this solvable.

**Move 1: only the corners of the point set matter (Lemma 2).** For a fixed pose the objective is linear in p, and a linear function on a polytope is largest at a vertex. So p only needs to range over the N vertices of the local point polytope (8 for a box).

**Move 2: relax the rotation constraint to an SDP (Eq. 11).** With p fixed at a vertex, the objective is linear in the 12 pose numbers. Put them in a vector y = (x(T), 1) with 13 entries and let X = y·yᵀ, a 13×13 matrix. Everything can be written with X:

- the objective a_mᵀ·(R·v + t) is a linear function of X;
- "the columns of R have length 1 and are perpendicular to each other" is six linear equations in X;
- each row of H·x(T) ≤ d is one linear inequality in X.

The only non-convex statement left is "X equals y·yᵀ for some y". The relaxation replaces it by "X is positive semidefinite with bottom-right entry 1". The result is a convex problem that off-the-shelf solvers such as MOSEK handle. Because the relaxed problem allows more than the original, its maximum b̂_m is at least the true b_m. So (Theorem 1)

```
true set of world points  ⊆  P(A₂, b₂)  ⊆  P(A₂, b̂₂)
```

The first inclusion holds because the polytope was built from the true maxima; the second because every face moved outward, never inward. The guarantee survives the relaxation; only tightness is lost. The paper notes that the relaxation can be tightened with automatically generated redundant constraints.

Cost: one SDP per face direction and per vertex, so N·M SDPs for one landmark. This is why forward UQ is the slow step.

![Figure 3. Check of forward UQ in two random trials. Black dots: 1,000 samples drawn from the true set of world points. Blue: the computed polytope. Every dot is inside, with some empty margin near the faces: the polytope is an outer bound, not the exact set. (From the paper.)](fig2.jpg)

In Figure 3, look at the gap between the cloud of dots and the blue faces. That gap is the price of fixing the face directions in advance and of the relaxation. No dot is outside, which is the property that matters.

### Step 3: Track the pose with backward UQ

**In:** for each matched point, its local polytope S and its world polytope Q = {q : A₂q ≤ b₂}. **Out:** a pose polytope containing every pose that could map some point of S into Q. **Why:** this is localization. It is also the cheapest step, because it needs no SDP.

The difficulty is again the product R·p with p uncertain. The paper's trick removes the uncertainty of the local point (Theorem 2). Pick one representative point s inside S, the **Chebyshev center**: the center of the smallest ball that encloses S, with radius r. If the true local point is p, then

```
R·s + t  =  (R·p + t)  +  R·(s − p)
```

The first term is the true world point, which lies in Q. The second is a vector of length at most r, because rotation does not change length and s is within r of every point of S. So R·s + t lies in Q grown by r in every direction. For a polytope, growing by r is easy: push every face outward by r (Lemma 3). That gives, for each face m of the world polytope,

```
a_mᵀ·(R·s + t)  ≤  b_m + r
```

s is now a known constant, so the left side is linear in the 12 pose numbers. Stacking these rows for all faces and all matched points gives the pose set (Eq. 18):

```
{ T :  H·x(T) ≤ d },     H = [ A₂·(sᵀ ⊗ I₃),  A₂ ],     d = b₂ + r·1
```

In words: "wherever the pose sends the center of the local set, it must land inside the slightly inflated world set". The symbol ⊗ only arranges the entries of s so that R·s is written as a matrix times the 9 entries of R.

A numeric feel for r: if the local set is a box of side 0.2 m, its Chebyshev center is the box center and r is half the diagonal, 0.1·√3 ≈ 0.17 m. Every face of the world polytope moves out by 17 cm for this match. The inflation uses the enclosing ball, which is larger than the box, and this is one source of conservatism.

Two more facts from the paper. Theorem 3 proves that this is the smallest set of that particular form (those face directions) that contains all valid poses, so nothing is wasted beyond the choice of form. And there is a cheaper variant that skips the Chebyshev center: pick any s in S and inflate by the diameter of S instead of the radius, which is looser. Backward UQ takes 3.6 ms on average.

More matched points mean more rows in H, and each row can only cut the set smaller. That is the set-membership version of "more landmarks, better localization".

### Step 4: Chain poses with pose compound

**In:** two pose sets, for T₁ (the previous global pose) and T₂ (the relative pose to the new frame). **Out:** a set containing every product T₃ = T₁·T₂. **Why:** the relative framework localizes frame k as T_k = T_(k−1)·T_rel. The product of two polytopes of poses is not a polytope, so it has to be enclosed again.

**Direct method.** Fix face directions for a polytope in the 12 numbers of T₃ and, for each direction, maximize over T₁ and T₂ (Eq. 23). The product T₁·T₂ is bilinear, so the same relaxation as in Step 2 is used, now with y = (x(T₁), x(T₂), 1), 25 entries, and a 25×25 matrix (Eq. 24). There are 12 rotation equations (six per pose) plus the inequalities of both input sets. A 12-dimensional polytope needs many faces, so many SDPs: 12 s on average.

**Indirect method.** Split each pose set into a translation polytope and a rotation set, and bound the rotation by a **geodesic ball**: all rotations within angle θ′ of a center rotation R̄. The center comes from the Chebyshev center of the rotation polytope, projected onto a valid rotation. The radius θ′ is the largest angle between R̄ and any rotation in the set, bounded with a small 10×10 SDP (Proposition 1). (The paper prints this SDP as a maximization; its proof uses the minimum of trace(R·R̄ᵀ), which corresponds to the largest angle, so we read "max" as a typo.)

With geodesic balls, chaining rotations is exact and trivial (Lemma 5):

```
R̄₃ = R̄₁·R̄₂          θ′₃ = θ′₁ + θ′₂
```

In words: multiply the centers, add the angles. For the translation, t₃ = R₁·t₂ + t₁. The term R₁·t₂ is "a vector from a polytope, rotated by an uncertain rotation". Its reach in face direction a_m has a closed form (Eq. 35): for each vertex v of the t₂ polytope,

```
reach = ‖v‖                          if the angle between a_m and v is at most θ′₁
reach = ‖v‖·cos( angle − θ′₁ )       otherwise
```

![Figure 2. The closed form for the reach of a rotated vector. Black: the face direction a_m. Blue: a vertex v. Grey fan: all directions a_m can be turned to within the angle bound θ′₁. Left: v is inside the fan, so a_m can be turned exactly onto v and the reach is the full length of v. Right: v is outside, so the best is to turn a_m to the edge of the fan (red). (From the paper.)](fig7.jpg)

A numeric example (ours): a vertex v of length 2 m lies 30° away from the face direction. With no rotation uncertainty its reach is 2·cos 30° = 1.73 m. With θ′₁ = 10° it is 2·cos 20° = 1.88 m. Ten degrees of rotation uncertainty pushed this face out by 15 cm. The translation set of T₃ is then this rotated polytope plus the t₁ polytope (a Minkowski sum).

| Method | How | Trade-off |
|---|---|---|
| Direct | One SDP over a 25×25 matrix per face of a 12-dimensional output polytope | Tighter joint pose set, 12 s on average |
| Indirect | Geodesic ball for rotation (angles add), closed-form faces for translation | 0.5 s, looser, and it grows faster along the trajectory |

### Step 5: Repeat for every frame

The full loop (Algorithm 5 in the paper):

| Stage | What happens |
|---|---|
| Frame 1 | The pose is fixed exactly at the identity (a polytope squeezed to a single point). CP bounds the local points; forward UQ puts them in the map |
| Each new frame, relative framework | Match features with the previous frame. CP bounds both sides. Backward UQ gives the relative pose set. Pose compound (direct or indirect) gives the global pose set |
| Each new frame, global framework | Match the frame's points to landmarks already in the map. Backward UQ against the map sets gives the global pose set directly. No compound |
| Mapping | Forward UQ registers the newly observed points using the new pose set |

The difference between the two frameworks matters for the results. In the relative framework every pose inherits all the uncertainty of the chain before it. In the global framework a pose is tied directly to landmarks, and if some of those were registered early, when the pose sets were still small, they pin the new pose tightly.

### Step 6: Smooth at loop closure

When a loop is detected, the method alternates two updates over the poses and map points in the loop: forward UQ refines each map point from all frames that see it, and backward UQ refines each pose from all points it sees. The paper states that both the pose sets and the map point sets shrink monotonically, so the iteration converges. It stops after at most three rounds, or earlier when the refinement becomes negligible.

A side effect: a wrong loop closure can shrink a set onto the wrong place or until it is empty. An empty set cannot contain the truth, so it is a signal to reject that loop closure. The paper is careful to say that a wrong loop closure may also shrink a set incorrectly without emptying it, and then containment is lost silently.

## Worked example

**Part 1. A one-dimensional SLAM.** Toy numbers for illustration, not from the paper. A car drives along a line. In 1D a polytope is just an interval and there is no rotation, so no SDP is needed, but the three operations are the same. Every local measurement has a bound of ±0.1 m.

| Step | Operation | Input | Output set |
|---|---|---|---|
| Frame 1 | Start | Pose fixed | x₁ = 0 exactly |
| Map landmark A | Forward UQ | A seen at 4.0 ± 0.1 | A ∈ [3.9, 4.1] |
| Map landmark C | Forward UQ | C seen at 6.0 ± 0.1 | C ∈ [5.9, 6.1] |
| Frame 2, using A | Backward UQ | A seen at 2.0 ± 0.1 | x₂ ∈ [1.8, 2.2] |
| Frame 2, using C | Backward UQ | C seen at 4.05 ± 0.1 | x₂ ∈ [1.75, 2.15] |
| Combine | Intersection | Both must hold | x₂ ∈ [1.8, 2.15] |
| Map new landmark B | Forward UQ | B seen at 3.0 ± 0.1 | B ∈ [4.7, 5.25] |

Three lessons carry over to 3D. The backward step is the paper's trick in miniature: the center of the local set is 2.0 and its radius is 0.1, so the world set [3.9, 4.1] is inflated to [3.8, 4.2] and x₂ + 2.0 must lie in it. More landmarks shrink the pose set, because each one adds constraints. And widths grow down the chain: 0.2 m for A, 0.35 m for the pose, 0.55 m for B. If a wrong match claimed x₂ ∈ [3.0, 3.4], the intersection would be empty, which is how a bad loop closure shows up.

What 3D adds is rotation. In 1D the forward step is a plain sum of intervals. In 3D the pose can also turn the point, so a landmark 5 m away seen from a pose with 1° of rotation uncertainty gains about 9 cm of sideways uncertainty (5 m × 0.017 rad, our arithmetic) on top of everything else. That lever-arm effect is why distant landmarks get large sets and why the SDPs are needed.

**Part 2. The Replica run from the paper.** Replica is a set of photo-realistic rendered indoor rooms. For any camera pose it gives an RGB image and a dense depth map, which is back-projected into a point cloud.

![Figure 9. Replica results. Left: relative framework with direct pose compound; cyan shapes are the trajectory sets and green shapes are landmark sets. Right: global framework; blue trajectory sets, red landmark sets. The red dashed line is the ground-truth trajectory, which runs through the sets. Sets get larger along the path. (From the paper.)](fig3.jpg)

| Step | What the paper does |
|---|---|
| Calibration | Three random trajectories of hundreds of frames. ORB features are matched between consecutive frames. The score of a 3D correspondence is the residual ‖q − R·p − t‖ under the ground-truth relative pose |
| Bound | CP with δ = 0.01 |
| Test run | Same feature pipeline, 15 randomly kept correspondences per pair of frames, no loop closure |
| Relative framework | Backward UQ between frames, direct compound, forward UQ for the map |
| Global framework | Backward UQ against the map, forward UQ for the map |
| Outcome | Trajectory and map sets enclose the ground truth in both frameworks, and both expand quickly |

One detail is instructive. The global framework gives a tighter map but larger translation sets than the relative one. The paper explains that the translation set is only a projection: the full 12-dimensional pose set of the global framework is smaller, because it keeps the coupling between rotation and translation. Sampling poses from both sets confirms it.

![Figure 10, poses 9 and 10. The full pose set made visible: a ball of radius 0.02 m centered at (0, 0, 1) is moved by 1,000 poses sampled from each set. Blue: relative framework. Orange: global framework. The blue cloud is clearly larger, although the global framework's translation polytope alone looked larger in Figure 9. (From the paper.)](fig10.jpg)

In Figure 10 each small sphere is where one sampled pose puts the test ball. A pose set with loose rotation throws the ball over a wide area even if its translation range is narrow, and that is what the blue cloud shows. The lesson for anyone using these sets: do not judge a pose set by its translation box alone.

A second detail: in this experiment features are matched only between consecutive frames, so the global framework cannot re-use old, tight landmarks. The paper says it then behaves like the ablation of Figure 7(d) below. Our reading is that this is one reason the Replica sets grow quickly in both frameworks.

## Results

**Each primitive on its own.** Six random trials each, checked with 1,000 samples drawn from the true set.

| Primitive | Test setup | Containment |
|---|---|---|
| Forward UQ | Box on the point with size from 0.08 to 0.2 m; box on the pose (rotation entries 0.01–0.02, translation 0.05–0.1 m); output faces 45° apart | All samples inside |
| Backward UQ | Local points exact; ellipsoids with semi-axes 0.01–0.05 m on the world points, wrapped in polytopes | All samples inside (table below) |
| Pose compound | Same uncertainty generation as forward UQ, direct and indirect | All samples inside, both methods |

For backward UQ the paper compares with two pose-only methods. The numbers are the share of true-set samples inside the estimated set.

| Method | Trials 1 to 6 |
|---|---|
| CLOSURE (inner approximation) | 87.1, 59.6, 32.8, 71.3, 73.2, 10.4% |
| GRCC (outer approximation) | 100% in all six |
| **This paper** | **100% in all six** |

CLOSURE was run with its default parameters, without tuning. Its low and uneven numbers are what an inner approximation does by design: it describes a region inside the true set, so true poses can lie outside it.

Containment says nothing about size, so the paper also compares how large the sets are, in two ways.

![Figure 4. Backward UQ, first trial, projected onto translation (left column) and rotation (right column). Top row against CLOSURE, bottom row against GRCC. Blue is this paper, orange the baseline. In the projections this paper's sets are the larger ones, except for translation against GRCC, where the orange ball pokes through the blue polytope. (From the paper.)](fig8.jpg)

![Figure 5, first column. The full pose set shown by moving a ball of radius 0.01 m, centered at (1, 0, 0), with 1,000 sampled poses. Top: this paper (blue) and CLOSURE (orange) cover a similar volume. Bottom: this paper (blue) sits well inside GRCC (orange), so it is tighter. (From the paper.)](fig5.jpg)

Figures 4 and 5 show the same trial and seem to disagree. Projected onto separate translation and rotation sets (Figure 4), the method looks loose. As a joint pose set (Figure 5), it is comparable to CLOSURE and tighter than GRCC. The paper's explanation is that the projection, and wrapping the rotation polytope in a ball to match the baselines' format, throws away the coupling that the 12-dimensional polytope keeps.

For pose compound the paper reports (its Figures 6 and 8) that the direct method gives a larger translation projection but a tighter rotation set, and a tighter pose set overall when judged by sampling.

**SLAM simulation.** Landmarks are scattered in a 50 m × 50 m × 50 m volume and the robot follows a circular trajectory with a 60° × 60° field of view and a depth range of 0.5–5 m. Point bounds are boxes whose size grows with distance.

![Figure 7(a)–(b). Left, relative framework: pose sets with direct compound (magenta) and indirect compound (yellow) and map sets (green) grow along the circle. Right, global framework on the same data: pose sets (blue) and map sets (red) stay small. (From the paper.)](fig4.jpg)

![Figure 7(d). The ablation of the global framework: every visible landmark is re-registered in every frame, so old tight landmark sets are replaced by newer, looser ones. Pose sets (blue) and map sets (red) are visibly larger than in Figure 7(b), most of all where the trajectory returns to its start. (From the paper.)](fig9.jpg)

![Figure 7(c). After loop closure smoothing of the relative-framework result. The sets are so small that the paper needs two zoomed insets (top right) to show them. (From the paper.)](fig6.jpg)

Read the three pictures as one story. In 7(a) the yellow sets (indirect compound) balloon faster than the magenta ones (direct). In 7(b) the global framework keeps everything small because the robot keeps seeing landmarks it registered early. 7(d) removes exactly that advantage and the sets grow. 7(c) shows what a loop closure buys.

**Against a Gaussian baseline** (exact linear-Gaussian posterior without the rotation constraints, 99% ellipsoids, about 15 points per frame, global framework, by frame 20)

| | Poses containing the truth | Map points containing the truth |
|---|---|---|
| Gaussian baseline | 11 of 20 | 94 of 120 |
| This paper | 20 of 20 | 120 of 120 |

**Runtime** (MATLAB, 32 GB RAM, Intel Core Ultra 7 265, about 19 points per frame)

| Module | Time |
|---|---|
| Backward UQ | 0.0036 s |
| Indirect pose compound | 0.5 s |
| Forward UQ | 9.3 s |
| Direct pose compound | 12 s |
| Loop closure smoothing | 29.55 s per frame (591 s over 20 frames) |

How to read these numbers:

- **Containment is the point, and it held everywhere it was tested.** Every ground-truth pose and landmark in the simulation was inside its set.
- **The 99% ellipsoids missed almost half the poses** (9 of 20) and 26 of 120 map points. The baseline's sets were generally smaller, which is exactly the overconfidence the paper warns about.
- **Guaranteed does not have to mean huge.** With only about 5 points per frame in the relative framework, the baseline's translation ellipsoid volume reached 3.12 by frame 30 against 1.2 for the polytope, because the baseline ignores the rotation constraints.
- **Tightness depends on how you look.** Projected to separate translation and rotation sets, the result is looser than CLOSURE, and looser than GRCC in rotation. As a full pose set it is comparable to CLOSURE and tighter than GRCC.
- **Re-observing old landmarks is what keeps sets small.** The global framework is far tighter than the relative one because early, well-bounded landmarks pin later poses. The ablation of Figure 7(d) shows the sets growing much more without that.
- **The SDPs are the bottleneck.** Backward UQ needs none and takes milliseconds. Forward UQ and direct compound solve many and take seconds.

## Limitations

- **Not real time.** The authors call the MATLAB code a research prototype for offline use, such as uncertainty-aware mapping.
- **Sets grow fast without loop closure.** The authors say so and list sliding-window bundle adjustment and tighter SDPs as future work. They also have no theory yet for how fast the sets grow.
- **The guarantee is conditional.** It holds if every point bound holds. CP gives each point its bound with probability 1−δ. The paper states the coverage per point; it does not work out the probability that all points of a frame, or of a whole run, are within bounds at once, which is lower. This is our reading.
- **Outliers.** The paper argues that outliers do not break exchangeability if they occur the same way in calibration and test, at the price of looser sets. In the Replica run matches are filtered with RANSAC, and outliers are rejected using feature depths and the ground-truth relative pose. A real system has no ground-truth pose for that step.
- **Calibration needs ground truth from the same conditions.** A different sensor, front-end or environment voids the bound without warning.
- **Wrong loop closures.** They can shrink sets onto the wrong answer and lose containment. An empty set reveals some of them, not all.
- **Fixed face directions.** The output polytopes use face directions chosen in advance. The paper does not study how the number of faces trades tightness against runtime.
- **Scope and evaluation.** 3D-3D landmark SLAM only, with no IMU or wheel odometry. The evidence is simulation plus one rendered dataset without loop closure, and the Replica result is shown as figures, with no containment or volume table. The stereo calibration of Step 1 is derived but the experiments use box bounds (simulation) and depth-camera residuals (Replica).

## Questions you might have

**Q. Is the guarantee deterministic or probabilistic?**
Both, depending on where the point bounds come from. The three operations are deterministic: if the input sets contain the truth, the output set does. With bounds from CP, each input set contains the truth with probability at least 1−δ, so the final statement is probabilistic. With hard bounds from a sensor specification the final statement would be deterministic.

**Q. If each point is covered with 99% probability, is the pose covered with 99% too?**
Not necessarily, and the paper does not compute it. A pose set is valid when all the points used for it are within their bounds. With 15 correspondences at δ = 0.01, a simple union bound gives at least 1 − 15·0.01 = 85% for one frame pair, and less over a whole trajectory. This arithmetic is ours. To get 99% for a frame you would have to calibrate with a smaller δ, which makes every set larger.

**Q. Why does solving a relaxed problem not break the proof?**
Because the relaxation is used only to find maxima, and a relaxation can only return a value that is too large. A face placed too far out still encloses the true set. If the method needed a minimum distance or an inner bound, a relaxation would be unsafe. This one-sidedness is also why the sets are conservative.

**Q. Why polytopes and not ellipsoids or plain boxes?**
A polytope is a list of linear inequalities, and the three key facts of the method are linear: a point at a known location transformed by a pose is linear in the 12 pose numbers, a polytope grown by a ball is bounded by the same polytope with shifted faces, and intersecting constraints from many points is just stacking rows. A single polytope over (R, t) also keeps the dependence between rotation and translation, which separate balls lose. A box is a polytope with only six faces, so boxes are a coarse special case.

**Q. Why is the global framework so much tighter in simulation but not on Replica?**
In the simulation the robot re-observes landmarks it registered in the first frames, when its pose set was tiny, and those pin later poses. On Replica features are matched only between consecutive frames, so the global framework cannot fall back on those early, tight landmarks. The paper states that this setting behaves like the ablation of Figure 7(d); the explanation of why is our reading.

**Q. Could I get the same safety by inflating my covariance, say to 5σ?**
The paper does not test that. What it shows is that a 99% ellipsoid from an exact linear-Gaussian posterior missed 9 of 20 poses, so the nominal confidence level was far off. You could inflate until the misses disappear on your test data, but the factor would be empirical and would carry no proof. Our reading is that the two approaches answer different questions: one is tuned to be right on average, the other is built to be right in the worst case allowed by the point bounds.

**Q. What would I need to run this myself?**
A sensor that gives metric 3D points, a front-end that matches them, calibration data with ground truth from the same sensor and environment type, and an SDP solver (the paper names MOSEK). The code is open-source MATLAB. Expect offline use: seconds per frame for mapping and tens of seconds per frame for loop-closure smoothing.

## Practical lens

**Where it fits a parking stack.** As a go/no-go gate before the final parking maneuver. A covariance says "probably within 10 cm". A polytope says "within this region, provided the point bounds hold". Project the pose set onto the ground plane and compare it with the slot clearance. If the worst-case lateral offset and heading error fit inside the margin that the TargetTree-RRT\* path needs, commit. If not, creep forward and collect more landmarks (pillar corners, parking-line corners) until the set shrinks. Polytopes also suit a planner, because they are linear constraints: a conservative collision check can inflate the car footprint by the pose set.

**What would break on a real car.**

- **Runtime.** 9.3 s for forward UQ and 12 s for direct compound per frame is far from an onboard budget.
- **Calibration data.** CP needs errors against ground truth from the same kind of garage, so some runs need a reference localization (an offline LiDAR map or a survey instrument).
- **Wrong correspondences.** Repeated parking-line corners and pillars make wrong matches common. A robust front-end has to come first, or the guarantee means nothing.
- **Growth between loop closures.** In a long aisle the sets could exceed a parking tolerance before the slot.

**What you could try in a week.** A car moves in SE(2), and AVM gives metric bird's-eye points on the ground. Implement only the cheap step, 2D backward UQ with parking-line corners near the slot as landmarks, with CP bounds from logged runs that have reference poses. On held-out runs compare the pose polytope with the covariance from a weighted-GICP AVM SLAM: which is larger, and how often does each contain the reference pose?

**Paper opportunity.** "Guaranteed localization sets for parking": an SE(2), real-time version with AVM landmarks, used as a hard gate and as robust constraints for the final maneuver. With 3 degrees of freedom every SDP is much smaller, so real time looks plausible; that is our estimate and would need to be shown. The work would also have to answer the question this paper leaves open: how to keep the guarantee when outliers are present and no ground truth is available to remove them.

## Key terms

- **Set-membership estimation (SME)**: computing the set of all states consistent with bounded measurement errors.
- **Conformal prediction (CP)**: turns calibration errors into a bound that holds with probability at least 1−δ, with no distribution assumed.
- **Exchangeability**: calibration and test data come from the same process, so their order carries no information; the assumption CP needs.
- **Polytope**: a bounded set {x : Ax ≤ b} with flat faces.
- **Chebyshev center**: the center of the smallest ball that encloses a set.
- **Forward / backward UQ**: from pose set to world-point set / from point sets to pose set.
- **Pose compound**: the set of all products T₁·T₂ for T₁ and T₂ in their sets.
- **Geodesic ball**: all rotations within a given angle of a center rotation.
