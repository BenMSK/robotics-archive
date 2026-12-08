> **TL;DR** Real-time 3D Gaussian Splatting SLAM tracks the camera either with feature matching, which fails on blank walls, or with G-ICP, which fails on flat floors. Spectral GS-SLAM runs G-ICP, checks the eigenvalues of its Hessian at every frame, and adds a cheap ORB-feature pose estimate only along the directions that turn out weak. On the TUM RGB-D "no structure" and "no texture" scenes it is the only real-time method that keeps tracking in both, at 40 FPS (on posters lying on a floor: 7.79 cm error where GS-ICP SLAM has 194.93 cm). The price is some accuracy in ordinary scenes.

| At a glance | |
|---|---|
| **Task** | Keep a real-time 3DGS-SLAM tracker alive both where geometry is missing (a flat floor) and where texture is missing (a blank wall) |
| **Input → output** | RGB-D frames → a camera pose per frame, plus the 3D Gaussian map from an unchanged mapper |
| **Core idea** | Run G-ICP; for every Hessian eigen-direction whose eigenvalue is more than 200 times smaller than the largest, add information from an ORB frame-to-frame pose along that direction only, scaled by a planarity score read from the Gaussians |
| **Tested on** | TUM RGB-D structure/texture sequences, 8 Replica scenes, 3 standard TUM sequences; i9-13900K + RTX 4090 |
| **Headline result** | 100% of poses tracked in both scene types at 40.14 FPS; Photo-SLAM tracks 68.4% and GS-ICP SLAM 41.0% |
| **Code** | Not stated in the paper |

## Why this paper

Imagine a camera looking down at a flat floor covered with posters. There is plenty to see, but geometrically it is one plane. Now imagine a plain white wall with a kink in it: clear geometry, nothing to see. A SLAM system that relies on only one kind of cue fails in one of these two places.

This paper is a small, clean example of a pattern that comes up again and again in robust SLAM: **add a second source of information only where the first one is blind**. Here the first source is geometry (ICP) and the second is image features, but the formula does not care which sensors are behind them.

It also explains a subtle point: a Gaussian map makes ICP degeneracy worse than a plain point cloud does. That matters if a 3DGS map ever goes on the car.

## Before you read

- **3D Gaussian Splatting (3DGS).** The scene is stored as many small 3D Gaussians, soft ellipsoids. Each has a mean (where it is), a covariance (its size and shape), a color and an opacity. Rendering them gives photorealistic images quickly. A mapper thread keeps adjusting the Gaussians so that the renders match the camera images.
- **ICP and G-ICP.** ICP aligns a new scan to the map by repeatedly matching each point to its nearest neighbor and solving for the pose that brings the pairs together. Generalized ICP (G-ICP) matches small local distributions instead of bare points. Each pair is weighted by the inverse of its covariance, so a pair counts most along the direction in which it is most certain.
- **Hessian and degeneracy.** The pose has six unknowns. The pose solve produces a 6×6 matrix H, the Hessian. Its six eigenvectors are six independent motion directions, and each eigenvalue says how much information the matches give about that direction. A near-zero eigenvalue means "the data cannot tell whether the camera moved this way". That is degeneracy.
- **Why a small eigenvalue hurts.** The solver's step along an eigen-direction is the pull of the data in that direction divided by the eigenvalue. Dividing by a tiny number turns a little noise into a large jump. This is the standard Gauss-Newton picture, and it is why a weak direction does not merely stay unknown: it gets filled with noise.
- **Condition number.** The largest eigenvalue divided by the smallest. A large value means some direction is constrained far more weakly than another.
- **ORB features.** Fast keypoints with binary descriptors, used by ORB-SLAM. Matching them between two images gives a relative pose. They need visible texture.

## The problem

The first 3DGS-SLAM systems tracked the camera by rendering the map and comparing it with the image. That is accurate but slow. Real-time systems replaced the tracker with a classical one, and inherited its weakness.

| Tracker | System | Speed in this paper | Where it fails |
|---|---|---|---|
| Dense photometric | SplaTAM, MonoGS | 0.54 and 1.89 FPS | Too slow for a robot |
| ORB features | Photo-SLAM | 31.48 FPS | Blank surfaces: no keypoints, tracking is lost |
| G-ICP on the Gaussians | GS-ICP SLAM | 67.90 FPS | Flat scenes: the Hessian becomes ill-conditioned |

![Figure 1. Left ("No Texture"): on a plain white surface Photo-SLAM (orange) loses tracking early, while the proposed method (blue) follows the ground truth (green). Right ("No Structure"): on posters lying on a flat floor GS-ICP SLAM (red) becomes ill-conditioned and collapses in a corner, while the proposed method follows the loop. (From the paper.)](fig1.jpg)

Figure 1 shows both failures. Note what the two scenes look like: the "no texture" scene is a folded white wall (lots of shape, nothing printed on it), and the "no structure" scene is a set of posters taped to a floor (lots of print, one plane).

**Why a flat floor breaks ICP.** Every surface point has the same normal. Matching the scan to the plane fixes the camera's height above it and its tilt. Sliding along the plane and rotating about its normal leave the fit unchanged, so three of the six directions have almost no information.

**The Gaussian twist.** The mapper refines each Gaussian over many views, and in doing so it squeezes them flat. The paper writes a Gaussian's scale as S = diag(s∥,1, s∥,2, ε): two large extents along the surface, and a thickness ε along the surface normal that the mapper drives toward a minimal value. The covariance is Σ = R S Sᵀ Rᵀ (R is the Gaussian's orientation), so its eigenvalue along the normal is ε², and the information matrix Λ = Σ⁻¹ has the eigenvalue 1/ε² there. G-ICP weights by this information. A flat Gaussian therefore says a great deal about "how far from the plane" and almost nothing about "where on the plane". For example, a Gaussian 1 mm thick and 5 cm wide gives a ratio of 2,500 between the two (toy numbers, not from the paper). When one plane dominates the view, H becomes extremely lopsided.

The authors point out that this flatness is otherwise a good thing: it is what makes ICP sharp in scenes with real structure. So they do not want to remove it.

**The obvious fix does not work.** The authors tried forcing Gaussians to stay thicker, with a minimum scale tied to the depth noise. Tracking and mapping both got worse. The mapper competes with the tracker and spawns more Gaussians to compensate, which degrades the matches.

## Key idea

Leave the map alone and repair the tracker.

1. **Detect** the weak directions from the eigenvalues of the ICP Hessian.
2. **Inject** information from a feature-based pose estimate only into those directions.
3. **Gate** how much to inject with a planarity score that the Gaussians provide almost for free.

Strong ICP directions stay pure ICP. In a normal scene the system should therefore behave like GS-ICP SLAM.

**An analogy.** You are standing on a frozen lake in fog. Your feet tell you exactly how high you are: on the ice. They tell you nothing about where on the lake you are. So you look at the scratches and marks on the ice, and you use them only for the question your feet cannot answer. You do not let the marks overrule your feet about height.

| | GS-ICP SLAM | Photo-SLAM | Spectral GS-SLAM |
|---|---|---|---|
| Main cue | Geometry | Texture | Geometry |
| Second cue | None | None | Texture, only in weak directions |
| Flat, textured scene | Collapses | Works well | Works |
| Structured, blank scene | Works well | Lost | Works well |

## How it works

```flow
1. G-ICP on the Gaussians | Match each Gaussian of the new frame to its nearest map Gaussian and build the 6×6 Hessian H_ICP.
2. Spectral check | Eigen-decompose H_ICP. Direction k is weak if λmax / λk > 200.
3. Planarity score | Read each Gaussian's normal from its thinnest axis and compute a score η from the spread of the visible normals.
4. Feature prior | Estimate a frame-to-frame pose from ORB matches with a robust loss. With too few matches, fall back to "no motion".
5. Inject | Add the prior's information along each weak eigenvector, scaled by a soft gate from the planarity score.
6. Solve and map | Update the pose with the repaired Hessian. The mapper is unchanged.
```

![Figure 2. The pipeline. RGB-D frames enter on the left. In the green box the ICP Hessian is checked: the flat red ellipse stands for a Hessian with almost no information in one direction. In the purple box the feature-matching information (H_prior, blue sphere) is combined with H_ICP, gated by the surface normals of the visible Gaussians (green arrow from the map). The mapping module on the right is untouched. (From the paper.)](fig2.jpg)

In Figure 2, follow the red arrow (the ICP Hessian, drawn as a thin ellipse because it is strong in some directions and empty in one) and the blue arrow (the feature prior, drawn as a round ball because it knows a little about every direction). The method puts the ball inside the ellipse only where the ellipse is thin.

### Step 1: G-ICP on the Gaussians

As in GS-ICP SLAM, each Gaussian is G = {μ, Σ, c, α}: mean, covariance, color, opacity. The same Gaussians serve the mapper and the tracker. Tracking has three small formulas.

Matching. For each source Gaussian of the new frame, with mean μˢ_i, take the nearest map Gaussian:

```
π(i) = argmin over j of ‖ μˢ_i − μᵗ_j ‖²
```

π(i) is simply the index of the map Gaussian paired with source Gaussian i.

Cost. With the pose T = (R, t) being estimated:

```
d_i = μᵗ_π(i) − T · μˢ_i                  (residual)
Σ_i = Σᵗ_π(i) + R · Σˢ_i · Rᵀ            (its uncertainty)
T*  = argmin over T of  Σ_i  d_iᵀ Σ_i⁻¹ d_i
```

d_i is the gap between the two means after moving the new frame by T. Σ_i adds the two Gaussians' covariances (the source one rotated into the map frame). The cost d_iᵀ Σ_i⁻¹ d_i is the Mahalanobis distance: the gap measured in units of its own uncertainty.

A two-line example (toy numbers, not from the paper). A pair on the floor has a standard deviation of 5 cm along the floor and 0.1 cm along the normal. A 2 cm gap along the floor costs (2 / 5)² = 0.16. A 0.2 cm gap along the normal costs (0.2 / 0.1)² = 4. So the solver cares 25 times more about the tiny vertical gap than about a sideways gap ten times as large.

Hessian. Linearize the residual for a small pose change δξ (six numbers: three for translation, three for rotation), d_i(δξ) ≈ d_i + J_i δξ, where the Jacobian J_i says how residual i moves when the pose moves. Then

```
H_ICP = Σ_i  J_iᵀ Σ_i⁻¹ J_i          (a 6×6 matrix)
```

In words: every matched pair adds information about the pose, weighted by how certain the pair is in each direction. Pairs on a floor add a lot about height and tilt and next to nothing about sliding.

### Step 2: Spectral check

H_ICP is symmetric and positive semi-definite, so it can be written as

```
H_ICP = V · diag(λ₁, …, λ₆) · Vᵀ
```

The columns v₁…v₆ of V are six mutually perpendicular directions in pose space, and λ_k is the amount of information along v_k.

The classic LiDAR test, from Zhang et al. (2016), flags direction k when λ_k < τ for a fixed absolute threshold τ. The trouble is that eigenvalues grow with the number of matches and change with scene scale, so one τ does not fit all scenes. This paper uses a ratio instead:

```
direction k is weak   if   λmax / λ_k > τdeg,      τdeg = 200
```

K is the set of weak directions in the current frame. Example with toy eigenvalues (9000, 8000, 6000, 30, 25, 20): the ratios are 1, 1.1, 1.5, 300, 360 and 450, so the last three directions are weak, which is exactly the "slide two ways and spin" pattern of a floor. τdeg = 200 is fixed for every experiment in the paper.

### Step 3: Planarity score

The eigenvalue test says that a direction is weak. The authors add a second measure, computed from the map, to decide how much of the prior to use.

Each Gaussian already stores its three axis lengths, so its normal n_i is simply its thinnest axis. That is an O(1) read per Gaussian. In a point cloud the same normal would need a neighbor search (a kd-tree query) per point. The system then computes the opacity-weighted covariance of the visible normals:

```
C = ( 1 / Σ_i α_i ) · Σ_i  α_i · (n_i − n̄)(n_i − n̄)ᵀ
```

n̄ is the mean normal and α_i the opacity, so solid Gaussians count more than faint ones. C is a 3×3 matrix that describes how the normals are spread. Its eigenvalues are sorted as ℓ₁ ≤ ℓ₂ ≤ ℓ₃, and the planarity score is defined as

```
η ∝ ℓ₃ / (ℓ₂ + ε)
```

The paper describes η as a measure that characterizes the large-scale scene geometry, and its plots show η between 0 and 1: exactly 1.0 for most of the poster-floor sequence, at most about 0.1 on the folded white wall, and mostly between about 0.15 and 0.65 on a cluttered desk (read off Figures 5–7).

What the paper leaves open: the formula is given only up to a proportionality, with no normalization and no rule for mapping the ratio into the 0-to-1 range. The text adds only that "if the planarity ratio is too high, we directly add the entire prior", which suggests a clip at 1. Anyone reimplementing this has to choose a normalization and check it against those three plots. This is our reading.

### Step 4: Feature prior

A lightweight frame-to-frame pose is estimated from ORB matches:

```
T*_prior = argmin over T of  Σ_{i ∈ X}  ρ( ‖ u_i − π(T · P_i) ‖²_Σi )
```

X is the set of matched features, P_i the 3D point of feature i, π(·) the camera projection (the paper reuses the letter π here), u_i the pixel where the feature was actually seen, ‖·‖²_Σi a pixel distance weighted by the feature's uncertainty, and ρ a robust loss that limits the influence of bad matches. In words: find the motion that puts the previous frame's feature points onto the pixels where they are seen now. The paper does not name the robust loss or the matching settings.

The estimate comes with an information matrix Ω_prior (drawn as H_prior in Figure 2). The paper does not spell out how it is computed; presumably it is the Hessian of this reprojection problem (our reading).

If there are too few matches, the estimate is rejected and replaced by "zero motion". The authors prefer this to accepting a wrong RANSAC result.

### Step 5: Inject

This is the heart of the method. For the set K of weak directions:

```
H = H_ICP + Σ_{k ∈ K}  w_k · ( v_kᵀ Ω_prior v_k ) · v_k v_kᵀ
w_k = exp( −α · (1 − η) )            between 0 and 1
```

Read it piece by piece.

- `v_kᵀ Ω_prior v_k` is one number: how much the feature prior knows along the weak direction v_k.
- `v_k v_kᵀ` is a 6×6 matrix that acts only along v_k. For v = (0, 1) in two dimensions it is the matrix with a single 1 in the lower right corner.
- `w_k` is the soft gate. With η = 1 it is exactly 1 and the whole prior goes in. With a lower η, less goes in. The paper does not report α.

Because the eigenvectors are perpendicular to each other, the effect is easy to state: the eigenvalue of each weak direction rises from λ_k to λ_k + w_k · (v_kᵀ Ω_prior v_k), and every other eigenvalue stays exactly as it was. Nothing is added to the strong directions, so the prior cannot disturb what ICP already knows well.

What the gate does, with a toy α = 2 (the paper gives no value): η = 1 gives w = 1; η = 0.65 gives w = exp(−0.7) ≈ 0.50; η = 0.2 gives w = exp(−1.6) ≈ 0.20. So on the desk sequence, where η sits near 0.2, a triggered prior would enter at about a fifth of its strength.

**Why two tests?** The eigenvalue ratio decides whether a direction gets help. The planarity score decides how much. Without the planarity score the injection is a hard switch that depends on the eigenvalues alone, and the ablation shows the result is clearly worse on the flat scenes (Results, below).

### Step 6: Solve and map

The pose update is computed with the repaired H. In the standard Gauss-Newton form (the paper only says H "is used to calculate the update step"), the step is δξ = −H⁻¹ g, where g collects the pulls of all residuals. Along an eigen-direction this is the pull divided by the eigenvalue, which is where the repair acts.

A two-line example (toy numbers). Along a weak direction the pull from noise is 40. With ICP alone the eigenvalue is 20, so the step is 40 / 20 = 2 units of pure noise. After injecting 400, the step is 40 / 420 ≈ 0.1.

The mapper runs exactly as in GS-ICP SLAM. No Gaussian is reshaped for the tracker's sake, which is the point of doing the repair inside the optimizer.

One thing the paper does not show is how the prior's pose estimate enters g. If only H is changed, the weak directions are damped toward "no change" instead of pulled toward the feature estimate. We return to this under Limitations.

## Worked example

**Part 1. The injection on a 2×2 problem.** Toy numbers for illustration, not from the paper. Keep only two directions: z, toward the floor, and x, along the floor.

| Step | Computation | Result |
|---|---|---|
| ICP Hessian | H_ICP = diag(10000, 20) | z strong, x weak |
| Detection | 10000 / 20 = 500 > 200 | x is flagged |
| Feature prior | Ω_prior = diag(300, 400) | It knows x with information 400 |
| Injection, η = 1 | w = 1, add 400 along x | H = diag(10000, 420), ratio 24 |
| Injection, η = 0.5, α = 2 | w = exp(−1) ≈ 0.37, add 147 | H = diag(10000, 167), ratio 60 |

Two things to notice. The prior's 300 along z is never used, because ICP already knows z far better. And the gate does not switch the prior on or off. It scales it.

**Part 2. Three real sequences from the paper.** Figures 5, 6 and 7 use the same layout: the map with the estimated trajectory (blue) and the ground truth (green) on top, then a "Tracking" bar (blue where the prior is active, red where ICP runs alone), then the condition number on a log scale with the threshold of 200 as a red dashed line, then the planarity score.

![Figure 5. The "nostructure near" sequence (posters on a floor). Top: estimated trajectory (blue) against ground truth (green). "Tracking" bar: blue means the prior is active, and it is active for the whole run. Middle: the condition number (purple) stays above the threshold of 200 (red dashed line). Bottom: the planarity score sits at 1.0 for most of the sequence. (From the paper.)](fig3.jpg)

![Figure 6. The "notexture near" sequence (a folded white wall). The "Tracking" bar is red from start to end: the prior never switches on. The condition number stays around 100, under the dashed threshold. The planarity score is 0 for the first half and never rises above about 0.1. (From the paper.)](fig9.jpg)

![Figure 7. The fr1/desk sequence, a normal scene. The "Tracking" bar alternates between blue (prior active) and red (ICP only) because the condition number keeps crossing the threshold. The planarity score is low, so little of the prior is injected each time. (From the paper.)](fig4.jpg)

| | "nostructure near" (Figure 5) | "notexture near" (Figure 6) | fr1/desk (Figure 7) |
|---|---|---|---|
| Scene | Posters on a flat floor | A folded white wall | A cluttered desk |
| Condition number | About 300 to 1,000, always above 200 | Around 100, below 200 | Wanders around 200, crossing it many times |
| Prior | Active in every frame | Never active | Switches on and off repeatedly |
| Planarity score | 1.0 from about frame 100 to 950, then falls to about 0.65 | 0, then about 0.1 from frame 550 to 900 | Peaks near 0.65, then stays around 0.2 |
| Result (ATE) | 7.79 cm, against 194.93 cm for GS-ICP SLAM | 1.55 cm, against 1.55 cm | 3.05 cm, against 3.07 cm |

The values in the middle rows are read from the plots.

The three columns are the three regimes of the method. On the floor, the prior carries the in-plane motion for the whole run and turns a failed run into a tracked one. On the white wall, the detector stays silent, the method is GS-ICP SLAM, and the error is identical. On the desk, the detector fires on and off, but the low planarity score keeps each injection small, and the result is the same as the baseline within 0.02 cm.

**Part 3. When both cues fail.** Near the end of "nostructure far" the camera looks at a bare patch of floor: flat and blank at once.

![Figure 9. Top view of the "nostructure far" trajectory with two camera images. Lower inset: posters on the floor, where features are plentiful. Upper inset: a bare floor with a cable, where there is neither structure nor texture. There the estimate (blue) bunches up in one spot while the ground truth (orange dashed) moves on. (From the paper.)](fig6.jpg)

The feature prior finds too few matches and is set to zero motion, and ICP has no lateral information either. The fused result locks the pose in place. The authors call this a safe pose lock. It is safe only if the camera really stands still: in Figure 9 the ground truth keeps moving while the estimate stays in a knot. This is the "outlier condition" the authors give for the higher error on "nostructure far" (16.85 cm).

## Results

**Setup.** TUM RGB-D "structure vs. texture" sequences (handheld camera, "near" and "far" from the surface, each with a second "val" recording) and, for normal conditions, Replica (synthetic rooms) and three standard TUM sequences. The metric is ATE RMSE in cm: the root-mean-square distance between estimated and true trajectory. "% tracked" is the share of poses whose error stays below 1.0 m. FPS is measured for the whole system, tracker and mapper together. Everything runs on an i9-13900K with an RTX 4090, and baselines use their open-source code with default settings unless their papers already report the number.

**The five systems**

| Method | Tracker | FPS | % tracked |
|---|---|---|---|
| SplaTAM | Photometric | 0.54 | 100 |
| MonoGS | Photometric | 1.89 | 100 |
| Photo-SLAM | ORB | 31.48 | 68.4 |
| GS-ICP SLAM | ICP | 67.90 | 41.0 |
| **Spectral GS-SLAM** | ICP + ORB | 40.14 | 100 |

SplaTAM, MonoGS and Photo-SLAM also refine poses with bundle adjustment or a similar windowed step. GS-ICP SLAM and the proposed method do not.

**"No Structure" (posters on a floor): ATE RMSE in cm**

| Method | near / near val | far / far val |
|---|---|---|
| SplaTAM | 4.49 / 3.65 | 9.49 / 5.32 |
| MonoGS | 11.86 / 5.37 | 4.10 / 3.68 |
| Photo-SLAM | 2.27 / 3.31 | 5.36 / 3.83 |
| GS-ICP SLAM | 194.93 / 197.65 | 116.16 / 143.16 |
| **Spectral GS-SLAM** | 7.79 / 9.66 | 16.85 / 12.96 |

**"No Texture" (blank folded wall): ATE RMSE in cm (X = tracking failed)**

| Method | near / near val | far / far val |
|---|---|---|
| SplaTAM | 2.27 / 2.81 | 4.54 / 4.14 |
| MonoGS | 26.91 / 28.74 | 10.39 / 18.63 |
| Photo-SLAM | X / X | X / X |
| GS-ICP SLAM | 1.55 / 1.10 | 6.07 / 4.53 |
| **Spectral GS-SLAM** | **1.55 / 1.09** | **2.19 / 3.89** |

![Figure 3. Top views of the estimated trajectory (blue) and the ground truth (orange dashed). Rows: Photo-SLAM, GS-ICP SLAM, the proposed method. Left column: "nostructure near", a loop a few meters across. Right column: "notexture far", a path about 4 m long. The red boxes mark the failures: GS-ICP SLAM's estimate stays in a small knot near the start of the loop, and Photo-SLAM stops after a short stretch of the wall. The bottom row follows both paths, with a visible wobble on the loop. (From the paper.)](fig7.jpg)

Figure 3 shows what the numbers mean. Compare the left column from top to bottom: Photo-SLAM's loop lies exactly on the ground truth (2.27 cm), the proposed method's loop wobbles around it (7.79 cm), and GS-ICP SLAM's never leaves the corner (194.93 cm).

**Ablations: ATE RMSE in cm, near / far** (Tables V and VI)

| Configuration | No Structure | No Texture |
|---|---|---|
| Full method | 7.79 / 16.85 | 1.55 / 2.19 |
| Without soft gating (binary) | 7.91 / 22.43 | 1.88 / 2.52 |
| Without planarity score | 18.49 / 75.78 | 1.63 / 2.37 |
| With a minimum Gaussian thickness ("Scale") | 8.24 / 22.64 | 3.58 / 2.57 |
| Feature prior alone | 6.77 / 45.29 | 103.67 / 21.18 |
| Constant-velocity model as prior | 131.18 / 55.87 | 1.68 / 2.43 |

"Scale" forces every Gaussian to keep a minimum thickness tied to the depth noise. Its floor-scene numbers stay far below GS-ICP SLAM's, so this variant apparently keeps the prior and only adds the thickness rule (our reading; the paper does not say). "Feature prior alone" uses the frame-to-frame ORB pose directly as the tracking result. "Constant-velocity model" keeps the injection but replaces the ORB estimate with "the camera keeps moving as it did in the last frame".

**Normal scenes, Replica: ATE RMSE in cm**

| Method | R0 / R1 / R2 | O0 / O1 / O2 / O3 / O4 | Avg. |
|---|---|---|---|
| SplaTAM | 0.29 / 0.35 / 0.28 | 0.49 / 0.21 / 0.31 / 0.34 / 0.57 | 0.36 |
| GS-SLAM | 0.48 / 0.53 / 0.33 | 0.52 / 0.41 / 0.59 / 0.46 / 0.70 | 0.50 |
| MonoGS | 0.48 / 0.36 / 0.34 | 0.44 / 0.52 / 0.23 / 0.16 / 2.53 | 0.58 |
| Point-SLAM | 0.59 / 0.51 / 0.32 | 0.45 / 0.46 / 0.48 / 0.61 / 0.87 | 0.54 |
| Photo-SLAM | not reported | not reported | 0.60 |
| GS-ICP SLAM (reproduced) | 0.15 / 0.16 / 0.11 | 0.19 / 0.12 / 0.16 / 0.18 / 0.21 | 0.16 |
| **Spectral GS-SLAM** | 0.15 / 0.16 / 0.10 | 0.19 / 0.12 / 0.57 / 0.47 / 0.19 | 0.24 |

**Normal scenes, TUM: ATE RMSE in cm**

| Method | fr1/desk | fr2/xyz | fr3/office |
|---|---|---|---|
| SplaTAM | 3.35 | 1.24 | 5.16 |
| MonoGS | 1.48 | 1.45 | 1.50 |
| GS-SLAM | 3.30 | 1.30 | 6.60 |
| Point-SLAM | 4.34 | 1.31 | 3.48 |
| Photo-SLAM | 2.60 | 0.35 | 1.00 |
| GS-ICP SLAM | 3.07 | 1.79 | 2.46 |
| **Spectral GS-SLAM** | 3.05 | 1.75 | 3.82 |

**Map quality on the hard scenes** (Table IV; PSNR in dB and SSIM are better when higher, LPIPS when lower; Photo-SLAM is left out because its tracking failed)

| "No Structure" | PSNR near / far | SSIM near / far | LPIPS near / far |
|---|---|---|---|
| MonoGS | 20.97 / 26.59 | 0.811 / 0.863 | 0.337 / 0.220 |
| SplaTAM | 20.71 / 21.36 | 0.827 / 0.903 | 0.249 / 0.124 |
| GS-ICP SLAM | 18.02 / 18.17 | 0.741 / 0.750 | 0.507 / 0.452 |
| **Spectral GS-SLAM** | 22.61 / 24.62 | 0.768 / 0.867 | 0.260 / 0.163 |

| "No Texture" | PSNR near / far | SSIM near / far | LPIPS near / far |
|---|---|---|---|
| MonoGS | 20.82 / 21.95 | 0.895 / 0.902 | 0.447 / 0.363 |
| SplaTAM | 26.71 / 30.70 | 0.924 / 0.949 | 0.184 / 0.136 |
| GS-ICP SLAM | 27.97 / 28.15 | 0.931 / 0.929 | 0.135 / 0.137 |
| **Spectral GS-SLAM** | 29.19 / 30.32 | 0.948 / 0.942 | 0.138 / 0.127 |

![Figure 4. Rendered views of the finished maps. Rows: ground truth, MonoGS, GS-ICP SLAM, the proposed method. Left two columns: "nostructure near". Right two columns: "notexture far". The red boxes point at MonoGS's color artifacts (cyan and black blotches). GS-ICP SLAM's floor is empty: its tracking failed, so the posters were never mapped. The bottom row reproduces the posters and the wall. (From the paper.)](fig8.jpg)

How to read these numbers:

- **It is the only real-time system that survives both scene types.** Photo-SLAM tracks 68.4% of the poses and GS-ICP SLAM 41.0%.
- **It is not the most accurate on the floor.** On "no structure", pure feature tracking is still about three times more accurate (2.27 against 7.79 cm near, 5.36 against 16.85 cm far), and the slow SplaTAM is also ahead. The authors call this a deliberate trade of local accuracy for robustness.
- **On the white wall it is best or tied for best among all five**, the slow ones included, in all four sequences. On "near" it equals GS-ICP SLAM (1.55 cm), as expected when the prior never triggers.
- **Speed drops from 67.90 to 40.14 FPS** compared with GS-ICP SLAM. That is about 10 ms more per frame (our arithmetic). The paper gives no breakdown of where the time goes.
- **The gain comes from the combination.** The feature prior alone fails on "no texture" (103.67 cm), and a constant-velocity prior fails on "no structure" (131.18 cm). One exception: on "no structure near" the prior alone (6.77 cm) is slightly better than the full method.
- **The planarity score matters most on the hardest case.** Without it, "no structure far" goes from 16.85 to 75.78 cm. Making the gate binary costs less (22.43 cm).
- **Thicker Gaussians are worse in all four columns**, most clearly on "no texture near" (1.55 → 3.58 cm), a scene where ICP does all the work and benefits from flat Gaussians.
- **Ordinary scenes pay a price.** On Replica the average rises from 0.16 to 0.24 cm, because of two rooms (O2: 0.16 → 0.57, O3: 0.18 → 0.47) where the detector triggers briefly. The other six rooms are unchanged to within 0.02 cm. On fr3/office the error rises from 2.46 to 3.82 cm, where the prior switches often.
- **Maps follow the trajectory.** On "no structure near", PSNR is 22.61 dB against 18.02 dB for GS-ICP SLAM. The map is not the best in every cell: MonoGS has a higher PSNR on "no structure far" (26.59 against 24.62 dB) and SplaTAM a higher SSIM on both "no structure" sequences.

![Figure 8. ATE against the threshold τdeg, with each sequence normalized to its own ATE at τdeg = 200. Dashed lines are the sequences that depend on the prior, solid lines the ones dominated by G-ICP. Raising the threshold to 500 or more makes the "no structure" sequences 5 to more than 20 times worse, because the prior stops triggering. Lowering it to 50 or 100 changes little. (From the paper.)](fig5.jpg)

Figure 8 is the sensitivity study for the one threshold. Read off the plot: "no structure near" (purple) is about 10 times worse at τdeg = 500 and about 25 times worse at 1,000; "no structure far" (brown) is already about 2 times worse at 300 and levels off near 5 times. The Replica average and the "no texture far" line stay near 1 across the whole range. "No texture near" (green) rises to almost 2 at 300–500 and then returns to 1, which the paper does not explain. The authors' summary is that failures come from a threshold too high for the mechanism to trigger, not from one set too low. (The legend lists a sequence "fr1/xyz", while Table III reports fr2/xyz.)

## Limitations

- **Small indoor scenes only.** Handheld RGB-D on TUM and Replica. No large spaces, no vehicles, no LiDAR.
- **False triggers cost accuracy** in ordinary scenes, as the Replica and fr3/office numbers show. The text calls the Replica error "marginal" and says the prior is left inactive there, while attributing O2 and O3 to brief threshold crossings. In those two rooms the error roughly triples.
- **A fixed threshold, chosen on this kind of data.** τdeg = 200 is presented as needing no tuning, but Figure 8 shows that the "no structure" results get much worse once it is raised.
- **Missing details.** The paper shows how the prior enters the Hessian, but not how the prior pose enters the right-hand side of the update. Changing only H would just damp the weak directions (our reading). The planarity score is given only up to a proportionality, and α, the robust loss and the minimum number of matches are not reported.
- **No comparison with other degeneracy remedies.** The LiDAR literature on degeneracy-aware ICP is cited but not tested against.
- **A loose survival criterion.** "% tracked" counts a pose as valid up to 1.0 m of error, which is large for a tabletop scene.
- **The claimed benefit in normal scenes is within noise.** The text says fr1/desk "can benefit" from the method, but the difference is 3.05 against 3.07 cm, and no run-to-run spread is given.
- **When both cues fail, the pose is frozen.** The authors suggest adding an IMU.

## Questions you might have

**Q. Why not fuse the feature estimate and ICP in every direction, all the time?**
Because in the directions ICP constrains well, it is far more precise than a frame-to-frame ORB pose, and mixing the two would pull a good estimate toward a noisier one. The numbers point the same way: the feature prior used alone gives 103.67 cm on "no texture near", and even brief triggers on Replica O2 and O3 triple the error. The paper has no "always fuse" ablation, so this is our reading of its evidence.

**Q. Why a ratio of eigenvalues and not an absolute threshold, as in the LiDAR papers?**
An eigenvalue of the Hessian grows with the number of matched pairs and depends on the scale of the scene, so an absolute threshold tuned for one scene misfires in another. Dividing by the largest eigenvalue removes that common factor. A caveat the paper does not discuss: the six directions mix rotation and translation, whose eigenvalues have different units, so the ratio still depends on scene size to some degree (our reading).

**Q. If flat Gaussians cause the problem, why not make them thicker?**
The authors tried it: a minimum thickness proportional to the depth noise. Every number got worse (for example 1.55 → 3.58 cm on "no texture near"). The mapper wants thin Gaussians to render sharp surfaces, so it compensates by spawning more of them, and the nearest-neighbor matches get worse. The thinness is also what makes ICP precise in scenes with real structure.

**Q. Would a simple motion model do as the prior?**
No. Replacing the ORB estimate with a constant-velocity model gives 131.18 cm and 55.87 cm on the two "no structure" sequences. On a floor the weak directions stay weak for the whole sequence, so they need a real measurement; a motion model only repeats the last estimate and its error accumulates. On "no texture" the same variant is fine (1.68 and 2.43 cm) because the prior is hardly used there.

**Q. The white-wall scene has no texture. Why does the method not fail there like Photo-SLAM?**
Because ICP is the main tracker and it is well conditioned on a folded wall. In Figure 6 the condition number stays under 200 and the prior is never switched on, so the missing features are never asked for anything. The feature pipeline is only a helper, and a helper that is not called cannot break the system.

**Q. What would I need to reimplement this?**
GS-ICP SLAM as the base, an ORB extractor and matcher, a robust frame-to-frame pose solver that also returns its information matrix, a 6×6 eigen-decomposition per frame, and the normals of the visible Gaussians. You would have to choose what the paper leaves out: α, the normalization of η, the minimum number of matches, and how the prior pose enters the update. The paper gives no code link.

## Practical lens

**Where it fits a parking stack.** The TUM "no structure" scene is close to a parking deck floor seen by an AVM: lines, arrows and slot numbers on a plane. That is rich texture with no geometry. The takeaway is the injection formula, H = H_main + Σ w (vᵀΩv) v vᵀ. It is a few lines in any Gauss-Newton tracker and it does not care what the two sources are. In AVM SLAM with weighted GICP (Sensors 2023), the weights already decide how much each AVM measurement counts. This paper adds the other question: which directions need help.

**What would break on a real car.**

- **The threshold.** τdeg = 200 was set on tabletop RGB-D data. A registration Hessian in a large parking deck has a different scale, and the ratio compares rotation and translation directions that have different units, so expect to re-tune it.
- **Repetition is not flatness.** Identical pillars and parking lines give a cost with several good minima, not one flat valley. An eigenvalue test cannot see that.
- **The planarity gate.** It relies on flattened Gaussians. With ordinary points one would have to compute normals, or find another cheap scene statistic.
- **Pose lock.** Freezing the pose is acceptable for a handheld camera that pauses. For a moving car it is a silent failure, so the fallback must be wheel odometry, not zero motion.
- **Switching cost.** On fr3/office frequent switching alone raised the error from 2.46 to 3.82 cm. A garage alternates between open deck, ramps and pillar rows, so many switches should be expected.

**What you could try in a week.** Log λmax / λk of the GICP Hessian along one garage loop and mark where it crosses a threshold: open decks, ramps, long aisles. Then add the injection term with wheel odometry as the prior, which needs no feature pipeline, and compare drift with and without it.

**Paper opportunity.** "Direction-selective fusion of AVM texture and geometric registration for parking garages." The floor markings seen by the AVM constrain exactly the in-plane directions (x, y, yaw) that a floor-dominated range scan leaves weak, and a gate decides when to use them. Adding a test for repetitive structure, which this paper lacks, would make it specific to garages.

## Key terms

- **3D Gaussian Splatting (3DGS)**: a scene made of many 3D Gaussians that can be rendered quickly into realistic images.
- **G-ICP**: generalized ICP. It aligns local Gaussian distributions instead of single points.
- **Hessian (information matrix)**: the 6×6 matrix of the pose solve. Its eigenvalues say how well each motion direction is constrained.
- **Condition number**: λmax / λmin of the Hessian. Here a direction is weak when λmax / λk exceeds 200.
- **Degenerate (weak) subspace**: the eigen-directions of the Hessian with little information.
- **Planarity score (η)**: a number between 0 and 1 computed from the spread of the Gaussian normals; it is 1.0 on the poster floor and near 0 on the folded wall.
- **Soft gating**: a weight between 0 and 1 that blends extra information in gradually instead of switching it on or off.
- **ORB features**: fast binary keypoints used by ORB-SLAM. They need visible texture.
