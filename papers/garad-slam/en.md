> **TL;DR** GARAD-SLAM is an RGB-D SLAM system with a 3D Gaussian splatting map that keeps working while people walk through the scene, without any segmentation network. A conditional random field over geometric cues decides which map Gaussians are dynamic, the labels are passed to the tracker's feature points, sparse optical flow rescues wrongly accused points, and dynamic Gaussians are faded out with an opacity penalty before they are deleted. Mean ATE is 0.0194 m on eight TUM walking sequences and 0.0268 m on eight BONN sequences, just ahead of DDN-SLAM (0.0205 m and 0.0300 m) and far ahead of static-world systems (0.34 m and 0.63 m for Photo-SLAM). Rendering quality is shown only in pictures, with no numbers.

| At a glance | |
|---|---|
| **Task** | Dense RGB-D SLAM (camera tracking + a photorealistic map) indoors while people and objects move |
| **Input → output** | RGB-D image stream → camera poses + a 3D Gaussian map of the static scene only |
| **Core idea** | Label map Gaussians, not pixels, as dynamic with a CRF; send the labels to the tracker; recheck with sparse optical flow; penalize the opacity of dynamic Gaussians before pruning |
| **Tested on** | TUM RGB-D fr3/walking (8 sequences) and BONN RGB-D dynamic (8 sequences), on an i9-14900K with an "RTX 4080 Ti" |
| **Headline result** | ATE 0.0194 m (TUM) and 0.0268 m (BONN), against 0.0205 m and 0.0300 m for DDN-SLAM; reported 56.4 FPS tracking |
| **Code** | Not stated; the paper gives no link |

## Why this paper

A car maps a parking garage while other cars pull out and pedestrians cross the aisle. Two things go wrong in a SLAM system that assumes a static world. First, features on the moving objects are matched as if they were fixed, and the estimated pose drifts. Second, the map itself gets dirty: the moving object is baked into it as a smeared ghost.

Classical dynamic SLAM mostly fixes the first problem by throwing away features on detected people or cars. That is not enough for a map made of 3D Gaussians, because such a map is trained to reproduce whole images, people included. This paper is a compact example of how to treat both problems with one decision, made on the map elements themselves, and without a semantic network. That makes it a useful paper even for a team that never builds a Gaussian map: the "label the map point, not the pixel" idea carries over to any landmark map.

## Before you read

- **3D Gaussian splatting (3DGS).** A scene is stored as a large set of soft, coloured ellipsoids ("Gaussians"). Each has a position, a shape and orientation, an opacity and a view-dependent colour (stored as spherical-harmonics coefficients, SH). To render an image, the Gaussians are projected into the camera and blended front to back. The parameters are trained by gradient descent so that rendered images match the real ones.
- **3DGS SLAM.** A SLAM system that builds such a map online while estimating the camera pose. Some systems (SplaTAM, MonoGS) track the camera by comparing rendered and real images. Others (Photo-SLAM) track with classical ORB feature points and use the Gaussians for the map.
- **Why moving objects break it.** Both tracking and mapping assume the world stands still. A feature on a walking person gives a wrong pose constraint. An image with a person in it teaches the map that the person belongs there, and since the person is somewhere else in the next image, the result is a semi-transparent smear called an artifact.
- **Reprojection error and epipolar distance.** Reprojection error is the pixel distance between where a 3D map point should appear, given the camera pose, and where its feature was actually detected. The epipolar constraint says that a static point seen in one image must lie on one specific line in the next image, fixed by the camera motion. The distance from that line is the epipolar distance. Both are small for static points and tend to be large for moving ones.
- **Conditional random field (CRF).** A way to label many items jointly. Each item has its own evidence (the *unary* term), and each pair of items pays a cost if they are similar but receive different labels (the *pairwise* term). The labelling with the lowest total cost wins. A "fully connected" CRF links every pair, with weights that fade as items become less similar.
- **Sparse optical flow.** For a handful of chosen points, find where the small image patch around each point moved between two frames (the Lucas-Kanade method). The result is one 2D displacement vector per point.
- **Gaussian pyramid.** An image-processing term that has nothing to do with 3D Gaussians: the same image at several resolutions, made by repeated blurring and downsampling. Training against the small image first and the full image last is a coarse-to-fine schedule.

## The problem

| Approach | How it handles moving objects | Where it fails (according to the paper) |
|---|---|---|
| Static-world SLAM (ORB-SLAM3, Photo-SLAM, SplaTAM, MonoGS) | It does not | Wrong feature matches or pixel misalignment cause tracking failure; dynamic input leaves artifacts in the map |
| Classical semantic dynamic SLAM | Removes front-end features on detected objects, then pixel-level segmentation | Feature removal fixes tracking only. Pixel-level segmentation on a 3DGS map is costly and may remove static Gaussians by mistake |
| DN-SLAM | Optical flow removes dynamic feature points in the front end | Ignores the rendering artifacts in the back end |
| DDN-SLAM | Detection network + depth segmentation + extra rendering penalties | "Fails to resolve artifacts from multi-view synthesis fundamentally" |
| RoDyn-SLAM, NID-SLAM | Optical-flow masks; drop dynamic rays or complete the background | Limited real-time performance and geometry accuracy; tracking and mapping only loosely coupled |
| Simply pruning Gaussians labelled dynamic | Delete on detection | Irreversible. A wrong label deletes real structure and leaves holes |

The paper's claim is that, to the authors' knowledge, GARAD-SLAM is the first 3DGS-based SLAM system designed specifically for dynamic scenes.

![Figure 1. What the system is for. Top row: two input frames from the BONN dataset with people in view. Bottom row: the scene rendered from GARAD-SLAM's Gaussian map at the same viewpoints. The people are gone and the desk, chair and floor behind them are filled in from other frames. (From the paper.)](fig1.jpg)

Figure 1 shows the goal: the bottom row is not an edited photo, it is a rendering of the map, and the map contains only what stayed still.

## Key idea

Decide "static or dynamic" **once, on the map's Gaussians**, where evidence from many frames accumulates, and let that single decision serve both tracking and mapping.

1. **Label Gaussians with a CRF.** Four geometric cues say how static each Gaussian looks, and similar neighbouring Gaussians are pushed to share a label.
2. **Send the labels forward.** Each Gaussian is tied to a feature point in the tracker. Feature points of dynamic Gaussians are left out of pose estimation.
3. **Give the accused a second hearing.** Sparse optical flow checks every point labelled dynamic. If it moves like the static background, its Gaussian is relabelled static.
4. **Fade, then delete.** Dynamic Gaussians are not removed at once. Their opacity is penalized during map training, and they are deleted only after being labelled dynamic consistently over a window of frames.

**An analogy.** Think of a photographer who wants an empty picture of a busy square and has a tripod and an afternoon. They do not need to recognise what a person is. They notice which patches keep changing between shots, and patches that sit together and behave alike are judged together. A changing patch is not erased immediately; it is first made faint, checked again against how the rest of the scene shifts between shots, and erased for good only if it keeps misbehaving. A bench that was wrongly suspected because someone walked in front of it is restored.

| | Common practice | GARAD-SLAM |
|---|---|---|
| Where the decision is made | On image pixels or front-end features | On the map's Gaussians |
| What it needs | A segmentation or detection network | Geometric cues only |
| Tracking and mapping | Corrected separately | One label feeds both |
| A wrong "dynamic" label | Structure is deleted for good | Time window + optical-flow recovery + soft penalty |

## How it works

```flow
1. Initialize | The first ten frames are assumed static and produce the first Tagged Gaussians.
2. Label Gaussians with a CRF | Four geometric cues give a static probability; similar neighbours are encouraged to share a label.
3. Send labels to the tracker | Feature points tied to dynamic Gaussians are masked out.
4. Recheck with sparse optical flow | A chi-square test against the flow of static points recovers wrongly labelled points.
5. Track the camera | Levenberg-Marquardt minimizes the reprojection error of static Gaussians only.
6. Train the map with a dynamic penalty | Coarse-to-fine rendering loss plus an opacity penalty on dynamic Gaussians; delete only after consistent labels.
```

![Figure 2. The whole system. Left: the RGB-D stream enters the tracking process (optical-flow verification, camera tracking, keyframe decision). Centre top: keyframes and Tagged Gaussians are shared between tracking and mapping. Right: the Gaussian mapping thread (CRF segmentation, initialization, multi-resolution images, mapping). The three dashed boxes zoom in on dynamic removal, optical-flow recovery and the mapping loss; they are enlarged in the next three figures. (From the paper.)](fig2.jpg)

Figure 2 is dense, so the three dashed boxes are shown again, enlarged, in the steps where they belong.

### Step 1: Initialize

The system keeps what it calls **Tagged Gaussians**. A Tagged Gaussian is a map point that carries an ORB-matched feature point `p`, a 3D position `P`, a rotation `r`, a density `σ` and spherical-harmonics colour coefficients `SH`. Because the same object is both a feature for the tracker and a Gaussian for the renderer, a label attached to it is visible to both threads. That is what the paper means by "tight coupling".

For the first ten frames the scene is assumed to be static. The paper's argument is that accumulated error is still minimal there, so the pose is accurate enough to initialize the map.

Our reading: the design looks like Photo-SLAM (ORB-feature tracking plus Gaussian-pyramid map training) with dynamic handling added. The paper does not say so, but in the ablation the "without CRF" variant has exactly Photo-SLAM's average TUM numbers (0.3418 m ATE, 0.1759 m STD).

### Step 2: Label Gaussians with a CRF

In the mapping thread every Tagged Gaussian i gets a label `x_i`: 0 for static, 1 for dynamic. The labels are chosen to minimize one total cost, the Gibbs energy:

```
E(X) = Σ_i ψ_u(x_i)  +  Σ_{i<j} ψ_p(x_i, x_j)
```

- `ψ_u(x_i)` is the unary term: how much Gaussian i's own evidence disagrees with its label.
- `ψ_p(x_i, x_j)` is the pairwise term: the cost when two Gaussians that resemble each other get different labels.
- The second sum runs over every pair, so the graph is fully connected.

In words: pick the labelling that respects each Gaussian's own evidence while keeping look-alike neighbours consistent.

**The unary term.** The paper makes four assumptions about dynamic Gaussians:

| Cue | What a dynamic Gaussian looks like | Why |
|---|---|---|
| Reprojection error | Larger | The point is not where the static map says it is |
| Depth variation | Greater | The object moves toward or away from the camera |
| Number of observations | Fewer | RANSAC rejects it as an outlier in many frames |
| Epipolar distance | Larger | It leaves the line a static point must stay on |

Each cue gets a Gaussian model of its "static" values, and the four are combined into a mixture:

```
P_static(i) = Σ_{k=1…4} π_k · N(x | μ_k, σ_k²)          Σ π_k = 1
ψ_u(x_i)    = − log P_static(i)
```

- `N(x | μ_k, σ_k²)` is a bell curve with mean `μ_k` and variance `σ_k²`: how plausible the measured value of cue k is for a static point.
- `π_k` is the weight of cue k.

In words: turn each cue into "how static does this look?", average the four with weights, and take the negative logarithm so that a likely-static Gaussian is cheap to label static and an unlikely one is expensive.

A small example. Toy numbers for illustration, not from the paper. With equal weights of 0.25:

- A Gaussian on a wall scores 0.9, 0.8, 0.7 and 0.9 on the four cues. P_static = 0.825 and the cost of calling it static is −log 0.825 ≈ 0.19.
- A Gaussian on a walking person scores 0.1, 0.2, 0.3 and 0.05. P_static ≈ 0.16 and the cost is ≈ 1.82, almost ten times higher.

The paper prints only this one formula for the unary term. It does not say what the cost of the "dynamic" label is (presumably the complement), how the means, variances and weights are obtained, or their values.

**The pairwise term.**

```
ψ_p(x_i, x_j) = μ(x_i, x_j) · Σ_m ω_m · k_m(f_i, f_j)

k_1 = exp( − |α_i − α_j|² / 2σ_α²  −  |γ_i − γ_j|² / 2σ_γ² )
k_2 = exp( − |P_i − P_j| / 2σ_P²   −  |p_i − p_j| / 2σ_p² )
```

- `μ(x_i, x_j)` is a Potts model: 1 if the two labels differ, 0 if they agree. So a pair costs something only when it is split.
- `k_1` is a feature kernel. `α` is a Gaussian's average reprojection error and `γ` its number of observations. k_1 is near 1 when two Gaussians have a similar track record.
- `k_2` is a position kernel. `P` is the 3D position and `p` the pixel coordinate. k_2 is near 1 when two Gaussians are close in space and in the image. (The paper prints k_2 without squares on the distances, unlike k_1.)
- `ω_m` are the kernel weights and the σ's set how quickly similarity fades. None of their values are given.

In words: two Gaussians that sit next to each other and have behaved alike should get the same label. One noisy cue on a single Gaussian is outvoted by its neighbours. A two-line example with our own numbers: two Gaussians 5 cm apart on the same jacket have k_2 ≈ 1, so labelling one dynamic and the other static costs the full ω. Two Gaussians 3 m apart have k_2 ≈ 0 and are free to differ.

The CRF follows the fully connected formulation of Krähenbühl and Koltun (the paper's reference [19]), which is known for making inference over all pairs efficient. The paper does not describe the inference procedure itself.

**Do not delete yet.** After labelling, only static Gaussians are optimized. A Gaussian labelled dynamic is kept for a while and its labels over a window of n frames are watched:

```
S_i(i+n) = 1 − (1/n) · Σ_{k=i…i+n} ( 1 − L_i(k) )          "S = 0 means remove"
```

where `L_i(k)` is the label of Gaussian i in frame k. The intent is clear from the text: a Gaussian is deleted only after "prolonged consistent" dynamic labelling, so a single bad frame cannot destroy structure. Taken literally with the paper's own convention (1 = dynamic), however, an always-dynamic Gaussian gives S = 1, not 0. Either the label is flipped inside this formula or the removal condition is. The window length n is not given.

### Step 3: Send labels to the tracker

Once dynamic Gaussians are identified, the system builds a Gaussian mask and maps it back to the front-end feature points "through the Gaussian pyramid network". Feature points tied to dynamic Gaussians are then left out of pose estimation.

![Figure 2, detail: "Remove Dynamic Gaussians & Keypoints". Left image: green feature points cover both the room and the walking person. Right image: after the CRF labels are mapped back, the points on the person are gone and those on the desk and wall remain. The Keyframe and Tagged Gaussians boxes above are what tracking and mapping share. (From the paper.)](fig3.jpg)

In the detail from Figure 2 above, compare the two small images: the walking person carries green dots on the left and none on the right.

The paper gives no further mechanism for the mapping-back. Our reading is that it is mostly bookkeeping: each Tagged Gaussian already stores its feature point, so the label can simply be copied across.

### Step 4: Recheck with sparse optical flow

The CRF makes two kinds of mistakes, and the paper names both. A dynamic point that moves *along* its epipolar line has zero epipolar distance and may be missed. A static point near an object boundary may be labelled dynamic. The second kind is the dangerous one for the map, because deleting a static Gaussian leaves a hole.

The recheck works on the feature points that belong to Tagged Gaussians.

1. Match feature points between frames i and j (2D-2D matches).
2. Choose a set of points considered static and compute the Lucas-Kanade optical flow vector `V_k` of each.
3. Fit a 2D Gaussian to those static flows:

```
μ = (1/n) Σ_k V_k
Σ = 1/(n−1) · Σ_k (V_k − μ)(V_k − μ)ᵀ
```

4. For a point under test, compute how far its flow is from that distribution:

```
χ² = (V_k − μ)ᵀ Σ⁻¹ (V_k − μ)
```

- `μ` is the average flow of the static points: how the background shifted between the two frames because the camera moved.
- `Σ` is the 2×2 covariance: how much static flows scatter around that average, and in which direction.
- `χ²` is the squared Mahalanobis distance: the deviation measured in units of that scatter.

In words: learn what "moving like the background" means from the points we trust, then ask of each suspect whether its motion is statistically indistinguishable from that. The statistic has 2 degrees of freedom and the paper uses the threshold χ²_0.05, which is 5.99 in the standard chi-square table (the paper gives only the symbol). A point below the threshold is marked static and its Gaussian is relabelled static.

A small example. Toy numbers for illustration, not from the paper. The static flows have mean μ = (3, 0) px and covariance Σ = identity (1 px scatter in each direction).

- A suspect with flow (3.8, 0.6): χ² = 0.8² + 0.6² = 1.0. Below 5.99, so it is recovered as static.
- A suspect with flow (9, −2): χ² = 6² + 2² = 40. Far above 5.99, so it stays dynamic.

![Figure 2, detail: "Check Dynamic Gaussians". Left: feature points after CRF masking. Right: the same frame after optical-flow verification. The yellow points are points that had been labelled dynamic and are now recovered as static. (From the paper.)](fig4.jpg)

In this second detail from Figure 2, the yellow dots in the right image are the recovered points. They lie on the room, not on the person.

Two remarks, both our reading. First, as described, the test only moves points from dynamic to static. The overview sentence says it also "further filters" feature points, but no rule for the opposite direction is given. Second, one global Gaussian assumes that all static points have roughly the same flow. That holds when the camera moves little or the scene depth is uniform. With strong parallax, near and far static points flow very differently, Σ becomes wide and the test becomes lenient.

### Step 5: Track the camera

With labels settled, the pose is found by graph-based optimization with the Levenberg-Marquardt algorithm:

```
{R, t} = argmin  Σ_{i ∈ X}  ρ( ‖ p_i − π(R · P_i + t) ‖²_Σ )
```

- `P_i` is a static Gaussian's 3D position and `p_i` the pixel where its feature was detected. X is the set of matched features.
- `R` and `t` are the camera rotation and translation.
- `π` projects a 3D point into the image, `Σ` is the feature's covariance, and `ρ` is a robust kernel that limits the influence of remaining outliers.

In words: this is ordinary feature-based tracking by reprojection error. The only change is which points are allowed in: static Gaussians, including the ones recovered in Step 4.

### Step 6: Train the map with a dynamic penalty

The map is trained with

```
L        = λ_p-ssim · L_p-ssim  +  λ_dyn · L_dyn
L_p-ssim = (1 − λ) · |I_r − I_gt|  +  λ · (1 − SSIM(I_r, I_gt))
L_dyn    = Σ_{i ∈ G_D} α_i²
```

- `I_r` is the rendered image and `I_gt` the real one. The first part of L_p-ssim is the brightness difference; the second rewards structural similarity (SSIM).
- `G_D` is the set of Gaussians currently labelled dynamic and `α_i` is the opacity of Gaussian i.
- The paper's weights are λ_p-ssim = 0.8, λ_dyn = 0.2 and λ = 0.2.

In words: make renderings match the photos, and at the same time push the opacity of every dynamic-labelled Gaussian toward zero.

Why a penalty and not a delete? A two-line example with our own numbers: a dynamic-labelled Gaussian with opacity 0.8 contributes 0.64 to L_dyn and feels a gradient of 2 × 0.8 = 1.6 pushing its opacity down. If the label was wrong and optical flow flips it back to static two frames later, the Gaussian is still there, slightly fainter, and the photometric loss restores it. Had it been pruned, the wall behind it would have to be rediscovered.

The system also prunes Gaussians with low opacity and large size for efficiency, and the paper notes that this ordinary pruning is itself irreversible, which is the reason for the delayed deletion in Step 2.

Rendering follows the standard 3DGS blend:

```
C = Σ_{i=1…N} c_i · α_i · Π_{j<i} (1 − α_j)
```

where `c_i` is the colour from SH, the product is how much light gets past the Gaussians in front, and N is "the number of static Gaussians". So the images used for the loss are rendered from static Gaussians with keyframe poses.

Training is coarse to fine over the image pyramid:

```
for level i = n, …, 1, 0:    minimize L( I_r^i , GP^i(I_gt) )
```

`GP^i(I_gt)` is the real image at pyramid level i. The paper uses three levels (n = 2): the Gaussians are first trained against the smallest image and then against progressively larger ones. Optimization uses stochastic gradient descent.

![Figure 2, detail: the Gaussian mapping branch. Left to right: the Gaussian parameters (r, σ, P, SH) over time steps t_0 … t_n go through blocks labelled Encoder and Decoder, an image is rendered, and it is compared with the real image through the two losses L_p-ssim and L_dyn at the levels of the Gaussian pyramid. The upper render image is an early, blurry result; the lower one is after training. (From the paper.)](fig5.jpg)

The mapping detail of Figure 2 draws "Encoder" and "Decoder" blocks, and the text speaks of a "Gaussian pyramid network". Neither is described further in the paper, so we cannot say what these networks contain.

## Worked example

**Part 1. Three Gaussians in a garage.** Toy numbers for illustration, not from the paper. An RGB-D camera pans past a concrete pillar while a pedestrian walks across the view. Follow three Tagged Gaussians: A on the pillar face, B on the pedestrian's jacket, and C on the pillar's edge, which the pedestrian briefly covers.

| Stage | A (pillar face) | B (jacket) | C (pillar edge) |
|---|---|---|---|
| Four cue scores | 0.9, 0.8, 0.7, 0.9 | 0.1, 0.2, 0.3, 0.05 | 0.3, 0.2, 0.5, 0.6 |
| P_static (equal weights) | 0.825 | 0.16 | 0.40 |
| Unary cost of "static" | 0.19 | 1.82 | 0.92 |
| CRF label, with neighbours | Static | Dynamic | Dynamic (wrong: occlusion spoiled its depth and reprojection cues) |
| Optical flow (background mean (3, 0) px, unit covariance) | not tested | (9, −2) → χ² = 40 | (3.8, 0.6) → χ² = 1.0 |
| After the recheck | Static | Dynamic | **Recovered as static** |
| Used for the pose? | Yes | No | Yes |
| In map training | Photometric loss | Opacity 0.8 penalized; deleted after a full window of dynamic labels | Photometric loss |

B never contributes to the pose and fades out of the map. C would have left a notch in the pillar under "delete on detection"; here it survives.

**Part 2. A real sequence: BONN synchronous2.** This is the row where the gap is largest.

![Figure 4, right half (BONN crowd and synchronous2). Rows from top to bottom: ground-truth frame, Photo-SLAM, SplaTAM, NID-SLAM, DDN-SLAM, GARAD-SLAM. Each image is the map rendered at the viewpoint of the top frame, and the yellow dashed box marks where the people were. In the right column, Photo-SLAM still shows a person and SplaTAM is a blur; the bottom row shows a clean desk and chair. (From the paper.)](fig9.jpg)

| Method | ATE on synchronous2 | What its map shows in Figure 4, right column |
|---|---|---|
| ORB-SLAM3 | 1.3425 m | (no dense map) |
| Photo-SLAM | 1.3229 m | A person baked into the scene |
| SplaTAM | tracking failure | A brown blur |
| NID-SLAM | tracking failure | Dark smears around the chair |
| DDN-SLAM | 0.0194 m | Room visible, grey haze in the box |
| GARAD-SLAM | 0.0069 m | Desk and chair, clean |

The descriptions in the right-hand column are our reading of the picture. The numbers are from Table II. Note the order of magnitude: the two systems that handle dynamics are at centimetre level or below, and the static-world systems are off by more than a metre in a single room.

## Results

**Setup.** Two public RGB-D datasets with moving people. TUM RGB-D fr3/walking: four camera motions (xyz, static, rpy, half) and their validation versions, eight sequences. BONN RGB-D dynamic: crowd, person_tracking, synchronous and balloon, two sequences each. The metric is absolute trajectory error (ATE), reported as RMSE in metres, together with its standard deviation (STD). Baselines are ORB-SLAM3 (classical features), Photo-SLAM and SplaTAM (3DGS, static world), and DDN-SLAM and NID-SLAM (neural implicit, dynamic-aware; NID-SLAM was re-implemented by the authors). "X" means tracking failed. The authors do not compute PSNR or SSIM, because no ground-truth static reconstruction exists for these scenes; rendering is compared by eye.

**Table I: TUM, ATE / STD in metres.** Static-world systems:

| Sequence | ORB-SLAM3 | Photo-SLAM | SplaTAM |
|---|---|---|---|
| walking/xyz | 0.3623 / 0.1855 | 0.2862 / 0.1591 | 0.4216 / 0.2538 |
| walking/xyz val | 0.6514 / 0.4354 | 0.6041 / 0.4025 | 0.8798 / 0.7954 |
| walking/static | 0.1500 / 0.0850 | 0.1127 / 0.0209 | 0.4612 / 0.2883 |
| walking/static val | 0.2856 / 0.0605 | 0.2762 / 0.0615 | 0.7418 / 0.4571 |
| walking/rpy | 0.6058 / 0.2781 | 0.5782 / 0.2687 | X |
| walking/rpy val | 0.3331 / 0.1769 | 0.3258 / 0.1698 | X |
| walking/half | 0.2291 / 0.1013 | 0.2051 / 0.1201 | 0.7321 / 0.6127 |
| walking/half val | 0.3236 / 0.1820 | 0.3458 / 0.2048 | 1.1425 / 1.0410 |
| **Avg.** | 0.3676 / 0.1881 | 0.3418 / 0.1759 | 0.5474 / 0.4310 |

Dynamic-aware systems (best ATE in bold):

| Sequence | DDN-SLAM | NID-SLAM | GARAD-SLAM |
|---|---|---|---|
| walking/xyz | **0.0140** / 0.0085 | 0.0623 / 0.0372 | 0.0155 / 0.0080 |
| walking/xyz val | 0.0132 / 0.0063 | 0.0471 / 0.0146 | **0.0129** / 0.0057 |
| walking/static | 0.0100 / 0.0052 | 0.0581 / 0.0368 | **0.0061** / 0.0027 |
| walking/static val | 0.0113 / 0.0076 | 0.0230 / 0.0089 | **0.0104** / 0.0081 |
| walking/rpy | 0.0390 / 0.0252 | 0.6080 / 0.4107 | **0.0360** / 0.0224 |
| walking/rpy val | 0.0291 / 0.0176 | X | **0.0280** / 0.0184 |
| walking/half | 0.0230 / 0.0132 | 0.6080 / 0.4107 | **0.0229** / 0.0124 |
| walking/half val | 0.0243 / 0.0157 | 0.0821 / 0.0477 | **0.0236** / 0.0139 |
| **Avg.** | 0.0205 / 0.0124 | 0.1861 / 0.1208 | **0.0194** / 0.0115 |

**Table II: BONN, ATE / STD in metres.**

| Sequence | ORB-SLAM3 | Photo-SLAM | SplaTAM |
|---|---|---|---|
| crowd | 0.4244 / 0.3035 | 0.4568 / 0.3514 | 1.945 / 1.182 |
| crowd2 | 0.9257 / 0.5681 | 0.9425 / 0.5735 | 3.582 / 1.9664 |
| person_tracking | 0.6176 / 0.3291 | 0.5715 / 0.2912 | 0.2598 / 0.2883 |
| person_tracking2 | 0.6724 / 0.3254 | 0.6518 / 0.3073 | 0.5117 / 0.4571 |
| synchronous | 0.7824 / 0.4365 | 0.8071 / 0.4536 | X |
| synchronous2 | 1.3425 / 0.4865 | 1.3229 / 0.4695 | X |
| balloon | 0.0592 / 0.0418 | 0.0340 / 0.0166 | 2.4199 / 1.0138 |
| balloon2 | 0.2030 / 0.1377 | 0.2369 / 0.0735 | 1.3569 / 0.0724 |
| **Avg.** | 0.6284 / 0.3286 | 0.6279 / 0.3171 | 1.2594 / 0.6225 |

| Sequence | DDN-SLAM | NID-SLAM | GARAD-SLAM |
|---|---|---|---|
| crowd | **0.0180** / 0.0108 | 0.1804 / 0.1021 | 0.0182 / 0.0091 |
| crowd2 | **0.0230** / 0.0114 | 0.3701 / 0.2559 | 0.0244 / 0.0123 |
| person_tracking | **0.0430** / 0.0171 | 0.1002 / 0.0612 | 0.0462 / 0.0150 |
| person_tracking2 | **0.0380** / 0.0130 | 0.1473 / 0.0988 | 0.0387 / 0.0133 |
| synchronous | 0.0398 / 0.0267 | X | **0.0248** / 0.0207 |
| synchronous2 | 0.0194 / 0.0128 | X | **0.0069** / 0.0038 |
| balloon | **0.0180** / 0.0094 | 0.0355 / 0.0186 | 0.0296 / 0.0119 |
| balloon2 | 0.0410 / 0.0267 | 0.0304 / 0.0177 | **0.0254** / 0.0118 |
| **Avg.** | 0.0300 / 0.0160 | 0.1080 / 0.0693 | **0.0268** / 0.0122 |

![Figure 3, left half (TUM). Top row: ORB-SLAM3. Bottom row: GARAD-SLAM. Columns: walking/xyz, walking/half, walking/static. Black is ground truth, blue the estimate, and each red line joins an estimated position to the true one, so more red means more error. The top row is almost solid red; in the bottom row the red is a thin fringe along the path. The axes of the two rows have different ranges. (From the paper.)](fig6.jpg)

![Figure 3, right half (BONN). Same layout: ORB-SLAM3 on top, GARAD-SLAM below, for person_tracking, crowd and balloon. Again the red error lines fan across the whole plot for ORB-SLAM3 and hug the trajectory for GARAD-SLAM. (From the paper.)](fig7.jpg)

Figure 3 makes the first reading point below visible: with people walking around, a static-world tracker is not slightly worse, it is lost.

**Table III: ablation, average over each dataset, metres.** "w/o Full" is the paper's label for the complete system (CRF + optical flow + back-end mapping).

| Variant | TUM ATE / STD | BONN ATE / STD |
|---|---|---|
| w/o CRF | 0.3418 / 0.1759 | 0.6287 / 0.3183 |
| w/o Flow (CRF only) | 0.0232 / 0.0154 | 0.0306 / 0.0156 |
| w/o Mapping (dynamic points removed in the front end only) | 0.0212 / 0.0125 | 0.0274 / 0.0127 |
| Full | **0.0194 / 0.0114** | **0.0267 / 0.0122** |

**Table IV: speed on fr3/walking/xyz**, in frames per second, on the same GPU.

| | NID-SLAM | DDN-SLAM | SplaTAM | GARAD-SLAM |
|---|---|---|---|---|
| Tracking FPS | 2.7 | 20.5 | 52.6 | **56.4** |
| Mapping FPS | 3.1 | 50.1 | 45.5 | **54.5** |

![Figure 4, left half (TUM walking/xyz val and walking/static). Rows from top: ground-truth frame, Photo-SLAM, SplaTAM, NID-SLAM, DDN-SLAM, GARAD-SLAM. The yellow dashed box marks where a person sat or stood. Photo-SLAM keeps a seated person in the map; SplaTAM, NID-SLAM and DDN-SLAM leave grey or streaky residue there; GARAD-SLAM shows the chair and desk with the least residue (our reading of the picture). (From the paper.)](fig8.jpg)

![Figure 5. The mapping ablation on one frame. Left: the real frame with a person in front of the desk. Middle ("w/o Mapping"): dynamic feature points are removed only in the front end, and a dark ghost stays inside the yellow box. Right ("w/o Full", the complete system): the ghost is gone and the desk edge is visible. (From the paper.)](fig10.jpg)

How to read these numbers:

- **Static-world systems fail outright.** ORB-SLAM3 and Photo-SLAM average 0.34–0.37 m on TUM and 0.63 m on BONN, in rooms a few metres across. SplaTAM fails to track on four of sixteen sequences.
- **Against DDN-SLAM the margin is thin, and on BONN it is mixed.** On TUM, GARAD-SLAM has the lower ATE on 7 of 8 sequences, usually by about a millimetre (for example 0.0229 vs 0.0230 m on walking/half). On BONN, DDN-SLAM is better on 5 of 8 sequences. GARAD-SLAM's lower BONN average comes from three sequences: synchronous (0.0248 vs 0.0398 m), synchronous2 (0.0069 vs 0.0194 m) and balloon2 (0.0254 vs 0.0410 m). DDN-SLAM appears to be earlier work from the same group (its reference lists M. Li and H. Wang among the authors), so this is partly a comparison of a method with its predecessor.
- **The averages for SplaTAM and NID-SLAM count failures as zero.** SplaTAM's TUM average of 0.5474 m is the sum of its six successful sequences divided by eight. Over the six alone it would be about 0.73 m. The same holds for NID-SLAM (0.1861 m printed, about 0.21 m over its seven valid TUM runs) and for both methods on BONN. This flatters the baselines, not the proposed method, but the averages are not comparable as printed. This is our own arithmetic.
- **Some baseline cells look like copy errors.** NID-SLAM has identical values on walking/rpy and walking/half (0.6080 / 0.4107). SplaTAM's STD on BONN person_tracking (0.2883) is larger than its ATE (0.2598), which cannot happen when ATE is an RMSE, and the two SplaTAM STD values 0.2883 and 0.4571 appear in both the TUM and the BONN table. We would not rely on those rows.
- **Almost all of the tracking gain is the CRF.** Removing it sends TUM ATE from 0.0194 m back to 0.3418 m, which is exactly Photo-SLAM's row. Optical-flow verification and back-end handling together are worth about 4 mm (0.0232 → 0.0194 m on TUM, 0.0306 → 0.0267 m on BONN). The full system's averages in Table III differ from Tables I and II in the last digit (0.0267 vs 0.0268 m, 0.0114 vs 0.0115 m).
- **The back end helps the pose a little and the picture a lot.** "w/o Mapping" is only 0.0018 m worse in ATE on TUM, but Figure 5 shows the ghost it leaves in the map.
- **Speed.** 56.4 FPS tracking and 54.5 FPS mapping are measured on one sequence on a desktop i9-14900K and a GPU the paper calls "RTX 4080 Ti". The SplaTAM figure of 52.6 FPS is much higher than we would expect for a system that tracks by iterative rendering; the paper does not say how FPS was measured.
- **Rendering claims are qualitative.** Figures 1, 4 and 5 are the only evidence for "fewer artifacts". There is no number behind them.

## Limitations

The paper has no limitations section. Its only forward-looking statement is that future work will target mobile and lightweight deployment. What we notice:

- **No quantitative map evaluation.** The contribution is partly about rendering quality, and there is no PSNR, SSIM or depth error, not even on the static regions of the images.
- **Not reproducible as written.** The CRF weights and kernel widths, the mixture parameters, the retention window n, how "static points" are chosen for the flow model, and the encoder/decoder in Figure 2 are all unspecified. No code link is given.
- **The retention formula contradicts its own caption** under the paper's label convention (Step 2).
- **The first ten frames must be static.** A system switched on in a busy scene starts with a contaminated map, and the paper does not test this.
- **Only one kind of dynamics.** Both datasets are room-scale, indoor, RGB-D, with people who move most of the time. Objects that stop for a long time, or static objects that start moving, are not discussed.
- **Motion along the epipolar line** is named as a CRF failure case, and the optical-flow step as described only recovers false "dynamic" labels. Missed dynamic points seem to have no second check.
- **One global flow model** for static points ignores parallax (Step 4).
- **Baseline tables have errors and zero-counted failures** (see Results), and no classical dynamic SLAM system (the DynaSLAM family the paper cites) is compared.
- **Runtime is measured on one sequence on a high-end desktop.**

## Questions you might have

**Q. Why not just run a segmentation network and mask out people?**
That is the classical approach, and it works when the moving things belong to known classes. The paper's objections are cost (pixel-level segmentation on every frame) and collateral damage (static Gaussians removed with the mask). A geometric method is also class-agnostic: a balloon or a carried box needs no training data. The price is the reverse case: a person standing still looks static to geometric cues. The paper does not compare against a segmentation-based 3DGS pipeline, so the trade-off is argued, not measured.

**Q. Why put the label on Gaussians and not on pixels or features?**
A Gaussian lives across many frames, so cues such as "average reprojection error" and "number of observations" only exist at that level. And because each Tagged Gaussian is also a tracker feature, one decision cleans both the pose estimate and the map. A pixel mask must be recomputed for every image and knows nothing about history.

**Q. Why penalize opacity when the Gaussian will be deleted anyway?**
Because the label may be wrong, and deletion cannot be undone. The penalty makes a suspected Gaussian contribute less while the evidence is still coming in. If optical flow or later CRF passes clear it, it is still in the map. If it stays dynamic through the whole window, it is removed. Figure 5 and the "w/o Mapping" row show what the back-end treatment adds over front-end removal alone.

**Q. What happens when a moving object stops, or a static object starts to move?**
The paper does not say. Our reading: all four cues measure motion relative to the map, so a person who sits down for a long time will gradually look static and be mapped. A chair that is moved will first produce large reprojection errors and be labelled dynamic at its old place, which is the wanted behaviour, but nothing in the method tracks that the same object has reappeared elsewhere.

**Q. Where does the accuracy really come from?**
From excluding dynamic points from pose estimation, which the CRF does almost alone: 0.3418 m without it, 0.0232 m with it on TUM. The rest of the system refines that by a few millimetres and is mainly there for map quality. Since DDN-SLAM reaches nearly the same ATE with a detection network, the tracking result says that geometric cues plus a CRF can match a learned detector on these datasets.

**Q. Is 56 FPS enough to call it real-time on a robot?**
On the tested desktop, yes for a 30 Hz camera. On an embedded computer, unknown. The number is for one sequence, and the paper itself lists lightweight deployment as future work.

**Q. What would I need to reproduce this?**
An RGB-D camera, an ORB-feature tracker that shares its map points with a Gaussian-splatting mapper (Photo-SLAM is the closest starting point, in our reading), a fully connected CRF solver, and Lucas-Kanade flow. You would have to choose every CRF and mixture parameter yourself and decide how to read the retention rule.

## Practical lens

**Where it fits a parking stack.** Moving cars and pedestrians in parking lots are a well-known pain point, and this is a mapping-side answer to them. The Gaussian map itself is optional for a parking stack. The transferable part is the scoring of *map points*: any landmark-based SLAM keeps, or can cheaply keep, the average reprojection error, the observation count, the depth consistency and the epipolar distance of each landmark. Turning those into a static probability, smoothing it over neighbours and using it to gate both tracking and map updates needs no GPU and no detector. A photorealistic static map of a garage would be a separate benefit, for visualization or as a simulation asset.

**What would break on a real car.**

- **Forward motion.** A car drives mostly straight, and the vehicle ahead in the aisle moves along almost the same direction. That is the "motion along the epipolar line" case the paper names as a CRF blind spot.
- **Parked cars.** In a garage the dominant movable objects are parked. They are static for hours and then leave. Motion cues will map them as structure, and the method has no notion of "static now, movable later".
- **Starting in traffic.** The ten static frames at start-up cannot be guaranteed at a garage entrance.
- **Repetitive structure.** Wrong matches on identical pillars and parking lines also produce large reprojection errors and few observations. The cues cannot tell a mismatch on a static pillar from a moving object, so real structure may be flagged as dynamic.
- **Sensor and scale.** The method needs dense depth. Indoor RGB-D range is short for a garage, and nothing is tested beyond one room.
- **Compute.** The timings are from a desktop GPU.

**What you could try in a week.** Add the four cues as a per-landmark static score to an existing feature-based SLAM run on a garage log with pedestrians and moving cars, without any CRF at first. Plot the score distributions for hand-labelled moving and static landmarks to see whether they separate at all at car speeds. Then add the chi-square flow check and compare ATE with and without masking. This costs a few hundred lines and tells you whether the paper's cues survive outside a room.

**Paper opportunity.** Parking lots have three kinds of things, not two: structure, objects moving now, and objects that are parked but movable. A map that carries this third label is useful twice. For SLAM, parked cars are good short-term landmarks and bad long-term ones. For planning, they are obstacles today whose slots may be free tomorrow. A CRF like this one with an added slot-occupancy prior (a landmark inside a marked parking slot is movable by default) is a small, concrete extension that neither this paper nor its baselines attempt.

## Key terms

- **3D Gaussian splatting (3DGS)**: a scene representation made of coloured, semi-transparent 3D ellipsoids that are projected and blended to render images.
- **Tagged Gaussian**: this paper's map element: a Gaussian tied to an ORB feature point, so tracking and mapping share it and its label.
- **Conditional random field (CRF)**: a model that labels many items jointly from per-item evidence (unary) and pairwise consistency costs.
- **Potts model**: a pairwise cost that is zero when two labels agree and positive when they differ.
- **Epipolar distance**: how far a matched point lies from the line it must be on if the point is static.
- **Sparse optical flow**: the 2D image motion of selected points between two frames, here by the Lucas-Kanade method.
- **Chi-square (Mahalanobis) test**: checking whether a vector is consistent with a Gaussian distribution, using its covariance-scaled squared distance from the mean.
- **Gaussian pyramid**: the same image at several resolutions; used here to train the map coarse to fine.
- **ATE**: absolute trajectory error; the RMSE of position differences between the aligned estimate and ground truth.
- **Artifact (ghost)**: a smeared, semi-transparent remnant of a moving object in a rendered map.
