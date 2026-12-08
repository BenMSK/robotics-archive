> **TL;DR** DROID-SLAM is a visual SLAM system built around one learned loop. A recurrent network looks at pairs of frames and says where each pixel should really land and how much to trust that, and a bundle adjustment layer inside the network turns those hints into camera poses and per-pixel depth. Trained once on synthetic monocular video, the same model averages 2.2 cm error on EuRoC with a single camera, has no failures on EuRoC and TUM-RGBD where ORB-SLAM3 loses track on 6 sequences, and also accepts stereo or RGB-D input without retraining.

> **Why it is a classic:** It was the first learned SLAM system to clearly beat classical ones on standard benchmarks while generalizing across datasets. Its "network proposes, geometry solves" design became the template for later deep SLAM, starting with DPVO from the same group.

| At a glance | |
|---|---|
| **Task** | Visual SLAM: camera trajectory plus a dense 3D map from video |
| **Input → output** | Monocular, stereo or RGB-D video → a pose per frame and an inverse depth map per keyframe |
| **Core idea** | A recurrent network predicts, for every pixel, a correction to its correspondence and a confidence; a differentiable Dense Bundle Adjustment layer turns these into pose and depth updates; the two are trained together |
| **Tested on** | TartanAir (synthetic), EuRoC, TUM-RGBD and ETH3D-SLAM (real), all with one model trained only on TartanAir |
| **Headline result** | EuRoC monocular: 2.2 cm average ATE with no failures (ORB-SLAM3 fails on V203) |
| **Code** | Open source: https://github.com/princeton-vl/DROID-SLAM |

## Why this paper

Classical visual SLAM is accurate when it works, and it fails in ways we all know: the feature tracks are lost in a blurry turn, the optimizer diverges, the drift grows. Before this paper, deep SLAM was sometimes more robust but far less accurate, and it often fell apart on data it was not trained on.

DROID-SLAM got accuracy, robustness and generalization together. For parking SLAM it matters for a second reason. The network's main output besides correspondence is a **per-pixel confidence weight**, which is the learned form of the weighting idea in AVM SLAM with weighted GICP.

It is also a good paper for learning how learning and optimization can be combined. The network never outputs a pose. It only produces measurements and weights, and a classical least-squares solver does the rest. Once you see that split, most later "deep SLAM" papers become easy to read.

## Before you read

- **Optical flow and RAFT.** Optical flow is the 2D motion of every pixel between two images. RAFT is a network that estimates it iteratively: it compares all pixel pairs once (a correlation volume), then a recurrent unit repeatedly looks up "how well does my current guess match?" and corrects the guess. DROID-SLAM reuses RAFT's feature extractor, correlation volume and recurrent unit.
- **Bundle adjustment (BA) and Gauss-Newton.** BA adjusts camera poses and 3D structure together until every 3D point, projected into every image, lands where it was observed. The distance that remains is the reprojection error. Gauss-Newton is the standard way to minimize it: linearize the error around the current estimate, solve one linear system for the update, apply it, repeat.
- **Direct and indirect methods.** Indirect methods (ORB-SLAM) match keypoints and minimize reprojection error. Direct methods (DSO) skip keypoints and minimize brightness differences between pixels.
- **Inverse depth.** Each pixel stores 1/depth. Far points go smoothly to zero, which behaves better in optimization than depth itself.
- **Gauge and scale.** A single moving camera can recover the scene only up to a global rigid motion and an unknown scale. A system must fix these free quantities or the equations have no unique solution.

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| Indirect, classical (ORB-SLAM3) | Detect keypoints, match descriptors, minimize reprojection error | Uses only corners and edges. When matches run out, tracking is lost. |
| Direct, classical (DSO) | Minimize photometric error over pixels | A harder optimization that needs image pyramids, and is sensitive to rolling shutter |
| End-to-end deep (DeepV2D, TartanVO) | A network predicts pose and depth from two to a dozen frames | No loop closure or global BA, so long trajectories drift. Weak on new datasets. |
| Deep with a depth code (BA-Net, DeepFactors) | Optimize a few coefficients of a learned depth basis | Depth is tied to the training data, which hurts generalization |

The numbers show the gap. On EuRoC with one camera, the deep systems DeepFactors, DeepV2D and TartanVO average 0.68–2.04 m of error, where classical ORB-SLAM3 is at a few centimeters. But ORB-SLAM3 fails outright on 1 of 11 EuRoC sequences and on 5 of the 9 TUM-RGBD freiburg1 sequences.

So in 2021 the choice was: accurate but fragile (classical), or sturdy but inaccurate (deep). The paper lists the forms that fragility takes: lost feature tracks, divergence of the optimization, and accumulated drift.

## Key idea

Use the network only for what networks are good at, **finding correspondences and judging how reliable they are**. Leave 3D consistency to a classical solver, and put that solver inside the network so that everything is trained together.

DROID stands for "Differentiable Recurrent Optimization-Inspired Design". It starts from RAFT and changes two things.

| | RAFT | DROID-SLAM |
|---|---|---|
| What is updated | Optical flow | Camera poses and per-pixel depth |
| How many frames | Two | Any number, joined in a frame graph |
| How the update is made | The network outputs it directly | The network outputs a flow correction and a confidence. A Dense Bundle Adjustment (DBA) layer converts them to pose and depth updates. |

**An analogy.** A survey team maps a building. An assistant (the network) walks around with two photos at a time, points at where each spot in one photo shows up in the other, and adds "sure about this one" or "just guessing". The surveyor (bundle adjustment) never looks at the photos. The surveyor only moves the camera positions and the distances until all the assistant's confident pointings agree. Then the assistant looks again from the improved positions and points more precisely. The loop repeats.

![Figure 1. The whole system in one picture. Video goes in (left). The network repeatedly outputs updates to pose and depth (middle). A dense 3D map and the camera trajectory, drawn as cyan camera frames, come out (right). (From the paper.)](fig4.jpg)

Compared with BA-Net, the DBA layer optimizes a depth value for every pixel directly, not the coefficients of a depth basis. And it minimizes a geometric error (pixels) and not a photometric one.

The paper says its method fits neither the direct nor the indirect category. Like direct methods it uses the whole image and needs no keypoint detector. Like indirect methods it minimizes reprojection error, which is a smoother objective than brightness differences and needs no image pyramid.

![Figure 3. Reconstructions from monocular video on datasets the model was never trained on: Tanks & Temples, ScanNet, Sintel and ETH-3D, in the paper's order. Colored points are the dense map, cyan frames are the estimated camera poses. Look at the range: an outdoor building circled by the camera, a small room, a synthetic movie scene, and objects filmed from all around. (From the paper.)](fig6.jpg)

Figure 3 is the paper's picture of generalization. The model was trained only on the synthetic TartanAir dataset, and these are four different datasets.

## How it works

```flow
1. Extract features | Each new image goes through a feature network and a context network. Both output maps at 1/8 resolution.
2. Build the frame graph | Frames that see the same scene are joined by edges. For each edge, a 4D correlation volume compares every pixel pair.
3. Project | With the current poses and depths, compute where each pixel of frame i lands in frame j.
4. Revise | A ConvGRU looks up the correlation there and outputs a flow revision `r` and a confidence `w`.
5. Dense bundle adjustment | Gauss-Newton solves for the pose and depth changes that best satisfy all revised correspondences.
6. Repeat | Steps 3–5 run again with the improved poses and depths, until they stop changing.
7. Run as a SLAM system | A frontend applies the loop to recent keyframes; a backend applies it to all keyframes, which closes loops.
```

**What is being estimated.** For every image t the system keeps two things: a camera pose `G_t` (an element of SE(3), a rotation plus a translation) and an inverse depth map `d_t` with one value per pixel at 1/8 resolution. Nothing else is stored as "the map". The dense point cloud in Figure 1 is just the depth maps placed in space with the poses.

### Step 1: Extract features

**In:** one image. **Out:** two feature maps at 1/8 of the image resolution.

Each image goes through two networks with the same shape: a 7×7 convolution, six residual blocks, and a final 3×3 convolution, with three downsampling stages. (Appendix Figure 8 gives the block widths: 64, 128, 128, 256, 256, 256.)

- The **feature network** outputs 128 numbers per location, with instance normalization. These are used only for matching.
- The **context network** outputs 256 numbers per location, with no normalization. These are fed to the update operator at every iteration, so it knows what kind of image region it is looking at.

For a 384×512 training image, 1/8 resolution is a 48×64 grid, about 3,000 locations. From here on, "pixel" means one location of this grid.

### Step 2: Build the frame graph

**In:** the feature maps of all current frames. **Out:** a graph of frame pairs, and a correlation pyramid for each pair.

The **frame graph** has one node per frame. An edge (i, j) means that images i and j overlap, so pixels of i can be found in j. The graph is not fixed: after poses and depths are updated, visibility is recomputed and edges are added or removed. When the camera returns to a place it mapped before, a long-range edge is added between the new frame and the old one. That is all loop closure is in this system.

For each edge, the **correlation volume** (the paper's equation 1) is

```
C_ij[u1, v1, u2, v2] = ⟨ g(I_i)[u1, v1],  g(I_j)[u2, v2] ⟩
```

`g(I_i)[u1, v1]` is the feature vector of frame i at location (u1, v1), and ⟨·,·⟩ is a dot product. In words: one similarity score for every pair "location in frame i, location in frame j". With 48×64 locations per frame that is about 3,000 × 3,000 ≈ 9.4 million scores per edge. As in RAFT, the last two dimensions are average-pooled to make a 4-level pyramid, so matches can be examined at coarse and fine resolution.

A **lookup operator** `L_r` reads this volume. Given a position in frame j for each pixel of frame i, it returns the scores in a small grid of radius r around that position, with bilinear interpolation, at each pyramid level, and concatenates them. This is how the network "looks" at an image: it never sees pixels again, only how well its current guess and the neighboring positions match.

### Step 3: Project

**In:** poses G and inverse depths d. **Out:** for each edge (i, j), the position `p_ij` in frame j of every pixel of frame i.

```
p_ij = Π_c( G_ij ∘ Π_c⁻¹(p_i, d_i) )        with   G_ij = G_j ∘ G_i⁻¹        (equation 3)
```

Read it from the inside out. `Π_c⁻¹(p_i, d_i)` lifts pixel `p_i` to a 3D point using its inverse depth. `G_ij` is the relative pose from camera i to camera j and moves the point into camera j's frame. `Π_c` projects it onto image j. The appendix gives the pinhole formulas, with focal lengths f_x, f_y and principal point c_x, c_y:

```
Π_c(X, Y, Z)   = ( f_x · X/Z + c_x ,  f_y · Y/Z + c_y )
Π_c⁻¹(p, d)    = ( (p_x − c_x)/f_x ,  (p_y − c_y)/f_y ,  1 ,  d )
```

The second line is a homogeneous point: (x, y, 1, d) stands for the 3D point (x/d, y/d, 1/d). (The appendix prints c_y in the first row of Π_c where c_x is meant; an evident typo.)

A numeric example (toy numbers, not from the paper). Take f_x = f_y = 320, c_x = 256, c_y = 192. A pixel at (288, 192) has inverse depth 0.5, a depth of 2 m.

- Lift: ((288 − 256)/320, 0, 1, 0.5) = (0.1, 0, 1, 0.5), the 3D point (0.2, 0, 2.0) m.
- Move: camera j is 0.2 m to the right of camera i with no rotation, so in camera j the point is at (0.0, 0, 2.0).
- Project: (320 × 0/2 + 256, 192) = (256, 192). The pixel moved 32 px to the left.

Now repeat with a depth of 4 m. The point is (0.4, 0, 4.0), in camera j (0.2, 0, 4.0), and it projects to (272, 192): it moved only 16 px. This is parallax: the same camera motion shifts near pixels more than far ones. It is why observed pixel motion can tell the solver about depth. It also shows a limit that the appendix makes explicit: the derivative of `p_ij` with respect to depth is proportional to the translation between the two cameras. With pure rotation, depth has no effect on where a pixel lands, so it cannot be estimated.

### Step 4: Revise

**In:** the positions `p_ij`, the correlation volume, context features, and a hidden state per edge. **Out:** a revision `r_ij` and a confidence `w_ij` for every pixel of every edge.

This is the learned core, the **update operator**: a 3×3 convolutional GRU. A GRU is a recurrent unit with a memory (the hidden state h) that is carried from one iteration to the next. "Convolutional" means the memory is itself an image-shaped map.

![Figure 2. The update operator, unrolled for two iterations. Bottom lines: poses G and depths d. White box: the projection of Step 3, which gives p_ij. Orange circle L_r: the lookup into the correlation volume C_ij at those positions. Blue box: the ConvGRU with hidden state h_ij. It outputs a revision r_ij, which is added to p_ij to give the target p*_ij, and a confidence w_ij. Green box: the DBA layer, which turns targets and confidences from all edges (the "×|E|" stack) into updates of G and d. (From the paper.)](fig1.jpg)

Follow Figure 2 from the bottom left. One iteration does the following.

1. **Inputs.** Three things are gathered for each edge. Correlation features looked up around `p_ij` tell the network about visual similarity near its current guess. The flow that the current camera motion implies, `p_ij − p_j`, lets it use smoothness of the motion field where appearance is ambiguous. The residual left by the previous bundle adjustment gives feedback from the last iteration.
2. **GRU.** Correlation and flow features each pass through two convolution layers and enter the GRU. Context features are added too. The GRU updates its hidden state.
3. **Global context.** The GRU only sees a small neighborhood. So the hidden state is also averaged over the whole image and fed back as an extra input. The paper's reason: wrong correspondences caused by large moving objects can degrade the system, and the network needs to recognize and reject them. A small receptive field cannot see that a whole region moves inconsistently.
4. **Outputs.** Two convolution layers on the hidden state give each head (Figure 9 below): a revision `r_ij` with two numbers per pixel, and a confidence `w_ij`, also two numbers per pixel (one for x, one for y) passed through a sigmoid, so each lies between 0 and 1. The corrected target is

```
p*_ij = p_ij + r_ij
```

In words: "geometry says this pixel lands at `p_ij`; looking at the images, I think it really belongs `r_ij` further, and here is how sure I am in each direction".

![Figure 9. The update operator in detail. Left: three inputs. Correlation features pass through two 3×3 convolutions, flow features through a 7×7 and a 3×3 convolution, and context features go in directly. Center: the 3×3 ConvGRU with 128 channels. Right: two small heads on the hidden state, one giving the revision r (2 channels) and one giving the confidence w (2 channels, then a sigmoid). (From the paper.)](fig10.jpg)

The network makes two more predictions from the hidden states pooled over all edges that share the same source frame i: a per-pixel **damping factor** λ for the solver (made positive with a softplus), and an 8×8 **mask** used to upsample the inverse depth map to full resolution.

Why predict a flow revision and not the pose update itself? The paper states the choice: "Instead of predicting updates to the depth or pose directly, we instead predict updates in the space of dense flow fields." The geometry is then handled exactly by the next step, not approximated by network weights.

### Step 5: Dense bundle adjustment

**In:** targets `p*_ij` and confidences `w_ij` for all edges. **Out:** an update Δξ for every pose and Δd for every depth.

The DBA layer defines one cost over the whole frame graph (equation 4):

```
E(G′, d′) = Σ_(i,j)  ‖ p*_ij − Π_c( G′_ij ∘ Π_c⁻¹(p_i, d′_i) ) ‖²_Σij        with   Σ_ij = diag(w_ij)
```

In words: find new poses G′ and depths d′ so that the reprojected pixels land on the corrected targets, and count each pixel's error in x and in y according to its confidence. A pixel with w near zero is ignored.

The layer linearizes this cost and takes one Gauss-Newton step. The linear system has a special shape (equation 5):

```
[ B   E ] [ Δξ ]   [ v ]
[ Eᵀ  C ] [ Δd ] = [ w ]

Δξ = [ B − E C⁻¹ Eᵀ ]⁻¹ ( v − E C⁻¹ w )
Δd = C⁻¹ ( w − Eᵀ Δξ )
```

B is the block for poses, C the block for depths, E couples them, and v, w are the right-hand sides (this w is not the confidence; the paper reuses the letter). The key fact: every term of equation 4 contains a single depth variable, so C is **diagonal**. Inverting a diagonal matrix is just dividing by each entry. The two formulas use that: first eliminate the depths to get a small system in the poses only (the Schur complement), solve it, then recover every depth by one division. The predicted damping factor λ is added to the depth block.

How much this saves, with toy sizes: 5 keyframes at 48×64 have 15,360 depth variables and 30 pose variables. Solved naively, that is a 15,390-dimensional system. With the Schur complement it is 15,360 divisions plus one 30×30 system.

A tiny worked case (toy numbers), with one pose variable and two depths: B = 4, E = (1, 2), C = diag(2, 4), v = 6, w = (2, 4).

- Reduced system: B − E C⁻¹ Eᵀ = 4 − (1²/2 + 2²/4) = 2.5, and v − E C⁻¹ w = 6 − (1×2/2 + 2×4/4) = 3. So Δξ = 3 / 2.5 = 1.2.
- Back-substitute: Δd = ((2 − 1×1.2)/2, (4 − 2×1.2)/4) = (0.4, 0.4).

The updates are then applied (equation 2):

```
G ← Exp(Δξ) ∘ G            d ← d + Δd
```

Poses are updated on the SE(3) manifold: Δξ is a small 6-vector (3 for rotation, 3 for translation) and `Exp` turns it into a rigid motion that is composed with the old pose. Depths are plain numbers and are simply added.

Because every operation here is differentiable, the DBA layer is part of the network's computation graph. During training, the error in the final poses flows back through the solver into the weights that produced `r` and `w`. The network is therefore not trained to predict good optical flow; it is trained to predict the revisions and confidences that give good poses after bundle adjustment.

### Step 6: Repeat

**In:** updated poses and depths. **Out:** better poses and depths.

Steps 3 to 5 form one application of the update operator. With the new G and d, the projection `p_ij` moves closer to the true correspondence, the lookup reads a different part of the correlation volume, and the next revision is smaller. The paper describes the intended behavior as convergence to a fixed point: the sequence of poses and depths should settle on the true reconstruction, where the network has nothing left to revise.

![Figure 5. What the network predicts for two keyframes. From left: image, depth, optical flow, confidence in x, confidence in y. Top row, an indoor corridor: the x-confidence (fourth panel) is high, shown in red, on vertical structures and the y-confidence (fifth panel) on horizontal ones, while the blank wall gets low weight in both. Bottom row: a textured stone wall gets high confidence in both directions, the sky none. (From the paper.)](fig2.jpg)

Figure 5 shows what the confidence has learned. Nobody told the network that a vertical edge only constrains horizontal motion. It discovered that through the pose loss.

### Step 7: Run as a SLAM system

**In:** a video stream. **Out:** poses for all frames and depth for all keyframes, in real time.

At inference the update operator is wrapped into a system with two threads that run asynchronously.

| Part | What it does |
|---|---|
| Initialization | Collect frames until there are 12. A frame is kept only if the optical flow from the previous kept frame exceeds 16 px (estimated with one update iteration). Then link keyframes within 3 time steps of each other and run 10 update iterations. |
| Frontend | For each new frame: extract features, add edges to its 3 nearest keyframes by mean optical flow, initialize the pose with a linear motion model, and run several update iterations on the recent keyframes. The first two poses are fixed to remove the gauge freedom. Then remove one keyframe: a redundant one if the flow distances show one, otherwise the oldest. |
| Backend | Global bundle adjustment over the entire history of keyframes. Each time, rebuild the frame graph from scratch (below), then apply the update operator to the whole graph, "often consisting of thousands of frames and edges". |

**How the backend finds loops.** It computes an N×N matrix of flow distances between all pairs of keyframes. First it adds edges between keyframes adjacent in time. Then it picks further edges in order of increasing flow, that is, the pairs that look at the most similar views first. Each time it picks an edge (i, j), it suppresses the neighboring edges (k, l) within a Chebyshev distance of 2, meaning max(|i − k|, |j − l|) ≤ 2. For example, after picking (10, 50), the pairs (11, 50), (10, 52) and (12, 51) are skipped. This spreads the edges out instead of spending them all on one cluster of near-identical pairs. A pair of keyframes far apart in time but with small flow distance is a loop closure, and it is treated like any other edge.

**Engineering details that make it fit.**

- Storing all correlation volumes for thousands of edges would exceed GPU memory, so the system uses RAFT's memory-efficient variant, which computes the needed correlations on demand.
- During training the DBA layer is written in PyTorch for automatic differentiation. At inference a custom CUDA kernel exploits the block-sparse structure and solves the reduced pose system by sparse Cholesky decomposition.
- Full bundle adjustment is done only on keyframes. Poses of the frames in between are recovered afterwards by motion-only bundle adjustment against neighboring keyframes, and accuracy is evaluated on the full trajectory, not only keyframes.

**Stereo and RGB-D without retraining.** Because the sensors enter only through the DBA cost, they can be changed at test time.

| Input | What changes |
|---|---|
| Stereo | Left and right images are both added as frames, so there are twice as many. Their relative pose is fixed in the DBA layer. Edges between the two cameras carry the stereo information. |
| RGB-D | Depth stays a variable, because sensor depth is noisy and has holes. One term is added to equation 4 that penalizes the squared difference between the measured and the estimated inverse depth. |

### Training

The network is trained only on the synthetic TartanAir dataset, with monocular input.

| Setting | Value |
|---|---|
| Training example | A 7-frame video clip |
| How clips are chosen | Paths through a precomputed frame-to-frame flow-distance matrix, so that the average flow between neighbors is 8–96 px. Pairs with less than 50% overlap are never neighbors. |
| Unrolling | 15 update iterations |
| Schedule | 250k steps, batch size 4, resolution 384×512 |
| Compute | 1 week on 4 RTX 3090 GPUs |

The clip rule matters: frames that are too close give tiny motion and teach nothing about depth, and frames that are too far apart cannot be matched.

**Two losses, applied after every one of the 15 iterations.**

```
L_pose = Σ_i ‖ Log( T_i⁻¹ · G_i ) ‖₂
L_flow = average distance between the flow implied by predicted (G, d) and by ground-truth (G, d)
```

`T_i` is the ground-truth pose and `G_i` the prediction; `T_i⁻¹ · G_i` is the leftover rigid motion between them, and `Log` turns it into a 6-vector whose length is the error. The flow loss, applied to adjacent frames, supervises depth and pose together through the pixel motion they imply. Later iterations get exponentially larger weights (γ = 0.9), so the network is pushed hardest to get the final answer right while still being guided early on.

**Removing gauge freedom.** A monocular network can only recover the trajectory up to a similarity transform (rotation, translation and scale). One could use a loss that ignores that transform, but the free directions would still make the linear system badly conditioned and the gradients unstable. The paper's fix is to set the first two poses of each training clip to their ground-truth values. The first pose removes the 6 degrees of gauge freedom. The second fixes the scale, because it sets the true distance between two cameras.

## Worked example

**Part 1. One pixel, one iteration.** Toy numbers for illustration, not from the paper. A car drives down a garage aisle. The pixel sits on a vertical pillar edge in keyframe i.

| Step | What happens | Numbers |
|---|---|---|
| Project (Step 3) | The current pose and depth say the pixel lands in frame j at | (112.0, 60.0) |
| Look up (Step 4) | The correlation is highest 3 px to the right. Along the edge, every position matches equally well. | |
| Revise (Step 4) | The ConvGRU outputs a revision and a confidence | r = (+3.0, +0.4), w = (0.9, 0.05) |
| Target | Corrected correspondence | p\* = (115.0, 60.4) |
| DBA (Step 5) | This pixel's term in equation 4 is 0.9 × 3.0² + 0.05 × 0.4² = 8.1 + 0.008. It pulls hard in x and barely in y. Thousands of pixels vote the same way. | Pose and depths shift |
| Next iteration | The pixel now projects to (114.7, 60.1). Its term is 0.9 × 0.3² + 0.05 × 0.3² ≈ 0.09. | r shrinks to about (+0.3, 0) |

Two things to notice. The low y-confidence is the **aperture problem**: an edge tells you about motion across it, not along it, and Figure 5 shows the network has learned this. In the cost, the 0.4 px disagreement in y contributed 0.008 while the 3 px in x contributed 8.1, a thousand times more. And a pixel on a car that drives past would get w near zero in both directions, so the solver ignores it.

**Part 2. A real row: what the backend buys on EuRoC** (monocular ATE in meters, from Table 3).

| Sequence | ORB-SLAM3 | DROID, odometry only | DROID, full |
|---|---|---|---|
| MH04 | 0.138 | 0.399 | 0.043 |
| V102 | 0.015 | 0.165 | 0.012 |
| V203 | fails | 0.204 | 0.014 |
| Average of 11 | — | 0.186 | 0.022 |

"Odometry only" is the frontend alone. Adding the backend, which re-links all keyframes that see the same place and runs global BA, cuts the average error by a factor of about 8. The learned update operator is the same in both columns. What changes is how many edges of the frame graph it is applied to.

Notice also the first column against the second: as pure odometry, DROID is worse than ORB-SLAM3 on every sequence that ORB-SLAM3 completes. The accuracy of the full system comes from global optimization, the same lesson as mid-term and long-term data association in ORB-SLAM3. What the learned frontend adds is that it does not fail (V203).

## Results

All results come from **one model**, trained on synthetic monocular video. The metric is the absolute trajectory error (ATE), the position error after aligning the estimated trajectory with ground truth. "Fails" means the method lost track.

**TartanAir (synthetic), monocular ATE in m on the eight "Hard" test sequences**

| Sequence | ORB-SLAM / TartanVO | DROID-SLAM |
|---|---|---|
| MH000 | 1.30 / 4.88 | 0.08 |
| MH001 | 0.04 / 0.26 | 0.05 |
| MH002 | 2.37 / 2.00 | 0.04 |
| MH003 | 2.45 / 0.94 | 0.02 |
| MH004 | fails / 1.07 | 0.01 |
| MH005 | fails / 3.19 | 1.31 |
| MH006 | 21.47 / 1.00 | 0.30 |
| MH007 | 2.73 / 2.04 | 0.07 |
| Average | — / 1.92 | 0.24 |

DeepV2D, retrained on TartanAir, averages 5.03 m. On the ECCV 2020 SLAM competition test set, the score (a normalized relative pose error over segments of 5 to 40 m) is 0.129 monocular and 0.047 stereo, against 0.340 and 0.119 for the best earlier entry, SuperGlue + SuperPoint + COLMAP. That is 62% and 60% lower.

**EuRoC monocular, ATE in m (no fine-tuning)**

| Sequence | ORB-SLAM3 / DSM | DROID odometry only / full |
|---|---|---|
| MH01 | 0.016 / 0.039 | 0.163 / 0.013 |
| MH02 | 0.027 / 0.036 | 0.121 / 0.014 |
| MH03 | 0.028 / 0.055 | 0.242 / 0.022 |
| MH04 | 0.138 / 0.057 | 0.399 / 0.043 |
| MH05 | 0.072 / 0.067 | 0.270 / 0.043 |
| V101 | 0.033 / 0.095 | 0.103 / 0.037 |
| V102 | 0.015 / 0.059 | 0.165 / 0.012 |
| V103 | 0.033 / 0.076 | 0.158 / 0.020 |
| V201 | 0.023 / 0.056 | 0.102 / 0.017 |
| V202 | 0.029 / 0.057 | 0.115 / 0.013 |
| V203 | fails / 0.784 | 0.204 / 0.014 |
| Average | — / 0.126 | 0.186 / 0.022 |

Averages of the other methods in the same table: DeepFactors 2.040, DeepV2D 1.298 (1.173 when retrained on TartanAir), TartanVO 0.680, DSO 0.601.

**EuRoC stereo, ATE in m (appendix Table 5)**

| Sequence | ORB-SLAM3 | DROID-SLAM |
|---|---|---|
| MH01 | 0.029 | 0.015 |
| MH02 | 0.019 | 0.013 |
| MH03 | 0.024 | 0.035 |
| MH04 | 0.085 | 0.048 |
| MH05 | 0.052 | 0.040 |
| V101 | 0.035 | 0.037 |
| V102 | 0.025 | 0.011 |
| V103 | 0.061 | 0.020 |
| V201 | 0.041 | 0.018 |
| V202 | 0.028 | 0.015 |
| V203 | 0.521 | 0.017 |
| Average | 0.084 | 0.024 |

**TUM-RGBD freiburg1, monocular ATE in m**

| Sequence | ORB-SLAM3 / DeepFactors | DROID-SLAM |
|---|---|---|
| 360 | fails / 0.159 | 0.111 |
| desk | 0.017 / 0.170 | 0.018 |
| desk2 | 0.210 / 0.253 | 0.042 |
| floor | fails / 0.169 | 0.021 |
| plant | 0.034 / 0.305 | 0.016 |
| room | fails / 0.364 | 0.049 |
| rpy | fails / 0.043 | 0.026 |
| teddy | fails / 0.601 | 0.048 |
| xyz | 0.009 / 0.035 | 0.012 |
| Average | — / 0.233 | 0.038 |

The paper calls this dataset "notoriously difficult" for monocular methods because of rolling shutter, motion blur and heavy rotation. Other averages: DeepTAM 0.116 (it uses RGB-D), TartanVO 0.206 (it uses ground truth for scale), DeepV2D 0.375.

**ETH3D-SLAM, RGB-D**

| Method | AUC, train / test |
|---|---|
| ORB-SLAM2 | 156.10 / 104.28 |
| BAD-SLAM | 280.05 / 153.47 |
| **DROID-SLAM** | **340.42 / 207.79** |

The AUC is the area under the curve of Figure 4, so it rewards both low error and few failures.

![Figure 4 (right). ETH3D-SLAM: how many sequences each method tracks with an error below the value on the x-axis. DROID-SLAM (blue) reaches 30. BAD SLAM (orange) stops at 19. Note that below about 0.5 cm the orange curve is above the blue one: where BAD SLAM works, it is slightly more precise. (From the paper.)](fig3.jpg)

**Ablations** (TartanAir validation split; the paper gives them as plots only, so the values below are read off the plots).

![Figure 6 (left). Fraction of runs with ATE below the x value; higher is better. Black is monocular, blue is stereo; dashed is the frontend alone ("local"), solid is with global optimization ("full"). Solid is above dashed in both colors, and blue is above black. (From the paper.)](fig7.jpg)

![Figure 6 (right). The same kind of curve for different numbers of keyframes in the frontend. One keyframe (blue dashed) is clearly worst. Three, five and eight are close together. The paper uses five (solid red). (From the paper.)](fig8.jpg)

![Figure 7 (left). With global pooling of the hidden state in the GRU (black) and without (blue). At 1 m the black curve is at about 0.94 and the blue one at about 0.78. (From the paper.)](fig5.jpg)

![Figure 7 (right). The full method (blue) against RAFT + BA (black): a network trained on optical flow only, with bundle adjustment applied at test time. Note the x-axis goes to 10 m. The black curve stays near zero until about 4 m and reaches only about 0.1 at 10 m. (From the paper.)](fig9.jpg)

How to read these numbers:

- **Against ORB-SLAM3 on EuRoC, monocular:** 43% lower error on the 10 sequences where ORB-SLAM3 succeeds (0.023 against 0.041 m, our calculation), plus the one it fails. ORB-SLAM3 is still slightly better on one of them, V101.
- **The stereo "71%" depends on one sequence.** ORB-SLAM3's 0.084 m average includes its 0.521 m on V203. On the other ten sequences the averages are 0.040 and 0.025 m (our calculation), a 37% reduction. ORB-SLAM3 is better on MH03 and V101.
- **"82%" and "83%" are against methods with zero failures.** On EuRoC that is DSM (0.126 m), on TUM-RGBD it is DeepFactors (0.233 m). The strongest classical systems are excluded from these two figures because they fail somewhere.
- **Robustness is the headline.** Zero failures on TartanAir, EuRoC and TUM-RGBD. On ETH3D, 30 of 32 sequences against 19 for the next best.
- **Global optimization does most of the accuracy work.** Odometry only: 0.186 m. Full: 0.022 m. Figure 6 (left) shows the same for both monocular and stereo.
- **The BA layer must be in training.** Training on optical flow alone and applying BA only at test time ("RAFT + BA") gives a system the paper calls "unstable and prone to failure" (Figure 7, right). Good flow is not the same as flow that is good for bundle adjustment.
- **Global context helps.** Without it, fewer runs reach any given accuracy (Figure 7, left).

**Compute.** Real time needs two RTX 3090 GPUs, one for tracking and local BA, one for global BA and loop closure. On EuRoC the system averages 20 fps at 320×512 while skipping every other frame, and on TUM-RGBD 30 fps at 240×320, again skipping every other frame; the reported accuracies were obtained in these settings. On TartanAir, with much faster camera motion, it reaches only 8 fps, which is still 16 times faster than the two best competition entries (they run 40 times slower than real time). The frontend fits in 8 GB of GPU memory. The backend stores feature maps for all images: TUM-RGBD fits on a single 1080 Ti, but EuRoC, TartanAir and ETH3D, with videos of up to 5000 frames, need 24 GB.

## Limitations

- **Compute and memory.** The authors call this "the biggest limitation".
- **Pinhole cameras.** The camera model and Jacobians in the appendix are pinhole. Fisheye is not covered.
- **No inertial or wheel input.** A monocular run has no metric scale.
- **Dynamic scenes are not evaluated.** Confidence weights and global context are motivated by moving objects, but no benchmark with crowds or traffic is reported.
- **Only trajectories are scored.** The dense map is shown in figures but never measured. The authors say there is no standard protocol for it.
- **No map reuse.** The paper describes no relocalization into a saved map and no multi-session mode, unlike the Atlas of ORB-SLAM3.
- **Not always the most precise.** At very small error thresholds BAD SLAM tracks more ETH3D sequences (our reading of Figure 4), and on a few EuRoC sequences ORB-SLAM3 is slightly better (V101 in monocular; MH03 and V101 in stereo).
- **Loop closure depends on the current estimate.** The backend chooses edges from flow distances between keyframes, and the paper describes no appearance-based place recognition. Our reading: if drift has grown too large, a true revisit may not be proposed as an edge. The paper does not test very long trajectories with large loops.
- **Ablations are thin.** They are plots on the TartanAir validation split, without tables, and there is no ablation of the confidence weights, the damping factor or the two losses. Some settings are not given (the lookup radius, the number of frontend iterations, the loss weights).

## Questions you might have

**Q. Why not let the network output the pose directly, as earlier deep VO did?**
A network that regresses pose has to learn projective geometry from data, and what it learns is tied to the cameras and motions it saw. Here the network only answers a 2D question, "where does this pixel belong and how sure are you?", and the DBA layer applies the exact geometry. The paper credits the DBA layer with better accuracy and robustness and with making stereo and RGB-D possible without retraining. That the split is also the reason a synthetic-only model works on real cameras is our reading, supported by the weak cross-dataset results of the pose-regressing baselines.

**Q. How is this different from running RAFT and then bundle adjustment?**
In the pieces, not much. In training, completely. RAFT is trained to make its flow match ground-truth flow. DROID's network is trained through the solver, so it learns which pixels to trust and in which direction, because a confident wrong pixel hurts the pose loss. The ablation in Figure 7 (right) is exactly this comparison, and RAFT + BA almost never gets under several meters of error.

**Q. Is the confidence w a probability or an uncertainty?**
The paper uses it as the weight matrix of a Mahalanobis distance, Σ = diag(w), so it plays the role of an inverse variance per pixel and per axis. But it comes from a sigmoid and is trained only through the pose and flow losses; nothing calibrates it. Treat it as a learned weight that makes the solver work well, not as a measured uncertainty (our reading).

**Q. Where is loop closure? There is no place recognition module.**
Loop closure is an ordinary edge in the frame graph between two keyframes far apart in time. The backend finds such pairs when it rebuilds the graph from the matrix of flow distances between all keyframes, and then the same update operator and the same DBA layer are applied to them. See the limitation above for what this implies.

**Q. Why does a model trained on monocular video work with stereo or RGB-D?**
Because the sensor configuration lives entirely in the DBA cost, which has no learned parameters. Stereo adds frames whose relative pose is held fixed. RGB-D adds one penalty term on depth. The network keeps doing the only thing it knows: compare two images along an edge and output revisions and confidences.

**Q. Does it give metric scale?**
Not from a single camera: the paper says a monocular system recovers the trajectory only up to a similarity transform. With stereo, the fixed and known transform between the two cameras sets the scale. With RGB-D, the depth term does. For a car, that means stereo, depth, or an extra sensor is required.

**Q. Can I run it on one GPU, or on an embedded computer?**
One GPU with 8 GB runs the frontend, which is visual odometry at 0.186 m average on EuRoC instead of 0.022 m. Real-time operation of the full system used two RTX 3090s, with reduced resolution and every other frame skipped. The paper reports nothing on embedded hardware; the authors expect that memory and compute "can be drastically reduced" but do not show it.

## Practical lens

**Where it fits a parking stack.** An AVM visual SLAM method (Sensors 2023) uses weighted GICP against AVM distortion error. DROID's confidence map `w` plays the same role, a weight on each residual, but it is learned, per pixel and per axis. Repeated parking lines are the aperture problem in pure form: a long line constrains motion across it only. A weight with separate x and y parts is the right shape for that.

**What would break on a real car.**

- **Compute.** An onboard computer is not two RTX 3090s. The frontend alone fits in 8 GB, but without global BA the EuRoC error is about 8 times higher.
- **Camera model.** AVM images are stitched top-down views, not pinhole projections. Either the projection function Π is replaced, or a raw front camera is used.
- **Scale.** A parking maneuver needs metric accuracy. Monocular DROID-SLAM gives none, so stereo or wheel odometry is required.
- **Dark, repetitive garages.** Nothing in the benchmarks looks like one. Generalization from TartanAir is strong but untested there. Identical aisles are also a risk for the backend's flow-distance rule: two keyframes in different aisles may look like a small-flow pair.
- **Straight, slow driving.** Depth is only observable through translation (Step 3). That is fine for a moving car, but turning on the spot in a tight maneuver gives little parallax.

**What you could try in a week.** Run the released weights on garage front-camera logs. Compare ATE and tracking failures with ORB-SLAM3 and with an AVM + weighted GICP SLAM. Dump the confidence maps on parking lines and pillars and check that they show the x/y split. Time the frontend-only mode on the car computer.

**Paper opportunity.** Adding a sensor to DROID-SLAM means adding one residual to the DBA objective, as the RGB-D term shows. A wheel-odometry term would give metric scale and a prior where the walls are blank. With an AVM-aware projection model, that is a parking-garage SLAM system with learned residual weights, a direct successor to weighted GICP for AVM SLAM.

**What a 2026 reader should take from it.** Learn the correspondences and their confidence, and keep the geometry explicit and differentiable. That split is why a model trained only on synthetic video works on real cameras, and why new sensors can be added without retraining. Later systems changed the network. Few of them changed this split.

## Key terms

- **Dense bundle adjustment (DBA)**: bundle adjustment over camera poses and a depth value for every pixel, solved by Gauss-Newton inside the network.
- **Frame graph**: a graph whose edges join frames that see the same part of the scene. Loop closures are long-range edges.
- **Correlation volume**: the similarity between every pixel of one image and every pixel of another.
- **Update operator**: the ConvGRU that, for each edge, reads correlation features and outputs a flow revision and a confidence.
- **Flow revision and confidence**: the network's correction to where a pixel should land, and its weight in the solver.
- **Schur complement**: eliminating the (diagonal) depth block first, so that only a small system in the poses has to be solved.
- **Aperture problem**: along a straight edge, motion can only be measured across the edge.
- **Gauge freedom**: the global pose and scale that images alone cannot determine.
- **ATE**: absolute trajectory error, the position error after aligning the estimate with ground truth.
