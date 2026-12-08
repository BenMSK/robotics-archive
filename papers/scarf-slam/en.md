> **TL;DR** ScaRF-SLAM builds a dense 3D map from camera images by splitting the work in two. A classical feature-based SLAM system (ORB-SLAM3 or OpenVINS) does all the tracking, and a feed-forward depth model (Depth Anything 3) is used only for mapping. The SLAM poses are treated as fixed, and the only thing optimized is one scale number per frame and one per submap. On the authors' new building-scale dataset this gives about 2 cm reconstruction error per 10 m chunk and 80–83% precision, where the best competing method reaches 59–67%. The lesson is that today's depth foundation models are good at dense geometry but not reliable enough to estimate poses from.

| At a glance | |
|---|---|
| **Task** | Online dense 3D reconstruction from passive cameras, on top of an existing SLAM system |
| **Input → output** | Camera images (plus IMU or stereo if the SLAM uses them) → SLAM trajectory + a dense, scale-consistent point cloud map |
| **Core idea** | Keep the SLAM poses fixed; let Depth Anything 3 predict depth for small batches of posed keyframes; correct only a per-frame and a per-submap scale so the batches agree |
| **Tested on** | New ScaRF dataset (5 indoor sequences, fisheye + IMU, LiDAR ground truth), EuRoC, KITTI 00 and 05, two Oxford Spires sequences, and an ANYmal-D robot |
| **Headline result** | ScaRF dataset, 10 m chunks: precision 80.4–82.9% and error 1.98–2.16 cm, against at most 66.6% and at least 3.39 cm for the baselines |
| **Code** | Code and dataset released: github.com/ori-drs/ScaRF-SLAM |

## Why this paper

A planner needs dense geometry: walls, pillars, parked cars, free space. Classical visual SLAM gives accurate poses but only a sparse cloud of landmarks. Until recently the practical way to get a dense map was a LiDAR or a depth camera.

"Geometric foundation models" (GFMs) such as VGGT, MASt3R and Depth Anything 3 changed that. Give them a handful of images and they return dense depth in one forward pass. The natural next step, taken by MASt3R-SLAM and VGGT-SLAM, was to build the whole SLAM system on top of the model: tracking, loop closure and mapping all from its predictions.

This paper argues that this is the wrong split, at least for now. It shows with numbers that a properly initialized ORB-SLAM3 still tracks better than the GFM-based systems, and that the dense map gets better, not worse, when the model is kept away from pose estimation. For someone moving from planning into SLAM, it is a useful design lesson: a learned model can be added to a mature estimator as a module, with a very small optimization problem gluing the two together.

## Before you read

- **Sparse vs dense maps.** A feature-based SLAM system (ORB-SLAM3, OpenVINS) tracks a few hundred distinctive image points per frame and estimates the camera pose from them. Its map is those points: enough for localization, useless for collision checking. A dense map has a 3D point for (almost) every pixel.
- **Geometric foundation model (GFM), feed-forward.** A large transformer trained on huge amounts of 3D data. "Feed-forward" means there is no optimization at run time: images go in, depth maps (and often camera poses) come out. Depth Anything 3 (DA3), the model used here, can also take known camera intrinsics and poses as extra inputs and use them to condition its prediction.
- **Back-projection.** A pixel u, its depth d and the camera intrinsics K give a 3D point in the camera frame; the paper writes this as π⁻¹(u, d; K). Multiplying by the camera pose T moves the point into the world frame. Do this for every pixel and a depth map becomes a point cloud.
- **Scale, SE(3) and Sim(3).** A rigid pose (rotation + translation, 6 numbers) is an element of SE(3). Sim(3) adds one more number, a scale factor. Depth predicted from images is typically right in shape but off by a multiplicative factor, and that factor can differ from one prediction to the next. Stitching predictions usually means estimating a Sim(3) between them.
- **Submaps and loop closure.** A GFM cannot take thousands of images at once (GPU memory), so long sequences are processed in small batches. Each batch gives a local piece of map, a submap. When the SLAM system recognizes a place it has seen before (loop closure) it corrects the whole trajectory, and every submap has to move with it.

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| Classical feature-based SLAM (ORB-SLAM3, OpenVINS, maplab) | Sparse keypoints, geometric optimization | Accurate and flexible, but no dense reconstruction |
| Dense SLAM with depth sensors (KinectFusion, ElasticFusion) | Fuse measured depth into a TSDF or surfels | Needs an active range sensor |
| Learned depth guided by SLAM, before GFMs (SimpleMapping, OKVIS2-X) | SLAM poses guide a multi-view stereo network; depth is fused into a volume | Volumetric fusion is heavier in memory; the paper positions its point-cloud approach as lighter and more scalable |
| Chunked GFM reconstruction (VGGT-Long, DA3-Long) | Run the GFM on chunks and align them with Sim(3) | Not a complete SLAM system; the alignment trusts the GFM geometry |
| Tightly coupled GFM SLAM (MASt3R-SLAM, VGGT-SLAM 2.0, MASt3R-Fusion) | Tracking, loop closure and mapping all use GFM predictions | See below |

The paper names three concrete problems with the tightly coupled systems.

1. **Errors flow into the poses.** GFM predictions are "not fully geometrically accurate, even up to scale". If poses are found by aligning these predictions, the pose inherits their errors.
2. **A quality–latency trade-off.** The model predicts better geometry with more input views from more diverse viewpoints. More views mean more GPU memory and more delay before a pose comes out. A robot wants its pose now.
3. **Hard to extend.** Adding an IMU, a fisheye camera or a multi-camera rig to a GFM-based tracker needs new architecture work each time. Classical SLAM has supported all of these for years. Current GFMs are also trained mostly on rectified pinhole images with a limited field of view, while a fisheye is what keeps tracking alive in confined spaces.

The authors also explain why some papers report GFM-based SLAM beating monocular ORB-SLAM3: those benchmarks are small and lack a proper initialization motion, which classical monocular methods need. On EuRoC, with the initialization phase excluded, the ranking flips (see Results).

## Key idea

Do not ask the depth model where the camera is. Ask the SLAM system, and believe it.

1. **Tracking: classical SLAM only.** Poses come out at camera rate with low latency. The GFM never touches them.
2. **Mapping: GFM only.** Small batches of posed keyframes go into DA3, which returns depth and confidence.
3. **Glue: scale only.** Each depth map is placed at its SLAM pose. The one thing allowed to change is its scale: one number per frame, then one number per submap. The paper calls the GFM output "a prior rather than a measurement".

**An analogy.** A surveyor and a sketch artist map a building together. The surveyor (SLAM) cannot draw, but knows exactly where they stood for every sketch. The artist (GFM) draws a rich, detailed sketch of each room, but each sketch comes out at a slightly different zoom. The tightly coupled approach asks the artist to also work out where they were standing by comparing sketches. ScaRF-SLAM pins each sketch at the surveyor's position and only adjusts its zoom until the corners that appear in two sketches land on the same spot.

| | Tightly coupled GFM SLAM | ScaRF-SLAM |
|---|---|---|
| Who estimates the poses | The GFM predictions, through Sim(3) or SL(4) alignment | A classical SLAM system |
| What is optimized for the map | Full transforms between predictions (7 or more numbers each) | One scale per frame, one scale per submap |
| Sensors | Mostly monocular pinhole | Whatever the SLAM supports: fisheye, IMU, stereo, multi-camera |
| Small input batches | Geometry and tracking both get worse | Tracking unaffected; the map loses little |

## How it works

```flow
1. Track with classical SLAM | OpenVINS or ORB-SLAM3 runs on the raw images (and IMU) and outputs poses with low latency.
2. Select mapping keyframes | From a 3 Hz candidate stream, keep a frame when it has moved or turned enough; the distance threshold adapts to scene depth.
3. Predict depth with DA3 | A batch of 6 posed, rectified keyframes goes in; a depth map and a confidence map per frame come out.
4. Correct frame scales | LightGlue matches between frames give 3D point pairs; one scale per frame is optimized with GTSAM so the pairs coincide.
5. Fuse the points | Points from different frames that describe the same surface are merged by confidence-weighted averaging.
6. Correct submap scales | Consecutive submaps share one frame; one scale per submap is optimized over a sliding window.
7. Update on loop closure | When SLAM corrects the trajectory, submaps move with their anchor poses and the submap scales are re-optimized globally.
```

![Figure 1. Top: a two-floor office reconstructed by the mapping module (with ground-truth poses, to show the best achievable quality), overlaid on the registered LiDAR scans (green points) used as ground truth. The inset shows the recording device: an Insta360 camera on a LiDAR mapping unit. Bottom: the pipeline. Fisheye images feed the SLAM system; posed keyframes go to the GFM; depth goes through frame scale correction and fusion, then submap scale correction, then into the global map, which is also updated when the SLAM closes a loop. (From the paper.)](fig1.jpg)

### Step 1: Track with classical SLAM

**In:** raw camera images, optionally IMU or a second camera. **Out:** a pose for every frame, plus a corrected trajectory whenever a loop is closed.

Nothing is changed in the SLAM system. The mapping module only needs the trajectory. The paper uses three configurations to show this:

- **OV-SLAM** (OpenVINS with an added pose graph optimization), mono-inertial on raw fisheye images, for the ScaRF dataset.
- **ORB-SLAM3 mono-inertial** for the Oxford Spires sequences.
- **ORB-SLAM3 stereo** for KITTI.

The system is stated to work with monocular SLAM as well, although that is not used in the reconstruction experiments.

### Step 2: Select mapping keyframes

**In:** the posed image stream. **Out:** the frames that will be sent to the GFM.

A GFM with only six input images needs those images to be well chosen. If they are almost identical, far surfaces cannot be resolved (too little baseline). If they are too far apart, they barely overlap and the reconstruction has holes.

The stream is first downsampled to the rate the mapping module can handle (3 Hz in the paper). Then, for a candidate frame k and the last selected keyframe k′, the system computes the position change Δt and the rotation change ΔR from the SLAM poses. The frame is selected if

```
Δt > τ_t    or    ΔR > τ_R
```

In words: keep the frame once the camera has moved far enough or turned far enough. τ_R is fixed. τ_t adapts: after each batch the system takes the median depth of the latest frame, d_med. If d_med is larger than a threshold τ_d, the scene is open and τ_t is increased (capped at 1 m). Otherwise τ_t stays small to favour near-field detail.

A second rule removes unreliable far points. Inside each batch, depths beyond

```
d_max = α · τ_t,    α = 20
```

are discarded. With τ_t = 1 m, points up to 20 m are kept. With τ_t = 0.3 m (the fixed value used as the comparison in the ablation), only points up to 6 m are kept. The idea is that a short baseline cannot say anything trustworthy about far geometry. The values of τ_R and τ_d are not given in the paper.

![Figure 4. Keyframe selection in one sequence that goes from outdoors, through a hall, into a corridor. Each green dot is a selected keyframe. The dots are far apart outdoors and in the hall (open space, large baseline) and close together in the corridor (confined space, small baseline). (From the paper.)](fig4.jpg)

### Step 3: Predict depth with DA3

**In:** a batch of keyframe images with intrinsics K and SLAM poses T. **Out:** a depth map D and a confidence map C for each frame. Each batch defines one **submap**.

The fisheye images are first rectified to pinhole images, because DA3 was trained on pinhole views. (Tracking still uses the raw fisheye.) The batch size in the experiments is 6, of which one frame overlaps with the previous batch.

DA3 has a mode that takes poses as input. According to the paper, the model then aligns its own internally predicted poses to the given ones with a Sim(3) transformation, scales the depth accordingly, and overwrites its predicted intrinsics and poses with the given K and T. So the depth already arrives roughly at the SLAM scale. The SLAM poses also act as a prior that improves the prediction itself; the variant without pose input ("w/o Ext.") is a little worse in the results.

Depth values whose confidence is below a threshold are discarded. The rest is back-projected into a point cloud.

Why is anything left to fix? That one Sim(3) is a single correction for the whole batch. The individual depth maps inside the batch are still not perfectly consistent with each other, and one batch is not consistent with the next. Steps 4 and 6 deal with these two levels.

### Step 4: Correct frame scales

**In:** the depth maps of one submap and the SLAM poses. **Out:** one positive scale s_i per frame.

For each pair of frames (i, j) in the submap, LightGlue finds sparse feature matches, which are then checked geometrically. A match says: pixel u_i in frame i and pixel u_j in frame j show the same physical point. Back-project both pixels with their predicted depths, move them to the world frame with the SLAM poses, and they should land on the same spot. They will not, exactly. The scales are chosen to make them agree:

```
minimise over {s_i}:   Σ over pairs (i, j)   Σ over matches (u_i, u_j)
   ‖ T_i · ( s_i · π⁻¹(u_i, D_i(u_i); K_i) )  −  T_j · ( s_j · π⁻¹(u_j, D_j(u_j); K_j) ) ‖²
```

Symbols: `D_i(u_i)` is the predicted depth at pixel u_i. `π⁻¹(…)` is the 3D point in the camera frame. `s_i` stretches or shrinks that point along its viewing ray. `T_i` is the fixed SLAM pose that moves it to the world frame. The expression is the squared distance between the two world points, summed over all matches. It is solved with GTSAM, a factor-graph library. The unknowns are six numbers for a six-frame submap, so it takes 0.05 s.

A small example in 2D (toy numbers for illustration, not from the paper). SLAM says camera A is at (0, 0) and camera B at (2, 0). Both see a wall corner whose true position is (1, 4).

- A's depth is 5% too long, so A places the corner at 1.05 × (1, 4) = (1.05, 4.20).
- B's depth is 3% too short, so B places it at (2, 0) + 0.97 × (−1, 4) = (1.03, 3.88).
- The two copies of the corner are 32 cm apart: a "double wall".
- The optimizer finds s_A = 0.952 and s_B = 1.031. Both copies move to (1, 4).

Notice that the answer is unique. Scaling a point slides it along the ray from its camera, and the two rays cross at only one place. Because the camera positions are fixed and known, a pair of matched points pins down both scales. This is triangulation in disguise, and it is why fixing the poses makes such a small optimization sufficient (our reading). It also explains the paper's remark that larger baselines make the scale better observable: rays that are nearly parallel cross at a poorly defined point.

![Figure 2. Frame-scale optimization. Left: the depth scales were randomly perturbed for illustration, and the red boxes mark places where the same object appears twice or is torn (the clock, the shelf, the chair). Middle: LightGlue matches between two frames. Right: after optimization the copies coincide. (From the paper.)](fig2.jpg)

### Step 5: Fuse the points

**In:** the scale-corrected point clouds of the frames in one submap. **Out:** one lighter, cleaner point cloud.

Neighbouring frames see mostly the same surfaces, so the raw submap contains every wall several times. MASt3R-SLAM merges such duplicates using per-pixel matching features from its model. DA3 does not output matching features, so the paper finds duplicates through geometry alone.

Take the points of frame i and project them into a reference frame j using K_j and the two poses. Each projected point lands on a pixel of frame j and has a depth as seen from j. If that depth is within a threshold of the depth frame j itself predicted at that pixel, the two points are treated as the same surface point. They are replaced by their average, weighted by the two confidences.

Example (toy numbers): two matched points with depths 3.98 m (confidence 0.9) and 4.04 m (confidence 0.3) become (0.9 × 3.98 + 0.3 × 4.04) / 1.2 = 3.995 m.

This only works after Step 4. Before the scale correction, the two copies of a surface could be further apart than the threshold and would not be recognized as duplicates.

![Figure 3. Point cloud fusion. Left: predictions from two frames in two colours (orange and blue), largely overlapping. Right: red points were fused from both frames; the number of points drops by 41%. (From the paper.)](fig3.jpg)

### Step 6: Correct submap scales

**In:** the fused submaps. **Out:** one positive scale s_j per submap.

Each submap's point cloud is anchored to the SLAM pose of its central frame. Consecutive submaps are built with **one overlapping frame**: the last image of submap j is the first image of submap j+1. That image was given a depth map twice, once in each batch, so every pixel of it gives a matched point pair (p, p′) for free.

```
minimise over {s_j}:   Σ over consecutive submaps (j, j+1)   Σ over matched points (p, p′)
   ‖ T_j · ( s_j · p )  −  T_(j+1) · ( s_(j+1) · p′ ) ‖²
```

This is the same idea as Step 4 one level up: p is a point of submap j in that submap's local frame, T_j is the submap's anchor pose, and s_j is its scale. Each submap is stretched or shrunk about its anchor until the shared frame agrees. Baselines between submaps are larger than between frames, which, the paper notes, makes the scale better observable.

For speed, only the latest N submaps are optimized when a new submap arrives (a sliding window; N is not given in the paper). A global optimization over all submaps runs when the SLAM updates its trajectory.

### Step 7: Update on loop closure

The module is meant to be part of an incremental SLAM system, not a post-processing step, so the live map has to follow the SLAM trajectory. When a loop closure is detected and the trajectory changes:

1. LightGlue matches are computed between the submaps that contain the frames involved in the loop. This adds new edges between submaps that are far apart in time.
2. Every submap is moved rigidly to the updated pose of its anchor frame.
3. Submap-level scale optimization is run again with the new poses and the new edges.

Because the map is a set of submaps hanging on poses, correcting it after a loop closure is cheap: move the anchors and re-solve for one number per submap.

**Compute.** Everything was run on a laptop with an Intel Core Ultra 7 265HX and an NVIDIA RTX PRO 3000 Blackwell GPU with 12 GB of memory. One six-frame submap takes about 1.5 s (breakdown in Results).

## Worked example

**Part 1. One submap in a garage.** Toy numbers for illustration, not from the paper; only the timings are the paper's laptop measurements.

| Step | What happens |
|---|---|
| Track | A car rolls down a garage aisle. Visual-inertial SLAM outputs a pose for every image. |
| Select | The last batch had a median depth of a few metres, so τ_t stays at 0.3 m and d_max = 6 m. The car has to travel about 1.5 m to collect five new keyframes. |
| Predict | Those five frames plus the last frame of the previous submap go into DA3 (0.93 s). Six depth maps come back. |
| Frame scales | LightGlue matches the frames (0.32 s). A pillar edge appears at 4.00 m in one frame's cloud and 4.12 m in another's. The optimizer (0.05 s) rescales the frames by a few percent and the two edges merge. |
| Fuse | The floor and the pillar faces seen by several frames are merged (0.10 s); the cloud shrinks by a few tens of percent. |
| Submap scale | The shared frame shows that the new submap is 2% larger than the previous one. The sliding-window optimization (0.12 s) removes the step in the floor at the seam. |
| Total | About 1.5 s after the last keyframe, 1.5 m more of dense map exists. The pose estimates were never delayed. |

**Part 2. A real sequence from the paper: R04 of the ScaRF dataset.** All numbers below are from the paper's tables.

![Figure 9. Sequence R04 seen from above. Left: DA3 predictions placed directly at the poses, with no scale optimization. Right: ScaRF-SLAM. Red points are outliers, that is, points far from the LiDAR ground truth. The left map has large red areas along walls and floors (double surfaces); on the right most of them are gone. (From the paper.)](fig9.jpg)

| Stage | Precision at 3 cm | Reconstruction error |
|---|---|---|
| DA3 depth placed at ground-truth poses, no correction | 67.44% | 3.19 cm |
| + frame scales + fusion, but no submap scales | 74.83% | 2.62 cm |
| + frame scales + submap scales, but no fusion | 83.96% | 1.83 cm |
| + submap scales + fusion, but no frame scales | 81.32% | 2.00 cm |
| Full mapping pipeline (ground-truth poses) | 84.88% | 1.78 cm |
| Full system with OV-SLAM poses, evaluated per 10 m chunk | 81.63% | 1.99 cm |

Read the table from top to bottom. Even with perfect poses, a third of the raw DA3 points are more than 3 cm from the true surface. That is the red in the left half of Figure 9. The scale corrections bring precision from 67% to 85% (+17.44 points) and cut the error by 44%. The submap scale matters most on this sequence: without it, precision falls back by 10 points. In the complete system the poses come from OV-SLAM, whose trajectory error on R04 is 6.4 cm in the tracking table, and the result barely degrades. The best baselines on R04 reach 66.64% (Scal3R, offline) and 64.20% (VGGT(D)-SLAM2).

## Results

**Setup.** Two questions are tested. (1) Tracking: do GFM-based SLAM systems track better than classical ones? Metric: **ATE** (absolute trajectory error) after aligning and rescaling to ground truth. (2) Mapping: how good is the dense map? Metrics:

- **Precision**: the share of reconstructed points within a threshold (3 cm indoors) of a ground-truth point. Low precision means floating or doubled surfaces.
- **Recall**: the share of ground-truth points that have a reconstructed point nearby. It measures completeness.
- **Reconstruction error**: the average distance from a reconstructed point to its nearest ground-truth point.

Mapping is evaluated **chunk-wise**: the trajectory is cut into chunks of fixed ground-truth length (10 m indoors), each chunk is aligned to ground truth with a Sim(3) and refined with ICP, and the metrics are averaged over chunks. This takes most of the global drift out of the comparison, so it measures local map quality. All methods get the same treatment: points in the lowest 25% of confidence are removed, and the clouds are voxel-downsampled (2 cm indoors, 10 cm outdoors). Baselines: **DA3-Long** (DA3's own script for long sequences), **MASt3R-SLAM**, **MASt3R-Fusion** (with IMU), **VGGT-SLAM2**, **VGGT(D)-SLAM2** (the authors' version of VGGT-SLAM 2.0 with DA3 swapped in) and **Scal3R** (offline). We give errors in centimetres; the paper prints metres.

**Tracking on EuRoC, ATE in cm (all monocular, rectified images, initialization phase excluded)**

| Method | MH01 | MH02 | MH03 | MH04 | MH05 |
|---|---|---|---|---|---|
| DA3-Long | 34.81 | 52.70 | 60.23 | 33.33 | 59.18 |
| MASt3R-SLAM | 2.74 | 2.91 | 5.80 | 11.80 | 6.74 |
| VGGT-SLAM2 | 6.14 | 8.00 | 12.84 | 64.47 | 35.60 |
| VGGT(D)-SLAM2 | 9.62 | 7.18 | 6.20 | 34.56 | 22.46 |
| **ORB-SLAM3** | **2.06** | **1.93** | **2.98** | **9.96** | **4.59** |

**Tracking on the ScaRF dataset, ATE in cm (∗ monocular, † monocular-inertial)**

| Method | R01 | R02 | R03 | R04 | R05 |
|---|---|---|---|---|---|
| DA3-Long∗ | 68.64 | 24.35 | 25.56 | 57.35 | 10.65 |
| MASt3R-SLAM∗ | Failed | 9.54 | 8.55 | 39.95 | 9.09 |
| MASt3R-Fusion† | 12.78 | 24.96 | 11.83 | 15.61 | 14.03 |
| VGGT-SLAM2∗ | 105.73 | 90.97 | 86.94 | 76.67 | 44.23 |
| VGGT(D)-SLAM2∗ | 53.62 | 19.16 | 10.88 | 25.72 | 12.56 |
| ORB-SLAM3∗ | 11.14 | 9.30 | 7.73 | 9.15 | 4.96 |
| ORB-SLAM3† | **8.40** | 7.86 | 7.65 | **5.87** | 11.04 |
| OV-SLAM† | 10.75 | **4.44** | **3.16** | 6.44 | **3.09** |

The table note says only the first 100 s were used because MASt3R-SLAM runs out of GPU memory. It is not clear from the paper whether this cut applies to every method or only to MASt3R-SLAM.

**Mapping on ScaRF, chunk-wise precision in % (10 m chunks, 3 cm threshold)**

| Method | R01 | R02 | R03 | R04 | R05 |
|---|---|---|---|---|---|
| Scal3R (offline) | 50.32 | 41.10 | 53.84 | 66.64 | 55.50 |
| DA3-Long | 65.64 | 50.32 | 62.52 | 55.46 | 56.58 |
| MASt3R-SLAM | Failed | 58.80 | 64.01 | 54.25 | 64.61 |
| MASt3R-Fusion | 62.97 | 48.29 | 52.16 | 61.53 | 54.36 |
| VGGT-SLAM2 | 19.85 | 20.19 | 23.81 | 26.16 | 25.78 |
| VGGT(D)-SLAM2 | 60.61 | 44.13 | 61.18 | 64.20 | 52.38 |
| Ours, no poses given to DA3 | 78.64 | 76.41 | 79.47 | 80.50 | 81.94 |
| **Ours** | **81.06** | **80.44** | **81.26** | **81.63** | **82.90** |

**Chunk-wise reconstruction error in cm**

| Method | R01 | R02 | R03 | R04 | R05 |
|---|---|---|---|---|---|
| Scal3R (offline) | 5.55 | 8.86 | 5.53 | 3.65 | 6.61 |
| DA3-Long | 3.59 | 5.82 | 3.80 | 4.70 | 4.81 |
| MASt3R-SLAM | Failed | 4.41 | 3.78 | 5.36 | 3.72 |
| MASt3R-Fusion | 4.37 | 7.23 | 5.82 | 3.82 | 7.81 |
| VGGT-SLAM2 | 17.47 | 19.54 | 16.86 | 15.22 | 15.13 |
| VGGT(D)-SLAM2 | 3.91 | 6.83 | 4.09 | 3.39 | 5.82 |
| Ours, no poses given to DA3 | 2.30 | 2.42 | 2.04 | 2.18 | 2.10 |
| **Ours** | **2.16** | **2.09** | **1.98** | **1.99** | **1.98** |

**Chunk-wise recall in %**

| Method | R01 | R02 | R03 | R04 | R05 |
|---|---|---|---|---|---|
| Scal3R (offline) | 36.94 | 34.15 | 44.08 | 51.87 | 49.66 |
| DA3-Long | 51.84 | 38.34 | 51.41 | 46.28 | 51.42 |
| MASt3R-SLAM | Failed | 46.95 | 48.73 | 38.67 | 48.58 |
| MASt3R-Fusion | 46.77 | 36.96 | 38.23 | 44.52 | 41.79 |
| VGGT-SLAM2 | 21.91 | 18.25 | 18.12 | 28.44 | 27.77 |
| VGGT(D)-SLAM2 | 40.08 | 31.82 | 50.12 | 52.07 | 53.08 |
| Ours, no poses given to DA3 | 53.97 | 50.74 | 54.31 | **56.71** | **57.92** |
| **Ours** | **57.72** | **52.04** | **55.38** | 55.84 | 56.24 |

![Figure 5. Global reconstruction error on the five ScaRF sequences: the whole map is aligned once to ground truth, so trajectory drift counts. The yellow bar (ours) is the lowest in every sequence; the paper gives its average as 2.9 cm. The other methods range from about 5 cm to about 35 cm (read off the plot). The red × marks MASt3R-SLAM failing on R01. (From the paper.)](fig5.jpg)

![Figure 6. Top view of sequence R03 for six methods. VGGT-SLAM2 (bottom left) is visibly bent, with the corridor (blue floor) fanned out. VGGT(D)-SLAM2 (bottom middle) is close, but the red boxes mark places where the geometry is locally wrong. The bottom-right map (ours) has straight, single walls. (From the paper.)](fig6.jpg)

**Outdoors.** The paper reports these only as a bar chart.

![Figure 7. Chunk-wise reconstruction error outdoors. Left: two Oxford Spires sequences with 30 m chunks. Right: KITTI 00 and 05 with 200 m chunks. The yellow bars (ours) are the lowest in all four. A × marks a run where global optimization after loop closure failed and the method was put back into odometry mode. Points deeper than 20 m are discarded. (From the paper.)](fig7.jpg)

| Sequence (length, chunk) | Ours | Best baseline |
|---|---|---|
| Blenheim-Palace-01 (493 m, 30 m) | 11.35 cm | about 18 cm, DA3-Long (read off the plot) |
| Christ-Church-02 (642 m, 30 m) | 8.63 cm | about 16 cm, MASt3R-Fusion (read off the plot) |
| KITTI-00 (3,723 m, 200 m) | about 8.5 cm (read off the plot) | about 12.5 cm, DA3-Long (read off the plot) |
| KITTI-05 (2,205 m, 200 m) | about 9 cm (read off the plot) | about 13 cm, DA3-Long (read off the plot) |

The two exact values for our method come from the paper's keyframe ablation table. On KITTI the baselines DA3-Long and VGGT(D)-SLAM2 use a batch size of 30 and Scal3R 60, while ScaRF-SLAM stays at 6. MASt3R-SLAM is excluded outdoors (out of memory), and MASt3R-Fusion is omitted on KITTI (insufficient IMU data).

![Figure 8. Outdoor reconstructions from ScaRF-SLAM. Left: KITTI-00, a 3.7 km drive with several loops, seen from above; the streets close on themselves without visible doubling. Middle and right: Blenheim-Palace-01 and Christ-Church-02 from Oxford Spires. (From the paper.)](fig8.jpg)

**Ablation: what each part adds.** Ground-truth poses, batch size 6, global evaluation. "DA3" means the DA3 predictions aggregated directly.

| Variant | Precision % (R01 / R02 / R03 / R04 / R05) | Error cm (R01 / R02 / R03 / R04 / R05) |
|---|---|---|
| DA3 | 78.91 / 68.26 / 72.00 / 67.44 / 70.16 | 2.24 / 3.27 / 2.78 / 3.19 / 2.84 |
| Ours without frame scales | 82.52 / 81.87 / 80.73 / 81.32 / 77.40 | 1.92 / 1.99 / 1.98 / 2.00 / 2.28 |
| Ours without submap scales | 83.38 / 73.52 / 77.18 / 74.83 / 76.31 | 1.97 / 2.71 / 2.45 / 2.62 / 2.44 |
| Ours without point fusion | 81.30 / 80.86 / 80.98 / 83.96 / 79.83 | 2.01 / 2.03 / 1.98 / 1.83 / 2.21 |
| **Ours** | 81.81 / 81.93 / 81.73 / 84.88 / 80.97 | 1.98 / 1.98 / 1.94 / 1.78 / 2.14 |
| Gain over DA3 | +2.90 / +13.67 / +9.73 / +17.44 / +10.81 points | −11.6% / −39.4% / −30.2% / −44.2% / −24.6% |

**Ablation: a larger batch (11 frames instead of 6)**

| Variant | Precision % (R01 / R02 / R03 / R04 / R05) | Error cm (R01 / R02 / R03 / R04 / R05) |
|---|---|---|
| DA3, batch 11 | 83.73 / 77.56 / 80.51 / 79.10 / 76.02 | 1.86 / 2.20 / 1.95 / 2.16 / 2.48 |
| Ours, batch 11 | 85.13 / 82.64 / 84.93 / 85.28 / 81.36 | 1.73 / 1.86 / 1.70 / 1.72 / 2.14 |

**Ablation: adaptive keyframes (Oxford Spires, reconstruction error)**

| Setting | Blenheim-Palace-01 | Christ-Church-02 |
|---|---|---|
| Fixed τ_t = 0.3 m, d_max = 20 m | 14.68 cm | 12.99 cm |
| Adaptive τ_t and d_max | 11.35 cm | 8.63 cm |

**Runtime for one submap of 6 frames, in seconds**

| Platform | DA3 | LightGlue | Frame opt. | Fusion | Submap opt. |
|---|---|---|---|---|---|
| Laptop (12 GB GPU) | 0.9275 | 0.3196 | 0.0465 | 0.1014 | 0.1223 |
| Jetson AGX Orin | 4.6413 | 1.4319 | 0.2023 | 0.2571 | 0.4302 |

How to read these numbers:

- **Classical tracking still wins.** On EuRoC, monocular ORB-SLAM3 has the lowest error on all five sequences. MASt3R-SLAM comes closest (2.74 vs 2.06 cm on MH01). On ScaRF the best result in every sequence belongs to a classical system, and OV-SLAM is at 3–11 cm. One exception to the general picture: on R05, ORB-SLAM3 with IMU (11.04 cm) is worse than MASt3R-SLAM (9.09 cm).
- **A better model helps the coupled systems.** Swapping VGGT for DA3 in VGGT-SLAM2 reduces the error on four of five EuRoC sequences and on all ScaRF sequences. The authors say fully GFM-based SLAM "remains a promising direction".
- **Precision is where the method stands out.** 80.4–82.9% against at most 66.6% for any baseline. The abstract says "10%–20%" better. By the table, the gap to the best baseline in each sequence is 15.0 to 21.6 percentage points (our subtraction).
- **Error is about 2 cm per 10 m chunk**, 40–53% below the best baseline in each sequence (3.39–4.41 cm; our arithmetic).
- **Recall improves less.** 52–58% against up to 53%. The authors give two reasons: a quarter of the points are filtered out by confidence, and a doubled wall still "covers" the ground truth, so recall forgives errors that precision punishes. On R04 and R05 the variant without pose input even has slightly higher recall.
- **The scale optimization does real work even with perfect poses.** In the ablation, precision rises by 2.9 to 17.4 points over plain DA3. Dropping the submap scale costs the most (R02: 81.93 → 73.52). On R01 the picture is less clean: both partial variants have slightly higher precision than the full system (82.52 and 83.38 vs 81.81).
- **Robust to small batches.** Going from 11 frames to 6, plain DA3 loses 8.03 points of precision on average and ScaRF-SLAM loses 1.60. ScaRF-SLAM with 6 frames (82.3% on average) is better than plain DA3 with 11 (79.4%; our averages of the table rows).
- **Adaptive keyframes matter outdoors.** They cut the error by 23% and 34% on the two Oxford Spires sequences (our arithmetic).
- **Runtime.** The laptop total is 1.52 s per submap, of which the two networks take 82%. Five new frames per 1.5 s is the 3.3 Hz the paper quotes as the maximum real-time keyframe rate. On the Jetson the same submap takes 6.96 s, which is about 0.7 new keyframes per second (our arithmetic), so mapping there lags well behind 3 Hz.

**Robot experiment.** A qualitative run with an ANYmal-D quadruped carrying the Insta360.

![Figure 10. Dense map from two sessions (orange and red trajectories) of an ANYmal-D quadruped with front and rear fisheye cameras and IMU, including a transition from outdoors to indoors (top right). The insets show the two fisheye views and the robot. No numbers are reported for this experiment. (From the paper.)](fig10.jpg)

## Limitations

- **The map cannot be better than the poses.** Poses are fixed inputs. There is no feedback from the dense geometry to the trajectory, so a SLAM failure or drift goes straight into the map. The paper presents this as a feature; it is also a dependency.
- **One scale per frame is a weak correction (our reading).** If a depth map is bent or tilted rather than uniformly too large, a single multiplicative factor cannot fix it. The remaining 17–20% of points outside 3 cm are probably of this kind.
- **Static scenes only.** Moving objects are not mentioned. A person or car that moves between keyframes would be fused into the map as it is.
- **Completeness is modest.** Recall is 52–58% after confidence filtering. A planner would see many holes.
- **Evaluation scope.** The headline numbers come from the authors' own dataset: five sequences in one office building. Outdoor results are two KITTI and two Oxford Spires sequences, shown only as a bar chart, with points beyond 20 m removed.
- **Unequal sensing.** In the mapping comparison ScaRF-SLAM uses fisheye + IMU poses from OV-SLAM, while most baselines are monocular pinhole. This is the paper's point, but it means the gain mixes "better poses" with "better mapping". The ablation with ground-truth poses separates the two only against plain DA3.
- **Closest relatives not compared.** SimpleMapping and OKVIS2-X, which also combine classical SLAM with learned depth, are discussed but not evaluated.
- **Different rates and batch sizes across baselines.** MASt3R-SLAM and MASt3R-Fusion run at 10 Hz, the others at 3 Hz. The baselines' batch sizes are set by what fits in 12 GB.
- **Not real time on embedded hardware.** About 7 s per submap on a Jetson AGX Orin. The authors note that reusing the SLAM system's own feature tracks instead of running LightGlue would help.
- **Unstated parameters.** The confidence threshold, the depth threshold for fusion, the window size N, τ_R and τ_d are not in the paper (the code is public).
- **No quantitative robot result.** The ANYmal experiment is a picture.

## Questions you might have

**Q. The SLAM poses are metric and DA3 is given those poses. Why is the scale still wrong?**
DA3 aligns its prediction to the given poses with one Sim(3) for the whole batch. That fixes the batch on average. It does not make the individual depth maps agree with each other, and it does nothing about the difference between one batch and the next. The paper's ablation shows what is left: with ground-truth poses and pose input, plain DA3 reaches 67–79% precision and the scale corrections lift it to 81–85%.

**Q. Why optimize only a scale and not a full Sim(3) per submap, as VGGT-SLAM does?**
A Sim(3) or SL(4) alignment estimates rotation and translation from the GFM geometry, and the paper's argument is that this geometry is not accurate enough for that. The poses already exist and are better. With them fixed, one scalar is what remains, and it is well constrained by the fixed camera positions (the triangulation argument in Step 4). The cost is that non-scale distortions stay uncorrected (our reading).

**Q. Does the dense map improve the trajectory?**
No. Information flows one way, from SLAM to the map. The tracking accuracy of ScaRF-SLAM is exactly that of the SLAM system underneath. The paper's claim of "superior trajectory accuracy" is the claim that classical SLAM beats GFM-based tracking.

**Q. Is the comparison fair if ScaRF-SLAM gets an IMU and a fisheye and the baselines do not?**
It is fair as a system comparison and unfair as a comparison of mapping algorithms, and the paper is open about which one it is making. MASt3R-Fusion does use the IMU and is still far behind (48–63% precision). The cleaner evidence for the mapping part is the ablation with ground-truth poses and the "no poses given to DA3" row, which still beats every baseline.

**Q. What happens to the map when a loop is closed?**
The SLAM system updates its trajectory. Each submap moves rigidly with its anchor frame, new LightGlue matches link the submaps at the two ends of the loop, and the per-submap scales are re-optimized over all submaps. Nothing is re-predicted by the network.

**Q. Can this run on a robot?**
On a laptop with a 12 GB GPU, yes: 1.5 s per submap supports about 3.3 keyframes per second, and pose estimation is never blocked because mapping runs asynchronously. On a Jetson AGX Orin a submap takes about 7 s, so the map would trail the robot unless keyframes are spaced further apart.

**Q. What would I need to run it myself?**
The code and the dataset are public (github.com/ori-drs/ScaRF-SLAM). You need a SLAM system that outputs posed frames (the module needs only the trajectory), calibrated intrinsics, images rectified to pinhole for the GFM, and a GPU of the class the authors used (12 GB). The building blocks are DA3, LightGlue and GTSAM.

## Practical lens

**Where it fits a parking stack.** A planner like TargetTree-RRT\* or LA3T\* needs to know where the pillars, walls and parked cars are. This paper is a way to get that geometry from cameras alone, without touching the existing localization. The mapping module needs only a trajectory, so any pose source would do, including a LiDAR or wheel-odometry-aided one. The fisheye handling also matches a car: track on raw fisheye, rectify to pinhole only for the depth model. Note that this means the raw surround cameras, not the stitched AVM top view.

**What would break on a real car.**

- **Moving cars and pedestrians.** Nothing in the pipeline handles dynamics. A car that drives past would leave a smear in the map, and a planner would treat it as an obstacle.
- **Holes.** Recall is 52–58%. Planning must distinguish "free" from "unknown", and a point cloud with gaps does not do that by itself.
- **Garage appearance.** Glossy floors, glass, white walls and identical pillars are hard for both depth prediction and LightGlue. With few matches the scale constraints get weak. The ScaRF dataset has low-texture corridors, but no garage.
- **Accuracy margins.** 2 cm per 10 m chunk indoors is good enough for parking. The 9–11 cm outdoors, and the 17–20% of points beyond 3 cm indoors, would need filtering or inflation before collision checking.
- **Compute.** A 12 GB laptop GPU gives 1.5 s per submap; a Jetson AGX Orin gives 7 s. At parking speed the lag may be acceptable, but the GPU is not free.

**What you could try in a week.** The code is public. Record a loop through a parking garage with a front fisheye camera, feed the mapping module with the poses from the most trusted localization available, and build the dense map. If a LiDAR map of the same garage exists, compute the paper's chunk-wise precision and error against it at 10 m chunks. Then answer the question that matters for parking: after projecting the map to a 2D occupancy grid, how many pillar and wall cells are missing or doubled?

**Paper opportunity.** "Is a camera-only foundation-model map good enough to plan a parking manoeuvre in?" Plan with a sampling-based parking planner on the ScaRF-style map and on a LiDAR map of the same garage, and compare success rate and clearance in narrow slots. Use the DA3 confidence to decide how much to inflate obstacles. A second gap the paper leaves open is dynamics: a version of the fusion step that recognizes and drops points on moving objects would be directly useful in a parking lot.

## Key terms

- **Geometric foundation model (GFM)**: a large feed-forward network that predicts dense 3D geometry (depth, sometimes poses) from a few images.
- **Depth Anything 3 (DA3)**: the GFM used here; it can take camera intrinsics and poses as extra inputs.
- **Decoupled design**: tracking and dense mapping are done by separate modules; here, classical SLAM and a GFM.
- **Submap**: the local piece of map built from one batch of keyframes, anchored to the SLAM pose of its central frame.
- **Frame-level / submap-level scale optimization**: least-squares problems that find one scale per frame, then one per submap, so that matched 3D points coincide under fixed poses.
- **Sim(3)**: a rigid transform plus a scale factor (7 degrees of freedom).
- **Precision / recall (reconstruction)**: the share of reconstructed points close to the ground truth / the share of the ground truth that is covered.
- **Chunk-wise evaluation**: aligning and scoring the map in pieces of fixed trajectory length, to separate local map quality from global drift.
