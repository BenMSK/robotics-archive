> **TL;DR** This is a stereo camera + IMU SLAM system that also builds a dense free/occupied map in real time. Two depth networks (left-right stereo and multi-view stereo) each predict a depth and a per-pixel "how sure am I" value, and that one value is used three times: to fuse the two depths, to decide how strongly each pixel changes the occupancy map, and to weight the factors that align submaps inside the estimator. On EuRoC the mesh error drops from 0.144 m (SimpleMapping) to 0.057 m while trajectory accuracy stays at OKVIS2's level, with mapping at 13 Hz.

| At a glance | |
|---|---|
| **Task** | Visual-inertial SLAM that outputs poses and a dense volumetric occupancy map a planner can use |
| **Input → output** | Stereo images + IMU → real-time pose + occupancy submaps with 2.5 cm voxels |
| **Core idea** | Teach the stereo and multi-view depth networks to predict a per-pixel uncertainty, fuse the two depths by inverse variance, and carry that uncertainty into the occupancy update and the map-alignment factor weights |
| **Tested on** | EuRoC (11 drone sequences; mesh quality on the 6 Vicon-room ones) and Hilti-Oxford (8 handheld challenge sequences) |
| **Headline result** | EuRoC mesh error 0.057 m vs 0.144 m for SimpleMapping; ATE 0.041 m causal / 0.030 m non-causal vs 0.043 / 0.030 for OKVIS2 |
| **Code** | Not stated in the paper |

## Why this paper

A sparse SLAM system gives you a trajectory and a cloud of landmark points. A planner cannot use that. To drive into a parking slot or fly through a doorway, it needs to know, for every small cell of space, whether the cell is free, occupied, or not yet seen. That is a dense **occupancy map**.

With a LiDAR, building one is easy, because every range reading is accurate to a few centimetres. With cameras only, the depth comes from a neural network, and it is good in some pixels and bad in others: a textured shelf two metres away is fine, a blank wall or the edge of a pillar is not. If every pixel is trusted equally, the bad pixels put phantom obstacles in free space and smear the walls.

This paper is about being honest with those bad pixels. It makes the networks say how uncertain each pixel is, and then it makes sure that number is respected everywhere it matters. For a reader moving from planning into SLAM, it is a compact example of a principle that shows up all over robust estimation: weight every measurement by how much you trust it, and get the trust from data, not from a rule of thumb.

## Before you read

- **Visual-inertial SLAM as a factor graph.** The unknowns are the robot states (position, orientation, velocity, IMU biases) at a set of times. Each measurement adds a **factor**: a residual that is zero when the states agree with the measurement, together with a weight that says how precise the measurement is. The estimator finds the states that make the weighted sum of squared residuals smallest. Here the base system is OKVIS2, whose factors are reprojection errors of sparse landmarks, IMU pre-integration and relative poses.
- **Depth from stereo and the baseline.** Two cameras a distance b apart see the same point shifted by a **disparity** u (in pixels). Depth is d = f·b / u, with f the focal length in pixels. A far point has a tiny disparity, so a small disparity error becomes a large depth error. A wider baseline helps far depth, but a stereo rig's baseline is fixed and small.
- **Multi-view stereo (MVS).** Instead of two cameras at one instant, use one camera at several instants as it moves. The baseline is now as wide as the motion, which is good for far objects. The catch: it needs motion, and it needs to know the camera poses, so it depends on the SLAM estimate. The paper calls this "motion stereo" and the fixed rig "static stereo".
- **Occupancy and log-odds.** Each voxel stores the probability P that it is occupied. For easy updating it is stored as the **log-odds** l = log(P / (1 − P)). Zero means "50/50", negative means "probably free", positive means "probably occupied". The surface of an object is where the value crosses zero.
- **Learned (aleatoric) uncertainty.** A network can output two numbers per pixel: a prediction and a spread σ. It is trained with a loss that punishes being wrong but lets the network reduce the punishment by admitting a large σ, at a price. The result is a σ that is large exactly where the prediction tends to be wrong. "Aleatoric" means uncertainty caused by the data itself (no texture, an occlusion edge), as opposed to uncertainty from the network never having seen such a scene.

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| Sparse VI-SLAM (OKVIS2, ORB-SLAM3, OpenVINS, VINS-Fusion) | Tracks a few hundred landmarks, minimises reprojection and IMU errors | The map is a point cloud. Free and occupied space are not modelled, so a planner cannot use it. |
| Dense mapping with a heuristic noise model (Supereight2) | Fuses depth images into voxels, assuming depth noise grows linearly or with the square of depth | The quadratic model assumes the same disparity error in every pixel. That is wrong on textureless walls and at object edges. |
| Dense mapping on top of SLAM (SimpleMapping, SigmaFusion) | Takes poses from a SLAM system, fuses network depth into a map | Nothing flows back: the map does not help the estimator. The paper adds that SigmaFusion is memory intensive. |
| LiDAR-visual-inertial SLAM with occupancy-to-point factors (the authors' earlier work) | Aligns LiDAR points to occupancy submaps inside the factor graph | It was built for precise LiDAR points. Network depth is noisy, so each point needs its own weight. |
| One depth source only | Stereo network alone, or MVS network alone | Stereo is weak at long range. MVS needs motion and good poses. |

The gap is the same in every row: nobody carries a statistically meaningful, per-pixel depth uncertainty from the network all the way into the map and into the estimator.

## Key idea

Predict one uncertainty per pixel and use it three times.

1. **Fusion.** Stereo depth and MVS depth for the same pixel are averaged with weights 1/σ². Whichever network is more sure gets more say.
2. **Mapping.** When the fused depth is written into the occupancy map, an uncertain pixel makes a soft, blurry update and a confident pixel makes a sharp one.
3. **Estimation.** When dense depth is used to align a camera frame or a submap to another submap, each point's residual is weighted by its uncertainty, so noisy points cannot pull the pose.

**An analogy.** Two people estimate how far away a wall is. One uses a short tape measure and is always available (static stereo). The other paces around the room and triangulates, which works well for far walls but only when there is room to walk (motion stereo). If each also says "give or take 5 cm" or "give or take half a metre", you can combine the two estimates sensibly. You then draw the wall on your floor plan with a thick pencil where you are unsure and a thin pen where you are sure. And when you later line up two floor plans, you match the pen lines first and mostly ignore the pencil.

| | Before | This paper |
|---|---|---|
| Depth noise model | A formula in depth only (linear or quadratic) | Predicted per pixel by the network |
| Depth sources | One network | Stereo + MVS, fused by inverse variance |
| Map → estimator feedback | None, or built for LiDAR | Frame-to-map and map-to-map factors with per-point weights |
| Map structure | One global volume, or submaps aligned afterwards | Submaps whose poses are states in the factor graph |

![Figure 1 (top). The output on a Hilti-Oxford sequence: the estimated trajectory (black line) and the occupancy submaps, each drawn as a mesh in its own colour. The inset is one of the camera images, a staircase. (From the paper.)](fig1.jpg)

Figure 1 shows what the system produces. Each coloured patch is one submap. The black line is the trajectory. Submaps overlap, and when the estimator corrects a pose, the whole submap attached to it moves with it.

## How it works

```flow
1. Estimate the state | OKVIS2 factor graph: reprojection errors, IMU pre-integration and relative-pose factors give the pose in real time.
2. Predict depth twice | A stereo network on the left-right pair and an MVS network on 8 posed left images each output depth and a per-pixel σ.
3. Fuse the two depths | Inverse-variance weighting per pixel gives one depth map and one σ map.
4. Update the occupancy submap | A piecewise-linear sensor model whose slope depends on σ writes log-odds into 2.5 cm voxels.
5. Manage submaps | Start a new submap when overlap with the latest one drops below 0.2, and find the oldest covisible submap.
6. Add map factors | Frame-to-map and map-to-map occupancy-to-point residuals, each weighted by map and depth uncertainty.
7. Optimise and move submaps | The factor graph is solved again and the corrected poses carry their submaps with them.
```

![Figure 2. Block diagram. Images and IMU enter the visual-inertial estimator (grey). The stereo network (blue) and the MVS network (orange, fed with poses and sparse depth from the estimator) produce depth, which is fused and written into the submaps. The submaps come back to the estimator as frame-to-map and map-to-map factors. (From the paper.)](fig3.jpg)

Figure 2 is the same pipeline as a loop. Follow the arrows on the right: depth goes into the submaps, and the submaps come back as factors. That return path is what "tightly coupled" means here.

### Step 1: Estimate the state

The state at each time is

```
x = [ position, orientation (quaternion), velocity, gyro bias, accelerometer bias ]
```

all expressed for the sensor (IMU) frame S in a gravity-aligned world frame W. The estimator is OKVIS2. It minimises a cost with five groups of terms:

```
c(x) = ½ Σ ρ_c( e_rᵀ W_r e_r )          reprojection of sparse landmarks, Cauchy robust loss
     + ½ Σ e_sᵀ W_s e_s                  IMU pre-integration between consecutive states
     + ½ Σ e_pᵀ W_p e_p                  relative-pose factors in the pose graph
     + ½ Σ ρ_t( e_o2pᵀ W_o2p e_o2p )     frame-to-map occupancy-to-point factors, Tukey robust loss
     + ½ Σ ρ_t( e_o2pᵀ W_o2p e_o2p )     map-to-map occupancy-to-point factors, Tukey robust loss
```

Each `e` is a residual vector and each `W` is its weight matrix, the inverse of the residual's covariance. The first three lines are plain OKVIS2. `W_r` comes from the pixel noise of the keypoints, `W_s` from propagating IMU noise, and `W_p` from marginalising landmarks when old frames are turned into pose-graph edges. The robust losses ρ shrink the influence of residuals that are far too large to be honest noise.

The last two lines are what this paper weights with learned uncertainty. They are explained in Step 6. Everything in between is about producing the depth and the map those two lines need.

### Step 2: Predict depth twice, each with an uncertainty

**Stereo network.** The base is Unimatch, fine-tuned on the TartanAir dataset starting from pretrained weights (our reading of the sentence), with its post-refinement stage removed for speed. Unimatch outputs only a disparity. The authors add a second decoder (adopted from MonoDepth2) after the correlation volume that outputs a per-pixel σ_u, and train only that decoder with the other weights frozen. The loss is

```
L_st = L_u + L_∇ux + L_∇uy
L_u  = Σ over pixels  |u − u_gt| / σ_u  +  log σ_u
```

`u` is the predicted disparity, `u_gt` the ground truth, `σ_u` the predicted spread. This is the negative log-likelihood of a Laplace distribution. The first term says "be wrong by few σ". The second says "do not make σ large for free".

A numeric example. Suppose a pixel's disparity is off by 2 px.

- If the network claims σ = 0.5: loss = 2/0.5 + log 0.5 = 4 − 0.69 = 3.31.
- If it claims σ = 2: loss = 1 + 0.69 = 1.69.
- If it claims σ = 8: loss = 0.25 + 2.08 = 2.33.

The loss is lowest when σ equals the typical size of the error. So after training, σ_u is the network's forecast of its own error at that pixel.

The two extra terms `L_∇ux` and `L_∇uy` apply the same loss to the horizontal and vertical *differences* of the disparity map, which the paper adds "for sharper uncertainty output". The spread of a difference of two pixels is

```
σ_∇ux = sqrt( σ_u(x+1, y)² + σ_u(x−1, y)² )
```

and likewise in y. This is the usual rule that variances add when you subtract two independent quantities.

The disparity is then turned into a depth, and its σ follows by linearisation:

```
d_st = f · b / u          σ_st = ( f · b / u² ) · σ_u
```

`f` is the rectified focal length, `b` the stereo baseline. Toy numbers for illustration, not from the paper (except the 11 cm EuRoC baseline, which is in the caption of the paper's Figure 3): take f = 300 px, so f·b = 33.

- u = 16.5 px → d = 2.0 m. With σ_u = 0.5 px, σ_st = 33 / 272 × 0.5 ≈ 0.06 m.
- u = 6.6 px → d = 5.0 m. With the same σ_u, σ_st = 33 / 43.6 × 0.5 ≈ 0.38 m.

The same half-pixel error costs 6 cm at 2 m and 38 cm at 5 m. That factor of (5/2)² is the "quadratic model" older systems hard-code. The difference here is that σ_u is no longer the same in every pixel.

**MVS network.** The base is the network from SimpleMapping. It takes 8 left-camera images with their latest poses from the factor graph, plus a sparse depth map made from the SLAM landmarks, which narrows the range of depths the network has to search. The paper says the 8 views are chosen "with a varying baseline of 3 cm or 10 cm"; our reading is that this is the minimum spacing between selected views, set per dataset. In the paper's Figure 3 the widest baseline among the 8 views is 50 cm, against 11 cm for the stereo rig.

The authors add an uncertainty decoder with the same architecture as the depth decoder and train it on ScanNet with everything else frozen. This network works in log-depth:

```
L_mvs = Σ over pixels  |log d − log d_gt| / σ_l  +  log σ_l
d_mvs = exp(log d)        σ_mvs = d_mvs · σ_l
```

`σ_l` is an uncertainty on log-depth, which is the same as a *relative* error. σ_l = 0.02 means "about 2% of the depth", so 0.10 m at 5 m.

**Calibration.** After training, each network's σ is multiplied by one constant gain, chosen so that on a validation set the average Mahalanobis distance (error divided by σ) equals 1. Without this, a network that is systematically over- or under-confident would distort every later step.

Both networks run at 10 Hz on images downsampled to 512 × 384.

### Step 3: Fuse the two depths

For each pixel there are now two estimates, (d_st, σ_st) and (d_mvs, σ_mvs). Assuming their errors are independent, the best combination is

```
σ_fuse² = 1 / ( 1/σ_st² + 1/σ_mvs² )
d_fuse  = σ_fuse² · ( d_st/σ_st² + d_mvs/σ_mvs² )
```

In words: a weighted average where each weight is 1/σ², and a fused variance that is smaller than either input.

Continue the toy pixel at about 5 m. Stereo says 5.30 m ± 0.38 m, MVS says 5.00 m ± 0.10 m.

- Weights: 1/0.38² ≈ 6.9 for stereo, 1/0.10² = 100 for MVS.
- d_fuse = (6.9 × 5.30 + 100 × 5.00) / 106.9 ≈ 5.02 m.
- σ_fuse = sqrt(1/106.9) ≈ 0.097 m.

MVS wins almost completely here. For a near object the roles can flip, and where MVS reports a very large σ (an occlusion edge, say) the stereo value passes through nearly unchanged.

![Figure 3. One EuRoC frame. Left column: predicted inverse depth (bright = near). Right column: predicted standard deviation (blue = sure, red = unsure). Top: stereo network, 11 cm baseline. Middle: MVS network, up to 50 cm baseline over 8 views. Bottom: the fusion. Look at the fan in the centre and at the background. (From the paper.)](fig4.jpg)

Figure 3 is the paper's own illustration of this step. The paper's reading: the fan stand has more detailed depth in the stereo network, while farther objects are sharper in the MVS network, and the fusion keeps the better of each. Read off the right column: the stereo σ is a moderate haze over much of the background, the MVS σ is very low on surfaces but deep red in bands around the fan and along object outlines, and the fused σ is low almost everywhere with only thin outlines left.

### Step 4: Update the occupancy submap

Each submap is an octree with adaptive resolution (Supereight2), with the finest voxels at 2.5 cm. For each pixel, the mapper walks along the camera ray and gives every voxel on the way a log-odds value `l` from an **inverse sensor model**. Let `d_r` be the signed distance along the ray from the voxel to the measured surface: negative in front of the surface, positive behind it.

```
l = l_min                       if d_r < −3σ_d              clearly in front: free
l = ( |l_min| / (3σ_d) ) · d_r  if −3σ_d ≤ d_r < τ/2        a ramp through zero at the surface
l = l_max                       if τ/2 ≤ d_r < τ            just behind the surface: occupied
```

`l_min` is the "certainly free" value (−5.015 in the paper). `σ_d` is the depth standard deviation of that pixel, here σ_fuse. `τ` is an assumed surface thickness, proportional to the measured depth (the paper does not give the factor). `l_max` follows from continuity of the ramp, which gives |l_min| · τ / (6σ_d). The model says nothing about voxels more than τ behind the surface, which is right: the camera cannot see there.

The whole effect of uncertainty is in the slope |l_min| / (3σ_d). Take a voxel 3 cm in front of the measured surface.

- Confident pixel, σ_d = 2 cm: l = (5.015 / 0.06) × (−0.03) ≈ −2.5. "Quite surely free."
- Unsure pixel, σ_d = 10 cm: l = (5.015 / 0.30) × (−0.03) ≈ −0.5. "Slightly more likely free than not."

A confident pixel draws a thin, sharp surface. An unsure pixel spreads its vote over a 30 cm band on the near side and commits to little.

Repeated observations of the same voxel are combined as a running mean:

```
L_k = ( L_{k−1} · w_{k−1} + l ) / ( w_{k−1} + 1 )       w_k = min( w_{k−1} + 1, w_max )
```

`L` is the stored value and `w` the number of observations so far, capped at `w_max` (value not given). Example: a voxel holds L = −2.0 after 4 observations and a new ray says l = +1.0. The new value is (−8 + 1) / 5 = −1.4. The cap means that after `w_max` observations each new one still counts for 1/(w_max + 1), so the map can still change.

Supereight2 on its own picks σ_d from a linear or quadratic formula in depth. The paper's change in this step is small to state and large in effect: σ_d comes from the network, pixel by pixel.

### Step 5: Manage submaps

A single global volume cannot be corrected after a loop closure without re-integrating everything. So the map is cut into **submaps**, each rigidly attached to the sensor pose at the moment the submap was started. When the estimator moves that pose, the submap moves with it.

- **When to start a new one.** The system tracks how much of the current depth frustum (the pyramid of space the camera sees) overlaps the latest submap. It estimates this by sampling points in the frustum and checking whether they were already observed in that submap. When the overlap falls below ε_vol = 0.2, a new submap starts. This keeps submaps evenly spread, with enough overlap to align them but not so much that they are redundant.
- **Which submap to align against.** For the latest submap, the system records which other submaps share sparse landmarks with it (covisibility). Among those sharing at least M_min = 100 landmark points, it picks the **oldest**. Aligning against the oldest overlapping submap is what gives a geometric loop closure: if the robot returns to a place it mapped long ago, the new geometry is tied to the old geometry, not just to the previous submap.

### Step 6: Add the map factors

The **occupancy-to-point** residual asks one question of a 3D point: according to the map, how far is this point from a surface?

```
e_o2p = L( T · p ) / ‖∇L‖
```

`p` is a point obtained by back-projecting a pixel with its network depth. `T` moves it from the frame where it was measured into the frame of the submap it is compared with, and it is `T` that contains the poses being estimated. `L(·)` is the submap's log-odds at that position, and `∇L` is the spatial gradient of the log-odds there. A point on a surface should sit exactly where L = 0. Dividing by the gradient magnitude converts "log-odds units" into metres.

Example: the map reads L = 0.8 at the transformed point and the log-odds change by 40 per metre there. Then e = 0.8 / 40 = 0.02 m: the point is 2 cm on the occupied side of the surface. The optimiser will nudge the pose to bring it back. Compared with ICP, there is no search for a matching point; the map is queried directly.

There are two versions.

| Factor | Points come from | Aligned against | Max points |
|---|---|---|---|
| Frame-to-map | The current frame's **stereo** depth | The most overlapping submap of that frame | 200 |
| Map-to-map | The **fused** depth that was integrated into submap m | The most overlapping submap of m | 1000 |

Why stereo for the live frame? The stereo network needs no pose, so the factor can be built before the optimisation runs. The MVS depth needs up-to-date poses, so it only exists afterwards. When more points are available than the limit, the paper keeps the ones with the lowest uncertainty (our reading of "we downsample the points with the lowest uncertainty").

Now the weight, which is where the uncertainty enters the estimator:

```
w_o2p = 1 / ( σ_map² + σ_d² )        σ_map = |l_min| / ( 3 · ‖∇L‖ )
```

`σ_d` is the network's depth uncertainty for that point. `σ_map` is the uncertainty already baked into the map. It comes from inverting the ramp of Step 4: there the slope was |l_min| / (3σ), so a measured slope ‖∇L‖ corresponds to σ = |l_min| / (3‖∇L‖). A steep, crisp surface in the map means a small σ_map. A shallow, blurry one means a large σ_map.

With the same numbers as above, ‖∇L‖ = 40 per metre gives σ_map = 5.015 / 120 ≈ 0.042 m.

- A confident point, σ_d = 0.03 m: w = 1 / (0.00175 + 0.0009) ≈ 378.
- An unsure point, σ_d = 0.15 m: w = 1 / (0.00175 + 0.0225) ≈ 41.

The unsure point counts about nine times less. In the LiDAR version of this factor every point was treated as equally precise. With camera depth that would let the worst pixels steer the pose.

### Step 7: Optimise and move the submaps

The full cost of Step 1 is minimised with Ceres. The real-time estimator runs on recent frames and keyframes, and loop-closure optimisations run in the background. After each optimisation the submap poses are updated, so the set of submaps stays globally consistent. A mesh for display or evaluation is extracted from each submap with marching cubes and the meshes are placed with the submap poses.

All experiments ran on a PC with an Intel i7-13700 CPU and an Nvidia RTX 3080 GPU, with the same parameters within each dataset.

## Worked example

**Part 1. One pixel on a far wall.** Toy numbers for illustration, not from the paper. A car's stereo camera looks down a garage aisle at a painted wall about 5 m away. The wall has little texture.

| Stage | What happens | Value |
|---|---|---|
| Stereo network | Small disparity, no texture, so a large σ | 5.30 m ± 0.38 m |
| MVS network | The car has moved 40 cm, so the baseline is wide | 5.00 m ± 0.10 m |
| Fusion (Step 3) | Weights 6.9 vs 100 | 5.02 m ± 0.097 m |
| Occupancy (Step 4) | Ramp from 29 cm in front of the wall | A voxel 3 cm in front gets l ≈ −0.52 |
| Factor weight (Step 6) | σ_map = 0.042 m, σ_d = 0.097 m | w ≈ 90 |

Now compare with what a stereo-only system with the quadratic model would do. If its formula happened to assign σ = 0.10 m to this pixel, it would write a sharp wall at 5.30 m, 28 cm behind the real one, and use it at nearly full weight for alignment. The fused pipeline puts the wall within 2 cm and knows how sure it is.

**Part 2. What the paper shows.** The second half of the paper's Figure 1 is this comparison on real data.

![Figure 1 (bottom). The same staircase reconstructed twice. Left: with stereo + MVS fusion and learned uncertainty. Right: with stereo depth and the heuristic uncertainty model. The right mesh has more floating fragments in the open space and a rougher wall. (From the paper.)](fig2.jpg)

In Figure 1 (bottom), the left mesh uses the fused depth and the right mesh uses stereo depth with the heuristic model. The paper describes the left one as less noisy and more complete. Read off the picture: the right mesh has many small floating blobs in what should be free space above the stairs. For a planner those blobs are obstacles that do not exist.

The numbers behind this, averaged over the six EuRoC Vicon-room sequences (the ablation table):

| Configuration | Mesh error | Completeness |
|---|---|---|
| Stereo network + heuristic σ | 0.080 m | 50.38% |
| + learned σ | 0.072 m | 50.31% |
| + fusion with MVS | 0.057 m | 55.40% |

Learned uncertainty alone makes the surface more accurate but does not add coverage. Fusion with MVS does both.

## Results

**Setup.** Two public datasets. **EuRoC**: a drone with a stereo camera and IMU, 11 sequences, with a ground-truth trajectory and, for the Vicon room, a millimetre-accurate point cloud. **Hilti-Oxford**: a handheld device with 5 cameras and an IMU, with sparse ground-truth positions and millimetre-accurate dense point clouds; all 5 cameras feed the estimator, the 2 front cameras feed the stereo network and the front-left camera feeds the MVS network, and camera-IMU extrinsics are calibrated online.

**Metrics.**

- **ATE** (absolute trajectory error, RMSE in metres) after aligning the estimated trajectory to ground truth in SE(3). Lower is better.
- **Causal vs non-causal.** Causal: each pose is judged as it was estimated at that moment, using only past data. This is what a controller would see. Non-causal: the final trajectory after all loop closures.
- **Hilti score.** The paper describes it as the position error range [1, 10] cm scaled to [0, 100] points, summed over sequences. Higher is better; our reading is that an error near 1 cm earns the most points and an error above 10 cm earns none.
- **Mesh accuracy**: mean distance from every estimated mesh vertex to the ground truth, with no outlier threshold, in metres. Lower is better.
- **Completeness**: share of ground-truth vertices that have an estimated vertex within 0.2 m. Higher is better.

**EuRoC, causal ATE (m)**

| Sequence | VINS-Fusion / DVI-SLAM | OKVIS2 | Ours |
|---|---|---|---|
| MH01 | 0.166 / 0.042 | 0.034 | 0.034 |
| MH02 | 0.152 / 0.046 | 0.029 | 0.031 |
| MH03 | 0.125 / 0.081 | 0.039 | 0.037 |
| MH04 | 0.280 / 0.072 | 0.065 | 0.072 |
| MH05 | 0.284 / 0.069 | 0.087 | 0.081 |
| V101 | 0.076 / 0.059 | 0.037 | 0.035 |
| V102 | 0.069 / 0.034 | 0.031 | 0.028 |
| V103 | 0.114 / 0.028 | 0.035 | 0.029 |
| V201 | 0.066 / 0.040 | 0.039 | 0.033 |
| V202 | 0.091 / 0.039 | 0.030 | 0.028 |
| V203 | 0.096 / 0.055 | 0.041 | 0.041 |
| **Avg** | 0.138 / 0.051 | 0.043 | **0.041** |

**EuRoC, non-causal ATE (m)**

| Sequence | ORB-SLAM3 | OKVIS2 | Ours |
|---|---|---|---|
| MH01 | 0.036 | 0.021 | 0.019 |
| MH02 | 0.033 | 0.020 | 0.019 |
| MH03 | 0.035 | 0.032 | 0.029 |
| MH04 | 0.051 | 0.059 | 0.071 |
| MH05 | 0.082 | 0.061 | 0.066 |
| V101 | 0.038 | 0.035 | 0.035 |
| V102 | 0.014 | 0.014 | 0.014 |
| V103 | 0.024 | 0.020 | 0.021 |
| V201 | 0.032 | 0.023 | 0.024 |
| V202 | 0.014 | 0.019 | 0.016 |
| V203 | 0.024 | 0.027 | 0.022 |
| **Avg** | 0.035 | 0.030 | 0.030 |

OKVIS2 numbers were produced by the authors; VINS-Fusion numbers are quoted from the ORB-SLAM3 paper, and DVI-SLAM and ORB-SLAM3 numbers from their own papers.

**EuRoC, mesh quality.** SimpleMapping is a monocular-inertial system, so the authors add **Ours-Mono**: their pipeline with left images only and no stereo network.

| Sequence | Mesh error m (SimpleMapping / Ours-Mono / Ours) | Completeness % (SimpleMapping / Ours-Mono / Ours) |
|---|---|---|
| V101 | 0.176 / 0.076 / 0.042 | 40.58 / 41.74 / 44.28 |
| V102 | 0.123 / 0.073 / 0.041 | 55.07 / 54.96 / 58.38 |
| V103 | 0.161 / 0.093 / 0.048 | 47.74 / 55.92 / 68.48 |
| V201 | 0.155 / 0.090 / 0.072 | 41.93 / 39.62 / 43.64 |
| V202 | 0.156 / 0.073 / 0.069 | 56.37 / 54.79 / 57.66 |
| V203 | 0.090 / 0.089 / 0.072 | 62.58 / 58.42 / 59.96 |
| **Avg** | 0.144 / 0.082 / **0.057** | 50.71 / 50.91 / **55.40** |

![Figure 4. Top view of the reconstructed V102 room, coloured by distance to the ground-truth point cloud (blue = 0 m, red = 0.4 m). Left: this paper. Right: SimpleMapping. Look along the walls: the right mesh has red and green bands at the room's edges and spikes outside the room. (From the paper.)](fig5.jpg)

Figure 4 shows where the mesh error comes from. Both meshes are blue (accurate) on the floor in the middle of the room. The difference is at the borders: SimpleMapping's mesh (right) has thick red and yellow bands along the walls and fragments outside the room, while this paper's mesh (left) stays mostly blue and green at the edges. The paper's own summary is that the improvement is "especially along the edge of the room".

**Hilti-Oxford, localization score (higher is better)**

| Sequence | Causal: OKVIS2 / Ours | Non-causal: BAMF-SLAM / XR Penguin | Non-causal: OKVIS2 / Ours |
|---|---|---|---|
| exp01 | 8.46 / 4.62 | 15.38 / 40.00 | 45.38 / 55.38 |
| exp02 | 4.09 / 0.45 | 4.55 / 16.82 | 15.91 / 24.09 |
| exp03 | 0.00 / 0.00 | 8.24 / 16.47 | 0.00 / 0.00 |
| exp07 | 6.67 / 15.00 | 1.67 / 11.67 | 15.00 / 21.67 |
| exp09 | 5.00 / 2.50 | 1.25 / 15.00 | 10.62 / 16.88 |
| exp11 | 4.00 / 2.00 | 2.00 / 20.00 | 36.00 / 38.00 |
| exp15 | 14.44 / 20.00 | 7.78 / 24.67 | 47.78 / 43.33 |
| exp21 | 0.00 / 0.00 | 0.00 / 4.00 | 0.00 / 0.00 |
| **Total** | 42.66 / 44.57 | 40.86 / 150.62 | 170.70 / **199.35** |

The paper adds that the causal score corresponds to a mean position error of 13.3 cm and the non-causal score to 6.1 cm, "in sequences from which the score was obtained", and that at the time of writing the method ranked first on the leaderboard among published methods. On exp04, where a ground-truth point cloud exists, the mesh has 9.4 cm accuracy and 62.2% completeness. That is the scene in Figure 1.

**Ablation (EuRoC averages)**

| Configuration | ATE causal / non-causal (m) | Mesh error (m) | Completeness (%) |
|---|---|---|---|
| OKVIS2 baseline | 0.043 / 0.030 | – | – |
| + stereo network, heuristic σ | 0.045 / 0.032 | 0.080 | 50.38 |
| + learned uncertainty | 0.043 / 0.031 | 0.072 | 50.31 |
| + depth fusion (full method) | 0.041 / 0.030 | 0.057 | 55.40 |

**Timing (mean ± σ, ms)**

| Component | OKVIS2 | Ours |
|---|---|---|
| VI optimisation | 24.2 ± 5.3 | 34.3 ± 6.6 |
| Occupancy update | – | 11.6 ± 3.6 |
| Stereo network | – | 56.3 ± 24.1 |
| MVS network | – | 75.9 ± 9.7 |

How to read these numbers:

- **The gain is in the map, not the trajectory.** Mesh error falls by 60% against SimpleMapping (0.144 → 0.057 m). ATE moves from 0.043 to 0.041 m causal and does not move at all non-causal (0.030 m). The paper says so itself: the fused depth "could not achieve 3 cm-level accuracy", so it cannot improve a trajectory that is already that good.
- **Per sequence it is mixed.** Causal: better than OKVIS2 on 7 of 11 sequences, equal on 2, worse on 2 (MH02, MH04). Non-causal: better on 5, equal on 2, worse on 4 (MH04 is 0.071 vs 0.059).
- **Dense factors with a bad noise model hurt.** In the ablation, adding stereo-depth factors with the heuristic σ makes ATE *worse* than the baseline (0.045 vs 0.043 causal). Learned uncertainty brings it back, and fusion pushes it slightly below. This is the clearest evidence in the paper that the weighting matters.
- **What "10%" and "29%" mean.** The text says mapping accuracy improves 10% from learned uncertainty and 29% from depth fusion. From the table, 0.080 → 0.072 is 10%, and 0.080 → 0.057 is 29%. So the 29% is measured from the stereo-only row and includes the uncertainty step; fusion on top of learned uncertainty (0.072 → 0.057) is 21%.
- **"Highest accuracy and completeness" holds on average.** On V203, SimpleMapping's completeness (62.58%) is higher than the full method's (59.96%). Ours-Mono beats SimpleMapping on mesh error everywhere, but its completeness is lower on 4 of 6 sequences.
- **Hilti: the non-causal result is the strong one.** 199.35 vs 170.70 for OKVIS2 and 150.62 for XR Penguin. The causal gain is small (44.57 vs 42.66) and comes from two sequences (exp07, exp15); on four others the causal score is lower than OKVIS2. Both OKVIS2 and this method score zero on exp03 and exp21, where the two leaderboard methods score points.
- **A small table inconsistency.** The XR Penguin entries as printed add up to 148.63, not the 150.62 shown in the Total row. The other columns add up correctly.
- **Speed.** 34.3 ms per optimisation is the paper's 29 Hz (OKVIS2: 24.2 ms, 41 Hz). The MVS network at 75.9 ms is the bottleneck, which gives the 13 Hz mapping rate. The two networks use 3.51 GB of GPU memory. The text says timing was measured on MH01.

## Limitations

What the authors name as future work:

- **Dynamic objects** are not handled. A moving object would be fused into the map as if it were static.
- **Only aleatoric uncertainty.** The networks estimate noise from the image content. They do not know when a scene is unlike anything they were trained on (epistemic uncertainty).
- **No planner in the loop.** The occupancy map is described as "directly usable" for planning and control, but the paper does not use it for either.

What we notice:

- **Localization barely improves**, and gets worse on some sequences. The case for the tight coupling rests on the map quality and on the ablation's 0.045 → 0.041.
- **The independence assumption is optimistic.** The stereo and MVS networks both look at the same left image. Their errors on a blank wall or a reflection are probably correlated, and then the fused σ is too small. The paper does not test this.
- **The uncertainty itself is never evaluated.** There is no calibration plot or likelihood score. Calibration is one constant gain per network, fitted on a validation set the paper does not specify.
- **Map quality is measured on a surface mesh only.** For planning, wrong free space matters as much as surface accuracy, and no free-space metric is reported.
- **Small scenes and a desktop GPU.** EuRoC is a drone in a machine hall and a Vicon room, and Hilti-Oxford is walked by hand. There is no vehicle-scale test, no memory figure for the map, and no timing on embedded hardware.
- **Missing details.** `w_max`, the surface-thickness factor for τ, the Tukey and Cauchy parameters, and the per-dataset MVS baseline are not given. There is no ablation separating frame-to-map from map-to-map factors.
- **A typo.** The implementation section says the MVS uncertainty is trained "using the loss (13)". Equation 13 is the log-depth-to-depth conversion; the MVS loss is Equation 12.

## Questions you might have

**Q. If the trajectory hardly improves, why couple the map to the estimator at all?**
Two reasons the paper supports. First, the submap poses are states of the factor graph, so after a loop closure the dense map is corrected for free; a map built on top of a finished trajectory would need re-integration. Second, the map-to-map factors tie new geometry to old geometry directly, which gives a loop-closure constraint that does not depend on matching sparse features. Whether this helps more in larger or more feature-poor places than EuRoC is not shown.

**Q. Why not keep the quadratic noise model? It is physically motivated.**
It is, and the paper calls it "a good approximation". But it assumes the disparity error is the same in every pixel. On a textureless wall or at an occlusion edge the disparity error is several times larger than on a textured surface at the same depth. The ablation shows the cost: replacing the heuristic with the learned σ cuts mesh error from 0.080 to 0.072 m and removes the ATE penalty of the dense factors.

**Q. Why two networks instead of one better one?**
Because the two have opposite strengths that no single fixed baseline has. Stereo works when the robot is standing still and is good up close. MVS has a wide baseline for far structure but needs motion and correct poses. The paper states that the method "does not depend on a specific network"; Unimatch and the SimpleMapping MVS network are simply the pair the authors found to work well in real scenes.

**Q. How is the occupancy-to-point factor different from ICP against the map?**
ICP searches for the closest map point to each measured point and minimises that distance, alternating between matching and solving. Here there is no matching step: the map is a continuous field, and the residual is the field's value at the point, converted to metres by the gradient. It sits inside the same optimisation as the IMU and reprojection terms, so all sensors are balanced by their covariances in one solve.

**Q. What happens when the networks are confidently wrong?**
Then the method has no defence other than the Tukey robust loss on the map factors, which limits residuals that are grossly inconsistent with the rest. A confident wrong depth still goes into the occupancy map with a sharp update. The running mean in the map will average it out only if later observations disagree. This is the epistemic-uncertainty gap the authors list as future work.

**Q. What would I need to run this myself?**
A calibrated stereo camera with an IMU, a GPU with about 3.5 GB free for the two networks, OKVIS2 as the estimator and Supereight2 as the mapper. You would also need to add and train the two uncertainty decoders (the stereo one on a dataset with ground-truth disparity, the MVS one on ScanNet as in the paper) and fit the calibration gains. The paper does not say whether its code or weights are released.

## Practical lens

**Where it fits a parking stack.** This is the missing layer between a camera-based SLAM system and a sampling-based parking planner. Such planners need a collision map, and in a GNSS-denied garage without a LiDAR that map has to come from cameras. This paper produces exactly that: a metric occupancy volume, in submaps that stay consistent after loop closure. The idea also echoes an AVM SLAM paper (Sensors 2023), where points in GICP were weighted to cope with AVM distortion error. The lesson here is the next step along the same line: learn the weight per pixel, and use the same weight in the map and in the estimator.

**What would break on a real car.**

- **Dynamic objects.** Cars pulling out and pedestrians would be fused into the map. The authors say this is not handled.
- **Garage appearance.** Painted walls, glossy floors and repeated pillars are where depth networks are confidently wrong, and the uncertainty decoders were trained on TartanAir and ScanNet, not on garages. Only aleatoric uncertainty is modelled, so the networks cannot flag "I have never seen a place like this".
- **Camera model.** The networks take rectified pinhole images at 512 × 384. AVM fisheye cameras would need a different depth front end, and the stereo branch needs an actual stereo pair.
- **Loop detection.** The submap to align against is chosen by co-observed sparse landmarks. In a garage where every pillar looks the same, that choice can be wrong, and a wrong map-to-map factor is a strong constraint.
- **Compute and scale.** A desktop RTX 3080 and room-scale scenes. Memory for 2.5 cm voxels over a whole parking level is not reported.

**What you could try in a week.** Do not rebuild the system. Test its premise on real garage data. Record one garage loop with a stereo camera and an IMU, plus a LiDAR for reference depth. Run a stock stereo network, project the LiDAR points into the image as ground truth, and plot disparity error against depth, separately for textured and textureless regions. If the error at a fixed depth varies by several times between regions, the quadratic model is wrong for that garage and a learned σ is worth the effort. As a second step, build two occupancy grids from the same depth images, one with a single σ formula and one with σ scaled by the measured error, and count phantom-occupied cells in the aisle.

**Paper opportunity.** The authors' own last sentence is the opening: close the loop with navigation. An uncertainty-aware occupancy map lets a planner treat "probably free" and "certainly free" differently. For narrow parking, where parking planners work within centimetres of obstacles, a clearance cost that grows with the map's σ_map could trade path length against the risk of a depth error, and success rate in a camera-only garage would be the metric. A second, smaller angle from the SLAM side: a learned per-point uncertainty for AVM ground points, feeding weighted GICP, as a data-driven successor to the hand-designed weights in the Sensors 2023 paper.

## Key terms

- **Occupancy map**: a volumetric map that stores, for each voxel, how likely it is to be occupied; it represents free space explicitly.
- **Log-odds**: log(P / (1 − P)) of the occupancy probability; zero at the surface, negative in free space, positive inside objects.
- **Inverse sensor model**: the rule that turns one depth measurement into log-odds values for the voxels along its ray.
- **Aleatoric uncertainty**: uncertainty caused by the measurement itself (no texture, edges), which a network can learn to predict per pixel.
- **Multi-view stereo (MVS)**: depth for a reference image from several other images with known poses; "motion stereo" when the views come from one moving camera.
- **Inverse-variance fusion**: combining two estimates with weights 1/σ²; the result has a smaller variance than either.
- **Submap**: a local map attached to one pose, so that correcting the pose moves the whole local map.
- **Occupancy-to-point factor**: a residual that measures how far a depth point is from the zero level of a submap's log-odds, used for frame-to-map and map-to-map alignment.
- **Causal / non-causal evaluation**: accuracy of poses as estimated online vs accuracy of the final loop-closed trajectory.
