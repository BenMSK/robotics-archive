> **TL;DR** A map-based localizer for 15 m port vehicles that fuses LiDAR, IMU and wheel odometry in one iterated error-state Kalman filter. Voxels of the prior map are labeled by shape (pole, ground plane, other), pole voxels get more weight in matching, and a scale factor on wheel speed is estimated online. On six real trajectories (11.7 km) the mean error is 8–16 cm, while LiDAR-inertial odometry baselines drift by metres.

| At a glance | |
|---|---|
| **Task** | Drift-free localization of large port vehicles against a prior map, in an open yard where most of what the LiDAR sees can move |
| **Input → output** | Two 16-line LiDARs (10 Hz) + IMU (20 Hz) + wheel odometry (50 Hz) + a prior voxel map → the vehicle pose in the map frame |
| **Core idea** | Label map voxels by shape (vertical pole, ground plane, other), give pole matches the highest weight in scan-to-map matching, and estimate a scale on wheel speed, all inside one iESKF |
| **Tested on** | A real automated port of about 1 km²: six drives by six vehicles, 11.685 km in total |
| **Headline result** | Mean error 0.08–0.16 m and maximum 0.28–0.70 m on all six drives; FAST-LIO2 and Point-LIO, which have no prior map, reach maxima of 1–21 m |
| **Code** | No code link in the paper; the dataset is private |

## Why this paper

An automated port looks a lot like a huge outdoor parking lot: flat ground, few tall structures, rows of identical containers, and large vehicles moving everywhere. A driverless container carrier has to know where it is to within a lane, all day, while the container stacks around it keep changing.

This paper is an industrial answer to that problem, from a team whose system runs on 35 such vehicles. There is little new theory in it. What it offers is a complete recipe: a prior map, tight fusion of LiDAR, IMU and **wheel odometry**, and a simple way to tell the matcher which parts of the map deserve trust. Two links to a parking stack: production cars have wheel odometry, and weighting registration by structure is close to weighted GICP for AVM SLAM (Sensors 2023).

![Figure 4. The vehicle: an Intelligent Guided Vehicle (IGV) of 15 m × 3 m × 1.7 m carrying containers. Green: two 16-line LiDARs on opposite corners. Yellow: INS/IMU at the centre. Orange: wheel encoders and steering-angle sensors at each axle. Blue: two GNSS antennas. The LiDARs sit on the low chassis, under the container; the paper notes that their data is mostly ground. (From the paper.)](fig1.jpg)

## Before you read

- **Odometry versus map-based localization.** Odometry adds up small motions, so its error grows without limit. Map-based localization matches each scan to a map built beforehand; the error stays bounded because the map does not move. The price is that the map must still resemble the world.
- **A filter with several correction sources.** An iterated error-state Kalman filter (iESKF, the estimator behind FAST-LIO) keeps a best guess of the state and its uncertainty. It predicts the state forward in time, then corrects it with whatever measurements arrive: here IMU readings, wheel speed and LiDAR matches. Each correction is written as a **residual**, a quantity that would be zero if the state were right. "Iterated" means the correction is recomputed a few times, because the residuals are nonlinear.
- **Voxels as little Gaussians.** In voxelized GICP, every voxel stores the mean and covariance of its points. The covariance describes the shape of the point cluster: flat like a pancake on a floor, long like a stick on a pole. Matching pulls the scan's voxel means toward the map's voxel means, and the covariance decides in which directions a mismatch matters.
- **Reading shape from a covariance.** A singular value decomposition (SVD) of a 3×3 covariance gives three sizes σ1 ≥ σ2 ≥ σ3 and their directions. One large value means a line. Two large values and one tiny value mean a plane, and the direction of the tiny one is the plane's normal.
- **Why wheel speed needs a scale.** Wheel odometry turns wheel rotations into speed using the tyre radius. Load, wear, slopes and slip all change the effective radius, so the reported speed is off by a factor that varies over time.

## The problem

| Approach | How it works | Where it fails in a port |
|---|---|---|
| LiDAR-inertial odometry (FAST-LIO2, Point-LIO) | Builds its own map while driving | No fixed reference: metres of drift over kilometres in an open, repetitive yard |
| Scan matching against an ordinary prior map (points, surfels, voxels) | Aligns each scan with stored geometry | Treats every part of the map alike, so sparse returns, occlusion and moved objects pull the pose |
| Wheel odometry with a fixed calibration | Integrates wheel speed | Slopes, slippery ground and tyre slip make the speed wrong by a changing factor |

The port makes each of these worse. The paper describes the scene as large, highly dynamic and unbounded, with sparse yet repetitive features. The vehicles' 16-line LiDARs mostly see the ground. Flat ground constrains height, roll and pitch, but says nothing about where you are *on* it. The things that could fix horizontal position are containers, cranes and other vehicles, and those are exactly the things that move.

## Key idea

Three pieces, all inside one filter.

1. **A "semantic" voxel map.** Each 0.5 m voxel of the prior map is labeled from the shape of its covariance: **cylinder** (a vertical stick: a pole), **plane** (a horizontal sheet: the ground) or **other**. Note that "semantic" here means a geometric shape label. No neural network is involved.
2. **Weighted global matching.** During scan-to-map registration, each residual is weighted by the label of the map voxel, with w_cylinder > w_plane > w_other. Poles are rare, never move, and constrain horizontal position strongly, so they are trusted most.
3. **Wheel odometry with an adaptive scale.** The state contains a 3D scale vector v_S that multiplies the wheel velocity element by element. The filter estimates it online, so slip or tyre wear appears as a changed scale, not as a position error.

The port operators also helped the algorithm: they **installed pillars**, at least 20 cm in diameter and 1.5 m tall, every 35 m along both sides of the lanes.

![Figure 2. (a) The voxel map along a lane; the regular grid of white dots is the ground, and the red voxels are pillars, standing 35 m apart on both sides. (b) One of the installed pillars. (c) Its points in the map: a short red vertical stick. (From the paper.)](fig2.jpg)

Figure 2(a) shows the whole difficulty in one picture. Almost every map point is ground. The four red sticks are the only things in view that say where along the lane the vehicle is.

**An analogy.** In a big supermarket car park you do not remember your spot as "next to the red van", because the van will leave. You remember "row C, by pillar 7". The pillar is boring, sparse and permanent, which is what makes it useful. This system gives the pillars a louder voice than the vans.

| | Ordinary map-based matching | This paper |
|---|---|---|
| What a map voxel knows | Mean and covariance | Mean, covariance and a shape label |
| Weight of a residual | The same everywhere | Pole > ground plane > other |
| Wheel speed | Trusted as calibrated | Multiplied by a scale that the filter keeps estimating |
| IMU | Drives the prediction | Treated as one more measurement |

## How it works

```flow
1. Build the prior map | Offline: FAST-LIO2 with loop closure and GPS factors; dynamic objects removed; stored as 0.5 m voxels.
2. Label the voxels | Offline: an SVD of each voxel's covariance gives cylinder, plane or other; the covariance is then regularized.
3. Predict | A 100 Hz timer propagates pose and velocity with the *estimated* acceleration and angular velocity.
4. Correct with LiDAR | Weighted match to the global semantic map plus a point-to-plane match to a local key-frame map.
5. Correct with the IMU | Gyroscope and accelerometer readings correct the angular-velocity and acceleration states.
6. Correct with the wheels | Scaled wheel velocity corrects the velocity, and the scale itself is updated.
```

![Figure 1. System overview. Purple: a 100 Hz timer drives the prediction. Grey: each motion-compensated scan is voxelized and matched to the global semantic voxel map (blue), and matched to a local key-frame map (green). Yellow: the correction block, fed by the IMU (top), wheel odometry with the adaptive scale (middle) and the LiDAR matches (bottom). (From the paper.)](fig3.jpg)

**The state.** Before the steps, here is what the filter estimates (Eq. 1):

| Group | States |
|---|---|
| Motion | Position p, velocity v and orientation R of the IMU in the world frame |
| IMU errors | Accelerometer bias b_a and gyroscope bias b_ω |
| Motion "inputs" kept as states | Linear acceleration a and angular velocity ω, expressed in the wheel-odometry frame B |
| Wheel | The 3D scale v_S on wheel velocity |
| Constants being refined | Gravity g; LiDAR–IMU and wheel–IMU extrinsics (a rotation and a translation each) |

The unusual entries are a and ω. In FAST-LIO they are IMU readings fed straight into the prediction. Here they are unknowns the filter estimates.

### Step 1: Build the prior map

The global map is built once, offline. FAST-LIO2 provides the odometry, and a LIO-SAM-style back end adds loop closures and GPS factors so that the whole map is globally consistent. Dynamic objects are detected and removed, so that only static structure remains; the paper does not say how. In practice, the authors say, the map focuses on static features such as the ground, plus the installed pillars.

Space is then cut into fixed 0.5 m voxels (following the VSCE structure of iG-LIO). Each voxel keeps only two things: the mean of its points and their covariance.

![Figure 3(a). The prior map of the port, 1538 m × 596 m, as a voxelized point cloud. Light areas have map points: the lanes and aprons. The dark blocks in a regular pattern have none: these are presumably the container yards, where nothing permanent stands. (From the paper.)](fig4.jpg)

At run time there is also a second, **local** map. It is built on the fly from key frames (scans kept when the scene has changed enough), placed with the corrected poses, and trimmed by size and distance thresholds. It follows what the yard looks like right now.

### Step 2: Label the voxels

Algorithm 1 goes through every voxel of the global map once. It decomposes the voxel's covariance, Σ = U · diag(σ1, σ2, σ3) · Vᵀ with σ1 ≥ σ2 ≥ σ3, and looks at the sizes and at the directions u1 (longest) and u3 (shortest).

| Label | Shape test | Direction test | Covariance afterwards |
|---|---|---|---|
| Cylinder | σ1 ≫ σ2 and σ2 ≈ σ3 | Angle between u1 and the z-axis below θ_thc | Each σ raised to at least 1e-3 |
| Plane | σ1 ≈ σ2 and σ3 ≪ σ1 | Angle between u3 and the z-axis below θ_thp | Replaced by diag(1, 1, 1e-3) |
| Other | Anything else (the default) | None | Replaced by diag(1, 1, 1e-3) |

The angle is θ = arccos(u · z / (‖u‖‖z‖)), the ordinary angle between a direction u and the vertical. The paper gives no values for the thresholds θ_thc and θ_thp, or for what counts as "≫" and "≈".

Two details are easy to miss. "Plane" means a *horizontal* plane, because its normal must be near vertical; a container wall is "other". And a voxel that passes the shape test but fails the direction test, such as a leaning or horizontal bar, also stays "other".

**What the last column does.** After labeling, the covariance is rebuilt as U · D · Vᵀ with new sizes D but the old directions. This is the usual GICP regularization, and it decides how the voxel behaves in matching. In the standard GICP cost (not printed in the paper), a mismatch d between two voxel means is penalized as dᵀ · C⁻¹ · d, where C combines the two covariances. A small size in some direction means a large penalty in that direction.

- **Plane or other**: sizes (1, 1, 1e-3). A mismatch along the thinnest direction is penalized about 1000 times more than a mismatch within the sheet. The voxel acts like an ideal flat disc: "stay on my surface, slide freely along it".
- **Cylinder**: the measured sizes are kept, only clamped from below. A pole has one large size (vertical) and two small ones (horizontal). So it says: "do not move sideways in either horizontal direction; along my axis I do not care".

This is our reading of how the labels and the regularization work together. It also explains the name of the paper's two "constraint strategies": a "minimum eigenvalue constraint" for cylinders (the clamp at 1e-3 keeps the inverse from blowing up) and a "plane eigenvalue constraint" for the rest.

![Figure 3(b). The same map with the points of pillar voxels drawn as white dots. They line every lane at a regular spacing, which shows how much of the horizontal constraint in this port comes from installed infrastructure. (From the paper.)](fig5.jpg)

### Step 3: Predict

Most LiDAR-inertial filters integrate every IMU sample to predict the pose. This one predicts on a 100 Hz timer from its own estimates of acceleration and angular velocity, assuming they stay constant until the next measurement (Eq. 6):

```
p ← p + v·Δt + ½·(R·R_IB·a + g)·Δt²
v ← v + (R·R_IB·a + g)·Δt
R ← R · Exp(R_IB·ω·Δt)
```

- `a`, `ω` are the estimated acceleration and angular velocity in the wheel frame B.
- `R_IB` rotates them from the wheel frame into the IMU frame, and `R` from there into the world.
- `g` is gravity. It is added because `a` is what an accelerometer reads, which includes the reaction to gravity.
- `Exp` turns a small rotation vector into a rotation matrix.

In words: ordinary constant-acceleration motion over one tick. Toy numbers for illustration, not from the paper: at Δt = 0.01 s, v = 5 m/s and a net acceleration of 1 m/s², the position advances by 0.05 m + 0.00005 m and the speed by 0.01 m/s.

In the motion model (Eq. 3) the biases, a and ω are random walks: each tick they may change by a small random amount. The remaining 18 dimensions (the scale v_S, gravity and both extrinsics) have zero dynamics. The uncertainty is propagated in the standard Kalman way, Eq. (7): P ← F_x · P · F_xᵀ + F_w · Q · F_wᵀ, where F_x and F_w are the Jacobians of the model and Q the noise covariance. In words: the uncertainty is carried forward through the motion model and grows by the process noise.

**Why do it this way?** The authors' argument is that pure IMU integration depends on continuous high-rate inertial data and becomes unstable when the IMU drops out, has gaps or arrives late, while this model keeps running. Our reading: the INS here delivers only 20 Hz, too slow for classical integration.

### Step 4: Correct with LiDAR

The scans from the two LiDARs are synchronized, motion-compensated and transformed into the vehicle's central frame. Each scan then produces two kinds of residual.

**Global map, Eq. (9).** The scan is voxelized at 0.5 m too. For scan point j, the nearest voxels of the global map are found with a K-nearest-neighbor voxel search, and the residual is

```
r_global = Vox(q_j) − Vox( T_MI · T_IL · p_j )
```

- `p_j` is the scan point in the LiDAR frame; `T_IL` and `T_MI` move it to the IMU frame and then to the map frame, using the current pose estimate.
- `Vox(·)` returns the mean of the voxel a point falls in; `q_j` is the associated map point.

In words: the difference between the map voxel's mean and the transformed scan voxel's mean. It is evaluated in the GICP form, so the regularized covariances of Step 2 decide which directions count.

Each such residual gets a weight from the label of its map voxel, Eq. (10):

```
w_j = w_cylinder   if the voxel is a cylinder
w_j = w_plane      if the voxel is a plane
w_j = w_other      otherwise              with w_cylinder > w_plane > w_other
```

Only the order of the three weights is given, not their values.

**Local map, Eq. (11).** The same scan is matched to the local key-frame map with a point-to-plane residual:

```
r_local = u_jᵀ · ( T_MI · T_IL · p_j − q_j )
```

`u_j` is the normal of a small plane fitted to the neighbors of the point in the local map, and `q_j` is a point on that plane. In words: how far the scan point is from the local surface, measured along the surface normal. If a point lands 3 cm above the fitted ground patch, r_local = 0.03 m.

**Together, Eq. (12).** The paper writes 0 = w_j · r_global + r_local. Read it as: both residuals are fed to the same iESKF update for each frame, and only the global one carries the label weight.

Why two maps? The global map cannot drift, but it contains only what was static on mapping day, which in a port is mostly ground and pillars. The local map sees everything that is there now, including moved equipment and temporary obstacles, and gives dense constraints for the current motion, but it would drift if used alone. The paper calls this coarse alignment by the global map and fine alignment by the local map.

### Step 5: Correct with the IMU

The IMU is not integrated; it is a measurement. For each IMU sample, Eq. (13):

```
r_ω = R_IB⁻¹ · ω_m − b_ω − ω
r_a = R_IB⁻¹ · a_m − b_a − a
```

`ω_m` and `a_m` are the measured angular velocity and acceleration, rotated into the wheel frame by R_IB⁻¹; `b_ω`, `b_a` are the biases; `ω`, `a` are the states. (The measurement noise terms are omitted here.) In words: the gyroscope reading minus its bias must equal the angular-velocity state, and the same for the accelerometer. This is how the states a and ω used by the prediction in Step 3 are kept up to date.

### Step 6: Correct with the wheels

The wheel odometry reports a linear velocity v_m and an angular velocity ω_m in its own frame B. The constraints are Eq. (15):

```
r_v = R·R_IB·(v_m ⊙ v_S) − R·[R_IB·ω]×·t_IB − v
r_ω = ω_m − ω
```

- `⊙` is the element-wise product: each axis of the measured velocity is multiplied by its own scale.
- `t_IB` is the lever arm from the IMU to the wheel frame, and `[·]×` is the cross-product matrix. A rotating body gives every off-centre point an extra velocity ω × t; this term removes it.
- `v` is the filter's velocity of the IMU in the world frame.

In words: take the measured wheel velocity, scale it, rotate it into the world, remove the velocity caused by turning about the lever arm, and the result must equal the filter's velocity. The second line says the wheel's turn rate must equal the angular-velocity state.

Toy numbers for illustration, not from the paper. The wheels report 5.00 m/s forward. If the current scale on that axis is 0.98, the filter treats it as 4.90 m/s. If LiDAR and IMU agree the vehicle is really doing 4.80 m/s, the residual of 0.10 m/s is shared between correcting the velocity and lowering the scale. With a 2 m lever arm and a turn rate of 0.1 rad/s, the lever-arm term is 0.2 m/s.

The scale has no dynamics of its own in Eq. (3), so it changes only when the measurements push it. The paper describes this as "dynamically adjusting the weight of wheel speed observations"; what the equations show is a multiplicative correction estimated as a state, not a weight.

## Worked example

**Part 1. Labeling three voxels.** Toy numbers for illustration, not from the paper.

| Voxel contains | σ1, σ2, σ3 | Key direction | Label |
|---|---|---|---|
| A slice of a pillar | 0.021, 0.005, 0.004 | Long axis 3° from vertical | Cylinder |
| A patch of asphalt | 0.021, 0.020, 0.0001 | Normal 2° from vertical | Plane |
| The side of a container | 0.021, 0.020, 0.0001 | Normal 90° from vertical | Other |

The asphalt and the container wall have the same shape; only the direction separates them. After regularization the pillar voxel keeps (0.021, 0.005, 0.004), and the other two both become (1, 1, 1e-3).

Now a scan arrives. Thousands of its points fall in "plane" voxels and fix height, roll and pitch. A few dozen fall in "cylinder" voxels and, with the highest weight, fix the horizontal position. Points on whatever now stands where the map had something else fall in "other" voxels and count least.

**Part 2. One tenth of a second in the filter.** The paper gives the rates: a 100 Hz prediction timer, wheel odometry at 50 Hz, the INS at 20 Hz and LiDAR at 10 Hz. The counts below are our arithmetic from those rates.

| In 100 ms | How often | What it updates |
|---|---|---|
| Prediction (Step 3) | 10 times | p, v, R move forward on the estimated a and ω |
| Wheel correction (Step 6) | 5 times | v, ω and the scale v_S |
| IMU correction (Step 5) | 2 times | a, ω and the biases |
| LiDAR correction (Step 4) | Once | p and R, against both maps |

So between two LiDAR scans the pose is carried by ten small predictions, and those predictions are kept honest by seven corrections from the wheels and the IMU. The LiDAR match then removes whatever position error has built up.

**Part 3. The longest test drive.** Trajectory traj-4 is 2.95 km through the main passageways of the port. All numbers below are from the paper's table.

| Method on traj-4 | Max error | Mean error | Mean lateral error |
|---|---|---|---|
| FAST-LIO2 | 4.87 m | 2.65 m | 0.56 m |
| Point-LIO | 14.31 m | 3.24 m | 0.74 m |
| Ours-iKD-Tree | 11.06 m | 3.57 m | 0.14 m |
| Ours-Semantic Voxel Map | 0.67 m | 0.16 m | 0.04 m |

![Figure 5(b). traj-4 for four methods. Top: at full scale all curves overlap. Bottom: a zoom on one short straight stretch. The proposed method (olive) lies on the dashed ground truth at the bottom, while the iKD-Tree variant (red), FAST-LIO2 (blue) and Point-LIO (green) run parallel to it at growing offsets. The zoom has no scale. (From the paper.)](fig7.jpg)

At full scale all the curves overlap, since a few metres vanish on a 1.4 km plot. The zoom shows what the table says: the baselines are not wild, they are simply shifted, and nothing in them can pull the estimate back. For a 3 m wide vehicle, a mean sideways error of 0.56 m (FAST-LIO2) eats a large part of any lane margin.

## Results

**Setup.** A real port of about 1 km². Each vehicle has two 16-line LiDARs (10 Hz), an INS/IMU (20 Hz), four wheel encoders and four steering-angle sensors (50 Hz). The wheel odometry (50 Hz) is itself a fused product: encoders, steering angles and motor feedback go through a vehicle kinematic model, and the result is further corrected with IMU pre-integration. Ground truth is an RTK-aided multi-sensor fusion at 50 Hz. The experiments were run in C++ on ROS, on a computer with an Intel i7-8750H CPU, 32 GB of RAM and a GTX 1050 Ti.

![Figure 5(a). The six test trajectories in the port (axes in metres). They follow the main passageways, with long straights and right-angle turns. (From the paper.)](fig6.jpg)

| Trajectory | traj-1 | traj-2 | traj-3 | traj-4 | traj-5 | traj-6 |
|---|---|---|---|---|---|---|
| Length (km) | 1.843 | 1.770 | 1.914 | 2.950 | 1.840 | 1.368 |

**Baselines.** Light-LOAM, FAST-LIO2 and Point-LIO, run with their authors' code. These are odometry methods without a prior map. "Ours-iKD-Tree" is the same filter with a conventional iKD-Tree point map in place of the semantic voxel map.

**Metric.** Absolute trajectory error (ATE): the distance between the estimated and the true position at each time, computed with the evo toolkit. The table also splits it into a **lateral** part (across the direction of travel) and a **longitudinal** part (along it).

**Mean absolute pose error (m)**

| Method | traj-1 / 2 / 3 | traj-4 / 5 / 6 |
|---|---|---|
| FAST-LIO2 | 2.379 / 0.638 / 2.554 | 2.654 / 0.378 / 0.431 |
| Point-LIO | 1.676 / 0.377 / 2.029 | 3.242 / 0.825 / 0.535 |
| Ours-iKD-Tree | 5.583 / 0.156 / 5.314 | 3.572 / 0.613 / 0.118 |
| **Ours-Semantic Voxel Map** | **0.129 / 0.121 / 0.132** | **0.164 / 0.129 / 0.076** |

**Maximum absolute pose error (m)**

| Method | traj-1 / 2 / 3 | traj-4 / 5 / 6 |
|---|---|---|
| FAST-LIO2 | 4.255 / 3.421 / 5.053 | 4.869 / 1.202 / 1.044 |
| Point-LIO | 21.283 / 10.681 / 6.606 | 14.312 / 3.619 / 18.224 |
| Ours-iKD-Tree | 10.932 / 0.476 / 13.486 | 11.061 / 1.518 / **0.397** |
| **Ours-Semantic Voxel Map** | **0.278 / 0.374** / 0.699 | **0.669 / 0.483** / 0.422 |

**Lateral error, maximum and (mean), in m**

| Method | traj-1 / 2 / 3 | traj-4 / 5 / 6 |
|---|---|---|
| FAST-LIO2 | 3.893 (1.189) / 3.239 (0.283) / 4.595 (1.194) | 4.346 (0.562) / 0.721 (0.087) / 1.042 (0.098) |
| Point-LIO | 2.585 (0.829) / 2.266 (0.119) / 3.823 (0.958) | 5.065 (0.741) / 1.231 (0.044) / 1.092 (0.101) |
| Ours-iKD-Tree | 9.721 (2.729) / 0.440 (0.043) / 12.882 (2.779) | 10.979 (0.139) / 1.246 (0.162) / 0.252 (0.039) |
| **Ours-Semantic Voxel Map** | 0.198 (0.039) / 0.346 (0.027) / 0.302 (0.041) | 0.309 (0.044) / 0.201 (0.018) / 0.142 (0.027) |

**Longitudinal error, maximum and (mean), in m**

| Method | traj-1 / 2 / 3 | traj-4 / 5 / 6 |
|---|---|---|
| FAST-LIO2 | 4.097 (0.001) / 2.647 (0.013) / 4.965 (1.240) | 4.864 (1.439) / 1.133 (0.245) / 0.999 (0.047) |
| Point-LIO | 21.257 (0.013) / 10.450 (0.094) / 6.394 (0.866) | 14.276 (1.778) / 3.619 (0.399) / 18.214 (0.113) |
| Ours-iKD-Tree | 10.797 (0.001) / 0.370 (0.001) / 13.196 (2.331) | 10.825 (1.868) / 1.487 (0.348) / 0.322 (0.058) |
| **Ours-Semantic Voxel Map** | 0.265 (0.064) / 0.372 (0.009) / 0.693 (0.032) | 0.669 (0.092) / 0.479 (0.090) / 0.420 (0.042) |

**Light-LOAM** fails on five of the six trajectories. On traj-3, the one it completes, it has a maximum error of 0.621 m, a mean of 0.400 m, lateral 0.319 (0.090) m and longitudinal 0.598 (0.001) m.

How to read these numbers:

- **Centimetres against metres.** With the semantic voxel map the mean error is 0.08–0.16 m on every trajectory and the maximum is 0.28–0.70 m.
- **Lateral is excellent, longitudinal is the weak axis.** Mean lateral error is 2–4 cm and maximum lateral error 0.14–0.35 m. The maximum longitudinal error (0.27–0.69 m) is almost the same as the maximum total error, so the worst moments are errors *along* the lane. Our reading: with pillars only every 35 m, that is the direction with the least support.
- **Point-LIO has spikes, not steady drift.** Its maximum reaches 21 m while its mean stays at 0.4–3.2 m, and nearly all of the maximum is longitudinal (21.257 of 21.283 m on traj-1).
- **Light-LOAM on traj-3** has a slightly lower maximum (0.621 m) than this system (0.699 m), but three times the mean (0.400 vs 0.132 m). The paper's text says Light-LOAM "exhibits the highest errors"; on the one run it finishes, the table does not show that.
- **The iKD-Tree variant is the most telling row.** The same filter and sensors with a plain point map are fine on traj-2 and traj-6, and reach 10.9–13.5 m maximum error on traj-1, 3 and 4. So the map representation and the weighting matter more than the mere presence of a wheel sensor.
- **Two claims in the text are stronger than the table.** The text says Ours-iKD-Tree is "significantly better" than FAST-LIO2 and Point-LIO; by mean error it is worse than both on traj-1, 3 and 4. And the semantic map is said to beat the iKD-Tree variant "across all scenarios"; on traj-6 the iKD-Tree variant has the lower maximum error (0.397 vs 0.422 m).
- **The mean longitudinal column looks like a signed mean.** FAST-LIO2 on traj-1 has a maximum of 4.097 m and a mean of 0.001 m, which an average of absolute values could not give. Treat that column with care.
- **Deployment.** The paper reports use on 35 vehicles over 3,575 hours, but gives no numbers from that operation. Everything above comes from the six test drives.

## Limitations

- **An unequal comparison.** FAST-LIO2, Point-LIO and Light-LOAM are odometry methods with no prior map. This system matches against a prior global map. Metres of drift against centimetres is what one would expect. A fair baseline would be another map-based localizer, such as NDT or plain GICP on the same map.
- **No ablation of the wheel or the scale.** Nothing shows how much the wheel odometry or the 3D scale v_S contributes, or how v_S behaves on a slope. The claim that the strategy adapts to "motion states and terrain features" is not demonstrated.
- **No ablation of the weights.** The only map ablation swaps the whole map type. Labels without weights, or weights without installed pillars, are not tested.
- **The environment was modified.** Pillars every 35 m are infrastructure. Without them the cylinder class may be nearly empty.
- **"Dynamic" is handled offline.** Moving objects are removed when the prior map is built, and unlabeled structure gets a low weight. There is no online detection of moving objects, and no test with vehicles close to the ego vehicle.
- **Many settings are missing.** The three weights, the angle thresholds, the meaning of "≫" and "≈", the noise parameters, the key-frame rules and the dynamic-object removal method are not given. Reimplementing the system means tuning all of them.
- **Details that do not add up.** Equation 16, which should combine the two wheel constraints, repeats the IMU equation. Equation 12 adds a 3D residual to a scalar one. It is not stated whether the iKD-Tree variant uses a prior map at all.
- **Possible double use of the IMU.** The wheel odometry is already corrected with IMU pre-integration before it enters the filter, and the filter then also uses the IMU. The paper does not discuss the correlation this creates (our observation).
- **No timing.** Runtime per frame is not reported, although the hardware is.

## Questions you might have

**Q. Is "semantic" here a neural network that segments the point cloud?**
No. The labels come from Algorithm 1: an SVD of each voxel's covariance and two angle tests. There are three classes, all geometric: a near-vertical line, a near-horizontal plane, and everything else. The paper's future work mentions adding more shapes and visual semantics, which confirms that none is used now.

**Q. FAST-LIO2 is a strong method. Why does it lose by metres here?**
Because it is solving a different problem. It is odometry: it has no prior map and nothing to pull it back once it has drifted, and the error is measured against a global ground truth over 1.4–3 km. The proposed system matches every scan to a map that was itself aligned with GPS. So the gap mostly says "a prior map removes drift". How much the semantic weighting adds on top of an ordinary map-based matcher is not measured.

**Q. If the global map removes drift, why keep a local map as well?**
The global map only contains what was static when it was built, which in this port is mostly ground and pillars, and it may be out of date. The local map is built from recent key frames, so it has the containers and equipment that are there now and gives dense, fine alignment. The paper does not test either map alone, so their individual contributions are unknown.

**Q. Why treat the IMU as a measurement and not integrate it, as FAST-LIO does?**
The stated reason is robustness: prediction keeps running at 100 Hz even if IMU data is missing, late or interrupted, because it uses the filter's own estimate of acceleration and angular velocity. The cost is the assumption that both stay constant between measurements, which is mild for a slow 15 m vehicle. Point-LIO, one of the baselines, models the IMU in a similar way (our note). The paper has no experiment with IMU dropouts.

**Q. What does the wheel scale really do? Is it a weight?**
It is a multiplier, one per axis, applied to the measured wheel velocity before it is compared with the filter's velocity. If the tyres slip and the wheels report too much speed, the filter can explain this by lowering the scale. As printed, the scale has zero dynamics and no process noise, so how quickly it can follow a change depends on tuning the paper does not give. It is not a weight in the sense of trusting the wheel more or less.

**Q. Would this work in a place without installed pillars?**
The paper does not test that. Without pillars the "cylinder" class is close to empty, and the weighting reduces to "ground above everything else". Ground fixes height, roll and pitch only, so horizontal position would rest on the "other" voxels, which have the lowest weight, and on the local map. Natural poles such as lamp posts or, indoors, columns could play the same role if they pass the shape test.

## Practical lens

**Where it fits a parking stack.** An indoor parking garage already has what this port had to install: concrete pillars on a regular grid. Algorithm 1 (an SVD per voxel, then a label for vertical sticks and horizontal sheets) is a few dozen lines on top of any voxel map. Giving pillar voxels a higher weight in GICP is a direct extension of weighted GICP for AVM SLAM: there the weights deal with AVM distortion error, here they come from structure. The wheel part fits too. A production car has wheel odometry, and a scale vector in the filter state is a cheap way to absorb tyre-radius error and slip. Slow parking manoeuvres at full steering lock are where such errors show up.

**What would break on a real car.**

- **Repetition.** Garage pillars are identical and evenly spaced. Up-weighting them strengthens the constraint when the prior pose is good, but it can equally strengthen a wrong match one bay over.
- **Parked cars.** In a garage the troublesome objects are not moving ones but *parked* ones that were absent when the map was built. A prior map full of yesterday's cars is a known failure mode, and "remove dynamic objects during mapping" does not cover it.
- **Round pillars only.** A wide square concrete column likely has no single dominant direction inside a 0.5 m voxel; its faces look like vertical planes, which Algorithm 1 files under "other". The labels would need a "vertical plane" class.
- **Along-aisle accuracy.** Even here the longitudinal direction is the weak one, with up to 0.7 m error. That is too much for parking.
- **No GPS for the map.** Their global map gets its consistency from GPS factors. In an underground garage the prior map has to be made consistent by loop closure alone.

**What you could try in a week.** Take a voxel map of a garage, run the SVD labeling, and count how many voxels become "cylinder" or would become "vertical plane", and whether they line up with the real pillars. Then add label weights to a GICP pipeline and compare, with and without them, the registration accuracy and the rate of wrong-bay matches from perturbed initial poses.

**Paper opportunity.** Replace the hand-set weights with weights derived from what each voxel contributes in the currently weak direction: up-weight pillars only along the axis that the walls and parking lines leave unconstrained. "Structure-aware weighting for repetitive garages" would join this paper's idea with weighted GICP and with degeneracy analysis, and it should be evaluated on wrong-bay matches, which this paper never had to face.

## Key terms

- **iESKF**: iterated error-state Kalman filter; it estimates a small error around a nominal state and re-linearizes several times per update.
- **Residual**: a quantity computed from a measurement and the state that would be zero if the state were exactly right.
- **Semantic voxel**: here, a map voxel labeled cylinder, plane or other from the shape of its point covariance.
- **Voxelized GICP**: scan matching between voxels that each carry a mean and a covariance.
- **Dual map**: matching each scan to both a fixed global map (no drift) and a fresh local map (adapts to change).
- **Wheel odometry scale factor**: an estimated multiplier on wheel velocity that absorbs slip and tyre-radius error.
- **Lateral / longitudinal error**: error across / along the direction of travel.
- **IGV**: Intelligent Guided Vehicle, the driverless container carrier used in the port.
