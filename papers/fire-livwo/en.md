> **TL;DR** In an underground coal mine, smoke blinds the camera and long, self-similar tunnels blind the LiDAR. FIRE-LIVWO runs a LiDAR-visual-inertial filter and keeps two extra sensors on standby: a 4D mmWave radar that sees through smoke, and wheel odometry that does not care about geometry. Two online scores (image transmittance and the eigenvalue ratio of the LiDAR Hessian) decide when to switch each one in. Only the full system reached the end of a roughly 280 m mine route, with an average error of 5.7 m against 15–45 m for the methods that survived.

| At a glance | |
|---|---|
| **Task** | Odometry and mapping for a ground robot in mine tunnels with dense smoke and long featureless corridors |
| **Input → output** | LiDAR + IMU + camera + 4D mmWave radar + wheel speed → 6-DoF pose and a coloured point-cloud map |
| **Core idea** | Two online scores, one for the camera (smoke transmittance) and one for geometry (Hessian eigenvalue ratio), switch radar Doppler and wheel velocity residuals into one iterated Kalman filter only when needed |
| **Tested on** | One drive of about 280 m through three connected coal-mine tunnels with a Husky A200 at 0.3 m/s; 20 total-station ground-truth points |
| **Headline result** | Average error 5.677 m; the next best is 15.420 m (same system without wheel); FAST-LIVO2 and the variant without radar fail in the smoke |
| **Code** | Stated as open source: github.com/KJ-Falloutlast/FIRE-LIVWO |

## Why this paper

A robot drives into a mine tunnel after an accident. First it meets smoke so thick that the camera image turns grey. A hundred metres later the smoke is gone, but the tunnel becomes a smooth, straight tube that looks the same at every step. Two different sensors fail, at two different places, for two different reasons.

Of the degeneracy papers tracked here, this is the one closest to a parking car's hardware: a ground vehicle, wheel odometry, long corridors that all look alike, and no GNSS. It gives a concrete recipe, "when the LiDAR Hessian says a direction is weak, switch in wheel odometry", and it plots the Hessian eigenvectors along a real tunnel so you can watch degeneracy appear. Swap "coal-mine tunnel" for "parking ramp" and most of the problem statement still holds.

![Figure 3. The test site. Top, left to right: the Husky robot in the tunnel with the total station, its sensor rig, and Tunnel1, Tunnel2 and Tunnel3. Bottom: the route as a strip. The red patch in Tunnel1 is the smoke (visual degradation); the blue patch in Tunnel3 marks geometric degeneration. (From the paper.)](fig4.jpg)

In the strip at the bottom of Figure 3, notice that the two trouble spots are far apart: smoke near the start, degenerate geometry in the last tunnel. This matters later, because it means the experiment never tests both failures at the same moment.

## Before you read

- **A filter with plug-in residuals.** The system is an iterated error-state Kalman filter (IESKF), as in FAST-LIO2. The IMU predicts the state; then every sensor contributes residuals ("this measurement and the state disagree by this much"), and one update minimizes all of them together. Switching a sensor in or out simply means adding or removing its residual terms.
- **Point-to-plane residual.** The standard LiDAR measurement in such filters: a scan point, moved into the map with the current pose, should lie on a plane already stored in the map. The residual is its distance from that plane. It says nothing about sliding *along* the plane.
- **4D mmWave radar.** A radar that returns, for every point, range, azimuth, elevation and Doppler (radial speed). Millimetre waves pass through smoke and dust that stop light. The price is a sparse, noisy point cloud.
- **Doppler as a speedometer.** If a radar point belongs to a static object, its measured radial speed is caused only by the radar's own motion. So each point says: "your velocity, projected onto my direction, is this." A few dozen such points pin down the velocity without any map.
- **Wheel odometry and the non-holonomic constraint (NHC).** Encoders give forward speed. The NHC adds the assumption that a wheeled vehicle does not slide sideways or jump vertically in its own frame, so those velocity components are zero.
- **Degeneracy and the Hessian.** In scan registration, the Hessian's eigenvalues say how strongly each direction of motion is constrained. In a smooth straight tunnel every surface normal points across the tunnel, so the eigenvalue for motion along it collapses and the estimate can slide.
- **Direct (photometric) visual odometry.** Instead of matching features, it compares the brightness of small image patches between a reference image and the current one. It needs brightness to stay consistent, which is exactly what smoke destroys.

## The problem

The authors list three things that go wrong together in a mine.

| Failure | Cause | Effect |
|---|---|---|
| Visual degradation | Dense smoke and dust | Contrast drops and photometric consistency breaks, so direct visual odometry feeds wrong residuals |
| Geometric degradation | Long, straight corridors with smooth walls | LiDAR registration is under-constrained along the tunnel, and the pose drifts |
| Rigid fusion | One fixed sensor set, or a single Hessian threshold | The system cannot pick the right helper for the right failure |

The obvious helpers each have a catch.

| Helper | Good at | Catch |
|---|---|---|
| 4D radar | Works in smoke; measures velocity directly | Sparse points and limited ranging accuracy; radar-only SLAM drifts |
| Wheel odometry | Independent of what the scene looks like | Drifts on its own and suffers from wheel slip, so it should not lead when LiDAR is healthy (our reading) |

And the existing systems the paper compares with each cover only part of the problem.

| System | Sensors | What it lacks here |
|---|---|---|
| FAST-LIVO2, R3LIVE | LiDAR + IMU + camera | Nothing that works in smoke; no check on image quality |
| GaRLIO | Radar + LiDAR + IMU | Survives smoke, but has nothing for a degenerate corridor |
| 4DRadarSLAM | Radar only | Robust, but too sparse and noisy to be accurate |

## Key idea

Keep a nominal LiDAR-inertial-visual (LIV) system and add a helper **only when a score says it is needed**.

| Mode | When | Adds |
|---|---|---|
| LIV | Camera and geometry are fine | Nothing |
| LIVR | Visual score low (smoke) | Radar Doppler velocity |
| LIVW | Geometric score high (degenerate) | Wheel velocity |
| LIVRW | Both | Both |

**An analogy.** Think of driving a car. On a clear day you steer by what you see. When fog rolls in, you stop trusting your eyes and watch the speedometer. In a long uniform tunnel where every wall panel looks the same, you can still see perfectly well, but only the trip meter tells you how far you have come. A good driver does not stare at the instruments all the time; she looks at them when the view stops being informative. The two scores are the driver's sense of "I cannot see" and "everything looks the same".

![Figure 2. The three modes along a tunnel. (a) A feature-rich section: LIV mode; the ellipsoid drawn around the robot (from the Hessian) is round. (b) Smoke: the visual detector sees reduced transmittance and the system adds radar Doppler measurements (LIVR). (c) A featureless corridor: the ellipsoid stretches along x, the blue arrow marks the degenerate direction, and wheel velocity is added (LIVW). (From the paper.)](fig1.jpg)

In Figure 2, follow the red trajectory from left to right and watch the two "detector" symbols above and around the robot. Nothing else in the system changes between the three panels; only the set of measurement dots in the mode boxes at the bottom grows.

| | A fixed LIV system (FAST-LIVO2) | FIRE-LIVWO |
|---|---|---|
| Sensor set | Always the same | Chosen every frame from two scores |
| In smoke | Keeps feeding photometric residuals | Down-weights vision, adds radar Doppler velocity |
| In a featureless corridor | Slides along the corridor | Adds wheel velocity |
| Map | LiDAR points and visual patches | LiDAR points, radar points and visual patches in one voxel map |

## How it works

```flow
1. Predict with the IMU | Forward propagation gives the prior state and covariance; backward propagation undistorts the LiDAR scan.
2. Score the camera | Estimate smoke transmittance with the dark channel prior; its image mean is O_V. Degraded if O_V ≤ 0.4.
3. Score the geometry | Eigenvalue ratio of the point-to-plane Hessian blocks gives O_G. Degenerate if O_G ≥ 40.
4. Choose the mode | LIV, LIVR, LIVW or LIVRW, from the two flags.
5. One filter update | All active residuals (LiDAR, radar geometry, radar Doppler, visual, wheel) are minimized together in the IESKF.
6. Update the shared map | LiDAR and radar points are appended to one VoxelMap; visual patches are attached to map points.
```

![Figure 1. System overview. Left: residuals are computed per sensor. Middle (blue): the degeneration detection and mode switching block decides which updates run. Right: the shared voxel map with planes, LiDAR points, radar points and visual patches. (From the paper.)](fig6.jpg)

The left part of Figure 1 is enlarged below, because it shows what happens to each sensor stream before the filter.

![Figure 1, left part enlarged. Five input rows. Radar: ego-velocity estimation, then the Doppler velocity residual. LiDAR: pre-processing and backward propagation, then the point-to-plane residual. IMU: forward propagation. Camera: outlier rejection, then the photometric residual. Wheel: initialization, then the wheel residual. All arrows end in the blue switching block. (From the paper.)](fig8.jpg)

**The state** has 18 dimensions:

```
x = [ R, p, v, b_g, b_a, g ]
```

attitude R, position p and velocity v of the IMU in the global frame, gyroscope bias b_g, accelerometer bias b_a, and gravity g. The IMU frame is the body frame. The global frame is placed at the total station used for ground truth.

**The one equation behind everything.** Each update solves

```
minimize   ‖x ⊟ x̂‖²_P̂
         + Σ ‖r_RV‖²   (radar Doppler velocity)
         + Σ ‖r_RG‖²   (radar point-to-plane)
         + Σ ‖r_L‖²    (LiDAR point-to-plane)
         + Σ ‖r_C‖²    (camera photometric)
         + Σ ‖r_W‖²    (wheel velocity)
```

The first term says "stay close to the IMU prediction x̂, as far as its covariance P̂ allows". Each sum says "agree with this sensor", and each residual is weighted by the inverse of its measurement covariance. The problem is solved with Gauss–Newton iterations, which is the same thing as an iterated Kalman filter update. Mode switching means: some of these sums are present and some are not.

### Step 1: Predict with the IMU

**In:** IMU readings since the last update. **Out:** predicted state x̂ and covariance P̂, and an undistorted LiDAR scan.

This is taken from FAST-LIO2 without change. Forward propagation integrates the IMU to predict where the robot is now. Backward propagation then moves every LiDAR point to the scan-end time, so that the scan can be treated as one snapshot. The paper assumes the time offsets between all five sensors are known; LiDAR, IMU, camera and radar share a hardware synchronizer, and wheel speeds are synchronized to LiDAR timestamps.

### Step 2: Score the camera

**In:** the current image. **Out:** the visual observability score O_V and the flag D_V.

Smoke is described with the classic atmospheric scattering (haze) model:

```
I(u) = J(u) · t(u) + A · (1 − t(u))          t(u) = exp(−β · d(u))
```

I(u) is the brightness observed at pixel u, J(u) is what the scene would look like without smoke, A is the "airlight" (the uniform grey of the smoke itself), and t(u) is the transmittance, between 0 and 1. β is how strongly the smoke scatters and d(u) is the distance to the scene. In words: every pixel is a blend of the real scene and plain grey, and t says how much of the real scene survives. A toy example: with β = 0.5 per metre, a wall 3 m away has t = exp(−1.5) ≈ 0.22, so 78% of what the camera sees there is smoke.

The system estimates t at each sampled pixel with the **dark channel prior**, a standard single-image dehazing method. Its idea: in a haze-free image, almost every small patch contains some pixel that is very dark in at least one colour channel (a shadow, a saturated colour). Haze lifts that minimum toward grey, so the darkest value in a patch reveals how much haze lies in front of it. The paper cites the method and does not restate its formula.

The score is the average over the sampled pixels U:

```
O_V = mean of t̂(u) over u ∈ U            D_V = 1  if  O_V ≤ 0.4,  else 0
```

High O_V means a clear image and trustworthy photometric residuals. O_V ≤ 0.4 means the frame counts as visually degraded.

Why it is needed: the photometric residual has no way of knowing that the brightness it compares is smoke. Without a quality check it feeds confident, wrong residuals into the filter, which is how the paper explains the failure of FAST-LIVO2 in the smoke.

### Step 3: Score the geometry

**In:** the Jacobians of all LiDAR and radar point-to-plane residuals. **Out:** the geometric observability score O_G, the flag D_G, and the weak direction.

Stack the Jacobians of all LiDAR and radar point-to-plane residuals into J_G and form the weighted Hessian

```
H_G = J_Gᵀ · W_G · J_G
```

where W_G holds the inverse measurement covariances. H_G is 18×18 like the state; only its 6×6 pose part matters here. That part is split into a 3×3 rotation block H_rr and a 3×3 translation block H_pp, and each is decomposed separately:

```
H_pp = V_p · diag(λ_p1, λ_p2, λ_p3) · V_pᵀ          λ_p1 ≥ λ_p2 ≥ λ_p3
```

An eigenvalue is "how much the residuals react if the pose moves along this eigenvector". The score compares the strongest with the weakest:

```
s_p = λ_p1 / (λ_p3 + ε)        s_r = λ_r1 / (λ_r3 + ε)        O_G = max(s_p, s_r)
D_G = 1  if  O_G ≥ 40,  else 0
```

In words: how many times stronger is the best-constrained direction than the worst one? ε is a small constant that prevents division by zero (its value is not given). If the ratio reaches 40, registration is declared degenerate, and the eigenvector of the smallest eigenvalue names the weak direction, for example "translation along the tunnel".

![Figure 6. Geometric score O_G against position x. Bottom: the blue curve stays under the threshold (red dashed line at 40) until x = 135 m, then jumps and peaks at 114.2 at x = 143 m (yellow = degenerate region). Top: the eigenvectors of the translation Hessian at five positions; arrow length is the eigenvalue. At 143 m one arrow has all but vanished. (From the paper.)](fig2.jpg)

In the top row of Figure 6, compare the red arrows at 10 m and at 143 m. At 10 m there are three arrows of comparable length. At 143 m only two are visible: the third eigenvalue is so small that its arrow has no length. That missing arrow is the tunnel axis.

Why a ratio and not the smallest eigenvalue itself: eigenvalues scale with the number of points and their weights, so a fixed threshold on λ3 would behave differently with a dense and a sparse scan. A ratio removes that scale. The price is that a healthy but lopsided scene also scores high (see the Results).

### Step 4: Choose the mode

**In:** the two flags. **Out:** which residual sums are active in Step 5.

| D_V | D_G | Mode | What changes |
|---|---|---|---|
| 0 | 0 | LIV | LiDAR, visual and IMU only |
| 1 | 0 | LIVR | Radar Doppler residuals are activated; the visual term is down-weighted or disabled |
| 0 | 1 | LIVW | The wheel velocity residual is activated |
| 1 | 1 | LIVRW | Both |

The paper describes the switch as a plain threshold crossing. It gives no hysteresis, no minimum dwell time, and no weight for the "down-weighted" visual term.

### Step 5: One filter update

**In:** the predicted state, the active residuals. **Out:** the updated state and covariance. The five residual types, one by one:

**LiDAR point-to-plane.** For an undistorted LiDAR point p, matched to a map plane with normal u and a point q on it:

```
r_L = uᵀ · ( T_GI · T_IL · p − q )
```

T_IL is the fixed LiDAR-to-IMU calibration and T_GI is the pose being estimated. In words: move the point into the map and measure how far it is from its plane. With the true pose this is zero.

**Radar point-to-plane.** The same formula with a radar point and the radar-to-IMU calibration T_IR. Radar points are matched to the same planes in the same map. The paper's reason: in dense smoke LiDAR point features can degrade, and radar geometry helps keep data association alive.

**Radar Doppler velocity.** First, what the radar's own velocity must be, given the state:

```
v_R = R_IRᵀ · ( R_GIᵀ · v + ω × p_IR )
```

v is the IMU velocity in the global frame; R_GIᵀ rotates it into the IMU frame; ω × p_IR adds the extra velocity the radar has because it sits at an offset p_IR from the IMU while the body rotates at ω; R_IRᵀ rotates the result into the radar frame. Then, for each radar point p with measured Doppler speed v̂:

```
r_RV = u(p)ᵀ · v_R − v̂          u(p) = p / ‖p‖
```

In words: project the radar's velocity onto the direction of the point and compare with what the radar measured there. A numeric picture at the paper's driving speed of 0.3 m/s: a static point straight ahead should show 0.3 m/s of radial speed, a point 60° to the side 0.3 × cos 60° = 0.15 m/s, a point exactly sideways 0. Many points in many directions determine the full velocity vector.

Before this, an **ego-velocity estimation** step uses the same relation to throw out points that do not fit a single sensor velocity, such as moving objects and radar clutter. The paper names the step but does not detail it.

**Visual photometric.** For a visual map point with a stored 8×8 reference patch:

```
r_C = I_k( u + Δu ) − I_r( u′ + A · Δu )
```

u is where the map point projects in the current image I_k with the current pose, u′ where it projects in the reference image I_r, Δu runs over the pixels of the patch, and A is an affine warp that accounts for the change of viewpoint. In words: the patch around the point should have the same brightness now as when it was first seen. This is the sparse direct method of FAST-LIVO2. The one change is that the map point may come from LiDAR *or* from radar.

**Wheel velocity.**

```
r_W = v̂_W − R_IWᵀ · ( R_GIᵀ · v + ω × p_IW )
```

v̂_W is the velocity measured in the wheel-odometer frame, and the bracket is the state's velocity carried to that frame, with the same lever-arm term as for the radar (p_IW is the offset of the wheel frame from the IMU). A numeric feel with the paper's limits: at the maximum turn rate of 0.2 rad/s and an assumed 0.3 m offset (the offset is our toy number), the lever-arm term is 0.06 m/s, a fifth of the 0.3 m/s driving speed. Leaving it out would make the wheel "disagree" with the state at every turn.

Note what this residual is: a constraint on the whole 3D velocity vector. The abstract speaks of non-holonomic constraints and online lever-arm compensation; the paper shows only this one equation with fixed extrinsics. Our reading is that the NHC enters through the measured vector itself (forward speed from the encoders, zero sideways and vertical).

### Step 6: Update the shared map

**In:** the updated pose, the LiDAR and radar points. **Out:** the map for the next frame.

The map is an adaptive, octree-based VoxelMap with a root voxel size of 0.5 m. Each leaf voxel stores a plane (normal, a point on it, and their covariance) and the points. LiDAR points *and* radar points are appended to this one map.

A subset of points also carries 8×8 image patches and forms the visual map points. Points whose position has converged keep only the reference patch; others also store further patches in which they were visible. Visual map points are drawn from two pools: LiDAR points lying on planes and radar points lying on planes. The selection strategy of FAST-LIVO2 is extended to respect the radar's field of view and to handle both sources. The stated purpose: vision still has anchors when LiDAR measurements become degenerate.

**Hardware used.** Husky A200; Livox Avia LiDAR with built-in IMU; Hikvision camera (MVS-CU013-A0UC); Oculii Eagle 4D mmWave radar; the chassis wheel odometer. Computation on an industrial PC with an Intel i7, 32 GB RAM and a GTX 1050 Ti. No run-time figures are reported.

## Worked example

**Part 1. The ratio on toy numbers.** Toy numbers for illustration, not from the paper.

| Scene | Eigenvalues of H_pp | Ratio λ1/λ3 | Verdict at threshold 40 |
|---|---|---|---|
| Junction with side walls and equipment | 900, 600, 300 | 3 | Healthy |
| Smooth straight tube | 900, 600, 8 | 112 | Degenerate; the eigenvector of 8 points along the tube |
| The same tube, scan with half as many points | 450, 300, 4 | 112 | Same verdict |

Nothing about the walls and floor changed between the first two rows (900 and 600 stay). Only the along-tunnel direction lost its support. The third row shows why a ratio is used: halving the point count halves every eigenvalue, and a threshold on λ3 alone would have to be retuned.

**Part 2. The real drive.** The Husky starts at x = −6.3 m and moves at a constant 0.3 m/s. The positions and scores below are the ones the paper reports for the full system.

![Figure 7. Visual score O_V against position x. Top: photos and odometry views at x = 4, 10, 25, 35 and 53 m. Bottom: the purple curve starts at 0.88, plunges to 0.02 in the densest smoke around 25 m, and climbs back over the threshold (green dashed line at 0.4) by about 35 m. After that it stays near 0.6–0.7 for the rest of the route. (From the paper.)](fig5.jpg)

| Position x | What the robot meets | Score | Mode |
|---|---|---|---|
| 4 m | Clear air at the start of Tunnel1 | O_V = 0.88 | LIV |
| about 10 m | Enters the smoke | O_V falls below 0.4 | LIV → LIVR |
| 25 m | Densest smoke; the image is nearly useless | O_V = 0.02 | LIVR |
| 35 m | Smoke thinning | O_V = 0.40 | LIVR |
| 53 m | Clear again | O_V = 0.66 | back to LIV |
| 135 m | Tunnel3 begins: smooth, repetitive | O_G reaches 40 | LIV → LIVW |
| 143 m | Worst spot | O_G = 114.2 | LIVW |
| 276 m | End of the tunnel | O_G = 9.2 | back to LIV |

Look at the photo insets (b1)–(f1) in the top row of Figure 7: at 25 m the camera image is a uniform grey. At that moment the filter is running on LiDAR and radar geometry plus radar Doppler velocity.

What the other systems do at the same places is visible in the trajectory plot.

![Figure 5. Position against time for all eight methods. (a) x (along the tunnels); red stars are the surveyed ground-truth points. (a1) zoom on the smoke region: the FAST-LIVO2 curve (magenta) oscillates and stops, marked "Failed". (a2) zoom on Tunnel3: FIRE-LIVR (green) swings back and forth by tens of metres, marked "Geometric degradation", while FIRE-Full (blue) keeps following the stars. (b) z: 4DRadarSLAM (orange) sinks to about −15 m. (From the paper.)](fig7.jpg)

In the smoke (panel a1), FAST-LIVO2 and the no-radar variant keep using bad visual residuals and diverge. In Tunnel3 (panel a2), the x estimate of the no-wheel variant stops growing steadily and instead jumps back and forth; R3LIVE and GaRLIO also drift along the tunnel axis. The full system makes two switch cycles, LIV → LIVR → LIV and LIV → LIVW → LIV, and arrives.

## Results

**Setup.** One route through three connected tunnels: Tunnel1 has features but dense smoke, Tunnel2 is smoke-free but sparse, Tunnel3 is extremely sparse and repetitive. The robot drives forward at a constant 0.3 m/s with a maximum angular speed of 0.2 rad/s. There is no GNSS underground, so ground truth is 20 points surveyed with a total station.

**Metric.** AvgErr = the mean of ‖p_estimated − p_surveyed‖ over the 20 points, in metres. A method that crashes or diverges and cannot output the full trajectory is marked as failed.

**Baselines and ablations.** FAST-LIVO2 and R3LIVE (LiDAR + IMU + camera), GaRLIO (radar + LiDAR + IMU), 4DRadarSLAM (radar only), and three reduced versions of the method itself.

| Method | Sensors | Avg. error [m] |
|---|---|---|
| **FIRE-Full** | LiDAR + IMU + camera + radar + wheel | **5.677** |
| FIRE-LIVR | Without wheel | 15.420 |
| GaRLIO | Radar + LiDAR + IMU | 17.212 |
| FIRE-Base | LiDAR + IMU + camera | 23.962 |
| R3LIVE | LiDAR + IMU + camera | 31.596 |
| 4DRadarSLAM | Radar only | 45.453 |
| FIRE-LIVW | Without radar | failed |
| FAST-LIVO2 | LiDAR + IMU + camera | failed |

What happened to each method, as the paper describes it:

| Method | In the smoke (Tunnel1) | In Tunnel3 |
|---|---|---|
| FIRE-Full | Switches to LIVR, passes | Switches to LIVW, reaches the end |
| FIRE-LIVR | Passes with radar | Severe geometric degeneration along x |
| FIRE-LIVW | Fails shortly after entering | – |
| FIRE-Base | Does not crash, but degraded | Trajectory deviation, map misalignment |
| FAST-LIVO2 | Fails shortly after entering | – |
| R3LIVE | Does not crash, but degraded | Trajectory deviation, map misalignment |
| GaRLIO | Passes with radar | Pronounced geometric degeneration |
| 4DRadarSLAM | Passes | Does not crash; drifts up to 15 m in y and z |

The maps make the same point. The paper's Figure 4 is too wide for a phone, so it is shown first whole and then as two halves.

![Figure 4. Maps from all eight methods, start on the left, Tunnel1 → Tunnel2 → Tunnel3. Only (a) FIRE-Full is complete. (From the paper.)](fig3.jpg)

![Figure 4, left half: Tunnel1 and Tunnel2. The vertical red dashed line is the first intersection in Tunnel1. The maps of (c) FIRE-LIVW and (e) FAST-LIVO2 end near it; their insets (c1), (e1) show the broken map in the smoke. Inset (a1) is the same stretch in FIRE-Full's coloured map, washed out to grey and labelled "Dense Smoke". (h) radar-only 4DRadarSLAM is a wide, noisy band. (From the paper.)](fig9.jpg)

![Figure 4, right half: Tunnel3. (a) FIRE-Full runs to the tunnel end (inset a2). (b) FIRE-LIVR and (d) FIRE-Base go wrong here; insets (b1), (d2) show tangled trajectories and smeared walls where the estimate slid along the tunnel. (f2) and the green inset show the same for R3LIVE and GaRLIO. (h2) shows the vertical drift of 4DRadarSLAM. (From the paper.)](fig10.jpg)

How to read these numbers:

- **Each helper earns its place.** Dropping the wheel raises the error from 5.7 m to 15.4 m. Dropping both helpers gives 24.0 m. Dropping only the radar ends in failure in the smoke.
- **Radar is for survival, wheels are for accuracy.** The variants with radar get through the smoke; the wheel term then removes most of the remaining along-tunnel drift.
- **A puzzle in the ablation.** FIRE-Base (no radar, no wheel) survives the smoke with 24.0 m, while FIRE-LIVW (no radar, *with* wheel) fails in the same smoke. Adding a sensor should not make things worse. The paper says only that FIRE-LIVW "lacks online observation-quality assessment" and does not explain the difference.
- **Radar alone is not enough.** 4DRadarSLAM never crashes but drifts up to 15 m in y and z, because radar points are sparse and imprecise.
- **Keep the scale in mind.** 5.7 m over a route of roughly 280 m is about 2% (our arithmetic). That is a good result for a smoky mine, and a long way from parking accuracy.
- **The margin of the threshold is thin.** In the feature-rich Tunnel1 the paper reports O_G = 34.7 and 36.7 at x = 10 and 20 m, just under the threshold of 40. A healthy scene and a degenerate one are separated by about 10% of the threshold.
- **Averages over 20 points hide the shape of the error.** From Figure 5 (our reading of the plot), FIRE-Full's x follows the stars closely to the end, and its z drifts by about 1 m in the last third. Several baseline curves end before 830 s; the paper does not say how their 20-point average was formed.

## Limitations

The paper has no limitations section, so these are our observations.

- **One site, one run, one slow speed.** A single drive at a constant 0.3 m/s, scored on 20 points. There are no repeated runs and no second environment.
- **The dual-failure mode is never exercised.** Smoke is in Tunnel1 and degenerate geometry in Tunnel3. The reported switches are LIV → LIVR → LIV and LIV → LIVW → LIV; LIVRW, the mode for both failures at once, does not occur.
- **Thresholds tuned on the test data.** 0.4 and 40 are given without a sensitivity study, and the Tunnel1 values sit close to 40. In Figure 6 the curve also appears to cross the threshold several times between about 210 and 250 m; the paper does not say whether the switch uses any hysteresis.
- **On/off, and not directional.** The detector finds the weak direction, but the wheel term then constrains the whole velocity vector, not only that direction. The text mentions that unreliable updates along degenerate directions "can be suppressed", but no such mechanism is described.
- **Claims without equations.** NHC and "online lever-arm compensation" are named in the abstract, but the only wheel equation is a velocity residual with fixed extrinsics. The Husky is skid-steered, so it does slide sideways in turns, and slip on a rough mine floor is not analyzed.
- **Unclear details.** The text says the visual term is "down-weighted or disabled" without giving the weight. It is not stated whether the radar point-to-plane residual is always on. The text also says FIRE-LIVW "lacks online quality assessment", so the ablations may have removed the detector along with the sensor.
- **Small inconsistencies.** The text says O_V falls below the threshold at x = 10 m, while the Figure 7 caption gives O_V = 0.66 there. The text calls x ∈ [0, 135] m "Tunnel1", although Tunnel2 lies in that stretch. The Figure 7 caption calls the threshold line red; in the plot it is green. The degeneracy rule is written as O_G ≥ max(s_p_th, s_r_th) with separate translation and rotation thresholds, while everything else uses the single value 40.
- **Missing ablations.** Nothing separates the radar geometric residual from the radar Doppler residual, or always-on wheel fusion from switched wheel fusion. There are no run-time numbers.

## Questions you might have

**Q. Why not keep the radar and the wheels switched on all the time?**
The paper does not test this, so the answer is our reading. Radar measurements are noisy (the radar-only baseline has 45 m error) and wheels slip, so adding them when LiDAR and camera are healthy could pull a good estimate away. On the other hand, both are weighted by their covariances in the filter, and a well-tuned always-on fusion might do as well. An "always LIVRW" row in the table would have settled it and is missing.

**Q. How can a radar measure the robot's velocity without any map?**
Each static point returns the component of the radar's own velocity along the line to that point. One point gives one number; many points in different directions give the full 3D velocity by least squares. Points that do not fit the common solution (moving objects, clutter) are rejected in the ego-velocity estimation step. No association with earlier scans is needed, which is why it keeps working when the camera is blind.

**Q. Why does the geometric score use a ratio of eigenvalues?**
Because eigenvalues grow with the number of points and their weights. A ratio of largest to smallest is independent of that scale, so one threshold can serve dense and sparse scans. The weakness is that the ratio measures lopsidedness, not weakness: a scene where one direction is very strong and the others merely normal also scores high. The Tunnel1 values of 34.7 and 36.7 against a threshold of 40 suggest this is not far from happening.

**Q. Does the wheel term only fix the weak direction?**
No. The detector identifies the weak direction (the eigenvector of the smallest eigenvalue), but the wheel residual constrains the complete velocity vector. So wheel information also enters the directions LiDAR still handles well. With a slow robot in a straight tunnel that does little harm; for precise lateral positioning it could (our reading).

**Q. Does smoke not affect the LiDAR as well?**
The abstract says smoke and dust "degrade LiDAR point-cloud features", and this is the stated reason for adding radar points as a second source of geometry. The paper does not quantify it. FIRE-Base and R3LIVE, which have LiDAR but no radar, get through the smoke without crashing, so in this experiment LiDAR was at least not blinded.

**Q. How is this different from methods that only detect degeneracy, like X-ICP?**
X-ICP-style methods find the weak direction and stop updating the pose along it, which avoids a wrong update but leaves the direction to the IMU or another prior. FIRE-LIVWO instead brings in a new measurement, wheel velocity, when the direction goes weak. The two are complementary; this paper uses the detector only as a switch.

**Q. What would I need to try it?**
The code is stated to be on GitHub. You need the five sensors with known extrinsics (LiDAR, camera and radar to IMU; wheel frame to IMU) and time synchronization, and the two thresholds (0.4 and 40 in the paper). Expect to retune both for a different camera, LiDAR and environment.

## Practical lens

**Where it fits a parking stack.** This is the degeneracy fallback a parking car needs, almost verbatim. A long garage aisle or ramp is Tunnel3: repetitive pillars, smooth walls, and translation along the aisle going weak. A car has wheel odometry, and a car-like (Ackermann) vehicle at parking speed obeys the no-side-slip assumption much better than a skid-steered Husky, so the wheel term should work better on a car than it does here. The visual score also has a counterpart. An AVM + weighted GICP SLAM (Sensors 2023) depends on image quality (dark corners, glare from lamps, wet floors), and a per-frame AVM quality score could gate the AVM terms the way O_V gates the camera. Radar matters less indoors, unless robustness to rain or dust outside is needed later.

**What would break on a real car.**

- **The accuracy level.** A system judged at 5.7 m says nothing about the 10–20 cm that parking needs. In particular, switching in the full wheel velocity may *hurt* lateral accuracy that LiDAR still provides.
- **Chattering.** In a garage the eigenvalue ratio will jump every time the car passes a pillar or a gap between parked cars. Without hysteresis the mode would flip constantly.
- **Parked cars change the score.** A full aisle gives plenty of along-aisle structure; the same aisle empty does not. A fixed threshold of 40 from a mine will not carry over.
- **Smoke model on AVM.** The dark channel prior assumes haze. Glare and reflections on a wet floor are a different degradation and would need a different score.

**What you could try in a week.** On an existing garage log, compute the translation-block ratio λ1/λ3 of the LiDAR registration along the route and plot it like Figure 6, marking where it crosses a threshold. Then add a wheel velocity residual with the NHC at the rear axle only in those segments, and compare end-point drift against always-on and never-on wheel fusion. The always-on row is the comparison this paper leaves out.

**Paper opportunity.** "Direction-selective, degeneracy-triggered wheel and AVM fusion for parking garages." Add wheel information only along the weak eigenvector (the aisle direction) and leave LiDAR in charge of lateral position and yaw, where it stays strong; use a proper Ackermann model; evaluate at the accuracy parking needs. FIRE-LIVWO is the natural baseline: binary switching, a full-velocity wheel term, and a skid-steer platform.

## Key terms

- **4D mmWave radar**: a radar that gives range, azimuth, elevation and Doppler velocity for each point; it penetrates smoke and dust.
- **Doppler velocity constraint**: the measured radial speed of each radar point must match the sensor velocity projected onto that point's direction.
- **Non-holonomic constraint (NHC)**: a wheeled vehicle does not move sideways or vertically in its own frame.
- **Transmittance / dark channel prior**: how much scene light survives the haze; the dark channel prior estimates it from a single image.
- **Observability score**: here, a scalar that says how well current measurements constrain the state (O_V for vision, O_G for geometry).
- **Eigenvalue ratio**: largest over smallest eigenvalue of a Hessian block; large means one direction is far weaker than another.
- **Lever arm**: the offset between a sensor and the IMU; when the body rotates, the sensor moves at ω × offset relative to the IMU.
- **IESKF**: iterated error-state Kalman filter, the estimator used by FAST-LIO2 and FAST-LIVO2.
