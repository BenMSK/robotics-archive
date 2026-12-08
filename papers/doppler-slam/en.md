> **TL;DR** Doppler-SLAM is one open-source SLAM system for either a 4D radar or an FMCW LiDAR, plus an IMU. Both sensors measure the radial velocity (Doppler) of every point. The system uses it three ways: it drops moving points by comparing each point with the Doppler the IMU predicts, it adds a velocity residual to scan matching, and it calibrates the sensor–IMU extrinsic online. On a 4.6 km Snail-Radar drive it reaches 1.53 m error with radar, against 18.2 m for the next best radar method and 1.87 m for LiDAR-based FAST-LIO2.

| At a glance | |
|---|---|
| **Task** | SLAM for a road vehicle in traffic, with a sensor that measures per-point Doppler (4D radar or FMCW LiDAR) and an IMU |
| **Input → output** | Point cloud with a radial velocity per point + IMU data → odometry, ego velocity, map, and the sensor–IMU extrinsic |
| **Core idea** | Predict the Doppler every static point should show from the IMU-propagated velocity; use the mismatch once as a filter (drop moving points) and once as a residual beside point-to-plane in an iterated EKF |
| **Tested on** | Snail-Radar, HeRCULES, NTU4DRadLM and the authors' new IMADAR dataset (up to 110 km/h); AMD Ryzen 5600X CPU |
| **Headline result** | Snail-Radar 20240113/3 (4.6 km): APE 1.532 m with radar, vs 18.24 m for the best other radar method and 1.870 m for FAST-LIO2 on LiDAR |
| **Code** | Released with the IMADAR dataset: github.com/Wayne-DWA/Doppler-SLAM (C++, ROS1, GTSAM) |

## Why this paper

The robust-SLAM question in a parking lot is usually "how do I keep moving cars out of the map?" The usual answers are detection (semantic segmentation), RANSAC or robust kernels. A Doppler sensor gives a more direct answer: every point arrives with its speed toward or away from the sensor. If you know your own velocity, a point whose Doppler does not match what a static point would show must be moving. That takes one scan, no learning and no tracking.

This paper builds a complete SLAM pipeline around that idea and tests it on four datasets, including a night parking-lot sequence. It was accepted to RA-L in July 2025.

Figure 1 shows the claim of the title: the same software builds a map from a 4D radar (left) and from an FMCW LiDAR (right), each paired with an IMU.

![Figure 1. HeRCULES "Sports Complex" mapped twice by the same system. Left: radar map and trajectory (blue). Right: FMCW LiDAR map and trajectory (green). Red is ground truth. Compare how sparse the radar map is, and look at the zoomed corners at the bottom, where the radar path separates slightly from the red line. (From the paper.)](fig4.jpg)

## Before you read

- **Doppler velocity is radial only.** The sensor measures how fast the distance to a point changes, not the point's full velocity. Drive at 10 m/s toward a wall: the wall straight ahead closes at 10 m/s, a wall point 60° to the side closes at 5 m/s (10 × cos 60°), and a point exactly beside you shows 0.
- **4D radar and FMCW LiDAR.** A 4D radar returns range, azimuth, elevation and Doppler for each point. It works in rain, fog and darkness, but its point cloud is sparse and noisy, and reflections off walls create false "ghost" points. An FMCW (frequency-modulated continuous-wave) LiDAR is a LiDAR that also measures Doppler per point; ordinary time-of-flight LiDARs do not.
- **IMU propagation.** Between two scans the IMU's angular rate and acceleration are integrated to predict the new pose and velocity. The prediction drifts over long times but is good over the fraction of a second between scans.
- **Point-to-plane scan matching.** To align a new scan with the map, take each scan point, find a few nearby map points, fit a small plane to them and measure how far the scan point is from that plane. The right pose is the one that makes all these distances small. It works better than point-to-point matching because a LiDAR never hits exactly the same spot twice, but it does hit the same wall.
- **Iterated extended Kalman filter (IEKF).** The filter starts from the IMU prediction and corrects it with measurement residuals, re-linearizing a few times until the state stops changing. FAST-LIO2, the LiDAR-inertial baseline here, works this way with point-to-plane residuals. "Tightly coupled" means every point's residual enters the filter directly, rather than a finished scan-matching pose.
- **Extrinsic calibration.** The rigid transform (rotation and translation) between sensor and IMU. It is needed to turn "velocity of the IMU" into "velocity of the sensor".
- **Loop closure and pose graph.** Odometry drifts. When the car returns to a place it has seen, a place-recognition method (here ScanContext) notices it and adds a constraint "these two poses are at the same spot". A pose graph, a set of poses linked by such constraints and solved here with the GTSAM library, then spreads the correction over the whole trajectory.

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| Radar point matching (Radar-ICP, 4DRadarSLAM, KISS-ICP on radar) | ICP or GICP on radar points | Sparse, noisy points give wrong matches in large or dynamic scenes: 18 to 490 m error on Snail-Radar |
| Ego velocity by least squares | Fit one ego velocity to all Doppler readings; points on the fit are "static" | Assumes most points are static. A tram or a line of cars can dominate the fit |
| Radar-inertial methods (Graph-RIO, RIV-SLAM) | Add the IMU as a motion constraint | Still tens of meters; the paper says they fail to detect loop closures in dynamic scenes |
| LiDAR-inertial (FAST-LIO2) | IEKF with point-to-plane residuals | Ignores Doppler even when the LiDAR provides it; moving objects enter the map |
| Learned radar features and place recognition | A network extracts features or scene descriptors | Needs large training sets and may generalize poorly to new environments |

The second row deserves a closer look, because it is what this paper replaces. If the sensor moves with velocity v_S and a point is static, its Doppler is the part of v_S along the ray to that point. Every static point therefore gives one equation with the same three unknowns (the components of v_S). With hundreds of points you can solve for v_S by least squares, usually inside a RANSAC loop, and call every point that fits the solution "static". The catch is the voting: the fit follows the majority. If most of what the radar sees is one large moving object, the majority is wrong.

Two more gaps motivate the paper. Existing methods serve one sensor type each, and radar-inertial methods depend on an accurate sensor–IMU calibration that is usually done once, offline.

## Key idea

Use the IMU, not the scan, to predict what the Doppler of each static point **should** be, and compare point by point.

The same comparison is used twice. As a hard test it removes moving points and radar ghost points (the **velocity filter**). As a soft cost it enters scan matching (the **Doppler residual**): the estimated state must explain where the points are and also how fast they appear to move.

**An analogy.** You sit on a train and know its speed from the display above the door. You then know how fast each pole outside should slide past the window. A car on the road beside the track slides past at a different rate, so it must be moving. The least-squares method has no display: it guesses the train's speed from what most things outside are doing. That works in open country and fails when another train fills the window.

| | Least-squares ego velocity | Doppler-SLAM |
|---|---|---|
| Reference velocity | Fitted to the scan itself | Predicted by the IMU |
| Assumption | Most points are static | The IMU prediction is good over one scan interval |
| Many moving points | The fit follows them | They are rejected one by one |
| Doppler in scan matching | Often not used | Residual for every point |
| Sensor–IMU extrinsic | Calibrated once, offline | Part of the filter state, refined in a factor graph |

## How it works

```flow
1. IMU propagation | Integrate IMU data up to the new scan to predict the state, including the body velocity.
2. Velocity filter | For every point, compare the predicted and the measured Doppler; drop the point if they differ by more than Υ.
3. Motion compensation | FMCW LiDAR only: move every point, and its Doppler value, to the scan-end time.
4. State estimation | An iterated EKF minimizes a point-to-plane residual and a Doppler residual for each point.
5. Loop closure | ScanContext finds revisited places; a pose graph in GTSAM removes the drift.
6. Online calibration | A factor graph refines the sensor–IMU extrinsic, most of all when a loop closes.
```

![Figure 2 (left part). The pipeline. Read it left to right: inputs, velocity filter, motion compensation, state estimation, then loop closure and online calibration. Follow the "Predicted Velocity" arrow: IMU propagation feeds "Dynamic Outlier Removal" before any scan matching happens. The pink ovals at the top are the four outputs. (From the paper.)](fig1.jpg)

Steps 1 to 4 are the front-end and run for every scan. Steps 5 and 6 are the back-end.

### Step 1: IMU propagation

**In:** the state after the previous scan and all IMU samples since then. **Out:** a predicted state x̂ and its covariance P̂ at the time of the new scan.

**What the IMU measures** (Eq. 1). The gyroscope reading is the true angular rate plus a slowly drifting bias plus white noise, ω̂ = ω + b_ω + n_ω. The accelerometer reading is the true acceleration with gravity removed, rotated into the IMU frame, again plus bias and noise. The biases are unknown and change slowly, so they must be estimated along with the pose.

**The state** (Eq. 3) has eight 3-dimensional blocks, 24 dimensions in total:

| Block | Meaning |
|---|---|
| R_b, p_b, v_b | Rotation, position and velocity of the body (IMU) in the world frame |
| b_g, b_a | Gyroscope and accelerometer bias |
| g | Gravity vector |
| R_sb, p_sb | Sensor–IMU extrinsic: rotation and translation |

The world frame is simply the first body frame. The extrinsic is part of the state, so the filter can adjust it at every scan; this is the hook the online calibration of Step 6 builds on.

**Propagation** (Eq. 4). For every IMU sample, with Δt the IMU sampling period:

```
x ← x ⊞ ( f(x, u, w) · Δt )
```

f is the motion model (how rotation, position and velocity change given the IMU reading u and noise w), and ⊞ is "add on the manifold": ordinary addition for vectors, composition for rotations. In words: turn by the measured angular rate, accelerate by the measured acceleration, for one IMU period. For example, at 10.00 m/s with a measured forward acceleration of 1 m/s², after 0.05 s the predicted speed is 10.05 m/s. The covariance grows at the same time (Eq. 8), P̂ ← F·P̂·Fᵀ + F_w·Q·F_wᵀ, where F and F_w are the Jacobians of the motion model and Q is the IMU noise covariance from IMU calibration. In words: uncertainty is carried forward and a little is added at every step.

Why this step matters more here than in other systems: its output v_b is the reference for the velocity filter. Everything in Step 2 depends on this prediction being good for one scan interval.

### Step 2: Velocity filter

**In:** the scan (each point with a position and a measured Doppler v_j) and the predicted state. **Out:** the same scan without moving points and ghost points.

**Sensor velocity** (Eq. 6). The IMU and the sensor sit at different places on the car, so their velocities differ whenever the car turns:

```
v̂_S = R_sbᵀ · ( Rᵀ · v_b  +  (ω − b_ω) × p_sb )
```

- Rᵀ·v_b rotates the predicted body velocity from the world frame into the body frame.
- (ω − b_ω) × p_sb is the **lever-arm term**: the bias-corrected angular rate crossed with the sensor's offset from the IMU.
- R_sbᵀ rotates the sum into the sensor frame.

A quick example of the lever arm. Toy numbers for illustration, not from the paper. The car turns at 0.5 rad/s and the radar sits 1.5 m ahead of the IMU. The radar then moves sideways at 0.5 × 1.5 = 0.75 m/s even if the IMU itself has no sideways velocity. A static pillar directly beside the radar would show a Doppler of 0.75 m/s. Without the lever-arm term the prediction would be 0, and a tight threshold would throw the pillar out as "moving".

**Predicted Doppler of a point** (Eqs. 5 and 7). Let r_j be the unit vector from the sensor to point j. Then

```
v̂_j = r_j · v̂_S
```

In words: the predicted Doppler is the part of the sensor's velocity that points along the ray. This is the same cosine rule as in *Before you read*: 10 m/s straight ahead, 5 m/s at 60°, 0 at 90°. (A note on signs: Eq. 5 in the paper writes the measured Doppler with a minus sign, Eq. 7 and Eq. 11 without, and the plot in Figure 3 shows positive values for points ahead. What matters is that prediction and measurement use the same convention.)

**The test.**

```
keep point j   if   | v̂_j − v_j | ≤ Υ
```

Υ is a preset threshold that absorbs "low-amplitude fluctuations caused by sensor noise". The paper does not give its value. A point that fails is either on a moving object or a ghost; both are removed before any matching.

Why it is done this way: the test needs no majority. Each point is judged alone against a reference that comes from a different sensor, so it still works when most of the view is moving. The price is that the reference must be right.

### Step 3: Motion compensation

A radar captures all points and their Doppler at one instant, so this step is skipped for radar. A scanning LiDAR collects points one after another while the car moves, so both the positions and the Doppler values inside one scan belong to slightly different moments.

- **Geometry compensation** (as in FAST-LIO). The IMU samples are replayed backward from the scan-end time, giving the sensor's pose at each point's time stamp. Each point is then moved by the relative pose between its own time and the scan end. Afterwards the scan looks as if every point had been measured at the same instant. Without this, a car at 20 m/s moves 2 m during a 0.1 s scan and walls come out sheared (our example).
- **Doppler compensation** (inspired by FMCW-LIO). The same backward propagation gives the change of the sensor's velocity between the point's time and the scan end. Its projection on the ray is subtracted from the measured Doppler, so all Doppler values also refer to the scan-end velocity. Dynamic points have already been removed in Step 2, so what remains really is only ego motion.

### Step 4: State estimation

**In:** the filtered, compensated points and the predicted state. **Out:** the corrected state x̄ and covariance P̄, which are also the odometry output.

Each surviving point contributes two residuals, drawn in Figure 4.

![Figure 4. The two residuals of one scan point (red). The geometry residual (ᵍr) is its distance to the plane fitted through nearby map points (green and blue). The Doppler residual (ᵈr) lives along the ray from the point to the sensor (black triangle): it is the mismatch between predicted and measured radial velocity. (From the paper.)](fig3.jpg)

**Geometry residual** (Eqs. 9–10). The point is transformed into the world frame, m_W = T_wb · T_bs · m_S: first sensor to body with the extrinsic, then body to world with the current pose. Its five nearest neighbors in the map are found with an ikd-Tree (the incremental k-d tree of FAST-LIO2) and a small plane is fitted to them, with normal u_j and centroid q_j. Then

```
ᵍr_j = u_jᵀ · ( T_wb · T_bs · m_S − q_j )
```

In words: the signed distance from the scan point to the local plane. If the pose and the extrinsic were perfect and there were no noise, it would be 0. For example, a point that ends up 8 cm in front of the wall its neighbors define has a residual of 0.08 m.

**Doppler residual** (Eq. 11).

```
ᵈr_j = σ · ( r_j · R_sbᵀ · ( Rᵀ·v_b + (ω − b_ω) × p_sb )  −  v_j )
```

The bracket is exactly the velocity filter's comparison: predicted Doppler minus measured Doppler. σ is the time interval between this scan and the previous one. For example, a mismatch of 0.2 m/s with scans 0.1 s apart gives a residual of 0.02 m. Our reading of the factor σ: it turns a velocity error into the distance error that would build up over one scan interval, so it has the same unit as the geometry residual.

Why add this residual when moving points are already gone? Because it observes different states. The geometry residual depends on pose and extrinsic. The Doppler residual depends on velocity, rotation, gyro bias and extrinsic. With geometry alone, velocity is only observed indirectly, through how the pose changes from scan to scan. With Doppler, every single point measures it directly. In a scene where geometry is weak (few radar points, a featureless road), the velocity is still pinned down.

**Putting it together** (Eq. 12). The filter looks for the correction x̃ that minimizes

```
‖ x ⊟ x̂ ‖²_P̂   +   Σ_j ‖ ᵍr_j + ᵍH_j·x̃ + ᵈr_j + ᵈH_j·x̃ ‖²_R
```

- The first term is the **prior**: stay close to the IMU prediction x̂, weighted by its covariance P̂ (⊟ is "subtract on the manifold").
- The second term sums over all m points. ᵍH_j and ᵈH_j are the Jacobians of the two residuals, that is, how each residual changes when the state changes a little. R is the measurement noise.
- As printed, the two residuals of a point and their Jacobians are added into one term (the stacked matrix is H = [ᵈH_1 + ᵍH_1, …, ᵈH_m + ᵍH_m]ᵀ). A more common formulation would keep them as two separate rows; we have not checked which the released code does.

The solution is the standard Kalman update (Eq. 13), with gain

```
K = ( Hᵀ·R⁻¹·H + P⁻¹ )⁻¹ · Hᵀ·R⁻¹
```

In words: K decides how much of the residuals to accept. Where the prior is uncertain (large P) and the measurements are precise (small R), the state moves a lot; in the opposite case it barely moves. "Iterated" means the residuals and Jacobians are recomputed at the corrected state and the update is repeated until it converges, because the plane matches and the linearization both depend on the state. After convergence the covariance is P̄ = (I − K·H)·P (Eq. 14).

### Step 5: Loop closure

Front-end poses become odometry factors in a GTSAM graph. ScanContext, a place-recognition method that summarizes a scan as a compact descriptor of the surroundings and compares it with the descriptors of earlier keyframes, proposes loop candidates. A detected loop becomes a factor that "encodes relative poses to reduce drift". The graph is then optimized.

Two things the paper does not describe: how ScanContext is applied to sparse radar clouds, and how loop candidates are verified. The effect is measured, though: in the tables, "Doppler-Odometry" is the system without this step.

### Step 6: Online calibration

When the sensor–IMU extrinsic is already known, the back-end is only the loop-closure optimization of Step 5. When online calibration is switched on, three more factor types are added to the same graph, giving five in total.

![Figure 2 (right part). Online calibration as a factor graph over time. Upper dotted track: the IMU frame; lower dashed track: the radar frame. Between two time steps Δt apart there is an IMU pre-integration factor (red arc, top), an ego-velocity factor (yellow arc, bottom) and an odometry factor (blue diamond). The cyan arrow labeled R, T links the two frames: it is the extrinsic, the parameter being optimized (green box). The dark blue arc is a loop closure. (From the paper.)](fig6.jpg)

| Factor | What it constrains | Always on? |
|---|---|---|
| Odometry | Relative pose between consecutive keyframes, from the front-end (Eq. 14) | Yes |
| Loop closure | Relative pose between a keyframe and an earlier one (ScanContext) | Yes |
| IMU pre-integration | Motion between keyframes as the IMU saw it | Only with calibration |
| Ego velocity | Sensor velocity from a least-squares fit to Doppler, using only points that passed the velocity filter | Only with calibration |
| Extrinsic transform | The sensor–IMU rotation and translation, taken from the front-end estimate (Eq. 14) | Only with calibration |

The logic, in our words: the IMU factors say how the IMU moved, the ego-velocity factors say how the sensor moved, and the only thing that can reconcile the two is the rigid transform between them. Note that least squares returns here, but in a safe role: it runs after the velocity filter, on points already known to be static, so the "majority is static" assumption now holds by construction. The paper adds that a loop closure "constrains the extrinsic estimation globally", and in Figure 2 the extra refinement is triggered by "Loop Detection: Yes".

On the authors' own IMADAR dataset the radar-to-IMU extrinsic comes entirely from this procedure; the LiDAR-to-IMU extrinsic was calibrated with LI_Init.

**Settings in one place.**

| Item | Value |
|---|---|
| State | 24 dimensions (Step 1) |
| Plane fitting | 5 nearest map neighbors, ikd-Tree |
| Velocity threshold Υ | Not given |
| Doppler residual weight | σ = time between consecutive scans |
| Measurement noise R, IMU noise Q | Not given (Q "from IMU calibration") |
| Place recognition / graph solver | ScanContext / GTSAM |
| Implementation | C++, ROS1 |
| Computer | AMD Ryzen 5600X (4.6 GHz), 32 GB RAM; no GPU mentioned |

## Worked example

**Part 1. Five points in one scan.** Toy numbers for illustration, not from the paper. The car drives straight at 10 m/s, the IMU prediction is exact, and Υ = 0.5 m/s. Doppler is counted as closing speed.

| Point | Predicted (m/s) | Measured (m/s) | Difference | Verdict |
|---|---|---|---|---|
| Wall straight ahead | 10.0 | 10.1 | 0.1 | static, keep |
| Pillar 60° to the left | 5.0 | 4.9 | 0.1 | static, keep |
| Car ahead, driving away at 6 m/s | 10.0 | 4.0 | 6.0 | dynamic, drop |
| Oncoming car at 8 m/s, 20° off axis | 9.4 | 16.9 | 7.5 | dynamic, drop |
| Pedestrian straight ahead, walking sideways at 1.5 m/s | 10.0 | 10.0 | 0.0 | **kept as static** |

How each row is computed: predicted = 10 × cos(angle). Measured = (own speed − the target's speed away from us) × cos(angle); for the oncoming car that is (10 + 8) × cos 20° = 16.9.

The last row is the blind spot: motion across the beam has no radial component.

**Part 2. The tram scene from the paper.** Figure 3 is recorded at a busy junction in front of a station.

![Figure 3. Top: camera view with a tram (red box) and three vehicles (blue boxes) in front of the car. Bottom left: radar points after the velocity filter, purple = dynamic, green = static. Bottom right: the least-squares method; the blue curve is the fitted ego velocity over azimuth, green dots are its inliers, red dots its outliers. Dashed arrows link the tram and the vehicles to their radar points. (From the paper.)](fig2.jpg)

Start with the least-squares view, enlarged:

![Figure 3, bottom right panel. Each dot is one radar point: its azimuth (horizontal, radians) against its measured Doppler (vertical, m/s). The blue curve is the least-squares ego-velocity model. Green: points the fit calls inliers (static); red: outliers. The red box marks the tram's points, which sit on the curve. (From the paper.)](fig10.jpg)

Why is the model a curve? Static points obey the cosine rule, so plotted against azimuth they form an arc with its peak straight ahead. Read off the plot, the fitted arc peaks at about 6.5 m/s at azimuth 0, so the fit says the car is driving forward at roughly 6.5 m/s. Now look at what else is in the plot:

- The **tram's points** (red box) lie on the arc and are counted as inliers. They help to define the fit.
- A row of red points at about 2.5 m/s and more at about −3 to −4 m/s, all near azimuth 0: objects ahead whose distance shrinks more slowly than the fit expects, or grows (our reading: the vehicles in the blue boxes).
- A small green group near 0 m/s is marked "inlier" although it is far from the curve. The paper does not explain it.

Now the velocity filter's view of the same scan:

![Figure 3, bottom left panel. The radar points seen from above, colored by the velocity filter: green = static, purple = dynamic. The red box is the tram, the three blue boxes are the vehicles ahead. Several other purple groups lie between them. (From the paper.)](fig9.jpg)

| Step | Least squares (right panel) | Velocity filter (left panel) |
|---|---|---|
| Reference | A curve fitted to the Doppler readings of this scan | Doppler predicted from the IMU velocity |
| The tram | Its points lie on the fitted curve (red box) and help to define it | Purple: rejected |
| Clusters below the curve | Some are labeled outliers (red), some inliers (green) | The vehicles ahead are purple: rejected (blue boxes) |
| Result | The paper: the fit "incorrectly incorporates" the tram's Doppler | A static point set for scan matching |

One caution when reading this figure (our reading). The right panel shows the least-squares fit, not the IMU prediction. So the figure itself does not show how far the tram's Doppler is from the IMU-predicted value; for that we rely on the purple color in the left panel and on the paper's statement. A plot of predicted against measured Doppler would have made the argument complete.

**Part 3. One sequence, one module removed at a time.** The paper's ablation on Snail-Radar 20240113/3 (4.6 km, radar) can be read as a trace of what each step buys. APE in meters:

| Configuration | APE (m) | What went missing |
|---|---|---|
| Full system | 1.532 | – |
| Without loop closure (Step 5) | 3.378 | Accumulated drift is no longer removed |
| Without online calibration (Step 6) | 4.140 | The extrinsic stays at its initial value |
| Without the Doppler residual (Step 4) | 5.671 | Velocity is no longer measured by each point |
| Without the velocity filter (Step 2) | 16.07 | Moving points and ghosts enter matching and the map |

The order of the damage matches the order of the pipeline: the earlier a step sits, the more depends on it.

## Results

**Setup.** Four datasets:

| Dataset | Sensor used | Character |
|---|---|---|
| Snail-Radar | Continental ARS548 radar (FAST-LIO2 runs on its LiDAR) | Long drives, 0.5–8.5 km |
| HeRCULES | ARS548 radar and Aeva FMCW LiDAR | Mountain, campus, night parking lot, rain |
| NTU4DRadLM | Oculii Eagle radar | Handcart and car |
| IMADAR (new) | Altos V2 radar (77 GHz); two Livox Mid-70 LiDARs for the baselines | Urban and highway, up to 110 km/h; the public sets are mostly below 50 km/h |

For IMADAR, ground truth comes from a U-Blox F9 RTK-GNSS combined with inertial navigation, which the paper says is accurate to centimeters. Figure 5 shows the car.

![Figure 5. The IMADAR recording platform. Left: the roof rack on the test car (red box). Right: CAD model with the Altos V2 radar, the two Livox Mid-70 LiDARs, the IMU, a camera and two GNSS antennas. (From the paper.)](fig7.jpg)

Metrics: **APE** (absolute pose error) is the distance of the whole trajectory from ground truth; it shows accumulated drift. **RPE** (relative pose error) is the error of the motion from one frame to the next, given in meters and in degrees; it shows local accuracy. Lower is better for both. Snail-Radar and HeRCULES are evaluated in the horizontal plane only; NTU4DRadLM and IMADAR in 3D. Some baseline numbers are taken from another paper (RAI-SLAM). "Doppler-Odometry" is the system without loop closure.

**Snail-Radar, APE (m), long sequences** (first row LiDAR, all others radar)

| Method | 113/3 (4.6 km) | 115/2 (6.6 km) | 123/2 (8.5 km) |
|---|---|---|---|
| FAST-LIO2 + loop closure, on LiDAR | 1.870 | 1.183 | 9.889 |
| KISS-ICP | 68.40 | 147.1 | 167.8 |
| Radar-ICP | 18.24 | 31.62 | 37.47 |
| 4DRadarSLAM | 53.23 | 491.2 | 454.5 |
| Graph-RIO | – | 763.4 | – |
| RIV-SLAM | 30.17 | 33.1 | 35.51 |
| Doppler-Odometry | 3.375 | 9.391 | 10.59 |
| **Doppler-SLAM** | **1.532** | **5.651** | **5.810** |

**Snail-Radar, APE (m), short sequences**

| Method | 113/1 (0.5 km) | 123/3 (2.2 km) |
|---|---|---|
| FAST-LIO2 + loop closure, on LiDAR | 0.359 | 0.693 |
| KISS-ICP | 4.389 | 45.86 |
| Radar-ICP | 3.946 | 7.893 |
| 4DRadarSLAM | 8.908 | 142.1 |
| Graph-RIO | 9.523 | 497.0 |
| RIV-SLAM | 4.131 | 6.120 |
| Doppler-Odometry | 0.285 | 2.608 |
| **Doppler-SLAM** | 0.316 | 1.556 |

**Snail-Radar, local accuracy on 113/3** (RPE per frame)

| Method | RPE (m) | RPE (°) |
|---|---|---|
| FAST-LIO2 + loop closure, on LiDAR | 0.007 | 0.011 |
| KISS-ICP (radar) | 0.240 | 0.155 |
| Radar-ICP | 0.238 | 0.156 |
| 4DRadarSLAM | 0.737 | 1.170 |
| RIV-SLAM | 0.213 | 0.142 |
| Doppler-SLAM (radar) | 0.150 | 0.111 |

**HeRCULES, APE (m)**

| Sequence | FAST-LIO2 + LC (LiDAR) | Doppler-SLAM (FMCW LiDAR) | Doppler-SLAM (radar) |
|---|---|---|---|
| Mountain (4 km) | 4.595 | 4.498 | 43.05 |
| Library (1.6 km) | 5.234 | 3.365 | 13.24 |
| Sports Complex (1.4 km) | 2.114 | 2.069 | 2.718 |
| Parking Lot 3 Night (0.5 km) | 1.828 | 1.642 | **0.717** |
| Street (1 km, rain) | 2.966 | 2.813 | 7.448 |

**HeRCULES, radar methods only, APE (m)**

| Sequence | RIV-SLAM | Radar-ICP | Doppler-SLAM (radar) |
|---|---|---|---|
| Mountain | 206.9 | 118.6 | 43.05 |
| Library | 4.175 | 10.23 | 13.24 |
| Sports Complex | – | 7.125 | 2.718 |
| Parking Lot 3 Night | 2.380 | 3.414 | 0.717 |
| Street | 10.74 | 11.66 | 7.448 |

**NTU4DRadLM, APE (m)**

| Method | cp (handcart, 0.25 km) | loop2 (car, 4.79 km) | loop3 (car, 4.23 km) |
|---|---|---|---|
| 4DRadarSLAM | 0.861 | 43.67 | 334.7 |
| Go-RIO | 1.035 | – | 52.74 |
| Doppler-Odometry | 3.267 | 50.56 | 48.34 |
| **Doppler-SLAM** | 1.508 | 4.278 | 8.182 |

**IMADAR (high speed), APE (m), with RPE (m) in parentheses**

| Sequence | FAST-LIO2, one LiDAR | FAST-LIO2-Multi, two LiDARs | Doppler-SLAM, radar |
|---|---|---|---|
| WoehrSee (7.1 km) | 24.89 (0.22) | 18.65 (0.115) | 30.55 (0.178) |
| HBF (4.7 km) | 15.56 (0.29) | 2.50 (0.104) | 8.46 (0.21) |
| N4 (15.4 km) | 138.77 (0.252) | 58.75 (0.153) | 102.9 (0.216) |

![Figure 7. IMADAR "HBF", an urban route around a main station. Yellow: Doppler-SLAM with radar; green: FAST-LIO2 with one LiDAR; blue: FAST-LIO2 with two LiDARs; dotted black: ground truth. The green path leaves the others on the long street in the middle and in the loop on the right. (From the paper.)](fig5.jpg)

![Figure 6. IMADAR "WoehrSee", a loop around a lake, same colors. Here the radar result (yellow) is the worst of the three: it bulges outward at the bottom and takes a different shape around the small detour at the lower left. (From the paper.)](fig8.jpg)

**Ablation: remove one module at a time** (APE m, with RPE m / ° in parentheses)

| Variant | Radar, Snail-Radar 113/3 | FMCW LiDAR, HeRCULES Street |
|---|---|---|
| without velocity filter | 16.07 (0.216 / 0.373) | 11.06 (0.112 / 0.102) |
| without Doppler residual | 5.671 (0.149 / 0.111) | 3.350 (0.071 / 0.080) |
| without online calibration | 4.140 (0.159 / 0.111) | 3.476 (0.052 / 0.038) |
| without loop closure | 3.378 (0.151 / 0.113) | 2.940 (0.046 / 0.039) |
| full system | **1.532** (0.150 / 0.111) | **2.813** (0.029 / 0.024) |

**Computation time per scan (ms)**

| Module | Radar (113/3) | FMCW LiDAR (Street) |
|---|---|---|
| Velocity filter | 0.024 | 0.175 |
| Doppler residual | 1.877 | 10.8 |
| Online calibration | 0.036 | 0.097 |
| Loop closure | 37.72 | 137 |

How to read these numbers:

- **Among radar methods the gap is large.** On the three long Snail-Radar sequences Doppler-SLAM is 5 to 12 times better than the best other radar method, and even without loop closure it beats all of them. Graph-RIO fails outright on two of the five sequences.
- **Radar against LiDAR on Snail-Radar is 3 to 2.** Radar Doppler-SLAM beats LiDAR FAST-LIO2 on 113/3, 123/2 and the short 113/1 (0.316 vs 0.359 m). LiDAR wins clearly on 115/2 and on 123/3 (0.693 vs 1.556 m).
- **Locally, radar is still about twenty times noisier than LiDAR.** On 113/3 the frame-to-frame RPE is 0.150 m for radar Doppler-SLAM against 0.007 m for LiDAR, yet the APE is slightly better. Our reading: the radar's frame-to-frame error is mostly noise that averages out, not a bias that accumulates, and the Doppler measurement keeps the velocity from drifting.
- **Loop closure is not always a gain.** On the 0.5 km sequence 113/1 the version without it is slightly better (0.285 vs 0.316 m). On the long NTU4DRadLM car loops it is decisive: 50.56 → 4.278 m and 48.34 → 8.182 m.
- **On an FMCW LiDAR the gain is real but modest.** Doppler-SLAM beats FAST-LIO2 on all five HeRCULES sequences, by 2% (Sports Complex, Mountain) to 36% (Library). Its RPE is not always better (Mountain: 0.128 vs 0.085 m).
- **Radar on HeRCULES is mixed.** The best number in the whole table is radar on Parking Lot 3 Night (0.717 m). But Mountain is 43 m (other radar methods: 119 and 207 m), and on Library radar Doppler-SLAM (13.24 m) loses to both RIV-SLAM (4.175 m) and Radar-ICP (10.23 m).
- **NTU4DRadLM.** On the two car loops it reaches 4.278 and 8.182 m where the best baseline has 43.67 and 52.74 m. On the 0.25 km handcart sequence it is worse (1.508 m vs 0.861 m for 4DRadarSLAM).
- **At high speed two LiDARs still win everywhere.** The paper credits their higher update rate and wider field of view. Radar beats the single-LiDAR FAST-LIO2 on HBF and N4 and loses on WoehrSee (Figure 6). An error of 102.9 m over 15.4 km is not small.
- **The velocity filter matters most.** Without it the error grows about 10 times on radar and 4 times on FMCW LiDAR. Each of the other modules is worth roughly a factor of 2 to 4 on radar and much less on LiDAR.
- **It is cheap.** The Doppler-specific parts cost under 2 ms per radar scan and about 11 ms per LiDAR scan (the LiDAR cloud is denser). Loop closure is the most expensive module; the paper states that it "remains within real-time capability". Total time per scan and sensor frame rates are not reported.

## Limitations

- **It needs a Doppler sensor.** 4D radar is spreading in cars, but FMCW LiDAR is still rare. A time-of-flight LiDAR gets none of this.
- **Radar is still far from LiDAR in absolute terms** on long or hilly routes (43 m on Mountain, 103 m on N4).
- **The filter trusts the IMU prediction.** If the predicted velocity is off (a bad bias, a wrong extrinsic at start-up), static points are rejected or moving ones kept. Υ is set by hand, its value is not reported, and there is no sensitivity study.
- **Doppler sees only radial motion.** An object crossing the beam shows almost no Doppler and passes as static.
- **Dynamic points are discarded**, not tracked. The system knows they move but does not estimate how.
- **Evaluation details.** Snail-Radar and HeRCULES are evaluated in the plane only, and some baseline numbers are taken from another paper. One sequence per sensor is used for the ablation.
- **Online calibration is not measured directly.** The paper shows that trajectories get better with it, but does not report how accurate the estimated extrinsic is (our observation).
- **Loop closure on radar is a black box here.** How ScanContext is used on sparse radar points, and how often it finds wrong loops, is not discussed.
- **Small inconsistencies in the paper.** The sign of the Doppler in Eq. 5 differs from Eqs. 7 and 11. "Without loop closure" on 113/3 is 3.378 m in the ablation table and 3.375 m (as Doppler-Odometry) in the main table. The text says Doppler-SLAM beats FAST-LIO2 on three named HeRCULES sequences; the table shows all five.

## Questions you might have

**Q. Why not get the ego velocity from the Doppler readings themselves, without an IMU?**
That is the least-squares method, and it works when most points are static. It fits one velocity to all points and calls the points on the fit static, so a large moving object can take over the fit, as the tram does in Figure 3. The IMU gives a reference that does not depend on what the scene contains. Doppler-SLAM still uses least squares, but only in the back-end and only on points the velocity filter has already accepted.

**Q. What if the IMU prediction itself is wrong?**
Then the filter rejects good points or keeps bad ones; the paper does not analyze this case. Two things limit the risk: the prediction only has to hold for one scan interval, and the biases and the extrinsic are part of the state, so they are corrected at every scan by the residuals. Our reading is that start-up is the fragile moment, because a poor initial extrinsic or bias makes the filter discard exactly the points that could correct it. How Υ is chosen to cover this is not stated.

**Q. Why is the Doppler residual multiplied by the scan interval σ?**
The paper only defines σ as "the time interval between this frame and the previous one". Our reading: a velocity error multiplied by a time is a distance, so the Doppler residual gets the same unit as the point-to-plane distance it is combined with. It also means the weight of the Doppler term depends on the scan rate, a side effect the paper does not discuss.

**Q. The moving points are removed by the filter. What is the Doppler residual still good for?**
It is not about moving objects. For a static point, the Doppler is a direct measurement of the sensor's own velocity along one ray. Hundreds of static points in different directions measure the full velocity vector in a single scan, independent of the map. In the ablation, removing this residual raises the radar error from 1.532 to 5.671 m.

**Q. Would this help my ordinary (time-of-flight) LiDAR?**
No. Every part of the method needs a measured Doppler per point. With an FMCW LiDAR the benefit over FAST-LIO2 is 2% to 36% in APE on HeRCULES. The big gains are on radar, where point matching alone is weak.

**Q. How can the extrinsic be calibrated without a calibration target?**
By comparing two descriptions of the same motion. The IMU says how the body moved; the Doppler readings of static points say how the sensor moved; the two only agree for the right rotation and lever arm between them (the lever-arm term of Eq. 6 is where the translation shows up, and it is only excited when the car turns). The paper adds loop closures as a global constraint. It reports improved trajectories with calibration on (4.140 → 1.532 m on 113/3) but no direct accuracy of the estimated extrinsic.

**Q. What do I need to run it?**
A 4D radar or FMCW LiDAR that outputs a Doppler value per point, an IMU that is time-synchronized with it, ROS1, and the released C++ code with GTSAM. A CPU is enough. You will need an initial guess of the sensor–IMU extrinsic and a value for Υ suited to your sensor's velocity noise; the paper gives neither a recipe nor a number for the latter.

## Practical lens

**Where it fits a parking stack.** A per-point "is it moving?" label that needs no trained detector and no multi-frame tracking is useful twice in a parking stack. For SLAM it gives a cleaner map. For the planner, the rejected points are not noise: they are moving obstacles with a measured radial velocity. Clustering them gives cheap moving-obstacle hypotheses that a sampling-based planner could handle with a velocity-aware cost before a tracker confirms them. The best radar number in the paper is also in the parking regime: a night parking lot, 0.717 m, better than every LiDAR method on that sequence. It is one 0.5 km sequence, so it should not be over-read.

**What would break on a real car.**

- **Parking speed.** At walking pace all Doppler values are small and close to the sensor's velocity resolution. Υ matters far more than at 50 km/h, and a car creeping out of a slot may be lost in the noise.
- **Tight turns.** Parking means large yaw rates at low speed, so the lever-arm term of Eq. 6 is a large share of the predicted Doppler. An error in the extrinsic translation then turns directly into wrong "dynamic" labels.
- **Multipath.** Concrete walls and pillars cause strong radar ghosts. The filter removes ghosts with an inconsistent Doppler; ghosts that happen to look static survive.
- **Crossing motion.** A pedestrian stepping out between parked cars moves mostly across the beam: the blind spot of Part 1.
- **Sensors.** A typical AVM-based SLAM stack has no Doppler sensor. Using this method means adding a 4D radar, which is a hardware decision, not a software patch.

**What you could try in a week.** The code and the IMADAR dataset are public. Run Doppler-SLAM on HeRCULES Parking Lot 3 Night and on one Snail-Radar sequence, then sweep Υ and count how many points on moving vehicles survive when the ego speed is low. Also plot predicted against measured Doppler for one busy scan, the plot Figure 3 lacks. That tells you whether the idea holds at parking speed before anyone thinks about hardware.

**Paper opportunity.** Fuse the Doppler ego velocity with **wheel odometry** for low-speed garage SLAM. The two velocity sources fail differently (wheels slip, radar sees ghosts), and at low speed the wheel signal could supply the reference that a noisy IMU prediction cannot. Passing the rejected dynamic clusters to the planner as moving obstacles would connect robust SLAM and motion planning in one system.

## Key terms

- **Doppler velocity**: the radial speed of a point relative to the sensor, measured directly by 4D radar and FMCW LiDAR.
- **4D radar**: an automotive radar that returns range, azimuth, elevation and Doppler for each point.
- **FMCW LiDAR**: a frequency-modulated continuous-wave LiDAR that measures Doppler per point, unlike a time-of-flight LiDAR.
- **Velocity filter**: keeps a point only if its measured Doppler matches the Doppler predicted from the IMU-based ego velocity.
- **Doppler residual**: the predicted-minus-measured Doppler of a point, used as a cost in scan matching.
- **Lever-arm term**: the extra velocity a sensor has because it is mounted away from the IMU and the vehicle is rotating.
- **Ghost point**: a false radar point created by multipath reflection.
- **Online extrinsic calibration**: estimating the sensor-to-IMU transform while driving; here it is refined at loop closures.
