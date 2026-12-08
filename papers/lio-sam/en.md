> **TL;DR** LIO-SAM puts LiDAR odometry, IMU preintegration, GPS and loop closures into one factor graph and optimizes it incrementally with iSAM2. Each new keyframe is matched only against a small window of recent keyframes, which keeps the system real-time on a laptop CPU. On a 1.4 km campus walk the error on returning to the start is 0.12 m, against 9.44 m without GPS and loop closure and 192 m for LOAM.

> **Why it is a classic:** It made the factor graph the default architecture for open-source LiDAR-inertial SLAM, and its ROS code became one of the most used starting points. "New sensor = new factor" is how people now think about LiDAR fusion.

| At a glance | |
|---|---|
| **Task** | Real-time LiDAR-inertial SLAM that can also take in GPS and loop closures without redesigning the estimator |
| **Input → output** | 3D LiDAR scans + IMU (+ optional GPS) → the robot trajectory (pose, velocity, IMU bias at every keyframe) and a point-cloud map |
| **Core idea** | One factor graph over keyframes; LiDAR enters as a relative pose from scan matching against only the last 25 keyframes, so cost does not grow with the map |
| **Tested on** | Five own datasets with a VLP-16: handheld (0 m, 801 m, 1,437 m), a ground robot (2,898 m) and a boat (19,065 m), on a laptop CPU |
| **Headline result** | End-to-end error 0.12 m (Campus), 0.04 m (Park), 0.17 m (Amsterdam); LOAM: 192 m, 122 m, fail. 42–101 ms per scan |
| **Code** | Open source: github.com/TixiaoShan/LIO-SAM |

## Why this paper

A car that maps a parking garage carries a LiDAR, an IMU, wheel encoders and cameras, and outdoors it also has GNSS. Each sensor is good at something and bad at something else. The practical question is how to wire them together so that each one corrects the others, and so that adding a sensor next year does not mean rewriting the estimator.

Before LIO-SAM the popular LiDAR system was LOAM. It is accurate locally, but it stores everything in one global voxel map. Closing a loop or adding GPS is hard in that design, its optimization slows down as the map gets dense, and it drifts on long runs.

LIO-SAM rebuilds the LiDAR pipeline on top of a **factor graph**. If you want to understand how modern LiDAR-inertial SLAM systems are put together, this is the paper to read first.

![Figure 2. The three platforms used for the datasets: (a) a handheld device with a Velodyne VLP-16, (b) a Clearpath Jackal ground robot, (c) an electric boat. The same system runs on all three. (From the paper.)](fig6.jpg)

Figure 2 shows why the authors care about robustness: the same sensor box is waved around by hand, shaken on a robot without suspension, and carried under bridges on a boat.

## Before you read

- **LOAM-style scan matching.** From each scan, pick **edge** points (sharp corners) and **planar** points (flat surfaces) by a roughness score. An edge point is matched to a line in the map, a planar point to a plane, and an optimizer finds the pose that makes these distances small. This is far cheaper than using every point.
- **IMU and bias.** An IMU measures angular velocity and acceleration hundreds of times per second. Integrating them gives motion, but each reading contains a slowly changing offset called **bias**. An uncorrected bias makes the integrated position run away within seconds: an accelerometer offset of only 0.05 m/s² becomes ½ · 0.05 · 10² = 2.5 m of position error after 10 s.
- **IMU preintegration.** A way to compress all IMU readings between two moments into one relative motion (ΔR, Δv, Δp). The optimizer then handles one constraint, not hundreds of samples.
- **Factor graph.** A picture of an estimation problem. **Nodes** are the unknowns, here the robot state at chosen moments. **Factors** are measurements that tie nodes together or pin one down. Solving the graph means finding the states that agree best with all factors. The paper calls this a maximum a posteriori (MAP) problem; under Gaussian noise it is a nonlinear least-squares problem.
- **Smoothing vs. filtering.** A filter (such as a Kalman filter) keeps only the current state and can never revise the past. A smoother keeps the whole trajectory in the problem, so a measurement that arrives now, such as a loop closure, can correct poses from ten minutes ago. "SAM" in the title stands for smoothing and mapping.
- **Loop closure and drift.** Odometry adds up small errors, so the estimate slowly drifts. When the robot recognizes a place it has visited before, it can add a constraint between "now" and "then", and the whole trajectory is pulled back into shape.

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| LiDAR only | Match consecutive scans | A scan takes 0.1 s, so sensor motion skews the cloud. Matching skewed clouds causes large drift. |
| Loosely coupled (LOAM, LeGO-LOAM) | The IMU deskews the scan and gives an initial guess | The IMU is not in the optimization, so LiDAR never corrects its bias. One global voxel map makes loop closure and GPS hard to add. |
| Loosely coupled with an EKF | A filter fuses LiDAR, IMU and optionally GPS | Still loosely coupled. The paper's view is that tight coupling is usually more accurate. |
| Tightly coupled filter (R-LINS) | An error-state Kalman filter corrects the state recursively | No other sensors, so it drifts on long runs. |
| Tightly coupled, all data (LIOM) | Jointly optimizes all LiDAR and IMU measurements | Too slow: about 0.6× real time in the authors' tests. |

Two terms in this table need a definition. **Loosely coupled** means each sensor produces its own estimate and the results are merged afterwards. **Tightly coupled** means the sensors sit in one optimization, so that, for example, LiDAR can tell the IMU what its bias is.

The paper wants three things at once: tight coupling, real-time speed, and an easy way to add absolute measurements and loop closures.

## Key idea

Treat the whole problem as one graph, and keep that graph small.

- Each **node** is a robot state x = (rotation R, position p, velocity v, IMU bias b) at a keyframe.
- Each **factor** is a constraint from one sensor. A new sensor only means a new type of factor.
- To stay fast, LiDAR does not enter as raw points. Scan matching runs first against a small local map, and only its result, one relative pose, enters the graph.

**An analogy.** Think of the states as beads and the factors as springs. An IMU spring and a LiDAR spring connect each bead to the next. A GPS spring ties a bead to a fixed nail on the wall. A loop-closure spring connects a bead to one from much earlier. Stiff springs are measurements you trust, soft ones are measurements you doubt. Let go, and the necklace settles into the shape that stretches all springs the least. That shape is the estimated trajectory.

![Figure 1. The factor graph. Circles x are robot states at keyframes. Orange arcs are IMU preintegration factors, built from the many IMU measurements (orange ticks at the top). Green lines are LiDAR odometry factors. The yellow GPS factor pins x3 to an absolute position. The black loop-closure factor links x(i+1) back to x3. Dashed boxes are the sub-keyframes each new keyframe is matched to. (From the paper.)](fig1.jpg)

Read Figure 1 from the bottom up. The bottom row is the stream of LiDAR frames: solid diamonds are the ones kept as keyframes, the faded ones in between are discarded. Each keyframe points up to its state node x. Between two neighbouring nodes there are always exactly two factors, one orange (IMU) and one green (LiDAR). The dashed boxes show what each keyframe was matched against: for F_(i+1), the window F_(i−n) … F_i. GPS and loop closures are occasional extras.

| | LOAM | LIO-SAM |
|---|---|---|
| IMU | Deskew and initial guess only | A factor in the graph; bias is estimated |
| Map used for matching | One global voxel map | The last 25 keyframes |
| Past poses | Fixed once computed | Re-optimized whenever a factor arrives |
| GPS, loop closure | Hard to add | One more factor each |

## How it works

```flow
1. Integrate the IMU | Raw IMU readings between scans give a motion prediction; it deskews the scan and is the initial guess.
2. Extract features | Edge and planar points are picked from the scan by roughness.
3. Keyframe or not | Keep the scan only if the pose changed by more than 1 m or 10°; otherwise discard it.
4. Match to sub-keyframes | Register the keyframe to a local map of the last 25 keyframes; the result is a LiDAR odometry factor.
5. Add the other factors | IMU preintegration always; GPS when the estimate is uncertain; loop closure when an old state is within 15 m.
6. Optimize with iSAM2 | Update all states and the IMU bias; the new bias goes back to step 1.
```

The unknown at every keyframe is the state

```
x = [ R, p, v, b ]
```

R is the orientation (a rotation matrix), p the position, v the velocity, b the IMU bias (one for the gyroscope, one for the accelerometer). The pose is T = [R | p]. The robot body frame B is assumed to coincide with the IMU frame; W is the world frame.

### Step 1: Integrate the IMU

**In:** raw gyroscope and accelerometer readings, and the current bias estimate. **Out:** a motion prediction (used three ways) and one preintegration factor per pair of keyframes.

**The sensor model.**

```
ω̂ = ω + b_ω + n_ω
â = R_BW · (a − g) + b_a + n_a
```

In words: the gyroscope reading ω̂ is the true angular velocity plus a slowly varying bias plus white noise. The accelerometer reading â is the true acceleration minus gravity g, rotated from the world into the body frame by R_BW, plus bias and noise. Gravity is inside the reading, which is why orientation errors immediately become position errors: tilt the estimate by 1° and about 0.17 m/s² of gravity leaks into the horizontal axes (9.81 · sin 1°, our arithmetic).

**Integration.** Over a short time Δt, with angular velocity and acceleration assumed constant:

```
v ← v + g·Δt + R·(â − b_a)·Δt
p ← p + v·Δt + ½·g·Δt² + ½·R·(â − b_a)·Δt²
R ← R · exp( (ω̂ − b_ω)·Δt )
```

In words: remove the bias, rotate the acceleration into the world frame, add gravity back, and integrate once for velocity and twice for position. The orientation is advanced by the bias-corrected rotation rate. (The noise terms of the paper's equations are left out here; they are unknown and enter as uncertainty.)

**Preintegration.** Between keyframes i and j there are hundreds of IMU samples. They are summarised as one relative motion, written in the frame of keyframe i:

```
ΔR_ij = R_iᵀ · R_j
Δv_ij = R_iᵀ · ( v_j − v_i − g·Δt_ij )
Δp_ij = R_iᵀ · ( p_j − p_i − v_i·Δt_ij − ½·g·Δt_ij² )
```

In words: ΔR is how much the body turned. Δv is the velocity change with the effect of gravity taken out. Δp is the position change with both the "coasting" term v_i·Δt and the gravity term taken out. What is left depends only on the IMU readings between i and j, not on where the robot was or how it was oriented at i. So it can be computed once and reused while the optimizer keeps changing x_i. The paper takes the method from Forster et al. and refers to that work for the derivation.

**Three uses of the same block.**

- It is a **factor** between x_i and x_j: the states must be consistent with (ΔR, Δv, Δp).
- It **deskews** the LiDAR scan. The paper assumes "a nonlinear motion model", estimating the sensor motion during the 0.1 s sweep from raw IMU measurements.
- It gives the **initial guess** T̃_(i+1) for scan matching.

### Step 2: Extract features

**In:** one deskewed scan. **Out:** a LiDAR frame F = {F_e, F_p}: a set of edge points and a set of planar points, in the body frame.

Each point gets a **roughness** value computed over a small neighbourhood. Points with a large value are edges, points with a small value are planar. The paper gives no formula; it points to LOAM, and to LeGO-LOAM for the range-image version. The idea, in LOAM's terms: compare a point with its neighbours along the same scan ring. On a flat wall the neighbours on the left and right balance out around the point. At a corner they do not.

Why features and not all points: matching a selected subset is much cheaper than matching the whole cloud. The paper chooses LOAM's feature matching explicitly "due to its computational efficiency and robustness".

### Step 3: Keyframe or not

**In:** the new frame and the predicted pose. **Out:** a decision.

A frame becomes a keyframe F_(i+1), with a new state node x_(i+1), only when the pose has changed by more than **1 m or 10°** compared with the previous state x_i. The frames in between are discarded.

Why: "using every lidar frame for computing and adding factors to the graph is computationally intractable". Keyframes keep the graph sparse and the map from becoming needlessly dense. The idea is borrowed from visual SLAM. On the Park dataset 24,691 scans produce 4,573 nodes, so roughly one scan in five is kept (our arithmetic).

### Step 4: Match to sub-keyframes

**In:** the new keyframe F_(i+1), the last n keyframes with their poses, and the IMU prediction. **Out:** the pose T_(i+1) and the relative pose ΔT between x_i and x_(i+1).

**4a. Build the local map.** The n = 25 most recent keyframes, the **sub-keyframes** {F_(i−n), …, F_i}, are transformed into the world frame with their current poses {T_(i−n), …, T_i} and merged into a voxel map M_i. There are two of them: M_e for edge points, downsampled to 0.2 m, and M_p for planar points, downsampled to 0.4 m. Downsampling removes duplicate features that fall into the same voxel.

This is the main reason for the speed. The new keyframe is matched to this window, not to a global map, so the cost of matching does not grow with the size of the explored area. The paper's phrase is that old scans are "marginalized" for pose optimization.

**4b. Find correspondences.** The new keyframe is moved into the world frame with the IMU prediction T̃_(i+1). Each edge point then finds a line in M_e (two map points u, v), and each planar point a plane patch in M_p (three map points u, v, w). The search procedure is LOAM's and is not repeated in the paper.

**4c. Minimise the distances.**

```
edge:    d_e = ‖ (p_k − p_u) × (p_k − p_v) ‖ / ‖ p_u − p_v ‖

planar:  d_p = | (p_k − p_u) · n | / ‖n‖ ,     n = (p_u − p_v) × (p_u − p_w)

minimise over T_(i+1):   Σ d_e  +  Σ d_p        (Gauss-Newton)
```

In words: d_e is the distance from the point p_k to the line through p_u and p_v. The cross product gives the area of the parallelogram spanned by the two vectors, and dividing by the base length gives the height. d_p is the distance from p_k to the plane through u, v, w: n is the plane normal, and the dot product measures how far p_k sticks out along it.

A check with numbers. Line along the x-axis through p_u = (−1, 0, 0) and p_v = (1, 0, 0), point p_k = (0, 0.1, 0). The cross product is (0, 0, 0.2), its length 0.2, the base 2, so d_e = 0.1 m: the point is 10 cm off the line, as expected.

**4d. Make the factor.**

```
ΔT_(i,i+1) = T_i⁻¹ · T_(i+1)
```

In words: the motion from keyframe i to keyframe i+1, seen from keyframe i. This single relative pose is the LiDAR odometry factor. (The paper prints T_iᵀ; for a rigid transform this is to be read as the inverse.)

The paper mentions an alternative: build the local map directly in the frame of x_i, so that matching returns ΔT directly. It keeps the world-frame version because the transformed features can be reused several times.

### Step 5: Add the other factors

**IMU preintegration factor.** Always, between x_i and x_(i+1) (Step 1).

**GPS factor.** GPS readings are converted to a local Cartesian frame. When a node is added, a GPS factor is attached to it; if GPS is not hardware-synchronized with the LiDAR, the readings are linearly interpolated to the timestamp of the frame. A GPS factor is added **only when the estimated position covariance is larger than the received GPS position covariance**. The reason given: LiDAR-inertial drift grows very slowly, so adding GPS all the time is unnecessary. In plain words: GPS is consulted only when the graph is less sure of its position than the GPS is.

**Loop-closure factor.** The detector is deliberately naive, and the paper calls it that.

1. When a new state x_(i+1) is added, search the graph for earlier states within **15 m** in Euclidean distance.
2. For a candidate, such as x3 in Figure 1, collect the sub-keyframes around it, {F_(3−m), …, F_3, …, F_(3+m)} with m = 12, so 25 keyframes.
3. Scan-match F_(i+1) to them (both transformed into the world frame first).
4. Add the resulting relative pose ΔT_(3,i+1) as a factor.

The paper notes that a place-recognition descriptor, for example Scan Context, can replace the distance search.

Loop closures matter even with GPS. GPS height is very inaccurate, and without loop closures the altitude error approached 100 m in the authors' tests.

Other absolute sensors, such as a compass or an altimeter, would enter the same way. The paper mentions them but does not test them.

### Step 6: Optimize with iSAM2

**In:** the graph with its new node and factors. **Out:** updated values for all states, including the IMU bias.

The graph is optimized every time a node is inserted. iSAM2 is an incremental solver: it re-solves only the part of the graph that a new measurement affects. A new odometry link touches a few recent states. A loop closure touches everything between its two ends.

**Where the tight coupling happens.** The bias b is a variable in the graph. When the LiDAR factor and the IMU factor between two nodes disagree, the optimizer can explain part of the difference by changing b. The corrected bias then goes back to Step 1, where it improves the next prediction and the next deskewing. So LiDAR calibrates the IMU continuously, and the IMU in turn gives LiDAR a better starting point.

**All settings in one place.**

| Setting | Value |
|---|---|
| Keyframe threshold | 1 m or 10° |
| Sub-keyframe window n | 25 keyframes |
| Local map voxel size | 0.2 m (edge), 0.4 m (planar) |
| Loop search radius | 15 m |
| Loop window m | 12 (so 2m + 1 = 25 keyframes) |
| Sensors | Velodyne VLP-16 (10 Hz), MicroStrain 3DM-GX5-25 IMU, Reach M GPS |
| Computer | Laptop, Intel i7-10710U, CPU only, no parallel computing, ROS |

## Worked example

**Part 1. One link: how LiDAR corrects the IMU.** Toy numbers for illustration, not from the paper. Two keyframes are 1 s apart. The IMU factor says the car moved 1.05 m forward. The LiDAR factor says 1.00 m. The LiDAR spring is the stiffer one. The optimizer has two ways to make both happy: stretch the IMU spring, or change the bias. An accelerometer bias of 0.1 m/s² along the driving direction explains exactly ½ · 0.1 · 1² = 0.05 m. If the same 5 cm surplus shows up link after link, moving the bias is by far the cheapest explanation, and that is where the optimizer puts it. From then on the IMU prediction is 5 cm better per second.

**Part 2. A loop around the block, as springs.** Toy numbers for illustration, not from the paper. A car drives a 400 m loop around a building and returns to the start. With a keyframe every 1 m the graph has about 400 nodes.

| Moment | What enters the graph | Effect |
|---|---|---|
| Every keyframe | 1 IMU factor and 1 LiDAR odometry factor to the previous node | The chain grows. Each link has a tiny error. |
| After 400 m | Nothing yet | The small errors have added up to 2 m (0.5% drift). The estimate says the car is 2 m from the start, although it is on the start. |
| Loop detected | 1 loop-closure factor: "node 400 is 0.1 m from node 0" | One spring pulls the two ends together. |
| iSAM2 update | No new measurement | The 2 m is spread over 400 links, about 5 mm each. No single link is stretched much, and the map closes. |

The loop closure does not prove that any single odometry link was wrong. It lets the optimizer distribute the error where it costs least. That is also why a **wrong** loop closure is so dangerous: one false spring bends the whole chain.

Note also what happened in the third row: the detector found node 0 only because the estimate was 2 m away from it, well inside the 15 m search radius. Had the drift been 20 m, the search would have found nothing.

**Part 3. The Campus dataset from the paper.** A person walks 1,437 m around the MIT campus with the handheld device and returns to the start. Buildings and trees block GPS most of the time. The paper runs its system with factors switched off one by one.

![Figure 5(a). Campus trajectories, start and end at the red dot, walked clockwise. LOAM (red) drifts far away. LIO-odom (pink) drifts slowly. LIO-GPS (black) is corrected only on the green stretches where GPS exists. Inset: at the end only LIO-SAM (cyan) arrives exactly at the red dot. (From the paper.)](fig2.jpg)

| Variant | Factors in the graph | Error at the end |
|---|---|---|
| LOAM | (not a factor graph) | 192.43 m |
| LIO-odom | IMU + LiDAR | 9.44 m |
| LIO-GPS | IMU + LiDAR + GPS | 6.87 m |
| LIO-SAM | IMU + LiDAR + GPS + loop closure | 0.12 m |

Read it from top to bottom. Moving from LOAM to the tightly coupled graph brings the error from 192 m to 9 m, which is 0.66% of the path (our arithmetic). GPS helps only a little, because it is missing in the last part of the walk, so the drift collected there is never corrected. The loop-closure factor at the very end removes it.

Now look at the inset of Figure 5(a), which zooms into the last 20 m. The walk comes in from the left and should end at the red dot at (0, 0). The cyan line (LIO-SAM) curves into the dot. The black line (LIO-GPS) stops about 7 m before the dot and the pink line (LIO-odom) about 9 m before it (read off the plot). Those gaps are the 6.87 m and 9.44 m of the table. In the large plot, the pink and cyan curves separate visibly at the lower right corner, which is where the paper says LIO-odom starts to drift.

![Figure 5(b). The LIO-SAM map of the campus (coloured points) laid over satellite imagery. The dense red bands follow the streets that were walked; the point cloud follows the outlines of the buildings all the way around the block. The paper calls the map "well-aligned" with the imagery. (From the paper.)](fig7.jpg)

Figure 5(b) is the check that the closed trajectory is not just closed but right: after the loop closure the walls of the map sit on the walls of the satellite image on all four sides.

## Results

**Setup.** Velodyne VLP-16, MicroStrain 3DM-GX5-25 IMU, Reach M GPS. Everything runs on a laptop (Intel i7-10710U), CPU only. Baselines are LOAM and LIOM. LOAM and LIO-SAM must run in real time, so a scan is dropped if processing takes longer than 100 ms (the LiDAR spins at 10 Hz). LIOM gets unlimited time.

| Dataset | Platform | Length | What makes it hard |
|---|---|---|---|
| Rotation | Handheld | 0 m | Aggressive rotation while standing still |
| Walking | Handheld | 801 m | Fast walking (up to 1.8 m/s) with rotation |
| Campus | Handheld | 1,437 m | GPS rarely available |
| Park | Jackal robot | 2,898 m | 40 min on a forest trail, vibration |
| Amsterdam | Boat | 19,065 m | 3 hours, bridges, no ground plane |

| Dataset | Scans | Elevation change | Max rotation speed |
|---|---|---|---|
| Rotation | 582 | 0 m | 213.9 °/s |
| Walking | 6,502 | 0.3 m | 133.7 °/s |
| Campus | 9,865 | 1.0 m | 124.8 °/s |
| Park | 24,691 | 19.0 m | 217.4 °/s |
| Amsterdam | 107,656 | 0 m | 17.2 °/s |

The second table copies the paper's Table I. The running text assigns the two top speeds the opposite way round: 133.7 °/s to Rotation and 213.9 °/s to Walking.

**Metrics.** The main one is the **end-to-end translation error**: every route returns to its start, and the number is the gap between the first and the last estimated position. It needs no ground truth, but it measures only one point of the trajectory. For Park the paper also reports the **RMSE against GPS**: the root mean square horizontal distance between the estimate and the full GPS track.

![Figure 3. The Rotation test. (a) The scene. (b) LOAM's map is smeared. (c) LIO-SAM's map keeps the columns and the diagonal braces sharp. LIOM could not initialize on this data. (From the paper.)](fig4.jpg)

![Figure 4. The Walking test, seen from above. (a) Satellite image. (b) LOAM: the map bends and tears where the rotation was aggressive. (c) LIOM: better, but walls are blurred. (d) LIO-SAM: straight corridors that fit the satellite image, without GPS. (From the paper.)](fig3.jpg)

Rotation and Walking use only IMU and LiDAR factors, so Figures 3 and 4 show what the tightly coupled front end does on its own. In Figure 3, compare the diagonal braces in (b) and (c): fast rotation is exactly where a good deskew and a good initial guess decide whether a scan lands on the map or next to it.

**End-to-end translation error** in metres:

| Method | Campus | Park | Amsterdam |
|---|---|---|---|
| LOAM | 192.43 | 121.74 | fail |
| LIOM | fail | 34.60 | fail |
| LIO-odom | 9.44 | 36.36 | fail |
| LIO-GPS | 6.87 | 2.93 | 1.21 |
| **LIO-SAM** | **0.12** | **0.04** | **0.17** |

**RMSE against GPS on Park**, horizontal only, in metres:

| Method | RMSE [m] |
|---|---|
| LOAM | 47.31 |
| LIOM | 28.96 |
| LIO-odom | 23.96 |
| LIO-GPS | 1.09 |
| **LIO-SAM** | **0.96** |

![Figure 6(a). Park trajectories, start and end at the red dot, driven clockwise. GPS is used only on the green stretches. LOAM (red), LIOM (blue) and LIO-odom (pink) peel away from the others, most visibly at the far left and along the top. LIO-GPS (black) is hidden under LIO-SAM (cyan): in the horizontal plane they coincide. (From the paper.)](fig5.jpg)

![Figure 6(b). The LIO-SAM map of the park over satellite imagery. The trail loops through forest and past sports fields. The colour of the points changes smoothly along the route, from red on the right to blue on the left. (From the paper.)](fig8.jpg)

In Figure 6(a) the three methods without absolute correction share the same shape but slowly rotate and stretch away from the cyan curve; at the far left they are tens of metres apart (read off the plot). The black LIO-GPS line cannot be seen because it lies under LIO-SAM, and yet the table gives LIO-GPS 2.93 m at the end. The difference is in the direction the plot does not show: height. In Figure 6(b) the smooth colour change along the route is, in our reading, that height: the paper does not state the colour coding, but this route has 19 m of elevation change.

![Figure 7. The LIO-SAM map of the Amsterdam canals over satellite imagery: 19 km in 3 hours. The mapped canals (coloured bands) stay on the water along the concentric canal rings and meet again where the route crosses itself. (From the paper.)](fig9.jpg)

**Run time** to process one scan in ms. In brackets after LIO-SAM: the stress test, the fastest playback speed at which it still gives similar results without failing.

| Dataset | LOAM | LIOM | LIO-SAM (stress test) |
|---|---|---|---|
| Rotation | 83.6 | fail | 41.9 (13×) |
| Walking | 253.6 | 339.8 | 58.4 (13×) |
| Campus | 244.9 | fail | 97.8 (10×) |
| Park | 266.4 | 245.2 | 100.5 (9×) |
| Amsterdam | fail | fail | 79.3 (11×) |

How to read these numbers:

- **The odometry alone is not the big win.** On Park, LIO-odom (36.36 m, 1.25% of the path by our arithmetic) and LIOM (34.60 m) end about equally far off. LIO-SAM's advantage over LIOM is speed and robustness: LIOM ran at 0.56 to 0.67× real time and failed to initialize on Rotation and Campus, because it uses the initialization pipeline of a visual-inertial system.
- **GPS fixes the horizontal drift, loop closure fixes the height.** On Park, LIO-GPS and LIO-SAM coincide in the horizontal plane (RMSE 1.09 vs 0.96 m), yet LIO-GPS ends 2.93 m off because of altitude drift. The same happens in Amsterdam (1.21 vs 0.17 m).
- **The GPS RMSE is not independent.** On Park, GPS is both the reference and, on the green stretches, an input. The authors note that giving the system all GPS readings would cut the error by at least another order of magnitude; they hold it back on purpose to mimic GPS-denied stretches.
- **Amsterdam shows degeneracy.** Under bridges there are few features, "similar to moving through a long, featureless corridor", there is no ground plane so planar features are scarce, and direct sunlight in the field of view (about 20% of the time) caused false detections. GPS was intermittent. Every variant without GPS failed.
- **Speed comes from the small map.** The run time depends on the density of the feature map, not on the size of the graph. Park has 4,573 nodes and 9,365 factors and needs 100.5 ms. Amsterdam has 23,304 nodes and 49,617 factors and needs 79.3 ms, because vegetation gives many more features than canal walls.
- **Two factors per node.** In both graphs there are almost exactly twice as many factors as nodes: the IMU and LiDAR pair. GPS and loop-closure factors are a small remainder, a few hundred on Park and about three thousand in Amsterdam (our arithmetic from the node and factor counts).
- **LOAM is not real-time here.** Its 250 ms per scan is far above the 100 ms budget, so under the real-time rule it drops scans. LIO-SAM at 97.8 and 100.5 ms sits right at the budget on Campus and Park.
- **The stress test.** LIO-SAM still works when the recorded data is played back 9 to 13 times faster. With about 100 ms per processed scan this only adds up if most scans never reach the mapping step; our reading is that the timing refers to keyframes, and the scans in between are discarded cheaply.

## Limitations

- **The headline metric flatters loop closure.** The end-to-end error is measured exactly where the loop closes. 0.04 m does not mean 4 cm accuracy along the whole route.
- **No public benchmark and weak ground truth.** All five datasets are the authors' own. The only reference is GPS, and only for Park, where GPS also feeds the system in part.
- **LiDAR enters as one relative pose.** Scan matching is finished before the graph sees anything. The graph cannot down-weight single bad points, and a wrong match becomes a confident wrong factor. The paper does not say how the factor's covariance is set.
- **Naive loop closure.** A 15 m Euclidean search trusts the current estimate. With large drift it finds nothing. In repetitive places it can accept a wrong match. The paper describes no check on the quality of the loop match and no outlier rejection for loop factors.
- **Degeneracy is not detected.** It is only survived when GPS is there, as in Amsterdam.
- **Hand-set thresholds and features.** Keyframe distance, window size and voxel sizes are fixed by hand, and the LOAM-style roughness features were designed around spinning LiDARs (our note).
- **No ablation of the design choices.** The paper does not vary the window size n or the keyframe thresholds, and it does not show the estimated bias.
- **Details live in other papers and in the code.** Feature extraction, correspondence search, preintegration and the noise models are referenced, not described. The paper alone is not enough to reimplement the system; the open-source code is.

## Questions you might have

**Q. LiDAR enters the graph only as a relative pose. Is that really "tightly coupled"?**
It is tight in one specific sense: IMU bias, velocity and pose are estimated in the same optimization as the LiDAR constraints, so LiDAR corrects the IMU and the IMU feeds LiDAR. It is not tight at the level of single points, as LIOM is, which optimizes all LiDAR and IMU measurements jointly. That deeper coupling is exactly what made LIOM run at about 0.6× real time. LIO-SAM trades it for speed.

**Q. Why match against only 25 keyframes instead of the whole map?**
Cost. The time for scan matching depends on how many map features are searched, and a fixed window keeps that number bounded no matter how far the robot has travelled. There is a second benefit, which is our reading: the local map is rebuilt from keyframes and their *current* poses every time, so after a loop closure moves old poses, the map used for matching is automatically consistent with the corrected trajectory. A single baked-in global map, as in LOAM, cannot be corrected that way.

**Q. Why not add GPS whenever it is available?**
The paper's answer is that LiDAR-inertial drift grows very slowly, so constant GPS is unnecessary. A GPS factor is added only when the graph's own position uncertainty has grown beyond the GPS uncertainty. In the experiments GPS was in addition restricted to open areas on purpose.

**Q. What happens with no GPS at all, as in a building?**
Then the system is LIO-odom plus loop closures. The paper's numbers for LIO-odom are 9.44 m over 1,437 m and 36.36 m over 2,898 m, so drift of roughly 0.7–1.3% of the path (our arithmetic) until a loop closes. Everything then depends on the loop closures being found and being correct, and the 15 m distance search is the weakest part of the system.

**Q. How is the scan matching different from LOAM's?**
The matching itself is the same: edge-to-line and plane-to-patch distances minimised with Gauss-Newton. What changed is everything around it: what the scan is matched to (a sliding window of keyframes), where the initial guess and the deskewing come from (IMU preintegration with an estimated bias), and what happens to the result (it becomes one factor among several).

**Q. How does the system know a loop closure is right?**
The paper does not say. A candidate is any earlier state within 15 m, the keyframe is scan-matched to 25 keyframes around it, and the result is added as a factor. No acceptance test is described. Treat loop-closure verification as something you have to add yourself.

**Q. What would I need to run it?**
A spinning 3D LiDAR, an IMU rigidly mounted to it with known extrinsics (the paper assumes the IMU frame is the body frame), and optionally GPS. The code is on GitHub and runs under ROS on a laptop CPU. The paper tests only a 16-beam Velodyne.

## Practical lens

**Where it fits a parking stack.** This is the plug board. A LiDAR-inertial SLAM for a parking car would look like Figure 1 with two changes: the GPS factor is used only outdoors, and new factors come from the sensors the car already has. A wheel-odometry factor between keyframes, with the nonholonomic "no sideways slip" constraint, fits in directly. So does an AVM factor from parking-line registration. Weighted GICP SLAM for AVM (Sensors 2023) could become exactly such a factor.

**What would break on a real car.**

- **No GPS indoors.** In a garage the only global correction left is loop closure. Everything rides on the loop closures being right.
- **False loop closures.** Rows of identical pillars and slots are where a 15 m Euclidean search proposes wrong matches. In a multi-level garage the floor above is well within 15 m. One wrong loop factor can fold the map, and nothing in LIO-SAM rejects it.
- **Degenerate aisles.** Amsterdam's bridges are a garage's aisles. The LiDAR factor will report a confident pose along a direction it cannot see. Wheel odometry is the natural substitute for the missing GPS there.
- **Sparse keyframes at parking speed.** With a 1 m or 10° threshold, a careful reverse maneuver produces only a few nodes. The thresholds need retuning for the last metres.
- **Ramps.** The IMU earns its place here, since wheel odometry alone has no pitch.

**What you could try in a week.** Run the open-source LIO-SAM on a garage loop with two floors joined by a ramp. Log every loop-closure candidate and its matching score. Count how many accepted loops are wrong (floor mix-ups, shifts by one aisle). Then add a wheel-odometry factor and compare the drift before any loop closure.

**Paper opportunity.** Loop-closure verification for garages. Accept a loop only if LiDAR geometry and AVM evidence (the parking-line pattern, painted slot numbers) agree, and wrap loop factors in a robust kernel. "Robust loop closure in repetitive, multi-level, GNSS-denied garages" is a concrete gap that can be tested on a real car.

**What a 2026 reader should take from it.** Three things. The factor graph is the plug board of robust SLAM, and once you have it, robustness becomes a question of which factors you trust and when. Keeping the matching local, with keyframes and a sliding window, is what makes the graph affordable. And the weak points of this paper, pose-level LiDAR factors, naive loop closure and undetected degeneracy, are a fair map of what later work set out to fix.

## Key terms

- **Factor graph**: unknown states (nodes) connected by sensor constraints (factors); optimizing it gives the most likely states.
- **IMU preintegration**: summarizing the IMU samples between two keyframes into one relative-motion constraint.
- **IMU bias**: a slowly changing offset in gyroscope and accelerometer readings, estimated here as part of the state.
- **iSAM2**: an incremental solver that updates only the part of the graph a new measurement affects.
- **Keyframe / sub-keyframes**: a scan kept as a graph node / the recent window of keyframes used as the local map.
- **Tightly / loosely coupled**: sensors optimized jointly, so they correct each other / fused after separate estimation.
- **Loop closure**: a constraint between the current state and a much earlier one at the same place; it removes accumulated drift.
- **End-to-end error**: the gap between the first and last estimated positions on a route that returns to its start.
