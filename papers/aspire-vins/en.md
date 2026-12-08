> **TL;DR** ASPIRE-VINS is a camera + IMU odometry backend that stores the trajectory as a smooth curve in time (a B-spline) instead of a list of keyframe poses. It puts the curve's knots close together where the motion changes fast (every 0.03 s) and far apart where it is calm (up to 0.25 s), adds a bounded fine-detail layer on top, and scores each visual observation by how far the 3D point lies from the camera ray, in metres, instead of by pixel error. On nine indoor benchmark sequences the mean ATE RMSE is 0.212 m against 0.224 m for OKVIS-CT, and on six harder handheld and Hilti-Oxford sequences it is 0.454 m against 0.650 m, at 56 ms per frame on a small CPU (slower than its 30 Hz camera).

| At a glance | |
|---|---|
| **Task** | Visual-inertial odometry: estimate the 6-DoF trajectory from a camera and an IMU, under fast motion and poor visual conditions |
| **Input → output** | 30 Hz camera feature tracks + 400 Hz IMU samples → a continuous-time SE(3) trajectory, velocity, IMU biases and 3D landmarks |
| **Core idea** | A B-spline trajectory whose knots follow the motion intensity (AKP), with bounded multi-resolution refinement (MRS) and a 3D point-to-ray visual residual (3D-MSR) |
| **Tested on** | VIO benchmark dataset (9 sequences in a 3.15 × 3.60 × 2.50 m room), 2 custom handheld sequences, 4 Hilti-Oxford sequences |
| **Headline result** | Mean ATE RMSE 0.212 m vs 0.224 m for OKVIS-CT on the benchmark (5.36% lower); 0.454 m vs 0.650 m on the six harder sequences |
| **Code** | Not stated; the paper gives no link |

## Why this paper

Think of a car in a parking garage. It rolls down a straight aisle at constant speed for ten seconds, brakes, goes over a speed bump, and then creeps into a slot. For most of that time almost nothing happens, and then for half a second a lot happens. An estimator that stores one pose per camera frame spends the same effort on the boring ten seconds as on the half second that matters.

Continuous-time estimation is the family of methods that treats the trajectory as a function of time, so that any sensor sample can be compared with the trajectory at its own timestamp. It is the standard tool when sensors are not synchronized (several cameras, a spinning LiDAR, a rolling shutter). Its usual weakness is that the curve has the same resolution everywhere.

This letter is a compact tour of three ideas that are worth knowing separately: how a B-spline trajectory is optimized against raw IMU samples, how to make its resolution follow the motion, and how to write a visual residual on camera rays instead of pixels. The third idea is the easiest to borrow, and it is interesting for wide-angle cameras such as AVM fisheyes.

## Before you read

- **VIO and VINS.** Visual-inertial odometry (VIO) estimates how a sensor rig moves from a camera and an inertial measurement unit (IMU: gyroscope + accelerometer). The IMU is fast (here 400 Hz) but drifts within seconds. The camera is slow (30 Hz) but keeps the drift in check by watching fixed points in the scene. VINS (visual-inertial navigation system) is the same thing as a full system.
- **Discrete time vs continuous time.** A discrete-time estimator keeps a pose at each frame or keyframe and squeezes all IMU samples between two frames into one relative-motion constraint (IMU preintegration). A continuous-time estimator keeps a curve T(t) that returns a pose for any time t. Every IMU sample and every image can then be compared with the curve at its own timestamp.
- **B-spline, knots, coefficients.** A B-spline is a curve built as a weighted sum of a few numbers called coefficients (or control points). The weights are fixed bump-shaped functions of time called basis functions. Each bump is non-zero only over a few neighbouring time intervals, so moving one coefficient bends the curve only locally. The interval boundaries are the **knots**. More knots in a stretch of time means more coefficients there, so the curve can bend more. Order k = 4 (cubic) gives a curve whose second derivative is continuous (C2), so acceleration is well defined.
- **SE(3) and retraction.** A pose (rotation + translation) lives on a curved space called SE(3). You cannot average pose matrices like ordinary numbers. The usual trick is to work with a 6-number local coordinate (3 for rotation, 3 for translation), do the arithmetic there, and map the result back to a valid pose with the exponential map. That mapping-back step is called retraction.
- **Reprojection error and bearing vectors.** The classical visual residual projects a 3D landmark into the image and measures the distance in pixels to where the feature was detected. A **bearing vector** is the other direction: take the detected pixel, use the camera calibration to turn it into a unit 3D direction (a ray) leaving the camera centre. It says "the landmark is somewhere along this ray" and says nothing about depth.
- **ATE.** Absolute trajectory error: align the estimated trajectory to ground truth and measure the position difference at each timestamp. RMSE is its root-mean-square over the sequence, Max is the worst single point.

## The problem

The paper names two separate weaknesses in existing VINS: the trajectory representation and the visual residual.

| Approach | How it works | Where it falls short (according to the paper) |
|---|---|---|
| Discrete-time filters and optimizers (MSCKF, VINS-Mono, PL-VINS, √VINS) | States exist at frame or keyframe times; IMU is integrated between them | Strong and fast, but updates are tied to discrete timestamps. Less flexible when residuals should be evaluated at native sensor times or when resolution should vary with motion |
| Uniform continuous-time splines (OKVIS-CT, Ctrl-VIO) | B-spline on SE(3) with evenly spaced knots | Underfits rapid motion, or adds redundant parameters during static intervals |
| Non-uniform splines (CT-UIO) | Knot spacing follows local motion | Built for UWB-inertial odometry. No visual feature residuals; uses a Euclidean-space representation and a decoupled fitting process |
| 2D reprojection residuals (VINS-Mono, PL-VIO, PL-VINS, UV-SLAM) | Pixel distance in the image plane | Sensitive to pixel noise, feature localization error and visual degradation during rapid motion |
| Other 3D residuals (DiT-SLAM, A, B, VINS) | Implicit depth in the graph, or Euclidean residuals | DiT-SLAM adds real-time burden; the minimal design of A, B, VINS "can be less robust" under nonlinear motion or visual degradation |

The gap the paper claims: no system combines a motion-adaptive, non-uniform spline with a ray-based 3D visual residual inside one tightly coupled visual-inertial optimization.

## Key idea

Three components, each answering one question.

1. **AKP (adaptive knot placement): where should the curve have detail?** Measure how fast the velocity is changing. Where it changes a lot, put knots close together; where it does not, spread them out. The spacing is clipped between 0.03 s and 0.25 s.
2. **MRS (multi-resolution splines): how much extra local detail?** Stack three levels of spline coefficients. The coarse level keeps the trajectory globally smooth. The finer levels get an extra "refinement" weight that is switched on by a gate γ between 0 and 1, again driven by local velocity change.
3. **3D-MSR (3D measurement-space residual): how do we score a visual observation?** Move the landmark into the camera frame at the observation time and measure its perpendicular distance to the observation ray, in metres.

**An analogy.** Imagine tracing a road on a map with a flexible ruler held down by pins. On a long straight you need a pin every few hundred metres. On a hairpin you need one every few metres. Uniform splines space the pins evenly and either waste them on the straight or cut the corner. AKP looks at how quickly the road turns and spaces the pins accordingly. MRS is like tracing paper laid over the first drawing, on which you redraw only the tricky corners. And 3D-MSR changes how you check the drawing: instead of comparing where a landmark's shadow falls on a screen, you hold a taut string from the camera along the observed direction and measure how far the landmark is from the string.

| | Typical continuous-time VIO | ASPIRE-VINS |
|---|---|---|
| Knot spacing | One fixed value | 0.03–0.25 s, set from velocity change |
| Trajectory | One spline | Coarse level + two refinement levels with gates γ in [0, 1] |
| Visual residual | 2D pixel reprojection error | 3D distance from the transformed point to the observation ray |
| IMU | Raw samples compared with spline derivatives | Same |

## How it works

```flow
1. Set up state and inputs | 30 Hz camera feature tracks, 400 Hz IMU; the unknowns are spline coefficients, velocity, biases and landmarks.
2. Measure motion intensity | Smooth the velocity over 5 IMU samples and take the change between neighbouring samples.
3. Place knots (AKP) | Knot interval = gain / motion intensity, clipped to 0.03–0.25 s.
4. Build the spline (MRS) | Three levels of coefficients are summed in local coordinates and mapped to SE(3); refinement gates lie between 0 and 1.
5. Form residuals | Gyroscope and accelerometer against spline derivatives, point-to-ray distance for each visual observation, plus a smoothness prior.
6. Optimize | Ceres adjusts all coefficients, velocity, biases and landmarks together.
```

![Figure 1. The backend in one picture. Top: the two inputs. Grey boxes on the left: the state on the Lie group and the loss function. Green boxes on the right, bottom to top: AKP decides the knot times, MRS evaluates the trajectory on those knots, and 3D-MSR turns each visual observation into a residual. Bottom: the two outputs, a continuous-time trajectory and landmark positions. (From the paper.)](fig1.jpg)

Figure 1 is the paper's own overview. The arrows on the right run upward: knots first, then the spline, then the visual residual, and all of it feeds the loss on the left. The steps below follow that order.

### Step 1: Set up state and inputs

The unknowns are

```
X = { T(t), v(t), b_a(t), b_g(t), P }        P = { P_1, …, P_N }
```

- `T(t)` is the pose of the sensor frame in the world frame at time t. It is not stored per frame. It is stored as spline coefficients (Step 4).
- `v(t)` is the linear velocity, `b_a(t)` and `b_g(t)` are the accelerometer and gyroscope biases.
- `P` are the N observed 3D landmarks.

Angular velocity is **not** a separate unknown. It is read off as the first time derivative of the rotation part of the spline. Storing it separately would be redundant.

Updates during optimization are applied in local coordinates:

```
x ⊕ δξ = exp(δξ) · x
```

In words: the optimizer proposes a small 6-number step δξ (plus 9 numbers for velocity and biases), the exponential map turns it into a small rigid motion, and that motion is multiplied onto the current state. This keeps every pose a valid rotation + translation. The paper takes this Lie-group machinery from the authors' earlier filter, MSCKF-DVIO.

The paper does not describe the front end (which feature detector and tracker, mono or stereo, whether the RealSense depth image is used). It only says that all of these stay the same across experiments, and that landmarks come from multi-view triangulation refined by bundle adjustment.

### Step 2: Measure motion intensity

Both AKP and MRS need one number per moment that says "how lively is the motion right now?". The paper uses the change of a smoothed velocity:

```
ṽ_i = Σ_{s = −R … R}  κ_s · v_{i+s}          ρ = ‖ ṽ_{i+1} − ṽ_i ‖
```

- `v_i` is the velocity at the i-th IMU timestamp (the paper says it is the propagated velocity estimate).
- `κ_s` are smoothing weights that sum to 1, and R is the half-window. With R = 2 (Table I) the window is five IMU samples, about 10 ms of data at 400 Hz. The paper does not give the kernel shape.
- `ρ` is the size of the change in smoothed velocity from one sample to the next.

In words: ρ is the acceleration seen through a small low-pass filter, expressed as velocity change per IMU sample. A two-line example with our own numbers: at a constant 2 m/s, ρ is about 0. Braking at 4 m/s² changes the velocity by 4 × 0.0025 s = 0.01 m/s per sample, so ρ ≈ 0.01.

The smoothing is there so that a single noisy sample does not trigger a burst of knots.

### Step 3: Place knots (AKP)

Knot times are built one interval at a time:

```
t_q = t_0 + Σ_{r = 1 … q} Δt_r
Δt_r = clip( α / (ρ_r + ε),  Δt_min,  Δt_max )
```

- `t_q` is the time of the q-th knot, `t_0` the first knot.
- `Δt_r` is the length of the r-th interval.
- `ρ_r` is the motion intensity from Step 2 at that point.
- `α` is a gain that converts motion intensity to seconds. `ε = 10⁻⁶` avoids division by zero.
- `clip(x, lo, hi)` returns x if it lies between lo and hi, otherwise the nearer bound.

In words: the interval is inversely proportional to how fast the velocity is changing. Double the acceleration and the knots come twice as close, until a floor or a ceiling is reached.

The paper's settings are Δt_min = 0.03 s and Δt_max = 0.25 s. The floor is roughly one camera frame (33 ms at 30 Hz), and the ceiling is seven and a half frames. So the spline has between 4 and about 33 knots per second. The paper says the bounds come from the camera rate, the IMU rate and the expected motion bandwidth, and are not tuned per sequence. The value of α is listed only as "normalized", with "the same normalization rule" for all sequences, so the actual number is not given.

A small example. Toy numbers for illustration, not from the paper. Take α = 0.0005.

| Motion | ρ | α / ρ | Δt after clipping |
|---|---|---|---|
| Cruising, small vibration | 0.001 | 0.5 s | 0.25 s (ceiling) |
| Braking at 4 m/s² | 0.01 | 0.05 s | 0.05 s |
| Jolt of 10 m/s² | 0.025 | 0.02 s | 0.03 s (floor) |

Why the bounds matter (our reading): without the floor, a violent shake would create knots faster than camera frames arrive, and the coefficients between frames would be constrained by the IMU alone. Without the ceiling, a parked sensor would get almost no knots, and the spline could not react when motion starts again.

How this differs from CT-UIO, the earlier non-uniform spline: the paper says AKP uses "bounded cumulative intervals" to produce a smooth non-uniform knot sequence for a visual-inertial backend, while CT-UIO's knot-span rule was designed for UWB + IMU. The ablation has one row that swaps in the CT-UIO rule (see Results).

### Step 4: Build the spline (MRS)

The trajectory is a sum over resolution levels, done in local coordinates and then mapped to a pose:

```
T(t) = Retract_SE(3) (  Σ_{h ∈ H}  Σ_{μ = 0 … n_h − 1}   w^h_μ(t) · c^h_μ  )
```

- `h` is the level. h = 0 is the coarsest, and higher h are refinement levels. Table I uses 3 levels: one coarse and two refinement.
- `c^h_μ` is the μ-th coefficient on level h, a 6-vector (a local pose coordinate). These are what the optimizer changes.
- `w^h_μ(t)` is the weight of that coefficient at time t.
- `n_h` is the number of coefficients on level h.
- `Retract_SE(3)` is the exponential map from Step 1.

In words: to get the pose at time t, take a weighted sum of a handful of 6-vectors (only those whose bumps cover t have a non-zero weight) and convert the resulting 6-vector to a pose. The sum is never taken over 4×4 matrices, which would not give a valid pose.

The weight is where "multi-resolution" enters:

```
w^h_μ(t) = B^h_{μ,k}(t)
         + γ^h_μ   · (t − t_μ) / (t_{μ+1} − t_μ) · B^h_{μ,k−1}(t)
         + γ^h_{μ+1} · (t_{μ+1} − t) / (t_{μ+1} − t_μ) · B^h_{μ+1,k−1}(t)
```

- `B_{μ,k}(t)` is the ordinary B-spline basis function of order k (here k = 4, cubic) on the level's knot vector. This first line alone is a standard non-uniform B-spline.
- `B_{μ,k−1}` and `B_{μ+1,k−1}` are basis functions one order lower (quadratic). They are narrower and less smooth, so they can represent sharper changes.
- `t_μ` and `t_{μ+1}` are the two consecutive knots tied to coefficient μ.
- `γ_μ` and `γ_{μ+1}` are gates between 0 and 1.

In words: every coefficient has its normal smooth bump, plus two sharper bumps that are faded in by γ. With γ = 0 the level is a plain cubic B-spline. With γ = 1 the sharper bumps are fully on and the curve can change faster near that knot. The two extra terms resemble the two halves of the textbook recursion that builds an order-k basis function from two order-(k−1) ones, with different knot spans (our observation; the paper does not derive the formula, and does not say whether the weights still sum to one once the gates are on).

The gate comes from the same velocity-change statistic as in Step 2:

```
δ^h_μ = ‖ ṽ_{i(μ,h)+1} − ṽ_{i(μ,h)} ‖
M^h   = 95th percentile of all δ in the current optimization window at level h
γ^h_μ = clip( δ^h_μ / (M^h + ε),  γ_min,  γ_max )        γ_min = 0, γ_max = 1
```

- `i(μ,h)` is the IMU sample index that belongs to coefficient μ on level h.
- `M^h` is a robust "large value" for this window.

In words: γ is the local velocity change divided by what counts as a large velocity change in the current window. A two-line example with our own numbers: if M = 0.01 and the local change is 0.002, then γ = 0.2. If the local change is 0.025, the ratio is 2.5 and γ is clipped to 1.

Three design choices are worth noticing.

- **Relative, not absolute.** Because γ is normalized by the window's own 95th percentile, "lively" always means "lively compared with the last few seconds". A walking sequence and a drone sequence both use the full range of γ.
- **95th percentile, not maximum.** One extreme spike does not shrink every other gate toward zero (our reading; the paper calls M a "robust upper scale").
- **Frozen during each solve.** γ is computed from the propagated velocity at each linearization and then held fixed. The optimizer therefore sees fixed basis functions and only moves coefficients. If γ changed inside the solve, the cost surface would shift under the optimizer.

There is a price. The paper notes that the refinement terms use lower-order basis functions, so the smoothness of the trajectory "is bounded by the smoothness of the lowest-order active refinement term". Our reading: where γ > 0 the curve is no longer guaranteed to be as smooth as a pure cubic spline, even though Table I describes order 4 as "C2 trajectory interpolation". The paper states that pose, velocity and acceleration are still evaluated analytically from the same spline.

What the paper leaves out: how the knot vectors of the three levels relate to each other (for example, whether coarser levels use every second AKP knot), and how many coefficients a typical window holds.

### Step 5: Form residuals

Everything is fitted by minimizing one loss:

```
J(X) =   Σ_i  ( ‖ ω_i − ω̂_i ‖²_Σω  +  ‖ a_i − â_i ‖²_Σa )
       + Σ_j  ‖ f_P( P_mj, P_r ; T^mj_r, T(t_j) ) ‖²_ΣP
       + λ ∫ ( ‖ ω̇(t) ‖²_Σω̇  +  ‖ p̈(t) ‖²_Σp̈ ) dt
```

The notation ‖e‖²_Σ means "the squared error e, with each component divided by its variance": a residual with a small expected noise counts more.

**Line 1, the IMU.** The index i runs over every IMU sample. `ω_i` and `a_i` are the bias-corrected gyroscope and accelerometer readings at time t_i. `ω̂_i` and `â_i` are what the spline predicts at that same time: the angular velocity from the derivative of the rotation spline, and the acceleration from the translation part of the spline expressed in the sensor frame. In words: the curve's own derivatives must match what the IMU felt, sample by sample. This is the payoff of continuous time. There is no preintegration, and all 400 samples per second pull on the curve directly.

**Line 2, the camera (3D-MSR).** The index j runs over visual observations. This is the paper's second contribution:

```
f_P = (I − V) · ( R^m_r · P_r + t^m_r )
V   = r rᵀ / ‖r‖²          r = P_m / ‖P_m‖
```

- `P_r` is the landmark's 3D position in a reference camera frame r. Its depth comes from earlier multi-view triangulation and bundle adjustment.
- `T^m_r = T_m⁻¹ · T_r` is the relative pose that carries a point from the reference frame r to the measurement frame m. Both `T_r` and `T_m` are read from the spline at their own timestamps. `R^m_r` and `t^m_r` are its rotation and translation.
- `P_m` is the back-projected ray of the observed feature in frame m. It only carries direction. `r` is that direction with unit length.
- `V` projects any vector onto the ray direction. `I − V` removes the part along the ray and keeps the part perpendicular to it.

In words: move the landmark into the camera frame where it was observed. If the poses and the landmark are right, the moved point lies exactly on the observation ray. The residual is the perpendicular offset from the ray, a 3-vector in metres.

![Figure 2. The 3D-MSR idea. The grey curve is the spline trajectory; white circles are AKP knots; the two yellow circles are poses read from the spline, T_r (reference) and T_m (measurement). The green star is the landmark. The blue arrow r is the observation ray from T_m. The landmark, moved into frame m, is split into a part along the ray, V(…), and a part perpendicular to it, (I − V)(…). The perpendicular part, labelled "Proposed 3D-MSR", is the residual. The small segment inside the lower image plane is the conventional 2D reprojection error for comparison. (From the paper.)](fig2.jpg)

In Figure 2, follow the dotted line from the camera at T_m up along r. The transformed landmark sits slightly to the right of that line. The short segment joining it to the line is what gets minimized. The white circles on the grey curve are the knots; note that neither yellow pose sits on a knot, which is the point of a continuous-time trajectory.

A small example. Toy numbers for illustration, not from the paper. Let the ray be r = (0, 0, 1), straight ahead, and let the predicted point be x = (0.10, 0, 2.00) m.

- Along-ray part: (r · x) r = (0, 0, 2.00). Residual: x minus that = (0.10, 0, 0). The point is 10 cm off the ray.
- The same error as a reprojection residual: 0.10 / 2.00 = 0.05 in normalized image coordinates, or 20 px with a 400 px focal length.
- Now put the point five times farther away with the same angular error: x = (0.50, 0, 10.0). The reprojection error is still 20 px. The 3D-MSR residual is now 0.50 m.

So the two residuals are not the same thing with different units. For the same angular error, 3D-MSR grows with depth; equivalently it weights far landmarks more unless Σ_P compensates. The paper does not discuss this weighting or say how Σ_P is set. It is our observation.

What 3D-MSR does **not** do, in the paper's own words:

- It leaves the along-ray direction free, so it adds no depth information. Under pure rotation or with too little parallax, depth is still unobservable.
- It assumes calibrated observations and "does not compensate for calibration errors or feature mismatches".

One more property, which is our reading: the residual never divides by depth, so it is a linear function of the transformed point, and it needs no image plane. It is defined for any camera model that can turn a pixel into a ray, including fisheye lenses with more than 180° field of view.

**Line 3, the smoothness prior.** `ω̇` is the angular acceleration and `p̈` is the linear acceleration of the curve. The integral penalizes both along the whole trajectory, weighted by λ = 0.05. In words: among all curves that explain the data, prefer the one that jerks around least. With knots as close as 0.03 s, the spline has enough freedom to chase noise, and this term holds it back. It also carries the trajectory through moments when visual features drop out.

### Step 6: Optimize

The loss is minimized with the Ceres solver. The variables are the spline coefficients of all levels, velocity, biases and landmark positions. The paper describes the result as an extension of MSCKF-DVIO's Lie-group retraction to non-uniform multi-resolution splines.

The settings from Table I:

| Parameter | Value |
|---|---|
| Camera / IMU rate | 30 Hz / 400 Hz |
| Spline order k | 4 |
| Resolution levels | 3 (coarse + two refinement) |
| Knot spacing bounds | 0.03 s to 0.25 s |
| AKP gain α | "normalized" (no number) |
| Gate bounds γ_min, γ_max | 0.0, 1.0 |
| Smoothing half-window R | 2 IMU samples |
| Scale M for the gates | 95th percentile |
| ε | 10⁻⁶ |
| Smoothness weight λ | 0.05 |

Not given: the length of the optimization window, how old states are marginalized, the residual covariances, how the system is initialized, and whether a robust loss is used on visual residuals.

## Worked example

**Part 1. A garage drive through AKP and MRS.** Toy numbers for illustration, not from the paper. A camera + IMU rig on a car, 400 Hz IMU, toy gain α = 0.0005. The 6.3 s drive has four phases.

| Phase | Acceleration | ρ per IMU sample | Δt after clipping | Knots |
|---|---|---|---|---|
| 0–3.0 s: cruise down the aisle | about 0.4 m/s² of vibration | 0.001 | 0.25 s (ceiling) | 12 |
| 3.0–4.0 s: brake | 4 m/s² | 0.01 | 0.05 s | 20 |
| 4.0–4.3 s: speed bump | 10 m/s² | 0.025 | 0.03 s (floor) | 10 |
| 4.3–6.3 s: slow turn into the slot at 1 m/s on a 4 m radius | 0.25 m/s² | 0.000625 | 0.25 s (ceiling) | 8 |

That is 50 knots. A uniform spline at 0.1 s would use 63 knots and would put only 3 of them on the speed bump, where AKP puts 10.

Now the MRS gates for the same window. The speed bump covers 0.3 s of 6.3 s, about 4.8% of the samples, so the 95th percentile of ρ lands on the braking value: M = 0.01.

| Phase | ρ / M | Gate γ |
|---|---|---|
| Cruise | 0.1 | 0.1 |
| Brake | 1.0 | 1.0 |
| Speed bump | 2.5 | 1.0 (clipped) |
| Slow turn | 0.06 | 0.06 |

The refinement terms are essentially off during the cruise and the slow turn and fully on during braking and the bump.

One thing this toy drive makes visible: the slow turn into the slot, which is the hardest part for a *planner*, is a calm stretch for this *estimator*. A car's motion statistic is quiet most of the time.

**Part 2. A real sequence from the paper: Hilti-Oxford exp18.** This is the sequence the paper singles out.

![Figure 5. Hilti-Oxford exp18. Centre (a): all estimated trajectories on the XY plane with ground truth in black; ASPIRE-VINS is the thick red dashed line. Around it, camera images with tracked features (red dots), each tied by dotted lines to a place on the trajectory: (b) the narrow spiral staircase, raw and undistorted, at the left loop; (c) and (d) strong contrast from natural light; (e) a dark corner at the right loop. (From the paper.)](fig6.jpg)

| What happens | What the figure and table show |
|---|---|
| A narrow spiral staircase, panel (b) | Highly repetitive geometry, which the paper says induces strong structural degeneracy |
| Daylight enters through openings, panels (c) and (d) | Parts of the image saturate while others stay dark; few stable features |
| Dark corners, panel (e) | Very few features at all |
| Whole sequence | ATE RMSE: MSCKF-DVIO 1.136 m, PL-VINS 0.984 m, √VINS 0.805 m, Ctrl-VIO 0.681 m, OKVIS-CT 0.568 m, ASPIRE-VINS 0.379 m |
| Worst single point | Max error 0.690 m for ASPIRE-VINS against 1.020 m for OKVIS-CT |

In panel (a) the baselines fan out most at the two looped ends of the trajectory, and the red line stays closest to the black one there (our reading of the plot). The paper explains the result as AKP and MRS giving "motion-dependent temporal support" and 3D-MSR giving bearing consistency when feature observations are unstable. It does not show knot density or γ along this sequence, so we cannot check which component did the work here.

## Results

**Setup.** Three data sources. (1) The VIO benchmark dataset of Jeon et al. (RA-L 2021): UAV-style trajectories (circle, infinity, square, pure rotation) in normal, fast and head-turning variants, all inside a 3.15 × 3.60 × 2.50 m room with stable light and plenty of features. The fast variants reach about 3.0 m/s. (2) Two custom handheld sequences on the authors' campus. (3) Four Hilti-Oxford sequences (exp04, exp05, exp06, exp18) with spiral staircases, repetitive structure and narrow corridors.

Baselines are MSCKF-DVIO (the authors' earlier discrete-time filter), PL-VINS (points + lines), √VINS (a recent square-root filter), and two uniform-knot continuous-time systems, Ctrl-VIO and OKVIS-CT. Each baseline runs with its own front end, so this is a system-level comparison. Every sequence was run **once** with fixed parameters. The numbers are single-run statistics, with no mean or standard deviation over repeats.

![Figure 3. The handheld rig used for the custom sequences: an Intel RealSense D435 RGB-D camera (30 Hz), an Xsens MTi-300 IMU (400 Hz) and a Velodyne VLP-16 LiDAR (10 Hz), rigidly mounted and hardware-synchronized. The arrows are the three sensor frames. The LiDAR is not used by ASPIRE-VINS; it produces the ground truth through PALoc. (From the paper.)](fig3.jpg)

Figure 3 shows the rig. Ground truth for the custom sequences comes from PALoc, a LiDAR + IMU + prior-map localization method, interpolated to the VIO timestamps.

**Table II: VIO benchmark, ATE in metres, RMSE / Max.** Discrete-time methods first:

| Sequence | MSCKF-DVIO | PL-VINS | √VINS |
|---|---|---|---|
| square-normal | 0.083 / 0.217 | 0.093 / 0.245 | 0.086 / 0.231 |
| square-fast | 0.188 / 0.463 | 0.204 / 0.500 | 0.169 / 0.436 |
| square-head | 0.322 / 0.897 | 0.347 / 0.947 | 0.286 / 0.817 |
| circle-normal | 0.093 / 0.254 | 0.100 / 0.277 | 0.089 / 0.241 |
| circle-fast | 0.212 / 0.553 | 0.233 / 0.588 | 0.190 / 0.507 |
| circle-head | 0.388 / 1.124 | 0.414 / 1.181 | 0.347 / 1.040 |
| infinity-normal | 0.366 / 1.524 | 0.399 / 1.533 | 0.338 / 1.448 |
| infinity-fast | 0.472 / 1.634 | 0.502 / 1.697 | 0.424 / 1.535 |
| infinity-head | 0.593 / 1.893 | 0.633 / 1.967 | 0.535 / 1.750 |
| **Mean** | 0.302 / 0.951 | 0.325 / 0.993 | 0.274 / 0.889 |

Continuous-time methods:

| Sequence | Ctrl-VIO | OKVIS-CT | ASPIRE-VINS |
|---|---|---|---|
| square-normal | **0.072 / 0.189** | 0.078 / 0.196 | 0.074 / 0.191 |
| square-fast | 0.145 / 0.391 | 0.135 / 0.372 | **0.111 / 0.345** |
| square-head | 0.254 / 0.738 | 0.231 / 0.693 | **0.215 / 0.688** |
| circle-normal | 0.085 / 0.222 | **0.076 / 0.208** | 0.078 / 0.211 |
| circle-fast | 0.163 / 0.447 | 0.152 / 0.423 | **0.137 / 0.400** |
| circle-head | 0.309 / 0.965 | 0.290 / 0.920 | **0.259 / 0.888** |
| infinity-normal | 0.291 / 1.342 | **0.269 / 1.239** | 0.273 / 1.250 |
| infinity-fast | 0.377 / 1.417 | **0.339 / 1.317** | 0.343 / 1.321 |
| infinity-head | 0.494 / 1.600 | 0.450 / 1.520 | **0.418 / 1.479** |
| **Mean** | 0.243 / 0.812 | 0.224 / 0.765 | **0.212 / 0.753** |

**Table III: controlled ablation, ATE RMSE in metres.** Here all variants share the same feature tracks, triangulated landmarks and outlier rejection. Only the backend differs. DT is a preintegrated discrete-time backend, CT a continuous-time one, "uniform" means evenly spaced knots, and A/M means AKP + MRS. The rotation columns are the pure-rotation sequences of the same dataset.

| Variant | square-normal / square-fast | rot-normal / rot-fast |
|---|---|---|
| DT + 2D reprojection | 0.092 / 0.204 | 0.814 / 0.872 |
| DT + 3D-MSR | 0.087 / 0.179 | 0.746 / 0.803 |
| CT uniform + 2D reprojection | 0.090 / 0.187 | 0.823 / 0.889 |
| CT uniform + 3D-MSR | 0.083 / 0.156 | 0.681 / 0.736 |
| CT A/M + 2D reprojection | 0.085 / 0.166 | 0.728 / 0.782 |
| CT with CT-UIO knot spans + 3D-MSR | 0.080 / 0.143 | 0.639 / 0.699 |
| **Full (CT A/M + 3D-MSR)** | **0.076 / 0.126** | **0.552 / 0.612** |

**Table IV: runtime**, averaged over the nine benchmark sequences on the same Intel Core i7-7567U with 32 GB of memory (Ubuntu 22.04, ROS 2 Humble).

| Method | Time per frame | FPS | Continuous time? |
|---|---|---|---|
| MSCKF-DVIO | 38 ms | ≈26 | No |
| PL-VINS | 44 ms | ≈23 | No |
| √VINS | **18 ms** | ≈56 | No |
| Ctrl-VIO | 63 ms | ≈16 | Yes |
| OKVIS-CT | 87 ms | ≈11 | Yes |
| ASPIRE-VINS | 56 ms | ≈18 | Yes |

**Table V: custom handheld and Hilti-Oxford, ATE in metres, RMSE / Max.**

| Sequence | MSCKF-DVIO | PL-VINS | √VINS |
|---|---|---|---|
| Multistory Stairs | 0.680 / 0.954 | 0.480 / 0.720 | 0.408 / 0.846 |
| Indoor-to-Outdoor | 0.707 / 1.004 | 0.491 / 0.754 | 0.418 / 0.774 |
| Hilti-Oxford exp04 | 1.709 / 3.175 | 1.481 / 2.854 | 1.234 / 2.490 |
| Hilti-Oxford exp05 | 1.571 / 2.995 | 1.362 / 2.047 | 1.136 / 2.115 |
| Hilti-Oxford exp06 | 2.091 / 4.057 | 1.812 / 3.229 | 1.512 / 2.865 |
| Hilti-Oxford exp18 | 1.136 / 2.544 | 0.984 / 1.764 | 0.805 / 1.435 |
| **Mean** | 1.316 / 2.455 | 1.102 / 1.895 | 0.919 / 1.754 |

| Sequence | Ctrl-VIO | OKVIS-CT | ASPIRE-VINS |
|---|---|---|---|
| Multistory Stairs | 0.320 / 0.500 | 0.340 / 0.540 | **0.240 / 0.420** |
| Indoor-to-Outdoor | 0.333 / 0.524 | **0.308** / 0.500 | 0.312 / **0.448** |
| Hilti-Oxford exp04 | 1.025 / 1.589 | 0.854 / 1.635 | **0.570 / 0.964** |
| Hilti-Oxford exp05 | 0.943 / 1.728 | 0.786 / 1.894 | **0.524 / 0.784** |
| Hilti-Oxford exp06 | 1.255 / 1.954 | 1.046 / 1.671 | **0.697 / 1.136** |
| Hilti-Oxford exp18 | 0.681 / 1.065 | 0.568 / 1.020 | **0.379 / 0.690** |
| **Mean** | 0.760 / 1.227 | 0.650 / 1.210 | **0.454 / 0.740** |

![Figure 4, panels (a) and (b). The custom Multistory Stairs sequence. Left (a): the 3D trajectories over several floors, with photos of a feature-poor hall and a narrow staircase; ASPIRE-VINS is the thick red dashed line, ground truth is black. Right (b): box plots of translation error in five 50-second segments from 50 s to 300 s; one colour per method, ASPIRE-VINS in red. The red boxes stay low in every segment while the orange MSCKF-DVIO boxes climb. (From the paper.)](fig4.jpg)

![Figure 4, panels (c) and (d). The custom Indoor-to-Outdoor sequence. Left (c): the 3D trajectory, with photos of the indoor staircase and the outdoor area the rig walks into. Right (d): translation error per 100-second segment from 100 s to 500 s. ASPIRE-VINS (red) stays near 0.2–0.3 m in every segment (read off the plot), and the purple OKVIS-CT boxes are similar in the early segments, consistent with the near tie in Table V. (From the paper.)](fig5.jpg)

How to read these numbers:

- **On the benchmark the gain is real but small.** ASPIRE-VINS has the lowest RMSE on 5 of 9 sequences. On the other four it is second by 0.002–0.004 m: Ctrl-VIO wins square-normal, and OKVIS-CT wins circle-normal, infinity-normal and infinity-fast. The mean improves from 0.224 m to 0.212 m, which is 12 mm, or the paper's 5.36%.
- **The gain sits where the method says it should.** The largest margins over OKVIS-CT are on fast and head-turning sequences: square-fast 0.111 vs 0.135 m (about 18% lower) and circle-head 0.259 vs 0.290 m (about 11% lower). On the normal sequences there is essentially no difference. That is the expected signature of adaptive resolution.
- **The ablation is the most informative table.** With identical features, switching from 2D reprojection to 3D-MSR helps in every backend: square-fast goes from 0.204 to 0.179 m in discrete time and from 0.187 to 0.156 m with a uniform spline. Adding AKP + MRS on top takes it to 0.126 m.
- **Continuous time alone buys little.** "CT uniform + 2D reprojection" is slightly *worse* than "DT + 2D reprojection" on both rotation sequences (0.823 vs 0.814 m, 0.889 vs 0.872 m). The gains come from the residual and from adaptivity.
- **AKP and MRS are never separated.** The "A/M" switch turns both on together. The closest thing is the CT-UIO row, which replaces the AKP rule with CT-UIO's knot spans and scores 0.143 m on square-fast against 0.126 m for the full method. The text is not explicit about whether MRS stays on in that row.
- **Pure rotation is still hard.** Even the full backend has 0.552 m and 0.612 m RMSE on the rotation sequences, inside a room about 3 m across. The paper is clear that 3D-MSR improves ray consistency there and does not make depth observable.
- **Not real-time at the camera rate on this CPU.** 56 ms per frame is about 18 FPS for a 30 Hz camera. It is the fastest of the three continuous-time systems and three times slower than √VINS. The paper calls this "practical processing speed" and does not say whether frames are skipped.
- **The harder data shows bigger gaps.** On the six sequences of Table V the mean RMSE drops from 0.650 m (OKVIS-CT) to 0.454 m, about 30% lower, and ASPIRE-VINS has the lowest RMSE and Max on all four Hilti-Oxford sequences. On Indoor-to-Outdoor, OKVIS-CT has the lower RMSE (0.308 vs 0.312 m) and ASPIRE-VINS the lower Max (0.448 vs 0.500 m).
- **A pattern in the Hilti-Oxford rows that we cannot explain.** On all four sequences the six RMSE values keep almost the same proportions to one another. Relative to OKVIS-CT they are 2.00 (MSCKF-DVIO), 1.73 (PL-VINS), 1.45 (√VINS, 1.42 on exp18), 1.20 (Ctrl-VIO) and 0.67 (ASPIRE-VINS), matching to about two decimal places across sequences. The Max columns do not show this pattern, and neither do the benchmark rows. This is our own arithmetic on the printed table. The paper does not comment on it, and independent systems rarely scale this evenly, so we would want to reproduce these four rows before leaning on the "33% lower" figure.

Reading the box plots in Figure 4 (b) (values read off the plot, approximate): the red ASPIRE-VINS boxes stay between roughly 0.15 and 0.3 m in all five segments, while the MSCKF-DVIO median rises from about 0.6 m to about 0.9 m in the last segment. The paper says AKP adds resolution near stair landings and light transitions, and points to this figure, although the figure itself shows errors, not knots.

## Limitations

What the authors state:

- The framework "remains sensitive to knot initialization and numerical conditioning over long trajectories".
- Depth observability remains limited under pure rotation or insufficient parallax.
- 3D-MSR assumes calibrated observations and does not compensate for calibration errors or feature mismatches.
- The supplementary videos are "explanatory visualizations", not proof of smoothness, differentiability or calibration robustness.
- Planned future work is Chebyshev-based barycentric rational interpolation for better stability.

What we notice:

- **Single runs.** Each sequence was run once. A 12 mm mean gap on the benchmark has no error bar.
- **The efficiency claim is not measured.** The motivation is that uniform knots waste parameters, but the paper never reports how many knots or coefficients AKP uses compared with a uniform spline, or the knot density over time.
- **AKP and MRS are not ablated separately**, and there is no sensitivity study for Δt_min, Δt_max, the number of levels, the 95th percentile or λ.
- **Too little detail to reimplement.** The front end, the window length, marginalization, the value of α, the smoothing kernel, the covariances, the relation between the levels' knot vectors and the initialization are all missing, and no code link is given.
- **Smoothness under refinement.** The refinement terms lower the guaranteed smoothness where they are active. The effect on the accelerometer residual, which needs the second derivative, is not analysed.
- **Why 3D-MSR is more robust is not shown directly.** The residual uses the same pixel detections as reprojection error. The ablation shows it helps, but there is no experiment with injected pixel noise, blur or miscalibration that would explain the mechanism.
- **System-level baselines.** In Tables II and V each baseline runs its own front end, so part of every gap may come from feature tracking, not from the backend. Only Table III controls for this, on four sequences.
- **The regular ratios in the Hilti-Oxford rows** (see Results).
- **No vehicle data, no loop closure, no dynamic objects.** All data is handheld or UAV-style.

## Questions you might have

**Q. Why not just use a uniform spline with a small knot spacing everywhere?**
You can, and that is what a careful user of OKVIS-CT or Ctrl-VIO would try first. The cost is more coefficients to optimize in every window, and in calm or feature-poor stretches those extra coefficients are weakly constrained and lean on the smoothness prior. The paper's argument is that AKP gets fine resolution only where it is needed. It does not report knot counts or a uniform spline at 0.03 s spacing as a baseline, so the size of the saving is not known.

**Q. Both 3D-MSR and reprojection error start from the same detected pixel. What is actually different?**
The measurement is the same; the error metric is different. Reprojection error is an angle-like quantity measured in pixels after dividing by depth. 3D-MSR is a distance in metres from the predicted 3D point to the observed ray, with no division by depth. For the same angular error it grows with the landmark's distance (see the example in Step 5), and it is linear in the transformed point. Our reading is that these two properties, the different weighting and the milder nonlinearity, are where the ablation gain comes from. The paper does not separate them.

**Q. Does 3D-MSR solve the pure-rotation problem?**
No, and the paper says so directly. The residual constrains only the two directions perpendicular to the ray. Depth along the ray is inherited from earlier triangulation and bundle adjustment. In the ablation the pure-rotation errors drop (0.814 → 0.552 m on rot-normal for the full backend) but remain the largest in the paper.

**Q. Is the motion statistic about rotation as well as translation?**
The formulas use "velocity" ṽ, and the only velocity in the state is the linear velocity v(t). If that is what is meant, a sensor rotating in place would look calm to AKP and get the longest knot spacing. Yet the paper reports its best relative gains on head-turning and rotation sequences. A handheld or flying camera never rotates exactly about its own IMU, so rotation usually comes with linear acceleration, which may be enough. The paper does not clarify this, and it is the first thing we would check in an implementation.

**Q. How is this different from IMU preintegration?**
Preintegration sums all IMU samples between two keyframes into one relative-motion constraint, so the optimizer only needs states at keyframes. Here every gyroscope and accelerometer sample is its own residual against the first and second derivatives of the spline. That needs no assumption about what the sensor did between frames, and makes it easy to add any other sensor at its own timestamp. The price is many more residuals per second, which is part of why the method takes 56 ms per frame.

**Q. Does the trajectory stay smooth when the refinement terms switch on?**
Less smooth than a pure cubic spline. The refinement terms are built from basis functions one order lower, and the paper says the smoothness is bounded by "the lowest-order active refinement term". Because γ is frozen during each solve, there is no jump inside one optimization, but γ can change between solves. The paper also adds a smoothness prior with λ = 0.05, which pulls the other way.

**Q. What would I need to run this myself?**
A calibrated camera + IMU pair with good time synchronization, a feature tracker with triangulation, a non-uniform B-spline library that can return pose, velocity and acceleration at any time, and Ceres. The 3D-MSR cost function is a few lines. The AKP rule is one clipped division. The parts you would have to design yourself are the ones the paper omits: the window and marginalization scheme, how the three levels share knots, and the value of α.

## Practical lens

**Where it fits a parking stack.** This is odometry-level work: it would sit under a parking-garage SLAM system as the camera + IMU motion estimate between map corrections. Two of its pieces are useful for parking independently of the rest. A continuous-time trajectory is the clean way to fuse sensors that fire at different times, such as the four AVM cameras, wheel encoders, an IMU and a LiDAR that needs de-skewing. And a ray-based residual is a natural fit for fisheye lenses, because it only needs "pixel → ray" and never an undistorted pinhole image. That last point is our reading; the paper itself undistorts the images first (Figure 5, panel (b)) and never tests on raw fisheye rays.

**What would break on a real car.**

- **A car is a low-dynamic platform.** The benchmark shows no gain on the "normal" sequences, and the toy drive in the worked example suggests a car spends most of its time at the knot-spacing ceiling. AKP would mostly react to braking, speed bumps and ramps.
- **Calibration.** 3D-MSR explicitly does not handle calibration error. That is exactly the weak point of AVM images, where distortion error grows away from the car. Prior AVM SLAM work handled AVM distortion by weighting (weighted GICP, Sensors 2023); nothing here does.
- **Mismatches and moving objects.** Repetitive pillars and parking lines produce wrong feature matches, and other cars and pedestrians move. The paper states that feature mismatches are not compensated, and has no dynamic-object handling and no loop closure.
- **Planar motion.** A camera + IMU pair on a car that drives straight at constant speed has well-known observability problems. The formulation has no wheel-odometry or planar-motion term.
- **Compute.** 56 ms per frame on a small CPU is below camera rate before anything else in the stack runs.

**What you could try in a week.**

1. Swap the residual only. In an open-source optimization-based VIO or in an existing visual SLAM backend, replace the pixel reprojection factor with f = (I − r rᵀ)(R·P + t) and compare ATE on one garage log. Then run it a second time with rays taken straight from the fisheye model, with no undistortion step.
2. Log the motion statistic. Compute ρ from a recorded garage drive and plot how much of the time a car leaves the calm regime. If the answer is "two percent, at speed bumps", adaptive knots are not worth the complexity on a car.

**Paper opportunity.** AKP adapts resolution to *motion*. For a car in a garage, the thing that varies is not motion but *measurement quality*: AVM distortion by distance, glare at the garage entrance, feature-poor walls. A continuous-time AVM + wheel + IMU odometry with ray-based residuals whose weights follow the distortion uncertainty would combine this paper's residual with the weighting idea from weighted-GICP AVM SLAM, and would address the one failure mode the authors explicitly leave open (calibration error).

## Key terms

- **VIO / VINS**: estimating motion from a camera and an IMU; VINS is the complete system.
- **Continuous-time trajectory**: the pose stored as a function of time, so it can be evaluated at any timestamp.
- **B-spline knot**: a time at which two polynomial pieces of the spline join; more knots per second means more freedom to bend.
- **Coefficient (control point)**: one of the 6-vectors whose weighted sum gives the pose; the optimizer's variables.
- **AKP (adaptive knot placement)**: knot spacing set inversely to velocity change, clipped to 0.03–0.25 s.
- **MRS (multi-resolution splines)**: several levels of coefficients, with lower-order refinement terms gated by γ between 0 and 1.
- **3D-MSR (3D measurement-space residual)**: the perpendicular 3D offset between a landmark moved into the camera frame and the observation ray.
- **Bearing vector**: the unit ray from the camera centre through a detected pixel, given by the calibration.
- **Retraction**: mapping a 6-number local coordinate back to a valid pose with the exponential map.
- **ATE**: absolute trajectory error after alignment to ground truth; RMSE is the average level, Max the worst point.
