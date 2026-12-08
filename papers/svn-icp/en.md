> **TL;DR** SVN-ICP solves LiDAR scan matching with a small cloud of pose "particles" instead of one pose. Newton-type steps pull the particles toward good alignments while a repulsion term keeps them apart, so their final spread is a covariance for that single ICP result. Used as the measurement noise of a simple Kalman filter with an IMU, it shifts trust to the IMU in long corridors and cuts the average error on SubT-MRS from 2.995 m (fixed ICP noise) to 1.369 m.

| At a glance | |
|---|---|
| **Task** | Give every ICP scan-matching result its own honest 6-D covariance, so a fusion filter knows when and in which direction to trust LiDAR |
| **Input → output** | Prior pose and covariance (from an IMU or a constant-velocity model) + one LiDAR scan + the local map → pose correction + 6×6 ICP covariance |
| **Core idea** | Run ICP with 30 pose particles moved by Stein Variational Newton (Newton steps plus mutual repulsion) on the pose manifold; the spread of the particles is the uncertainty |
| **Tested on** | SubT-MRS (11 sequences) and GEODE (6 sequences); desktop with an Intel i7-8086K and a GTX 1080 Ti |
| **Headline result** | Same Kalman filter, SubT-MRS average APE 2.995 m with fixed ICP noise → 1.369 m with the estimated noise; about 0.5 s per scan |
| **Code** | Released: github.com/LIS-TU-Berlin/SVN-ICP (C++, ROS2, LibTorch on GPU) |

## Why this paper

Every LiDAR-inertial system has a knob nobody likes: how much should the filter trust the scan matcher? Trust it too much, and the estimate follows ICP as it slides along a featureless corridor. Trust it too little, and good LiDAR data is thrown away. Most systems set this knob once, by hand.

The knob fails exactly where a parking robot drives: long garage aisles, ramps, flat walls. This paper replaces it with an uncertainty estimated again for every scan and every direction.

Figure 1 is the whole paper in one picture. An RC car drives through connected corridors (top). The method reports a wide uncertainty band along the corridor (middle), and the Kalman gain, which is the filter's "how much do I trust ICP" dial, drops by itself when the geometry gets poor (bottom). Nobody tuned a threshold for that. We will go through its panels one by one in the worked example.

![Figure 1. SVN-ICP on the Long Corridor sequence. (a) LiDAR map with time stamps; the car drives out and back, so each place has two times. (b, c) Shaded bands: estimated 3σ for translation and rotation; dots: actual errors. (d) Kalman gain for x (green) and yaw (purple): high means trust ICP, low means trust the IMU. Gray bars: the corner marked by the circle in (a). (From the paper.)](fig1.jpg)

After reading this post you should be able to explain what a Stein particle update is, why the second-order version converges faster in a corridor, how a particle cloud becomes a Kalman measurement noise, and where the method still breaks.

## Before you read

- **ICP (Iterative Closest Point).** Given a new scan and a map, ICP repeats two steps: pair every scan point with its nearest map point, then find the rigid motion that minimizes the squared distances between the pairs. The result is one pose, without any uncertainty.
- **Covariance of a pose.** A pose has six degrees of freedom: three for position, three for orientation. Its covariance is a 6×6 matrix that says how uncertain each direction is and how the directions are linked. "σ" is the standard deviation, the square root of a variance; "3σ" is the band that should contain almost all errors if the covariance is honest.
- **Kalman gain.** A Kalman filter blends a prediction (here from the IMU) with a measurement (here the ICP pose). The blend weight, the Kalman gain, comes from the two covariances: a small measurement covariance means "follow the measurement". So a wrong measurement covariance directly produces a wrong blend.
- **Degeneracy.** In a long corridor the walls fix the sideways position and the heading, but nothing fixes the position along the corridor: every shifted scan fits equally well. The ICP cost is a long flat valley in that direction.
- **Posterior distribution.** Instead of asking "which pose is best?", Bayesian estimation asks "how plausible is every pose, given the scan?" That function over poses is the posterior. A sharp single peak means a certain answer. A long ridge means the data cannot decide along the ridge.
- **A distribution as particles.** A distribution over poses can be stored as a formula (a Gaussian) or as a set of sample poses, called particles. Particles can show shapes a Gaussian cannot, such as two peaks or a long tail. Their sample covariance is an uncertainty estimate that needs no noise model.
- **Gradient step vs. Newton step.** A gradient step moves straight downhill. In a narrow valley "downhill" mostly points at the opposite wall, so the iterate zig-zags. A Newton step also uses the curvature (the Hessian): short steps where the cost is steep, long steps where it is flat.
- **Poses live on a manifold.** Rotations cannot be added like ordinary vectors: adding two rotation matrices does not give a rotation. The standard fix is to keep the pose T as a matrix and describe a small change as a 6-vector Δξ (three numbers for translation, three for rotation) that is turned into a small motion by the exponential map, exp(Δξ), and multiplied onto T. "On the manifold" means exactly this.

## The problem

ICP minimizes Σ‖qₙ − (R·pₙ + t)‖² over matched point pairs (pₙ in the scan, qₙ in the map). In words: move the scan until matched points lie on top of each other. That gives a point estimate, but fusion needs its covariance too. The paper names two families of uncertainty sources: the observation (sensor noise, poor geometry) and the algorithm (local minima, a wrong initial guess). In a dusty cave several act at once, and most cannot be modeled in advance.

Figure 1(a), enlarged below, shows what poor geometry looks like in practice. The LiDAR map is two thin lines of wall points, and the three camera insets show smooth walls with nothing to hold on to along the driving direction.

![Figure 1, panel (a). The LiDAR map of Long Corridor, seen from above. White numbers are times; the car drives right to left along the horizontal corridor, turns into the diagonal one at the circled corner (92.8 s), turns around at the far end (between 124.8 and 141.0 s) and comes back the same way. The fisheye insets show the plain corridor walls. (From the paper.)](fig5.jpg)

| Approach | How it gets the ICP uncertainty | Where it fails |
|---|---|---|
| Fixed noise | One hand-set covariance for every scan | Wrong whenever the scene changes; overconfident in corridors |
| Hessian of the cost (Censi) | Curvature of the ICP cost at the solution | Known to be overoptimistic: it ignores wrong matches, local minima and the initial guess |
| Closed-form or learned models (COV-3D, CELLO-3D) | Explicit terms, or a network, for the main error sources | May not generalize to new scenes; often still overconfident |
| Degeneracy detection (X-ICP, GenZ-ICP) | Finds weak directions from normals, residuals or the Hessian and down-weights them | Thresholds must be tuned per environment, or extra sensors are needed |
| Bayesian ICP (MCMC) | Draws many samples from the pose posterior | Computationally heavy |
| Stein ICP (SVGD) | Particles moved by gradients plus repulsion | First-order: slow zig-zag convergence in degenerate scenes |

Stein ICP is the direct ancestor of this paper. It represents the posterior distribution of the pose with K particles. Stein variational gradient descent (SVGD) moves each particle with two forces: an **attraction** along the gradient of the log-posterior, toward good alignments, and a **repulsion** between particles that stops them from collapsing onto the single best pose. When the particles settle, their spread is the uncertainty. The paper names three weaknesses:

1. SVGD is first-order. On ill-conditioned problems, and a corridor is exactly that, it converges slowly, zig-zags, and is sensitive to the step size.
2. The pose is stored as Euclidean numbers, so translation and rotation need separate gradients and separately designed kernels, which the paper says "can deviate from the underlying SE(3) manifold and hinder convergence".
3. It matches frame to frame with random mini-batches of points, and in the paper's tests it is "not suitable for odometry" in hard environments.

## Key idea

Keep the particles and the repulsion, but replace the gradient step with a Newton step. That is **Stein Variational Newton (SVN)**: each particle's update is preconditioned by a kernel-weighted Hessian. Do everything **on the manifold**, with a small 6-D perturbation of the pose, so rotation and translation share one gradient and one kernel. A pre-selected sub-target cloud and early stopping make it fast enough for odometry.

**An analogy.** Send thirty surveyors into a foggy field to find its lowest point, and tell them to keep apart. In a bowl-shaped field they end up in a tight group: the answer is certain. In a long drainage ditch they string out along it: certain across the ditch, uncertain along it. SVGD surveyors only feel the slope under their feet, so in the ditch they bounce from wall to wall. SVN surveyors also feel how curved the ground is, so they take a small step across the ditch and a long one along it, and settle sooner.

| | Stein ICP | SVN-ICP (this paper) |
|---|---|---|
| Particle update | First-order (SVGD) | Second-order (SVN), step size 1 |
| Pose representation | Euclidean; separate gradient and kernel for translation and rotation | 6-D right-hand perturbation on the manifold; one gradient, one kernel |
| Points used | Random mini-batches, frame-to-frame | KNN sub-target, frame-to-map, early stop |
| Evaluation | Point-cloud pairs | Full odometry on long real sequences, plus fusion with an IMU |

Why does the spread mean anything? Think about one direction at a time. Across the corridor the cost is steep, so a particle that strays is pulled back hard and the repulsion can only hold the particles a little apart. Along the corridor the cost is nearly flat, so almost nothing pulls the particles together and the repulsion spreads them out. The cloud ends up thin where the scene constrains the pose and long where it does not. Nobody had to detect "this is a corridor".

## How it works

```flow
1. Predict | The IMU (or a constant-velocity model in LiDAR-only mode) gives a prior pose and its covariance.
2. Scatter particles | Draw K = 30 small 6-D pose perturbations from a zero-mean Gaussian with a preset variance.
3. Shrink the target | For each scan point, keep only its nearest map points (KNN), once per scan.
4. Per-particle ICP terms | Each particle transforms the scan, finds matches, and computes its gradient `b` and Hessian `H`.
5. SVN update | Mix gradients across particles with a kernel, add repulsion, precondition with the Hessian, move.
6. Stop early | Stop when the average step drops below a threshold, or after 100 iterations.
7. Output and fuse | Particle mean = pose correction; particle covariance = ICP noise for the Kalman filter.
```

The paper has no architecture figure; its Algorithm 1 is the pipeline, and the steps below follow it line by line.

### Step 1: Predict

**In:** the previous state. **Out:** a prior pose Ť and its covariance Σ̌ for the moment the new scan was taken.

The paper tests two modes. In LiDAR-only odometry (LO) the prior comes from a constant-velocity model: assume the robot keeps moving as it did between the last two scans. In LiDAR-inertial odometry (LIO) the IMU propagates the state, using the same IMU mechanization as LIO-EKF.

Why a prior is needed: ICP only converges from a nearby starting pose, and the particles of Step 2 are scattered around this prior. A better prior also means fewer iterations and, as the results show, fewer extreme uncertainty values.

### Step 2: Scatter particles

Each particle is a 6-vector

```
ξ = [x, y, z, θx, θy, θz]
```

a small translation (x, y, z) and a small rotation (θx, θy, θz, in axis-angle form) applied on top of the prior pose. Particle k stands for the candidate pose Ť·exp(ξₖ).

K particles are drawn from a zero-mean Gaussian with a preset variance (Algorithm 1, line 1). The paper uses K = 30 in all experiments and does not give the value of this initial variance. The particles are the method's "guesses" about the true pose correction; everything that follows moves these 30 guesses.

### Step 3: Shrink the target

**In:** the scan P and the map Q. **Out:** for each scan point pₙ, a small set Qₙ of nearby map points.

Between consecutive scans the pose changes little, so most of the map is irrelevant. One K-nearest-neighbor (KNN) query per scan point selects the map points that stay the target for all iterations (Algorithm 1, lines 2–4). Inside the loop, each particle searches its matches only in Qₙ, which is far cheaper than searching the whole map 30 particles × up to 100 iterations.

This replaces Stein ICP's random mini-batches. The paper says it "ensures higher variational inference quality while significantly reducing computational cost". Our reading of why quality improves: with mini-batches every iteration sees a different random subset, so the gradient is noisy; here every iteration sees the same points. The number of neighbors kept is not given. The introduction also mentions voxel-based point sampling without further detail.

### Step 4: Per-particle ICP terms

This step is ordinary ICP math, done once for every particle in parallel.

**The residual.** For one particle with rotation R and translation p, scan point n is moved into the map and compared with its match:

```
eₙ = (R · pₙ + p) − qₙ
```

eₙ is a 3-vector: how far the transformed scan point still is from its map point. The cost is the sum of squared residuals, L(ξ) = Σ ‖eₙ‖² (the paper's Eq. 9).

**The perturbation.** To improve the pose we ask how L changes when the pose is nudged by a small Δξ. The paper applies the nudge on the right:

```
T̂ = T̄ · exp(Δξ)
```

T̄ is the current pose of the particle and T̂ the improved one. "On the right" means the nudge is expressed in the sensor's own frame rather than the map frame. The authors say this decouples translation and rotation better than the more common left-hand form and is numerically more stable "under large initial translations or when handling distant points". The intuition: with a left-hand nudge, a tiny rotation is applied about the map origin, so a robot 200 m from the origin swings by a large distance; with a right-hand nudge the rotation is about the sensor itself.

**Jacobian, gradient, Hessian.** For every point the paper computes (Eq. 13)

```
Jₙ = ∂eₙ / ∂ξ        a 3×6 matrix
bₙ = −Jₙᵀ · eₙ        a 6-vector
Hₙ = Jₙᵀ · Jₙ         a 6×6 matrix
```

and sums over all points: b = Σ bₙ, H = Σ Hₙ (Eq. 12).

- Jₙ, the **Jacobian**, says how the residual of point n moves when the pose is nudged in each of the six directions. Its translation part is just the rotation R: shifting the pose shifts every point by the same amount. Its rotation part depends on where the point is: a point far from the sensor swings a long way for a small rotation, so far points constrain rotation strongly.
- b, the **gradient**, is the direction in the six pose coordinates that reduces the cost fastest.
- H, the **Hessian** (in its Gauss–Newton approximation JᵀJ), is the curvature of the cost: large in directions the scene constrains well, close to zero in directions it does not.

Ordinary ICP would now solve H · Δξ = b and be done. A small example shows what H looks like in a corridor.

Toy numbers for illustration, not from the paper. Take 1,000 matched points on two walls that run along x. With true nearest-point matching, sliding the scan along a smooth wall barely changes any residual, while moving it sideways changes every residual one for one. In those two directions the Hessian is then roughly

```
H ≈ [ 2      0   ]     (along the corridor: almost no curvature)
    [ 0    1000  ]     (across the corridor: strong curvature)
```

A Hessian-based covariance is built from H⁻¹, so it does report a much larger variance along x than across. Its weakness is that it evaluates this at one pose, assuming the matches are correct and the cost is a perfect bowl. SVN-ICP reuses the same H, but as a step-size guide for 30 particles that each redo their own matching.

### Step 5: SVN update

This is where particles talk to each other. Three quantities are computed for particle k.

**(a) The kernel: who is my neighbor?**

```
k(ξₗ, ξₖ) = exp( −‖ξₗ − ξₖ‖² / h )
```

This is an RBF (radial basis function) kernel with bandwidth h. It is 1 when particles l and k coincide and falls toward 0 as they move apart. (As printed in the paper the minus sign is missing; an RBF kernel needs it, so we read that as a typo. The value of h is not given.)

Toy numbers for illustration, not from the paper. With h = 0.01, two particles 0.05 apart give k = exp(−0.0025 / 0.01) ≈ 0.78: close neighbors. Two particles 0.2 apart give exp(−4) ≈ 0.02: practically strangers.

**(b) The SVGD direction: attraction plus repulsion** (Eq. 17)

```
φ(ξₖ) = (1/K) · Σₗ [ k(ξₗ, ξₖ) · b  +  ∇k(ξₗ, ξₖ) ]
```

The sum runs over all K particles l.

- The first term is **attraction**: the ICP gradient b, weighted by the kernel. Each particle is steered not only by its own gradient but by a kernel-weighted average over its neighbors, which smooths out the noise of individual matchings. (The paper prints the gradient as b(ξₖ); in the standard SVGD formula, and in the paper's own Eq. 7, the gradient is the one evaluated at the neighbor ξₗ. We have not checked the released code for which is implemented.)
- The second term is **repulsion**: the gradient of the kernel with respect to the neighbor's position. For the RBF kernel it equals (2/h) · (ξₖ − ξₗ) · k(ξₗ, ξₖ), a vector pointing from particle l to particle k. So every neighbor pushes particle k directly away from itself, strongly when they are close and not at all when they are far.

Without the repulsion all particles would slide to the same minimum and their spread would be zero: 30 copies of plain ICP. With it, the particles settle where attraction and repulsion balance, and that balance point depends on how steep the cost is in each direction. In theory (the paper's Eqs. 2–7) this update is the direction that reduces the KL divergence between the particle distribution and the true posterior the fastest.

**(c) The SVN Hessian and the Newton step** (Eqs. 16 and 18)

```
H̃(ξₖ) = (1/K) · Σₗ [ H · k(ξₗ, ξₖ)²  +  ∇k · ∇kᵀ ]

ξₖ ← ξₖ + H̃⁻¹ · φ(ξₖ)
```

H̃ is a kernel-weighted average of the ICP Hessians, plus a curvature term that comes from the repulsion (∇k·∇kᵀ is a 6×6 matrix built from the kernel gradient). The particle then moves by H̃⁻¹·φ with step size 1. SVGD would instead move by ϵ·φ with a hand-chosen small step size ϵ.

Why the Hessian helps: a tiny example. Toy numbers for illustration, not from the paper. Let the cost be ½·(1·x² + 100·y²): flat along x (the corridor), steep along y. A particle sits at (x, y) = (1.0, 0.1). The downhill direction is (−1, −10).

- **Gradient step, step size 0.02.** y moves by −0.2 and lands at −0.1: it has jumped to the opposite wall of the valley. x moves by only −0.02 to 0.98. The next step jumps back. This is the zig-zag, and after 50 steps x is still at 0.36. A smaller step size stops the bouncing but makes x even slower.
- **Newton step.** Divide each component by its curvature: (−1/1, −10/100) = (−1.0, −0.1). The particle lands on (0, 0) in one step.

Real ICP is not a perfect quadratic, because the matches change as the particles move, so SVN needs tens of iterations rather than one. But the principle is the same: the step is automatically long along the corridor and short across it, with no step size to tune. The paper also notes that its SVGD baseline is run with the Adam optimizer, which already adapts step sizes and is why SVGD does reasonably well in well-structured scenes.

All of this (matching, Jacobians, kernel sums, 6×6 solves) runs in parallel over particles and points on the GPU.

### Step 6: Stop early

After every iteration the method averages the step size over the particles:

```
(1/K) · Σₖ ‖Δξₖ‖  <  ϵ     →  stop
```

If the particles have practically stopped moving, further iterations are wasted time. Otherwise the loop ends at 100 iterations. The value of ϵ is not given in the text; in Figure 3(e) (shown in the worked example) the black threshold line sits near the 0.0005 tick, read off the plot.

Early stopping only helps a method that actually settles. On Long Corridor with 30 particles SVN stops after 65 iterations on average, while SVGD uses 99 of the 100 allowed: it "often fails to meet the early-stopping criterion".

### Step 7: Output and fuse

**From particles to a pose and a covariance** (Algorithm 1, lines 23–24):

```
ξ̄     = (1/K) · Σₖ ξₖ                          mean perturbation
Σ̄icp  = (1/K) · Σₖ (ξₖ − ξ̄)(ξₖ − ξ̄)ᵀ          sample covariance, 6×6
T̂     = Ť · exp(ξ̄)                             final pose
```

Toy numbers for illustration, not from the paper. Five particles end with along-corridor offsets of −0.3, −0.1, 0, 0.1 and 0.3 m, and across-corridor offsets of −0.02, −0.01, 0, 0.01 and 0.02 m. Both means are 0. The variance along is (0.09 + 0.01 + 0 + 0.01 + 0.09) / 5 = 0.04 m², so σ = 0.20 m. The variance across is 0.0002 m², so σ ≈ 0.014 m. The covariance says "20 cm of doubt along the corridor, 1.4 cm across", which is the message the filter needs.

The covariance is then moved from the sensor frame into the global frame with the adjoint of the prior pose (Ad is the 6×6 matrix that converts a small motion from one frame to another). In LiDAR-only mode the posterior covariance is Σ̂ = Σ̌ + Ad·Σ̄icp·Adᵀ: the prior uncertainty plus the rotated ICP uncertainty.

**The Kalman filter around it.** To show that the covariance is useful, the authors build a deliberately simple LiDAR-inertial odometry. The state is pose, velocity, accelerometer bias and gyroscope bias, defined at the IMU center. The filter works on a 15-dimensional error state (3 each for position, velocity, orientation and the two biases). The IMU propagates the state and its covariance Σ̌ between scans. ICP then delivers the correction ξ̄ and its covariance, and the update is (Eq. 21)

```
Kg = Σ̌ · Cᵀ · ( C · Σ̌ · Cᵀ + Σ̄icp )⁻¹
Δx = Kg · ξ̄
```

- C is a 6×15 matrix of zeros and ones that picks position and orientation out of the 15 error states, because those are what ICP measures.
- C·Σ̌·Cᵀ is therefore the filter's own uncertainty about the pose, P for short.
- Kg, the **Kalman gain**, is roughly P / (P + Σ̄icp): the share of the ICP correction that is accepted.
- Δx is the correction applied to all 15 states, including velocity and biases.

In words: when Σ̄icp grows in some direction, the gain in that direction shrinks and the IMU prediction wins. Note what ξ̄ is here: SVN-ICP started from the IMU prediction, so its mean perturbation is directly "measurement minus prediction", the quantity a Kalman filter calls the innovation.

This is **loosely coupled** fusion: the filter fuses ICP's finished pose, whereas tightly coupled systems such as FAST-LIO2 feed in every point residual. The baseline "KF-fix" is the same filter with a constant ICP noise, variance 1e-4 for position and 1e-5 for rotation, which the paper calls commonly used values.

**Settings in one place.**

| Item | Value |
|---|---|
| Particles K | 30 in all experiments (5–10 suggested for online use) |
| Maximum iterations | 100 |
| SVN step size | 1 |
| Kernel | RBF with bandwidth h (value not given) |
| Initial particle variance, stop threshold ϵ, KNN size | Not given |
| Fixed-noise baseline | Variance 1e-4 (position), 1e-5 (rotation) |
| Hardware | Intel i7-8086K, 32 GB RAM, NVIDIA GTX 1080 Ti |
| Software | C++, ROS2, LibTorch for GPU math |

## Worked example

**Part 1. Why the covariance matters.** Toy numbers for illustration, not from the paper. In one dimension the Kalman gain is K = P / (P + R), with P the variance of the IMU prediction and R the variance of the ICP measurement.

| Situation | P (m²) | R the filter believes (m²) | Gain K | What happens |
|---|---|---|---|---|
| Room with corners, R is right | 0.04 | 0.01 | 0.80 | Follows ICP. Correct. |
| Corridor axis, R still fixed | 0.04 | 0.01 | 0.80 | Follows ICP while it slides. Wrong. |
| Corridor axis, R estimated | 0.04 | 1.0 | 0.04 | Follows the IMU. Correct. |

The filter is the same in all three rows; only R changed. SVN-ICP's job is to deliver the third row's R at the right moment. With the paper's actual fixed value for position, R = 1e-4 m², the gain in this toy would be 0.04 / 0.0401 ≈ 0.998: the filter would follow ICP almost blindly, whatever the scene.

**Part 2. Long Corridor, from the paper.** An RC car drives 280.1 s through connected corridors and returns the same way (the map is Figure 1(a) in *The problem*). The three panels below share one time axis, 0 to 280 s, printed under the last one. All values in this part are read off the plots.

![Figure 1, panel (b). Translation. Shaded bands are the estimated 3σ for x (green), y (orange) and z (purple); dots are the actual errors. The green x band is by far the widest. The gray bars mark the two passes through the corner. (From the paper.)](fig6.jpg)

Look at the green band in panel (b). In the straight sections it reaches roughly ±0.3 to ±0.6 m, while the purple z band stays around ±0.1 to ±0.25 m and the orange y band is mostly hidden behind the others. That is the corridor: along-track position is weakly constrained, the rest is not. The dots (real errors) stay inside the bands, which the paper states explicitly.

![Figure 1, panel (c). Rotation, same layout: 3σ bands for roll (green), pitch (orange) and yaw (purple), and error dots. The yaw band swells at the gray bars; the roll band is wide for most of the run. (From the paper.)](fig7.jpg)

In panel (c) the purple yaw band is narrow in the straight corridor, where two long parallel walls pin the heading, and swells near the gray bars, where the car turns the corner between the two corridors. The green roll band is wide (it reaches the ±0.05 rad edge of the plot) for much of the run; the paper does not comment on this.

![Figure 1, panel (d). The Kalman gain computed from those covariances, smoothed. Green: gain for x. Purple: gain for yaw. High values mean the filter follows ICP; low values mean it follows the IMU. Watch the two deep purple dips next to the gray bars. (From the paper.)](fig8.jpg)

| Where | What the particles report | What the filter does |
|---|---|---|
| Inside a straight corridor | 3σ in x grows to roughly ±0.5 m; y and z stay narrow | x gain around 0.5–0.6: the IMU carries much of the forward motion |
| Corner where two corridors meet (about 93–105 s, again about 175–188 s) | The yaw band widens | The yaw gain falls from about 0.8 to about 0.2 |
| Start and end of the run | The bands narrow | Both gains are at their highest (yaw above 0.9) |

The profile is also mirrored in time ("symmetric distribution shape" in panel (b)). Our reading: the car passes the same places in reverse order, so the uncertainty follows the place, as a real geometric effect should. If the bands were an artifact of the optimizer, there would be no reason for them to repeat on the way back.

**Part 3. One scan under the microscope.** Now zoom into a single scan, frame 1136 of the same run, and watch the particles themselves.

![Figure 3 (a–d). Particles of one corridor scan at iterations 1, 25, 75 and 100. Axes: Δx (along the corridor, 0.1–1 m) and Δy (±0.06 m and a little beyond). Green: SVN particles; purple: SVGD particles; red star: ground truth; crosses: the two estimates (particle means). (From the paper.)](fig2.jpg)

- **Iteration 1 (panel a).** Both sets are scattered. Note the axes: the cloud spans tens of centimeters in Δx but only a few centimeters in Δy. That stretched shape is the corridor. The plot is drawn with very different scales on the two axes, so the cloud looks round on paper while it is in fact several times longer than it is wide.
- **Iteration 25 (panel b).** The SVN estimate (green cross) sits next to the red star. The SVGD estimate (purple cross) is still roughly 0.1 m away in Δx (read off the plot). The paper says SVN converges "rapidly within the first 30 iterations".
- **Iteration 59.** All SVN particles have stabilized (figure annotation and text; the caption says "around the 75th").
- **Iterations 75 and 100 (panels c, d).** The green cloud no longer changes. SVGD particles are still moving at the limit of 100, although their mean is now close to the star too.

Notice what did *not* happen: the green particles did not collapse onto the star. They stay spread over roughly 0.2 to 0.9 m in Δx. That remaining spread is the answer the method was built to give.

![Figure 3 (e). Step size of every particle over the iterations. Green (SVN) drops quickly to the black early-stop threshold. Purple (SVGD) decays slowly, and the red box marks its zig-zag steps between iterations 40 and 100. (From the paper.)](fig4.jpg)

Figure 3(e) shows the same story as a curve per particle. The green bundle has collapsed onto the black threshold line by about iteration 30 to 60. The purple bundle is still above it at iteration 100, and inside the red box individual purple lines go up and down: the step sizes oscillate because the particles bounce across the valley, as in the toy example of Step 5.

Over the whole sequence with 30 particles, SVN needs 65 iterations and 0.469 s per scan on average; SVGD needs 99 iterations and 0.611 s.

## Results

**Setup.** Two public datasets. SubT-MRS: 11 sequences (five ground-robot runs, three simulated drone flights, one hand-held, one RC car, one legged robot), mostly mixed indoor environments. GEODE: six sequences (off-road, an uneven tunnel, a sailboat on waterways, stairs, a bridge). Metrics, computed with the evo package:

- **APE** (absolute pose error): distance of the estimated trajectory from ground truth, in meters. Lower is better.
- **RPE** (relative pose error): error of the motion over short segments, that is, local drift. Lower is better.
- **Runtime**: average processing time per LiDAR scan.

The methods fall into three groups. "System" entries are cascaded multi-method pipelines, often tuned with loop closures for a competition; their numbers and LIO-EKF's are copied from the SubT-MRS benchmark paper. "Odom" entries are pure LiDAR or LiDAR-inertial odometry. The authors' own four are: **SVGD-ICP** (their stronger version of Stein ICP: the SVN-ICP pipeline with SVGD updates), **SVN-ICP** (LiDAR-only), **SVN-ICP+KF-fix** (Kalman filter with fixed ICP noise) and **SVN-ICP+KF** (Kalman filter with the estimated noise). A dash means the method failed over several runs or had an APE above 100 m.

**SubT-MRS, averages and runtime**

| Method | Avg. APE / RPE (m) | Time per scan (s) |
|---|---|---|
| Liu et al. (system) | 0.588 / 0.091 | 51.31 |
| Weitong et al. (system) | 0.663 / 0.097 | 0.125 |
| Kim et al. (system) | 3.825 / 0.219 | 0.268 |
| LIO-EKF | 4.312 / 0.186 | 0.006 |
| KISS-ICP (LiDAR-only) | – | 0.005 |
| GenZ-ICP (LiDAR-only) | – | 0.042 |
| Stein ICP, original | – | 0.935 |
| SVGD-ICP | – | 0.669 |
| SVN-ICP | – | 0.483 |
| SVN-ICP+KF-fix | 2.995 / 0.055 | 0.568 |
| **SVN-ICP+KF** | **1.369 / 0.046** | 0.515 |

An average is only printed for methods that complete all 11 sequences. By our check the averages of the copied rows differ from the mean of their 11 printed columns (for example LIO-EKF: mean of the columns 4.58 m, printed 4.312 m), probably because the benchmark averaged over a different set of sequences, so compare those loosely. The two KF rows do match their columns.

**LiDAR-only odometry, APE (m) per sequence**

| Sequence | KISS-ICP / GenZ-ICP | SVGD-ICP / SVN-ICP |
|---|---|---|
| Urban (ground robot) | 13.16 / 0.600 | 0.562 / 0.551 |
| Tunnel | 7.739 / 0.101 | 0.077 / 0.110 |
| Cave | 26.90 / 0.564 | 0.764 / 0.562 |
| Nuclear1 | 0.143 / 0.555 | 0.141 / 0.131 |
| Nuclear2 | 31.13 / – | – / – |
| Factory (drone, simulated) | – / – | – / – |
| Ocean (drone, simulated) | – / – | 22.57 / 21.97 |
| Sewerage (drone, simulated) | – / – | 20.88 / 20.42 |
| Laurel Caverns (hand-held) | 31.57 / 0.399 | 16.79 / 8.911 |
| Long Corridor (RC car) | 6.204 / 1.746 | 1.334 / 1.321 |
| Multi Floor (legged) | 15.41 / 20.49 | 14.89 / 11.15 |

The original Stein ICP completes only Urban, with 23.26 m.

**With an IMU, APE (m) per sequence**

| Sequence | LIO-EKF | KF-fix → KF (ours) | Best "system" |
|---|---|---|---|
| Urban | 1.060 | 2.365 → 0.478 | 0.260 |
| Tunnel | 0.220 | 0.081 → 0.085 | 0.092 |
| Cave | 0.750 | 5.260 → 0.532 | 0.617 |
| Nuclear1 | 0.470 | 0.058 → 0.059 | 0.120 |
| Nuclear2 | 0.620 | 0.464 → 0.441 | 0.222 |
| Factory (drone) | 4.920 | 4.570 → 4.836 | 0.889 |
| Ocean (drone) | 0.280 | 1.173 → 0.047 | 0.757 |
| Sewerage (drone) | 24.46 | 11.51 → 2.933 | 0.978 |
| Laurel Caverns (hand-held) | 9.140 | 5.197 → 4.089 | 0.279 |
| Long Corridor (RC car) | 2.990 | 1.567 → 0.650 | 1.254 |
| Multi Floor (legged) | 5.500 | 0.692 → 0.911 | 0.401 |

"Best system" is the lowest APE among the four system rows for that sequence (our selection from the paper's table).

**GEODE, APE (m)**

| Method | Offroad1 | Uneven Tunnel5 | Waterway Short |
|---|---|---|---|
| LIO-SAM (system) | 0.23 | 0.16 | – |
| LVI-SAM (system) | – | 0.30 | – |
| R3LIVE (system) | – | 11.44 | 4.80 |
| RELEAD (system) | 0.22 | 0.17 | 8.5 |
| FAST-LIO2 | 0.18 | 0.19 | 10.27 |
| DLIO | 0.23 | 0.13 | 2.59 |
| GenZ-ICP | – | 0.11 | – |
| SVGD-ICP | 7.06 | 0.14 | 1.80 |
| SVN-ICP | 0.25 | 0.15 | 2.97 |
| SVN-ICP+KF-fix | 0.13 | 0.22 | 1.82 |
| **SVN-ICP+KF** | 0.12 | 0.21 | 1.28 |

| Method | Waterway Long | Stair | Bridge1 |
|---|---|---|---|
| LIO-SAM (system) | – | 6.30 | – |
| LVI-SAM (system) | – | – | – |
| R3LIVE (system) | – | 4.54 | – |
| RELEAD (system) | 67.40 | 0.57 | – |
| FAST-LIO2 | 70.26 | 4.69 | – |
| DLIO | 68.04 | 4.89 | – |
| GenZ-ICP | – | – | – |
| SVGD-ICP | 39.28 | 10.1 | – |
| SVN-ICP | 29.86 | 7.90 | 92.23 |
| SVN-ICP+KF-fix | 36.80 | 2.89 | 45.08 |
| **SVN-ICP+KF** | 15.58 | 2.80 | 44.27 |

**Is the covariance honest?** On Long Corridor the authors build a pseudo-true distribution from 1,000 Monte Carlo ICP samples, following the COV-3D paper. Two measures compare each method's covariance against it:

- **NNE** (normalized norm error): the actual error divided by the predicted uncertainty. About 1 is consistent. Far above 1 means overconfident: the errors are much larger than the covariance claims. Below 1 means somewhat conservative.
- **KL divergence**: a distance between the estimated distribution and the Monte Carlo one. 0 means identical; lower is better.

Values are translation / rotation.

| Covariance from | NNE | KL |
|---|---|---|
| Censi (Hessian) | 126.5 / 565.4 | 1.2e5 / 5.8e5 |
| COV-3D (closed form) | 1.486 / 2.292 | 62.21 / 6.3e3 |
| SVGD-ICP | 1.288 / 1.284 | 2.067 / 272.9 |
| SVN-ICP | 1.281 / 1.855 | 1.996 / 93.36 |
| Filter, fixed noise | 27.56 / 19.02 | 1.2e3 / 1.1e3 |
| Filter, estimated noise | 1.196 / 1.559 | 2.181 / 25.37 |

The paper prints a second version of the table in which the most unstable Monte Carlo estimates are removed with a 90th-percentile cut-off:

| Covariance from | NNE (with cut-off) | KL (with cut-off) |
|---|---|---|
| Censi (Hessian) | 101.2 / 336.6 | 1.0e5 / 2.8e5 |
| COV-3D (closed form) | 1.088 / 1.644 | 12.68 / 385.8 |
| SVGD-ICP | 0.997 / 0.637 | 1.580 / 79.10 |
| SVN-ICP | 0.995 / 0.852 | 1.532 / 41.72 |
| Filter, fixed noise | 15.90 / 9.004 | 590.7 / 465.0 |
| Filter, estimated noise | 0.939 / 0.675 | 1.713 / 10.06 |

**How many particles?** Long Corridor, LiDAR-only, KL and NNE with the cut-off, translation / rotation. Runtime counts Algorithm 1 only, without pre- and post-processing. K = 1 is a single particle with no neighbors to repel, so it has no covariance.

| K | SVGD-ICP: APE m / time s / iterations | SVN-ICP: APE m / time s / iterations |
|---|---|---|
| 1 | 1.165 / 0.486 / 96 | 1.205 / 0.251 / 33 |
| 5 | 1.267 / 0.500 / 98 | 1.256 / 0.337 / 56 |
| 10 | 1.484 / 0.667 / 99 | 1.270 / 0.369 / 65 |
| 30 | 1.324 / 0.611 / 99 | 1.321 / 0.469 / 65 |
| 50 | 1.378 / 0.771 / 99 | 1.268 / 0.519 / 64 |
| 100 | 1.349 / 1.209 / 96 | 1.383 / 0.691 / 62 |

| K | SVGD-ICP: KL / NNE | SVN-ICP: KL / NNE |
|---|---|---|
| 5 | 5.00, 928.5 / 1.30, 1.46 | 3.94, 1073 / 1.37, 1.76 |
| 10 | 1.59, 209 / 1.19, 1.03 | 1.58, 207 / 1.21, 1.22 |
| 30 | 1.58, 79.1 / 0.99, 0.64 | 1.53, 41.7 / 0.99, 0.85 |
| 50 | 1.62, 48.3 / 0.93, 0.58 | 1.58, 48.3 / 0.97, 0.77 |
| 100 | 1.66, 7.28 / 0.88, 0.53 | 1.60, 13.7 / 0.88, 0.70 |

![Figure 2. Distribution of the estimated 1σ in x over the Long Corridor run, for particle counts K = 5 to 100. Each violin: left (green) half SVN, right (purple) half SVGD; dashed lines are the medians, dots are extreme values. Last violin: SVN-ICP inside the filter. Note the two bulges, the long upper tails, and how little the shape changes with K. (From the paper.)](fig3.jpg)

How to read these numbers:

- **Estimated noise roughly halves the average error** (2.995 → 1.369 m). The gain is concentrated where LiDAR degrades: Ocean (1.173 → 0.047 m), Sewerage (11.51 → 2.933 m), Cave (5.260 → 0.532 m), Urban (2.365 → 0.478 m), Long Corridor (1.567 → 0.650 m).
- **It is not a win everywhere.** On Factory and Multi Floor the fixed noise is slightly better, and on Tunnel and Nuclear1 the two are practically equal. Where LiDAR is healthy, a small fixed covariance is already about right.
- **A simple filter with an honest covariance gets surprisingly far.** It beats the best competition system on 5 of the 11 sequences (Tunnel, Cave, Nuclear1, Ocean, Long Corridor) without loop closure. It loses clearly on Factory, Sewerage and Laurel Caverns.
- **LiDAR-only methods break on this benchmark.** KISS-ICP and GenZ-ICP fail on all three drone sequences, the original Stein ICP completes only Urban, and LiDAR-only SVN-ICP fails on Nuclear2 and Factory. The paper's explanation: LiDAR-only works for ground vehicles with smooth motion, while the aggressive motion of drones and hand-held devices needs the IMU. With the filter, SVN-ICP completes all 11.
- **SVGD vs SVN as odometry: close.** In structured scenes they are nearly equal (Tunnel 0.077 vs 0.110 m even favors SVGD). SVN is clearly better in the "mixed degradation" group: Laurel Caverns 16.79 vs 8.911 m, Multi Floor 14.89 vs 11.15 m.
- **GEODE is easier, so gains are smaller.** The exception is Waterway Long, 36.80 → 15.58 m, where FAST-LIO2, DLIO and RELEAD are at 67–70 m. On Stair (RELEAD 0.57 m) and Uneven Tunnel5 (GenZ-ICP 0.11 vs 0.21 m) a baseline wins; the authors suspect high IMU noise from the uneven tunnel floor. On Bridge1 (featureless, repetitive, high speed) 44.27 m is poor, but every baseline diverges.
- **The classic Hessian covariance is overconfident by two orders of magnitude** (NNE 126.5), and so is the filter with fixed noise (27.56). The particle methods are near 1. Between SVGD and SVN the picture is mixed: SVN has lower KL at K = 30, SVGD a rotation NNE closer to 1 without the cut-off and SVN with it. The comparison is also not on equal terms: Censi, COV-3D and the Monte Carlo reference are started from the ground-truth pose, while the particle methods start from an imperfect prediction.
- **More particles: better distribution, same pose.** KL falls as K grows (rotation KL for SVN: 1073 at K = 5, 41.7 at K = 30, 13.7 at K = 100), but APE does not improve; it stays within 1.2–1.4 m for every K.
- **Few particles are enough for fusion.** The shape in Figure 2 barely changes with K: the same two bulges and the same long tail. With 5 or 10 particles SVN takes 0.337 or 0.369 s per scan instead of 0.469 s, so the authors suggest 5 to 10 online. Figure 2 also shows that SVGD produces larger extreme values than SVN (the purple dots reach higher than the green ones in every violin), and that the filter version (last violin) has the shortest tail, which the paper credits to the IMU's accurate initial guess.

## Limitations

- **Not real time for a 10 Hz LiDAR.** About 0.5 s per scan on a desktop GPU (GTX 1080 Ti), against 0.005 s for KISS-ICP. Even a single particle takes 0.251 s, so the particles are not the only cost.
- **Loosely coupled and simple.** The authors admit the Kalman filter is basic and the map management naive. With aggressive motion in unstructured scenes (Laurel Caverns) or moving objects in degraded scenes (Urban Tunnel) the map gets corrupted. The covariance grows, but that alone cannot save the estimate; they say extra observations such as velocity and better map management are then essential.
- **Point-to-point ICP only, and a Gaussian summary.** No point-to-plane or GICP variant is tested. A particle set can represent several peaks and long tails, but only its mean and covariance reach the filter.
- **"No tuning" is relative.** The kernel bandwidth, the initial particle spread, the stop threshold and the IMU noise are still set by hand, and the first three are not reported. The paper itself calls realistic IMU noise "crucial" and lists "kernel parameterization" as ongoing work.
- **What sets the absolute scale of the spread is not discussed.** As printed, the attraction uses the raw ICP gradient with no sensor-noise term, so the balance against the repulsion, and with it the size of the covariance, depends on the bandwidth and on how many points are matched (our reading).
- **The uncertainty is validated on one sequence**, Long Corridor, against a Monte Carlo reference the authors call approximate.
- **The fixed-noise baseline is one setting.** If the values are in m² and rad², they mean a standard deviation of 1 cm and about 0.18°, which is very confident. A better-tuned constant might narrow the gap (our reading; not tested).
- **Small inconsistencies in the paper.** The Figure 3 caption says SVN converges "around the 75th iteration" while the figure and the text say the 59th; the SVGD-ICP APE on Long Corridor is 1.334 m in Table I and 1.324 m in Table IV; the text says the filter version "achieves the lowest error metrics" in the consistency table, but its translation KL (2.181) is higher than LiDAR-only SVN-ICP's (1.996).

## Questions you might have

**Q. All particles minimize the same ICP cost. Why don't they all end at the same pose?**
Because of the repulsion term. Each particle is pushed away from its neighbors with a force that grows as they get closer, so they can only settle where the pull of the cost and the push of the neighbors balance. In a steep direction the pull wins quickly and the particles stay close. In a flat direction there is hardly any pull, so they spread. In Stein variational theory this balance is what makes the particle set approximate the posterior distribution instead of its peak.

**Q. The inverse Hessian is free and also tells me which direction is weak. Why not use that?**
It gives the right *shape* in simple cases but the wrong *size*. In the paper's test the Censi covariance has an NNE of 126.5 for translation: real errors are about a hundred times larger than it claims. It looks only at the curvature at the final pose and assumes the point matches are correct. Each SVN particle redoes its own matching from a different pose, so errors that come from wrong matches or from the starting pose show up in the spread.

**Q. Is SVN more accurate than SVGD?**
Not really, and the paper says so. The pose error is "comparable ... across all particle counts", and in well-structured scenes the two are equal. The clear differences are convergence (65 vs 99 iterations, 0.469 vs 0.611 s at K = 30), no step size to tune, and better odometry in the mixed-degradation sequences. On the uncertainty metrics the winner changes with K and with the cut-off.

**Q. Does the IMU change the ICP covariance?**
The paper says the IMU noise settings do not influence SVN-ICP's uncertainty estimate; they only enter the Kalman gain through Σ̌. The IMU does help indirectly, because it gives the particles a better starting pose: in Figure 2 the filter version has a shorter tail. Also note that, unlike Stein ICP's Eq. 8, the SVN-ICP update as printed has no prior term in the gradient. Our reading is that the particle spread reflects the scan-to-map fit alone, and the prior is combined later by the filter.

**Q. Can this run in real time with fewer particles?**
With 5 particles SVN takes 0.337 s per scan on a GTX 1080 Ti, which is about 3 Hz, still short of a 10 Hz LiDAR. The paper suggests 5–10 particles for online use but does not demonstrate a real-time configuration. Options the paper does not test: a newer GPU, fewer points, a lower iteration cap, or running SVN-ICP only on some scans.

**Q. What if the scene has repeated structure, so two alignments are equally good?**
Then the true posterior has two peaks. Particles could in principle sit on both. But the particles start near the prior and each one follows its local cost, so they find the nearest peak; and the filter receives only a mean and a covariance, which cannot express "either here or there". The paper does not test this case; Bridge1, with its repetitive structure, is the sequence where accuracy is poor (44.27 m).

**Q. What do I need to run it myself?**
A LiDAR, optionally an IMU, a machine with an NVIDIA GPU, ROS2 and LibTorch, and the released C++ code. You must choose the IMU noise (the paper stresses this), and the code's values for the kernel bandwidth, the initial particle variance and the stop threshold, which the paper does not list.

## Practical lens

**Where it fits a parking stack.** AVM SLAM can use weighted GICP for alignment (Sensors 2023). The weights decide how much each **point** counts. SVN-ICP answers the next question: how much should the **whole alignment** count against wheel odometry and the IMU? A parking garage is full of the degeneracy this paper targets: long aisles, ramps, flat walls, and repeated pillars that produce several almost equally good alignments. A particle cloud can show that; a single Hessian cannot. For planning, a roughly honest covariance (NNE near 1) can gate the final maneuver: if the lateral and heading σ near the slot are below what the parking planner needs, go; if the cloud is stretched or has two peaks, slow down until more structure comes into view.

**What would break on a real car.**

- **Runtime.** 0.3–0.5 s per scan on a GTX 1080 Ti is too slow for a 10 Hz onboard loop. Five particles or keyframe-only use would be the first steps.
- **The cost function.** Point-to-point ICP on distorted AVM points is likely worse than weighted GICP. Better to keep GICP and wrap the SVN particles around its cost; the method only needs a gradient b and a Hessian H per particle, and GICP provides both.
- **Dynamic objects and repeated pillars.** The paper's own failure case is a degraded scene with moving objects, and a garage with cars pulling out is that case. With identical pillars the posterior can have peaks one pillar spacing apart; particles started near the prior only see the nearest one.
- **Low speed.** A parking car moves a few centimeters between scans. Wheel odometry is then very good over short distances, so the filter's own P is small and the gain is already low. The benefit of an estimated R may be smaller than in the paper's drone and RC-car runs (our reading).

**What you could try in a week.** Run the released code on a garage log with LiDAR and IMU. Plot the estimated σ along an aisle and on a ramp, and check whether it rises where ICP is known to slide. Check the mirror test of Figure 1 too: drive an aisle out and back and see whether the σ profile repeats. Then compare fixed and estimated ICP noise against a reference trajectory, with 30 and with 5 particles.

**Paper opportunity.** "SVN-GICP" with wheel odometry for parking: a particle-based uncertainty for weighted GICP, evaluated on AVM and LiDAR data in garages, with the estimated covariance used as the localization gate before the final parking maneuver. The paper has no GICP variant, uses the covariance only for the Kalman gain, and reduces the particle set to one Gaussian. A planner that reacts to "two possible poses, one pillar apart" would use what this paper leaves on the table.

## Key terms

- **ICP (Iterative Closest Point)**: alternately match points between a scan and a map and solve for the rigid motion that aligns them.
- **Degeneracy**: the scene does not constrain some pose direction (for example along a corridor), so ICP can slide in it.
- **Posterior**: the distribution of plausible poses given the scan; its width is the uncertainty.
- **SVGD (Stein variational gradient descent)**: moves a set of particles with gradient attraction plus kernel repulsion so that they approximate a distribution.
- **Stein Variational Newton (SVN)**: the same particles, but with a Hessian-preconditioned, Newton-type update.
- **RBF kernel**: a similarity score between two particles, 1 when they coincide and falling to 0 with distance; its bandwidth h sets what "near" means.
- **Kalman gain**: the weight a Kalman filter gives a measurement against its own prediction; it shrinks when the measurement covariance grows.
- **NNE (normalized norm error)**: estimation error divided by the predicted uncertainty; about 1 means the uncertainty is consistent.
