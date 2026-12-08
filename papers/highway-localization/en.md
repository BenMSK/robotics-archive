> **TL;DR** This is Bot Auto's localization system for autonomous trucks on US highways. Its LiDAR localizer scores 8,000 candidate poses on a GPU against two maps at once, a 3D geometry map and a 2D road-intensity map, so that when road work changes the lane markings or mowing changes the terrain, the other cue still holds. A second filter, driven by steering and acceleration commands, gives a smooth yaw rate about 100 ms earlier than a low-pass filter. On 23 hard highway clips it fails none, while Apollo fails 11 and Autoware 4.

| At a glance | |
|---|---|
| **Task** | Map-based localization of a heavy truck at up to 120 km/h on US interstates, without relying on GNSS |
| **Input → output** | Four 128-line LiDARs + IMU + steering/acceleration commands + prebuilt maps → smooth, low-lag position, velocity and attitude |
| **Core idea** | Score sampled poses with two separate likelihoods (3D geometry via NDT, 2D road texture via intensity) and add them; then filter with a vehicle model driven by control commands |
| **Tested on** | 48 mapping/test clip pairs, 163 km in Texas: 9 urban, 16 typical highway, 23 challenging (repavement, mowing, occlusion) |
| **Headline result** | 0 failed challenging clips, against 11 for Apollo and 4 for Autoware; 46 ms per scan on an RTX 4090 |
| **Code** | No code. The dataset "will be made publicly available" on the Bot Auto website (bot.auto); not yet public in the arXiv version |

## Why this paper

Most localization papers and benchmarks are urban. This one is written from a fleet's logbook: more than a million kilometers of road testing with autonomous trucks, sorted into what breaks on highways and what fixed it.

![Figure 1. The test truck. Four long-range 128-line spinning LiDARs (two on the roof bar, two on the side panels), plus two IMUs and two vehicle control units inside the cab, for redundancy. (From the paper.)](fig1.jpg)

A highway sounds easy. For localization it is hard in a quiet way: for kilometers the only texture is lane paint and the only 3D structure is the grass bank. Change either and the map no longer matches. Trucks in the next lane hide what little structure there is. And at 120 km/h the controller needs a yaw rate that is both clean and on time.

Two lessons carry beyond trucks. First, split the environment into **geometry** and **texture** and give each its own likelihood, because real changes usually hit only one of them. Second, localization is part of the control loop: a late answer can be as harmful as a wrong one. The paper is also a compact tour of what a deployable localizer contains.

## Before you read

- **Map-based localization.** The vehicle does not build a map while driving. It compares each LiDAR scan with a map built earlier and asks "where must I be for the scan to fit?" The method is only as good as the agreement between map and world, which is why this paper spends so much effort on keeping maps fresh.
- **NDT (Normal Distributions Transform).** The map is cut into voxels, and each voxel stores the mean and covariance of the points that fell into it: a small 3D Gaussian. A scan point that lands near a voxel's mean scores well. A flat patch of road gives a Gaussian that is thin in height and wide along the surface, so it constrains height strongly and sideways position hardly at all. NDT captures shape: ground, slopes, barriers, bridges.
- **LiDAR intensity.** Every return also has a strength. Paint reflects much more than asphalt, so a top-down grid of intensity looks like a grey photo of the road with bright lane markings. It captures texture that geometry cannot see: a painted line has no height.
- **Likelihood, and turning it into a distribution.** A likelihood says how well a candidate pose explains the measurement. Independent cues multiply, so their logarithms add. If you score many candidate poses, exponentiate and normalize, you get a probability for each; the spread of those probabilities is an honest uncertainty. A cue that cannot tell poses apart gives all of them nearly the same score, and so leaves the ranking to the other cue.
- **INS and ESKF.** An inertial navigation system (INS) integrates IMU readings into position, velocity and attitude. It is smooth and fast but drifts. An error-state Kalman filter (ESKF) lets the INS run and estimates only its small, slowly growing error, which it corrects whenever a LiDAR pose arrives.

## The problem

The authors sort the highway failure modes into four groups, from more than a million kilometers of testing.

| Challenge | What happens | What it breaks |
|---|---|---|
| Homogeneous scenes that change | On some stretches lane markings are the only texture and terrain is the only 3D structure. Repavement moves or replaces markings; mowing lowers roadside grass by as much as 1 m | Map and scan disagree over long distances |
| Heavy occlusion | Large trucks alongside block the LiDAR, worst when the ego truck is "sandwiched" between two | Little geometry left to match |
| Degraded GNSS | Sparse RTK service and weak mobile coverage | GNSS fails sporadically |
| Strict downstream needs | At 120 km/h, tracking is very sensitive to yaw-rate noise and delay | With more than 100 ms of yaw-rate delay the closed loop has little stability margin and can oscillate |

Existing systems lean on one cue.

| System | Main cue | Weak point on highways |
|---|---|---|
| Autoware | Geometry (an NDT variant against a dense point cloud map) | Mowing and two-sided occlusion; a dense map is impractical for 400 km+ routes |
| Apollo | Texture (2D intensity map, plus a weak 2D elevation map) | Repavement; lane markings carry little longitudinal information |
| Lane-marking methods | Texture | Repavement |

The accuracy requirement is also unusual. The paper does not rank methods by average error. It defines pass/fail thresholds from the product: **lateral error ≤ 20 cm** (set by standard lane width and truck width), **longitudinal ≤ 50 cm** and **yaw ≤ 0.3°**. The last two come from object detection: a larger error can assign a detected vehicle to the wrong lane of the HD map.

Figure 4 of the paper shows the failure modes directly. Its first three rows are below, split into the scene (Figure 4 left part) and the resulting pose distributions (right part).

![Figure 4 (a–c), left part. (a) An urban road: camera (a1), LiDAR coloured by height (a2), LiDAR intensity from above (a3); both geometry and texture are rich. (b) A repavement: Botts' dots at mapping time (b1, b2) replaced by painted lines (b3, b4). (c) Painted markings shifted both sideways and along the road; in (c3) red is the map and green is today. (From the paper.)](fig2.jpg)

![Figure 4 (a–c), right part. One frame's pose distribution for each case (rows a, b, c from top). Each panel spans ±0.5 m lateral (horizontal) and ±1.0 m longitudinal (vertical); one bright cell means a confident estimate. Left column: the fused localizer ("ours"); middle: NDT only; right: intensity only. In (b) and (c) the intensity-only distribution smears along the road, and in (c) it is also off-centre, while NDT stays sharp. (From the paper.)](fig3.jpg)

## Key idea

1. **Dual-likelihood LiDAR localizer.** Do not run one registration. Score every candidate pose under two separate models, one for 3D geometry and one for road texture, and add the two log-likelihoods. When one model becomes flat or biased, the other decides.
2. **Control EKF.** Add a small filter whose prediction step uses the truck's steering and acceleration **commands**. A command comes before the motion it causes, so the estimate can react without waiting for the IMU, and noise is removed without the lag of a low-pass filter.
3. **Fresh maps.** An automated, low-cost mapping and ground-truth pipeline rebuilds maps daily, so that map and world rarely disagree in both cues at once.

**An analogy.** You are finding your place on a long, straight country road with two kinds of clues: the shape of the land (a bridge, a slope, a barrier) and the paint on the road. After the road crew repaints, the shape is still right. After the farmer mows the verge, the paint is still right. Someone who uses both, and notices which clue has become vague, is rarely lost. Someone who uses only one is lost on the day that clue changes.

| | Single-cue localizer | This paper |
|---|---|---|
| Matching | One optimization, one answer | 8,000 sampled poses, each scored twice |
| Environment change | Fails when its cue changes | The other cue takes over |
| Output | A pose (covariance often a tuned constant) | A pose and a covariance from the sample weights |
| Yaw rate for control | Filter output, low-passed (late) | Predicted with commands (smooth and earlier) |
| Maps | Updated occasionally | Rebuilt daily by an automated factor-graph pipeline |

## How it works

The online pipeline, run for every LiDAR frame:

```flow
1. Predict with the INS | The INS integrates the IMU at 100 Hz; the ESKF prediction is the prior pose.
2. Fix z, pitch, roll | A short NDT optimization aligns the scan with the ground of the map.
3. Sample poses and points | 8,000 poses around the prior in x, y and yaw; 5,000 points for NDT and 30,000 for intensity.
4. Score twice | NDT log-likelihood plus intensity log-likelihood for every pose, in parallel on the GPU.
5. Weights, mean, covariance | Scores become weights; the weighted mean and covariance are the LiDAR measurement.
6. ESKF update | Fuse that measurement at 10 Hz with the INS prediction.
7. Control EKF | Filter the ESKF output with a truck model driven by steering and acceleration commands.
```

![Figure 2. System overview. Red = hardware, yellow = maps, green = algorithms. The IMU feeds the INS, whose PVA (position, velocity, attitude) prediction enters the error-state Kalman filter. The LiDAR localizer (three blocks: NDT optimizer, NDT localizer, intensity localizer) reads the two maps and sends a PVA measurement. The Control EKF takes the ESKF output plus the acceleration and steering commands from the vehicle control unit (VCU) and produces the final output. (From the paper.)](fig4.jpg)

In Figure 2, two estimators run in a chain: the ESKF is the accurate one, the Control EKF the smooth, timely one the controller reads. GNSS is absent: it is used **only for bootstrapping**, because it fails sporadically. Everything is in UTM coordinates (a flat, metric map projection).

**The two maps.** Both are built offline (Step 8). The **NDT map** cuts 3D space into 0.8 m cubes; each voxel stores the 3D mean and covariance of the LiDAR points inside. The **intensity map** is a horizontal 2D grid of 0.125 m cells; each cell stores the mean and variance of the intensities seen there. Neither stores raw points, which matters on routes longer than 400 km.

### Step 1: Predict with the INS

The ESKF state is x = (p, v, θ): position p and velocity v in UTM, and attitude θ as a rotation vector (R is the same attitude as a rotation matrix). The INS propagates a **nominal** state at 100 Hz:

```
p̂ₖ = pₖ₋₁ + vₖ₋₁ · Δt
v̂ₖ = vₖ₋₁ + (Rₖ₋₁ · ã + g) · Δt
R̂ₖ = Rₖ₋₁ · Exp(ω̃ · Δt)
```

ã and ω̃ are the IMU's acceleration and angular velocity in the body frame, g is gravity, Δt is the time step (0.01 s at 100 Hz), and Exp turns a small rotation vector into a rotation matrix. In words: move by the current velocity, change velocity by the measured acceleration rotated into the world (the accelerometer also feels gravity, which g removes), and turn by the measured rotation rate. IMU biases are assumed to be already corrected.

A truck at 30 m/s moves 0.30 m per INS step; at a yaw rate of 0.01 rad/s it turns 0.0001 rad per step. Small numbers, but they add up without bound, which is why the INS needs correcting.

The ESKF does not track x itself. It tracks the **error** δx = x − x̂ = (δp, δv, δθ) between the true and nominal states, which evolves as

```
δpₖ = δpₖ₋₁ + δvₖ₋₁ · Δt
δvₖ = δvₖ₋₁ − [(Rₖ₋₁ · ã) × δθₖ₋₁] · Δt
δθₖ = Exp(−ω̃ · Δt) · δθₖ₋₁
```

The middle line is the important one: an attitude error δθ tilts the measured acceleration, and the tilted part leaks into velocity. A numeric feel (our arithmetic, not from the paper): at constant speed the accelerometer reads about 9.81 m/s² upward. A roll error of 0.001 rad (0.06°) leaks 9.81 × 0.001 ≈ 0.01 m/s² sideways. After 10 s that is ½ · 0.01 · 10² ≈ 0.5 m of lateral drift, more than twice the 20 cm budget. So the LiDAR must correct attitude, not just position. The covariance of δx is propagated with the standard ESKF formulas, which the paper omits.

### Step 2: Fix z, pitch and roll

Sampling all six degrees of freedom on a grid would be far too expensive even on a GPU. But three of them are easy: the ground plane pins height (z), pitch and roll. So the localizer first runs a lightweight NDT optimization over those three only, starting from the ESKF prior (p̂, R̂). It takes the NDT point sample Z_NDT = {q₁, …, q_M}, and in each iteration k moves every point into UTM with the previous estimate, uⱼ = Rₖ₋₁·qⱼ + pₖ₋₁, looks up the voxel uⱼ falls in (mean μⱼ, covariance Σⱼ), and maximizes

```
− Σⱼ (R·qⱼ + p − μⱼ)ᵀ · Σⱼ⁻¹ · (R·qⱼ + p − μⱼ)        (Eq. 1)
```

over the z, pitch and roll parts of (p, R), with Levenberg–Marquardt (a damped Gauss–Newton solver). Each term is the squared distance from a point to its voxel's mean, measured in units of that voxel's spread (a Mahalanobis distance). The minus sign turns it into a log-likelihood: higher is better.

Why the ground fixes these three so well, in toy numbers (ours): a 0.1° pitch error moves a ground point 30 m ahead up or down by 30 × tan(0.1°) ≈ 5 cm. A road-surface voxel is thin in height, say σ = 2 cm, so that point costs (5/2)² ≈ 6 units, and thousands of ground points add up. The same 5 cm sideways shift costs almost nothing on a flat road, because the voxel is wide in that direction. Height and tilt are well constrained; x, y and yaw are not, and those are the three that get the expensive treatment next.

### Step 3: Sample poses and points

With z, pitch and roll fixed at the optimized pose (p\*, R\*), the localizer draws **N = 8,000 candidate poses** uniformly in x, y and yaw, with sampling ranges 0.5 m, 1.0 m and 0.5°. Figure 4 plots the result over ±0.5 m lateral and ±1.0 m longitudinal, so our reading is that x is lateral, y is longitudinal, and the ranges are half-widths. The authors call this a good balance between convergence radius (how wrong the prior may be) and sample efficiency.

How fine is that? If the 8,000 samples were a regular 20 × 20 × 20 grid (the paper does not say grid or random), the spacing would be 1.0 m / 20 = 5 cm laterally, 2.0 m / 20 = 10 cm longitudinally and 1.0° / 20 = 0.05° in yaw. Those are small compared with the 20 cm, 50 cm and 0.3° thresholds, and the weighted mean in Step 5 interpolates between samples anyway.

The raw cloud from four 128-line LiDARs is far too big to score 8,000 times, so it is downsampled twice, differently for each cue:

| Cue | What it captures | Downsampling | Points kept |
|---|---|---|---|
| NDT (geometry) | Large-scale shape: terrain, barriers, bridges | 1 m 3D voxel grid (sparse and uniform), then random selection | 5,000 |
| Intensity (texture) | Fine pattern on the road surface: paint, dots | 0.1 m 2D grid, then random selection | 30,000 |

Geometry is a macro-scale pattern, so a sparse, even spread of points is enough and avoids over-counting dense nearby surfaces. Texture is micro-scale, so it needs many more, much closer points. The workload is still large (our arithmetic): 8,000 poses × 35,000 points = 280 million voxel or cell lookups per frame, or 2.8 billion per second at 10 Hz. That is why the scoring runs on a GPU, and it explains the 46 ms runtime.

### Step 4: Score twice

For a candidate pose (p, R), each NDT point is moved into UTM, uⱼ = R·qⱼ + p, and scored against its voxel:

```
NDT log-likelihood  = − Σⱼ (uⱼ − μⱼ)ᵀ · Σⱼ⁻¹ · (uⱼ − μⱼ)        (Eq. 2)
```

This is Eq. 1 again, now evaluated (not optimized) for every one of the 8,000 poses. The intensity likelihood is "similar": the 3D voxel becomes a 2D cell, and the paper says it uses each cell's intensity mean and variance. Written out (our rendering, since the paper gives no formula), each point with intensity Iⱼ that lands in a cell with mean m and variance s² contributes −(Iⱼ − m)² / s².

The two are simply added: Lᵢ = NDT(poseᵢ) + Intensity(poseᵢ). No relative weight between the cues is reported.

Why this works, with toy numbers (ours, not the paper's):

- **Geometry along a flat road.** A voxel on a long guard rail has σ ≈ 5 cm across the rail and ≈ 50 cm along it. A point 10 cm off the mean across the rail costs (0.10/0.05)² = 4; the same 10 cm along the rail costs (0.10/0.50)² = 0.04. Rails and banks pin the lateral position; along the road, geometry needs things like a bridge or a sign gantry.
- **Texture across a lane line.** A paint cell has mean intensity 80 and s = 10; an asphalt cell has mean 20 and s = 5. A paint return (I = 78) that lands on a paint cell costs (78 − 80)²/100 = 0.04. Shift the pose 0.3 m sideways and it lands on asphalt: (78 − 20)²/25 ≈ 135. Lane lines are an excellent lateral cue. Along the road a continuous line looks the same everywhere, which is why texture gives long, smeared distributions in Figure 4.

### Step 5: Weights, mean and covariance

Algorithm 1 turns the 8,000 scores into a distribution, Probᵢ ∝ e^(−Lᵢ), normalizes it, and returns the weighted mean pose and its covariance W (computed "under Lie algebra", i.e. on small pose differences rather than on rotation matrices):

```
wᵢ = Probᵢ / Σₖ Probₖ
mean = Σᵢ wᵢ · poseᵢ
W    = Σᵢ wᵢ · (poseᵢ − mean)(poseᵢ − mean)ᵀ
```

In words: candidates that explain both cues well get most of the weight; the mean is their centre of mass, and W says how spread out they are in each direction.

Two details worth knowing:

- **The sign.** With L defined as a log-likelihood (Eq. 2, negative), e^(−L) would favour the worst poses. The paper must mean L as a cost (the positive sum of squared distances), so that Prob ∝ e^(−cost). Our reading; Algorithm 1 as printed is ambiguous.
- **Mean, not maximum.** The text calls the localizer a maximum-likelihood estimator that "outputs the pose with the maximum likelihood", but Algorithm 1 returns the weighted mean. With a single sharp peak the two coincide; with a smeared or two-peaked distribution they do not.

The covariance W is the real payoff. It is not a tuned constant: it is wide along the road when nothing distinguishes one longitudinal position from another, and narrow when something does. That is exactly the information the next filter needs.

### Step 6: ESKF update

The LiDAR localizer measures position and attitude: z = h(x) = (p, θ), with covariance W. The ESKF needs the Jacobian of h with respect to the error state:

```
H = ∂h(x̂ ⊕ δx) / ∂δx  at δx = 0

H = [ I₃   0₃   0₃         ]
    [ 0₃   0₃   J_r⁻¹(θ̂)  ]                                     (Eq. 7)
```

I₃ and 0₃ are 3 × 3 identity and zero blocks. The top row says a position error shows up one-to-one in the measured position; velocity is not measured. The bottom row needs J_r⁻¹(θ̂), the inverse right Jacobian of SO(3): it converts a small rotation error δθ applied to the nominal attitude into the change it causes in the rotation vector, since Log(Exp(θ̂)·Exp(δθ)) ≈ θ̂ + J_r⁻¹(θ̂)·δθ. For a small θ̂ it is close to the identity. The rest is the standard ESKF update: compute the gain, correct the error state, fold it into the nominal state, reset the error to zero.

Why the covariance from Step 5 matters, in toy numbers (ours): suppose the ESKF's own longitudinal uncertainty is (0.1 m)². If the localizer says its longitudinal covariance is (0.5 m)², the Kalman gain is 0.01 / (0.01 + 0.25) ≈ 0.04: the filter moves only 4% of the way toward the LiDAR's longitudinal answer and keeps trusting the INS. Laterally, with W = (0.03 m)², the gain is 0.01 / (0.01 + 0.0009) ≈ 0.92: the LiDAR wins. One measurement is trusted in one direction and discounted in another, automatically.

### Step 7: Control EKF

The ESKF output is accurate, but its yaw rate carries IMU noise (the grey curve in Figure 5, under Results). The controller cannot use it raw, and a low-pass filter makes it late. The Control EKF solves this with a vehicle model whose **inputs are the commands** the vehicle control unit sends. The model was found with SINDy (sparse identification of nonlinear dynamics: fit the data with as few candidate terms as possible) on normal driving data:

```
xₖ₊₁ = xₖ − vₖ · sin(φₖ) · Δt
yₖ₊₁ = yₖ + vₖ · cos(φₖ) · Δt
vₖ₊₁ = vₖ + aₖ · Δt
φₖ₊₁ = φₖ + rₖ · Δt
rₖ₊₁ = rₖ + [ (w₁/vₖ + w₂ · vₖ) · rₖ + w₃ · σ_cmd ] · Δt
aₖ₊₁ = aₖ + w₄ · (−aₖ + a_cmd) · Δt                                (Eq. 8)
```

(x, y) is the UTM position, v the speed, a the longitudinal acceleration, φ the yaw angle and r the yaw rate. The inputs are the commanded steering angle σ_cmd and commanded acceleration a_cmd. w₁ to w₄ are fitted constants (their values are not given). Line by line:

- **First four lines**: a plain kinematic model. Move along the heading, integrate acceleration into speed and yaw rate into heading. (From the signs, φ = 0 points along +y, i.e. north; our reading.)
- **Yaw-rate line**: the yaw rate relaxes at a speed-dependent rate (w₁/v + w₂·v) and is driven by the steering command (w₃·σ_cmd). This is the heart of the model: when the controller commands more steering, the predicted yaw rate starts to change in the same step, before the IMU feels anything.
- **Acceleration line**: the actual acceleration follows the command with a first-order lag, time constant 1/w₄. This captures the delay of the engine and chassis. Toy example: with w₄ = 2 s⁻¹, a step in a_cmd is 63% reached after 0.5 s.

Process noise is applied to the control inputs, and the ESKF output (PVA) serves as the EKF's measurement. The rest "follows directly from the standard textbook formulation". At 120 km/h (33.3 m/s), the roughly 100 ms of lag the paper reports saving is 3.3 m of road.

### Step 8: Offline maps and ground truth

Behind the online system sits an automated offline pipeline that does two jobs with one tool: build the maps, and produce ground-truth (GT) trajectories to validate every trip. Both are a factor graph solved with Ceres: poses are nodes, constraints are factors, and the maximum a posteriori trajectory is the solution of a nonlinear least-squares problem, roughly "minimize the sum of all squared factor errors".

```flow
8a. Record mapping trips | Several passes over the same road, so occlusion in one pass leaves no hole.
8b. Align them | Factor graph with LiDAR odometry, G-ICP loop closures between passes, and GNSS priors when available.
8c. Build maps and ground truth | Aligned clouds become the NDT and intensity maps; test trips are registered to the dense map for GT.
```

![Figure 3. The two factor graphs. (a) Localization ground truth for one test trip: each pose xᵢ gets a map-registration prior (red) from aligning its scan with the dense map, and consecutive poses are linked by LiDAR odometry (green). (b) Mapping: two trips A and B each get odometry factors and GNSS priors where available (yellow), and are tied together by loop closures (blue) where they see the same place. (From the paper.)](fig5.jpg)

- **Localization ground truth (Figure 3a).** Prior factors come from G-ICP registration of each onboard scan to the dense map; KISS-ICP odometry factors keep the trajectory locally smooth. The GT beats the online localizer because it uses future frames and the full-density map, and it needs no expensive reference system.
- **Mapping (Figure 3b).** GNSS priors are optional, so the pipeline survives outages from weather, structures or weak coverage.

Because the pipeline is fully automated and cheap, maps can be rebuilt at high cadence (daily, per the introduction). That cadence is what makes the core assumption plausible: geometry and texture rarely change on the same day.

## Worked example

**Part 1. Adding two scores.** Toy numbers for illustration, not from the paper. The grass beside the road has been mowed since the map was made. Three candidate poses are scored (log-likelihoods, higher is better); weights are e^(score − best score), so the best candidate has weight 1.

| Candidate | NDT | Intensity | Sum | Weight, NDT only | Weight, fused |
|---|---|---|---|---|---|
| A: true pose | −10.0 | −5 | −15.0 | 1.00 | 1.00 |
| B: 0.3 m to the left | −10.5 | −30 | −40.5 | 0.61 | ≈ 0 |
| C: 0.4 m ahead | −11.0 | −9 | −20.0 | 0.37 | 0.007 |

Now apply Step 5. With NDT alone the weights sum to 1.98. The weighted lateral position is (1 · 0 + 0.61 · (−0.3) + 0.37 · 0) / 1.98 ≈ −0.09 m, and the longitudinal one (0.37 · 0.4) / 1.98 ≈ +0.07 m. The lateral standard deviation comes out at about 0.14 m. The estimate is pulled 9 cm to the left and the filter is told "± 14 cm": almost the whole 20 cm budget.

With both cues, the weights are 1, ≈ 0 and 0.007. The mean is (0, 0.003 m) and the spread is essentially zero. The intensity score punishes B heavily, because the lane markings would sit 0.3 m off. On repavement day the roles swap: intensity is flat or wrong and NDT decides.

**Part 2. Three hard cases from the paper.** The last three rows of Figure 4 are the paper's own stress tests.

![Figure 4 (d–f), left part. (d) Road widening at night: in (d3) red is the map and green is today, and the driven road has moved onto new pavement. (e) Roadside mowing; the semantic view (e3) shows grass terrain (green) filling most of the scan. (f) The ego truck between two trucks (f1) and the heavily occluded LiDAR view from above (f2). (From the paper.)](fig6.jpg)

![Figure 4 (d–f), right part. Pose distributions for rows d, e, f (top to bottom), same axes as before: ±0.5 m lateral, ±1.0 m longitudinal; fused, NDT only, intensity only. (d) Intensity is scattered along the road, NDT and fused are tight. (e) NDT is smeared diagonally, intensity and fused are tight. (f) NDT is a broad blob; intensity is narrow sideways but long; the fused result is narrow sideways. (From the paper.)](fig7.jpg)

| Case | What changed | NDT only | Intensity only | Fused |
|---|---|---|---|---|
| (d) Road widening | Road surface and markings | Sharp: terrain and an overhead bridge are unchanged | Spread along the road ("insufficient intensity information match") | Sharp |
| (e) Mowing | Terrain height | Smeared: grass terrain fills most of the scan | Sharp | Sharp |
| (f) "Sandwich" | Both sides occluded | A broad blob | Narrow laterally, long along the road | Laterally certain |

In (f) neither cue is good alone, but they fail in different directions. Many NDT points land on the two trailers, which are not in the map, while the lane lines between the trucks stay visible. The intensity cue therefore pins the lateral position, which is the direction that matters for safety between two trucks. In Step 6 terms, the ESKF gets a measurement with a small lateral and a large longitudinal covariance, so it corrects sideways and coasts on the INS along the road until the trucks pass (our reading of how the pieces combine; the paper shows only the distributions).

## Results

**Setup.** The dataset (to be released) has 48 mapping/test clip pairs, 163 km on interstate corridors in Texas, some of the most freight-heavy in the US, across weather, seasons and times of day: 9 urban clips, 16 typical highway clips and 23 challenging highway clips (9 construction zones, 7 terrain shifts, 7 occlusions). Baselines are Apollo and Autoware, both tuned for the truck and both set to use GNSS only for bootstrapping, plus the authors' NDT-only and intensity-only variants. Ground truth comes from the offline pipeline of Step 8. The localizer takes 46 ms on average on an AMD EPYC 7643 CPU and an RTX 4090 GPU.

Autoware needed workarounds (slowed playback, a pre-shifted map origin): its dense map is impractically large for 400 km+ routes, loading it at speed is a bottleneck, and FP32 coordinates lose precision.

Metrics: RMSE (root-mean-square error over a clip) and max error, in lateral, longitudinal and yaw. A clip fails if it breaks the thresholds (20 cm, 50 cm, 0.3°); "frame fail" is the share of frames that do. The paper does not spell out the clip rule; our reading is that one failing frame fails the clip, which fits 0.14% of frames failing 4 of 15 clips for the intensity-only variant.

**Table I. Urban roads (everything passes)**

| Method | Lateral m (RMSE / max) | Longitudinal m (RMSE / max) | Yaw ° (RMSE / max) |
|---|---|---|---|
| Ours | 0.019 / 0.071 | 0.032 / 0.137 | 0.050 / 0.282 |
| Ours, NDT only | 0.019 / 0.083 | 0.029 / 0.137 | 0.051 / 0.280 |
| Ours, intensity only | 0.019 / 0.073 | 0.028 / 0.169 | 0.050 / 0.285 |
| Apollo | 0.034 / 0.154 | 0.071 / 0.254 | 0.079 / 0.289 |
| Autoware | 0.016 / 0.076 | 0.020 / 0.087 | 0.064 / 0.284 |

**Table II. Typical highway: failures and yaw**

| Method | Failed clips | Failed frames | Yaw ° (RMSE / max) |
|---|---|---|---|
| Ours | 0 | 0% | 0.038 / 0.259 |
| Ours, NDT only | 0 | 0% | 0.037 / 0.262 |
| Ours, intensity only | 4 of 15 | 0.14% | 0.046 / 0.276 |
| Apollo | 3 of 15 | 1.70% | 0.118 / 1.548 |
| Autoware | 0 | 0% | 0.050 / 0.273 |

**Table II, continued. Typical highway: position**

| Method | Lateral m (RMSE / max) | Longitudinal m (RMSE / max) |
|---|---|---|
| Ours | 0.022 / 0.179 | 0.031 / 0.135 |
| Ours, NDT only | 0.025 / 0.169 | 0.027 / 0.144 |
| Ours, intensity only | 0.022 / 0.184 | 0.067 / 0.653 |
| Apollo | 0.067 / 0.297 | 0.108 / 0.948 |
| Autoware | 0.022 / 0.179 | 0.031 / 0.246 |

**Table III. Challenging highway (number of failed clips)**

| Method | Repavement (9) | Terrain shift (7) | Occlusion (7) |
|---|---|---|---|
| Ours | 0 | 0 | 0 |
| Apollo | 4 | 2 | 5 |
| Autoware | 1 | 2 | 1 |

**Control EKF.**

![Figure 5. Yaw rate over 8 s on a highway (vertical axis in units of 0.01 rad/s). Grey: raw ESKF output, dominated by high-frequency noise. Green: a second-order low-pass filter, smooth but shifted to the right (late). Red: the Control EKF, about as smooth and ahead of the green curve; compare the peaks near 1.5 s and 5 s. (From the paper.)](fig8.jpg)

How to read these numbers:

- **In town, the idea is not needed.** Both cues are rich, either one alone is as good as the fusion, and Autoware is slightly more accurate than the proposed system (1.6 vs 1.9 cm lateral RMSE, 2.0 vs 3.2 cm longitudinal).
- **On a normal highway, texture is the weak cue.** The two texture-heavy methods fail clips, and their worst longitudinal errors (0.653 m and 0.948 m) break the 50 cm limit. Lane markings say little about where you are along the road. Apollo also breaks the lateral limit (0.297 m) and the yaw limit (1.548°) at its worst frame.
- **On hard clips, the fusion earns its keep.** No failure in 23 clips, against 11 for Apollo and 4 for Autoware. Geometry-based Autoware survives most repavements (1 of 9 failed), as expected, but loses 2 of 7 mowing clips. Texture-heavy Apollo fails 5 of 7 occlusion clips.
- **Fusion does not beat NDT alone on normal highway.** Ours and Ours-NDT are within a few millimetres of each other in Table II. The fusion's value shows only in Table III, and there the paper gives no NDT-only or intensity-only rows.
- **Margins are thin even when everything passes.** The proposed system's worst lateral error on typical highway is 17.9 cm against a 20 cm limit, and in the urban table every method's worst yaw error is 0.28–0.29° against 0.3° (our observation from Tables I and II).
- **A curious tie.** Ours and Autoware have identical lateral RMSE and max and longitudinal RMSE in Table II. Coincidence or a copying slip; the paper does not comment (our observation).
- **Control EKF.** The paper reports about 100 ms less effective delay than the low-pass filter at similar smoothness, and says field tests show that more than 100 ms of yaw-rate delay at 120 km/h leaves the closed loop with little stability margin. The evidence for the filter is Figure 5 alone; there are no closed-loop tracking numbers.

## Limitations

- **Pass/fail on a small set.** 23 challenging clips, with no accuracy statistics for them and no NDT-only or intensity-only rows in Table III, although Figure 4 shows the variants qualitatively on single frames.
- **Baselines.** Apollo and Autoware are general frameworks, and Autoware needed workarounds to run at all. The authors say more recent methods exist and are not compared.
- **The core assumption.** Geometry and texture rarely change together, and daily map updates keep it that way. Cases where both change are declared out of scope. For mowing, the authors also admit a practical patch: they segment the affected terrain out of the map.
- **A small search window.** ±0.5 m, ±1.0 m and ±0.5°. This is a tracker around a good prior, not global relocalization. If the ESKF prior drifts outside the window, the true pose is never sampled.
- **No cue weighting.** The two log-likelihoods are added as they are. With 30,000 intensity points against 5,000 NDT points, the balance between cues depends on point counts and map variances; the paper does not discuss it.
- **The Control EKF is shown in one plot.** No closed-loop tracking numbers, no values for w₁ to w₄, and the truck model is fitted to one vehicle type.
- **Ground truth from the same sensor.** The "certified" GT is built from the same LiDARs (G-ICP to a dense map plus KISS-ICP). It is more accurate than the online system, but its own accuracy is not quantified.
- **Loose ends.** The dataset was not yet public at the time of the arXiv version; the text says 16 typical highway clips while Table II counts 15; Algorithm 1's weighting e^(−L) has an unclear sign; the text says the localizer outputs the maximum-likelihood pose while Algorithm 1 returns the weighted mean; and the introduction says the two likelihoods are fused "in a Kalman filter" while Algorithm 1 adds them inside the localizer.

## Questions you might have

**Q. Why sample 8,000 poses instead of running one NDT optimization, as Autoware does?**
An optimizer returns one answer and, at best, a curvature-based covariance around it. Sampling returns the whole likelihood surface over the window: if it is flat along the road or has two peaks, you see it, and the covariance says so. It also cannot get stuck in a local minimum inside the window. The price is compute, 280 million lookups per frame by our count, which a GPU handles in 46 ms. The paper still uses an optimizer for z, pitch and roll, where the problem is well-posed.

**Q. Why add the two log-likelihoods instead of picking the better localizer at each frame?**
Adding log-likelihoods is the same as multiplying likelihoods, which is the right thing for independent evidence, and it needs no switching rule. A cue that cannot tell poses apart adds almost the same number to every candidate and so does not change the ranking. A cue that is sharp dominates, because its score differences between candidates are large. The paper does not analyse what happens when one cue is sharp but wrong (biased); in Figure 4c the shifted markings make intensity both biased and smeared, and the sharp NDT wins.

**Q. How is this different from Apollo, which also uses intensity and elevation?**
Apollo's main cue is a 2D intensity map, with geometry only as a weak 2D elevation map. This system uses a full 3D NDT voxel map, so barriers, banks and bridges count as geometry. That matters most along the road, where lane paint says little: worst longitudinal error on typical highway 0.948 m for Apollo, 0.135 m for the fused system.

**Q. What happens when geometry and texture change at the same time?**
The paper declares it out of scope and relies on daily map rebuilds to make it rare. Our reading: both likelihoods would flatten, the covariance from Step 5 would grow, and the ESKF would lean on the INS, which drifts (Step 1 shows how fast). If the drift pushes the true pose outside the small sampling window, the localizer cannot recover by itself.

**Q. A Kalman filter also lags. Why does the Control EKF not?**
Any filter that only smooths measurements must wait for the measurements to show a change. The Control EKF's prediction step uses the steering and acceleration commands, which precede the motion they cause, so its prediction starts moving at the same time as the truck is told to move. The ESKF measurement then only corrects it. The paper reports about 100 ms less effective delay than a second-order low-pass filter.

**Q. Can ground truth made from the same LiDAR be trusted?**
It is better than the online result because it uses future frames, a full-density map and a global optimization, and it is built the same way as the map that defines "correct". But it is not independent of the LiDAR, and the paper does not report its own error. For pass/fail thresholds of 20 cm and 0.3° this is probably adequate; for the centimetre-level urban RMSE comparisons it is harder to judge (our reading).

**Q. What would I need to reproduce this?**
An NDT voxel map (0.8 m), an intensity grid (0.125 m), an IMU-driven ESKF and a GPU. No code is released and the dataset is only promised. The Control EKF needs your own identified vehicle model, since w₁ to w₄ are not given.

## Practical lens

**Where it fits a parking stack.** A highway has too little structure; a garage has too much of the same structure. The lesson still transfers. In a parking lot the two cues are **parking-line texture** and **pillar and wall geometry**, and they fail differently: lines get repainted or hidden under parked cars, and the geometry changes whenever different cars are parked. Being "sandwiched" between two trucks is close to driving down an aisle with parked cars on both sides. The intensity map is a top-down grid of road texture, and an AVM image is a top-down picture of the same thing, already used in AVM-based visual SLAM (e.g. Sensors 2023). An **AVM-texture likelihood** added to a geometry likelihood, both scored on sampled poses, would give the parking planner a pose distribution with an honest covariance along aisles where the lines repeat.

**What would break on a real car.**

- **Repetition.** A window of ±0.5 m by ±1.0 m assumes a good prior. Parking slots repeat every 2.5 m or so, so a slightly worse prior puts a second, equally good peak inside or just outside the window. The covariance would show it, but a separate relocalization step is still needed. And Step 5 returns a weighted mean, which between two peaks lands in neither.
- **Map freshness.** The method depends on daily map updates by a fleet. A garage changes every few minutes as cars come and go, so parked cars must be removed from the geometry map or treated as outliers.
- **AVM distortion.** Objects above the ground plane are smeared in an AVM image. That is the problem AVM SLAM with weighted GICP addresses, and an intensity-style likelihood on AVM pixels would need the same weighting.
- **Control EKF at low speed.** The identified model contains a w₁/v term and was fitted to highway driving. It blows up near standstill, where parking happens, and would need a different (for example kinematic bicycle) model.

**What you could try in a week.** Build a 2D texture grid of one parking lot from AVM images and a 3D NDT map from LiDAR. Implement the 3-DoF sampled likelihood on a GPU with 8,000 samples, using the paper's split (sparse points for geometry, dense points for texture). Then compare the NDT-only, texture-only and fused distributions in three places: an aisle with clear lines, a section with parked-car occlusion, and a repainted section. Report the weighted mean, the maximum and the covariance, and check whether the covariance grows where the lines repeat.

**Paper opportunity.** "Geometry–texture dual-likelihood localization for parking garages", evaluated the way this paper does it: with a pass/fail metric derived from the task (lateral and heading errors that keep the car inside its slot) in place of RMSE. Two extensions this paper leaves open fit parking well: a multi-peak output (keep the modes, not only the mean) for repetitive aisles, and adaptive cue weighting when one cue is sharp but wrong. A second thread is prediction with commands. Paths from a continuous-curvature parking planner assume the steering really follows a continuous-curvature profile; a low-speed vehicle model driven by the commanded steering would let localization and tracking share that assumption.

## Key terms

- **NDT map**: a voxel map in which each voxel stores a 3D Gaussian of the points inside; scan points are scored against these Gaussians.
- **Intensity map**: a 2D grid of LiDAR return-strength statistics on the road surface, which captures lane markings and texture.
- **Dual likelihood**: scoring each candidate pose separately for geometry and for texture and adding the log-likelihoods.
- **Mahalanobis distance**: a distance measured in units of the local spread (covariance), so the same offset costs more in a tight direction than in a loose one.
- **ESKF**: error-state Kalman filter; it estimates the small error of a nominal state that the INS propagates.
- **Control EKF**: an EKF whose prediction uses steering and acceleration commands through a vehicle model, to reduce lag.
- **SINDy**: a method that finds a sparse set of governing equations from data.
- **Botts' dots**: raised round markers used in place of painted lane lines.
