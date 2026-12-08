> **TL;DR** SuperLoc localizes a robot on a prior 3D map with LiDAR and an IMU, and it checks whether a scan *can* be aligned before it tries to align it. From each matched point and its surface normal it counts how many constraints push on each of the six pose directions, turns the counts into a confidence between 0 and 1, and pulls in a second odometry source only in the directions where confidence is low. On seven runs in caves, a stairwell and long corridors, the share of badly placed map points is 0.50–23.99%, against 2.15–58.49% for HDL localization and 13.70–95.89% for FAST-LIO localization.

| At a glance | |
|---|---|
| **Task** | Keep a robot localized on a prior LiDAR map in places where scans constrain only some directions (corridors, caves, stairs) |
| **Input → output** | LiDAR scan + IMU + prior map + relative pose from another odometry → 6-DoF pose, plus a confidence value in [0, 1] for each of x, y, z, roll, pitch, yaw |
| **Core idea** | Before optimizing, label every point-to-plane match with the direction it constrains most, count the labels, and weight a pose prior by (1 − confidence) per direction |
| **Tested on** | 7 own runs (4 cave, 1 multi-floor, 2 corridor; 270–690 m each) with a FARO ground-truth map, and 8 SubT-MRS sequences |
| **Headline result** | Lowest outlier rate on all 7 runs (e.g. 0.50% vs 2.87% on Cave01); average ATE 0.272 on SubT-MRS vs 0.588 for the next best entry |
| **Code** | Release of code and datasets from 8 environments announced; the paper prints the project page superodometry.com/superloc |

## Why this paper

Picture a car in an underground garage that already has a LiDAR map. It drives down a 60 m aisle between two bare walls. Every scan looks the same as the one before: two walls, a floor, a ceiling. The scan tells the car very precisely how far it is from each wall, and almost nothing about how far it has travelled along the aisle. A scan-matching localizer in that aisle does not fail loudly. It quietly slides forward or backward along the walls, the optimizer reports that it converged, and the pose is half a metre off by the time the next pillar comes into view.

The usual defence is to look at the optimization problem after it has been built (the eigenvalues of its Hessian matrix) and to stop trusting the weak directions when an eigenvalue falls under a threshold. That threshold has to be re-tuned for every sensor and every site, which is the part nobody enjoys.

SuperLoc, from the group behind Super Odometry at Carnegie Mellon, moves the check to the front end. It asks a simpler question of the raw matches, *which directions do these points actually constrain?*, and answers it by counting. The answer is a number between 0 and 1 per direction that needs no per-site tuning, and the same number sets how much a second odometry source is trusted. The idea is small enough to bolt onto an existing ICP pipeline, which is what makes it worth reading closely.

## Before you read

- **Map-based localization vs. odometry.** Odometry estimates how the robot moved since the last frame, so its error grows without bound. Map-based localization aligns every scan to a map built earlier, so the error stays bounded as long as each alignment is right. This paper is about the second task: the map is given, and so is the initial pose.
- **Point-to-plane ICP.** Iterative Closest Point aligns a scan to a map by repeating two steps: match each scan point p to a nearby map point q, then move the scan to shrink the mismatch. In the point-to-plane version the mismatch is measured only along the surface normal n at q, that is, how far p floats above or below the local surface. Sliding along the surface costs nothing, which is correct for a flat wall and is also the root of the trouble.
- **Degeneracy.** If every surface in view is parallel to one direction (the long axis of a corridor), no match resists motion in that direction. The problem is then *under-constrained*: many poses fit the scan equally well. The paper stresses that this is a shortage of constraints, not a problem of bad matches, so outlier rejection does not help.
- **Hessian and its eigenvalues.** When the alignment is solved by least squares, the matrix H = JᵀJ (J stacks the derivative of every residual with respect to the pose) says how sharply the cost rises in each pose direction. A tiny eigenvalue means a flat direction. Classical degeneracy detection thresholds these eigenvalues.
- **Factor graph and prior factor.** A factor graph writes the estimate as a sum of squared error terms ("factors"), each with a weight. A *pose prior* factor says "the motion between these two frames should be close to what this other source measured". Its weight decides whether it dominates or is ignored.

## The problem

The paper lists what existing systems do about degeneracy and where each falls short.

| Approach | How it works | Where it fails (per the paper) |
|---|---|---|
| Passive tight coupling | Put every sensor into one large optimization and assume they complement each other | Heavy to compute, and the relative weights of the modalities are hard to balance |
| Solution remapping (Zhang et al., 2016) and similar | Eigen-decompose the Hessian; update the pose only along directions whose eigenvalue is above a threshold | The check runs during optimization, "too late" to prevent an imminent failure; the threshold must be re-tuned per environment; the Hessian is numerically unstable exactly when the problem is degenerate |
| Robust kernels | Down-weight residuals that look like outliers | Degeneracy is missing constraints, not wrong ones |
| Existing map-based localizers (HDL localization, FAST-LIO used for localization, PALoc, …) | Scan-to-map registration, some with a global factor graph | Tested in standard conditions; tuned for accuracy, not for robustness |

The method section condenses this into four limitations of Hessian-based uncertainty: (i) it comes too late, (ii) it needs a different threshold per environment, (iii) it can be numerically unstable, and (iv) it does not tell you how to weight the other sensors. The three modules of SuperLoc answer these in order: (i) by predicting alignment risk, (ii) and (iii) by the counting-based confidence, (iv) by active sensor fusion.

![Figure 1. The idea in one picture, on a staircase. Top left: the same scan alignment at three times; orange is well aligned, red is where the scan has started to come apart. Bottom left: the confidence bars for x, y, z, roll, pitch, yaw at those times; the z bar shrinks long before the registration has failed at T = n. Middle: with an existing algorithm the stair map tilts away (red), with SuperLoc it stays on the true stairs (orange). Right: the three kinds of test sites. (From the paper.)](fig1.jpg)

Figure 1 shows the claim. On stairs, the sensor sees mostly walls, and the vertical direction becomes hard to pin down. The z confidence is already visibly lower at T = 1, while the map still looks roughly aligned. A system that waits for the optimization to go wrong reacts at T = n, when the damage is done.

## Key idea

Each matched point is a small witness. A point on a wall whose normal points in y can testify about motion in y; it knows nothing about motion in x. **Give every match one label, the pose direction it constrains most, and count the labels.** If the six directions each get about one sixth of the labels, the scan is healthy. If one direction gets almost none, that direction is about to drift, and you know it before running a single ICP iteration.

Then use the same number twice: it tells you *where* to add help (the starved direction) and *how much* (the more starved, the more weight on the outside odometry).

**An analogy.** Before a trial starts, the judge looks at the witness list. Six questions must be answered. If two hundred witnesses can speak about question two and only three about question one, the judge does not need to hear the testimony to know that question one will be decided badly. So an outside expert is called in, for question one only, and given a say in proportion to how thin the witness list is. Hessian-based methods, in this picture, hold the whole trial first and inspect the verdict afterwards.

| | Hessian-eigenvalue methods | SuperLoc |
|---|---|---|
| When | During or after optimization | Before optimization, from the matches alone |
| What is measured | Absolute eigenvalues of H | Share of matches that support each direction |
| Threshold | Chosen per sensor and site | A relative value in [0, 1]; the paper reports that under 0.2 signals trouble in most scenes |
| What is done about it | Freeze the weak directions | Add a relative-pose prior from another odometry, weighted by 1 − confidence |

## How it works

```flow
1. Extract and match features | Point, line and plane features from the LiDAR scan are matched to the map with a KD-tree; each plane match gives a point p and a normal n.
2. Predict alignment risk | For every match the 6-vector (p × n, n) says how strongly it constrains rotation and translation; no optimization is needed.
3. Estimate observability | Label each match with its strongest direction, count labels per direction, and scale the shares to a confidence in [0, 1].
4. Build the pose prior | The relative pose from another odometry source gets the weight I − (confidence) per direction.
5. Optimize jointly | A factor graph minimizes LiDAR residuals, the IMU preintegration factor and the pose prior together.
```

![Figure 2. System overview. Bottom row: LiDAR, IMU and an optional camera feed feature extraction (point-to-point, point-to-plane, point-to-line), and the three new modules in red boxes follow one another. Top row: what those modules do. A plane patch with its normals gives point-plane correspondences, the formula under "PCA Computation" is the per-match Jacobian, the bar chart is the resulting confidence (here x is almost empty), and the coloured cloud on the right is the "observability scan". (From the paper.)](fig2.jpg)

SuperLoc extends the group's earlier odometry system, Super Odometry, to localization on a prior map. The paper explains only the three red boxes of Figure 2 and refers to the Super Odometry paper for the rest (feature extraction, the exact LiDAR residuals, IMU handling).

### Step 1: Extract and match features

The scan is reduced to features and matched against the map. A KD-tree (a search structure for nearest neighbours) finds k pairs (p_i, q_i): p_i is a scan point, q_i is the matched map point, and n_i is the surface normal at q_i. The top row of Figure 2 labels the next block "PCA computation": principal component analysis of a local patch of points gives its normal direction (the direction in which the patch is thinnest).

The alignment that ICP wants is the rotation R and translation t (in the LiDAR frame) that minimize the point-to-plane error:

```
E = Σ_i ( (R·p_i + t − q_i) · n_i )²          (Eq. 1)
```

In words: move every scan point by (R, t), measure how far it then sits from the map surface along the normal, square, and add up.

### Step 2: Predict alignment risk

The trick is to look at what one match can and cannot feel. For a small rotation, R is close to the identity plus a small rotation vector r, so R·p ≈ p + r × p (Eq. 2). Substituting gives

```
E = Σ_i ( (p_i − q_i)·n_i  +  r·(p_i × n_i)  +  t·n_i )²      (Eq. 3)
```

The first term is the current gap. The other two say how the gap changes if the pose moves: a small pose change Δx = (Δr, Δt) changes the distance of match i by

```
Δd_i = Δr · (p_i × n_i) + Δt · n_i                 (Eq. 4)
```

So the 6-vector J_i = (p_i × n_i, n_i) is the whole story for that match. Its last three numbers are the normal: a match feels translation only along its own normal. Its first three numbers are p × n: a match feels rotation in proportion to its lever arm.

A small example. Take a corridor along x, and a wall point p = (5, 2, 0.5) m whose normal is n = (0, 1, 0).

- Translation: Δt·n. Moving 10 cm in y changes the distance by 10 cm. Moving 10 cm in x changes it by 0. This point is blind to x.
- Rotation: p × n = (−0.5, 0, 5). A small yaw is felt with lever arm 5 (the point is 5 m ahead), a small roll with lever arm 0.5, pitch not at all.

The paper calls Eq. 4 "crucial" for this reason: with only p and n you can tell, before any optimization, which pose directions a match supports. Summing over all matches gives a 6 × 6 matrix:

```
C_l = Σ_i  J_i · J_iᵀ          with J_i = (p_i × n_i, n_i)        (Eq. 5)
C_w = R_w · C_l · R_wᵀ                                              (Eq. 6)
```

C_l collects how much support each direction, and each pair of directions, receives in the LiDAR frame. Eq. 6 rotates it into the world frame so that "x", "y" and "z" mean the same thing from scan to scan. The construction is taken from Gelfand et al.'s "geometrically stable sampling" for ICP, which the paper cites. Our note: C is the same JᵀJ that Hessian methods eigen-decompose. What SuperLoc changes is what happens next. It does not compute eigenvalues; it counts.

### Step 3: Estimate observability by counting

Each match gets exactly one **observability label** out of {X, Y, Z, Roll, Pitch, Yaw}: the direction in which it is strongest. The paper's Table I gives the quantity that stands for each direction (written here in the world frame, with p = (x, y, z) and n = (n_x, n_y, n_z)):

| Direction | Quantity used for the label |
|---|---|
| X, Y, Z translation | n_x, n_y, n_z |
| Roll (rotation about x) | y·n_z − z·n_y |
| Pitch (rotation about y) | z·n_x − x·n_z |
| Yaw (rotation about z) | x·n_y − y·n_x |

These are simply the six entries of J_i. The three rotation rows are the components of p × n, which is why the wall point above scored (−0.5, 0, 5) for (roll, pitch, yaw).

Let N_x, …, N_yaw be the number of labels in each direction and N_total their sum. The confidence is the share of each direction, multiplied by 6:

```
γ_trans = 6 · ( N_x / N_total,    N_y / N_total,     N_z / N_total )       (Eq. 7)
γ_rot   = 6 · ( N_roll / N_total, N_pitch / N_total, N_yaw / N_total )     (Eq. 8)
Σ_cov   = diag(γ_trans, γ_rot)                                             (Eq. 9)
```

The factor 6 (the number of directions) makes a perfectly even split come out as 1 in every direction: each direction has 1/6 of the labels, and 6 × 1/6 = 1. A starved direction comes out near 0.

Three things to know about this number.

- **It is relative.** It measures a direction's share of the matches, not an absolute amount of information. The hypothesis, stated in the paper, is that a well-structured scene spreads its constraints evenly over all directions. This is the reason no per-environment threshold is needed.
- **Under 0.2 means trouble.** The authors evaluated Σ_cov in many environments and report that an element below 0.2 indicates a "high likelihood of degradation in that direction", and that this value "typically does not require adjustment" between scenes.
- **Details left open.** The paper does not say how the translation quantities (unit-less, at most 1) are compared with the rotation quantities (in metres, growing with range) when choosing the strongest direction, nor what happens to a share above 1/6. In Figure 3 the bars stop at 1.000, so the values are evidently capped at 1 (our reading).

![Figure 3. Confidence in three real places. Top: cave. Middle: multi-floor building. Bottom: long corridor. Left: "observability scans", about 10 s of points coloured by the direction they constrain (red x, green y, blue z). Right: the six confidence values at that moment. In the cave x is 0.101 and in the corridor x is 0.010, with almost no red points on the left; everything else is near 1. (From the paper.)](fig3.jpg)

Figure 3 shows what the numbers look like in practice. The platform moves forward (x) in the cave and in the corridor, and x confidence is 0.101 and 0.010 while y is 1.000 in both. You can see why in the left column: the clouds are green (side walls) and blue (floor and ceiling), with hardly any red. For the multi-floor case the text says the scan has fewer blue (z) points, but the bar chart printed for that row shows z = 1.000 and the low values in y (0.115) and roll (0.457). The snapshot in the figure and the sentence in the text do not describe the same moment.

### Step 4: Build the pose prior

Now the confidence is put to work. Suppose another odometry source reports the relative motion between consecutive frames i and j as a translation Δp and a rotation Δq. The paper keeps the source generic ("alternative odometry sources"); Figure 2 shows an optional camera as an input. The estimator's own relative motion from the joint optimization is (α̂, γ̂). The prior factor is their difference:

```
e_prior = (Δp, Δq) ⊖ (α̂, γ̂)                  (Eq. 10)
Cov_prior = I_6×6 − Σ_cov
```

⊖ means "difference of two poses" (subtraction for the translation, relative rotation for the rotation). The factor says: the motion we estimate should agree with the motion the other odometry saw, with a per-direction strength set by Cov_prior.

With the corridor values of Figure 3: x confidence 0.010 gives 1 − 0.010 = 0.990 for x, and y confidence 1.000 gives 0 for y. So the outside odometry is used almost fully along the corridor and not at all across it. The paper states the intended behaviour directly: in environments with well-distributed constraints, "the pose prior carries minimal weight", and the regularization makes the constraints "equally distributed across state directions".

One caution about names. The paper calls Σ_cov and Cov_prior covariance matrices. A covariance normally means uncertainty, where a *larger* value gives a *smaller* weight. Here the described behaviour is the opposite: a larger I − Σ_cov entry means more prior. So these matrices act as weights (information), not as covariances in the textbook sense. That is our reading of the text; the implementation is the place to confirm it.

### Step 5: Optimize jointly

Everything goes into one factor graph that solves for the newest pose T_i+1:

```
min over T_i+1 of
    Σ ‖ e_lidar ‖²  (weighted by cov)
  + Σ ‖ e_imu ‖²
  + Σ ‖ e_prior ‖²  (weighted by Cov_prior)          (Eq. 11)
```

- `e_lidar`: the scan-to-map residuals. The paper lists three kinds (point-to-point, point-to-line, point-to-plane), as in the "Multi Metric ICP" box of Figure 2.
- `e_imu`: the IMU preintegration factor. Preintegration summarizes the hundreds of IMU samples between two LiDAR frames as one relative-motion constraint.
- `e_prior`: the factor of Step 4.

The LiDAR term carries the subscript "cov" in the paper, which suggests that it is weighted by the confidence itself, so that LiDAR is trusted less exactly where the prior is trusted more. The paper does not spell this out.

**Speed.** The paper reports 22 frames per second, 45 ms per frame, on an AMD Ryzen 7 3700X 8-core CPU.

## Worked example

**Part 1. A garage aisle.** Toy numbers for illustration, not from the paper. A car drives along a bare aisle (x forward). One scan produces 1,200 plane matches, labelled as follows.

| Direction | Labels | Share × 6 | Confidence | Prior weight (1 − confidence) |
|---|---|---|---|---|
| X | 12 | 0.06 | 0.06 | 0.94 |
| Y | 380 | 1.90 | 1 (capped) | 0 |
| Z | 300 | 1.50 | 1 (capped) | 0 |
| Roll | 160 | 0.80 | 0.80 | 0.20 |
| Pitch | 148 | 0.74 | 0.74 | 0.26 |
| Yaw | 200 | 1.00 | 1.00 | 0 |

Only 12 of 1,200 matches (the far end wall, a pipe) can say anything about x. The x confidence is 0.06, well under 0.2, and this is known before ICP starts.

Now suppose the wheel odometry says the car moved 0.50 m forward since the last frame, while scan matching alone would settle on 0.10 m because the walls slide freely. As a rough picture of what the weights do (the real optimizer also has the IMU factor and many residuals), mix the two with weights 0.06 and 0.94: 0.06 × 0.10 + 0.94 × 0.50 ≈ 0.48 m. Along x the wheels win. In y, where the prior weight is 0, the walls decide alone and wheel slip sideways cannot hurt.

**Part 2. A real run: Cave01.** Laurel Caverns near Pittsburgh, 416 m of travel, a cave with smooth, repetitive walls and poor lighting.

![Figure 4. Cave01. Top: maps produced by HDL localization and FAST-LIO localization; green points lie within 10 cm of the ground-truth map, red points do not. Middle: SuperLoc's map with three views of the site. Bottom: confidence in x (red), y (green), z (blue) over time. In the pink bands the x confidence is low, and SuperLoc fuses the other odometry in x. (From the paper.)](fig4.jpg)

| Time (read from the plot in Figure 4) | What happens |
|---|---|
| 0 to about 140 s | x confidence is mostly above 0.6. The prior has little weight. |
| About 140–340 s | The passage narrows into a tube. x confidence sinks to roughly 0.1–0.2 while z stays near 1. The first pink band: the prior takes over in x. |
| About 410–600 s | A second long tube, x confidence again near 0.1–0.2. Second pink band. |
| Around 660 s and 830 s | Two short dips, two short pink bands. |
| End of run | 0.50% of SuperLoc's map points are more than 10 cm from the FARO ground truth. HDL localization: 2.87%. FAST-LIO localization: 61.48%. |

Note how the y curve (green) also drops at times but z does not: a cave tube has a floor and ceiling close by, so height is always well observed.

## Results

**Setup.** Three platforms (a handheld device, a legged robot, an RC car) in three kinds of site: narrow self-similar caves, a multi-floor abandoned hospital, and long corridors joined to flat open areas. A FARO laser scanner provides the ground-truth map with a stated precision better than 2 mm. Every method receives the ground-truth map and the initial pose. The metric is map-based: the points placed by each localizer are compared with the ground-truth map, and points more than 10 cm away are **outliers**. Lower is better. The baselines are HDL localization and FAST-LIO run as a localizer.

**Outlier rate in % (the paper's Table II)**

| Run (distance) | HDL LOC | FAST-LIO LOC | SuperLoc |
|---|---|---|---|
| Cave01 (416 m) | 2.87 | 61.48 | **0.50** |
| Cave02 (475 m) | 52.80 | 25.32 | **0.81** |
| Cave03 (490 m) | 2.15 | 13.70 | **1.50** |
| Cave04 (597 m) | 4.88 | 41.54 | **1.60** |
| Floor01 (270 m) | 58.49 | 67.57 | **8.03** |
| Corridor01 (617 m) | 27.83 | 95.89 | **3.55** |
| Corridor02 (690 m) | 42.45 | 73.99 | **23.99** |

![Figure 5. Floor01, a legged robot in an abandoned hospital with staircases. Same layout as Figure 4. In the two blue bands of the bottom plot (around 40–80 s and 270–350 s, read from the plot) the z confidence drops to about 0.1–0.4 and SuperLoc fuses the other odometry in z. Outliers: 8.03% against 58.49% and 67.57%. (From the paper.)](fig5.jpg)

![Figure 6. Corridor01, an RC car driving at up to 5 m/s through indoor corridors and an open lot. Pink bands mark low x confidence, the green band low y confidence. SuperLoc ends at 3.55% outliers. Note that this figure prints 95.889% under HDL and 27.827% under FAST-LIO, the reverse of Table II. (From the paper.)](fig6.jpg)

**Odometry accuracy on SubT-MRS (the paper's Table III).** The second evaluation uses the group's odometry system on the SubT-MRS dataset and compares with entries of an open SLAM challenge on that dataset. The metric is Absolute Trajectory Error (ATE): the average distance between the estimated and the true trajectory after aligning them; lower is better (the table gives no unit). Rows are challenge entries named after a team member; the citation tells which system each is built on (our reading of the reference list): Liu and Kim on FAST-LIO2, Weitong on Faster-LIO, Yibin on KISS-ICP, Zhong on Direct LiDAR Odometry, Zheng on FAST-LIVO. A star means the entry used loop closure; "–" means the run was not completed.

| Method | Final01 / Final02 / Final03 | Urban01 / Urban02 |
|---|---|---|
| Liu\* | 0.307 / 0.095 / 0.629 | 0.122 / 0.235 |
| Weitong\* | 0.26 / 0.096 / 0.617 | 0.120 / 0.222 |
| Kim\* | 0.331 / 0.092 / 0.787 | 0.123 / 0.270 |
| Yibin | 1.060 / 0.220 / 0.750 | 0.470 / 0.620 |
| Zhong\* | 1.205 / 0.695 / – | 1.175 / 1.72 |
| Zheng | – / – / – | – / – |
| **Ours** | **0.238 / 0.074 / 0.396** | **0.026 / 0.104** |

| Method | Cave03 / Corridor01 / Floor01 | Average |
|---|---|---|
| Liu\* | 0.260 / 1.454 / 0.401 | 0.588 |
| Weitong\* | 0.402 / 1.254 / 0.577 | 0.663 |
| Kim\* | 0.279 / 2.100 / 0.650 | 3.825 |
| Yibin | 9.140 / 2.990 / 5.500 | 4.312 |
| Zhong\* | 2.08 / – / – | 1.209 |
| Zheng | 3.786 / 55.205 / 19.769 | 26.254 |
| **Ours** | **0.204 / 0.817 / 0.315** | **0.272** |

The first five sequences are "geometric degradation" (only the point cloud is degraded); the last three are "mixed degradation" (point cloud and camera both degraded).

**Robustness (the paper's Table IV).** ATE says nothing about a run that stopped halfway, so the paper also reports the robustness metrics R_p and R_r of the SubT-MRS benchmark, which account for both accuracy and completeness; higher is better. The paper does not define them further. Figure 7 shows that each is the area under a curve of F1 score against an error threshold.

R_p:

| Method | Final01 / 02 / 03 / Urban01 / 02 | Cave03 / Corridor01 / Floor01 | Avg |
|---|---|---|---|
| Weitong\* | 0.922 / 0.929 / 0.906 / 0.933 / 0.919 | 0.830 / 0.889 / 0.909 | 0.905 |
| Liu\* | 0.922 / 0.929 / 0.906 / 0.933 / 0.919 | 0.830 / 0.885 / 0.905 | 0.904 |
| Kim\* | 0.884 / 0.929 / 0.906 / 0.933 / 0.915 | 0.830 / 0.890 / 0.252 | 0.817 |
| Yibin | 0.849 / 0.897 / 0.827 / 0.875 / 0.795 | 0.751 / 0.502 / 0.738 | 0.779 |
| Zhong\* | 0.278 / 0.910 / 0.827 / 0.905 / 0.877 | – / – / – | 0.759 |
| Zheng | – / – / – / – / – | 0.618 / 0.579 / 0.389 | 0.529 |
| **Ours** | 0.929 / 0.933 / 0.916 / 0.937 / 0.925 | 0.973 / 0.899 / 0.891 | **0.925** |

R_r:

| Method | Final01 / 02 / 03 / Urban01 / 02 | Cave03 / Corridor01 / Floor01 | Avg |
|---|---|---|---|
| Weitong\* | 0.931 / 0.931 / 0.907 / 0.938 / 0.924 | 0.848 / 0.890 / 0.914 | 0.911 |
| Liu\* | 0.931 / 0.931 / 0.908 / 0.938 / 0.924 | 0.848 / 0.885 / 0.908 | 0.909 |
| Kim\* | 0.923 / 0.931 / 0.908 / 0.938 / 0.920 | 0.848 / 0.890 / 0.260 | 0.827 |
| Yibin | 0.924 / 0.928 / 0.898 / 0.933 / 0.914 | 0.846 / 0.874 / 0.886 | 0.900 |
| Zhong\* | 0.296 / 0.921 / 0.851 / 0.922 / 0.905 | – / – / – | 0.779 |
| Zheng | – / – / – / – / – | 0.629 / 0.882 / 0.489 | 0.667 |
| **Ours** | 0.938 / 0.942 / 0.925 / 0.943 / 0.941 | 0.964 / 0.944 / 0.924 | **0.940** |

![Figure 7. Robustness curves for all challenge entries. Each curve is an F1 score against an error threshold (mapped by exp(−10·threshold)); the area under it is the robustness score. The blue curve (this paper) is on top over almost the whole range, most clearly for R_r on the right. (From the paper.)](fig7.jpg)

How to read these numbers:

- **SuperLoc has the lowest outlier rate on all seven runs**, but the margin varies a lot. From the table: about 5.7× on Cave01 (the paper rounds to "6-fold"), 7.3× on Floor01 ("7.2-fold" in the paper), 7.8× on Corridor01, and only 1.4× on Cave03 and 1.8× on Corridor02.
- **Corridor02 is not solved.** Nearly a quarter of the map points (23.99%) are still more than 10 cm off. The paper does not discuss this run.
- **Neither baseline is reliably second.** HDL is the better of the two on six runs, FAST-LIO on Cave02. Both baselines use LiDAR and IMU only, with no second odometry to fall back on.
- **The 54% claim** compares average ATE 0.272 (the text says 0.271) with 0.588 for the next entry: (0.588 − 0.272) / 0.588 ≈ 54%. SuperLoc's odometry is best on every one of the eight sequences, and it runs online without loop closure while four of the six entries used loop closure.
- **The baseline averages do not match their rows.** The mean of the eight values printed for Liu is 0.438, not 0.588; for Weitong about 0.44, not 0.663; for Kim 0.579, not 3.825 (our arithmetic). The row for this paper does match (0.272), and so does Zheng's (three completed runs). The averages of the other entries may come from the challenge leaderboard and cover something else; the paper does not explain. Against the recomputed 0.438 the gain would be about 38%.
- **Robustness.** The average is best for both metrics, and Cave03 stands out (0.973 against 0.830 for each of the next three entries). On Floor01, R_p is 0.891, below Weitong (0.909) and Liu (0.905).
- **Figure 6 and Table II disagree in two places.** The figure prints 95.889% under HDL and 27.827% under FAST-LIO, while the table assigns 27.83 to HDL and 95.89 to FAST-LIO. The caption says the 3.55% run covered 690 m; the table lists Corridor01 as 617 m and Corridor02 as 690 m. The second-best value (27.83%) and the 7.8× ratio are the same either way.
- **Figure 7 and Table IV disagree for this paper's own row.** The legend of Figure 7 gives "Our" an area of 0.909 (R_p) and 0.926 (R_r); the table says 0.925 and 0.940. The baseline values agree between the two.

## Limitations

- **No ablation.** There is no run of SuperLoc with the prior always on, with the prior switched by a Hessian threshold, or with the prior removed. The two localization baselines have no second odometry at all. So the tables show that "a good LiDAR-inertial localizer plus a second odometry plus this weighting" beats "LiDAR-inertial only"; they do not isolate how much comes from *predicting* the risk or from the counting-based weights.
- **The second odometry is unspecified.** The paper never says which source supplied the relative poses in each experiment, or what happens when that source degrades too. In a dark cave, a camera is not a safe fallback.
- **A relative measure cannot see uniform poverty.** If all six directions are equally badly constrained (a wide empty field with a few returns), the shares are still even and the confidence is high. This is our observation; the paper's hypothesis is that well-structured scenes spread constraints evenly, and it does not test the reverse.
- **Axis-aligned labels.** Labels are counted along the world x, y, z axes. A corridor that runs diagonally in the world frame is degenerate along a direction that is neither x nor y, and the starvation is split between two labels. The paper does not discuss this case.
- **One label per match, no magnitudes.** A match that constrains yaw strongly and x weakly counts only for yaw. Measurement noise, range and incidence angle do not enter. How translation and rotation scores are compared is not stated.
- **"Covariance" is not a covariance.** Σ_cov is a diagonal matrix of normalized counts. It is useful as a weight, but it is not a statistically calibrated uncertainty and should not be passed downstream as one.
- **Evaluation gaps.** The localization experiments report only the map outlier rate at a single 10 cm threshold, with no trajectory error. The ATE and robustness tables evaluate the odometry system on SubT-MRS, and the paper does not say precisely which of the new modules were active there. Several numbers disagree between text, tables and figures (see above).
- **Scope.** A prior map and an initial pose are required. Re-localization after getting lost (the kidnapped-robot problem) is left for future work.

## Questions you might have

**Q. The matrix C is the Hessian JᵀJ. So what is actually new compared with eigenvalue methods?**
The ingredients are the same; the summary statistic is different. Eigenvalue methods ask "how large is the curvature in the weakest direction?", which depends on the number of points, their range and the sensor, so the threshold moves from site to site. SuperLoc asks "what share of the matches supports each axis?", which is a ratio and so roughly scale-free. It also uses the result differently: not to freeze a direction but to set the weight of an outside measurement.

**Q. Why is "before optimization" better than "during optimization"? The Hessian is available at the first iteration too.**
The paper's argument is about timing and stability: Hessian analysis happens inside the solver, when the ill-conditioned problem has already been set up, and it is numerically unstable in exactly the degenerate cases. The counting step needs only points and normals, so the prior can be added to the graph before the solver runs. Our reading is that the practical difference is less about milliseconds and more about architecture: the decision is made in the front end and does not depend on the solver's state.

**Q. Is the method really threshold-free? There is a 0.2 in the text.**
The weighting itself is continuous: the prior weight is 1 − confidence, with no switch. The 0.2 is reported as an empirical marker ("high likelihood of degradation") that the authors did not need to adjust between scenes. The shaded bands in Figures 4–6 look like gated intervals, but the paper does not say whether the implementation gates the prior at 0.2 or always adds it with a small weight.

**Q. What if the other odometry is wrong?**
Then the error goes straight into the pose along the degenerate direction, because that is where LiDAR has no say. The method decides *when and where* to trust the second source, not *whether it deserves trust*. The paper does not evaluate this case.

**Q. How does this compare with X-ICP?**
The paper cites X-ICP only as support for the statement that degeneracy is a lack of constraints. From general knowledge, not from this paper: X-ICP also analyses the contribution of individual correspondences, but along the eigenvectors of the Hessian, and it handles degeneracy by constraining the optimization in the non-localizable directions rather than by weighting an external odometry. SuperLoc's fixed-axis counting is cruder and cheaper. The two are not compared experimentally here.

**Q. What would I need to run it?**
A prior point-cloud map, an initial pose, a LiDAR with an IMU, and a second source of relative motion. The paper announces a release of code and of datasets from eight environments with ground-truth maps, and prints the project page on the first page. The measured speed is 22 frames per second on a desktop 8-core CPU; no embedded timing is given.

## Practical lens

**Where it fits a parking stack.** This is the localization layer of an automated valet parking stack: a car on a prior garage map, with LiDAR and IMU, where the aisles are corridors. The part that matters most here is that a car already has the "alternative odometry" for free, namely wheel odometry, which is good over short distances and exactly in the forward direction that aisles leave unobserved. The idea of weighting by what the measurement can actually tell you is close in spirit to weighted GICP for AVM distortion (Sensors 2023), where the weights were per measurement; here they are per pose direction.

**What would break on a real car.**

- **Repetitive pillars.** Pillars and parked cars do give matches with normals along the aisle, so the x count is not small. But pillars repeat every few metres, and a match to the wrong pillar is a confident wrong constraint. SuperLoc counts constraints; it does not detect ambiguity. A garage can be high-confidence and still alias.
- **A map that has changed.** Parked cars in the prior map are gone the next day. Matches to them are outliers, and the paper states plainly that degeneracy handling is not about outliers.
- **Diagonal aisles.** With world-axis labels, an aisle at 45° splits its degeneracy between x and y. Counting in the vehicle frame avoids this.
- **Planar motion.** For a car on a flat floor, z, roll and pitch are nearly fixed by the ground. With six labels sharing one total, the floor's many z matches lower every other share. A three-label version (x, y, yaw) may be the right one for a car.

**What you could try in a week.** Take existing garage logs, compute normals, and plot the six confidence values along the route next to the smallest eigenvalue of the ICP Hessian. Check whether the 0.2 marker really separates the aisles that drift from those that do not, without retuning between garages. Then add a wheel-odometry relative-pose factor weighted by 1 − confidence to a scan-matching back end and compare three variants on the same logs: no prior, prior always on, prior weighted. That is precisely the ablation this paper is missing.

**Paper opportunity.** The confidence needs only points and normals, so it can be computed *offline for every pose on the prior map*. That gives a localizability map of the garage before the car ever drives. A planner could then prefer routes and parking manoeuvres that keep all of x, y and yaw observable, or schedule a pass near a distinctive structure before a tight manoeuvre. "Localizability-aware planning for parking" joins sampling-based parking planning (for example TargetTree-RRT\*, T-ASE 2022, and its successors) with robust SLAM, and this paper supplies a cheap enough metric to put inside a sampling-based planner's cost.

## Key terms

- **Map-based localization**: estimating the pose by aligning each scan to a previously built map, given an initial pose.
- **Point-to-plane residual**: the distance from a scan point to the map surface, measured along the surface normal.
- **Degeneracy**: a scene that leaves one or more pose directions unconstrained, so many poses fit equally well.
- **Alignment risk**: the paper's term for the chance that a scan registration will fail, predicted from the matches before optimizing.
- **Observability label**: the one pose direction (x, y, z, roll, pitch, yaw) that a match constrains most.
- **Confidence (γ)**: a direction's share of the labels times 6; 1 for an even split, near 0 for a starved direction.
- **Pose prior factor**: a factor that ties the estimated motion between two frames to the motion reported by another odometry source.
- **Active sensor fusion**: adding that prior with a weight of 1 − confidence per direction, instead of fusing every sensor with fixed weights.
- **Outlier rate**: the percentage of points in the produced map that lie more than 10 cm from the ground-truth map.
