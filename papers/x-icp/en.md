> **TL;DR** X-ICP checks, inside every ICP iteration, which of the six pose directions the LiDAR matches can really determine. A direction with no information keeps the odometry prior, a direction with a little information gets a small controlled update, and the rest are optimized as usual. On a 522 m walk through a mine with a legged robot it ends 0.27 m from the true end point, against 6.37 m and 24.17 m for the two standard methods.

> **Why it is a classic:** It moved LiDAR degeneracy handling from "threshold the smallest eigenvalue" to a per-direction, three-level analysis that acts *inside* the ICP solver.

| At a glance | |
|---|---|
| **Task** | Keep scan-to-map LiDAR registration from drifting in tunnels, open fields and other places where the geometry does not pin down every direction |
| **Input → output** | One LiDAR scan + the map + an odometry pose prior → a 6-DoF pose, plus a label (full / partial / none) for each of the six directions |
| **Core idea** | Count how many matches are well aligned with each principal direction, then add one hard equality constraint to the ICP solve for every direction with too few |
| **Tested on** | 3 simulated scenes and 3 real sites (mine 522 m, construction site 153 m, park 235 m) with an ANYmal C legged robot, Velodyne VLP-16 and Ouster OS0-128 |
| **Headline result** | Mine, VLP-16: end error 0.27 m vs 6.37 m (Zhang et al.) and 24.17 m (Hinduja et al.); the same four parameters in every Velodyne test |
| **Code** | The paper gives no code link; its project page hosts data and supplementary material |

## Why this paper

A LiDAR in a long tunnel sees two walls, a floor and a ceiling. Move one metre forward and the scan looks exactly the same, so the scan says nothing about where the robot is *along* the tunnel. ICP does not know this. It still returns a full 6-DoF pose, and the value along the tunnel is whatever the noise produced. The result is called **LiDAR slip**: the robot walks straight, and the map stretches or shrinks.

Parking garages have the same geometry. A long aisle between two rows of parked cars is a tunnel, and so is a ramp. X-ICP is the clearest recipe we know for two questions: *which* directions can the current scan determine, and *what* should the solver do in the others.

After this post you should be able to write the detector yourself. It is a small addition to an existing point-to-plane ICP: two 3×3 eigen-decompositions, a dot product per match, two sums and a decision tree.

## Before you read

- **ICP and point-to-plane.** ICP (Iterative Closest Point) aligns a new scan to a map. It pairs each scan point with its nearest map point, finds the small motion that reduces the distances, and repeats until the motion stops changing. In the **point-to-plane** version the distance is measured only along the surface normal of the map point. One pair therefore tells you about motion along its normal, and nothing about sliding along the surface. A point on a wall says "you are 3 cm too close to the wall". It cannot say whether you slid 1 m along the wall.
- **Scan-to-map.** The new scan is aligned to the map built from all earlier scans, not just to the previous scan. This drifts much less, and it is the step where the pose of the robot in the map is decided.
- **The Hessian and its eigenvectors.** One ICP step solves a 6×6 linear system A′x = b′, where x holds a small rotation r (3 numbers) and a small translation t (3 numbers). A′, the Hessian, adds up how strongly all pairs together constrain each direction. An **eigenvector** of A′ is a direction in which this strength has one clean value, the **eigenvalue**. A large eigenvalue means many pairs push back when you move that way. A tiny one means almost nothing changes when you move that way.
- **Degeneracy.** When the scene does not constrain a direction, the eigenvalue for it is close to zero. Solving the linear system divides by that eigenvalue, so tiny noise in b′ becomes a large motion. The solver "finds" a displacement that is not there.
- **Pose prior.** ICP needs a starting guess. Here it comes from leg odometry (IMU plus joint encoders). It drifts, but it does not depend on the scene geometry, so it still works in a tunnel. X-ICP's whole strategy is "where the scan is blind, keep what the prior said".
- **Equality constraint and Lagrange multipliers.** An equality constraint is a rule that must hold exactly during an optimization, for example "the update along direction v is zero". Lagrange multipliers are the standard way to solve least squares with such rules: one extra unknown is added per rule, and the enlarged linear system gives the best solution that obeys all of them.

## The problem

The paper lists four error sources of ICP: local minima, sensor noise, a bad initial guess, and **too few geometric constraints from the environment**. It attacks the last one. Tunnels, wide open spaces, tight corridors and narrow doorways are the usual examples.

Existing methods end in one threshold on a summary of the Hessian.

| Approach | How it works | Where it fails |
|---|---|---|
| Condition number, determinant, D-optimality | One number for all six directions, compared with a threshold. | Says "something is wrong", not which direction. Depends on scene and sensor. |
| Zhang et al. (solution remapping) | A direction is degenerate if its eigenvalue is below a threshold. After solving, the solution is projected onto the good directions. | The threshold depends on sensor and scene. Binary. The fix comes after the solve. |
| Hinduja et al. | Sets that threshold automatically from the relative condition number. | In this paper's tests it is too pessimistic and leans on the prior. |
| Learned detectors | A network predicts localizability from the scan. | Needs training data; the one closest to this work handles only scan-to-scan registration. |

The paper names three weaknesses of the eigenvalue threshold, the method most LiDAR SLAM systems use.

- **The threshold is not portable.** An eigenvalue grows with the number of points. A 128-beam LiDAR gives larger eigenvalues than a 16-beam one in the same tunnel, so a threshold tuned for one misses the degeneracy on the other.
- **Rotation and translation have different scales.** Translation entries of the Hessian are built from unit normals, rotation entries from p × n, which grows with the distance of the point. One threshold cannot serve both.
- **It is binary and comes too late.** A direction with a little real information is trusted fully or thrown away. And the projection assumes the good directions were not disturbed, although in a badly degenerate scene the solve may already have diverged.

## Key idea

Do not ask "how large is the eigenvalue?" Ask **"how many matches really speak about this direction?"** Then write the answer into the ICP solve as a hard rule.

Each match is a point p with a surface normal n. The paper reads it as a small wrench from mechanics: a force along n, and a torque τ = p × n around the sensor. A force can stop a translation along itself. A torque can stop a rotation about itself.

![Figure 4. A 2D example. The red dot is the LiDAR, green arrows are points p, blue arrows are normals n, and the orange arrow v_t1 is one principal direction. Normals n1, n2, n3 have a component along v_t1, so they help to locate the sensor in that direction; n4 is perpendicular to it and does not. The torques also differ: τ1 > τ3 > τ2 ≈ 0, because p2 and n2 are almost parallel. (From the paper.)](fig2.jpg)

Look at Figure 4. The wall with n4 is parallel to v_t1, so sliding along v_t1 does not change the distance to that wall: n4 says nothing about v_t1. The curved wall with n1 and n3 faces partly along v_t1, so those points do speak about it. For rotation, p2 points straight at its wall (p2 and n2 are parallel), so turning the sensor does not change that distance and the torque is zero.

**An analogy.** Think of every match as a witness who can only testify about motion along its own normal. In a tunnel, thousands of witnesses talk about left-right and up-down, and nobody talks about forward-backward. The eigenvalue method measures how loud the room is in each direction, and loudness depends on how many witnesses the sensor brought. X-ICP ignores the mumblers and counts the clear statements per direction. If a direction has too few, the witnesses do not decide it, and the odometry's earlier statement stands.

| | Eigenvalue threshold | X-ICP |
|---|---|---|
| What is measured | Size of an eigenvalue | Number of well-aligned matches |
| Rotation and translation | One threshold | Analysed separately |
| Answer | Degenerate or not | full, partial or none |
| Where the fix is applied | After the solve | Inside the solve, every iteration |
| Tuning across sensors | Threshold per sensor and scene | One noise filter κ_f per sensor; the three count thresholds stay |

## How it works

```flow
1. Prior and de-skew | Leg odometry gives the starting pose; the scan is undistorted and moved into the map.
2. Match | Each scan point is paired with its nearest map point and that point's surface normal.
3. Find the principal directions | Eigen-decompose the translation and rotation blocks of the Hessian separately: three directions each.
4. Score and filter | Project every normal and normalized torque onto each direction, drop weak scores, sum the rest into L_c and L_s.
5. Categorize | A decision tree labels each of the six directions full, partial or none.
6. Constrain and solve | Add one equality constraint per partial or none direction, solve, update the pose, go back to step 2.
```

![Figure 2. The pipeline. Left: the LiDAR scan and the pose prior. Right (green): the ICP loop. Matching produces normals n and torques p × n; "Localizability Detection" labels the directions; "Localizability Aware Opt." solves the constrained problem and sends the pose update back to matching. (From the paper.)](fig1.jpg)

In Figure 2, everything outside the two yellow boxes is an ordinary scan-to-map ICP. X-ICP adds only those two boxes, between matching and the pose update. The paper calls them the Loc.-Module (steps 3 to 5) and the Opt.-Module (step 6).

### Step 1: Prior and de-skew

**In:** a raw scan and the leg odometry. **Out:** an undistorted scan, placed in the map at the prior pose.

The robot moves while the LiDAR spins, so the points of one scan are taken from slightly different poses. The driver removes this distortion using the odometry. The same odometry gives the initial transformation T_init, which moves the scan into the map frame so that nearest-neighbour search has a chance of finding the right partners.

Why it matters for this paper: in a "none" direction the final pose will be exactly this prior. The leg odometry comes from the IMU and the joint encoders, and its quality depends on detecting foot contact, which gets worse on rough ground. The paper says plainly that X-ICP "performs better with a robust state estimator compared to a dead-reckoning system". The mapping pipeline is ANYbotics' scan-to-map ICP built on libpointmatcher, running at 5 Hz.

### Step 2: Match

**In:** the transformed scan and the map. **Out:** N matched pairs (p, q, n).

For each scan point p, a k-d tree search finds the closest map point q, with its unit surface normal n. N is the number of pairs that survive matching. ICP then looks for the rotation R and translation t that minimise the point-to-plane cost:

```
cost(R, t) = Σ_i ( ((R·p_i + t) − q_i) · n_i )²
```

In words: move every scan point by (R, t), measure how far it still is from its partner **along the partner's normal**, square, and add up.

For a small motion this becomes a linear least-squares problem. Each pair contributes one 6-vector

```
a_i = [ p_i × n_i ,  n_i ]          (3 rotation entries, 3 translation entries)

A′ = Σ_i a_i a_iᵀ                   (6×6 Hessian)
b′ = Σ_i a_i · ( n_iᵀ (q_i − p_i) ) (6-vector)

solve  A′ x = b′ ,   x = [ r , t ]
```

In words: a_i says which motions pair i can feel. Its translation part is the normal. Its rotation part is the torque p × n. The Hessian adds up all these "feelings", and b′ adds up the measured errors in the same directions.

A two-line example. A point 2 m ahead of the sensor, p = (2, 0, 0), lies on a wall whose normal points sideways, n = (0, 1, 0). Then p × n = (0, 0, 2), so a = [0, 0, 2, 0, 1, 0]. This pair feels translation in y and rotation about z (yaw), and nothing else. It is blind to x, to z, to roll and to pitch.

### Step 3: Find the principal directions

**In:** the pairs. **Out:** three translation directions and three rotation directions.

The matched pairs are first moved back into the LiDAR frame. A torque is p × n, and p measured from the map origin could be hundreds of metres long. Measured from the sensor, the size of the map no longer matters.

The Hessian has four 3×3 blocks:

```
A′ = [ A′_rr  A′_rt ]
     [ A′_tr  A′_tt ]

A′_tt = Σ n nᵀ                 (translation only)
A′_rr = Σ (p × n)(p × n)ᵀ      (rotation only)
```

X-ICP takes only A′_tt and A′_rr and eigen-decomposes each on its own: A′_tt = V_t Σ_t V_tᵀ and A′_rr = V_r Σ_r V_rᵀ. The columns of V_t are three translation directions (v_t1, v_t2, v_t3), the columns of V_r three rotation axes (v_r1, v_r2, v_r3).

Three reasons for doing it this way:

- **Scale.** Metres and radians are different things. Decomposing the full 6×6 matrix mixes them, and the paper says this "will complicate setting heuristic free" parameters.
- **Orientation.** The directions come from the data, not from the map or robot axes. A tunnel that runs diagonally through the map is found as easily as one along x. A-3 in Figure 7 shows exactly that case.
- **The eigenvalues are thrown away on purpose.** They would be the natural measure of information, but they change with sensor and scene. X-ICP keeps only the directions and measures the information itself in step 4.

A quick picture: in a straight tunnel along x, every normal has an x-component near zero. Then A′_tt ≈ diag(0, a, b), and its weakest eigenvector is the x-axis. That is v_t1, the direction the next steps will test.

### Step 4: Score and filter

**In:** the pairs and the six directions. **Out:** two numbers per direction, L_c and L_s.

**4a. Build the information vectors.** For translation, the information of a pair is its normal n. For rotation, it is the torque divided by its own length:

```
F_t = rows  n_i
F_r = rows  (p_i × n_i) / ‖p_i × n_i‖
```

Without the division a far wall would count more than a near one just because p is long. The paper calls this moment normalization. Two details: a pair whose torque is close to zero (p and n nearly parallel, like p2 in Figure 4) is dropped, and the division is applied only when ‖τ‖ ≥ 1, so that small torques are not blown up to full strength.

**4b. Project onto the directions.**

```
I_t = | F_t · V_t |        I_r = | F_r · V_r |        (N × 3 each, absolute values)
```

Each entry is the cosine of the angle between one pair's vector and one eigenvector. 1.0 means "this pair speaks exactly about this direction". 0.0 means "it says nothing". The paper uses the cosine itself, not its square, so that small contributions are not compressed further.

![Figure 3. The detection module. A: a histogram of the scores for one direction; most pairs sit near zero (red, filtered out) and a small group sits near 1 (green, strong). B: vectors inside the 45° cone around the eigenvector v_j are "strong" (s1); vectors between that cone and the κ_f limit are "weak" (w1). C: the decision tree from L_c and L_s to full, partial or none. (From the paper.)](fig4.jpg)

**4c. Filter and sum.** Figure 3-A shows the typical histogram of scores for one direction: a huge pile near zero and a small bump near 1.

```
I′_c(i, j) = I(i, j)  if I(i, j) ≥ κ_f,  else 0          L_c(j) = Σ_i I′_c(i, j)
I′_s(i, j) = I′_c(i, j)  if I′_c(i, j) ≥ cos 45°, else 0   L_s(j) = Σ_i I′_s(i, j)
```

- Scores below κ_f are set to zero, because they cannot be told apart from sensor and normal-estimation noise. κ_f = cos 80° ≈ 0.17 for the Velodyne VLP-16. For the Ouster OS0-128, which has noisier points according to the authors, κ_f = cos 60° = 0.5: everything more than 60° away from the direction is ignored.
- **L_c** (combined) is the sum of all surviving scores for direction j.
- **L_s** (strong) is the sum of only the scores of at least cos 45° ≈ 0.71, the green cone in Figure 3-B. The paper notes that L_s is less sensitive to sensor noise; what can still fool it is a wrong correspondence.

A numeric example with five pairs and one direction. Scores: 0.05, 0.10, 0.30, 0.80, 0.95. After the κ_f = 0.17 filter: 0, 0, 0.30, 0.80, 0.95. So L_c = 2.05 and L_s = 0.80 + 0.95 = 1.75.

Since a score is at most 1, L_c and L_s read roughly as "the number of well-aligned pairs". That is why one set of thresholds can serve a sparse and a dense sensor: 200 well-aligned pairs are 200 well-aligned pairs, whatever the total.

![Figure 19, lower half. Real score histograms for all six directions at one moment on the open construction site (bins: red = filtered, yellow = weak, green = strong). v_t1, v_r1 and v_r2 have tall bars near 1: plenty of information. v_t2 and v_t3 have almost nothing beyond the red zone: non-localizable. v_r3 has a single small bar near 1: few but clear pairs, so it is partially localizable. (From the paper.)](fig8.jpg)

Figure 19 shows what the scores look like on real data. Compare v_t1 (top left) with v_t2 (top middle). Both have many pairs, but for v_t2 nearly all of them sit below 0.17 and are thrown away. Then look at v_r3 (bottom right): the pile near zero is the same, but there is one small bar at 1.0. Those few pairs are what the "partial" category exists for.

### Step 5: Categorize

**In:** L_c and L_s for one direction. **Out:** a label. The tree in Figure 3-C runs six times, once per direction.

Three thresholds are used in every experiment: κ1 = 250, κ2 = 180, κ3 = 35.

| Category | Rule | Meaning |
|---|---|---|
| full | L_c ≥ 250 or L_s ≥ 180 | Enough information. Solve as usual. |
| partial | not full, and L_c ≥ 180 or L_s ≥ 35 | Sparse but real information. |
| none | otherwise | Nothing usable. |

Four quick cases: (L_c, L_s) = (300, 100) is full. (200, 20) is partial because 200 ≥ 180. (60, 40) is partial because 40 ≥ 35, a few strong pairs are enough. (100, 20) is none.

How the paper explains the numbers:

- **κ1 = 250** is the safety line for "full". It "allows the ICP optimization to run with a minimum of 250 perfectly aligned pairs". Setting it higher makes the detector more cautious and costs a little extra computation.
- **κ3 = 35** is the minimum for "partial": it lets the constrained solve "run in a controlled manner with a minimum of 35 sampled pairs". Lowering it accepts more risk.
- **κ2 = 180** lies between them and sets how wide the "partial" band is.

The paper says these values come from "intuitions and the noise properties of point-to-plane ICP" and the basin of convergence of the ICP used. They are not derived.

**Why three levels and not a smooth weight?** The scores are continuous, so a soft penalty would be possible. The authors chose discrete labels because they allow **hard** constraints: a hard constraint is satisfied exactly, so the solve cannot diverge along that direction, and there is no extra weight to balance against the ICP cost.

### Step 6: Constrain and solve

**In:** the labels and directions. **Out:** the pose update x for this ICP iteration.

**6a. One constraint per weak direction.** The directions are first rotated into the map frame, where the registration runs. For a translation direction v the constraint is

```
vᵀ (t − t₀) = 0        (rotation: vᵀ (r − r₀) = 0)
```

In words: the component of the update along v must equal the component of t₀ along v. The solver stays free in every other direction. Geometrically this is a plane with normal v through the point t₀ (Figure 5-A).

- **none**: t₀ = 0. The update along v vanishes, so the pose along v stays where the prior put it.
- **partial**: t₀ comes from a small separate solve (6b). The direction moves, but only as far as the few trustworthy pairs support.
- **full**: no constraint.

![Figure 5. A: a constraint is a plane with normal v_j through the point t₀ (or r₀); the solution must lie on it. B: the ICP cost is a bowl, and the constrained optimum is the lowest point on the ellipse where the plane cuts the bowl. (From the paper.)](fig5.jpg)

**6b. The partial case: re-sampling.** For a partial direction, the pairs that passed the filter for that direction are picked out again. If L_c ≥ κ2 the pairs behind L_c are used; otherwise (L_s ≥ κ3) the pairs behind L_s. A small least-squares problem with only those pairs gives the constraint value:

```
translation:  A_re = Σ n nᵀ,            b_re = Σ n nᵀ (q − p),         solve A_re t₀ = b_re
rotation:     A_re = Σ (p×n)(p×n)ᵀ,     b_re = Σ (p×n) nᵀ (q − p),     solve A_re r₀ = b_re
```

In words: ask only the witnesses who speak clearly about this direction how far the scan should move. Because these pairs were chosen for one direction, the small 3×3 system can be badly conditioned in the others. The paper solves it with LU decomposition with pivoting and RIF preconditioning, and only the component along v is used through the constraint.

**6c. Solve everything together.** Each constraint becomes one row of a matrix: [0 0 0, vᵀ] for a translation direction, [vᵀ, 0 0 0] for a rotation direction, with right-hand side vᵀt₀ or vᵀr₀. Stacked, they read C x = d, with at most six rows. The problem is now

```
minimise ‖A′x − b′‖²   subject to   C x = d
```

and with Lagrange multipliers λ (one per row) it becomes one larger linear system, written here in the paper's notation, which the paper solves by SVD:

```
[ 2AᵀA  Cᵀ ] [ x ]   [ 2Aᵀb ]
[  C    0  ] [ λ ] = [  d   ]
```

A two-variable example of what this does. Minimise (x − 3)² + (y − 2)², so the unconstrained answer is (3, 2). Add the constraint "x = 0" (a "none" direction along x). The system is 2x + λ = 6, 2y = 4, x = 0, which gives x = 0, y = 2, λ = 6. The y-answer is untouched and x stays put. With a partial constraint "x = 0.5" the answer is (0.5, 2). Figure 5-B shows the same thing as a picture: the bowl is the ICP cost, the plane is the constraint, and the solution is the lowest point of the bowl on the plane.

**Every iteration.** Steps 2 to 6 run in **every** ICP iteration. As the scan slides into place the matches change, and so can the labels. The ablation below shows that computing the labels only once per scan is clearly worse.

**All settings in one place.**

| Setting | Value |
|---|---|
| ICP | point-to-plane, scan-to-map, 5 Hz, libpointmatcher-based |
| κ_f (noise filter) | cos 80° ≈ 0.17 (VLP-16), cos 60° = 0.5 (OS0-128) |
| Strong-score limit | cos 45° ≈ 0.71 |
| κ1, κ2, κ3 | 250, 180, 35, in all experiments |
| Prior | ANYmal leg odometry (IMU + joint encoders) |
| Computer | Intel i7-9750H laptop CPU, single thread |

## Worked example

**Part 1. A parking aisle.** Toy numbers for illustration, not from the paper. The car drives down a garage aisle, and x points along the aisle. Of about 4,000 matches, 1,800 lie on the floor and ceiling and 2,000 on the parked cars and walls at the sides. Their normals are almost perpendicular to x, with a score of about 0.05 along x. A few pairs lie on surfaces that face along the aisle, such as pillar faces or an end wall.

First, why the filter matters. Without it the 2,000 side pairs would add 2,000 × 0.05 = 100 to L_c along x: noise posing as information. With κ_f = 0.17 they add 0.

| Where the car is | Pairs facing along x | L_c / L_s | Label for x |
|---|---|---|---|
| Mid-aisle, cars only | 20 at 0.9, 60 at 0.3 | 36 / 18 | none |
| Two pillars in view | 60 at 0.9, 60 at 0.3 | 72 / 54 | partial |
| Near the end wall | 400 at 0.95 | 380 / 380 | full |

- **none.** ICP may still correct sideways position, height, roll, pitch and yaw. Along the aisle it changes nothing, and the position along x is the one from odometry.
- **partial.** L_s = 54 ≥ 35, so the 60 strong pillar pairs are solved alone. If they say "5 cm further forward", the update along x is fixed to 5 cm, and the thousands of side pairs cannot pull it elsewhere.
- **full.** Ordinary ICP.

**Part 2. The paper's simulated tunnel.** The paper builds three simulated scenes, each with a known blind direction.

![Figure 7. The three simulated scenes with the robot path in red. A: corridors plus an open hall (combined degeneracy). B: a cylindrical room, where rotation about the vertical axis (cyan arrow) is degenerate. C: a semi-circular tunnel, where translation along the axis (yellow arrow) is degenerate. Inset A-3 shows a corridor that is not aligned with the map axes x, y. (From the paper.)](fig7.jpg)

Take scene C in Figure 7, the straight tunnel with a semi-circular cross-section. Noise is added to the prior on purpose (for example σ = 0.0125 m and 0.005 rad at 0.5 m/s and 0.2 rad/s), so that blind trust in the prior is penalized.

![Figure 8. Top: maps of the simulated tunnel from X-ICP and Zhang et al., colored by error (blue 0 m, red 0.35 m). Middle: X-ICP's labels over time; only v_t1 leaves "full" (blue), going to "partial" (orange), "none" (red) and back. Bottom: Zhang et al. flag three directions as degenerate (red). (From the paper.)](fig6.jpg)

| Time (approximate, read off the plot) | X-ICP | Zhang et al. |
|---|---|---|
| 0 to 12 s | All six directions full | All well-constrained |
| about 12 s | v_t1 turns partial briefly | First direction flagged |
| about 13 to 28 s | v_t1 is none, the other five full | Up to three directions flagged |
| after 28 s | v_t1 partial, then full | Flags clear one by one |

The tunnel has one blind direction, its axis, and X-ICP finds exactly one. The eigenvalue threshold flags three, which the paper calls incorrect. In the error map the X-ICP tunnel stays blue and green, while the Zhang map shows red and drift along the axis. The short orange stretch at each end of the red bar is the "partial" label doing its job: as the tunnel mouth comes into view, a few pairs start to speak about the axis before there are enough for "full".

**Part 3. The other two simulated scenes.**

- **Cylinder (B).** Only rotation about the vertical axis is degenerate, and only when the robot is near the centre: there, every wall point is seen head-on, p and n are parallel, and the torques vanish (our explanation, using Figure 4). X-ICP's "none" intervals coincide with the times the robot is near the centre. Zhang et al. flag degeneracy when the robot is near the wall instead, which the paper calls incorrect and attributes to the changing number of observed points.
- **Corridors plus open hall (A).** 246 m at 0.5 m/s, this time with a perfect prior for all methods. X-ICP reports one "none" axis in the corridors, and two more only in the 200–300 s interval, when the robot is in the open hall (two translations along the ground and yaw). Hinduja et al. are pessimistic throughout and simply follow the perfect prior, so they drift less than Zhang et al., whose map breaks because rotation degeneracy goes undetected.

## Results

**Setup.** An ANYmal C quadruped carries a Velodyne VLP-16, an IMU and joint encoders. Scan-to-map point-to-plane ICP runs at 5 Hz. Zhang et al. (eigenvalue threshold 120) and Hinduja et al. are re-implemented in the same pipeline and get the same prior. Ground truth comes from a Leica RTC360 survey scanner. Three metrics, all computed with the EVO package:

- **APE** (absolute pose error): how far the estimated trajectory is from the true one, pose by pose, after aligning the two. It measures global accuracy. The paper aligns either the first 15 m (about 200 poses) or only the first pose.
- **RPE** (relative pose error): the error accumulated over each 10 m of travel. It measures local drift.
- **End error**: the distance between the last estimated position and the true one.

**Seemühle underground mine, 521.8 m, VLP-16.** Rocks and rails make the feet slip, so the prior is noisy, and a long tunnel with smooth arched walls leads in and out. Values are mean (standard deviation).

| Method | APE trans. [m] | APE rot. [°] | End error [m] |
|---|---|---|---|
| **X-ICP** | **2.05 (1.23)** | **2.55 (0.76)** | **0.27** |
| Zhang et al. | 3.36 (1.74) | 4.06 (1.37) | 6.37 |
| Hinduja et al. | 5.79 (5.26) | 7.67 (4.72) | 24.17 |

The table above uses the first-15-m alignment. With only the first pose aligned:

| Method | APE trans. [m] | APE rot. [°] |
|---|---|---|
| **X-ICP** | **2.45 (1.35)** | **2.50 (1.03)** |
| Zhang et al. | 3.73 (1.80) | 4.11 (1.52) |
| Hinduja et al. | 8.16 (4.83) | 8.03 (4.73) |

RPE per 10 m travelled:

| Method | RPE trans. [m] | RPE rot. [°] |
|---|---|---|
| **X-ICP** | **0.17 (0.12)** | **0.86 (0.42)** |
| Zhang et al. | 0.20 (0.14) | 0.93 (0.51) |
| Hinduja et al. | 0.26 (0.14) | 1.28 (0.74) |

![Figure 1. Top left: the ground-truth map of the mine with the robot path in red; the straight part from A to C is the tunnel. Top right: photos at A, B, C. Bottom: the maps of the three methods, colored by distance to the ground truth (blue 0 m, red 5 m). X-ICP keeps the tunnel blue; with the other two it splits or turns red. (From the paper.)](fig3.jpg)

![Figure 11. Labels over the mine run of about 900 s. Top: X-ICP flags only v_t1, at the start and the end, when the robot is in the tunnel; the zoom below shows it switching between partial (orange) and none (red). Middle: Hinduja et al. flag up to four directions for most of the run. Bottom: Zhang et al. flag the tunnel on the way in and on the way back, plus a second direction at times. (From the paper.)](fig9.jpg)

Figure 11 is the best single picture of the difference between the three detectors. In the top panel one row, v_t1, lights up twice: roughly 35–150 s on the way in and 760–880 s on the way back (read off the plot). Everything else stays blue for 15 minutes. In the zoomed strip, orange patches appear inside the red: the paper links these to the bend of the tunnel (point B in Figure 1), where a little information along the axis becomes visible. On the way back the label is mostly orange, so the tunnel direction is being updated from a few good pairs instead of left to the slipping legs.

**Ablation.** Xs-ICP is a simplified version: no partial category (a direction is fine if L_c ≥ 250 or L_s ≥ 180, otherwise "none"), and labels computed only in the first ICP iteration of each scan. Same mine run, VLP-16, first-15-m alignment.

| Variant | End error [m] | APE trans. [m] | APE rot. [°] |
|---|---|---|---|
| X-ICP | 0.27 | 2.05 (1.23) | 2.55 (0.76) |
| Xs-ICP | 5.34 | 2.29 (1.22) | 3.06 (1.19) |

| Variant | RPE trans. [m] | RPE rot. [°] |
|---|---|---|
| X-ICP | 0.17 (0.12) | 0.86 (0.42) |
| Xs-ICP | 0.19 (0.13) | 0.85 (0.47) |

**Run time.** Total time of one scan-to-map registration on the Rümlang data, single thread, mean (standard deviation) in ms.

| CPU | X-ICP | Xs-ICP | ICP without detection |
|---|---|---|---|
| Intel i7-9750H (laptop) | 32.19 (10.7) | 29.42 (9.35) | 20.05 (2.21) |
| Intel i9-13900K (desktop) | 12.65 (3.51) | 11.14 (3.1) | 11.1 (1.45) |

How to read these numbers:

- **The end error is the headline.** Zhang et al. track well until the tunnel on the way back, then slip. Hinduja et al. flag far too many directions (Figure 11, middle), lean on the noisy leg odometry, and end 24 m away.
- **Local accuracy differs less.** RPE per 10 m is 0.17 m for X-ICP and 0.20 m for Zhang et al. Degeneracy hurts in a few places, and those places decide the end error.
- **Two alignments, same ranking.** Aligning only the first pose makes every number a little worse, likely because a small heading error at the start is not averaged out (our reading), but the order of the methods does not change.
- **Same mine, Ouster OS0-128.** All methods improve, and Zhang et al. now finish without large drift. But their detector hardly fires in the tunnel any more, because denser points give larger eigenvalues. X-ICP still labels the tunnel with only κ_f changed, and its map shows less error in the inner part of the cave. This run has error maps and label plots but no table.
- **Ablation.** The end error grows about 20-fold (0.27 → 5.34 m) while rotation RPE is unchanged. In the tunnel on the way back, X-ICP is mostly "partial" where Xs-ICP says "none" and relies fully on the prior. The two changes in Xs-ICP are not tested separately.
- **Cost.** 32 ms fits easily in the 200 ms of a 5 Hz pipeline. The baseline was measured only on the first 150 s of the run, before the degenerate part, so it is not a like-for-like comparison. Per ICP iteration the paper's scalability plot shows an overhead of roughly 0.5–1.5 ms for Xs-ICP, 1–4 ms for X-ICP with one blind direction and 2–6 ms with three, between 5,000 and 21,000 matches (read off the plot), growing linearly with the number of matches. Where nothing is degenerate, the paper calls the extra cost negligible.

**Rümlang construction site (153 m).** The robot starts beside a garage-like structure, walks into open flat ground, turns on the spot a few times and returns. In the open, two translations along the ground and yaw are degenerate. Zhang et al. give a broken map: one threshold cannot handle rotation and translation together. Hinduja et al. do better here, because leg odometry is good on flat concrete, but walls come out blurred. X-ICP labels two translation directions "none" and one rotation direction mostly "partial".

![Figure 14, upper half. L_c for all six directions over the construction-site run (top), and a zoom on 145–205 s for the three weak ones (bottom). The orange band is the region below κ1 = 250 where the detector is active. Three directions (v_t3, v_r3, v_r2) stay in the thousands; the other three fall to roughly 50–150. (From the paper.)](fig10.jpg)

Figure 14 shows the raw quantity behind the labels. Note the y-axis of the upper plot: 1e4. The three healthy directions have L_c of 4,000 to 12,000, the three weak ones drop to about 50–150 in the open area (read off the plot). The gap is more than an order of magnitude, which is why a fixed threshold of 250 works. In the zoom the weak directions sit below κ2 = 180 most of the time, so whether they are "partial" or "none" is decided by L_s against κ3 = 35. The paper reports that the strong contribution of v_r1 repeatedly peaks above 35, which makes it mostly "partial".

(One inconsistency in the paper: the histogram figure for this site, Figure 19, labels the weak directions v_t2, v_t3 and v_r3, while Figures 13 and 14 call them v_t1, v_t2 and v_r1. The numbering of the eigenvectors differs between the figures; the content is the same.)

**Opfikon city park (235 m).** Soft ground and a suspension bridge spoil the leg odometry, and vegetation makes normals unreliable. For Zhang et al. the paper compares thresholds 80, 120 and 200, and uses 200, the best for them. The trees are still smeared compared with X-ICP. Hinduja et al. drift strongly because they lean on the poor prior.

## Limitations

- **The prior has to be good.** In a "none" direction the pose is exactly the prior. With a truly bad initial guess the matches themselves are wrong, and the module cannot help. The authors admit the sensitivity to the initial guess and leave it as future work.
- **Not free of thresholds.** The paper calls the method heuristic-free, but κ_f was changed for the second LiDAR, and κ1 to κ3 rest on intuition about ICP convergence. Counts transfer better than eigenvalues, which is not the same as no tuning. The conclusion itself lists the sensor-dependent parameter as something to improve (it writes κ1 there, although the body text describes κ_f as the sensor-dependent one).
- **Hard switches.** A direction jumps between three labels. Our reading: where labels change often, the jumps may show as small steps in the pose.
- **Cross terms are ignored.** Only the pure rotation and pure translation blocks are analysed. A direction that mixes rotation and translation is not tested as such (our observation; the paper does not discuss it).
- **No uncertainty output.** X-ICP returns a pose, not a covariance. Passing the labels to a factor graph as partial factors is future work.
- **Thin quantitative evidence.** Trajectory errors are reported for one sequence with one sensor; the other real runs are judged from maps. The authors re-implemented both baselines. The baseline thresholds were set by the authors (120, and 200 in the park).
- **It counts, it does not check.** A well-aligned pair from a wrong correspondence counts like a correct one. The paper notes that L_s is affected "by incorrect point correspondence errors".

## Questions you might have

**Q. Why not simply pick a better eigenvalue threshold?**
Because the right value moves with the sensor and the scene. The park experiment shows it: thresholds 80, 120 and 200 give visibly different maps for Zhang et al., and the value that worked in the mine (120) is not the best one there. With the 128-beam Ouster the same 120 hardly detects the tunnel at all. A count of well-aligned pairs is far less sensitive to how many points the sensor delivers.

**Q. The method uses the eigenvectors but distrusts the eigenvalues. Is that not inconsistent?**
No. The eigenvectors only say *which* directions to test, and directions are stable: the weakest direction of a tunnel is its axis for any sensor. The eigenvalues say *how much* information there is, and that number scales with point count and range. X-ICP replaces only the "how much" part, with L_c and L_s.

**Q. How is "partial" different from just letting ICP run?**
In ordinary ICP every pair votes on every direction, so thousands of nearly perpendicular pairs, each with a little noise, can outvote sixty good ones. In the partial case the update along that direction is computed from the well-aligned pairs alone and then fixed as a constraint. The other pairs can still shape the remaining five directions, but they cannot touch this one.

**Q. Why hard constraints and not a soft penalty or a weighted prior?**
The paper discusses it. A continuous version is possible, but then the penalty has to be balanced against the ICP cost and the constraint may be violated. A hard constraint is met exactly, so the solve cannot diverge along that direction. The price is the abrupt switching between labels.

**Q. What happens when the odometry prior is bad?**
In a "none" direction the error of the prior goes straight into the pose, and nothing in X-ICP corrects it until the scene offers information again. That is why Hinduja et al., who flag too many directions, end 24 m off in the mine where feet slip, yet look fine on flat concrete. X-ICP limits the damage by flagging as few directions as possible, and for as short a time as possible.

**Q. Does it work with point-to-point ICP or GICP?**
The paper claims the two modules apply to "any point-to-plane iterative optimization-based registration" and that the optimization module does not depend on the cost function. The detector needs a surface normal per match, so a point-to-point pipeline would have to estimate normals just for the analysis. GICP is not tested; our reading is that the constraint part would carry over directly and the scoring would need the plane normals that GICP's covariances already imply.

**Q. What would I need to run this myself?**
A point-to-plane scan-to-map ICP that exposes its matched pairs and its linear solve, an odometry prior that is independent of the LiDAR, and four numbers (κ_f, κ1, κ2, κ3). The extra work per iteration is two 3×3 eigen-decompositions, one N×6 matrix of dot products, and a small solve for each partial direction. The paper links a project page with data, not a code repository.

## Practical lens

**Where it fits a parking stack.** A garage is a textbook degenerate scene: aisles and ramps are tunnels, and rows of parked cars and identical pillars constrain little along the aisle. X-ICP would sit inside the scan-to-map registration of a LiDAR localization stack, between matching and the linear solve, and nothing else has to change. A car's prior also suits it. On a flat garage floor, wheel odometry with an IMU should be more reliable than legs on rocks (our assumption, untested), and "keep the prior where the scan is blind" is only as good as the prior.

**What would break on a real car.**

- **Label flicker.** A car passes pillars and intersections every few metres, so the label along the aisle would keep switching between none, partial and full. Each switch changes where the pose comes from. This needs hysteresis or smoothing.
- **Parked and moving cars.** Every well-aligned pair counts as a good witness, including the bumper of a car that has moved since the map was built. Dynamic objects must be removed before counting.
- **Long blind stretches.** In a long aisle labelled "none", the position along the aisle is pure wheel odometry, and tyre slip goes straight into the pose.
- **Ramps.** Pitch and translation along the slope are coupled, and X-ICP analyses only the pure rotation and pure translation blocks. It may miss this case (our reading).
- **Accuracy.** A mean APE of 2.05 m over 522 m is good for a mine, not for parking.

**What you could try in a week.** Run only the detection part (steps 3 to 5) offline on garage LiDAR logs. Plot the six labels along the trajectory, in the style of Figure 11, next to the smallest eigenvalue that Zhang's method would use. Also plot L_c for the aisle direction as in Figure 14. Check three things: is the aisle direction "none" in mid-aisle, does it turn "partial" at pillars, and how often does it flicker? If the labels make sense, add the constraints to the existing ICP or GICP and compare the drift on one aisle and one ramp.

**Paper opportunity.** The same count should work for AVM registration. Parking lines are mostly parallel, so AVM registration is blind along the lines (our reasoning), while LiDAR is blind along the aisle. These are often different directions. A localizability-aware LiDAR + AVM fusion, where each sensor is used only in the directions where it has witnesses, would build directly on weighted-GICP AVM SLAM (Sensors 2023). A second idea: a map of "none" directions could tell a parking planner which approach paths keep the car localized.

**What a 2026 reader should take from it.** Four habits. Analyse degeneracy per direction in the eigenspace, not with one number. Treat rotation and translation separately. Count informative matches, because eigenvalues scale with the sensor. Act inside the optimizer at every iteration, not after it.

## Key terms

- **LiDAR degeneracy**: the geometry in view does not constrain some pose directions, for example along a tunnel.
- **LiDAR slip**: the pose slides along a degenerate direction although the robot did not move that way.
- **Localizability**: how well one direction can be estimated from the current matches. Here: full, partial or none.
- **Point-to-plane ICP**: registration that minimizes each point's distance to the tangent plane of its match.
- **Hessian (A′)**: the 6×6 matrix of one ICP step. Its eigenvectors are the principal directions of the problem.
- **Information pair**: one matched point p with its normal n; it contributes n to translation and p × n to rotation.
- **L_c / L_s**: per direction, the sum of all filtered scores / of only the strong scores (within 45°).
- **Equality constraint**: a rule vᵀ(t − t₀) = 0 that fixes the update along one direction during the solve.
