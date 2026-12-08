> **TL;DR** In a long tunnel or on an open field, LiDAR ICP has directions it cannot measure, and it slides along them. This paper puts twelve ways of handling that into one LiDAR SLAM system and tests them on a legged robot, a handheld rig and an excavator. Plain point-to-plane ICP and a robust (Cauchy) loss broke the map in all four SLAM experiments; equality constraints, truncated SVD and inequality constraints never did. In the tunnel the mean absolute error falls from 2.90 m to about 1.1 m. The lesson: use the detected weak directions inside the solver.

| At a glance | |
|---|---|
| **Task** | Stop LiDAR scan-to-map registration (ICP) from sliding along directions the scene cannot constrain, such as the axis of a tunnel |
| **Input → output** | New LiDAR scan + external odometry prior + local map → 6-DoF registered pose, with the weak directions handled by one of twelve strategies |
| **Core idea** | Detect the weak eigen-directions once with a shared detector, then compare what each strategy does with them inside the same SLAM system |
| **Tested on** | Two simulations (a cylinder, a legged robot around a pillar) and three field runs: ANYmal in a forest and open field, a handheld rig in the Ulmberg bicycle tunnel, the HEAP excavator on a construction site |
| **Headline result** | Eq. Con., TSVD and Ineq. Con. never broke a map; P2Plane and Cauchy broke all four; tunnel ATE 2.90 m (plain ICP) → 1.10 m (Eq. Con.) |
| **Code** | Code and data announced as public on the project page, sites.google.com/leggedrobotics.com/perfectlyconstrained |

## Why this paper

Drive a car down a long, straight garage ramp. Walls, floor and ceiling look the same one metre further on. LiDAR ICP can tell precisely how far the car is from each wall, and nothing about how far it has driven. The map ends up with the ramp too short, or with the same section drawn twice.

Many papers tell you when ICP is in this state, called **degeneracy**. Very few tell you what to do once you know. This paper, from the ETH group behind X-ICP, is the field manual for that second step. It holds the detection fixed, swaps in twelve mitigation strategies one at a time, and runs all of them on the same data in the same SLAM system. Along the way it explains, with a short sensitivity analysis, why noise explodes in a degenerate solve, and why the fix has to happen before or during the solve rather than after it.

It is a good first paper on robust SLAM for indoor garages, and a practical one: every method it recommends is a few dozen lines on top of an existing point-to-plane ICP.

## Before you read

- **Point-to-plane ICP.** Every scan point p is matched to a map point q that has a surface normal n. The residual is the distance from p to the plane through q: (Rp + t − q)·n. Because of the dot product, one match only "sees" motion along its own normal. A point on a wall says how far you are from that wall and nothing about sliding along it. ICP alternates matching and solving until the pose stops changing.
- **The Hessian and its eigenvectors.** Write the small pose correction as x = [r, t], three rotation and three translation numbers. Summing the contributions of all matches gives a 6×6 matrix A, the Hessian of the problem. Its eigenvectors are motion directions. Its eigenvalue for a direction says how strongly the matches resist motion in that direction: large means well measured, near zero means unmeasured.
- **Condition number and SVD.** cond(A) = largest eigenvalue / smallest eigenvalue. A large value means at least one direction is barely constrained. When the system is solved by singular value decomposition (SVD), the answer is a sum over eigen-directions, each term divided by its eigenvalue σ. A tiny σ is a huge multiplier for whatever noise lands in that direction.
- **Constrained least squares.** Two textbook ways to stop a solver moving along a direction v. A **hard constraint** v·x = 0 is added with a Lagrange multiplier, an extra unknown whose size says how hard the constraint had to push. A **penalty** (Tikhonov regularization) adds λ‖v·x‖² to the cost, so moving along v is allowed but costs something. An **inequality** −ε ≤ v·x ≤ ε lets the solver move a little, and turns the problem into a small quadratic program (QP).
- **Pose prior and scan-to-submap.** A SLAM system does not start ICP from nothing. An external odometry (legs, wheels, IMU, another LiDAR odometry) gives an initial guess, the **prior**. ICP then refines it by aligning the new scan to a local map, the submap. Whatever ICP does not correct stays at the prior's value.
- **ATE and RTE.** Absolute trajectory error (ATE, or APE) compares each estimated position with the ground truth after one global alignment: it measures long-term drift. Relative error (RTE, or RPE) compares motion over a short distance, here 1 or 2 m of travel: it measures local jitter and slips.

## The problem

**What degeneracy is.** In a straight corridor the walls have normals along ±y and the floor and ceiling along ±z. No surface faces the corridor axis x. Every match has n·x ≈ 0, so the eigenvalue for "translate along x" is close to zero. The cost is a flat valley along x, and every position along the corridor fits equally well. On a flat open field the ground dominates, all normals point up, and three directions are weak at once: x, y and yaw. Around a perfect cylinder, rotation about the axis is unobservable.

**Why it hurts.** Along a weak direction the solver computes (noise) / (tiny eigenvalue). Small errors in normals or matches become large pose errors in exactly the direction nothing can correct. Step 2 below walks through the paper's sensitivity analysis, which makes this precise and adds a twist: a leftover residual makes it worse by the square of the condition number.

**It is not an outlier problem.** Degeneracy is missing information, not bad data. All matches can be perfect inliers and the valley is still flat. This is why the usual robustness tools do not help.

| Approach | How it works | Where it fails |
|---|---|---|
| Robust loss (Cauchy M-estimator) | Down-weights matches with large residuals | Lowers noise but does not change the condition number |
| Smarter point sampling (Gelfand et al., RMS) | Picks a subset of points that conditions the Hessian better | Cannot pick information that is not in the scan. Sensitive to bad normals in vegetation |
| Global registration (Quatro, FGR) | Searches for the globally best alignment, robust to outliers | Assumes informative inliers exist. Every pose along the weak direction is an equally good optimum |
| Skip ICP when degenerate (Prior Only) | Uses the external odometry pose | Also throws away the directions LiDAR measures well, and is only as good as the odometry |
| Sensor fusion (factor graphs, filters) | Lets other sensors cover the weak direction | Leaves the ICP problem itself untouched; the paper deliberately stays inside ICP |

The research gap the paper names: detection has received a lot of work, but how best to *use* a detected degeneracy has not. The only earlier comparison of mitigation methods it found used an RGB-D camera, not a 3D LiDAR, and had no field tests.

## Key idea

Split the problem in two and hold the first half fixed.

1. **Detection.** One shared detector tells every method which eigen-directions are weak.
2. **Mitigation.** Twelve strategies are compared in the same SLAM system, with the same parameters, on the same data.

The methods are sorted along two axes. **Active** methods use the detected weak directions to change the ICP solve. **Passive** methods do not. And a method acts **before, during or after** the optimization. The paper's conclusion is that active methods acting before or during the solve are the reliable ones, and that hard versus soft constraints trade consistency against accuracy.

**An analogy.** A train in fog on a straight track. The rails fix the train sideways and say nothing about how far it has gone. For that, the driver trusts the wheel counter. An active method makes the same split: LiDAR decides the directions it can measure, and the prior keeps the one it cannot. A passive method stares harder at the rails and tries to read a distance out of their noise.

| | A typical degeneracy paper | This paper |
|---|---|---|
| Methods | One new method against a few baselines | Twelve methods, several new to this problem |
| Detector and system | Its own | One detector (X-ICP, simplified) and one Open3D SLAM for all |
| Data | One robot | Legged robot, handheld sensor, excavator, plus simulation |
| Theory | Condition number of A | Sensitivity of the least-squares solve, including the residual |

## How it works

```flow
1. Pre-process | The external odometry prior moves and undistorts the new scan.
2. Match and linearize | Nearest neighbours in the submap, normals from 10 points, summed into a 6×6 Hessian A and a vector b.
3. Detect weak directions | Eigen-decompose the rotation and translation blocks of A; a simplified X-ICP check labels each direction localizable or not.
4. Solve with one method | The only step that differs between the twelve strategies.
5. Iterate | Up to 30 ICP iterations, stopping when the update is below 0.01 m or 0.001 rad.
6. Map | Open3D SLAM inserts the registered scan into its voxel submap at 10 Hz.
```

![Figure 2. The test bench. Left: a scan and a pose prior enter. Right: scan-to-submap registration. Inside the red dashed loop, matching feeds the localizability detection, and the stacked cards are the mitigation methods that are swapped in one at a time. (From the paper.)](fig4.jpg)

Figure 2 is the experimental design in one picture. Everything outside the stacked cards is identical for every method: the same prior, the same matching, the same detector, the same map. That is what makes the comparison fair.

All methods are implemented in the libpointmatcher registration library and plugged into Open3D SLAM as its scan-to-submap module. Everything runs single-threaded on an Intel i9 13900K desktop CPU, so the timings are repeatable.

### Step 1: Pre-process with the prior

The external odometry gives T_init, the guess of the new scan's pose in the map frame. It is used twice: to undistort the scan (the robot moves during one LiDAR sweep) and to place the scan roughly in the map so that nearest-neighbour matching finds the right partners.

The prior differs per experiment: leg odometry (TSIF) on ANYmal, COIN-LIO on the handheld rig and the excavator, and ground truth plus noise in simulation. COIN-LIO is a LiDAR-inertial odometry that also uses the LiDAR *intensity* image, so it can track the visual texture of a tunnel even where the geometry is flat. As we will see, the prior's quality decides a lot.

Scans are cut at 70 m and not downsampled. A trimmed outlier filter removes the worst matches, as a real system would.

### Step 2: Match and linearize

**Matching.** Each scan point p_i finds its nearest neighbour q_i in the submap. The surface normal n_i at q_i comes from principal component analysis of its k = 10 nearest neighbours: the direction in which those points vary least.

**The cost (Eq. 1).**

`min over R, t of  Σ_i ( (R·p_i + t − q_i) · n_i )²`

In words: move the scan so that each point lies on the tangent plane of its partner. R is the rotation, t the translation, and the sum runs over the N matched pairs.

**Linearizing (Eq. 2 and 3).** For a small rotation, R ≈ I + r^, where r is a 3-vector and r^ its skew-symmetric matrix. Substituting and expanding turns the cost into a quadratic in x = [r, t]:

`A = Σ_i [p_i × n_i ; n_i] · [p_i × n_i ; n_i]ᵀ`  (a 6×6 matrix)
`b = Σ_i [p_i × n_i ; n_i] · nᵢᵀ(q_i − p_i)`  (a 6-vector)

Each match contributes a 6-vector [p × n ; n]: its "lever" on rotation (p × n) and on translation (n). A is the sum of their outer products, so a direction gets a large eigenvalue only if many matches have a lever along it. A corridor wall with normal along y contributes nothing to translation along x, which is exactly the flat valley described above.

The paper then writes the problem as a least-squares problem, E(x) = ‖Ax − b‖² (Eq. 3), whose minimum satisfies the **normal equation** (Eq. 4–5):

`(AᵀA) · x = Aᵀb`

Geometrically (Figure 3), the solution projects b onto the space spanned by A. The part of b that cannot be reached, r = b − Ax*, is the residual, and θ is the angle between b and its projection.

![Figure 3. The geometry of least squares. The red vector b is what the matches ask for; the grey plane is everything Ax can produce. The solution Ax* (blue) is the projection of b onto that plane, the dashed residual r is what is left over, and θ is the angle between b and its projection. A large θ means a large leftover residual. (From the paper.)](fig8.jpg)

**Solving with SVD (Eq. 15–18).** Instead of the fast Cholesky factorization, which fails when A is nearly singular, the paper solves with SVD:

`A = U Σ Vᵀ,   x* = V Σ⁻¹ Uᵀ b = Σ_i (u_iᵀ b / σ_i) · v_i`

In words: split b into its components along the eigen-directions, divide each by that direction's singular value σ_i, and add them back up. For a symmetric positive semi-definite A like this one, SVD and eigen-decomposition coincide, so the σ_i are A's eigenvalues and the v_i its eigenvectors. SVD always produces an answer, even for a singular A, but the answer along a near-zero σ_i is just amplified noise.

**Why the plain solve is fragile (Eq. 6–14).** This is the paper's own analysis, and the reason it argues for fixing the problem inside the solve. The condition number is (Eq. 6)

`cond(A) = σ_max / σ_min = ‖A‖ · ‖A⁺‖`

where A⁺ is the pseudo-inverse. The paper's point is that for a least-squares problem cond(A) alone is not the whole story; b and the residual matter too.

*Noise in b* (errors in matching and normals). Perturbing b by Δb and keeping only first-order terms gives Δx = A⁺Δb (Eq. 8). Taking norms and dividing by ‖x‖ gives (Eq. 10):

`‖Δx‖/‖x‖ ≤ cond(A) · (1 / cos θ) · ‖Δb‖/‖b‖`,  with cos θ = ‖Ax‖/‖b‖

In words: the relative pose error can be the relative noise in b times the condition number, and worse again when the fit is poor (θ near 90°, cos θ near 0). Even a perfectly conditioned A becomes unreliable if b is noisy and the residual is large.

*Noise in A* (errors in normals and lever arms). Perturbing A by ΔA, dropping second-order terms and rearranging gives (Eq. 13–14):

`‖Δx‖/‖x‖ ≤ ( cond(A)² · tan θ + cond(A) ) · ‖ΔA‖/‖A‖`,  with tan θ = ‖r‖/‖Ax‖

The second term is ordinary; the first is the danger. Any leftover residual r is multiplied by the **square** of the condition number. A small numeric feel (our numbers): with cond(A) = 10 and tan θ = 0.1, the amplification is 10² × 0.1 + 10 = 20, so a 0.1% error in A gives at most a 2% error in x. With cond(A) = 100 it is 100² × 0.1 + 100 = 1,100, so the same 0.1% error can become 110%. The paper concludes that degeneracy must be mitigated "at the time of or before optimization" so that the residual cannot be amplified. This is the theoretical case against fixing things afterwards.

### Step 3: Detect weak directions

Detection is not the subject of the paper, so all methods share one: a simplified version of X-ICP. The Hessian is cut into blocks (Eq. 19):

`A = [ A_rr  A_rt ; A_tr  A_tt ]`

A_rr (3×3) holds rotational information and A_tt (3×3) translational information. They are analysed separately because radians and metres have different scales, so one eigenvalue threshold cannot serve both. Each block is eigen-decomposed (Eq. 20):

`A_tt = V_t Σ_t V_tᵀ,   A_rr = V_r Σ_r V_rᵀ`

Each eigenvector in V_t and V_r is then labelled localizable or not. X-ICP's test looks at how much each individual point-to-plane match contributes along that direction, rather than at the eigenvalue alone; the details are in the X-ICP paper. Here it is reduced to a binary yes-or-no decision, deliberately, so that methods that could exploit a graded score get no unintended advantage. The cross blocks A_rt and A_tr are ignored in detection; since every method gets the same detection, the authors argue this does not bias the comparison.

The detector has three localizability parameters, κ₁ = 300, κ₂ = 150 and κ₃ = 45, plus a filtering parameter κ_f = 80 (60 for the excavator, whose older Ouster OS0 Rev-1 LiDAR is noisier). They were set once from Open3D SLAM's voxel size and filtering and kept for every experiment.

### Step 4: Solve with one method

![Figure 4. The methods, grouped by when they act. "A" is active, "P" is passive, and a star marks methods applied to degenerate registration for the first time in this paper. The two sketches show the difference between an equality constraint (no motion along the weak direction v) and an inequality constraint (motion within ±ε). (From the paper.)](fig1.jpg)

Figure 4 is the map of this step. In what follows v is a detected weak direction and x the pose update of one ICP iteration.

**Eq. Con. (equality constraints, from X-ICP; during).** For each weak direction a hard constraint is added (Eq. 21–22):

`v · (t − t₀) = 0` for a translational v,  `v · (r − r₀) = 0` for a rotational v

with t₀ = r₀ = 0 here, meaning "no update along v". Each v is padded with three zeros to act on the 6-vector x, and all constraints are stacked as C·x = d (Eq. 23). The constrained problem (Eq. 24), min ‖Ax − b‖² subject to Cx = d, is turned into one linear system with Lagrange multipliers λ (Eq. 25–26):

`[ 2AᵀA  Cᵀ ; C  0 ] · [ x ; λ ] = [ 2Aᵀb ; d ]`

which is again solved by SVD. The multipliers are informative: a λ near zero means the constraint was not needed; a large λ means the data were pushing hard along v. A tiny example (our numbers): one weak direction with eigenvalue 2 and b-component 0.4. The first row reads 2·2²·x₁ + λ = 2·2·0.4, the constraint row says x₁ = 0, so λ = 1.6: the constraint is active and absorbs the noise that would otherwise have moved the pose by 0.4/2 = 0.2. The paper notes that t₀ and r₀ could be set to better values to steer ICP, and calls choosing them open research.

**Ineq. Con. (inequality constraints, new; during).** Hard zeros can trap ICP when the eigenvectors are slightly wrong, the sensor is noisy, or the prior is off. So the update is allowed to move a little along each weak direction (Eq. 27):

`min ‖Ax − b‖²  subject to  −ε ≤ L·x ≤ ε`

The rows of L are the weak directions, and the bound vector is ε = [ε/2, ε/2, ε/2, ε, ε, ε]: the rotational components get half the bound of the translational ones, to account for their different scale. With the tuned **ε = 0.0014**, that is 1.4 mm per iteration in translation and 0.0007 rad (0.04°) per iteration in rotation. Over 30 iterations this allows at most about 4 cm of creep per scan along a weak translation (our arithmetic). The problem is rewritten as a QP (Eq. 28),

`min ½ xᵀF x + fᵀx  subject to  −ε ≤ Lx ≤ ε`,  with F = 2AᵀA and f = −2Aᵀb

and solved with the open-source QPmad library (a Goldfarb–Idnani dual active-set method). A constraint drops out of the active set when the motion along v is already inside the bound, so the method relaxes itself when the data allow.

**Zhang et al. (solution remapping; after).** Solve the ordinary problem, then delete the part of the answer that lies along the weak directions (Eq. 29–30). The paper builds a projection S from the eigenvector matrix V and a copy V_aug in which the degenerate eigenvectors are set to zero, and applies x*_aug = S·x*. In effect (our reading) S keeps the components along the well-measured eigenvectors and zeroes the rest. Because it acts after the solve, it changes neither cond(A) nor the residual, so the sensitivity analysis of Step 2 still applies to the directions it keeps.

**TSVD (truncated SVD, new; before).** Modify the inverse before solving (Eq. 31–33):

`x* = V Σ_tr Uᵀ b`,  where the i-th diagonal entry of Σ_tr is 1/σ_i for a localizable direction and 0 for a weak one

This is the SVD solution of Step 2 with the dangerous divisions simply skipped. The Eckart–Young theorem (Eq. 34) says the truncated matrix is the best rank-k approximation of A, with error ‖A − A_tr‖_F = √(Σ of the dropped σ_i²): small, because only small σ_i are dropped. By removing exactly the terms with the smallest denominators, TSVD removes the noise amplification at its source.

**L-Reg. (linear Tikhonov regularization, new; during).** Penalize motion along the weak directions instead of forbidding it (Eq. 35–36):

`min ‖Ax − b‖² + λ‖Lx‖²`  →  `(AᵀA + λLᵀL) · x = Aᵀb`

with the rows of L the weak directions and **λ = 440**. To see what this does, the paper takes L = I and writes the solution with SVD (Eq. 37–39):

`x_λ = Σ_i z_i · (u_iᵀ b / σ_i) · v_i`,  with filter factor z_i = σ_i² / (σ_i² + λ)

For a strong direction, σ_i² ≫ λ and z_i ≈ 1: nothing changes. For a weak one, σ_i² ≪ λ and z_i ≈ 0: the noisy term is damped. With our toy eigenvalues, σ = 5,000 gives z ≈ 0.99998 and σ = 2 gives z = 4/444 ≈ 0.009. Unlike TSVD, the switch is smooth, and adding λLᵀL raises the small eigenvalues, so the condition number itself improves.

**NL-Reg. (nonlinear Tikhonov regularization; during).** The same penalty on the original nonlinear point-to-plane cost (Eq. 40):

`E_NL(x) = Σ_i ( (R p_i + t − q_i) · n_i )² + λ_D ‖Lx‖²`,  with **λ_D = 675**

It is minimized with Levenberg–Marquardt (LM) in Ceres (Eq. 41–42):

`x_new = x − (H_NL + λ_s I)⁻¹ ∇E_NL`,  H_NL = 2JᵀJ + 2λ_D LᵀL,  ∇E_NL = 2Jᵀe + 2λ_D LᵀLx

J is the Jacobian of the residuals e_i, and λ_s is LM's own damping, which already helps with ill-conditioning. A trust region keeps steps safe. Ceres' termination tolerances were loosened from their defaults (Table 1): parameter tolerance 10⁻³ (default 10⁻⁸), function tolerance 10⁻³ (default 10⁻⁶), gradient tolerance 10⁻⁶ (default 10⁻¹⁰).

**Prior Only (active; skip).** If any degeneracy is detected, skip registration for this scan and use T_init as the result. It removes the degeneracy problem completely, and with it everything LiDAR could have measured well.

**Passive methods.** These do not use the detected directions.

- **P2Plane**: the plain baseline, Eq. 3 solved by SVD.
- **NL-Solver**: the same cost solved with LM in Ceres (NL-Reg. with λ_D = 0), to separate the effect of the solver from the effect of the regularization.
- **Cauchy**: a robust loss solved by iteratively reweighted least squares (Eq. 43–45), with ρ(e) = (κ²/2)·log(1 + (e/κ)²) and weight w(e) = 1 / (1 + (e/κ)²), κ = 1, and a median-absolute-deviation scale estimate. A match with residual e = κ gets weight 0.5, one with e = 3κ gets 0.1. It reduces noise in A and b but leaves cond(A) unchanged.
- **Gelfand et al.**: geometrically stable sampling. Each match's contribution to eigen-direction v_k is f_i = ([p_i × n_i ; n_i] · v_k)², and the eigenvalue is roughly the sum of the f_i (Eq. 46). Matches are resampled so that the condition number moves toward 1. At most 60% of points are kept when a scan has more than 1,000 points, 90% otherwise.
- **RMS** (redundancy-minimizing sampling, Petracek et al.): keeps points whose local "gradient flow" (the mean offset to neighbours within a radius, Eq. 47) is unusual, maximizing information entropy (Eq. 48). Its parameter is 0.0042 in the tunnel and excavator runs and 0.0036 elsewhere.
- **Quatro and FGR**: global registration methods, tested separately on single scan pairs, not inside SLAM.

### Step 5: Iterate

The solve gives an update; the scan is moved; matching is redone with the new pose. ICP runs for at most 30 iterations and stops early when the update falls below 0.01 m in translation or 0.001 rad in rotation (libpointmatcher defaults). Detection runs again in every iteration, because the matches, and therefore A, change.

The iteration matters for the soft methods. A hard method moves zero along v in every iteration. A soft method can move a little each time, and those little moves add up, as the worked example shows.

### Step 6: Map

Open3D SLAM runs at the LiDAR rate of 10 Hz, so the per-scan budget is 100 ms. The registered scan is inserted into a voxel-based submap, which becomes the reference for the next scan. An error made now is therefore baked into the map and affects all later registrations, which is why a single bad stretch can produce a doubled map.

## Worked example

**Part 1. One solve in a corridor.** Toy numbers for illustration, not from the paper. Consider only two translation directions: x along the corridor and y toward the wall. Let the eigenvalues be 2 for x and 5,000 for y, and the right-hand side 0.4 for x (pure noise, since nothing measures x) and 50 for y.

| Method | Update along x (corridor) | Update along y (wall) |
|---|---|---|
| Plain solve | 0.4 / 2 = 0.2 m | 50 / 5,000 = 0.01 m |
| Eq. Con. or TSVD | 0 | 0.01 m |
| Zhang et al. | 0.2 m computed, then projected to 0 | 0.01 m |
| L-Reg. with λ = 440 | 2 × 0.4 / (2² + 440) ≈ 0.0018 m | 0.01 m |
| Ineq. Con. with ε = 0.0014 | clipped to 0.0014 m | 0.01 m |

The plain solve invents a 20 cm slide out of noise. All the fixes leave the well-measured direction untouched. They differ only in how much freedom they leave along the corridor, and whatever is not corrected there stays at the value of the prior. Over 30 iterations, though, L-Reg. and Ineq. Con. can each creep a few centimetres if the noise keeps the same sign, which is the price of being soft.

**Part 2. The cylinder experiment from the paper.** Two point clouds are sampled from a perfect, simulated cylinder. The reference cloud is shifted by [−0.2, 1.5, −0.25] m and rotated by [10, 15, −60]° relative to the source, and ICP starts from the identity. Rotation about the cylinder axis cannot be observed, so this is a one-direction rotational degeneracy. Prior Only is left out, because there is no registration to skip.

![Figure 7, center-left and center-middle panels. Left: Frobenius distance to the true transform over ICP iterations. The red, olive, orange and green curves (P2Plane, NL-Solver, Cauchy, RMS, Gelfand et al.) rise to about 2.5–2.8; the overlapping blue curves (the active methods) fall to about 1.4 and stay there. Right: translation error, which falls toward about 0.1 m for almost everyone, last of all for Cauchy (olive). (From the paper.)](fig9.jpg)

Read the cylinder run as a timeline (values read off the plots):

| Iterations | What the passive methods do | What the active methods do |
|---|---|---|
| 0–5 | The ICP residual spikes, then drops as the number of matches grows from about 1,000 to over 3,000 | The same residual drop |
| 5–10 | Distance to the true transform *rises* to 2.5–2.8: they rotate about the free axis while fitting | Distance falls to about 1.4 |
| 10–30 | Residual is low and flat, distance stays high | Residual low, distance flat at about 1.4, translation error near 0.1 m |

The lesson is in the first two rows. A low residual proves nothing here: every rotation about the axis is an equally good minimum, so methods that keep moving along it reduce the residual while getting further from the truth. The active methods do not recover the 60° either; nothing can. They stop ICP from making it worse, and correct translation in the meantime.

![Figure 7, center-right panel. Rotation that each method lets through about the unobservable axis, over ICP iterations. Flat at zero (red diamonds and others hidden beneath): Eq. Con. Magenta: NL-Reg., which stops after about 10 iterations. Yellow: Ineq. Con., which creeps a little at every iteration. Cyan: TSVD and Zhang et al., on top of each other near 1.5°. Blue circles: L-Reg., which keeps growing past 3°. (From the paper.)](fig5.jpg)

The panel above shows the internal behaviour of the active methods, and the arithmetic of Step 4 explains it:

- **Eq. Con.** moves exactly zero about the weak axis, by construction.
- **Ineq. Con.** creeps linearly. Its rotational bound is ε/2 = 0.0007 rad = 0.04° per iteration, and the yellow line reaches about 1.0° after 26 iterations: 26 × 0.04° ≈ 1.04° (our check). It is saturating its bound every iteration.
- **NL-Reg.** moves a little until iteration 10, then stops.
- **L-Reg.** lets through more than 3°, which the paper attributes to its lower regularization weight.
- **TSVD and Zhang et al.** behave almost identically (both near 1.5°), as expected for two methods that manipulate the eigen-directions; the paper does not explain why they let any rotation through at all. Our guess is that the weak direction detected on the 3×3 rotation block does not line up exactly with an eigenvector of the full 6×6 Hessian.

The top-left panel of the same figure (not shown) gives the cost per iteration: the two nonlinear methods, NL-Reg. and NL-Solver, are the slowest, the samplers are slow at first, and the rest are comparable and real-time capable.

**Part 3. Global registration on the same kind of problem.** Quatro and FGR were given a cylinder pair perturbed by t = [0.2, 1.5, −0.25] m and a pure −60° rotation about the axis, in their best-performing configuration. Both recovered the translation and both missed the rotation about the axis. On a real tunnel scan pair with about 70% overlap, perturbed by t = [−1, −1, −0.5] m and −30° of yaw, they again recovered the well-constrained axes and missed the translation along the tunnel; empty patches in the scan acted as false global minima. Global optimality does not help when the cost has no unique minimum.

## Results

![Figure 5. The three field sites. A–B: ANYmal and its GPS track into an open field. C–D: the handheld sensor and the Ulmberg bicycle tunnel, where the recessed ceiling lights (green boxes) are the only structure along the axis. E–F: the HEAP excavator and its path, which starts in a narrow passage between two buildings (yellow box). (From the paper.)](fig2.jpg)

**Setup.** Four experiments run the full SLAM system; Table 2 of the paper summarizes their difficulty.

| Experiment | Degeneracy | Pose prior | Can LiDAR recover? |
|---|---|---|---|
| ANYmal simulation (VLP-16): walking around one pillar on a plane, up to 0.85 m/s and 40°/s | Three directions, severe, from the first scan | True pose plus noise (σ = 5 cm, 0.01 rad) | Yes |
| ANYmal forest (VLP-16): 107 m walk into an open field | Three directions, mild, only when the trees are out of view | Leg odometry (TSIF), poor on soft ground | Yes |
| Ulmberg tunnel, handheld (Ouster OS1/OS0-128) | One direction, for more than 80% of the run | COIN-LIO (uses LiDAR intensity) | No |
| HEAP excavator (Ouster OS0-128): 170 m on a construction site | Short and severe, between two buildings | COIN-LIO, good | Yes |

"Can LiDAR recover?" is the paper's column on whether the environment contains enough information to fix the map at all. In the tunnel it does not, so the result there mainly measures how well each method uses the prior.

**Simulation, absolute pose error (Table 3).** Mean (standard deviation).

| Method | APE translation m | APE rotation ° |
|---|---|---|
| Eq. Con. | 0.083 (0.055) | **0.374** (0.206) |
| Ineq. Con. | 0.651 (0.665) | 1.900 (1.610) |
| Zhang et al. | 0.658 (0.347) | 0.521 (0.325) |
| TSVD | 2.05 (1.23) | 1.224 (0.642) |
| L-Reg. | 1.105 (1.114) | 3.127 (2.434) |
| NL-Reg. | 1.169 (0.918) | 3.811 (2.502) |
| Prior Only | **0.018** (0.009) | 0.583 (0.201) |
| P2Plane | 2.485 (1.299) | 8.31 ("635" as printed) |
| NL-Solver | 2.832 (1.71) | 10.43 (4.696) |
| Cauchy | 1.210 (0.802) | 4.627 (4.196) |
| RMS | 2.863 (1.423) | 9.855 (4.01) |
| Gelfand et al. | 4.273 (3.24) | 14.30 (10.24) |

**Simulation, relative pose error per 1 m (Table 3).**

| Method | RPE translation m | RPE rotation ° |
|---|---|---|
| Eq. Con. | 0.022 (0.018) | **0.362** (0.241) |
| Ineq. Con. | 0.046 (0.032) | 0.494 (0.286) |
| Zhang et al. | 0.041 (0.040) | 0.428 (0.329) |
| TSVD | 0.039 (0.035) | 0.439 (0.289) |
| L-Reg. | 0.043 (0.042) | 0.586 (0.801) |
| NL-Reg. | 0.046 (0.055) | 0.471 (0.886) |
| Prior Only | **0.017** (0.007) | 0.77 (0.295) |
| P2Plane | 0.155 (0.209) | 0.940 (1.451) |
| NL-Solver | 0.133 (0.185) | 1.140 (3.255) |
| Cauchy | 0.077 (0.132) | 0.732 (1.757) |
| RMS | 0.13 (0.197) | 1.042 (2.347) |
| Gelfand et al. | 0.173 (0.222) | 1.495 (3.60) |

**Forest (Table 4).** RTE is per 2 m travelled; ground truth is GNSS position, so only translation is scored. The last column is the ICP time per scan.

| Method | RTE m | ATE m | Time ms |
|---|---|---|---|
| Eq. Con. | 0.049 (0.048) | 0.490 (0.403) | 9.67 (3.71) |
| Ineq. Con. | 0.045 (0.031) | 0.405 (0.302) | 11.92 (4.29) |
| Zhang et al. | 0.083 (0.094) | 0.372 (0.224) | 10.45 (4.76) |
| TSVD | 0.068 (0.066) | 0.542 (0.423) | 10.43 (4.83) |
| L-Reg. | 0.062 (0.086) | 0.843 (0.517) | 11.91 (4.93) |
| NL-Reg. | **0.039** (0.037) | 0.364 (0.290) | 59.86 (30.20) |
| Prior Only | 0.044 (0.045) | 0.662 (0.436) | 9.02 (5.39) |
| P2Plane | 0.212 (0.281) | 2.62 (1.99) | 11.45 (6.53) |
| NL-Solver | 0.048 (0.047) | **0.342** (0.263) | 45.32 (19.93) |
| Cauchy | 0.051 (0.086) | 0.882 (0.738) | 8.82 (3.98) |
| RMS | 0.362 (0.415) | 3.70 (3.48) | **8.28** (4.22) |
| Gelfand et al. | 0.258 (0.269) | 2.61 (2.44) | 15.20 (6.42) |

![Figure 1. The forest experiment. Top: the Eq. Con. map with the robot's trajectory into the open field and back, the ground-truth bench (left) and ANYmal on site (right). Bottom: the bench region in each method's map, coloured by distance to the ground-truth scan (blue 0 m, red 0.5 m). Eq. Con., Ineq. Con., NL-Solver, NL-Reg. and TSVD show one clean bench. P2Plane and Cauchy show a duplicated bench; Gelfand et al. is mostly red; RMS diverged (red cross). (From the paper.)](fig7.jpg)

In Figure 1 the visual check is the bench, which the robot sees on the way out and again on return. A method that slipped in the open field draws it twice or smeared. The paper notes that even a commercial handheld scanner (Leica BLK2GO) failed to register in the open field, so ground truth exists only around the revisited area.

**Tunnel (Table 5).** RTE per 1 m.

| Method | RTE m | ATE m | Time ms |
|---|---|---|---|
| Eq. Con. | 0.039 (**0.020**) | 1.10 (1.04) | 18.95 (3.18) |
| Ineq. Con. | **0.033** (0.026) | 1.21 (0.97) | 19.13 (2.98) |
| Zhang et al. | 0.038 (0.021) | 1.125 (0.983) | 18.90 (3.03) |
| TSVD | 0.039 (0.021) | 1.11 (1.01) | 18.95 (3.00) |
| L-Reg. | 0.036 (0.024) | 1.099 (1.030) | 22.17 (4.18) |
| NL-Reg. | 0.035 (0.022) | **1.097** (1.031) | 80.14 (29.04) |
| Prior Only | 0.056 (0.107) | 1.54 (0.947) | 10.24 (9.28) |
| P2Plane | 0.073 (0.082) | 2.90 (1.78) | 16.96 (3.50) |
| NL-Solver | 0.058 (0.063) | 1.43 (0.846) | 64.70 (17.05) |
| Cauchy | 0.050 (0.046) | 1.76 (1.090) | 18.33 (3.52) |
| RMS | 0.09 (0.1) | 1.62 (0.922) | 10.942 (1.06) |
| Gelfand et al. | 0.073 (0.075) | 1.97 (1.28) | 24.321 (4.54) |

![Figure 13. Tunnel maps of the stairs region, which is seen at the start and again at the end. Colour is the distance to a ground-truth scan (blue 0 m, red 0.5 m). P2Plane, Cauchy, Gelfand et al. and Prior Only show red, doubled structures. Eq. Con., TSVD, L-Reg. and NL-Reg. stay green and blue. (From the paper.)](fig3.jpg)

![Figure 14 (right panel). Absolute translation error over time in the tunnel. The orange band is the degenerate stretch. P2Plane (blue) ends near 4.7 m. Gelfand et al., RMS, Prior Only, Cauchy and NL-Solver end between about 2 and 3.6 m. The active methods return to well under 1 m. End values are read from the plot. (From the paper.)](fig6.jpg)

Figure 14 tells a story the mean hides. From about 40 to 90 s Cauchy is the best method, and the samplers and NL-Solver also lead the active methods until the severe stretch between about 120 and 150 s. Then they lose it, and the active methods, which had quietly deferred to the prior, end best. Every method shares the bulge of about 3 m in the middle, which the authors attribute to the map bending because of errors in surface normals at high incidence angles. Prior Only follows the active methods until one bad odometry estimate near t = 180 s, which is enough to misalign its map.

**Excavator.** No error table: the paper shows maps only (its Figure 15). With a good COIN-LIO prior, all active methods perform comparably. P2Plane, Cauchy and NL-Solver show LiDAR slip along the degenerate direction between the buildings. RMS and Gelfand et al. are marginally the best, because the site has lines and corners that the samplers find and use.

**Map quality across all four runs (Table 6, the authors' visual judgement).** ✔ no visible drift, ● minimal drift, ✘ broken map.

| Method | Forest, tunnel, excavator, simulation |
|---|---|
| Eq. Con. | ● ✔ ✔ ✔ |
| TSVD | ● ● ✔ ● |
| Ineq. Con. | ✔ ● ✔ ● |
| NL-Reg. | ✔ ✔ ✔ ✘ |
| L-Reg. | ✘ ✔ ✔ ● |
| Zhang et al. | ✘ ● ✔ ● |
| Prior Only | ✘ ✘ ✔ ✔ |
| NL-Solver | ✔ ✘ ✘ ✘ |
| RMS, Gelfand et al. | ✘ ✘ ✔ ✘ |
| P2Plane, Cauchy | ✘ ✘ ✘ ✘ |

How to read these numbers:

- **Active methods win when the degeneracy is severe.** Eq. Con., TSVD and Ineq. Con. never produce a broken map. P2Plane and Cauchy always do. In the tunnel the mean ATE falls from 2.90 m (P2Plane) to 1.10 m (Eq. Con.).
- **Error tables and maps can disagree.** Zhang et al. has one of the best forest ATEs (0.372 m), yet its map is misaligned. The ground truth there is GNSS position only, so rotation errors do not show in the number. The paper says Zhang et al. was among the best until the robot's own payload blocked the view of the few unique features.
- **The prior decides a lot.** Prior Only is the best method in simulation by translation (0.018 m APE) and fine on the excavator. It breaks the map in the forest, where leg odometry slips on soft ground, and in the tunnel.
- **The solver matters even without degeneracy awareness.** NL-Solver (Levenberg–Marquardt, no regularization) beats P2Plane (SVD) everywhere: forest ATE 0.342 vs 2.62 m, tunnel 1.43 vs 2.90 m. LM's damping alone tames some of the ill-conditioning, at about four to five times the compute.
- **Tuned parameters do not transfer.** L-Reg. breaks the forest map and NL-Reg. the simulated one, both with the values tuned on the tunnel.
- **Cost.** The linear methods need about 8–15 ms per scan in the forest and 10–24 ms in the tunnel. NL-Reg. needs 59.86 ms and 80.14 ms, NL-Solver 45.32 ms and 64.70 ms. At 10 Hz the budget is 100 ms, and NL-Reg.'s standard deviation (29–30 ms) means it will sometimes miss it.

**How the soft methods were tuned (Figure 11).** The three tunable methods were swept on the tunnel data.

![Figure 11, L-Reg. and Ineq. Con. panels. Mean ATE and RTE in the tunnel against the parameter. Top two: L-Reg. against the regularization weight λ; both errors fall steeply up to about 200–400 and then flatten; the red band marks the chosen λ = 440. Bottom two: Ineq. Con. against the bound ε (×10⁻³); the curves are jagged, ATE is lowest for very small ε while RTE is lowest around 1.2–1.9 × 10⁻³, where the red band marks the chosen ε = 0.0014. (From the paper.)](fig10.jpg)

The paper's reading of Figure 11: a tighter bound ε gives a lower ATE (less large-scale drift) but a higher RTE (more local error), and the chosen value sits in the region where both are low on average. For the regularization weights, increasing λ first lowers both errors; beyond a point RTE rises again while ATE keeps falling, because a heavy penalty turns the method into a hard constraint. They pick the first weight that gives low RTE and ATE, λ = 440 for L-Reg. and λ_D = 675 for NL-Reg. Note how jagged the Ineq. Con. curve is (read off the plot): a small change in ε moves the tunnel ATE between about 1.0 and 1.5 m.

**How much the prior matters (two extra simulation runs).** With a perfect prior, all active methods perform similarly and the soft ones are marginally worse: degenerate ICP can spoil an otherwise perfect prior. With heavier, biased noise (mean 5 cm, σ = 5 cm in translation; σ = 0.02 rad in rotation), almost every method except Eq. Con. diverges, Ineq. Con. so early that it is not shown.

**The authors' recommendation**

| Situation | Choice |
|---|---|
| No time to tune | Eq. Con. Its accuracy is tied to the quality of the prior. |
| Simplest code, no QP or Lagrangian | TSVD or Zhang et al. |
| Tuning possible, little compute | Ineq. Con., which can also take equality constraints in the same QP |
| Tuning and compute available | NL-Reg. |
| Good prior, or short degeneracy | Prior Only can be enough |
| Mild degeneracy, feature-rich scene | RMS, which also speeds up registration |

## Limitations

- **Mitigation does not create information.** The weak direction is filled by the prior. The authors say that in the tunnel the performance is mainly driven by how well the prior is used.
- **One detector, reduced to yes or no.** A wrong detection or bad surface normals hurt every active method. Detection quality is not studied here, and the authors stress that mitigation is ineffective without correct detection.
- **Tuning on a test sequence.** Three methods were tuned on the tunnel, which is also a test sequence, so their tunnel results are optimistic. RMS has its own parameter, set differently per experiment.
- **One framework.** Open3D SLAM, scan-to-submap, a voxel map and an external prior. The authors warn that a different system may rank the methods differently.
- **Limited ground truth.** GNSS position only in the forest, a scanner map of only the non-degenerate part of the tunnel, and no error numbers for the excavator. The map-quality table is a visual judgement.
- **The constraint value is always zero.** "Keep the prior" is the only option tested for the weak direction. Choosing a better value is named as open research.
- **Single runs, no wheeled vehicle,** and no study of where the eigen-analysis itself misleads (periodic structure, moving objects).
- **Inconsistencies between text and tables.** The tunnel LiDAR is an Ouster OS1-128 in one place and an OS0-128 in another. The text names NL-Reg. as best in forest ATE, but the table gives NL-Solver a lower value (0.342 m vs 0.364 m). The text says Eq. Con. leads in the simulation, but Prior Only has the lower translation errors (APE 0.018 vs 0.083 m); Eq. Con. leads in rotation. The forest RTE is "per 2 m" in the text and "per 1 m" in the Figure 10 caption. The simulation prior noise is called "uniformly distributed" and then given as normal distributions. P2Plane's rotation standard deviation is printed as "635".

## Questions you might have

**Q. Why not just use a robust loss or a globally optimal registration method?**
Both are built for outliers: wrong matches that should be ignored. Degeneracy is the opposite case, where all matches are right but none of them constrains a direction. The paper tests both: Cauchy broke the map in all four SLAM runs (although it was the best method in the tunnel's non-degenerate early stretch), and Quatro and FGR missed the degenerate axis on both the cylinder and a real tunnel pair while recovering everything else.

**Q. Isn't Eq. Con. the same as Prior Only?**
No. Prior Only throws away the whole LiDAR solution as soon as any direction is weak. Eq. Con. keeps the prior only along the weak directions and lets LiDAR correct the other five. The difference shows when the prior is poor: in the forest and the tunnel Prior Only broke the map while Eq. Con. did not. When the prior is excellent (the simulation) Prior Only can even be slightly better in translation.

**Q. TSVD and Zhang et al. both remove the weak directions. Aren't they identical?**
In exact arithmetic, with the same eigenvectors and the same labels, they give the same update: dividing by σ and then projecting out a direction is the same as never dividing for that direction (our derivation, not the paper's). The cylinder run agrees: their curves lie on top of each other. Yet in SLAM they differ, for example simulation APE 0.658 m (Zhang et al.) vs 2.05 m (TSVD). The paper attributes the difference to before vs after the optimization; our reading is that it comes from how the 3×3 block directions are mapped onto the full 6×6 eigenvectors in each implementation. The paper does not analyze this.

**Q. Hard or soft constraints: which should I pick?**
Hard (Eq. Con., TSVD) was the more consistent choice: no broken map anywhere and no parameter. Soft (Ineq. Con., L-Reg., NL-Reg.) can be more accurate when tuned for the site, for example the best tunnel RTE (0.033 m, Ineq. Con.) and the best tunnel ATE (1.097 m, NL-Reg.), but L-Reg. and NL-Reg. broke maps elsewhere with the same parameters. With a biased prior, soft methods can also drift away because they trust the registration more. If you will map the same site repeatedly, the paper notes, tuning to it can be an advantage.

**Q. What happens if the detector is wrong?**
The paper does not test it. A missed weak direction means an active method behaves like plain ICP there. A false alarm means LiDAR information is discarded and the prior is trusted where it need not be. In the forest the detector's job was hard because vegetation spoils normals, which the paper names as the reason the samplers failed there.

**Q. What would I need to reproduce this on my robot?**
A point-to-plane ICP that exposes its 6×6 Hessian, a degeneracy detector (X-ICP's or a simple eigenvalue threshold, applied separately to the rotation and translation blocks), and an external odometry prior. TSVD is then a change of a few lines in the solve; Eq. Con. is a slightly larger linear system. The code and data are announced on the project page. Expect to re-set the detector thresholds for your sensor and map resolution, as the authors did once for Open3D SLAM.

## Practical lens

**Where it fits a parking stack.** A garage is a catalogue of these cases. Long ramps and aisles are the corridor case, with one weak translation. A wide and nearly empty deck is the open-field case, with x, y and yaw weak. For a car the missing direction has a natural owner: wheel odometry is good along the aisle, where LiDAR is blind. Eq. Con. or TSVD on top of a wheel-odometry prior is the obvious first system. The same reasoning applies to AVM + weighted GICP SLAM, since GICP has the same kind of Hessian. If the AVM points come mostly from parking lines that run along the aisle, a weak direction along the aisle should be expected, and the sensitivity analysis says the residual left by AVM distortion would be amplified by the square of the condition number there.

**What would break on a real car.**

- **Repetitive pillars.** Eigenvalues will not flag them. The cost is not flat but periodic, with good minima one pillar spacing apart. The eigen-analysis is local, so this is a different failure and must be kept apart in experiments.
- **Wheel slip and bumps.** The method hands the weak direction to the prior. On painted floors, speed bumps and ramps, that prior is at its worst exactly where the method leans on it. The biased-noise simulation, where nearly everything diverged, is a warning.
- **Moving cars.** A car driving in the aisle adds matches with normals along the aisle, and the detector may call that direction localizable when it is not.
- **Thresholds.** The detector's thresholds were set for Open3D SLAM's voxel size and filtering. A garage scan has a different density, so they must be set again.

**What you could try in a week.** Log the six eigenvalues of the ICP Hessian along one garage loop and plot them on the map, to see where and how often the garage is degenerate. Then add TSVD and Eq. Con., both small changes, with wheel odometry as the prior, and compare the end-point drift with plain ICP on the same log. Use a revisited landmark, as the paper uses the bench and the stairs, to judge map doubling.

**Paper opportunity.** The paper sets the equality-constraint value to zero and calls the choice of a better value open research. For a car that value can come from wheel odometry under the nonholonomic constraint, with the eigen-analysis deciding per direction whether LiDAR, AVM or the wheels own it. "Degeneracy-aware fusion of AVM, LiDAR and wheel odometry in GNSS-denied garages" is a clear gap, and for parking a garage ramp is a more common test case than a bicycle tunnel.

## Key terms

- **Degeneracy**: the registration problem carries almost no information along some motion direction, so the solution there is undetermined.
- **Hessian**: the 6×6 matrix A built from all matches. Its eigenvalues say how strongly each motion direction is constrained.
- **Condition number**: largest over smallest eigenvalue of A. Large means small input errors cause large pose errors.
- **Active / passive mitigation**: whether the detected weak directions are used to change the ICP solve.
- **Equality constraint (Eq. Con.)**: a hard rule that the update along a weak direction is zero, solved with Lagrange multipliers.
- **Truncated SVD (TSVD)**: inverting A with the inverse eigenvalues of the weak directions set to zero.
- **Tikhonov regularization**: adding λ‖Lx‖² to the cost so that updates along chosen directions are penalized.
- **ATE / RTE**: absolute and relative translation error of the estimated trajectory.
