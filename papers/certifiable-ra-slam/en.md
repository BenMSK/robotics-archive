> **TL;DR** DCORA lets a team of robots solve range-aided SLAM (odometry, loop closures and distance measurements such as UWB) without sending everything to one computer, and then check with one eigenvalue whether the answer is the global optimum and not a local one. It does this by combining two earlier methods: CORA's convex relaxation for range measurements and DC2-PGO's distributed solver. On five real multi-robot datasets every solution was certified, and the translation error stayed within 0.04 m of the centralized CORA solver.

| At a glance | |
|---|---|
| **Task** | Several robots jointly estimate all their poses and landmark positions from relative-pose and range measurements, without a central server, and verify that the estimate is globally optimal |
| **Input → output** | Relative pose measurements + point-to-point ranges, each with a precision (weight) → poses and landmarks in one common frame, plus a lower bound f\*_SDP on the best achievable cost |
| **Core idea** | Solve CORA's semidefinite relaxation of RA-SLAM with the distributed Riemannian Staircase of DC2-PGO: local block descent, a global eigenvalue check, and one extra dimension when the check fails |
| **Tested on** | TIERS (5 ground robots, UWB), UTIAS MR.CLAM sessions 2, 4, 6, 7 (5 robots, 15 landmarks), and 24 synthetic problems built from smallGrid3D and sphere2500 |
| **Headline result** | All five real-world solutions certified; translation ATE 0.04–0.31 m vs 0.04–0.27 m for centralized CORA, never more than 0.04 m apart |
| **Code** | Released: https://github.com/adthoms/dcora |

## Why this paper

Picture five cars mapping the same underground garage. There is no GNSS, each car has drifting odometry, and UWB radios on the cars and on a few anchors on the walls report distances. A range measurement is attractive in this setting for two reasons the paper names: it needs very little bandwidth (one number), and the radio tells you who it measured, so **data association is known**. Nobody has to decide whether two pillars are the same pillar.

The catch is in the solver. A distance tells you "somewhere on this circle", not where. The cost function built from such measurements has many valleys, and a normal solver (Gauss–Newton, Levenberg–Marquardt) slides into whichever valley is nearest to its initial guess. It then reports "converged" without any sign that a much better solution exists elsewhere.

Certifiable methods fix exactly that: they return a solution **and a proof** that no better one exists (or tell you honestly that they could not prove it). Before this paper, such a method existed for range-aided SLAM only in centralized form (CORA), and a distributed one existed only for pose graphs without ranges (DC2-PGO). DCORA joins the two. Reading it is a compact way to learn the whole "certifiably correct SLAM" recipe, because the paper is short and every step is one line of Algorithm 1.

## Before you read

- **Range-aided SLAM (RA-SLAM).** Ordinary pose-graph SLAM uses relative pose measurements: "pose j is 1 m ahead of pose i and rotated 5°". RA-SLAM adds range measurements: "pose i and point j are 4.8 m apart", with no direction. The unknowns are robot poses and the positions of landmarks (for example UWB anchors).
- **Maximum likelihood and local minima.** With Gaussian noise, the most likely estimate is the one that minimises a weighted sum of squared measurement errors. Because rotations and distances make this sum non-convex, there can be several "valleys". A local solver finds the bottom of one valley (a **critical point**: the gradient is zero) but cannot tell whether it is the deepest one.
- **Convex relaxation and lower bounds.** A relaxation drops some constraints so the problem becomes convex and can be solved to its true minimum. Because the relaxed problem allows more candidates, its optimum can only be lower than or equal to the real optimum. So it gives a **lower bound**: nothing in the real problem can cost less. If a real solution reaches that bound, it is proven globally optimal. A **semidefinite program (SDP)** is the convex problem type used here: the unknown is a symmetric matrix Z that must be positive semidefinite (all eigenvalues ≥ 0).
- **Manifolds.** A rotation matrix cannot be changed freely: its columns must stay orthonormal. The set of all valid values is a curved surface called a manifold. **Riemannian optimisation** is gradient descent that stays on that surface: compute the gradient, keep only the part that lies along the surface (the Riemannian gradient), take a step, and snap back onto the surface.
- **Centralized vs. distributed.** A centralized solver collects every measurement on one computer. A distributed solver lets each robot work on its own variables and exchange only what its neighbours need. This saves bandwidth and keeps most data private, but each robot now sees only part of the problem.

## The problem

The paper's review of existing work comes down to this table: every method is missing at least one of three properties.

| Approach | How it works | What is missing |
|---|---|---|
| Local-search back-ends (e.g. Gauss–Newton, Levenberg–Marquardt in GTSAM) | Start from an initial guess and go downhill | Can stop at a "significantly suboptimal" critical point with no warning |
| Distributed back-ends for general factor graphs (DDF-SAM, Gaussian belief propagation, consensus ADMM and others) | Each robot runs a local search and exchanges messages | Same local-search weakness; the paper adds that Gaussian belief propagation even lacks convergence guarantees |
| Distributed range-fusion systems (UWB swarms and relative-pose estimators) | Tailored estimators for one sensor combination | No unified treatment of all state and measurement combinations, and no guarantee on solution quality |
| SE-Sync | SDP relaxation of pose-graph optimisation, solved with the Riemannian Staircase | Certifiable, but centralized and without range measurements |
| DC2-PGO | Distributed version of SE-Sync | Certifiable and distributed, but pose graphs only |
| CORA | SDP relaxation that also covers ranges | Certifiable with ranges, but centralized |

So the gap is the cell "distributed + ranges + certificate". The paper states that DC2-PGO is, to the authors' knowledge, the only distributed certifiably correct algorithm for robotic perception, and that DCORA is the first for RA-SLAM.

Figure 1 shows the setting. Three agents each have a chain of poses (circles) and some landmarks (stars). Black lines are relative pose measurements and blue lines are ranges. Dotted lines cross between agents.

![Figure 1. (a) Three agents A_α, A_β, A_γ. Circles are poses, stars are landmarks. Black lines are relative pose measurements, blue lines are range measurements. Solid lines are odometry, dash-dotted lines are loop closures inside one agent, dotted lines are loop closures between agents. Red states are "public" (they touch another agent's state through a measurement), black states are "private". (b) The communication graph: who can talk to whom. (From the paper.)](fig1.jpg)

## Key idea

DCORA does not invent a new relaxation or a new optimiser. Its idea is that the two existing pieces fit together:

1. **CORA's formulation** turns the awkward range term into a quadratic one by adding one unit vector per range measurement. After that, the whole problem can be relaxed into an SDP, and the SDP can be solved cheaply as a smooth optimisation over a product of simple manifolds.
2. **DC2-PGO's machinery** (block coordinate descent on manifolds, a distributed eigenvalue check, a distributed saddle escape) works on "a product of arbitrary smooth Riemannian manifolds". CORA's manifolds qualify.
3. The new work is the bookkeeping that makes the second run on the first: **who owns which variable** now that there are landmarks and range vectors, and **which variables must be shared**.

**An analogy.** Several people assemble one huge jigsaw puzzle at separate tables. Each person works only on their own section and shows the neighbours just the edge pieces that connect to them. When everyone says "I cannot improve my section any further", an inspector computes a single number for the whole puzzle. If the number is not negative, it is proven that no better arrangement exists. If it is negative, the inspector also hands out a direction in which the arrangement can be improved, but only by lifting pieces off the table into one more dimension. Everyone then continues from there.

| | Before | DCORA |
|---|---|---|
| Ranges between robots and to landmarks | Certifiable only on one central computer (CORA) | Certifiable with each robot optimising its own block |
| Distributed certifiable solver | Relative poses only (DC2-PGO) | Relative poses + ranges + landmarks |
| What is exchanged | Everything (centralized) | Only public states and the unit vectors of shared ranges |
| What you get back | An estimate | An estimate + a lower bound f\*_SDP + a yes/no certificate |

## How it works

```flow
1. Write the cost | Maximum-likelihood cost over poses and landmarks; each range gets an extra unit vector so every term is quadratic (Problems 1–2).
2. Relax and factor | Relax to an SDP in a big matrix Z, then solve it through a thin factor X whose columns live on Stiefel manifolds, spheres and plain vectors (Problems 3–5).
3. Split among agents | Every variable has one owner; states that touch another agent are public, the rest stay private.
4. Initialise and descend | Start at rank p = d, lift to rank p0, then run Riemannian block coordinate descent (RBCD) until the gradient vanishes.
5. Certify or climb | Build the certificate matrix S and find its smallest eigenvalue. If it is ≥ 0, stop. If not, add one dimension, escape along the eigenvector and return to step 4.
6. Round | Project the solution back to real poses in SE(d) and return it with the lower bound f\*_SDP.
```

### Step 1: Write the cost

The starting point (Problem 1 in the paper) is the maximum-likelihood cost. The unknowns are a rotation R_i and a position t_i for every pose i; a landmark is treated as a pose whose rotation is never used, which keeps the notation short.

```
minimise over R_i ∈ SO(d), t_i ∈ R^d:
    Σ over pose edges (i,j):   κ_ij · ‖ R_j − R_i · R̃_ij ‖²_F
  + Σ over pose edges (i,j):   τ_ij · ‖ t_j − t_i − R_i · t̃_ij ‖²
  + Σ over range edges (i,j):  ρ_ij · ( ‖ t_j − t_i ‖ − r̃_ij )²
```

- d is 2 or 3. SO(d) is the set of rotation matrices.
- R̃_ij and t̃_ij are the measured relative rotation and translation from pose i to pose j. r̃_ij is a measured distance.
- κ, τ and ρ are precisions: how much each measurement is trusted (one over its variance). In the synthetic tests the paper uses ρ = 100 per m², i.e. a range standard deviation of 0.1 m.
- ‖·‖_F is the Frobenius norm: the square root of the sum of squared matrix entries.

In words: the first line says "the rotation of j should equal the rotation of i followed by the measured relative rotation". The second says "the position of j should equal the position of i plus the measured step, expressed in i's frame". The third says "the distance between i and j should equal the measured range".

The third line is the troublemaker. The first two are quadratic in the unknowns. The third contains ‖t_j − t_i‖, a square root, which is not quadratic and so does not fit the SDP recipe.

**The unit-vector trick (Problem 2).** For each range, introduce a new unknown r_ij, a vector of length 1. Think of it as "the direction from i to j", which the sensor did not measure. The range term becomes

```
ρ_ij · ‖ t_j − t_i − r̃_ij · r_ij ‖²        with ‖ r_ij ‖² = 1
```

In words: "j should sit at i plus the measured distance along some unit direction, and the optimiser is free to choose the direction". The best direction always points from i to j, and with that choice the new term equals the old one.

A numeric check: let t_j − t_i = (3, 4), so the true distance is 5, and let the measured range be 4.8. The best unit vector is (0.6, 0.8). Then r̃·r = (2.88, 3.84), the leftover is (0.12, 0.16), and its length is 0.2 = 5 − 4.8. Both forms give an error of 0.2.

Problem 2 makes one more change: the rotation constraint R ∈ SO(d) is loosened to R^T R = I (orthogonal matrices, which also include reflections). Now the cost is quadratic and every constraint is a quadratic equality. This form is called a **QCQP** (quadratically constrained quadratic program). It is still non-convex.

### Step 2: Relax and factor

**From QCQP to SDP (Problem 3).** Stack all unknowns side by side into one wide matrix

```
X = [ R_1 … R_n | r_1 … r_l | t_1 … t_n ]
```

with d rows and k = n(d + 1) + l columns, where n is the number of poses and l the number of range measurements. Every term of the cost and every constraint only involves inner products between columns of X, so everything can be written with the k × k matrix Z = X^T X:

```
minimise  tr(Q · Z)     subject to  tr(A_i · Z) = b_i  (i = 1 … m),   Z positive semidefinite
```

Q collects all the measurement weights, and the pairs (A_i, b_i) encode "columns of each R are orthonormal" and "each r has length 1". The paper takes Q and A_i from the CORA paper's appendices and does not reprint them.

The only thing that is dropped is the requirement that Z has rank d (that it really comes from a d-row X). Without it, the problem is convex. This step is **Shor's relaxation**. Its optimal value is the lower bound f\*_SDP.

**Why not solve the SDP directly?** Size. Toy numbers for illustration, not from the paper: with n = 1,000 poses in 3D and l = 500 ranges, k = 1,000 × 4 + 500 = 4,500, so Z has about 20 million entries. Generic SDP solvers do not scale to that.

**Burer–Monteiro factorisation (Problem 4).** The paper relies on the observation that the SDP "should often admit low-rank solutions", and reports that this has been found in practice in the CORA paper. So instead of Z, optimise a thin factor X with p rows, where p is a small number that is at least d, and use Z = X^T X. This forces rank(Z) ≤ p and Z is automatically positive semidefinite. In the toy case with p = 4, X has 4 × 4,500 = 18,000 entries instead of 20 million.

**What the constraints look like for X (Problem 5).** With p rows, each block of X lives on a simple set:

| Block | Lives on | Meaning |
|---|---|---|
| R_i (p × d) | Stiefel manifold St(p, d): d orthonormal columns in p dimensions | A rotation frame that may tilt into the extra dimensions |
| r_ij (p × 1) | Unit sphere in p dimensions | A direction of length 1 |
| t_i (p × 1) | Plain R^p | A position with extra coordinates |

The cost is the same three sums as before, just with these lifted variables. So Problem 5 reads "the original problem, but everything is allowed to live in p ≥ d dimensions". When p = d it is exactly the QCQP of Step 1. The product of all these sets is the manifold the paper calls M_RA-SLAM(p, n, l), and this is the problem DCORA actually optimises.

The price of the factorisation is that the problem in X is non-convex again, so a solver may stop at a critical point that is not the SDP optimum. Step 5 deals with that.

### Step 3: Split among agents

The block coordinate descent of Step 4 needs X cut into blocks, one block per agent. In DC2-PGO this was obvious: each robot owns the poses of its own trajectory. With landmarks and range vectors it is "less obvious", and the paper sets three ownership rules:

| Variable | Owner |
|---|---|
| Pose (R_i, t_i) | The robot whose trajectory it belongs to (same as DC2-PGO) |
| Landmark | One agent, decided by a consensus step among agents |
| Unit vector r_ij of a range | The agent whose onboard sensor took that range measurement |

In the synthetic experiments the consensus rule is concrete: a landmark belongs to the agent with the most range measurements connected to it, which minimises communication.

**Public and private (Definition 1).** A state that is connected by a measurement to a state of another agent is **public**. All others are **private**. Before an agent takes its local step, it only needs a cached copy of its neighbours' public states. If the shared measurement is a range taken by the other agent, it also caches that range's unit vector. Private states, loop closures inside one agent, and odometry never leave the robot.

In Figure 1(a) the red circles and the red star are public: each has a dotted line to another agent. Everything black is invisible to the other agents.

### Step 4: Initialise and descend

**Initialisation and lifting (Algorithm 1, lines 1–2).** An initial guess X_init is computed at rank p = d by a distributed initialisation. It is then lifted to the starting rank p0 ≥ d of the staircase by multiplying with a random matrix Y_rand from St(p0, d):

```
X = Y_rand · X_init
```

In words: place the d-dimensional guess into a random d-dimensional slice of the p0-dimensional space. Because Y_rand has orthonormal columns, X^T X is unchanged, so the cost is the same; the solution just has room to move now.

**RBCD (line 4).** Riemannian block coordinate descent is the optimiser taken from DC2-PGO. The idea: instead of updating all of X at once, update one agent's block while the other blocks are held fixed at their latest communicated values. The agent only needs its own measurements and the cached public states of its neighbours, so the update is a local computation. Agents repeat this in turns until the Riemannian gradient of the whole problem is (close to) zero. The result X\* is a **first-order critical point**.

What the paper says about RBCD, citing DC2-PGO: it works on a product of arbitrary smooth Riemannian manifolds, it provably converges to first-order critical points, its global rate is sublinear (slow near the end), and it assumes the agents are synchronised. The details of the turn-taking and the accelerated variant RBCD++ are in the DC2-PGO paper and are not repeated here.

"Sublinear" matters later. A second-order method such as the trust-region solver in CORA gains digits of accuracy quickly near the solution. RBCD keeps shrinking the gradient but slowly, so its final X\* is a less exact critical point.

### Step 5: Certify or climb

This is the Riemannian Staircase (Algorithm 1, lines 5–12).

**The certificate matrix (line 6).** At the critical point X\*, compute

```
S(X*) = Q + Σ_i λ_i · A_i
```

where λ_i are the Lagrange multipliers of the constraints at X\*. A Lagrange multiplier is the "price" of a constraint: how much the cost would change if the constraint were loosened a little. So S is the cost matrix Q corrected by the prices of all constraints.

**The test (lines 7–9).** Compute the smallest eigenvalue λ_min of S and its eigenvector v.

- If λ_min ≥ 0, then S is positive semidefinite, and by the KKT conditions of the SDP (Theorem 1 of the CORA paper), Z = X\*^T X\* is a **global** optimum of the convex SDP. Stop.
- If λ_min < 0, X\* is not optimal for the SDP, and v shows how to improve it.

Why does this prove optimality? The paper only cites the theorem; the standard argument, as background, is short. At a critical point S·X\*^T = 0. For any other feasible Z, the difference in cost works out to tr(S·Z), and the trace of a product of two positive semidefinite matrices is never negative. So no feasible Z is cheaper.

In practice the eigenvalue is never exactly zero because of rounding, so the paper "regularises" S by a **certification tolerance ε > 0**. Our reading: a solution is accepted when λ_min is not below −ε. The default is ε = 1e-3.

**The escape (lines 5, 11, 12).** Add one row of zeros to X\*. This is the same solution, written at rank p + 1; its cost has not changed. Now form the direction

```
Ẋ+ = [ 0 ; v^T ]        (zeros in the first p rows, the eigenvector in the new row)
```

In words: leave everything as it is in the old dimensions and push the variables into the new dimension by amounts given by v. The paper calls this a **second-order descent direction**: the slope along it is zero (X\* is still a critical point at the new rank) but the curvature is negative, v^T S v < 0, so X\* is a saddle point at rank p + 1. A line search along Ẋ+ finds a strictly lower cost, and RBCD restarts from there.

The loop "descend → check → add a dimension" continues until the check passes. Each pass up the staircase gives the solver one more dimension to go around the wall that trapped it. The paper notes that a good initial guess avoids "the need to increase rank multiple times".

In DC2-PGO the eigenvalue computation and the escape are distributed procedures too (Algorithms 6 and 7 of that paper). DCORA reuses them.

### Step 6: Round

When the check passes, the algorithm records

```
f*_SDP = ⟨ Q, X*^T X* ⟩_F  = tr(Q · X*^T X*)
```

which is the optimal value of the SDP and therefore a lower bound on the cost of the original problem. Then X\* (p rows) is projected back to real poses T in SE(d)^n, with proper rotations in SO(d) and positions in R^d, by a distributed rounding step taken from CORA (its Algorithm 3).

The logic of the guarantee is a chain:

```
f*_SDP  ≤  best cost of Problem 2  ≤  best cost of Problem 1  ≤  cost of the rounded T
```

If the first and last numbers are equal, T is a global optimum of the original maximum-likelihood problem; the paper calls the relaxation **tight** in that case and says it often is in practice. If they differ, the gap tells you how far from optimal T can be at most. Either way you learn something a local solver never tells you.

**What is actually distributed in the experiments.** The paper is open about this: for convenience the evaluation code centralises two steps, the initialisation (line 1) and the minimum-eigenpair computation (line 7, with a Lanczos-based method). The authors argue this only changes run time, not the measured quality: the certified solution does not depend on the initial guess, and the centralized eigen-solver has the same asymptotic convergence rate as the distributed one. Run time is not evaluated at all.

## Worked example

**Part 1. Why a certificate matters.** Toy numbers for illustration, not from the paper. A robot drives past a UWB anchor in 2D. Odometry gives three positions: (0, 0), (1, 0) and (2, 0.2). The anchor is really at (1, 2), so the three noise-free ranges are 2.236 m, 2.000 m and 2.059 m. Assume ρ = 1 and trust the odometry fully, so the only unknown is the anchor.

| Start of the local solver | Where it ends | Cost |
|---|---|---|
| Anchor guessed at (1, 1), the correct side of the path | (1.00, 2.00) | 0 |
| Anchor guessed at (1, −1), the wrong side | (1.40, −1.84) | 0.024 |

The second run converges cleanly. Its gradient is zero and each range residual is below 0.16 m. Nothing in the solver's output says that the anchor is on the wrong side of the car by almost 4 m. This is the mirror ambiguity of ranges taken from a nearly straight path.

What the certifiable method adds:

1. The lower bound. Here the SDP bound would be 0 (the data are noise-free), and the wrong solution costs 0.024 > 0. The certificate fails: S has a negative eigenvalue.
2. The escape. In 2D the anchor would have to cross the path to reach the other side, and the cost goes up on the way. With one extra dimension (p = 3), the anchor can swing **over** the path, like a door turning on its hinge, with the ranges staying nearly satisfied the whole way. The eigenvector v points in that direction.
3. After the escape, RBCD slides down to the configuration that, rounded back to 2D, is (1, 2) with cost 0 = the bound. Certified.

**Part 2. A real row of Table I: MR.CLAM session 7.** Five ground robots, 15 landmarks, ranges to barcode fiducials (bearings are discarded to make it a pure RA-SLAM problem), odometry from open-loop wheel velocity commands.

| Stage | What happens |
|---|---|
| Solve | DCORA runs the staircase; CORA does the same with a second-order trust-region solver |
| Certify at the default ε = 1e-3 | Neither solver passes |
| Loosen ε through 5e-3, 1e-2, 5e-2 | CORA passes at 1e-2. DCORA passes only at 5e-2, the loosest value in the set |
| Report | f\*_SDP is 3091.4 (DCORA) and 3038.4 (CORA). Translation ATE 0.31 m vs 0.27 m, rotation ATE 0.14° vs 0.13° |

This is the hardest of the five cases and the one where the two solvers differ most. Our reading: the two values of f\*_SDP differ by about 1.7%, although both are meant to be the optimum of the same convex problem, so at these loose tolerances "certified" means "optimal up to the tolerance" and the two solvers have stopped at slightly different points.

## Results

**Setup.** Two experiments. (1) Real data: DCORA against CORA on TIERS and on four sessions of UTIAS MR.CLAM, which the authors say are the only public real-world multi-agent RA-SLAM datasets. The metric is absolute trajectory error (ATE): the RMSE between estimated and ground-truth poses after Umeyama alignment, computed with the evo tool, separately for translation and rotation. To make the comparison fair, CORA was reimplemented on DCORA's Riemannian trust-region back-end (ROPTLIB) with CORA's original default parameters. (2) Synthetic data: a parameter sweep over the number of agents, the number of landmarks and the density of range measurements.

The datasets:

| Dataset | Robots and sensors |
|---|---|
| TIERS | 5 ground robots with stereo visual odometry and UWB ranging between robots. One robot stood still and acts as a landmark; four moved in non-overlapping geometric patterns |
| MR.CLAM (sessions 2, 4, 6, 7) | 5 ground robots and 15 landmarks, all with barcode fiducials; cameras give range (the bearing is ignored); odometry from open-loop wheel velocity commands. The other sessions had large ground-truth dropouts |

**Table I, certification.** f\*_SDP is the certified lower bound; ε is the tolerance that was needed.

| Dataset | f\*_SDP (DCORA / CORA) | ε needed (DCORA / CORA) |
|---|---|---|
| TIERS | 1920.4 / 1921.9 | 1e-2 / 1e-3 |
| MR.CLAM 2 | 7032.9 / 7034.6 | 5e-3 / 1e-3 |
| MR.CLAM 4 | 4173.2 / 4173.1 | 5e-3 / 1e-3 |
| MR.CLAM 6 | 3124.8 / 3124.5 | 5e-3 / 1e-3 |
| MR.CLAM 7 | 3091.4 / 3038.4 | 5e-2 / 1e-2 |

**Table I, accuracy.**

| Dataset | Translation ATE m (DCORA / CORA) | Rotation ATE ° (DCORA / CORA) |
|---|---|---|
| TIERS | 0.04 / 0.04 | 0.05 / 0.05 |
| MR.CLAM 2 | 0.15 / 0.17 | 0.12 / 0.12 |
| MR.CLAM 4 | 0.13 / 0.13 | 0.10 / 0.10 |
| MR.CLAM 6 | 0.27 / 0.26 | 0.14 / 0.14 |
| MR.CLAM 7 | 0.31 / 0.27 | 0.14 / 0.13 |

How to read these numbers:

- **All ten solutions are certified**, but DCORA always needs a looser tolerance: 5 to 10 times looser than CORA on every dataset.
- **The accuracy is practically the same.** The largest translation gap is 0.04 m (MR.CLAM 7), and on MR.CLAM 2 DCORA is 0.02 m better. Rotation differs by at most 0.01°.
- **Why they should match.** The paper's explanation: both algorithms solve the same SDP, and the order of the optimiser (first-order RBCD vs. second-order trust region) does not change the optimum. The small differences come from RBCD's sublinear convergence: its critical point is less exact, so it needs a looser ε, and f\*_SDP and the ATE shift slightly.
- **This table does not compare against a local solver.** The authors point to the CORA paper for the comparison against GTSAM's Levenberg–Marquardt. So the claim here is "distributing the solver costs almost nothing in accuracy", not "certifiable beats local search".
- The rotation unit is printed as degrees in the table. Values of 0.05–0.14° are small next to translation errors of 0.04–0.31 m; we report them as printed.

**The parametric study.** Two standard synthetic pose-graph datasets are modified into 24 RA-SLAM problems (2 datasets × 3 agent counts × 2 landmark counts × 2 range densities). Poses are split evenly and contiguously among 2, 4 or 8 agents. There are 8 or 16 fixed landmarks. From each pose a range is generated, with probability 0.5 or 1.0, to (i) a random pose of some agent and (ii) a random landmark, both within r_max = 100 m, with precision ρ = 100 per m².

![Figure 2. The two synthetic datasets after modification: (a) smallGrid3D, a grid a few metres across, and (b) sphere2500, a sphere about 100 m across. The red-to-yellow line is the original trajectory. The blue and green circles are the added landmarks, placed around the trajectory. Agents and range measurements are not drawn. (From the paper.)](fig2.jpg)

Two quantities are tracked at every RBCD iteration at rank p = 3:

- **Normalised relative suboptimality upper bound**, (f(X_k) − f\*_SDP) / f\*_SDP. Where this curve flattens shows how far the rank-3 solution stays above the SDP bound, i.e. how tight the relaxation is. Lower is tighter.
- **Riemannian gradient norm.** How exactly RBCD has reached a critical point. Lower is more exact, and the speed of the drop is the convergence rate.

![Figure 3, panel (a). smallGrid3D. Top row: suboptimality bound; bottom row: gradient norm; both on log scales against RBCD iterations (0–500). Columns: (i) 8 landmarks, range probability 0.5; (ii) 16 landmarks, 0.5; (iii) 8 landmarks, 1.0; (iv) 16 landmarks, 1.0. Blue: 2 agents, orange: 4 agents, green: 8 agents. Look at the bottom row: blue flattens first, green last. (From the paper.)](fig3.jpg)

In Figure 3(a) the order is clean in every column: the more agents, the more iterations RBCD needs. Reading the plot, the two-agent gradient norm reaches its floor in well under 100 iterations, four agents need roughly 150–200, and eight agents are still descending near iteration 500. The suboptimality bound flattens somewhere between about 1e-3 and a few times 1e-2 in all cases (plot readings).

![Figure 3, panel (b). sphere2500, same layout, 0–1000 iterations. In columns (iii) and (iv), where every possible range is generated, the green curve (8 agents) drops below the orange one (4 agents) late in the run, in both rows. (From the paper.)](fig4.jpg)

Figure 3(b) is the larger problem. With two agents the gradient norm falls steadily to a floor within roughly 500–850 iterations; with four and eight agents it is still two to three orders of magnitude higher after 1,000 iterations (plot readings). The exception the paper points out is at range probability 1.0, columns (iii) and (iv): the eight-agent system ends with better convergence and precision than the four-agent system.

What the authors conclude:

- **The number of agents is the main factor** for convergence rate and solution precision. More agents means more blocks and more of the problem hidden behind block boundaries.
- **Range density can compensate.** Their conjecture: splitting the graph among more agents turns loop closures inside one agent into loop closures between agents, which weakens each agent's own pose graph; dense range measurements make up for that lost connectivity.
- **Tightness follows connectivity.** Increasing range density improves SDP tightness as the number of agents grows.

Note the word "conjecture": the paper offers this explanation without a dedicated experiment.

## Limitations

- **Not fully distributed as evaluated.** Initialisation and the eigenvalue check were run centrally. The fully distributed implementation is future work.
- **No run time, no communication cost.** The paper explicitly does not evaluate run time. There are no numbers for messages exchanged, bytes sent or wall-clock time, which are the first things a multi-robot system designer needs.
- **Slow convergence.** RBCD is sublinear. On sphere2500 with four or eight agents the gradient is far from zero after 1,000 iterations. The authors themselves call for second-order information in RBCD.
- **Loose certificates.** DCORA needed ε up to 5e-2, 50 times the default. The paper does not discuss how much a certificate at that tolerance is worth, and on MR.CLAM 7 the two "certified" bounds differ by about 1.7% (our calculation from Table I).
- **Small real-world evaluation.** Five robots, two dataset families, five problem instances. Larger teams and other noise levels are left for future work.
- **Tightness is not guaranteed.** The certificate works when the SDP is tight. The paper says this is often true in practice and lists "sufficient conditions for exactness under bounded noise" as an open problem.
- **No outlier handling (our observation).** The cost is plain least squares. A UWB range that bounced off a wall enters with full weight, and a certified optimum of a cost that contains bad measurements is still a bad estimate.
- **Batch and synchronised.** The algorithm solves one fixed problem with synchronised agents. Incremental updates and asynchronous communication are outside its scope.
- **Only CORA as a baseline.** There is no comparison with other distributed back-ends on the same data.

## Questions you might have

**Q. Does "certifiably correct" mean the map is guaranteed to be right?**
No. It means the returned estimate is proven to be the global minimum of the maximum-likelihood cost for the given measurements, in the cases where the relaxation is tight. If the measurements contain outliers or the noise model is wrong, the best fit to them can still be far from the truth. The guarantee removes one failure source, the solver getting stuck, and not the others.

**Q. Why not just run Gauss–Newton with a good initial guess?**
Often that works. The problem is that you cannot tell when it did not: a local solver reports convergence at any critical point. With ranges, mirror-image and wrong-side solutions (as in the toy example above) are common when the initial guess is poor. DCORA's result does not depend on the initial guess; the paper says a good guess only reduces how many times the rank has to be increased.

**Q. How can adding dimensions help solve a 2D or 3D problem?**
A local minimum is a pit with walls on all sides. In a higher-dimensional space the same configuration may have a way out that did not exist before, like swinging the anchor over the path in the toy example. The eigenvector of the certificate matrix gives that way out. At the end the solution is projected back to d dimensions, and when the relaxation is tight the high-dimensional solution already lies in a d-dimensional slice, so nothing is lost by the projection.

**Q. What exactly is new compared with CORA and DC2-PGO?**
The relaxation is CORA's and the solver is DC2-PGO's. New here are the variable-ownership rules for landmarks and range unit vectors, the public/private labelling that decides what is transmitted, an open-source implementation, a head-to-head test showing that the distributed solver reaches about the same certified solutions as the centralized one, and the study of how agent count, landmark count and range density affect convergence and tightness.

**Q. Why does DCORA need a looser tolerance than CORA?**
Because its optimiser is first-order. The certificate matrix is built from the Lagrange multipliers at X\*, and those are only as exact as X\* is a critical point. RBCD stops with a larger leftover gradient than a trust-region method, so its S has a small negative eigenvalue from pure inexactness, and ε has to absorb it. This is the paper's own explanation.

**Q. What happens when the relaxation is not tight?**
The algorithm still returns a rounded estimate T and the bound f\*_SDP. You can compute the cost of T and compare: the gap is an upper bound on how suboptimal T is. So even without tightness you get a quality measure, only not a proof of optimality. The paper does not show such a case on real data.

**Q. What would I need to run this myself?**
The released code, a set of relative pose measurements with precisions, range measurements with known endpoints, and an assignment of poses to agents. The input is a batch problem, so it fits offline map building or a periodic back-end better than a per-frame estimator. Expect no guidance on run time from the paper.

## Practical lens

**Where it fits a parking stack.** This is a back-end, and specifically a multi-robot one. For a single car, the relevant method is its centralized parent, CORA; DCORA becomes relevant if several vehicles (or a vehicle and infrastructure nodes) build one garage map together. The measurement types match a GNSS-denied garage well: relative poses from wheel, visual or AVM-based odometry go in as pose edges with their precisions, and UWB anchors on pillars are exactly the "landmarks with range edges" of this paper. The natural use is offline or at low rate: when a multi-session garage map is built, the certificate answers the question "did the optimiser fall into a wrong fold of the map?".

**What would break on a real car.**

- **Non-line-of-sight ranges.** In a garage full of pillars and parked cars, UWB ranges are often too long because the direct path is blocked. The cost here has no robust kernel, so those ranges would bend the certified solution.
- **Real-time use.** There is no run-time number, RBCD needs hundreds to thousands of iterations in the synthetic tests, and the problem is solved as one batch.
- **Synchronisation and communication.** Agents are assumed synchronised, and the communication load is not measured.
- **Loop closures from vision.** Range data association is known, but the relative-pose loop closures in the same graph are not. Repetitive pillars and parking lines produce false loop closures, and a globally optimal solution to a graph with a false loop closure is still a wrong map.

**What you could try in a week.** Take one recorded garage drive with odometry, simulate 4–8 wall anchors and ranges with 0.1 m noise (the paper's ρ = 100 per m²), and build the batch problem. Run the released DCORA/CORA code and a Levenberg–Marquardt solver from deliberately poor initial guesses (anchors on the wrong side of the aisle). Count how often the local solver ends in a wrong-side solution and whether the certificate catches every such case. Then add a positive bias to 10% of the ranges, as a stand-in for non-line-of-sight, and watch how the ATE and the tolerance needed for certification react.

**Paper opportunity.** Two gaps are visible. First, certifiable RA-SLAM with a robust range cost for non-line-of-sight errors, evaluated in a parking garage: the paper's own future work names "various noise regimes" but not outliers. Second, using the certificate as a run-time monitor: a failed or loose certificate (a large ε, a large gap between f\*_SDP and the rounded cost) could be the trigger for "do not trust this map update", which is a link between robust SLAM and safe planning that this paper does not explore.

## Key terms

- **RA-SLAM (range-aided SLAM)**: SLAM whose measurements include point-to-point distances in addition to relative poses.
- **Certifiably correct algorithm**: an algorithm that returns a solution together with a proof of global optimality for a restricted but practically relevant set of problem instances.
- **SDP relaxation**: a convex problem over a positive semidefinite matrix obtained by dropping a rank constraint; its optimum is a lower bound on the original problem.
- **Burer–Monteiro method**: solving an SDP through a thin factor X with Z = X^T X instead of the full matrix Z.
- **Stiefel manifold St(p, d)**: the set of p × d matrices with orthonormal columns; a rotation frame living in a higher-dimensional space.
- **Riemannian Staircase**: optimise at rank p, check the certificate, and if it fails move to rank p + 1 using the eigenvector as a descent direction.
- **RBCD (Riemannian block coordinate descent)**: agents take turns improving their own block of variables on the manifold while the others are held fixed.
- **Dual certificate matrix S**: Q plus the constraints weighted by their Lagrange multipliers; if its smallest eigenvalue is ≥ 0 the solution is globally optimal for the SDP.
- **Public / private state**: a state connected to another agent's state by a measurement (shared) / any other state (kept local).
