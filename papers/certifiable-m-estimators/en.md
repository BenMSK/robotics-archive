> **TL;DR** Robust SLAM backends reject outliers with graduated non-convexity (GNC), a loop of weighted least-squares solves. Each solve is normally a local one that can stop in the wrong valley without saying so. This paper swaps it for a certifiable solve built from ordinary GTSAM factors, so every step comes with a global-optimality check. From a random start, Certi-GNC matches local GNC with a good odometry start on pose graphs and clearly beats it on landmark SLAM with 10–30% wrong edges, but takes minutes where local GNC takes seconds.

| At a glance | |
|---|---|
| **Task** | Optimize a pose graph or a landmark SLAM graph in which 10–30% of the loop-closure or landmark edges are wrong, and know whether each solve can be trusted |
| **Input → output** | A factor graph with some wrong measurements + any initial guess (random is fine) → poses and landmarks, one weight in [0, 1] per measurement, and for every inner solve a certificate and a lower bound on the cost |
| **Core idea** | Keep the GNC outer loop and solve each inner weighted least-squares problem with Certi-FGO: lift the factor graph to a higher rank, solve it with GTSAM's own LM, check the certificate matrix, raise the rank if the check fails |
| **Tested on** | Intel (pose graph) and the first 1,600 poses of Trees (landmark SLAM), 10 / 20 / 30% random outlier edges, 10 trials each, on a laptop CPU |
| **Headline result** | On Trees, median translation error ≈ 0.5–2 m from a random start, against ≈ 12–29 m for local GNC with a good odometry start (read off the box plots); the price is 100–350 s against about 10 s |
| **Code** | Released: github.com/NEU-RAL/Certi-GNC |

## Why this paper

In an indoor garage every pillar and parking line looks like the next one. Place recognition then produces loop closures that look right and are wrong, and one such edge can fold a least-squares map.

The standard defence is a robust loss solved with GNC, and it works most of the time. It has two weak spots. It still needs a reasonable initial guess, and when it fails it returns a map with the same confidence as when it succeeds.

This paper keeps GNC and puts a solver with a mathematical certificate inside it. It is also a compact way to learn what "certifiable optimization" means in practice: after this post you should be able to say what a QCQP, an SDP relaxation, a Burer–Monteiro factorization and a certificate matrix are, and why they fit into a factor-graph library without special code.

## Before you read

- **Least squares and outliers.** Five sensors measure the distance to a wall: 2.0, 2.1, 1.9, 2.0 and 9.0 m. Least squares returns the mean, 3.4 m, because squaring makes the one bad reading cost more than all the others together. Plain least squares has a **breakdown point of zero**: a vanishingly small fraction of outliers can make the answer arbitrarily bad.
- **M-estimator and robust loss.** Replace the square r² by a loss ρ(r) that grows more slowly for large residuals (a residual r is "measurement minus what the current estimate predicts"). **Truncated least squares (TLS)** is quadratic up to a threshold c and flat beyond it, so a reading that is wrong by 7 m costs the same as one that is wrong by c. The price is that the loss is no longer convex. The cost surface gets many valleys, and a local solver (Gauss–Newton, Levenberg–Marquardt) ends in whichever valley is closest to where it started.
- **Reweighting: IRLS and GNC.** The Black–Rangarajan duality says that minimizing Σ ρ(rᵢ) over the state x is the same as minimizing Σ [wᵢ·rᵢ² + Φ(wᵢ)] over x and one weight wᵢ ∈ [0, 1] per measurement. So you alternate: fix the weights and solve a weighted least-squares (WLS) problem, then fix x and update each weight in closed form (large residual, small weight). This is iteratively reweighted least squares (IRLS). GNC adds a control parameter μ: it starts from a convex version of the loss and tightens it step by step into the real TLS loss.
- **Factor graph.** A picture of an estimation problem: variable nodes are the unknowns (poses, landmarks) and factor nodes are the measurements that tie a few unknowns together. Libraries such as GTSAM solve any graph built from such pieces.
- **QCQP and SDP.** A quadratically constrained quadratic program (QCQP) has a quadratic cost and quadratic equality constraints. Pose-graph and landmark SLAM fit, because "R is a rotation" can be written as RᵀR = I, which is quadratic in the entries of R. A matrix is positive semidefinite (PSD, written Z ⪰ 0) when it is symmetric and has no negative eigenvalue. A semidefinite program (SDP) is a convex problem over PSD matrices. Convex means one valley, so a solver cannot get stuck.
- **Manifold and Riemannian optimization.** A manifold is a smooth curved set, such as the unit circle or the set of rotation matrices. Riemannian optimization is ordinary Gauss–Newton or LM adapted to it: compute a step in the flat tangent space at the current point, then map the result back onto the curved set (a "retraction"). GTSAM already works this way for poses.

Figure 8 shows the GNC idea in one strip. Each small plot is the loss as a function of the residual. Left: a small μ gives a wide, bowl-like curve (red) that is easy to minimize. Right: a large μ gives the flat-shouldered TLS shape, where a large residual stops mattering.

![Figure 2, dashed panel. The GNC surrogate of the truncated least-squares loss for three values of μ (red curve), with the other members of the family in grey. From left to right μ increases and the loss goes from a convex bowl to the truncated shape. (From the paper.)](fig8.jpg)

## The problem

GNC turns one hard robust problem into a sequence of weighted least-squares problems. That helps only if each of them is solved correctly. In SLAM this is not guaranteed, because rotations live on a curved space and the WLS problem is nonconvex even with no outliers. If an inner solve lands in a bad valley, its residuals are wrong, the weights computed from them are wrong, and the next step starts from that wrong state.

| Approach | How it works | Where it fails |
|---|---|---|
| Global optimization (branch and bound, polynomial optimization) | Searches the whole space | Finds the true optimum but is too expensive for SLAM-sized problems (the robust problem is NP-hard in general) |
| Plain local search on the robust loss | LM directly on Σ ρ(rᵢ) | Depends on the initial guess, and a good guess is even harder to get when outliers are present |
| GNC with a local inner solver (GNC-Local) | Sequence of WLS problems, each solved by LM | Each inner solve can stop in a local minimum, silently |
| GNC with a hand-built certifiable solver (e.g. SE-Sync) | Inner solve by convex relaxation | Works, but only for the few problem classes someone has derived a solver for |

![Figure 1. What a silent failure looks like. 30% of the loop closures are wrong (grey lines). Left, red: GNC with a local inner solver returns a tangled map for a pose graph (M3500, top) and for landmark SLAM (Trees, bottom). Right, blue: Certi-GNC recovers the grid and the building outline from the same data. (From the paper.)](fig1.jpg)

In Figure 1, look at the left column first. Nothing in the solver's output distinguishes these red maps from good ones: LM reported convergence in both cases. The grey lines are the wrong edges; a correct solution (right column) simply leaves them stretched across the map, because their weights went to zero. (Figure 1 is an illustration; the M3500 graph in its top row is not part of the quantitative experiments, which use Intel and Trees.)

## Key idea

Keep the GNC loop exactly as it is, and solve every inner WLS problem with **Certi-FGO**, the same group's certifiable factor-graph optimizer. The combination is called **Certi-GNC**.

Certifiable optimization rests on three steps.

1. **Relax.** Stack all unknowns in a tall matrix X. The cost and the constraints of the QCQP depend only on the product XXᵀ. **Shor's relaxation** replaces XXᵀ by any positive semidefinite matrix Z and forgets that Z should have low rank. The result is a convex SDP whose optimal value can never be above the true optimum: f_SDP ≤ f_QCQP.
2. **Solve small.** The SDP is too big to solve directly, so write Z = YYᵀ where Y has only p columns (the **Burer–Monteiro** factorization). The problem is nonconvex again, but small, and it is an ordinary smooth optimization on a manifold.
3. **Certify or lift.** From the solution build the **certificate matrix** S = Q + Σ λᵢAᵢ, where Q is the cost matrix, Aᵢ are the constraint matrices and λᵢ are the Lagrange multipliers. If S has no negative eigenvalue (S ⪰ 0), the solution is the global optimum of the SDP. If it has one, the corresponding eigenvector is a direction that lowers the cost. Add one column to Y (p → p + 1), move along that direction and solve again. This loop is the **Riemannian Staircase**.

**An analogy.** You are looking for the lowest point of a mountain range in fog. Stretch a smooth bowl-shaped sheet underneath the terrain. The lowest point of the sheet is easy to find and can never be higher than the lowest point of the terrain. If your valley touches the sheet at the sheet's lowest point, nothing can be lower and you can prove it. If there is a gap, the sheet shows which way is further down.

| | GNC-Local | Certi-GNC (this paper) |
|---|---|---|
| Inner WLS solve | LM from the previous estimate | Lifted factor graph + Riemannian Staircase |
| What you know after each solve | "LM converged" | The certificate S ⪰ 0 and a lower bound f_SDP |
| Initial guess | Matters a lot | Random is enough in the experiments |
| Cost | Seconds | Minutes |

The engineering claim matters as much. SE-Sync needed hand-derived matrices, a hand-specified manifold and custom gradient and Hessian code. Here GTSAM's existing LM solver and GNC run on the lifted graph unchanged.

## How it works

```flow
1. Start | All weights wᵢ = 1, a random initial state, and a small μ so the surrogate loss is convex.
2. Write the WLS problem as a QCQP | With weights fixed, the graph is a quadratic cost with one small block of constraints per variable.
3. Lift and solve | Give every variable p columns instead of d and solve the lifted factor graph with GTSAM's Riemannian LM.
4. Certify or raise the rank | Build S. If S ⪰ 0, accept. Otherwise raise p by one along the escape direction and solve again.
5. Update the weights | With the state fixed, set each wᵢ in closed form from its residual under the current surrogate ρ_μ.
6. Tighten μ | Increase μ so the surrogate moves toward truncated least squares, then go back to step 2.
7. Stop and round | When weights are 0 or 1, or the cost stops changing, round Y back to valid poses.
```

![Figure 2. The Certi-GNC loop. Box 1 (blue): certified variable update with the Riemannian Staircase. Box 2 (green): closed-form weight update. Step 3: μ increases and the surrogate loss (red curve in the dashed panel) goes from a wide convex bowl to the flat-topped TLS shape. Bottom: the same three steps repeated over time while the cost drops. (From the paper.)](fig2.jpg)

Figure 2 is the paper's own overview. Its box 1 covers our steps 2–4, box 2 is our step 5 and its circle 3 is our step 6. The staircase icon inside box 1 is the only part that differs from the GNC that GTSAM already ships.

### Step 1: Start

**In:** a factor graph. **Out:** the robust problem in a form GNC can iterate on, plus starting values.

The problem GNC wants to solve is the M-estimation problem (the paper's Eq. 1):

```
x* = argmin over x of   Σᵢ ρ( rᵢ(x) )
```

x is everything we estimate (all poses, all landmarks), rᵢ(x) is the residual of measurement i, and ρ is the robust loss. For the two problems in the paper the squared residuals are:

```
pose graph edge (i, j):      κ · ‖R_j − R_i·R̃_ij‖²  +  τ · ‖t_j − t_i − R_i·t̃_ij‖²
pose–landmark edge (i, k):   τ · ‖l_k − t_i − R_i·l̃_ik‖²
```

R_i and t_i are the rotation and position of pose i, l_k is the position of landmark k, the tilde marks a measured quantity, and κ, τ are the measurement precisions (inverse variances). In words: a relative-pose edge is happy when pose j sits where pose i plus the measured motion says it should; a landmark edge is happy when the landmark sits where pose i saw it.

The Black–Rangarajan duality (Theorem 1 in the paper) rewrites the robust problem with one extra weight per measurement:

```
min over x and w ∈ [0, 1]ⁿ of   Σᵢ [ wᵢ · rᵢ²(x)  +  Φ(wᵢ) ]
```

Φ is the **outlier process**: a penalty that is zero at w = 1 and grows as the weight is lowered, so the solver cannot switch every measurement off for free. The duality holds when the loss satisfies three conditions (with φ(z) = ρ(√z): φ′ → 1 at zero, φ′ → 0 at infinity, φ″ < 0), which the paper says most common robust losses do. A useful by-product: the optimal weights can be read as soft inlier indicators, 1 for "I trust this edge", 0 for "rejected".

Starting values: every weight is 1, μ is small (convex surrogate), and the state is a random sample on the feasible set. The baseline GNC-Local is also run from an odometry guess; Certi-GNC never is.

### Step 2: Write the weighted problem as a QCQP

**In:** the graph with weights fixed. **Out:** matrices Q, Aᵢ and numbers bᵢ. **Why:** the certificate machinery only exists for this problem form.

With the weights frozen, the variable update is `min over x of Σ wᵢ·rᵢ²(x)`. For pose graphs and landmark SLAM this can be written as (Eq. 3):

```
f_QCQP = min over X ∈ ℝ^(n×d) of   ⟨Q, XXᵀ⟩
         subject to                ⟨Aᵢ, XXᵀ⟩ = bᵢ   for i = 1 … m
```

X stacks all unknowns as block rows (for each pose its rotation matrix and its translation; d is 2 or 3). ⟨A, B⟩ is the sum of the element-wise products of two matrices, so ⟨Q, XXᵀ⟩ is just a quadratic function of the entries of X. Q collects all measurement terms, already multiplied by their weights. The constraints say "each rotation block is orthonormal": one equation ⟨Aᵢ, XXᵀ⟩ = bᵢ for each entry of RRᵀ = I.

Two properties of a factor graph carry over to this QCQP, and the rest of the method lives on them (Eq. 8).

- **Sparse cost.** Each factor touches only a few variables, so its piece of Q is non-zero only in the blocks of those variables. Q has the same sparsity pattern as the graph.
- **Block-separable constraints.** The feasible set is a Cartesian product: every variable can move independently of the others. So every constraint involves exactly one variable, and each Aᵢ is block-diagonal with a single non-zero block.

This problem is still nonconvex (the constraint set is curved), and in general NP-hard. Shor's relaxation (Eq. 4) makes it convex:

```
f_SDP = min over Z ⪰ 0 of   ⟨Q, Z⟩     subject to   ⟨Aᵢ, Z⟩ = bᵢ
```

Any XXᵀ is a PSD matrix of rank at most d. The relaxation keeps "PSD" and drops "rank at most d". The search space got bigger, so the minimum can only go down: f_SDP ≤ f_QCQP. And if the minimizer Z* happens to factor as X*X*ᵀ with d columns, then X* is a global minimizer of the QCQP. Earlier work shows this "exact recovery" often happens when measurement noise is small (the paper's Remark 1).

### Step 3: Lift and solve

**In:** the QCQP and a rank p. **Out:** a local solution Y of the lifted problem. **Why:** the SDP itself is far too large to solve directly.

Z is an n × n matrix. Toy numbers for illustration, not from the paper: 1,000 planar poses with 3 rows each give n = 3,000, so Z has 9 million entries. The Burer–Monteiro factorization writes Z = YYᵀ with Y ∈ ℝ^(n×p), d < p ≪ n (Eq. 5):

```
min over Y ∈ ℝ^(n×p) of   ⟨Q, YYᵀ⟩     subject to   ⟨Aᵢ, YYᵀ⟩ = bᵢ
```

With p = 4 the toy problem has 12,000 unknowns instead of 9 million; the paper states the reduction as "from roughly n² to np". YYᵀ is PSD by construction, so that constraint disappears. The cost is that the problem is nonconvex again. Setting p = d gives back the original QCQP, so lifting means: **solve the same problem, but give every variable a few extra columns of room to move in.** A 2D rotation becomes a 2 × p matrix with orthonormal rows instead of a 2 × 2 one. A saddle or local minimum that traps the solver at p = d often has a way out through the extra dimensions.

![Figure 3. Why the lifted problem is still a factor graph. Bottom left: a small factor graph. Left panel: the Burer–Monteiro problem as a constrained problem. The cost matrix (coloured squares) has the sparsity of the graph, and each constraint acts on one block Yᵢ only. Right panel: each block's constraints define its own small manifold, and the whole problem becomes unconstrained optimization on their product. Bottom right: the certify-or-lift loop. (From the paper.)](fig5.jpg)

Figure 3 is the structural argument. Follow one colour: the red factor between x₁ and x₃ in the small graph (bottom left) is the red square in the cost matrix (top left). The constraints (grey stack on the left) each touch one block Yᵢ, so on the right each block gets its own manifold (blue balls):

```
M_i(p) = { Yᵢ ∈ ℝ^(dᵢ×p) :  ⟨(A_ℓ)ᵢᵢ, YᵢYᵢᵀ⟩ = b_ℓ  for the constraints ℓ of variable i }
```

In words: the set of lifted values that variable i is allowed to take. The whole feasible set is the product M(p) = M_1(p) × … × M_K(p), and the problem becomes unconstrained on it (Eq. 11): `min over Y ∈ M(p) of ⟨Q, YYᵀ⟩`.

Because the lifted cost keeps the graph's sparsity, variables and factors stay in one-to-one correspondence with the original graph. So the lifted problem is again a factor graph, with "lifted" variable types and "lifted" factors, and GTSAM's native Riemannian LM optimizes it through tangent-space steps and retractions with no custom code. How each lifted factor is built is not in this paper; it points to the Certi-FGO paper. The LM settings are relative error 10⁻⁸, absolute error 10⁻⁸ and at most 100 iterations, identical for Certi-GNC and GNC-Local.

### Step 4: Certify or raise the rank

**In:** the local solution Y at rank p. **Out:** either "certified" plus a lower bound, or a better starting point at rank p + 1. **Why:** LM only knows that the gradient is zero; this step finds out whether anything better exists.

The certificate matrix (Eq. 6) is

```
S = Q + Σᵢ λᵢ · Aᵢ
```

λᵢ are the Lagrange multipliers, one per constraint: roughly, how hard constraint i has to push to keep the solution feasible. They come from a least-squares problem. Because every constraint touches one variable, that problem splits into K small independent systems, one per variable, so building S is cheap and follows the graph.

The test is the smallest eigenvalue of S.

- **S ⪰ 0:** Z = YYᵀ is a global optimum of the SDP, and its cost is the lower bound f_SDP. If this happens at p = d, Y is also the global optimum of the QCQP itself.
- **A negative eigenvalue:** its eigenvector is a direction of negative curvature, a way downhill that only exists in a higher rank. Add one column to Y (p → p + 1), step along that direction (the "saddle escape"), and run LM again from there.

That loop is the Riemannian Staircase (Algorithm 2 in the paper: lift, construct lifted factors, local optimization, verification, then return or escape). For clean problems the paper says "one or two staircase steps typically suffice". In practice the test is S + ηI ⪰ 0 with a small tolerance η, and the climb is capped at p_max = 30. The paper does not give the value of η; Remark 4 notes that a larger η gives looser, approximate certificates that can still yield near-optimal solutions.

The toy problem in *Worked example*, Part 1, runs this test by hand.

### Step 5: Update the weights

**In:** the state from step 4. **Out:** new weights. **Why:** this is where outliers actually get rejected.

With x fixed, each weight solves its own one-dimensional problem, `wᵢ = argmin over w ∈ [0, 1] of Φ_μ(w) + w·rᵢ²`, in closed form. The paper uses the TLS loss but does not print the formulas; it refers to the GNC paper of Yang et al. For reference, that paper gives the TLS weight update as:

```
wᵢ = 1                           if rᵢ² ≤ μ/(μ+1) · c²
wᵢ = (c / |rᵢ|)·√(μ(μ+1)) − μ    in between
wᵢ = 0                           if rᵢ² ≥ (μ+1)/μ · c²
```

c is the truncation threshold: the largest residual you would still accept from an inlier. A numeric example with c = 1:

| | Residual 0.5 (r² = 0.25) | Residual 1 (r² = 1) | Residual 2 (r² = 4) |
|---|---|---|---|
| μ = 1 (band 0.5 … 2) | w = 1 | w = √2 − 1 ≈ 0.41 | w = 0 |
| μ = 100 (band 0.99 … 1.01) | w = 1 | w ≈ 0.5 | w = 0 |

When μ is small the "undecided" band is wide and many edges get a fractional weight. As μ grows the band shrinks around c² and the weights become a hard yes or no. This is the red curve of Figure 8 seen from the weight side.

### Step 6: Tighten μ

**In:** the current μ. **Out:** a larger μ, and back to step 2. **Why:** jumping straight to the TLS loss would bring back all its local minima at once.

The surrogate loss ρ_μ is convex for small μ, and μ → ∞ recovers the truncated loss exactly. The paper does not state its μ schedule. The GNC paper it builds on (and whose GTSAM implementation it uses) multiplies μ by 1.4 per iteration; that this default is used here is our reading.

One detail matters for cost. Algorithm 1 in the paper has an inner loop (alternate variable and weight updates until convergence) inside the μ loop. In practice it is cut to **one variable update and one weight update per μ value**: because μ changes in small steps, the optimum of one stage is close to the next, and the previous solution is a good warm start. For Certi-GNC the paper adds that each inner solve reaches global optimality anyway, so there is nothing to refine.

### Step 7: Stop and round

| Setting | Value |
|---|---|
| GNC stops when | every wᵢ is within ε of 0 or 1, or the cost change is ≤ 10⁻⁶, or the iteration limit is reached |
| Inner solve stops when | cost change ≤ 10⁻⁵, or p_max = 30 or the iteration limit is hit, or S + ηI ⪰ 0 (staircase only) |
| LM (both methods) | relative error 10⁻⁸, absolute error 10⁻⁸, at most 100 iterations |
| Hardware | Laptop, Intel Core i7-11800H, 32 GB RAM, Ubuntu 22.04 |

Certi-GNC and GNC-Local share the outer stopping rules and the LM solver, so any difference in the results comes from the certified inner solve. The values of ε and the iteration limits are not given.

When the loop stops, the lifted solution Y (p columns per variable) is rounded back to a feasible X (d columns, real rotations). Algorithm 2 calls this ROUNDSOLUTION and does not describe it further. The output is the rounded estimate X̂ together with the lower bound f_SDP, so you can always compute the **relative suboptimality gap** (f_QCQP − f_SDP) / f_SDP, where f_QCQP is the cost of the rounded estimate. A gap of 0 means the estimate is provably the best one for that weighted problem; a gap of 1% means no solution can be more than 1% cheaper.

**One subtlety.** Earlier theory says the relaxation is exact when measurement noise is small. Outliers are the opposite of small noise, so exactness cannot be expected in the first GNC stages, when wrong edges still have weight near 1. The paper's hope is that once GNC has separated inliers from outliers, the remaining weighted problem looks like a clean one and exactness returns. Figure 5 below tests this.

## Worked example

**Part 1. What the certificate checks.** Toy numbers for illustration, not from the paper. Take the smallest possible "rotation" problem: a 2D heading written as a unit vector x = (x₁, x₂), with cost x₁² + 3·x₂² and the constraint x₁² + x₂² = 1. In matrix form Q = diag(1, 3) and A = I, b = 1. Up to sign, a local solver's gradient vanishes at two points. At such a point Qx + λx = 0, which gives the multiplier.

| Candidate | Cost | Multiplier λ | S = Q + λI | Verdict |
|---|---|---|---|---|
| x = (0, 1) | 3 | −3 | diag(−2, 0) | Negative eigenvalue −2, eigenvector (1, 0): not optimal, move toward (1, 0) |
| x = (1, 0) | 1 | −1 | diag(0, 2) | S ⪰ 0: certified |

Why does S ⪰ 0 prove anything? For every x on the unit circle the cost equals xᵀSx − λ. In the second row that is xᵀSx + 1, and xᵀSx cannot be negative when S ⪰ 0. So no feasible point costs less than 1, and the candidate reaches 1.

The relaxation of this toy is: minimize Z₁₁ + 3·Z₂₂ over PSD matrices with Z₁₁ + Z₂₂ = 1. Its optimum is Z = diag(1, 0) with value 1. That Z has rank one and equals xxᵀ for x = (1, 0), so here the relaxation is exact: f_SDP = f_QCQP = 1 and the gap is 0.

With thousands of poses the logic is the same: S turns "the gradient is zero here" into "nothing anywhere is better", and when that is false its eigenvector says where to go.

**Part 2. One real run from the paper.** Figure 5 follows a single Monte Carlo trial on the Intel pose graph. Take the curve with 20% wrong loop closures, starting from a random guess at rank 2. The values below are read from the plot.

![Figure 5. One trial on Intel with 0%, 10%, 20% and 30% outliers. Top: the rank at which the Riemannian Staircase stopped in each GNC iteration (higher means more work). Bottom: the relative gap between the rounded solution and the SDP lower bound, in percent, on a log axis. Follow the yellow 20% curve: the rank is high while GNC is still sorting edges, then both curves drop. (From the paper.)](fig6.jpg)

| GNC iteration | Staircase stopped at rank | Gap to the lower bound | Our reading |
|---|---|---|---|
| 1 | about 8 | about 1% | All weights are 1. Wrong edges make the relaxation loose. |
| 2–4 | 14 | about 1% | Outliers still count, so the staircase climbs high. |
| 5–6 | 4 | about 1% | Some weights have dropped. |
| 7–9 | 11, 14, 9 | about 1% | A second climb while the last doubtful edges are decided. |
| 10–13 | 2 | below 10⁻¹⁰ % | Weights have settled. The inner problem is a clean pose graph and the relaxation is exact. |

The 10% curve becomes exact at iteration 8 and the 30% curve at iteration 11. With no outliers GNC converges in the first iteration with a gap of 10⁻¹² (the dashed line in the top panel marks the rank at which that run ended, about 4). All runs with outliers end at GNC iteration 13. The paper gives the maximum rank in these trials as p = 15; the highest value we can read off the plot is 14. Either way it is well under the limit of 30.

Two things to take from this run. First, even in the "loose" phase the gap is about 1%, so each inner solve still comes with a meaningful bound: the estimate is within about 1% of the best possible cost for those weights. Second, the expensive iterations are exactly those where GNC has not yet decided which edges to drop. Rank is a proxy for work, so the outliers are what you pay for.

## Results

**Setup.** Two problems: pose graph optimization (PGO) on the Intel dataset, and landmark SLAM on the first 1,600 poses of the Trees dataset with the landmark observations of those poses. Loop closures (PGO) or pose–landmark edges (landmark SLAM) are corrupted at rates of 10%, 20% and 30% with randomly generated edges that imitate data-association failures. Odometry is left clean. Each setting is run 10 times with different outliers, on a laptop with an Intel Core i7-11800H and 32 GB of RAM.

**Baseline.** GNC-Local is the same GTSAM GNC with the same LM solver and no lifting, started either from a random guess or from a favourable, outlier-free odometry guess. Certi-GNC always starts from a random guess. **Metric.** RMSE of the absolute trajectory error (ATE): how far the estimated trajectory is from the ground truth, in translation (m) and rotation (rad).

The paper gives box plots only, so every number below is a median read from Figure 4 and is approximate. In a box plot the line inside the box is the median of the 10 trials, the box holds the middle half of them, the whiskers show the rest, and "+" marks single outlying trials.

![Figure 4, left column. Translation error (RMSE-ATE, m) against outlier rate (10, 20, 30%). Top: Intel PGO. Bottom: Trees landmark SLAM. Blue: Certi-GNC from a random start. Cyan: GNC-Local from an odometry start. Black: GNC-Local from a random start. In the bottom panel only blue stays near zero. (From the paper.)](fig3.jpg)

![Figure 4, middle column. Rotation error (RMSE-ATE, rad), same layout and colours. Top (Intel): blue and cyan sit at zero; black sits near 1.2 rad with single trials at about 3.1 rad. Bottom (Trees): blue stays close to zero, cyan climbs to about 1.2 rad at 30%, black reaches about 2.4 rad. (From the paper.)](fig7.jpg)

**Intel PGO, median error at 10 / 20 / 30% outliers**

| Method | Translation (m) | Rotation (rad) |
|---|---|---|
| GNC-Local, random init | ≈ 6.5 / 6.3 / 6.7 | ≈ 1.2 / 1.2 / 1.2 |
| GNC-Local, odometry init | ≈ 0 / 0 / 0 | ≈ 0 / 0 / 0 |
| **Certi-GNC, random init** | ≈ 0 / 0 / 0 | ≈ 0 / 0 / 0 |

**Trees landmark SLAM, median error at 10 / 20 / 30% outliers**

| Method | Translation (m) | Rotation (rad) |
|---|---|---|
| GNC-Local, random init | ≈ 35 / 40 / 41 | ≈ 1.4 / 1.5 / 2.4 |
| GNC-Local, odometry init | ≈ 12 / 25 / 29 | ≈ 0.4 / 1.1 / 1.2 |
| **Certi-GNC, random init** | **≈ 0.5 / 2 / 1.5** | **≈ 0.1 or less** |

**Median solution time**

| Method | Intel | Trees |
|---|---|---|
| GNC-Local, odometry init | ≈ 5–6 s | on the order of 10 s |
| GNC-Local, random init | ≈ 20 s | ≈ 10–20 s |
| **Certi-GNC, random init** | ≈ 200–350 s | ≈ 100–300 s |

![Figure 4, right column. Solution time in seconds on a log axis, same colours and layout. Certi-GNC (blue) sits one to two decades above both local variants, and its spread grows with the outlier rate. (From the paper.)](fig4.jpg)

How to read these numbers:

- **On the easy problem the certificate buys independence from the initial guess.** On Intel, Certi-GNC from a random start equals GNC-Local from a good odometry start. GNC-Local from the same random start returns a failed map (about 6–7 m, 1.2 rad). Even with the good start, a few GNC-Local trials at 30% outliers jump to about 1–2 m and 0.3–0.5 rad. The paper words this as GNC-Local showing "higher variability".
- **A rotation error of 1.2 rad is not a slightly worse map.** It is about 70°, and the single black "+" marks at about 3.1 rad are close to π, a trajectory turned the other way round. These are the folded maps of Figure 1.
- **On the harder problem it buys accuracy.** On Trees, a good odometry start is not enough for GNC-Local: its median error grows from about 12 m to about 29 m as outliers go from 10% to 30%. The paper's explanation is that landmark SLAM has more dimensions and more chances for a local method to fail.
- **Certi-GNC is not perfect.** On Trees at 20% and 30% its boxes reach roughly 7–10 m and the whiskers 13–15 m, and one trial at 10% sits near 12 m. A certified inner solve does not guarantee that GNC chose the right weights.
- **The cost is time**: minutes instead of seconds, with single trials at 30% far above the median (one Intel trial lies in the thousands of seconds). The paper attributes this to solving a global problem and to the overhead of certification, and judges it worth the reliability.
- **Scale of the comparison.** The baseline's "odometry init" is a best case: the odometry has no outliers at all. So the fair summary is "random-start Certi-GNC ≥ best-case local GNC", not "Certi-GNC beats a typical local run by 20 m".

## Limitations

- **Slow.** Hundreds of seconds for problems that local GNC solves in about ten. It suits map building after a drive, not a 10 Hz backend.
- **The certificate covers each inner WLS problem, not the robust problem.** GNC is still a heuristic for the weights. The paper claims "stagewise" certificates and better reliability, not a globally optimal M-estimate.
- **In the early stages the relaxation is not exact.** Figure 5 shows a gap of about 1% for most of the run, so the estimate there is not proven optimal for the original problem.
- **Random outliers, clean odometry.** Randomly generated edges disagree with each other, which makes them comparatively easy to isolate. Wrong loop closures from look-alike places agree with each other and are harder. That case is not tested, and odometry is never corrupted.
- **Small evaluation.** Two datasets (one reduced to 1,600 poses), 10 trials, box plots without a table. No comparison with other robust backends such as switchable constraints, DCS or PCM, and none with a hand-built certifiable solver inside GNC. The outlier rate stops at 30%.
- **The tightness study is one trial.** Figure 5 is a single Monte Carlo run on the easier dataset (Intel). Nothing equivalent is shown for Trees, where the method also has its worst trials.
- **Needs a QCQP.** PGO and landmark SLAM fit. Factors such as IMU preintegration or scan matching are not covered.
- **Missing settings.** η, ε, the truncation threshold c, the μ schedule and the iteration limits are not given, and there is no sensitivity study for η or p_max. The paper itself notes that the parameters "can be tuned" for different outlier patterns.
- **No runtime breakdown.** We do not learn how the minutes split between LM at high rank, eigenvalue checks and the number of GNC iterations.

## Questions you might have

**Q. If every inner solve is certified, is the final map the global optimum of the robust problem?**
No. The certificate is about one weighted least-squares problem with the weights held fixed. Which weights GNC ends up with is still decided by a heuristic continuation, and the paper only claims "stagewise" certificates. The Trees results show the consequence: a few Certi-GNC trials end with errors above 10 m even though their inner solves were certified.

**Q. Why not simply give GNC-Local a good initial guess?**
On Intel that is enough: the cyan and blue boxes are both at zero. On Trees it is not, and the odometry guess in the paper is a best case with no outliers in it. In a real garage the odometry may itself be poor (wheel slip, a long drive without loop closures), and then you do not know whether your guess was good enough. Certi-GNC removes the question by not needing a guess.

**Q. The GNC paper already used certifiable solvers such as SE-Sync inside GNC. What is new?**
Generality and effort. A hand-built certifiable solver exists only for specific problem classes, and each needed its own derivation of matrices, manifold and derivatives. Certi-FGO lifts the factors themselves, so the same GTSAM LM and the same GTSAM GNC run on the lifted graph. Landmark SLAM is the example here: it is solved with the same code path as PGO.

**Q. What does a "1% gap" in the early iterations actually tell me?**
The staircase still ends with S ⪰ 0 (up to η), so f_SDP is a valid lower bound on that weighted problem. A 1% gap then says the rounded estimate costs at most 1% more than any possible solution. It is not a proof of optimality, but it is far more than a local solver gives. This interpretation is our reading; the paper only reports the gap.

**Q. Where does the extra time go?**
The paper does not break it down. From Figure 5, our reading is: about 13 GNC iterations, and in several of them the staircase climbs to rank 10–14, where each rank needs its own LM solve and a smallest-eigenvalue computation on a large sparse matrix. The paper cites work on speeding up that eigenvalue step as the relevant overhead.

**Q. Can I use this with my own factors?**
Only if the weighted problem is a QCQP whose constraints act on one variable each, and the lifted variable sets are smooth manifolds (the paper's Remark 3 and the condition under Eq. 10). Relative-pose and pose–landmark factors qualify. For anything else you would need to write a lifted factor, which is the subject of the Certi-FGO paper, not this one.

**Q. What happens above 30% outliers, or when the outliers agree with each other?**
Not tested. The experiments stop at 30% and use randomly generated edges. The run in Figure 5 suggests that more outliers mean more high-rank iterations (the 30% curve becomes exact latest), so we would expect the cost to keep rising; that extrapolation is ours.

## Practical lens

**Where it fits a parking stack.** In the map backend, and most naturally offline. Picture the moment before the final parking maneuver. TargetTree-RRT\* plans a continuous-curvature path into the slot from the car's pose in the map. If one aliased loop closure has quietly folded the map, the planner will plan into a pillar without complaint. A certificate turns "probably fine" into a flag a planner can act on. If the last map optimization was certified with a tiny gap and the GNC weights are cleanly 0 or 1, trust the global map for the approach. If not, slow down, localize with local sensing only, or drop the doubtful loop closures.

**What would break on a real car.**

- **Runtime.** Minutes per solve rules out the online backend. The realistic use is certifying the garage map once after a mapping drive, or on keyframes in a background thread, and using it as the prior map for automated valet parking.
- **Front-end factors.** A front-end such as the weighted GICP registration of AVM SLAM (Sensors 2023) is not obviously a QCQP, so it would stay a local step. Only the pose graph built from its outputs can be certified.
- **Outlier structure.** Pillars and parking lines produce wrong loop closures that agree with each other. Nothing in the paper says how GNC, certified or not, behaves then.
- **Odometry.** The experiments assume outlier-free odometry, which a garage does not promise.

**What you could try in a week.** Export the pose graph of one garage run. Instead of random edges, inject 10–30% wrong loop closures between look-alike places (same pillar pattern, different aisle or floor). Run GNC-Local and Certi-GNC from the public code and compare ATE, runtime, the final gap and the final weights. Does structured aliasing fool Certi-GNC where random outliers do not, and do the gap or the weights reveal it?

**Paper opportunity.** "Certify the map, then plan." Use the final optimality gap and the GNC weights as a gate for the parking planner, and show on real garage data that the gate catches map failures that local GNC lets through. What the car should do when the gate closes is a planning question, and an open one.

## Key terms

- **M-estimator**: an estimator that minimizes a robust loss ρ(r) instead of r², so large residuals pull less.
- **Graduated non-convexity (GNC)**: start from a convex version of the robust loss and morph it into the real one, reweighting the measurements at every stage.
- **Outlier process Φ(w)**: the penalty for lowering a weight below 1 in the Black–Rangarajan form; it stops the solver from discarding every measurement.
- **QCQP**: a problem with a quadratic cost and quadratic equality constraints; pose-graph and landmark SLAM can be written this way.
- **Shor's relaxation**: replace XXᵀ by any positive semidefinite matrix Z; the resulting convex SDP gives a lower bound on the original problem.
- **Burer–Monteiro factorization**: write Z = YYᵀ with a thin Y so the SDP can be solved by fast local optimization.
- **Certificate matrix S**: built from the cost, the constraints and the Lagrange multipliers; S ⪰ 0 proves global optimality of the relaxed problem.
- **Riemannian Staircase**: solve at rank p, test S, and raise p by one until the certificate passes.
