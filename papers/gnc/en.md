> **TL;DR** Graduated non-convexity (GNC) turns any solver that can solve a weighted least-squares problem globally into a robust solver that needs no initial guess. It starts from a convex version of a robust cost, bends it step by step back into the real non-convex cost, and re-weights every measurement in closed form along the way. It survives 70–80% outliers in registration, pose graph optimization and object pose estimation, and at 80% outliers it registers point clouds about 10× faster than RANSAC (22 ms vs 218 ms).

> **Why it is a classic:** It made "robustify anything" a short wrapper around an existing solver, and GNC with the truncated least squares cost became a standard building block of robust SLAM back-ends and certifiable perception pipelines.

| At a glance | |
|---|---|
| **Task** | Estimate a transformation, an object pose or a whole trajectory when most of the measurements may be wrong, without an initial guess |
| **Input → output** | Measurements with outliers + a global solver for the outlier-free (weighted least-squares) problem + one inlier threshold c̄ → the estimate x and one weight in [0, 1] per measurement |
| **Core idea** | Rewrite the robust cost as weighted least squares plus a penalty on the weights, start from a convex surrogate, and alternate "solve globally with fixed weights" and "update weights in closed form" while slowly restoring the non-convex cost |
| **Tested on** | Point cloud registration (Bunny), mesh registration (PASCAL+ car-2), pose graph optimization (INTEL, CSAIL), shape alignment (FG3DCar, 600 images), all with synthetic outliers |
| **Headline result** | Robust to 70–80% outliers on all four problems; at 80% outliers 22 ms against 218 ms for RANSAC in point cloud registration |
| **Code** | Not stated in the paper |

## Why this paper

Every SLAM system eventually meets a wrong measurement. A loop closure joins two parking pillars that only look the same. A scan-matching correspondence lands on a car that has since driven away. One such **outlier** can drag a least-squares solution far from the truth, because least squares believes every measurement.

The classic defences each have a catch. RANSAC guesses from tiny random subsets, and its runtime explodes as the share of outliers grows. Robust cost functions are fast, but they are non-convex, so the solver needs a good initial guess, and with a bad one it converges to a wrong answer without warning.

GNC showed how to get the robustness without the initial guess, for almost every estimation problem in spatial perception, using solvers that already existed. If you read one paper on outlier rejection before touching a SLAM back-end, this is a good one. The whole algorithm fits in ten lines, and after this post you should be able to write those ten lines yourself.

## Before you read

- **Least squares and residuals.** An estimation problem looks for the unknown x (a pose, a trajectory) that best explains measurements yᵢ. The **residual** r(yᵢ, x) is the mismatch between what x predicts and what was measured. Least squares minimizes the sum of squared residuals, Σ r².
- **Outlier and robust cost.** An outlier is a measurement that does not fit the model at all, usually because of wrong data association (the measurement was matched to the wrong thing). A **robust cost** ρ(r) replaces r² so that large residuals count less. Two are used here. **Truncated least squares (TLS)** equals r² up to a threshold c̄ and stays at c̄² beyond it. **Geman-McClure (GM)**, ρ(r) = c̄²r² / (c̄² + r²), does the same smoothly. Both flatten out, and a cost that flattens out cannot be convex.
- **Convex and non-convex.** A convex cost has one valley, so any downhill method ends at the global minimum from any start. A non-convex cost has several valleys, and a downhill method ends in the one nearest to its start. "Needs an initial guess" and "non-convex" are two descriptions of the same problem.
- **Minimal and non-minimal solvers.** A minimal solver computes x from the smallest possible number of measurements (3 point pairs for a 3D rigid transform). A **non-minimal solver** uses all of them and returns the global least-squares optimum, either in closed form (Horn's method for point clouds) or through a convex relaxation with an optimality certificate (SE-Sync for pose graphs).
- **RANSAC.** Pick a minimal subset at random, solve, count how many measurements agree, repeat, keep the best. The number of tries needed to draw an all-inlier subset grows very fast with the outlier rate.
- **Local versus global.** A local method (Gauss–Newton with a robust kernel) refines an initial guess and ends in the nearest valley of the cost. In this paper "global" means no initial guess is required.

## The problem

Around 2019 the field had two good tools that could not be used together. Non-minimal solvers gave certifiably optimal answers, but only for least squares, so one outlier ruined them. Robust costs handled outliers, but made the problem non-convex, so the non-minimal solvers no longer applied.

| Approach | How it works | Where it fails |
|---|---|---|
| Non-minimal solver alone | Global least squares over all measurements | Not robust; usable only after outliers are removed |
| Non-minimal solver with a convex robust cost (Huber, ℓ1) | Stays convex, so the global solver still applies | Convex losses have a low breakdown point and are still sensitive to gross outliers |
| RANSAC | Random minimal subsets, keep the best consensus | Runtime grows exponentially with the outlier rate; needs a minimal solver; no optimality guarantee |
| Local robust methods (robust kernels, DCS, switchable constraints) | Iterative refinement of a robust cost | Need an initial guess; brittle when the guess is poor |
| Specialized global robust solvers (TEASER, SDP relaxations with robust costs) | Solve one specific robust problem globally | Do not extend to other problems; large SDPs do not scale |

GNC itself was not new. It had been used in early vision (stereo, image restoration, optical flow) since the 1980s, and Fast Global Registration had used it for point clouds. The paper's observation is why it had not spread: it needs a global solver for the weighted problem, and most of the non-minimal solvers for spatial perception had appeared only in the five years before the paper.

## Key idea

Combine two ideas from 1990s computer vision with one recent fact.

1. **Black–Rangarajan duality.** Minimizing a robust cost Σ ρ(rᵢ) is equivalent to minimizing Σ [wᵢ·rᵢ² + Φ(wᵢ)] over x and one weight wᵢ ∈ [0, 1] per measurement. The penalty Φ, called the **outlier process**, makes it costly to switch a measurement off. An outlier ends with wᵢ near 0, an inlier with wᵢ near 1.
2. **Graduated non-convexity.** Replace ρ by a family of surrogates ρ_μ. At one end of μ the surrogate is convex, so it has a single valley. At the other end it is the true robust cost. Solve the convex one first, then change μ a little at a time, each time starting from the previous solution.
3. **The new fact.** With the weights fixed, what remains is a weighted least-squares problem, which is exactly what a non-minimal solver solves globally. So no step of the loop needs an initial guess.

**An analogy.** Think of focusing a camera on a mountain range. Completely out of focus, the landscape is one broad dip, and anyone can find its bottom. Sharpen the image slightly: the dip splits into a few valleys, but you are already standing in the deepest region. Keep sharpening and keep stepping downhill, and you follow the main valley all the way to the sharp picture, instead of being dropped at random into a landscape full of holes.

| | Robust kernel in a local solver | GNC (this paper) |
|---|---|---|
| Starts from | An initial guess | All weights 1, a convex surrogate |
| Inner step | Gauss–Newton step | Global weighted least squares |
| Robust cost appears | At full strength from the start | Gradually, controlled by μ |
| Weights | Implicit in the kernel | Explicit, updated in closed form |
| Guarantee | Local minimum near the guess | None in theory; robust to 70–80% outliers in the experiments |

## How it works

```flow
1. Rewrite the cost with weights | Black–Rangarajan duality turns Σ ρ(r) into Σ [w·r² + Φ(w)] with one weight per measurement.
2. Build the surrogate family | Replace ρ by ρ_μ, which is convex at one end of μ and the true robust cost at the other.
3. First solve and first μ | Set all weights to 1, solve plain least squares globally, record the largest squared residual r²_max and pick μ from it.
4. Weight update | With x fixed, compute every wᵢ from its residual in closed form.
5. Variable update | With the weights fixed, solve the weighted least-squares problem with the non-minimal solver.
6. Add non-convexity and stop | Change μ by a factor of 1.4 and go back to step 4. GM stops when μ falls below 1, TLS when the weighted residual sum stops changing.
```

### Step 1: Rewrite the cost with weights

**In:** the robust problem `min over x of Σᵢ ρ(r(yᵢ, x))` (Eq. 2). **Out:** an equivalent problem with explicit weights. **Why:** the robust cost hides the non-convexity inside ρ; the rewritten form isolates a part (fixed weights) that existing solvers can handle.

The Black–Rangarajan duality (Lemma 1) says that the problem above has the same solution as

```
min over x and wᵢ ∈ [0, 1] of   Σᵢ [ wᵢ · r²(yᵢ, x)  +  Φ(wᵢ) ]        (Eq. 3)
```

wᵢ is a weight for measurement i and Φ is the outlier process. It holds when ρ meets three conditions (with φ(z) = ρ(√z): φ′ → 1 at zero, φ′ → 0 at infinity, φ″ < 0), which the paper says all common robust costs do. Black and Rangarajan also give a recipe for computing Φ from ρ.

What Φ does is easiest to see for TLS, where (with the surrogate parameter μ, see Step 2)

```
Φ(w) = μ·(1 − w) / (μ + w) · c̄²
```

At w = 1 the penalty is 0, and the measurement costs its full r². At w = 0 the penalty is c̄², and the measurement's residual no longer matters. So each measurement has a choice: pay r² and take part, or pay the flat fee c̄² and be ignored. A measurement with r² far above c̄² is better off paying the fee. That is the truncated cost min(r², c̄²), now written as a decision. For GM the penalty is Φ(w) = μc̄²·(√w − 1)², again 0 at w = 1 and largest at w = 0.

The paper points out that SLAM methods such as switchable constraints and DCS already used this weighted form, but with penalty terms designed by hand and without the link to robust estimation.

### Step 2: Build the surrogate family

**In:** the robust cost ρ. **Out:** a family ρ_μ with a control parameter μ. **Why:** the rewritten problem is still non-convex; starting from a convex version gives the loop a safe first step.

![Figure 1. The surrogate costs ρ_μ(r). (a) Geman-McClure: the top curve is nearly a parabola (large μ). As μ decreases the curves flatten into the robust shape. (b) Truncated least squares: for small μ the cost is a wide, nearly convex bowl. As μ increases it sharpens into a parabola with a flat top. (From the paper.)](fig1.jpg)

In Figure 1, follow the arrow in each panel: it shows the order in which GNC visits the curves.

**Geman-McClure (Eq. 4).**

```
ρ(r) = c̄²·r² / (c̄² + r²)        ρ_μ(r) = μ·c̄²·r² / (μ·c̄² + r²)
```

c̄ sets the shape: the cost levels off at c̄². In the surrogate, μ multiplies c̄², so a large μ pushes the levelling-off far away. For μ → ∞ the surrogate is just r² (convex), and at μ = 1 it is the true GM cost. So GNC-GM runs μ **downwards**.

**Truncated least squares (Eq. 5 and 6).**

```
ρ(r)   = r²  if r² ≤ c̄²,   c̄²  otherwise

ρ_μ(r) = r²                                  if r² ≤ μ/(μ+1)·c̄²
       = 2·c̄·|r|·√(μ(μ+1)) − μ·(c̄² + r²)     in between (the "bridge")
       = c̄²                                  if r² ≥ (μ+1)/μ·c̄²
```

The surrogate has three pieces: the parabola for small residuals, the constant for large ones, and a smooth bridge in between. A numeric check with c̄ = 1 and μ = 1: the bridge spans r² from 0.5 to 2. At r = 1 the surrogate is 2·√2 − 2 ≈ 0.83, a little below the true TLS value of 1, and at the two ends of the bridge it meets the parabola (0.5) and the constant (1) exactly.

For μ near 0 the bridge covers almost every residual and its curvature is −2μ, close to zero, so the cost is nearly convex. For large μ the bridge shrinks to the single point r² = c̄², which is the hard truncation. So GNC-TLS runs μ **upwards**.

### Step 3: First solve and first μ

**In:** the measurements. **Out:** a first estimate x⁽⁰⁾ and the starting value of μ.

All weights start at 1, so the first variable update is the plain least-squares problem, solved globally by the non-minimal solver. With outliers this first estimate is poor. That is fine: its only job is to show how large the residuals are. Let r²_max be the largest squared residual after this solve. The paper then sets (Remark 5):

| | GNC-GM | GNC-TLS |
|---|---|---|
| First μ | 2·r²_max / c̄² | c̄² / (2·r²_max − c̄²) |

Why these values? Plugging them into the formulas of Step 4 shows what they achieve (this check is ours; the paper only gives the values). For TLS the upper end of the bridge, (μ+1)/μ·c̄², becomes exactly 2·r²_max. Every residual seen so far lies below it, so **no measurement starts with weight 0**. For GM the worst measurement gets weight (2/3)² ≈ 0.44 and all others more. In both cases the loop starts close to ordinary least squares and nobody is thrown out before the estimate has had a chance to improve.

### Step 4: Weight update

**In:** the current x and μ. **Out:** new weights. **Why:** this is the step that rejects outliers.

With x fixed, the residuals r̂ᵢ are constants and each weight solves its own one-dimensional problem, `min over w ∈ [0, 1] of w·r̂ᵢ² + Φ(w)`. The answers are closed-form (Propositions 3 and 4).

| Cost | Weight for a measurement with squared residual r̂² |
|---|---|
| GNC-GM | w = ( μc̄² / (r̂² + μc̄²) )² |
| GNC-TLS, r̂² below μ/(μ+1)·c̄² | w = 1 |
| GNC-TLS, r̂² above (μ+1)/μ·c̄² | w = 0 |
| GNC-TLS, in between | w = (c̄ / r̂)·√(μ(μ+1)) − μ |

Where the TLS rule comes from (supplementary material): the derivative of `w·r̂² + Φ(w)` with respect to w is `r̂² − μ(μ+1)/(μ+w)²·c̄²`. If this is already positive at w = 0, raising the weight only raises the cost, so w = 0. That happens exactly when r̂² ≥ (μ+1)/μ·c̄². If it is still negative at w = 1, the weight wants to be as large as allowed, so w = 1. In between, setting the derivative to zero gives the middle formula.

Numbers, with c̄ = 1:

| | Residual 0.5 | Residual 1 | Residual 3 |
|---|---|---|---|
| GNC-GM, μ = 100 | 0.995 | 0.98 | 0.84 |
| GNC-GM, μ = 1 | 0.64 | 0.25 | 0.01 |
| GNC-TLS, μ = 0.01 | 0.19 | 0.09 | 0.02 |
| GNC-TLS, μ = 1 | 1 | 0.41 | 0 |
| GNC-TLS, μ = 100 | 1 | 0.50 | 0 |

Read the rows in the order GNC visits them. GM starts with every weight near 1 and ends with a smooth fall-off. TLS starts with every weight small but non-zero (only the ratios matter to the solver) and ends with a hard decision: 1 for inliers, 0 for outliers, and a fractional weight only for a residual sitting exactly on the threshold.

### Step 5: Variable update

**In:** the weights. **Out:** a new estimate x. **Why:** with weights fixed this is the outlier-free problem again, so a global solver exists.

```
x = argmin over x of   Σᵢ wᵢ · r²(yᵢ, x)        (Eq. 9)
```

The penalty Φ does not depend on x and drops out. The paper uses a different non-minimal solver for each application.

| Problem | Residual | Inner global solver |
|---|---|---|
| Point cloud registration | Distance between a moved point and its matched point | Horn's closed-form method |
| Mesh registration | Distance between a moved point and its matched point, line or plane | The certifiably optimal SDP relaxation of Briales and Gonzalez-Jimenez |
| Pose graph optimization | Mismatch between the relative pose of two nodes and the measured one | SE-Sync |
| Shape alignment | Distance in the image between a 2D feature and the projected 3D model point | A new sum-of-squares relaxation proposed in this paper |

**The extra solver.** GNC needs a non-minimal solver, and none existed for shape alignment: estimating scale s, rotation R and 2D translation t of a 3D model from 2D image features under weak perspective projection (the model is rotated, its depth is dropped, and the result is scaled and shifted). The weighted problem is (Eq. 15)

```
min over s > 0, R, t of   Σᵢ wᵢ · ‖ zᵢ − s·Π·R·Bᵢ − t ‖²
```

zᵢ are the 2D features, Bᵢ the 3D model points, and Π keeps the first two coordinates. The authors solve it in three moves. First, the best t for any (s, R) has a closed form (weighted centroid of the features minus the projected weighted centroid of the model), so t is eliminated. Second, they write the rotation with a unit quaternion q and define v = √s·q. The scale is now the length of v, the unit-norm constraint disappears, and the cost becomes a degree-4 polynomial f(v) in 4 unconstrained variables (Eq. 16). Third, they relax it with sum-of-squares (SOS) programming: find the largest number γ such that f(v) − γ can be written as a sum of squared polynomials (Eq. 17). A sum of squares is never negative, so γ is a lower bound on f, and the search for γ is a small SDP. They report that the relaxation was always exact in practice and takes about 80 ms per solve on a desktop computer (Matlab, GloptiPoly 3). Afterwards s = ‖v‖² and R is the rotation of v/‖v‖.

### Step 6: Add non-convexity and stop

| | GNC-GM | GNC-TLS |
|---|---|---|
| Update | μ ← μ / 1.4 | μ ← 1.4·μ |
| Stop | μ < 1 | Σ wᵢ·r̂ᵢ² converges |

Each value of μ gets a single variable update and a single weight update. The one parameter the user must supply is c̄, set to the largest error expected from an inlier.

This schedule explains a result that shows up in every experiment: the number of GNC iterations hardly depends on the outlier rate. For GM, going from 2·r²_max/c̄² down to 1 in factors of 1.4 takes log(2·r²_max/c̄²) / log(1.4) steps. If the worst first residual is 10 times c̄, that is log(200)/log(1.4) ≈ 16 steps (our arithmetic). The count depends on how large the worst residual is compared with c̄, not on how many measurements are wrong.

The whole algorithm, in the paper's order:

```
w ← 1 for all i
x ← global_solve(w)                  # plain least squares
μ ← first μ from r²_max
repeat:
    w ← weight_update(residuals(x), μ)
    x ← global_solve(w)              # weighted least squares
    μ ← 1.4·μ   (TLS)   or   μ / 1.4   (GM)
until stop
```

It contains no random sampling, so the same input always gives the same output. The paper lists "deterministic" as one of its advantages over RANSAC.

## Worked example

**Part 1. GNC-TLS on five numbers.** Toy numbers for illustration, not from the paper. Five range readings to a wall: 2.0, 2.1, 1.9, 2.0 and 9.0 m. We expect inliers to be within c̄ = 0.5 m. The "global solver" here is the weighted mean. The formulas and the factor 1.4 are the paper's.

| Round | μ | Weights of the four good readings | Weight of 9.0 | Estimate |
|---|---|---|---|---|
| 0 | – | 1, 1, 1, 1 | 1 | 3.40 m |
| 1 | 0.0040 | 0.019, 0.020, 0.017, 0.019 | 0.0017 | 2.16 m |
| 2 | 0.0056 | 0.23, 0.66, 0.14, 0.23 | 0 | 2.04 m |
| 3 | 0.0078 | 1, 0.75, 0.31, 1 | 0 | 2.01 m |
| 8 | 0.042 | 1, 1, 1, 1 | 0 | 2.00 m |

Three things to notice. In round 0 the plain mean is 3.40 m, so r²_max = 5.6² and the first μ is 0.25 / (2·31.36 − 0.25) = 0.004. In round 1 every weight is tiny, but only the ratios matter for a weighted mean: the bad reading is trusted about 11 times less than the good ones, and that alone moves the estimate from 3.40 to 2.16 m. From round 2 the bad reading is above the upper edge of the bridge, so its weight is exactly 0, and the remaining rounds only settle which readings are full inliers. Nobody had to guess that the wall is near 2 m.

How round 1 is computed, for the reading 2.0 m: its residual against 3.40 m is 1.4, so w = (0.5 / 1.4)·√(0.004·1.004) − 0.004 = 0.357·0.0634 − 0.004 ≈ 0.019. For the reading 9.0 m the residual is 5.6, so w = (0.5 / 5.6)·0.0634 − 0.004 ≈ 0.0017.

**Part 2. A real case from the paper: registering a point cloud to a car mesh.** A point cloud is sampled from the "car-2" mesh model, moved by a random rotation and translation, and corrupted with Gaussian noise (σ = 0.05). There are 200 putative correspondences: 40 point-to-point, 80 point-to-line and 80 point-to-plane. In this test 70% of them are wrong, so only about 60 are correct.

![Figure 3(d)–(f). Mesh registration with 70% outliers. (d) The point cloud (dark blue) and the mesh (cyan) with the putative correspondences: green lines are inliers, red lines are outliers. (e) GNC-TLS aligns the cloud with the mesh. (f) RANSAC returns a wrong pose, with the cloud tilted against the mesh. (From the paper.)](fig2.jpg)

| Step | What happens |
|---|---|
| Input | 200 correspondences, of which about 140 are wrong (red lines in panel d) |
| First solve | All weights 1. The SDP solver returns the pose that best fits all 200, which is a wrong pose, but it reveals r²_max |
| GNC rounds | Correspondences with huge residuals lose weight first. Each new pose is cleaner, so the next residuals separate better |
| Output | Weights are 0 or 1 and the pose aligns the cloud with the mesh (panel e) |
| RANSAC on the same input | Needs 12 correct correspondences in one draw for its minimal solver. With 70% outliers that almost never happens within 10,000 tries, and the result is wrong (panel f) |

The paper shows only the input (d) and the two outputs (e, f). The rows in between describe what the algorithm does by construction, and the RANSAC reasoning is ours. The reported outcome is that RANSAC breaks at 50% outliers on this problem, while GNC holds up to 80%.

The RANSAC row can be made exact with the standard formula (our arithmetic, not in the paper). The chance that 12 random correspondences are all correct at 70% outliers is 0.3¹² ≈ 5·10⁻⁷, so about 9 million draws are needed for 99% confidence, against a cap of 10,000. At 50% outliers the chance is 0.5¹² ≈ 2.4·10⁻⁴ and about 19,000 draws are needed, already above the cap. That matches the outlier rate at which the paper sees RANSAC break.

## Results

**Setup.** Four problems, all with synthetic outliers. Metrics are rotation and translation error for registration and shape alignment, and average trajectory error (how far the estimated poses are from the true ones, on average) for pose graphs. Baselines are RANSAC, ADAPT (an adaptive trimming method that also uses non-minimal solvers), TEASER (a specialized global solver for point clouds), Zhou's convex relaxation for shape alignment, and for pose graphs g2o (not robust), DCS (dynamic covariance scaling) and PCM (pairwise consistent measurement set maximization).

| Problem | Data and outliers | Baseline settings |
|---|---|---|
| Point cloud registration | Bunny scaled into a unit cube, 100 correspondences, inlier noise σ = 0.01, outliers replaced by random points, 20 runs, 60–95% outliers | RANSAC: 3-point Horn solver, at most 1,000 iterations, 99% confidence, then refinement on the consensus set |
| Mesh registration | PASCAL+ "car-2", 200 correspondences, noise σ = 0.05, 20 runs, 10–90% | RANSAC: 12-point solver, at most 10,000 iterations, 99% confidence |
| Pose graph optimization | INTEL and CSAIL; odometry kept, random loop closures added between random pose pairs, 10 runs, 10–90% | DCS with Φ ∈ {1, 10, 100} and PCM with thresholds {5%, 10%, 15%}; only the best setting is plotted (DCS 100, PCM 5%) |
| Shape alignment | FG3DCar, all 600 images, ground-truth 3D model and 2D landmarks, random wrong matches, 10–80% | RANSAC: 4-point solver (the paper's SOS solver), at most 100 iterations, 99% confidence |

**Where each method breaks (stated in the paper)**

| Problem | GNC holds up to | Baselines |
|---|---|---|
| Point cloud registration | Below 90% (RANSAC, GNC and ADAPT all break at 90%) | TEASER is more robust but needs over 5 min on large problems and does not extend to other registration problems |
| Mesh registration | 80% | RANSAC breaks at 50% |
| Pose graph optimization | Unaffected up to 40%, acceptable up to 70–80%; GNC-TLS robust to 90% on CSAIL | g2o is poor everywhere; DCS and PCM errors grow steadily |
| Shape alignment | 70% | RANSAC breaks at 60%; Zhou's convex relaxation degrades quickly |

**Point cloud registration.** Figure 2(a) shows what "breaks at 90%" means. In box plots like this one, the line inside a box is the median over the runs, the box holds the middle half, and "+" marks single outlying runs.

![Figure 2(a). Point cloud registration on Bunny: rotation error in degrees (log axis) against outlier rate. Up to 80% all five methods have medians below 1°. At 90% the boxes of RANSAC (red), GNC-GM (cyan), GNC-TLS (magenta) and ADAPT (blue) stretch up to 100°, meaning many runs fail. TEASER (green) stays between 1° and 2° even at 95%. (From the paper.)](fig7.jpg)

![Figure 2(c). Point cloud registration: number of iterations (log axis) against outlier rate. RANSAC (red) climbs from about 100 iterations at 60% to its cap of 1,000 from 90%. GNC-GM (cyan) and GNC-TLS (magenta) stay at a few tens of iterations at every outlier rate. (From the paper.)](fig4.jpg)

**Speed in point cloud registration at 80% outliers**

| Method | Average runtime |
|---|---|
| RANSAC | 218 ms |
| GNC-GM | 22 ms |
| GNC-TLS | 23 ms |

**Mesh registration.** Figure 3(a) is the quantitative side of the worked example above.

![Figure 3(a). Mesh registration on car-2: rotation error in degrees (log axis). RANSAC (red) is a little worse from the start, climbs from 50% and reaches roughly 10–20° at 70–80%. GNC-TLS (magenta), GNC-GM (cyan) and ADAPT (blue) stay well below 1° up to 80% and spread out only at 90%. (From the paper.)](fig8.jpg)

**Pose graph optimization.** The values in this table are medians read off Figure 4(a) and are approximate.

| Method | INTEL at 10% / 50% / 80% (m) | INTEL at 90% (m) |
|---|---|---|
| g2o | ≈ 1.4 / 5.3 / 7.7 | ≈ 8 |
| PCM (5%) | ≈ 0.8 / 2.5 / 6 | ≈ 6.5 |
| DCS (100) | ≈ 0.7 / 2.2 / 2.7 | ≈ 3.4 |
| ADAPT | ≈ 0.2 / 0.7 / 2.2 | ≈ 3.4 |
| GNC-GM | ≈ 0.2 / 0.5 / 1.8 | ≈ 2.5 |
| **GNC-TLS** | **≈ 0.2 / 0.3 / 0.6** | **≈ 1.2** |

![Figure 4(a). Pose graph optimization on INTEL: average trajectory error against the rate of wrong loop closures. g2o (black) and PCM (red) grow to several metres. GNC-TLS (magenta) stays near the bottom of the plot across the whole range. (From the paper.)](fig3.jpg)

![Figure 4(b). The same on CSAIL. g2o (black) is at several metres from the start and at roughly 8–12 m from 50%. GNC-TLS (magenta) stays within about 2 m up to 90%, while GNC-GM (cyan) and ADAPT (blue) show tall boxes from 70%. (From the paper.)](fig9.jpg)

![Figure 4(c). Solution time on CSAIL, log axis. g2o (black) and DCS (yellow) take a fraction of a second and PCM (red) about one second. GNC-TLS (magenta) takes a few tens of seconds, GNC-GM (cyan) up to about a hundred, and ADAPT (blue) several hundred at high outlier rates. (From the paper.)](fig5.jpg)

**Shape alignment.**

![Figure 5(a). Shape alignment on FG3DCar: rotation error in degrees (log axis). Zhou's method (black) rises steadily with the outlier rate. RANSAC (red) grows a taller box from 60% and a very tall one at 80%. GNC-GM (cyan), GNC-TLS (magenta) and ADAPT (blue) keep the same low median up to 70%; at 80% GNC-TLS also spreads upward. The many "+" marks come from the 600 images. (From the paper.)](fig10.jpg)

![Figure 5(d)–(f). Shape alignment with 70% outliers. The yellow skeleton is the 3D car model projected with the estimated pose. (d) GNC-GM places it on the car. (e) RANSAC is shifted and distorted. (f) Zhou's method collapses the model into a small blob. (From the paper.)](fig6.jpg)

How to read these numbers:

- **The iteration count is the main argument against RANSAC.** RANSAC's iterations grow very fast with the outlier rate, ADAPT's grow linearly, and GNC's stay almost constant, because the μ schedule does not depend on how many outliers there are (Step 6).
- **"Breaks" is about the spread, not the median.** In Figure 2(a) at 90% the medians of GNC and RANSAC are still a few degrees, but the boxes reach 100°. A method that fails in a quarter of the runs is broken for robotics purposes.
- **GNC is not the most robust method on every problem.** In point cloud registration TEASER still works at 90% and above, where GNC breaks. GNC's selling point is generality and speed.
- **For pose graphs GNC-TLS is the best of the tested methods in accuracy.** The paper says it "dominates the others" on both datasets. On INTEL, GNC-GM and ADAPT are close to it up to about 40% and fall behind after that.
- **That accuracy is paid for in time.** Reading Figure 4(c), GNC-TLS needs roughly 15–30 s on CSAIL against well under a second for g2o and DCS, since every round calls SE-Sync. It is still faster than GNC-GM and ADAPT at high outlier rates. All methods in this timing are implemented in C++.
- **DCS and PCM were given their best parameters.** The paper notes both are "fairly sensitive" to parameter choice and plots only the best setting, so the gap to GNC is not caused by poor tuning.
- **For point cloud registration GNC-GM is essentially Fast Global Registration**, as the authors note. The contribution is that the same recipe now works wherever a non-minimal solver exists.

## Limitations

- **No guarantee.** The authors say plainly that the global optimality of GNC cannot be guaranteed. Conditions under which it converges to the global optimum are left as future work.
- **"No initial guess" depends on the inner solver.** The claim holds because each weighted problem is solved globally. With Gauss–Newton inside, as in most SLAM back-ends, GNC widens the basin of convergence but does not remove the need for a guess. This is our reading; the paper only tests global inner solvers.
- **Random outliers only.** Wrong correspondences and wrong loop closures are drawn at random, so they disagree with each other. Perceptual aliasing produces groups of wrong measurements that agree, which is a harder case and is not tested.
- **c̄ must be known.** The threshold is set to the largest expected inlier error. There is no experiment on a wrong c̄, and none on the factor 1.4.
- **Small or idealized inputs.** Registration uses 100 or 200 correspondences. Shape alignment uses ground-truth 2D landmarks with synthetic wrong matches, not a real detector.
- **Odometry is kept clean** in the pose graph tests.
- **Cost of the inner solver.** Each round is a full global solve. That is cheap with Horn's method and expensive with SE-Sync or an SDP.
- **Runtime is reported unevenly.** There is one runtime number for point clouds (80% outliers) and one timing plot for CSAIL. Mesh registration and shape alignment report iterations only.
- **TLS versus GM is not analysed.** GNC-TLS wins on pose graphs, the two are close elsewhere, and the paper gives no rule for choosing.

## Questions you might have

**Q. How is this different from the robust kernel I already use in g2o or Ceres?**
A robust kernel applies the full non-convex cost from the first iteration and takes Gauss–Newton steps from your initial guess, so it ends in the valley nearest to that guess. GNC starts from a convex version of the cost, restores the non-convexity gradually, and (in this paper) solves every weighted problem globally. The weights are the same kind of object in both; what differs is the order in which the difficulty is introduced and the solver in the inner step.

**Q. Why does RANSAC slow down with more outliers while GNC does not?**
RANSAC must draw a subset with no outlier in it. With a 3-point solver and 80% outliers, the chance per draw is 0.2³ = 0.008, so about 570 draws are needed for 99% confidence, and at 90% about 4,600 (our arithmetic with the standard formula; the paper caps RANSAC at 1,000). GNC never samples: it runs a fixed schedule of μ values whose length depends on the size of the worst residual, not on the outlier count. That is the flat line in Figure 2(c).

**Q. TLS or GM, which should I use?**
The paper does not give a rule. In its experiments the two are close in registration and shape alignment, and GNC-TLS is clearly better and faster on pose graphs. TLS also ends with weights that are exactly 0 or 1, so you get an explicit inlier set, and c̄ has a direct meaning as "the largest inlier error". Our reading is that this is why TLS became the usual choice in SLAM back-ends.

**Q. How do I choose c̄?**
The paper says to set it to the maximum error expected for inliers and refers to an earlier paper by the same group for the details. The usual practice (not from this paper) is to derive it from the measurement noise: if residuals are normalized by their standard deviation, c̄ is a few sigma. Too small and good measurements are rejected; too large and mild outliers are kept. The paper has no experiment on this sensitivity.

**Q. What happens if my inner solver is only local, such as Gauss–Newton?**
The loop still runs, and the gradual schedule still helps because early stages are nearly convex. But the paper's "no initial guess" claim rests on solving each weighted problem globally, and that property is lost. This case is not tested in the paper; the statement is our reading.

**Q. Can GNC fail without telling me?**
Yes. There is no certificate that the final weights are right. At 90% outliers on Bunny many GNC runs return a rotation error near 100° and the algorithm reports nothing unusual. If you need a warning, you have to add one, for example a check on how many measurements ended as inliers, or a consistency check on the accepted set.

**Q. What would I need to run this myself?**
A solver for your weighted least-squares problem, the residuals it produces, a value for c̄, and the ten lines in Step 6. The paper does not mention released code. For pose graphs and factor graphs you do not have to write it: GTSAM includes a GNC optimizer.

## Practical lens

**Where it fits a parking stack.** Two places. In the back-end, GNC-TLS is the default way to make loop closures safe, and GTSAM ships it as a ready optimizer. In the front-end, an AVM SLAM method (Sensors 2023) already solves a weighted GICP registration, which has the same shape as GNC's variable update. What GNC adds is a principled weight update: correspondences on distorted far-field pixels or on cars that have moved would be driven to zero weight by their residuals, without a hand-tuned rejection rule.

**What would break on a real car.**

- **Consistent outliers.** A garage is repeated pillars and parking lines. Wrong loop closures between look-alike aisles agree with each other, and a group of consistent wrong edges can win the vote and be kept as inliers.
- **Typical inner solvers are local.** GICP and a Gauss–Newton back-end are not global solvers, so the "no initial guess" property is lost. The guess would still come from odometry, as it usually does.
- **A single c̄.** AVM distortion error grows with distance from the car. One threshold is too strict far away and too loose nearby.
- **Runtime.** Tens of seconds per pose graph is fine at loop-closure rate, not every frame.

**What you could try in a week.** Take a recorded garage pose graph. Inject 10–60% wrong loop closures of two kinds: random ones, and aliasing-style ones (pillar i matched to pillar i+1, the same shift for a whole group). Compare Levenberg–Marquardt, DCS, PCM and GNC-TLS in GTSAM, and plot trajectory error against outlier rate as in Figure 4(a). The interesting curve is the aliasing one.

**Paper opportunity.** Replace the single c̄ by a per-correspondence threshold c̄ᵢ taken from the AVM distortion model, so that far-field points are allowed a larger inlier error than near-field points, inside GNC-TLS. This extends the weighted GICP approach for AVM SLAM directly: the weights stop being fixed by geometry alone and become a combination of the distortion model and the data.

**What a 2026 reader should take from it.** If you can solve the weighted problem, you can make it robust in a few lines, and that is why GNC is everywhere. Know its two blind spots: it carries no certificate, and it assumes outliers do not conspire. When you need proof and not good odds, pair it with a certifiable inner solver or with a consistency check such as PCM.

## Key terms

- **Outlier**: a measurement that does not fit the model at all, usually from wrong data association.
- **Truncated least squares (TLS)**: a robust cost equal to r² up to a threshold c̄ and constant beyond it.
- **Geman-McClure (GM)**: a smooth robust cost that grows like r² for small residuals and levels off at c̄².
- **Black–Rangarajan duality**: a robust cost equals weighted least squares plus a penalty on the weights (the outlier process).
- **Outlier process Φ(w)**: the penalty paid for lowering a weight; for TLS, switching a measurement off costs exactly c̄².
- **Graduated non-convexity (GNC)**: solve a convex surrogate first, then move it gradually toward the true non-convex cost, warm-starting each step.
- **Non-minimal solver**: a global solver that uses all measurements (Horn's method, SE-Sync), unlike the minimal solvers inside RANSAC.
- **Control parameter μ**: the knob that sets how non-convex the surrogate is.
