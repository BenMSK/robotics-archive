> **TL;DR** SANDRO is a solver for aligning two point clouds from feature matches when most of the matches are wrong. It runs a standard robust recipe (Geman-McClure loss, graduated non-convexity, iteratively reweighted least squares) and adds one new move: cut the list of matches into a few subsets, solve each one separately, and keep the answer with the lowest robust loss. On the Redwood indoor dataset the 4-subset version registers 62% of the pairs, against 43% for the GNC-TLS baseline the paper calls ADAPT. It matters wherever the wrong matches agree with each other, such as two identical chairs, or in a parking garage, two identical pillars.

| At a glance | |
|---|---|
| **Task** | Find the rigid transform between two point clouds from putative feature matches, with no initial guess |
| **Input → output** | N matched 3D point pairs (many of them wrong) → one transform T in SE(3) |
| **Core idea** | Run GNC + Geman-McClure IRLS independently on s equal subsets of the matches and return the transform of the subset with the smallest robust loss |
| **Tested on** | Redwood indoor scans with FPFH matches, and a synthetic set built from one lab scan of a standing person with 50–97% outliers |
| **Headline result** | Redwood success rate 62% (4 splits) vs 43% for ADAPT, 35% for RANSAC and 31% for FAST |
| **Code** | Released: github.com/iit-DLSLab/SANDRO (link printed in the paper) |

## Why this paper

Picture a car coming back to a spot in a parking garage it has already mapped. To close the loop, or to relocalize after getting lost, it has to align the current scan with a stored one **without a good initial guess**. Iterative Closest Point (ICP) cannot do that on its own, because ICP only refines an alignment that is already roughly right. The usual answer is to match local features between the two clouds and solve for the transform from those matches.

The trouble is that feature matches in a garage are mostly wrong, and wrong in a particular way. Pillar 12 looks exactly like pillar 13. Every match that links a point on pillar 12 to a point on pillar 13 is an outlier, but all those outliers tell the same story: "the car is one pillar spacing further along". They vote together.

This paper is about that situation. Its example is a living room with two identical chairs rather than a garage, but the mechanism is the same. The reader gets two things: a clean, short refresher on how modern robust registration solvers work (the method section is one page), and a simple trick for the case where outliers are structured instead of random.

## Before you read

- **Correspondence-based registration.** We have two clouds, P and Q, and a list of N pairs (pᵢ, qᵢ) that a feature matcher believes are the same physical point. The job is to find the rotation and translation T that puts every qᵢ on top of its pᵢ. Unlike ICP, the pairs are fixed up front and no starting pose is needed. The price is that a large share of the pairs is wrong.
- **FPFH and mutual best matching.** Fast Point Feature Histograms (FPFH) describe the local surface shape around a point as a short histogram. Two points are matched when each is the other's nearest neighbour in descriptor space ("mutual best match"). FPFH is fast, but a flat wall patch looks like every other flat wall patch, so the paper's literature review quotes outlier rates that are "sometimes over 90%".
- **Closed-form alignment.** If all pairs were correct, the best T has a closed-form solution (Horn 1987, Arun 1987): subtract the centroids, build a 3×3 covariance matrix, take its singular value decomposition (SVD). It is a least-squares solution, so it minimises the sum of squared distances. One bad pair with a 5 m error counts 2,500 times more than a good pair with a 10 cm error, so least squares alone is useless here.
- **Robust loss and IRLS.** A robust loss (an M-estimator) replaces the square with a function that stops growing for large errors, so far-away pairs stop mattering. Such a loss has no closed-form solution, but there is a standard workaround called Iteratively Reweighted Least Squares (IRLS): give each pair a weight computed from its current error, solve the *weighted* least-squares problem in closed form, recompute the weights, repeat.
- **Graduated non-convexity (GNC).** A robust loss has many local minima, and IRLS ends in whichever is nearest. GNC starts with a version of the loss that is almost a plain square (one minimum, easy to find) and gradually bends it into the real robust shape, following the minimum as the shape changes.

## The problem

Every existing solver the paper compares against has a weak point.

| Approach | How it works | Where it fails |
|---|---|---|
| RANSAC | Pick a few pairs at random, compute T, count how many pairs agree; repeat | Needs a sample with no outlier. At high outlier rates that takes very many iterations, so with a fixed budget it fails or becomes slow |
| FAST (Fast Global Registration, Zhou et al.) | Geman-McClure loss with GNC, optimised with Jacobians | In this paper's tests it has the lowest Redwood success rate (31%) and degrades from 70% outliers on |
| ADAPT (the paper's name for GNC with truncated least squares, Yang et al.) | GNC with a truncated least-squares loss and Black-Rangarajan duality | Strong up to about 90% outliers, then collapses. Like every method that uses all matches at once, it is steered by the outliers' *distribution* |
| Branch and bound | Search the transform space exhaustively with bounds | Numerically optimal but computationally expensive |
| Learned descriptors and matchers | A network produces better matches | Needs training, slower inference, less explainable |

A naming note before going on. The paper calls its main baseline ADAPT and cites the graduated non-convexity paper of Yang, Antonante, Tzoumas and Carlone (RA-L 2020) for it. Our reading is that this is the solver most people call GNC-TLS. We keep the paper's name in the tables.

The specific failure this paper targets is in Figure 1.

![Figure 1. The failure case. Left: point cloud 1, a small scan with one chair. Right: point cloud 2, a larger scan of the room that contains cloud 1 and has two similar chairs. The green boxes mark the chair that truly corresponds; the red box is the look-alike chair. Matches to the red chair are wrong but mutually consistent. (From the paper.)](fig1.jpg)

In Figure 1, the small cloud on the left sits inside the big cloud on the right. The big cloud contains two chairs of the same model. FPFH cannot tell them apart, so the chair in cloud 1 gets matched partly to the right chair (green) and partly to the wrong one (red). Add the matches from plain walls and floor and you get Figure 2, left: a fan of green match lines that mostly point somewhere wrong.

![Figure 2. Left: all FPFH mutual matches between the two clouds drawn as green lines; the dense fan shows how many matches there are and how few can be right. Right: the two clouds (red and blue) after registration by SANDRO with 4 splits; the blue scan sits correctly in the corner of the red room, chair on chair. (From the paper.)](fig2.jpg)

Why is this worse than the same number of random outliers? Robust solvers such as GNC begin by treating all pairs almost equally. If the outliers point in random directions, their pulls roughly cancel and the first estimate is not biased toward any particular wrong answer. The inliers then have slightly smaller errors than the rest, gain weight, and the estimate snowballs toward the truth. If instead a block of outliers agrees on one wrong transform (the other chair), the first estimate is dragged toward that wrong transform, **those** matches gain weight first, and the solver locks onto the wrong chair. The paper calls this "initial outlier bias" and a "non zero-mean outlier distribution".

## Key idea

Keep the well-known robust machinery, and stop feeding it all matches at once.

1. **A standard robust core.** Geman-McClure loss, softened by GNC with an exponentially decaying parameter α, solved by IRLS with a closed-form weighted SVD in each iteration. No match is ever thrown away; bad ones just end up with weights near zero.
2. **Splitting.** Divide the matches into s equal subsets ("sub-clouds"). Run the robust core on each subset from scratch. Each run sees a different mix of inliers and outliers, so each starts from a different bias.
3. **Pick by loss.** Return the transform whose subset reached the smallest robust loss.

**An analogy.** You ask a crowd in a station which platform your train leaves from. A tour group of thirty people, all holding the same outdated leaflet, shouts "platform 4". If you average everyone, the tour group wins. Now split the crowd into four small circles and ask each separately. In at least one circle the tour group is thin, the locals carry the vote, and that circle is also the one where people agree with each other most tightly. You take that circle's answer.

| | Solvers that use all matches (FAST, ADAPT) | SANDRO |
|---|---|---|
| Matches used per solve | All N | N / s, in s independent solves |
| Starting bias | Set by the full outlier distribution | Different in every subset |
| Number of answers | One | s candidates, the lowest-loss one is returned |
| Outlier handling | Down-weighting (FAST) or truncation (ADAPT) | Down-weighting, nothing is discarded |
| Cost | One solve, tens of milliseconds | s solves; hundreds of milliseconds with splitting |

One caveat up front, because it shapes how to read the rest: the paper says the cloud is "divided into equal parts" but never says **how** the pairs are assigned to parts (randomly, by index, by position). We come back to this under Limitations and in the questions.

## How it works

```flow
1. Match features | Downsample both clouds, compute FPFH, keep mutual best matches. This gives N point pairs, most of them wrong.
2. Split the matches | Cut the N pairs into s equal sub-clouds (s = 4 on Redwood). Steps 3–5 run on each sub-cloud independently.
3. Weight each pair | From the current transform T, compute residuals and Geman-McClure weights w = α² / (α + ‖r‖²)².
4. Solve weighted alignment | A closed-form weighted SVD gives the new T for this sub-cloud.
5. Tighten and repeat | Shrink α by the factor β and go back to step 3 until the robust loss stops changing.
6. Pick the best sub-cloud | Return the T of the sub-cloud with the smallest robust loss.
```

### Step 1: Match features

Both clouds are downsampled with a voxel grid (voxel size 0.05 on Redwood, 0.02 on the synthetic data; the paper gives no unit). FPFH descriptors are computed and only reciprocal best matches are kept. The result is a list of N pairs (pᵢ, qᵢ).

Nothing here is new, and that is deliberate. The paper wants a hard test for the solver, and FPFH with mutual matching is "an excellent benchmark" precisely because it is fast and produces many outliers. No extra outlier pre-filter is applied: the stated aim is to include "all the points in the optimization process, including all outliers".

### Step 2: Split the matches

The N pairs are divided into s equal sub-clouds, and everything that follows runs separately on each. s is a hyperparameter that, according to the paper, should depend on the size of the cloud. On Redwood, s = 4.

Why split at all? The paper's argument is that a smaller, independent subset "resembles more closely a zero mean distribution" of outliers, so the first, nearly-least-squares estimate is less biased and GNC is less likely to be captured by the look-alike structure.

There is a clear limit. Each sub-cloud has only N/s pairs, so it also has only about 1/s of the inliers. The paper reports that beyond 4 splits performance dropped for clouds averaging around 1,600 points, and attributes it to sub-clouds without enough inliers to converge.

### Step 3: Weight each pair

Start from what is being minimised. Equation (1) is the generic robust registration problem:

```
minimise over T:   Σᵢ ρ( rᵢ(T) ),      rᵢ = pᵢ − T·qᵢ
```

`T` is the unknown rigid transform (a rotation and a translation, an element of SE(3)). `rᵢ` is the residual of pair i: the 3D vector from where T puts qᵢ to where pᵢ actually is. `ρ` is a robust loss that turns each residual into a penalty. In words: find the transform that makes the penalties as small as possible in total.

SANDRO picks the Geman-McClure loss in its GNC form (Equation 2):

```
Eᵢ = α · ‖rᵢ‖² / (α + ‖rᵢ‖²)
```

`‖rᵢ‖` is the length of the residual, and `α` is the single knob that controls the shape.

- When α is much larger than ‖r‖², the denominator is roughly α and E ≈ ‖r‖². That is ordinary least squares: one bowl, one minimum.
- When α is much smaller than ‖r‖², E ≈ α. The penalty is flat: a pair that is 5 m off costs the same as one that is 50 m off, so it no longer pulls on the solution.

A quick check with numbers. With α = 100, residuals of 1, 5 and 20 give E = 0.99, 20 and 80: the loss still grows steeply, like a square. With α = 1 the same residuals give 0.50, 0.96 and 0.998: everything beyond a couple of units costs about 1.

![Figure 3. The Geman-McClure loss for four values of α. Red (α = 5) is a wide, gentle bowl; blue (α = 0.5) is a narrow notch with flat shoulders. GNC walks from wide to narrow. Note that all curves level off at 1, so the plot shows the loss without the leading factor α. (From the paper.)](fig3.jpg)

Figure 3 shows the family of curves. A detail worth knowing: the curves all saturate at 1, which matches ‖r‖² / (α + ‖r‖²), the form in the paper's Algorithm 1 (line 7), not Equation (2), which has an extra factor α and saturates at α. For a fixed α the two differ only by a constant scale and have the same minimiser. The paper does not comment on the difference.

Now the weights. IRLS replaces the hard problem by a sequence of weighted least-squares problems (Equation 3):

```
minimise over T:   Σᵢ ½ · wᵢ · ‖rᵢ‖²
```

and the weight that makes this behave like the robust loss near the current estimate is (Equation 4):

```
wᵢ = α² / (α + ‖rᵢ‖²)²
```

In words: a pair with zero residual gets weight 1, and the weight falls off quickly once ‖r‖² passes α. The weight is derived by matching slopes, w = (1/‖r‖) · ∂E/∂‖r‖, so that the weighted square and the robust loss push T in the same direction. (The intermediate expression printed in the paper's Equation (4) has a small typo in the power of ‖r‖; the final formula is consistent up to a constant factor, which does not change the solution because only relative weights matter.)

The same numbers again, now as weights:

| Residual ‖r‖ | Weight at α = 100 (early) | Weight at α = 1 (late) |
|---|---|---|
| 0.1 | 1.00 | 0.98 |
| 1 | 0.98 | 0.25 |
| 5 | 0.64 | 0.0015 |
| 20 | 0.04 | 0.000006 |

Early on, a pair that is 5 units off still has two thirds of a vote. Late, it has essentially none. This is what the paper means by "the weighting function becomes sharper" as α decreases. It is also why SANDRO never needs an explicit inlier/outlier decision: outliers stay in the sum with weights that round to zero.

### Step 4: Solve the weighted alignment

With the weights fixed, the best T has a closed form. The paper cites the weighted SVD method of Sorkine-Hornung and Rabinovich and does not repeat it. The standard recipe, for readers who have not seen it, is:

1. Compute the weighted centroids of the pᵢ and of the qᵢ.
2. Subtract them, so both sets are centred.
3. Build the 3×3 matrix H = Σ wᵢ · (centred qᵢ)(centred pᵢ)ᵀ.
4. Take the SVD of H. The rotation R comes from the two orthogonal factors (with a sign fix so that it is a rotation, not a reflection).
5. The translation is (centroid of p) − R · (centroid of q).

No iteration, no Jacobians, no step size. That is why one IRLS iteration is cheap, and why the whole solve is in the tens of milliseconds without splitting.

### Step 5: Tighten the loss and repeat

After each solve, α is multiplied by a decay rate β (so it decays exponentially over iterations), the residuals are recomputed with the new T, and the weights are recomputed with the new α. The loop is, from the paper's Algorithm 1:

```
repeat
    rᵢ ← pᵢ − T·qᵢ                         residuals
    wᵢ ← α² / (α + ‖rᵢ‖²)²                 weights
    γ  ← Σᵢ ‖rᵢ‖² / (α + ‖rᵢ‖²)            robust loss of this sub-cloud
    T  ← argmin Σᵢ ½ · wᵢ · ‖rᵢ‖²          weighted SVD
    α  ← α · β
until |γ − γ_prev| < ε
```

`γ` is the robust loss summed over the pairs of the sub-cloud, and `ε` is the stopping tolerance. In words: keep sharpening the loss and re-solving until the total robust loss no longer changes between two consecutive rounds.

Why an exponential schedule? The paper's reason is that it moves the loss "progressively from a convex to a less convex profile". Each round the problem changes a little, the previous solution is still close to a minimum of the new problem, and IRLS only has to take a small step.

The paper does not give the initial α, the decay rate β or the tolerance ε. Algorithm 1 also lists an initial transform T₀ as an input, while the text says the optimiser "does not require a good initial starting point". Our reading: with a large starting α the first solve is plain least squares, which does not depend on T₀ at all.

### Step 6: Pick the best sub-cloud

Each of the s sub-clouds ends with its own transform and its own final loss γ. SANDRO returns the transform "for the sub cloud with the smallest robust loss" and uses it to align the whole cloud.

Here is a useful way to read that loss (our interpretation). Once α is small, the normalised Geman-McClure term is about 0 for a pair that fits and about 1 for a pair that does not. So γ is roughly "the number of pairs in this sub-cloud that the transform fails to explain". Choosing the smallest γ is then close to choosing the sub-cloud whose answer has the most supporters among its own pairs.

Note what Algorithm 1 does **not** do: it does not re-score each candidate transform on all N pairs. The comparison is between losses computed on different subsets.

**Cost.** The paper says splitting increases time linearly with s, that 4 splits bring it to about the level of RANSAC with 1,000 iterations (roughly 0.2 s), and elsewhere that splitting "was observed to increase the time by a factor of ten". It explains the extra cost by an unoptimised routine that builds the sub-clouds, not by the solves themselves.

## Worked example

**Part 1. A one-dimensional toy.** Toy numbers for illustration, not from the paper. Shrink the problem to one unknown: a translation t along a corridor. Each match votes for a shift dᵢ, and the residual is dᵢ − t. The true shift is 0. There are 14 matches:

| Group | Votes | Count |
|---|---|---|
| Inliers (true chair) | −0.1, 0, 0.1, −0.05, 0.05, 0 | 6 |
| Structured outliers (the look-alike chair, 4 m away) | 3.9, 4.0, 4.1, 4.0, 3.95 | 5 |
| Other outliers | 7, 8, 9 | 3 |

The inliers are the largest group, so the correct answer t = 0 is also the best answer under a saturated robust loss. Run the loop of Step 5 with α starting at 100 and halved each round (our choice of schedule):

| Round | α | Estimate t (all 14 matches) |
|---|---|---|
| start (plain mean) | — | 3.14 |
| 1 | 100 | 2.97 |
| 3 | 25 | 2.73 |
| 5 | 6.25 | 3.00 |
| 7 | 1.56 | 3.93 |
| 9 | 0.39 | 3.99 |

The plain mean, 3.14, is already next to the look-alike cluster at 4, because the outliers are all on one side. From there the 4 m cluster has residuals of about 1 while the inliers have residuals near 3, so the look-alike matches gain weight first. The solver ends at 3.99: **the wrong chair, even though the right chair has more supporters.** That is the initial outlier bias.

Now split the 14 matches into two sub-clouds of 7. Suppose the split happens to fall like this:

| Sub-cloud | Contents | Starting mean | Final t | Final loss γ at α = 0.39 |
|---|---|---|---|---|
| A | 5 inliers, one vote at 4, one at 8 | 1.71 | 0.00 | 2.03 |
| B | 1 inlier, four votes near 4, votes at 7 and 9 | 4.56 | 3.99 | 2.97 |

Sub-cloud A starts at 1.71, where the inliers (residual 1.7) are closer than the lone look-alike vote (residual 2.3), so it slides to 0. Sub-cloud B goes to the wrong chair. Their losses are almost exactly the number of pairs each answer leaves unexplained: 2 for A, 3 for B. SANDRO returns A's answer, t = 0.

The honest caveat: we chose this split by hand. A split that put the inliers evenly into both halves would have left both halves biased. Splitting gives several different starting biases, not a guarantee that one of them is good.

**Part 2. The chair pair from the paper.** Figure 2 is the paper's own case. Cloud 1 is a small scan with one chair; cloud 2 is the room with two. The FPFH mutual matches (left panel) are dense and mostly wrong, and the paper describes the outlier distribution as "very skewed" and "symmetrical", on top of a low overlap between the clouds. According to the paper, solvers that use the whole set do not converge here. SANDRO with 4 splits runs the loop on each quarter of the matches, keeps the lowest-loss transform, and produces the alignment in the right panel: the blue scan nested into the correct corner of the red room. The paper does not report the individual losses or errors for this pair.

## Results

**Setup.** Two tests. (1) The Redwood dataset: real indoor point-cloud pairs with ground-truth transforms, ranging from easy pairs to pairs with low overlap and symmetric features. (2) A synthetic set: one lab scan of a standing person (88,669 points before downsampling), with a controlled fraction of matches replaced by outliers, 40 trials per method. Baselines are RANSAC (capped at 1,000 iterations), FAST and ADAPT. A registration counts as a **success** when the rotation error is at most 10° and the translation error at most 1 m. The authors chose these thresholds with a SLAM pipeline in mind, where the result is passed on to pose graph optimisation.

**Redwood (Table I of the paper).** "Discarded" is the number of pairs that did not meet the success thresholds.

| Method | Discarded pairs | Success rate |
|---|---|---|
| RANSAC (1,000 iterations) | 214 | 35% |
| FAST | 226 | 31% |
| ADAPT | 187 | 43% |
| SANDRO, no splits | 181 | 45% |
| **SANDRO, 4 splits** | **124** | **62%** |

The paper does not state the total number of pairs. Back-calculating from the table gives about 328 (for example 124 / 328 = 38% discarded, which is the figure quoted in the conclusion).

**Accuracy on successful Redwood pairs (medians read from the box plots in Figure 4, approximate).**

| Method | Rotation error | Translation error |
|---|---|---|
| RANSAC | ≈ 3.0° | ≈ 0.16 m |
| FAST | ≈ 3.8° | ≈ 0.17 m |
| ADAPT | ≈ 1.8° | ≈ 0.10 m |
| SANDRO, 4 splits | ≈ 2.9° | ≈ 0.15 m |
| SANDRO, no splits | ≈ 2.1° | ≈ 0.12 m |

![Figure 4. Rotation error (top) and translation error (bottom) on Redwood, counted only over pairs that each method registered successfully. ADAPT (cyan) has the lowest boxes; SANDRO with splits (green) sits higher than SANDRO without splits (blue), near RANSAC. (From the paper.)](fig4.jpg)

**Synthetic data, success rate versus outlier rate (read from the plot in Figure 7, approximate; the text gives the 95% values for ADAPT and FAST).**

| Outlier rate | RANSAC | FAST | ADAPT | SANDRO (both versions) |
|---|---|---|---|---|
| 60% | ≈ 52% | 100% | 100% | 100% |
| 80% | ≈ 10% | ≈ 68% | 100% | 100% |
| 90% | 0% | ≈ 65% | ≈ 95% | 100% |
| 95% | 0% | ≈ 25% | ≈ 10% | ≈ 70% |
| 97% | 0% | ≈ 0% | ≈ 2% | ≈ 0–2% |

![Figure 7. Success rate against outlier rate ("noise level") on the synthetic data. The blue and green SANDRO curves lie on top of each other at 100% up to 90% outliers and are near 70% at 95%; ADAPT (cyan) falls to about 10% and FAST (red) to about 25% at 95%. Everything is near zero at 97%. (From the paper.)](fig7.jpg)

![Figure 5. One synthetic test case at 50% outliers after alignment. Red: the source scan of a standing person. Blue: the target with outliers, which were generated by projecting target points onto a unit sphere, hence the blue ball of points around the figure. (From the paper.)](fig5.jpg)

![Figure 6. Rotation error against outlier rate on the synthetic data. The medians of all methods stay below about 0.6 up to 90%; at 95% SANDRO and FAST are around 1 (the text says about 1°) while ADAPT (cyan) stays lower. The tall purple bar at 80% is RANSAC. (From the paper.)](fig6.jpg)

How to read these numbers:

- **The gain on Redwood comes from splitting, not from the loss.** Without splits SANDRO is at 45%, two points above ADAPT's 43%. The paper itself says Geman-McClure "produces results similar to" truncated least squares. The jump to 62% appears only with 4 splits.
- **"20% improvement" means percentage points.** 62% against 43% is a 19-point gap. The "60% improvement" on synthetic data is the gap at 95% outliers: about 70% for SANDRO against about 10% for ADAPT.
- **Splitting costs accuracy.** In Figure 4 the 4-split version has larger errors than the no-split version (about 2.9° against 2.1° median rotation). Our reading: each solve uses only a quarter of the matches, and the 4-split version also succeeds on harder pairs that the others drop from this plot. The paper does not discuss this.
- **ADAPT is the most accurate when it succeeds.** It has the lowest errors on Redwood and in Figure 6. The paper attributes this to its Black-Rangarajan formulation and describes a trade-off: lower error, lower success rate.
- **On synthetic data, splitting changes nothing.** The two SANDRO curves coincide. The authors' explanation: the synthetic outliers are spread uniformly, every sub-cloud has the same distribution as the whole, so there is no bias to break. This supports the claim that splitting helps with *structured* outliers specifically.
- **The robustness at 95% comes from the core solver.** Both SANDRO versions reach about 70% there. Since splitting is not the reason, the difference to FAST and ADAPT must come from the loss and its schedule (our inference; the paper does not isolate it).
- **RANSAC is capped.** With 1,000 iterations it takes about 0.2 s, which the paper says is an order of magnitude slower than FAST, ADAPT and SANDRO without splits. It already fails a quarter of the time at 50% outliers in Figure 7.

## Limitations

- **The split rule is not specified.** "Equal parts" could be random, by index or spatial. This matters: it decides whether splitting is a way to get several random restarts or a way to physically separate the two chairs. Reproducing the 62% requires the released code.
- **Key hyperparameters are missing.** The initial α, decay β and tolerance ε are not reported, and there is no sensitivity study. The number of splits was "chosen to be the one showcasing the best results" on the same Redwood data used for the comparison.
- **No significance or variance.** One number per method on Redwood. If the split is random, the result may change from run to run; no repeated runs are reported.
- **Generous success criterion.** 10° and 1 m is a threshold for "good enough to hand to pose graph optimisation", not for precise alignment. Even so, the best method fails on 38% of Redwood pairs.
- **Selection on subset loss.** The winning sub-cloud is chosen by its own loss, not by how well its transform explains all matches. The paper does not test the obvious alternative.
- **Small synthetic test.** One object, 40 trials per setting (so each trial is 2.5 points), perfectly noise-free inliers, and uniformly spread outliers, which is the opposite of the structured case the method is designed for.
- **No timing table.** Run times are given only as orders of magnitude, and the two statements about the cost of splitting (linear in s, and "a factor of ten") do not obviously agree.
- **No optimality certificate.** Unlike certifiable solvers, SANDRO cannot tell you whether the answer it returns is the global optimum.
- **The text mixes notations.** Equation (2), Algorithm 1 and Figure 3 use two different scalings of the loss, and the baseline naming is unusual.

## Questions you might have

**Q. If the matches are split evenly, every subset should have the same outlier ratio. Why would that help?**
On average, yes. The paper's argument is about the *distribution* of outliers inside each subset, not the ratio: a smaller independent subset is less likely to reproduce the full set's skew. Our reading is that two effects are possible. If the split is random, the subsets differ by chance and SANDRO gets s different starting points, one of which may escape the bias. If the split follows point order or position, some subsets may contain one chair and not the other, which removes the symmetry outright. The paper does not say which applies, and its synthetic result (no gain when outliers are uniform) fits both.

**Q. Is this just RANSAC with big samples?**
There is a family resemblance: several hypotheses from subsets, then pick the best. The differences are the subset size and what happens inside. RANSAC uses minimal samples (three pairs) and needs one sample with zero outliers. SANDRO uses N/s pairs per subset, expects most of them to be outliers, and relies on GNC to find the inliers inside each subset. It runs s solves, not thousands.

**Q. Why Geman-McClure and not the truncated least squares used by ADAPT?**
The paper gives no strong argument, and its own numbers say the choice hardly matters on Redwood (45% against 43%). Geman-McClure gives smooth weights, so no pair is ever fully discarded, which the authors present as a feature. On synthetic data at 95% outliers the SANDRO core does much better than ADAPT, but ADAPT is more accurate when it succeeds.

**Q. Does it really need no initial guess?**
The paper says so, and it follows from the method as long as the first α is large: the first iteration is then an unweighted least-squares fit, which has a closed form and ignores T₀. The quality of that first fit is exactly what the outlier distribution corrupts, which is the paper's whole point. The starting α is not reported.

**Q. Why did the authors stop at 4 splits?**
More splits means fewer inliers per sub-cloud. With clouds averaging around 1,600 points, the paper saw performance drop beyond 4 and blames sub-clouds with too few inliers. The right s therefore depends on how many matches you have and what share is correct; the authors list choosing s from the match distribution as future work.

**Q. What would I need to try it?**
Two point clouds, an FPFH implementation with mutual matching (Open3D has one), and the released code at github.com/iit-DLSLab/SANDRO. The core loop is about ten lines around a weighted SVD, so reimplementing the no-split version is easy; the split rule and the hyperparameters have to come from the repository.

**Q. Could I use the splitting idea with another solver?**
Nothing in the idea is tied to Geman-McClure. Splitting is a wrapper around any solver that returns a transform and a score. The paper tests it only with its own core.

## Practical lens

**Where it fits a parking stack.** This is a back-end component for the moments when there is no good prior: loop closure and relocalization in a garage, or aligning two submaps. The failure it studies is a classic garage pain point: repetitive pillars and parking lines. Matches between look-alike structures are outliers that agree with each other, which is exactly the "skewed outlier distribution" of this paper. It is also a useful mental model for AVM-based SLAM with weighted GICP (Sensors 2023): weights fix *how much* each correspondence counts, but if the first alignment is biased by a block of consistent wrong matches, reweighting only confirms the bias.

**What would break on a real car.**

- **The split is blind.** In a garage the wrong consensus (shift by one pillar bay) can easily be larger than the right one. Four blind subsets all inherit that. The toy example above only worked because the split happened to concentrate the inliers.
- **Selection by subset loss.** With pillars every few metres, a subset can reach a low loss on a shifted alignment. Scoring candidates on all matches, or with a free-space check against the map, would be safer.
- **FPFH on automotive data.** The paper uses dense indoor scans. Sparse automotive LiDAR scans or AVM-derived line features give fewer and less distinctive descriptors; with fewer matches, N/s inliers per subset run out quickly.
- **Tolerance.** Success means 1 m and 10°. For parking the result must be good enough for ICP or GICP to finish the job within centimetres; that needs checking, not assuming.

**What you could try in a week.** Take pairs of scans or submaps from a garage with repeated pillars, compute FPFH mutual matches, and compare four solvers on success rate: GNC-TLS, the SANDRO core without splits, SANDRO with random splits, and SANDRO with spatial splits (for example by sectors around the sensor). Sweep s from 2 to 8. Record, for every failure, whether the returned transform is "off by one bay". That one experiment answers the question the paper leaves open (does the split rule matter?) on parking-garage data.

**Paper opportunity.** Replace the blind split by an informed one. Wrong matches to a look-alike pillar share a common implied translation, so matches can be grouped by the transform they vote for, and each group can seed one GNC run. "Multi-hypothesis robust registration for repetitive structures", evaluated on parking garages with a strict tolerance and with a check that reports when two hypotheses are equally good (true ambiguity), would be a natural step beyond this paper and a fit for the move from planning into robust SLAM.

## Key terms

- **Point cloud registration**: finding the rigid transform (rotation and translation) that aligns one point cloud with another.
- **Correspondence (match)**: a pair of points, one from each cloud, believed to be the same physical point; an **outlier** is a wrong pair.
- **FPFH**: Fast Point Feature Histograms, a fast hand-crafted descriptor of local surface shape used to propose matches.
- **M-estimator / robust loss**: a cost that grows slowly or not at all for large residuals, so outliers have little influence.
- **Geman-McClure loss**: the robust loss α‖r‖² / (α + ‖r‖²); quadratic for small residuals, flat for large ones.
- **IRLS**: Iteratively Reweighted Least Squares; solve a weighted least-squares problem, update the weights from the residuals, repeat.
- **Graduated non-convexity (GNC)**: start from a nearly convex version of the loss and gradually make it non-convex, tracking the minimum.
- **Splitting strategy**: SANDRO's addition; solve on s equal subsets of the matches and keep the lowest-loss result.
