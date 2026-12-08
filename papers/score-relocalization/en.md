> **TL;DR** SCORE finds a camera's pose from one image using a map that is nothing but 3D line segments with an integer label each ("door", "table"). Such a map takes 100–225 KB per room where hloc needs 650–1,000 MB. The price is that an image line can only be matched to *every* map line with the same label, so over 99% of the matches are wrong. The paper's answer is Saturated Consensus Maximization (Sat-CM): each extra inlier of the same image line counts for less. With predicted labels it puts the rotation of 74–82% of queries within 5°, where classical consensus maximization manages 37–68%.

| At a glance | |
|---|---|
| **Task** | Visual relocalization: 6-DoF camera pose from a single image in a known indoor scene, with an extremely small map |
| **Input → output** | One RGB image + a map of labeled 3D line segments (+ image retrieval) → camera rotation and translation |
| **Core idea** | Match lines by semantic label only, accept the one-to-many ambiguity, and score a pose by a likelihood-derived *saturating* inlier count instead of a plain count |
| **Tested on** | Four ScanNet++ rooms of about 50 m², with ground-truth and with predicted semantic labels |
| **Headline result** | Rotation recall at 5° with predicted labels: 74–82% (Sat-CM) vs 37–68% (CM); median error 4–7 cm and 0.8–1.4° with true labels; map 100–225 KB |
| **Code** | Matlab and parallel C++ solver at https://github.com/LIAS-CUHKSZ/SCORE |

## Why this paper

A car that relocalizes in a multi-storey garage, or a robot that wakes up somewhere in a building, needs a stored map. In today's accurate pipelines most of that map is not geometry. It is descriptors: 128 bytes for every SIFT point, about 1 KB for every SuperPoint point, against 12 bytes for the 3D coordinate itself. For one 50 m² room that adds up to hundreds of megabytes.

SCORE asks how far the map can shrink if we keep only what a person would sketch: the straight edges of the room and what each one belongs to. The answer is a few hundred kilobytes, and the paper is honest that accuracy drops from millimetres to centimetres.

What makes it worth reading even if you never build a line map is the estimator. Whenever descriptors are weak (a class label, a quantized descriptor, "this is a pillar"), each observation has many equally plausible partners. Standard robust estimation was not designed for that, and the paper shows in a few lines why it goes wrong and how to repair it.

![Figure 1. The whole idea in four steps. Step 1: take one image. Step 2: segment it into labeled regions (wall, door, table). Step 3: every 2D line with a label is connected to all map lines carrying that label (grey lines are wrong matches, magenta ones are right). Step 4: saturated consensus maximization finds the pose under which the map lines project onto the image lines. (From the paper.)](fig1.jpg)

## Before you read

- **Visual relocalization.** Given one image and a stored map, estimate the camera pose (rotation R and translation t) with no prior pose. The "kidnapped robot" problem. Structure-based methods such as hloc match image keypoints to 3D map points by descriptor and solve for the pose; PixLoc aligns deep feature maps of retrieved reference images.
- **Image retrieval (IR).** A network such as NetVLAD turns each image into one global vector. The query's nearest reference images tell you roughly where you are, so the fine step only has to look at the part of the map those images saw.
- **Perspective-n-Lines (PnL).** The line version of PnP: recover the camera pose from pairs of (2D line in the image, 3D line in the map). A handy property is that the rotation can be solved first, without the translation.
- **Consensus maximization (CM).** The idea behind RANSAC. For a pose hypothesis, a match is an **inlier** if its residual is below a tolerance ε. The best pose is the one with the most inliers. It works because wrong matches disagree with each other while right ones agree.
- **Branch and bound (BnB).** A way to find the *global* optimum of a hard problem. Split the parameter space into boxes. For each box compute an upper bound on the best score reachable inside it and a lower bound (the score at one point in it). Throw away every box whose upper bound is below the best lower bound seen so far, split the rest, repeat. The cost explodes with the number of dimensions that are split.

## The problem

| Approach | What the map stores | Where it hurts |
|---|---|---|
| Structure-based (hloc: SuperPoint + LightGlue) | 3D points plus a high-dimensional descriptor for each | 650–1,000 MB per room in this paper's test |
| Learned alignment (PixLoc) | Reference images, feature maps extracted online | 128–253 MB per room, and 1.9 s to extract features |
| Scene regression networks | The scene inside network weights | Scene-specific: must be adapted for each new place |
| Compressed descriptors (quantized, subsets) | Fewer or coarser descriptors | Matches become one-to-many; existing fixes prune ambiguous matches or sample only from unambiguous ones |
| **Semantic line map (this paper)** | Line endpoints + one integer label | Every match is ambiguous; outlier ratio 95–99.5% |

The last row is the extreme end of the compression idea. A label such as "table" is an integer, it does not change with viewpoint or partial occlusion, and modern segmentation models make it cheap to obtain. But a query image line labeled "table" must be paired with every "table" line in the map. The paper measures the result: with ground-truth labels the median outlier ratio is 94.7–95.7%, and with predicted labels 99.3–99.5%. That second figure means about one candidate pair in 170 is real.

Earlier work on ambiguous matches avoided the problem. The ratio test throws away any match without a clearly best partner. Co-visibility pruning risks deleting the real match. One-to-many RANSAC variants draw hypotheses only from unambiguous matches, so they fail when there are none, and they still *score* hypotheses with plain CM. The paper's claim is that plain CM is the wrong score here.

**Why plain CM is wrong.** The paper gives a toy case. An image has 10 lines. Rotation R₁ gives lines 1–9 one inlier each and line 10 none: CM score 9. Rotation R₂ gives lines 1–9 nothing, but line 10 gets 10 inliers: CM score 10. CM prefers R₂. Yet at most one of those 10 inliers can be real, because line 10 is one physical line. R₁ satisfies nine different geometric constraints, R₂ at most one.

## Key idea

Score a pose by **how many image lines are explained and how surprising each explanation is**, not by how many candidate pairs happen to fit.

Formally, group the inliers by image line. If image line k has N_k inliers among its M_k candidates, it contributes σ_k(N_k), where σ_k grows more and more slowly and levels off: a **saturation function**. Plain CM is the special case σ_k(N) = N.

**An analogy.** You are identifying a suspect from witness statements. One witness who says "I saw a man" ten times has not given you ten pieces of evidence. Nine witnesses who each say something specific have. And a statement that fits half the city ("he wore a coat") is worth less than one that fits two people. Sat-CM counts witnesses rather than sentences, and weighs each witness by how specific they are.

| | Classical CM | Sat-CM (this paper) |
|---|---|---|
| Score of a pose | Number of inlier pairs | Sum over image lines of σ_k(number of inliers of line k) |
| 2nd, 3rd inlier of the same image line | Each worth 1 | Worth less and less |
| A line with 1,000 candidates vs. one with 2 | Inliers count the same | The 2-candidate line counts far more |
| Ambiguous matches | Should be removed first | Kept and weighed |
| Where the weights come from | — | Maximum likelihood under two stated assumptions |

## How it works

```flow
1. Build the semantic line map | Offline: extract 2D lines in posed RGB-D reference images, lift them to 3D, cluster duplicates, store endpoints and a label.
2. Label the query's lines | RAM++ tags the image, Grounded-SAM segments the tagged objects, 2D lines are extracted and inherit the labels.
3. Retrieve and associate | NetVLAD picks 12 reference images; each 2D line is paired with all lines of the same label in the sub-map they saw.
4. Rotation by Sat-CM | Maximise the saturated consensus of the rotation-only line constraint with a dimension-reduced branch and bound.
5. Translation by Sat-CM | With the rotation fixed, do the same for the translation constraint.
6. Prune and refine | Drop inliers behind the camera or outside the image, refine the translation by least squares, pick the best candidate.
```

### Step 1: Build the semantic line map

The map is built from the reference images, which have known poses, depth and a semantic mask (in ScanNet++ the depth and mask are rendered from a human-annotated mesh). Three sub-steps, described in the paper's Appendix III:

1. Extract 2D line segments in each image with ELSED and give each one the label of the mask it lies on.
2. Back-project each 2D line with the depth image and fit a 3D line. An edge sits exactly where foreground meets background, so a small pose or depth error makes the back-projected points land on the wall behind the object (Figure 8). The fix: perturb the 2D segment sideways to get several hypotheses and keep one with small average depth and a mild perturbation, which is the one on the foreground object.
3. The same physical edge is seen in many images, so cluster. Each 3D line is a graph vertex; two vertices are joined if the lines are nearly parallel (angle below δ_r) and close (perpendicular distance below δ_t). Then repeatedly take the vertex with the most neighbours; if it has at least δ_d of them, replace the whole neighbourhood by one line per label present, and continue. Lines seen too rarely never reach δ_d and are dropped.

![Figure 8. Why naive back-projection fails and how it is fixed. (a) The red image line is the edge of a foreground object, but the points found by inverse projection fall partly on the background behind it, so the fitted 3D line (dashed) is wrong. (b) The 2D segment is shifted along its normal into several hypotheses (dashed lines); the one whose 3D points are nearest to the camera lies on the object. (From the paper.)](fig6.jpg)

![Figure 9. A local line map (blue) drawn on the mesh. (a) No multi-hypothesis step and no clustering: many lines fall on the floor. (b) With multi-hypothesis only: the background lines are mostly gone but duplicates remain. (c) With both: a clean set of edges. (From the paper.)](fig7.jpg)

The paper does not give δ_r, δ_t or δ_d, but says the same values were used for all scenes. Labels of movable things ("bottle", "jacket") are removed from the dictionary, and near-synonyms ("shelf", "bookshelf") are merged. The resulting four maps have 1,080 to 2,424 lines (Figure 5).

![Figure 5. The four ScanNet++ scenes with the line map drawn over the mesh: S1 workstation (48 m², 2,143 lines), S2 office (49 m², 1,080 lines), S4 art room (53 m², 2,424 lines), S3 game bar (53 m², 1,557 lines). The maps are visibly rougher than a COLMAP point model, which the authors say makes them a good stress test. (From the paper.)](fig5.jpg)

### Step 2: Label the query's lines

For a query image the robot extracts 2D line segments and needs a label for each. Two settings are tested. **GT**: labels from the dataset's rendered mask. **PR** (predicted): RAM++ lists which dictionary words appear in the image, then Grounded-SAM segments those objects; both use released weights with no fine-tuning. A line with several labels is treated as several lines at the same position.

Prediction is far from perfect. Per scene, 17.2–20.5% of labels are wrong and 27.0–30.7% are missed.

### Step 3: Retrieve and associate

NetVLAD retrieves 12 reference images, and only the map lines observed by those images are used (the same retrieval is given to all baselines). Each image line l_k with label s_k is then paired with **all** M_k sub-map lines that carry s_k. No descriptor, no geometry check. This is where the 95–99.5% outliers come from.

The retrieved images are used once more: the rotation of the first one tells roughly where to search (Step 4).

### Step 4: Rotation by Sat-CM

**The geometry.** Figure 2 shows the model. A 2D line in the image and the camera centre span a plane. Let n be that plane's unit normal in the camera frame. If the 2D line is the image of a 3D line with direction v through point p₀ (world frame), and (R, t) is the camera-to-world transform, then the 3D line lies in that plane:

```
(R n) · v = 0              (1)   the plane's normal is perpendicular to the line's direction
(R n) · (p₀ − t) = 0       (2)   and to the vector from the camera centre to a point on the line
```

Equation (1) does not contain t. So rotation is estimated first from (1), translation afterwards from (2).

![Figure 2. The projection model. The camera centre and the 2D line (short red segment on the image plane) span the grey plane, whose normal is n. The 3D line (long red segment) with direction v and point p lies in that plane. R and t relate the camera frame to the world frame. (From the paper.)](fig2.jpg)

**Classical CM for rotation.**

```
maximise over R :   Σ_k  Σ_i  1{ |(R n_k) · v_k,i| ≤ ε_r }
```

k runs over image lines, i over the M_k candidate map lines of line k, and 1{·} is 1 when the condition holds. The residual |(R n) · v| is the sine of the angle by which the map line sticks out of the plane. The paper sets ε_r = 0.015, which is about 0.86°.

**Sat-CM for rotation.**

```
maximise over R :   Σ_k  σ_k( N_k(R) )        N_k(R) = Σ_i 1{ |(R n_k) · v_k,i| ≤ ε_r }
σ_k(N) = w_k(1) + w_k(2) + … + w_k(N)
```

N_k is the number of inliers of image line k under R, and w_k(n) is the weight of its n-th inlier. An image line with at least one inlier is called **settled**.

**Two choices of σ.**

The obvious one is to count settled lines, which the paper calls the truncated function (SCM0 in the tables):

```
σ_k(N) = 1 if N ≥ 1, else 0        (w_k(1) = 1, all later weights 0)
```

It fixes the toy case (R₁ scores 9, R₂ scores 1) but ignores how ambiguous each line is. Settling a line that had 1,000 candidates is easy to do by chance; settling one that had 2 is not. With extreme ambiguity, many wrong rotations tie with the right one.

The paper's choice (SCM1) comes from a likelihood:

```
σ_k(N) = log( 1 + C · N / M_k )
w_k(n) = log( (M_k + n·C) / (M_k + (n−1)·C) )
C = (u_r / ε_r) · q / (1 − q)
```

M_k is the number of candidates of line k. q is the assumed probability that the true partner of a line is among its candidates at all. u_r is the largest possible residual (1 for this rotation problem). So C is fixed by the tolerance and by q.

**Where it comes from.** Two assumptions. (1) For each image line, the true partner is in the candidate set with probability q, and each of the M_k candidates is equally likely to be it. (2) Under the true rotation, the residual of the true pair is uniform on [0, ε_r] and the residual of a false pair is uniform on [0, u_r]. Summing over "which candidate is the true one, if any", the likelihood of the residuals of line k is proportional to 1 + C · N_k / M_k. Taking the logarithm and dropping constants gives σ_k. So maximising the Sat-CM score is maximising the likelihood of the rotation under those assumptions.

**Numbers.** With ε_r = 0.015 and q = 0.9 (the value used with ground-truth labels), C = 66.7 × 9 = 600. Using natural logarithms:

- One line with M = 10 candidates: the first inlier is worth log(61) = 4.11, the second 0.69, the third 0.40, the fourth 0.29. However many inliers it collects, its total never exceeds log(601) = 6.40.
- The paper's second toy case: settling one line that has 2 candidates gives log(301) = 5.71. Settling two lines that have 1,000 candidates each gives 2 × log(1.6) = 0.94. The truncated function would score these 1 against 2, the wrong way round.
- With q = 0.5 (used with predicted labels), C = 66.7 and the first inlier of a 100-candidate line is worth log(1.67) = 0.51.

Figure 3 shows what this does to the real objective for one query image.

![Figure 3. The score as a function of the rotation axis (two angles α and φ), each point taken at its best rotation angle. (a) Classical CM: the global maximum (blue star) is far from the true rotation (red star) and many other peaks exceed 95% of the maximum (blue dots). (b) Sat-CM with the likelihood function: the global maximum sits on the true rotation and the competing peaks are suppressed. (From the paper.)](fig3.jpg)

**The solver (FGO-PnL).** CM is NP-hard and Sat-CM generalises it, so the authors use branch and bound, with a trick that removes one dimension. Start with a problem that has a single unknown θ. For every candidate pair, the condition "residual ≤ ε" holds on an interval (or a few intervals) of θ. The 1-D problem becomes: find the θ that "stabs" the best set of intervals, where intervals from the same image line have diminishing weights. This is **saturated interval stabbing** (Figure 4).

![Figure 4. Saturated interval stabbing. Each horizontal bar is the range of θ for which one candidate pair is an inlier; colors group the bars by image line (blue: line 1, green: line 2, brown: line 3). The dashed vertical line is the stabber. Left: at θ₁ it crosses 2 blue, 1 green and 1 brown bar, value σ₁(2) + σ₂(1) + σ₃(1). Right: at θ₂ it crosses 4 blue, 2 green and 1 brown; the fading of the blue bars shows that the 2nd, 3rd and 4th inlier of line 1 add less and less. (From the paper.)](fig4.jpg)

Algorithm 1 solves it exactly with one sweep: sort all interval endpoints; walk from left to right; at a left endpoint of a bar from line k do N_k ← N_k + 1 and add w_k(N_k) to the running value; at a right endpoint subtract w_k(N_k) and do N_k ← N_k − 1; remember the best value seen. With M candidate pairs in total this costs O(M log M) time and O(M) memory.

For the 3-DoF rotation, write it as an axis u (a point on the unit sphere, given by two angles α ∈ [0, π] and φ ∈ [0, 2π]) and an angle θ ∈ [0, π]. Branch only over (α, φ). For each box of axes:

- **Lower bound:** fix the axis at the box centre and solve the 1-D problem in θ by interval stabbing.
- **Upper bound:** find two curves f_L(θ) ≤ residual ≤ f_U(θ) valid for *every* axis in the box, count a pair as a possible inlier at θ if f_L(θ) ≤ ε and f_U(θ) ≥ −ε, and solve that interval stabbing problem.

The curves come from writing the residual with Rodrigues' formula:

```
f(θ, u) = nᵀv + sin θ · h₁(u) + (1 − cos θ) · h₂(u)
h₁(u) = uᵀ(v × n)          h₂(u) = nᵀ [u]ײ v
```

On [0, π] both sin θ and 1 − cos θ are non-negative, so the residual grows with h₁ and with h₂. Replacing them by their smallest and largest values over the box gives f_L and f_U. The paper's two theorems say where those extremes are: for h₂ the maximum is at ±(v + n)/‖v + n‖ and the minimum at ±(v − n)/‖v − n‖, for h₁ at ±(v × n)/‖v × n‖, when those points are inside the box; otherwise on the box boundary (Appendix II gives the boundary point in closed form for h₁). The authors stress that these bounds are rigorous, where a similar earlier rotation solver used a heuristic approximation.

**Using the retrieval prior.** The (α, φ) space is cut into cubes of side π (2 cubes) or π/2 (8 cubes), and the search is restricted to the cube containing the rotation axis of the first retrieved image. Side π means a vague trust in the retrieval, π/2 a moderate one. Tables label the two settings "π" and "π/2".

### Step 5: Translation by Sat-CM

With the best rotation R̂ fixed, rotate each image normal into the world, n*_k = R̂ n_k, and solve

```
maximise over t :   Σ_k  σ_k( Σ_i 1{ |n*_k · (p_k,i − t)| ≤ ε_t } )
```

p_k,i is a point on the i-th candidate map line of image line k. The residual is the distance from that point to the plane through the camera centre, so each inlier says "the camera lies on this plane, within ε_t". The paper uses ε_t = 0.03 (3 cm if the map is in metres). The same BnB applies: single out the translation axis with the largest range, branch over the other two. Here the residual is linear in t, so the bounding curves come from checking the four corners of the 2-D box.

One detail differs from rotation: in the full SCORE pipeline the translation step uses the **truncated** function, not the likelihood one. The stated reason is that it keeps more translation candidates alive for the pruning in Step 6.

### Step 6: Prune and refine

The solver may return several equally good rotations; each is passed to the translation step, and the translation result helps choose among them. Then two physical checks remove false inliers: the matched 3D line must be in front of the camera, and its projection must intersect the image. Finally the translation is refined by least squares over the remaining inliers.

**Settings in one place.** ε_r = 0.015, ε_t = 0.03, 12 retrieved images, q = 0.9 with ground-truth labels and q = 0.5 with predicted labels, u_r = u_t = 1. Experiments ran on a PC with an AMD 7950x CPU, 64 GB of RAM and an RTX 5070Ti.

## Worked example

**Part 1. Scoring two hypotheses.** This is the paper's toy case with numbers added; the choice of 10 candidates per line is ours. Toy numbers for illustration, not from the paper. Ten image lines, each with M_k = 10 candidates, q = 0.9, so C = 600.

| | R₁: lines 1–9 have one inlier each | R₂: line 10 has ten inliers |
|---|---|---|
| Classical CM | 9 | **10** |
| Truncated Sat-CM (SCM0) | **9** | 1 |
| Likelihood Sat-CM (SCM1) | 9 × log(61) = **37.0** | log(601) = 6.4 |

CM picks R₂, both Sat-CM variants pick R₁. Now change one thing: under a third rotation R₃, nine lines are again settled, but each of them is a "wall" line with 1,000 candidates. The truncated score is still 9, a tie with R₁. The likelihood score is 9 × log(1.6) = 4.2, far below 37.0. This is the situation in which SCM0 produces many tied optima and SCM1 does not.

**Part 2. One sweep of interval stabbing.** Use Figure 4 with toy candidate counts M₁ = 6, M₂ = 5, M₃ = 1 and C = 600 (ours, not from the paper).

| Stabber position | Inliers (N₁, N₂, N₃) | Value |
|---|---|---|
| θ₁ | 2, 1, 1 | log(201) + log(121) + log(601) = 5.30 + 4.80 + 6.40 = 16.5 |
| θ₂ | 4, 2, 1 | log(401) + log(241) + log(601) = 5.99 + 5.48 + 6.40 = 17.9 |

Going from θ₁ to θ₂ adds three inliers but only 1.4 to the value. Under plain CM the same move would raise the score from 4 to 7.

**Part 3. A real query, in the paper's medians.** Scene S1 (workstation), predicted labels, numbers from Tables I–III.

| Stage | What happens | Number |
|---|---|---|
| Segment | RAM++ and Grounded-SAM label the image | 1,525 ms; 17.2% of labels wrong, 27.0% missed |
| Associate | Each line paired with all same-label lines of the sub-map | 99.4% of pairs are outliers |
| Rotation, CM | Classical consensus, search cube π | median error 92.5° |
| Rotation, Sat-CM | Likelihood function, search cube π | median error 2.6° |
| Rotation, Sat-CM | Same, search cube π/2 | median error 2.3° |
| Translation + refine | Truncated Sat-CM, pruning, least squares | median 10.6 cm and 2.2° for the full pipeline; 100 ms for matching and estimation |

## Results

**Setup.** Four ScanNet++ scenes captured with an iPhone 13 Pro. In each scene the image sequence is split into reference and query images at 7:1. Rotation results report the 25%, 50% and 75% quantiles of the error and the recall at 5° (share of queries with error below 5°). When the solver returns several global optima, the *worst* one is recorded. Three estimators run in the same solver: **CM**, **SCM0** (truncated) and **SCM1** (likelihood), each with search cube π or π/2, and with ground-truth (GT) or predicted (PR) labels.

**Rotation: recall at 5° in %**

| Estimator (cube) | GT labels: S1 / S2 / S3 / S4 | Predicted labels: S1 / S2 / S3 / S4 |
|---|---|---|
| CM (π) | 54 / 75 / 45 / 65 | 31 / 52 / 24 / 45 |
| SCM0 (π) | 56 / 58 / 41 / 51 | 27 / 33 / 25 / 22 |
| **SCM1 (π)** | 81 / 90 / 76 / 91 | 64 / 73 / 56 / 69 |
| CM (π/2) | 63 / 85 / 53 / 79 | 39 / 68 / 37 / 55 |
| SCM0 (π/2) | 72 / 78 / 51 / 68 | 40 / 61 / 32 / 36 |
| **SCM1 (π/2)** | 90 / 93 / 80 / 95 | 74 / 82 / 76 / 80 |

**Rotation: median error in degrees**

| Estimator (cube) | GT labels: S1 / S2 / S3 / S4 | Predicted labels: S1 / S2 / S3 / S4 |
|---|---|---|
| CM (π) | 3.0 / 1.2 / 12.0 / 1.3 | 92.5 / 3.9 / 138.8 / 22.5 |
| SCM0 (π) | 3.5 / 2.7 / 8.0 / 4.9 | 171.5 / 178.7 / 179.5 / 179.4 |
| **SCM1 (π)** | 1.4 / 0.9 / 1.7 / 0.9 | 2.6 / 1.6 / 3.7 / 1.8 |
| CM (π/2) | 2.4 / 1.1 / 2.8 / 1.1 | 28.9 / 2.0 / 26.7 / 2.8 |
| SCM0 (π/2) | 2.9 / 2.2 / 4.7 / 3.2 | 8.7 / 3.6 / 80.3 / 13.2 |
| **SCM1 (π/2)** | 1.3 / 0.9 / 1.6 / 0.9 | 2.3 / 1.4 / 2.4 / 1.3 |

**Rotation: 75% quantile of the error in degrees**

| Estimator (cube) | GT labels: S1 / S2 / S3 / S4 | Predicted labels: S1 / S2 / S3 / S4 |
|---|---|---|
| CM (π) | 146.9 / 8.3 / 161.5 / 111.0 | 168.3 / 177.0 / 179.1 / 174.3 |
| SCM0 (π) | 179.3 / 179.7 / 179.9 / 179.7 | 179.8 / 179.9 / 180.0 / 180.0 |
| **SCM1 (π)** | 3.1 / 1.9 / 4.4 / 1.7 | 90.5 / 10.8 / 149.7 / 72.0 |
| CM (π/2) | 39.8 / 2.6 / 33.0 / 2.7 | 53.7 / 18.2 / 61.2 / 41.2 |
| SCM0 (π/2) | 5.4 / 3.3 / 63.8 / 7.1 | 89.2 / 17.1 / 103.0 / 102.7 |
| **SCM1 (π/2)** | 2.5 / 1.5 / 3.7 / 1.5 | 5.3 / 2.8 / 4.6 / 3.6 |

Median outlier ratio (S1 / S2 / S3 / S4): 95.7 / 94.7 / 94.9 / 95.7% with GT labels, 99.4 / 99.5 / 99.3 / 99.4% with predicted labels.

**Full system against baselines: cost**

| Method | Median runtime: extract + match and estimate | Storage S1 / S2 / S3 / S4 (geometry and cameras + features) |
|---|---|---|
| NetVLAD (retrieval only) | 25 + 5 ms | 0+7 / 0+5 / 0+6 / 0+11 MB |
| hloc | 30 + 260 ms | 40+788 / 38+611 / 51+809 / 61+951 MB |
| PixLoc | 1,910 + 30 ms | 40+132 / 38+90 / 51+120 / 61+192 MB |
| SCORE, predicted labels | 1,525 + 245 ms (π), 1,525 + 100 ms (π/2) | 158+17 / 92+8 / 107+12 / 206+19 KB |
| SCORE, GT labels | no extraction + 130 ms (π), 45 ms (π/2) | same map |

**Full system against baselines: median pose error**

| Method | Translation cm: S1 / S2 / S3 / S4 | Rotation °: S1 / S2 / S3 / S4 |
|---|---|---|
| NetVLAD (retrieval only) | 7.8 / 11.1 / 8.8 / 3.4 | 4.5 / 10.0 / 6.6 / 4.0 |
| hloc | 0.5 / 0.7 / 0.8 / 0.5 | 0.2 / 0.2 / 0.2 / 0.1 |
| PixLoc | 0.5 / 0.6 / 0.8 / 0.5 | 0.2 / 0.2 / 0.2 / 0.1 |
| SCORE (π), predicted | 13.3 / 7.7 / 100.7 / 21.2 | 2.4 / 1.5 / 2.5 / 1.7 |
| SCORE (π/2), predicted | 10.6 / 6.8 / 32.3 / 14.4 | 2.2 / 1.2 / 2.3 / 1.2 |
| SCORE (π), GT | 5.9 / 3.8 / 7.1 / 5.0 | 1.4 / 0.8 / 1.5 / 0.9 |
| SCORE (π/2), GT | 5.9 / 3.8 / 6.9 / 4.9 | 1.3 / 0.8 / 1.4 / 0.8 |

**Translation step alone (Appendix V): median error in cm.** All rows use the SCM1 rotation as input.

| Estimator (cube) | GT labels: S1 / S2 / S3 / S4 | Predicted labels: S1 / S2 / S3 / S4 |
|---|---|---|
| CM (π) | 5.7 / 4.0 / 9.9 / 5.5 | 77.4 / 63.0 / 129.1 / 121.5 |
| SCM0 (π) | 5.9 / 3.8 / 7.1 / 5.0 | 13.3 / 7.7 / 100.7 / 21.2 |
| SCM1 (π) | 5.8 / 4.0 / 6.8 / 5.0 | 13.8 / 7.3 / 135.8 / 33.8 |
| CM (π/2) | 5.5 / 4.0 / 8.6 / 5.5 | 16.7 / 11.8 / 61.1 / 107.0 |
| SCM0 (π/2) | 5.9 / 3.8 / 6.9 / 4.9 | 10.6 / 6.8 / 32.3 / 14.4 |
| SCM1 (π/2) | 5.6 / 3.8 / 6.5 / 4.9 | 10.2 / 6.3 / 26.7 / 18.0 |

**Translation step alone: recall at 10 cm in %**

| Estimator (cube) | GT labels: S1 / S2 / S3 / S4 | Predicted labels: S1 / S2 / S3 / S4 |
|---|---|---|
| CM (π) | 65 / 78 / 50 / 68 | 37 / 41 / 27 / 29 |
| SCM0 (π) | 73 / 84 / 58 / 77 | 44 / 59 / 29 / 39 |
| SCM1 (π) | 71 / 84 / 58 / 82 | 44 / 58 / 33 / 38 |
| CM (π/2) | 66 / 78 / 51 / 68 | 42 / 47 / 29 / 31 |
| SCM0 (π/2) | 74 / 85 / 61 / 78 | 49 / 65 / 33 / 43 |
| SCM1 (π/2) | 72 / 85 / 62 / 82 | 49 / 65 / 40 / 41 |

![Figure 11, panel (a). Sensitivity to q for rotation in S1 with predicted labels. Horizontal axis: error threshold in degrees; vertical axis: recall. Solid curves use search cube π, dashed ones π/2; colors are q from 0.2 to 0.8. Within each group the curves stay close together; the gap between solid and dashed (the search cube) is larger than the gap between values of q. (From the paper.)](fig8.jpg)

How to read these numbers:

- **SCM1 wins every rotation cell.** With predicted labels and cube π, the median error of CM is 92.5° in S1 and 138.8° in S3; SCM1 gives 2.6° and 3.7°. This is the paper's main evidence.
- **The naive saturation is worse than CM.** SCM0 has lower recall than CM in most cells, and its 75% quantile at cube π is about 180° everywhere. The authors attribute this to multiple global optima: many rotations settle the same number of lines, and the worst one is recorded.
- **A tighter prior helps everyone.** Going from cube π to π/2 lifts SCM1 with predicted labels from 56–73% to 74–82% recall, because ambiguous candidates are removed before estimation.
- **The tail is still heavy without a good prior.** SCM1 at cube π with predicted labels has 75% quantiles of 90.5°, 10.8°, 149.7° and 72.0°. So at least a quarter of the queries in S1, S3 and S4 are badly wrong in that setting.
- **Accuracy is one order of magnitude below point-based methods.** hloc and PixLoc reach 0.5–0.8 cm and 0.1–0.2°. SCORE with true labels reaches 3.8–7.1 cm and 0.8–1.5°. With predicted labels the translation median is 6.8–32.3 cm at cube π/2 and reaches 100.7 cm in S3 at cube π.
- **Against plain retrieval.** SCORE's median rotation error beats NetVLAD's in every scene, even with predicted labels. For translation with predicted labels it beats NetVLAD only in S2; with true labels it wins everywhere except S4, which has the densest reference set.
- **Storage.** S1: 175 KB against 828 MB for hloc (0.02%) and 172 MB for PixLoc (0.10%). That is the "0.01%–0.1%" in the abstract.
- **Runtime.** Estimation takes 45–245 ms, comparable to hloc's 260 ms. With predicted labels the 1,525 ms of segmentation dominates.
- **Translation: the gain is in the tail, not the median.** With true labels the three estimators have nearly the same median (in S1, CM's 5.7 cm is even slightly lower than SCM0's 5.9 cm), although the paper says Sat-CM is "consistently better … across all scenes and settings". The clear differences are in recall at 10 cm and, with predicted labels, in the medians.
- **q is not delicate.** Read off Figure 11(a): for S1 with predicted labels, recall at 10° lies between roughly 0.61 and 0.67 for all five values of q at cube π, and between roughly 0.75 and 0.81 at cube π/2.
- **Table III medians are slightly better than Table II's** (for example 2.4° against 2.6° for S1, predicted, cube π). The paper explains that the translation step helps choose among several rotation candidates.

## Limitations

What the authors state:

- **Segmentation is the bottleneck** for both accuracy and runtime. Wrong labels (17–21%) and missed labels (27–31%) remove usable lines and add outliers.
- **The solver is exact but not cheap.** A fast approximate solver for Sat-CM is listed as future work.
- **The line maps are rough** compared with COLMAP point maps, and S3 (cluttered, with less accurate poses and depth) shows it.
- **Dictionary engineering matters**: which labels to keep and which to merge is done by hand.
- **Points are not used.** Combining points and lines, and trying low-dimensional descriptors, are future work.

What we notice:

- **The kB figure excludes retrieval (our reading).** Every SCORE run uses NetVLAD to choose the sub-map and to restrict the rotation search. The table lists NetVLAD's own storage (5–11 MB per scene) on a separate row and does not add it to SCORE's. Counting it, the on-disk total is megabytes, still about 1% of hloc's but not 0.02%.
- **The map labels are human annotations.** Even in the "predicted" setting only the query image is segmented by a model; the map's labels and depth are rendered from an annotated mesh. Building the map with predicted labels is not tested.
- **Four rooms of about 50 m².** No corridor, no large or repetitive space, no outdoor scene. The number of query images is not given.
- **No external robust baseline.** CM and Sat-CM are compared inside the authors' own global solver. There is no RANSAC variant, graduated non-convexity or graph-based method in the comparison.
- **The good numbers depend on the retrieval prior.** The π/2 cube assumes the first retrieved image has roughly the right orientation.
- **q is set by label source** (0.9 for true labels, 0.5 for predicted). The sensitivity plots say this is not critical, but it is one more thing to know in advance.
- **The assumptions are simple.** Uniform residuals and "every candidate equally likely" ignore that a detector may be more confident for some labels, which the authors note as the condition for Assumption 1.

## Questions you might have

**Q. Why not just remove ambiguous matches, as the ratio test does?**
Because here every match is ambiguous. A label is shared by many map lines, so a test that demands one dominant partner would leave nothing. The paper's position is the opposite of pruning: keep all candidates and make the score indifferent to how many of them fit by accident.

**Q. Is counting settled lines (SCM0) not good enough? It fixes the toy example.**
It fixes that example and fails in the experiments: recall at 5° is below CM's in most cells and the 75% quantile at cube π is about 180°. Counting settled lines treats a line with 1,000 candidates like a line with 2, so many wrong rotations reach the same count as the right one. The likelihood function divides by M_k, which breaks those ties. For translation, where physical pruning follows, the truncated function is competitive and the pipeline uses it.

**Q. Where does the weight formula come from, and do I have to believe the assumptions?**
It is the log-likelihood of one image line's residuals when exactly one or none of its candidates is real, with uniform residual distributions. You need not believe the distributions literally. What the formula encodes is robust: the first inlier matters most, later ones matter less, and all of them matter less when M_k is large. The only free parameter is q; the paper's sensitivity plots (its Figures 10–13) are the evidence that a wide range of q works, and the panel shown above is nearly flat.

**Q. Why a global solver instead of RANSAC?**
At 99.4% outliers a minimal sample of, say, three pairs is all-inlier with probability about 0.006³, around 2 in 10 million, so random sampling needs millions of draws. The earlier one-to-many RANSAC variants sample only from unambiguous matches, which do not exist here. Branch and bound does not sample. It also guarantees the reported optimum is the true maximum of the score, which is what lets the paper compare CM and Sat-CM as *objectives* without solver noise. (The probability estimate is ours; the argument about RANSAC variants is the paper's.)

**Q. How is the dimension reduction paying off?**
A naive BnB over rotation splits a 3-D space. Here only the 2-D axis space is split, and the angle is handled exactly by a sort-and-sweep that costs O(M log M) per box. The paper does not report a timing comparison against 3-D branching; it refers to the earlier framework it builds on. What it does report is 45–245 ms per query for matching and estimation in parallel C++.

**Q. Could Sat-CM be used outside line maps?**
Yes, and the paper writes it that way: samples x_k, data y_m, a residual f, a tolerance ε. Any problem where one observation has several candidate partners fits, for instance class-labeled landmarks or quantized descriptors. What must be redone for each problem is the bounding functions for the BnB, or you pair the Sat-CM score with a different search.

**Q. What would I need to run this myself?**
Posed RGB-D reference images with semantic masks to build the map, a segmentation stack for query images (the paper uses RAM++ and Grounded-SAM), NetVLAD or another retrieval, and the released FGO-PnL solver, whose saturation function is a pluggable interface (σ(N) = N gives back CM).

## Practical lens

**Where it fits a parking stack.** This is global relocalization for a camera in a mapped space, the "where am I when I start in the garage" step before tracking takes over. The map side is attractive for AVP: a garage is made of lines (slot markings, pillar edges, lane arrows, wall corners), and a line-plus-label map of a whole floor would be small enough to download on entry. The estimator side is even more relevant. A garage is the purest one-to-many setting there is: every observation is "a pillar" or "a slot line", and there are hundreds of each.

**What would break on a real car.**

- **Repetition is not the same as outliers.** Sat-CM assumes one true pose that explains more lines than any other. In a garage with a 2.5 m slot pitch and identical pillars, a pose shifted by one slot explains the same lines equally well. The score will have several true ties, and the paper's own SCM0 result shows what ties do.
- **Dependence on retrieval.** The method needs a retrieval step to pick the sub-map and the rotation cube. NetVLAD on repetitive garage images is exactly the part that fails.
- **Accuracy.** 4–7 cm at best, 7–32 cm with predicted labels, with a heavy tail. That is an initial guess for a tracker, not a pose a planner such as TargetTree-RRT\* can park with.
- **Runtime and sensor.** 1.5 s of open-vocabulary segmentation on a desktop GPU per image. An AVM image is a top-down fisheye composite, not a pinhole view, so the PnL model does not apply to it directly.
- **Map building.** The map needs posed RGB-D with semantic masks; in the paper those come from a human-annotated mesh.

**What you could try in a week.** Apply the *estimator*, not the pipeline, to a planar problem. Take slot lines and pillar corners detected in AVM frames, and a 2-D map of the same classes. The unknown is (x, y, yaw). With yaw as the single distinguished parameter, the rotation step is pure saturated interval stabbing: one sort and one sweep, no branch and bound. Compare three scores on logged garage data: plain CM, settled-count (SCM0), and the likelihood function with M_k per class. Measure how often the top score is the true pose, and how many ties appear. This would show in days whether saturation helps under garage-level repetition.

**Paper opportunity.** Two directions. First, Sat-CM for an AVM SLAM front end: AVM visual SLAM with weighted GICP (Sensors 2023) handles distortion once a rough alignment exists, and a class-labeled, saturation-scored global alignment could supply that initial alignment without descriptors. Second, the gap the paper leaves: true repetition. An estimator that returns the *set* of near-tied poses with their likelihoods, then resolves it over a few metres of odometry, would be a natural extension, and the likelihood form of Sat-CM gives a principled score for each hypothesis.

## Key terms

- **Visual relocalization**: estimating a camera's 6-DoF pose in a known map from an image, with no prior pose.
- **Perspective-n-Lines (PnL)**: pose estimation from matched 2D image lines and 3D map lines.
- **Consensus maximization (CM)**: choosing the model with the largest number of inliers (residual within a tolerance).
- **One-to-many association**: each observation is paired with several candidate map elements, of which at most one is real.
- **Saturation function σ_k**: maps the number of inliers of one observation to its contribution; grows with diminishing increments and levels off.
- **Settled line**: an image line with at least one inlier under the current hypothesis.
- **Saturated interval stabbing**: the 1-D version of Sat-CM; find the parameter value covered by the best-weighted set of intervals.
- **Branch and bound (BnB)**: global optimisation by recursively splitting the search space and discarding parts whose upper bound is too low.
