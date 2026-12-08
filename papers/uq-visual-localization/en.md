> **TL;DR** A camera-only localizer finds the most similar image in a geo-tagged database and reports that image's GPS position. This paper adds a small network, KSE-Net, that looks at the keypoint matches between the two images (where they are, how strong, and what kind of object they sit on) and predicts how wrong that position is likely to be, as a 2D Gaussian mixture. Fed to a Kalman-type filter on the Ithaca365 dataset, it cuts the night-time localization error from 14.2 m to 2.8 m, and from 0.81 m to 0.60 m in sunny conditions. The localizer itself is not changed.

| At a glance | |
|---|---|
| **Task** | Predict, for every single frame, the error distribution of an image-retrieval position fix, so a Bayesian filter can weight or reject it |
| **Input → output** | One matched query/reference image pair: pixel positions, match scores and semantic classes of its keypoint matches → weights, lateral and forward standard deviations and correlation of K Gaussian components |
| **Core idea** | A PointNet-style network trained with negative log-likelihood on GPS error, added on top of an unchanged NetVLAD + SuperPoint + SuperGlue pipeline; plus a gating test that works with mixtures |
| **Tested on** | Ithaca365, a 15 km route driven repeatedly; sunny, night and snowy traversals (3 reference, 3 training, 3 test) |
| **Headline result** | Filter error at night 14.219 m (baseline) → 2.758 m; sunny 0.811 → 0.602 m; snowy 1.752 → 0.866 m (K = 3, sigma point filter, no gating) |
| **Code** | Not stated |

## Why this paper

Every sensor in a classical stack comes with a data sheet. A GNSS receiver reports its own accuracy, and a LiDAR manufacturer tells you the range noise at 50 m. When we fuse those sensors in a Kalman filter or a factor graph, that accuracy becomes the measurement covariance R, and the fusion is only as good as R.

A neural network has no data sheet. A visual localizer built from deep features will tell you "you are here" with the same confidence on a clear afternoon and in a snowstorm at night. If we give it a fixed R, the filter either trusts it too much when it is wrong or too little when it is right.

This paper treats "camera + network" as one sensor and learns its data sheet. The data sheet is not one number. It is a function of what the network saw in this particular frame. For anyone building a SLAM or localization stack with learned front ends, this is the practical question: how do I get an honest covariance out of a black box without retraining it? The paper gives one clean recipe, a good way to check whether a covariance is honest, and a table of results that is more mixed than the abstract suggests.

## Before you read

- **Visual localization by image retrieval.** You drive the route once (or several times) and store images with their GPS positions. Later, a new **query** image is compared with the database, and the position of the most similar **reference** image is returned as the answer. There is no 3D map and no pose computation.
- **Keypoints and keypoint matches.** A keypoint is a distinctive pixel location, such as a window corner. SuperPoint detects keypoints, and SuperGlue decides which keypoint in image A is the same physical point as which keypoint in image B, with a **matching score** between 0 and 1. Two images of the same place share many matches.
- **Semantic segmentation.** A network that labels every pixel with a class: road, building, vegetation, car, sky and so on. Here a pretrained DeepLabv3Plus-MobileNet with 19 classes is used as it is.
- **Measurement covariance and Bayesian filters.** A Kalman-type filter alternates between predicting the state with a motion model and correcting it with a measurement. The correction is weighted by the measurement covariance R: small R means "trust this measurement", large R means "mostly ignore it". The sigma point filter (SPF, also called the unscented Kalman filter) assumes the measurement error is one Gaussian. The Gaussian sum filter (GSF) can take a mixture of Gaussians.
- **Gaussian mixture.** A weighted sum of several Gaussians. It can describe "usually within 1 m, occasionally off by 30 m", which a single Gaussian cannot.
- **Gating.** Before using a measurement, check whether it is plausibly close to what the filter predicted. If it is too far, treat it as an outlier and skip it.

## The problem

There are several ways to attach an uncertainty to a visual localizer. The paper positions itself against these.

| Approach | How it gets an uncertainty | Where it falls short |
|---|---|---|
| Constant covariance | One R for all frames, tuned on validation data | Cannot tell a good frame from a bad one |
| Bayesian or multi-modal pose regressors (Kendall and Cipolla; Zangeneh et al.) | The network outputs a pose together with its uncertainty | The paper says both are limited to static scenes and need dense pose annotations |
| Match-count model (Chen et al., the baseline) | A statistical table from the number of keypoint matches to the error, built for each traversal | Needs a lot of data and a separate analysis per traversal; every frame of a traversal shares one model; the match count says nothing about *where* the matches are |

The last row is the direct predecessor from the same lab, and the paper's criticism of it is the motivation for the method. The number of keypoint matches is a reasonable hint: many matches, probably the right place. But it can be misleading. The paper's example is "keypoint matches locking on to the front car or repeated ground textures". Fifty matches on the car driving ahead of you say nothing about where you are, because the car comes with you. Fifty matches on a building facade do.

There is a second problem that only shows up in bad conditions. At night and in snow, the error of the retrieval is not Gaussian. Most frames are fine and a few are wildly wrong, which gives the error distribution a long tail. A single Gaussian that is wide enough for the tail is far too wide for the normal frames.

## Key idea

Keep the localizer. Add a small network that reads the **details** of the keypoint matches and outputs a **mixture** of Gaussians for the position error.

1. **Look at each match, not at the count.** For every keypoint match, the network gets its pixel position in both images, its matching score, and the semantic class it sits on in both images.
2. **Predict a mixture.** The output is K Gaussian components, each with a weight, a lateral and a forward standard deviation, and a correlation. With K = 3 the network can say "70% tight, 25% loose, 5% very loose" for this frame.
3. **Train on real error.** The training signal is the difference between the GPS position of the query and the position the localizer returned. No uncertainty labels are needed.
4. **Make gating mixture-aware.** A standard outlier gate assumes a Gaussian. The paper derives a gate for mixtures, so that heavy-tailed but legitimate measurements are not thrown away.

**An analogy.** You ask a stranger for directions. A fixed covariance is like trusting every stranger equally. The match-count baseline is like trusting those who talk longer. This paper listens to *what* they say: someone who names fixed landmarks ("past the church, left at the bank") deserves more trust than someone who says "follow that red car". And the answer is not a single trust level but a hedged one: "probably right within a block, small chance they are thinking of another town".

Why a mixture and not just a larger Gaussian? A small calculation shows it. Suppose 95% of frames have an error of about 1 m and 5% about 30 m. The single Gaussian with the same variance has σ² = 0.95 × 1 + 0.05 × 900 ≈ 46, so σ ≈ 6.8 m. That is seven times too wide for the normal frames, and a 30 m error is still a 4.4σ event that "should" almost never happen. A two-component mixture describes both groups correctly. (Toy numbers for illustration, not from the paper.)

| | Baseline (Chen et al.) | This paper |
|---|---|---|
| Input to the error model | Number of keypoint matches | Position, score and semantic class of every match |
| Error model | 1D statistical table, one per traversal | Learned network, one for all conditions |
| Shape of the predicted error | One covariance, looked up from the match count | Mixture of K Gaussians, 2D, in the car's lateral/forward frame |
| Reference database | 9 traversals (as reported for the earlier work) | 3 traversals |

## How it works

```flow
1. Retrieve the closest reference image | NetVLAD shortlists candidates, SuperPoint + SuperGlue count matches; the reference with the most matches gives the position measurement.
2. Describe every keypoint match | Seven numbers per match: pixel position in both images, matching score, and a learned scalar for the semantic class in each image.
3. Predict the error mixture | KSE-Net turns the list of matches into K Gaussian components in the car frame.
4. Train with the likelihood | Minimise the negative log-likelihood of the real GPS error under the predicted mixture.
5. Feed a Bayesian filter | Rotate the covariances into the world frame; use them in a sigma point filter or a Gaussian sum filter.
6. Gate outliers | Reject a measurement that is too far from the prediction, with a chi-square test or the mixture version.
```

![Figure 1. The whole workflow. Top left: a query image and the closest reference image. Middle: keypoint matching (left) and semantic segmentation (right) of the pair. Bottom box: the match details and the semantic codes are concatenated into the matrix D_kpm, and KSE-Net outputs σ_x, σ_y, ρ and w for K components. Top right: the filter's predict/update loop; the green box is what enters the update: the reference image's position as the measurement z, and the predicted weights and covariances. (From the paper.)](fig1.jpg)

In Figure 1, follow the blue dashed arrows. The position measurement comes from the reference image, exactly as before. Everything in the grey dashed box at the bottom is new and only produces the uncertainty.

### Step 1: Retrieve the closest reference image

The database X is a set of images I with known GPS positions r(I). For a query image q, the pipeline returns

```
r̂(q) = r( f_closest(q; X) )
```

In words: the predicted position is simply the stored position of the closest database image. "Closest" means the image with the largest number of keypoint matches n_kpm with the query.

Matching the query against every database image with SuperGlue would be too slow. So NetVLAD, which turns an image into one global descriptor vector, first picks the top n candidates (n much smaller than the database size), and SuperPoint + SuperGlue are run only on those. This pipeline comes unchanged from the earlier paper by Chen et al.

One consequence is easy to miss. The measurement can never be more accurate than the spacing of the reference images, and it has no notion of heading. It is a coarse position fix.

### Step 2: Describe every keypoint match

The goal is formally written as predicting the distribution

```
p( r_gt − r̂ | q, f_closest )
```

r_gt is the true position of the query and r̂ the retrieved one. In words: given this particular pair of images, how is the 2D position error distributed?

The pair is summarised by a matrix D_kpm with one row per keypoint match and seven columns:

```
row i = [ x_q, y_q, x_r, y_r, ms, se[class_q], se[class_r] ]
```

- (x_q, y_q): pixel position of the keypoint in the query image.
- (x_r, y_r): pixel position of the matched keypoint in the reference image.
- ms: SuperGlue's matching score, between 0 and 1.
- se[class_q], se[class_r]: a number that encodes the semantic class under the keypoint in the query and in the reference image.

![Figure 1, bottom box enlarged. Left bracket: the five geometric numbers of each match. Middle: the semantic encoding table, one learned scalar per class (terrain, …, car), looked up for the keypoint in the query and in the reference. The two are concatenated into D_kpm and passed to KSE-Net. The orange arrow shows that training gradients flow back into the encoding table. (From the paper.)](fig2.jpg)

The semantic encoding, shown in the middle of Figure 2, is a small design choice worth understanding. The usual way to feed a class to a network is a one-hot vector, here 19 numbers per keypoint per image. Instead, the paper learns a table of 19 scalars, one per class, and gives the network just that one scalar. The table is trained together with the network. Our reading is that the scalar can end up behaving like a "how trustworthy are keypoints on this class" score, but the paper does not show the learned values.

What can the network read from these seven numbers? The pixel positions in both images tell it how the matches are spread across the image and how they moved between the two views. Matches clustered in one small region, or all on the road surface, are weak evidence. The score tells it how sure the matcher was. The class tells it whether a match sits on something permanent or on something that moves or changes with the seasons.

### Step 3: Predict the error mixture with KSE-Net

KSE-Net stands for Keypoint-Semantic-Error-Net. Its structure follows PointNet, a network designed for unordered sets of points.

![Figure 2. KSE-Net. Left: the n × 7 input, one row per keypoint match. Every row goes through the same small MLP with layers of 64, 128 and 1024 units ("shared"). Average pooling squeezes the n × 1024 result into a single 1024-vector. An MLP with 512 and 256 units follows, and four heads output σ_x, σ_y, ρ and w, each with K values. (From the paper.)](fig3.jpg)

Reading Figure 2 from left to right:

1. **Fixed-size input.** The number of matches differs from pair to pair, but the network needs a fixed size. The rows are sorted by matching score from high to low, then cropped or padded with zeros to a fixed length Len. The paper does not give the value of Len.
2. **Shared MLP.** Each row is processed independently by the same multi-layer perceptron (64, 128, 1024). This gives one 1024-dimensional feature per match.
3. **Average pooling.** The features of all matches are averaged into one 1024-vector. Averaging does not depend on the order of the rows, which is the point of the PointNet design.
4. **Heads.** After another MLP (512, 256), four small heads output, for each of the K components: σ_x (lateral), σ_y (forward), the correlation ρ and the weight w.

The outputs define the error distribution:

```
p( r_gt − r̂ ) = Σ_k  w_k · N( r_gt − r̂ | 0, R_k )

R_k = [ σ_x²          ρ·σ_x·σ_y ]
      [ ρ·σ_x·σ_y     σ_y²      ]
```

N( · | 0, R_k) is a 2D Gaussian with zero mean and covariance R_k. In words: the error is drawn from one of K zero-centred ellipses; w_k is how likely each ellipse is, σ_x and σ_y are its half-widths across and along the driving direction, and ρ tilts it. The paper calls σ_x and σ_y "variances", but they enter squared, so they are standard deviations.

Two things to notice. All components are centred at zero error. The model can say "this measurement may be far off" but never "it is probably off to the left". And the ellipse is expressed in the car's frame (lateral, forward), which makes sense: errors along the road and across the road have different causes.

Moving the same mixture to the measurement gives the form the filter needs:

```
p(z) = Σ_k  w_k · N( z | r̂(q), R_k )
```

In words: the measurement is the retrieved position, with a K-component mixture around it.

### Step 4: Train with the likelihood

Training needs query images with ground-truth GPS. For each training query the closest reference is retrieved, D_kpm is built, and the loss is

```
L = − log p( r_gt − r̂ | D_kpm )  +  λ_reg · ‖ φ_KSE ‖²
```

The first term is the negative log-likelihood (NLL): the predicted mixture is evaluated at the error that really occurred. The second is L2 regularization of the network weights φ_KSE. The semantic encoding table is trained by the same loss.

Why NLL gives honest uncertainties: if the network predicts a tight distribution and the real error is large, the density at that error is tiny and the loss is huge. If it predicts a very wide distribution all the time, the density is low everywhere and the loss is also poor. The best score comes from being as tight as the data allows and no tighter.

Settings from the paper: Adam with learning rate 10⁻³, batch size 16, λ_reg = 0.0005, at most 80 epochs. One model is trained on a mix of sunny, snowy and night queries.

### Step 5: Feed a Bayesian filter

The state is

```
s = [ x, y, θ, v, θ̇ ]
```

planar position, heading, speed and yaw rate. The prediction step assumes constant speed and yaw rate with a small process noise. No IMU and no wheel odometry are used. The authors say a better prediction is possible with an IMU and that they keep the model simple on purpose "to keep the focus on the vision based measurements".

The measurement is z = (x, y) plus noise. The predicted covariances are in the car frame, so each is rotated into the world frame with the current heading: R_k(t) = Rot · R_k · Rotᵀ.

Two filters are tried.

- **SPF (sigma point filter).** It needs one Gaussian. Because all mixture components share the same mean, the mixture can be collapsed without changing its mean or covariance:

```
μ = r̂(q)          R = Σ_k  w_k · R_k
```

In words: the collapsed covariance is the weighted average of the component covariances. Example: weights (0.9, 0.1) with forward standard deviations (1 m, 8 m) give a variance of 0.9 × 1 + 0.1 × 64 = 7.3 m², so σ ≈ 2.7 m.

- **GSF (Gaussian sum filter).** It keeps the mixture. The paper notes that it "is more sensitive and involves approximations in the mixture condensation process".

### Step 6: Gate outliers

**Gaussian gate.** The filter computes the innovation, which is the measurement minus what it predicted, and normalises it by the combined uncertainty S = H·Ĉ·Hᵀ + R (predicted state covariance projected to the measurement, plus measurement covariance):

```
d² = innovationᵀ · S⁻¹ · innovation          reject if d² > χ²(ν = 2, α)
```

If everything is Gaussian and the covariances are right, d² follows a chi-square distribution with 2 degrees of freedom. The threshold is the value that d² stays below with probability α: 5.99 for α = 0.95, 7.38 for 0.975 and 9.21 for 0.99. The share 1 − α is the fraction of *good* measurements one accepts to lose. Example: an innovation of 3 m along one axis with S = 1 m² gives d² = 9. It passes at α = 0.99 and is rejected at α = 0.975.

**Gaussian-mixture gate (GM gating).** For a mixture there is no closed-form d². The paper's solution is to look only along the direction of the innovation, d = innovation / ‖innovation‖:

```
p_d(x) = Σ_k  w_k · N( x | dᵀ(μ_k − μ̄), dᵀ Σ_k d )
find β such that the area of p_d above β equals (1 − α) / 2
```

In words: project the 2D mixture onto the line through the innovation, which gives a 1D mixture, and find the distance β beyond which only (1 − α)/2 of the probability lies on that side. This is done numerically, once for the measurement distribution (β_m) and once for the filter's predicted distribution (β_p). The rule is

```
reject if  ‖ innovation ‖ > β_m + β_p
```

Why it matters, with numbers. Toy numbers for illustration, not from the paper. Take a 1D mixture with weights (0.9, 0.1) and standard deviations (1 m, 8 m), and α = 0.99. The collapsed Gaussian has σ ≈ 2.7 m, and its two-sided 99% bound is 2.58 × 2.7 ≈ 7.0 m. The mixture's own bound solves 0.1 × P(x > β | σ = 8) = 0.005, which gives β = 1.645 × 8 ≈ 13.2 m. So a measurement 10 m away is an outlier for the Gaussian gate and a normal member of the wide component for the mixture gate. The Gaussian gate would throw away about one in twenty-five of the measurements that the model itself says are legitimate.

## Worked example

**Part 1. Two frames, two very different weights.** Toy numbers for illustration, not from the paper. The filter currently knows its forward position to about 1 m (variance 1 m²).

| | Sunny frame | Night frame |
|---|---|---|
| What the matches look like | Spread over buildings and poles, high scores | Fewer; many on the road surface and on the tail lights of the car ahead |
| KSE-Net output, weights | (0.90, 0.09, 0.01) | (0.6, 0.3, 0.1) |
| KSE-Net output, forward σ | (0.8, 3, 15) m | (2, 8, 40) m |
| Collapsed forward variance | 0.576 + 0.81 + 2.25 = 3.6 m² (σ ≈ 1.9 m) | 2.4 + 19.2 + 160 = 181.6 m² (σ ≈ 13.5 m) |
| Kalman gain 1 / (1 + R) | 0.22 | 0.0055 |
| Effect of a 5 m innovation | Estimate moves 1.1 m | Estimate moves 3 cm |

The retrieved position is used in both cases. What changes is how hard it pulls. In the night frame the filter almost coasts on its motion model. A constant covariance would have applied the same gain to both frames.

**Part 2. The night column of the paper's results.** Follow one condition through the stages, using the paper's numbers.

| Stage | Night-time error |
|---|---|
| Raw retrieval, average measurement error | 25.596 m |
| Filter with the match-count baseline, no gating | 14.219 m |
| Filter with KSE-Net as a single Gaussian (K = 1), SPF | 14.247 m |
| Filter with KSE-Net as a 3-component mixture, collapsed for the SPF | 2.758 m |
| Same, GSF with 1.0% gating | 2.731 m |

The step from K = 1 to K = 3 is where the improvement happens. A single predicted Gaussian is no better than the baseline at night. The same network trained to output three components, then collapsed back into one Gaussian for the filter, is five times better. Our reading: with three components the network can express the long tail during training, so the collapsed covariance for a bad frame becomes large enough for the filter to ignore it, as in the toy example above.

![Figure 3, night column. Each panel is a histogram, over all night test frames, of the normalized squared error d² on log axes. Red dashed curve: the ideal chi-square shape. Vertical dashed lines: the ideal 65%, 95% and 99% points (2.10, 5.99, 9.21). Colour bands and the small numbers under each panel: where those percentiles really fall. Top two panels (constant covariance, baseline): a tail runs far to the right, to beyond 100. Bottom two (the paper's mixture, collapsed and marginalized): the tail is pulled back close to the ideal curve. (From the paper.)](fig4.jpg)

Figure 3 shows the same thing without a filter. For each test frame the true error is divided by the predicted covariance: d² = (r_gt − r̂)ᵀ R⁻¹ (r_gt − r̂). If the predicted covariances are right, the histogram of d² must follow the red chi-square curve, and 99% of frames must lie below 9.21. For the constant covariance at night, the 99th percentile is beyond 400. For the baseline it is at 114. For the collapsed mixture it is at 6.42.

## Results

**Setup.** Ithaca365 contains repeated drives of one 15 km route in different weather. Three traversals (one sunny, one night, one snowy) form the reference database. Three more, one per condition, are the training queries, and another three are the test queries. Query images are sampled every 1 m (more sparsely on highways), about 10,000 image/GPS pairs per traversal. Only images and GPS are used.

**Uncertainty models compared.** *Constant covariance*: one R tuned on validation data. *Baseline*: the per-traversal match-count model of Chen et al. *GM condensed*: this paper's mixture collapsed to one Gaussian. *GM marginalized*: the mixture itself, evaluated along the direction of the error. *VAPOR*: an uncertainty-aware pose regressor trained on the three reference traversals.

### How well the predicted covariance fits the real error

These are the percentile values printed under the panels of Figure 3. An ideal model gives 2.10 / 5.99 / 9.21. Smaller numbers mean the model is too cautious; larger numbers mean it is overconfident.

| Observed d² at the 65% / 95% / 99% points | Sunny | Night | Snowy |
|---|---|---|---|
| Ideal | 2.10 / 5.99 / 9.21 | 2.10 / 5.99 / 9.21 | 2.10 / 5.99 / 9.21 |
| Constant covariance | 0.769 / 2.27 / 5.57 | 1.34 / 11.7 / > 400 | 1.06 / 3.99 / 21.7 |
| Baseline | 0.967 / 2.72 / 5.61 | 1.07 / 5.25 / 114 | 1.18 / 3.35 / 7.63 |
| GM condensed | 1.93 / 4.70 / 10.3 | 1.15 / 2.87 / 6.42 | 1.97 / 5.61 / 10.2 |
| GM marginalized | 3.85 / 11.0 / 22.1 | 3.14 / 7.46 / 16.8 | 4.14 / 11.4 / 21.9 |

![Figure 3, sunny column. Same layout as the night column. In good conditions no model has a dramatic tail. The top two panels put the 65% and 95% points well left of the ideal lines (too cautious), and the third panel (GM condensed) puts them almost on the lines. (From the paper.)](fig5.jpg)

![Figure 3, snowy column. The constant covariance and the baseline (top two) leave a tail beyond 100. GM condensed (third panel) follows the ideal curve closely and ends near 30. (From the paper.)](fig6.jpg)

- **GM condensed is the best calibrated in sunny and snowy conditions**: 1.93 / 4.70 / 10.3 and 1.97 / 5.61 / 10.2 against the ideal 2.10 / 5.99 / 9.21.
- **At night it removes the tail** (99% point 6.42 instead of 114 or more than 400) and errs on the cautious side.
- **GM marginalized sits at roughly twice the ideal values in sunny and snowy conditions.** The paper does not comment on this. Whether that is real overconfidence or an effect of mapping a 1D percentile onto a 2-degree-of-freedom chi-square axis, we cannot tell from the paper.

### Localization error in the filter

d_err is the average distance between the filter's estimate and ground truth. n_r is the share of measurements rejected by the gate. The average error of the raw retrieval is 2.734 m (sunny), 25.596 m (night) and 5.910 m (snowy). For VAPOR the raw error is 2,718.710 / 2,887.717 / 2,850.384 m.

**No gating: d_err in m**

| Uncertainty model and filter | Sunny | Night | Snowy |
|---|---|---|---|
| VAPOR pose regressor, GSF | 2684.698 | 2876.436 | 2812.506 |
| Baseline | 0.811 | 14.219 | 1.752 |
| K = 1, SPF | 0.672 | 14.247 | 1.493 |
| K = 1, GSF | 0.672 | 13.748 | 1.493 |
| K = 3, SPF | 0.602 | 2.758 | 0.866 |
| K = 3, GSF | 0.727 | 8.813 | 1.597 |

**Gating at 1 − α = 1.0%: d_err in m (n_r in %)**

| Uncertainty model and filter | Sunny | Night | Snowy |
|---|---|---|---|
| Baseline | 0.814 (1.6) | 114.132 (25.2) | 31.632 (16.5) |
| K = 1, SPF | 0.575 (0.2) | 1120.036 (37.2) | 0.800 (0.4) |
| K = 1, SPF + GM gating | 0.573 (0.2) | 25.855 (5.0) | 0.803 (0.3) |
| K = 1, GSF | 0.612 (14.5) | 80.074 (21.1) | 0.834 (6.3) |
| K = 3, SPF | 0.603 (0.1) | 3.101 (1.2) | 1.611 (1.5) |
| K = 3, SPF + GM gating | 0.603 (0.1) | 3.414 (1.4) | 0.865 (0.2) |
| K = 3, GSF | 0.633 (17.6) | 2.731 (4.9) | 1.500 (8.2) |

**Gating at 1 − α = 2.5%: d_err in m (n_r in %)**

| Uncertainty model and filter | Sunny | Night | Snowy |
|---|---|---|---|
| Baseline | 625.179 (30.4) | 126.091 (27.2) | 8149.484 (82.3) |
| K = 1, SPF | 0.578 (0.3) | 221.430 (32.0) | 916.065 (33.0) |
| K = 1, SPF + GM gating | 0.576 (0.2) | 29.807 (8.3) | 0.799 (0.4) |
| K = 1, GSF | 58.773 (35.1) | 47.548 (19.5) | 0.880 (10.1) |
| K = 3, SPF | 0.603 (0.1) | 171.615 (32.2) | 97.361 (24.4) |
| K = 3, SPF + GM gating | 0.603 (0.1) | 89.007 (24.6) | 1.713 (1.6) |
| K = 3, GSF | 36.956 (34.3) | 3.092 (7.9) | 2.639 (13.7) |

### Is the filter's own covariance honest?

"Covariance credibility" is the share of frames in which the true position lies inside the filter's 68.3%, 95.4% and 99.7% bounds. An honest filter scores exactly 68.3 / 95.4 / 99.7.

**No gating: credibility in %**

| Uncertainty model and filter | Sunny | Night | Snowy |
|---|---|---|---|
| VAPOR, GSF | 0.2 / 1.9 / 6.3 | 0.2 / 1.1 / 3.9 | 0.2 / 1.2 / 3.9 |
| Baseline | 56.4 / 86.3 / 94.0 | 55.5 / 79.5 / 86.8 | 50.0 / 81.3 / 92.1 |
| K = 1, SPF | 22.2 / 66.8 / 85.9 | 31.5 / 72.9 / 86.9 | 21.9 / 56.7 / 77.8 |
| K = 1, GSF | 42.0 / 87.5 / 96.5 | 51.6 / 86.6 / 92.9 | 36.0 / 80.3 / 94.0 |
| K = 3, SPF | 25.8 / 66.7 / 85.8 | 58.1 / 87.2 / 94.7 | 28.8 / 63.9 / 81.8 |
| K = 3, GSF | 34.0 / 81.4 / 94.2 | 50.3 / 89.8 / 97.7 | 30.7 / 75.5 / 92.3 |

**Gating at 1.0%: credibility in %**

| Uncertainty model and filter | Sunny | Night | Snowy |
|---|---|---|---|
| Baseline | 57.2 / 87.2 / 94.8 | 48.0 / 66.9 / 72.3 | 42.3 / 69.9 / 79.6 |
| K = 1, SPF | 22.3 / 67.2 / 86.3 | 21.1 / 49.2 / 58.2 | 22.2 / 57.7 / 78.6 |
| K = 1, SPF + GM gating | 22.4 / 67.2 / 86.3 | 30.9 / 73.0 / 87.4 | 22.1 / 57.6 / 78.6 |
| K = 1, GSF | 50.8 / 90.5 / 97.5 | 46.3 / 74.8 / 81.2 | 38.4 / 82.4 / 95.3 |
| K = 3, SPF | 25.8 / 66.7 / 85.8 | 58.4 / 87.1 / 94.5 | 28.6 / 63.2 / 80.9 |
| K = 3, SPF + GM gating | 25.8 / 66.7 / 85.8 | 57.5 / 86.3 / 93.8 | 29.0 / 63.9 / 81.8 |
| K = 3, GSF | 45.6 / 86.4 / 95.7 | 51.3 / 90.4 / 97.7 | 33.6 / 77.2 / 92.9 |

**Gating at 2.5%: credibility in %**

| Uncertainty model and filter | Sunny | Night | Snowy |
|---|---|---|---|
| Baseline | 41.3 / 62.4 / 67.8 | 47.3 / 65.7 / 71.9 | 8.0 / 14.2 / 16.7 |
| K = 1, SPF | 22.3 / 67.2 / 86.3 | 22.9 / 53.1 / 63.2 | 11.9 / 35.5 / 51.1 |
| K = 1, SPF + GM gating | 22.4 / 67.2 / 86.2 | 30.2 / 71.4 / 84.9 | 22.2 / 57.7 / 78.6 |
| K = 1, GSF | 42.9 / 74.0 / 82.9 | 48.8 / 79.2 / 84.9 | 39.4 / 82.9 / 95.3 |
| K = 3, SPF | 25.8 / 66.7 / 85.8 | 35.9 / 56.9 / 62.5 | 20.3 / 47.2 / 62.1 |
| K = 3, SPF + GM gating | 25.8 / 66.7 / 85.8 | 39.6 / 62.1 / 68.0 | 28.6 / 63.0 / 80.8 |
| K = 3, GSF | 41.5 / 75.0 / 84.8 | 51.2 / 90.4 / 97.5 | 34.5 / 77.2 / 92.2 |

How to read these numbers:

- **Night is the headline.** Without gating, the K = 3 mixture with the SPF brings the error from 14.219 m to 2.758 m, and its credibility (58.1 / 87.2 / 94.7) is closer to the ideal than the baseline's (55.5 / 79.5 / 86.8).
- **Sunny and snowy improve in error but not in credibility.** The error drops (0.811 → 0.602 m and 1.752 → 0.866 m), but with the SPF only 25.8% and 28.8% of frames fall inside the 1-sigma bound, where 68.3% should. The baseline scores 56.4% and 50.0%. The filter built on the new model is more accurate and at the same time more overconfident. The paper's discussion covers only the night case. Our reading: consecutive frames often match the same reference image, so their errors are correlated, while a Kalman filter assumes independent errors and shrinks its covariance too fast.
- **The pose regressor is unusable here.** VAPOR's errors are near 2.7–2.9 km on a 15 km route. The paper attributes this to "scene sparsity and ambiguity" with only three training traversals.
- **The SPF with a collapsed mixture beats the GSF without gating** (K = 3: 0.602 vs 0.727, 2.758 vs 8.813, 0.866 vs 1.597 m). The paper states this directly: a mixture is needed to model the error, but the GSF "is not necessarily needed" to use it.
- **Gating is dangerous.** Several cells explode: 1,120 m, 8,149 m. In those cells n_r is also large (37.2%, 82.3%). The mechanism is a spiral: the filter rejects a few good measurements, drifts on its motion model, then finds every later measurement implausible and rejects those too.
- **GM gating prevents most of these spirals.** For K = 1 at night it brings 1,120.036 m down to 25.855 m, and for snowy at 2.5% it brings 916.065 m down to 0.799 m. It does not fix everything: K = 3 at night with 2.5% still ends at 89.007 m, and at 1.0% it is slightly worse than the Gaussian gate (3.414 vs 3.101 m).
- **Fewer reference traversals.** The paper notes that the earlier work used 9 traversals as databases and that a "similar scale of errors" is reached here with 3.

## Limitations

- **The error model is zero-mean.** All components are centred on the retrieved position. If retrieval picks a similar-looking place 200 m away, the model can only answer with a huge covariance. It cannot say "the true position is probably at this other place".
- **One route.** Training and test queries are different traversals of the same 15 km. The network may have learned which places on this route are hard. Nothing is tested on a new route or city.
- **No ablation of the central design.** The title says "semantic and feature guided", but there is no experiment without the semantic columns, none with one-hot encoding, and K is only 1 or 3. We do not know how much the semantics contribute.
- **Filter credibility is far from nominal in two of three conditions** and worse than the baseline's, as discussed above.
- **The filter has no odometry.** A constant-velocity model without IMU or wheel speed makes the result depend heavily on the vision measurement. On a real car with odometry, the gains and the gating failures would both look different.
- **Gating needs a per-condition choice.** No single gate setting is best or even safe across all conditions.
- **Position only, and coarse.** No heading, and an error of 0.6 m at best.
- **Missing details.** Len, the n of the shortlist, run time, and how GPS error itself is treated are not given. "Light-weight" is not quantified. The contributions mention rain, but the experiments use sunny, night and snowy traversals.

## Questions you might have

**Q. If the mixture is collapsed into one Gaussian for the SPF anyway, why predict a mixture?**
Because of what happens in training. A network that must output one Gaussian has to choose between fitting the many good frames and covering the few terrible ones. With three components it can fit both, and the collapsed covariance then becomes large exactly on the frames that look risky. The results support this: at night, K = 1 gives 14.247 m and K = 3 gives 2.758 m with the same filter.

**Q. Why not simply train the localizer to output its own uncertainty?**
The paper's stated goal is not to touch the base pipeline, so the method "can be added on" to other feature-based localizers. It also argues that end-to-end uncertainty-aware regressors are limited to static scenes and need dense pose labels. The one it tested was off by kilometres on this data.

**Q. How do I know whether a predicted covariance is any good?**
Use the test of Figure 3. On data with ground truth, compute d² = errorᵀ R⁻¹ error for every frame and compare its histogram with the chi-square distribution with as many degrees of freedom as the measurement has dimensions. In 2D, 65% of frames should be below 2.10, 95% below 5.99 and 99% below 9.21. A long right tail means overconfidence on the frames that matter most.

**Q. Does the model detect that retrieval returned a completely wrong place?**
Only indirectly. It can predict a very wide distribution for that frame, which makes the filter ignore it, and the gate can reject it. It cannot point to the right place, because every component is centred on the retrieved position.

**Q. What exactly does the semantic class add?**
The motivation is that matches on moving or changing objects, like the car in front, carry no location information, and the class lets the network discount them. That is the paper's argument. There is no ablation that isolates the effect.

**Q. What would I need to reproduce this?**
A route driven several times with a camera and good GPS, pretrained NetVLAD, SuperPoint, SuperGlue and DeepLabv3Plus-MobileNet, and the small KSE-Net trained with the settings in Step 4. The paper does not mention released code, and Len is not given.

## Practical lens

**Where it fits a parking stack.** The transferable part is not image retrieval; it is the pattern "treat sensor + network as one sensor and learn its covariance from the internals of each measurement". A parking stack has several measurements of that kind: a slot or line detector on AVM images, a visual or LiDAR relocalization against a garage map, a scan-matching result. Each has internals that correlate with its error: the number of inliers, where they are in the image, the residual, and what they lie on. AVM SLAM with weighted GICP (Sensors 2023) already down-weights points by expected distortion with a hand-made rule. KSE-Net is the learned, per-measurement version of that idea. The semantic cue also has a direct garage analogue: a match on a pillar or a painted line is permanent, and a match on a parked car will be gone tomorrow.

**What would break on a real car.**

- **Ground truth.** Training needs the true error of every training frame. Outdoors that is GPS. In a garage it would take a LiDAR-SLAM or surveyed reference.
- **Accuracy class.** Retrieval gives a position to roughly a metre and no heading. That is a global relocalization prior, not something to park with.
- **Repetitive structure.** In a garage, the typical failure is matching the right-looking pillar in the wrong aisle. That error is not zero-mean and wide; it is a second, sharp mode somewhere else. This model cannot represent it.
- **Image domain.** The segmentation network is used as pretrained on forward-facing road scenes. Fisheye or AVM top-view images would need their own classes and model.
- **Gating.** The table shows how easily a gate makes a filter diverge. With wheel odometry the prediction would be much better than constant velocity, which helps, but the choice of gate still has to be validated per environment.

**What you could try in a week.** Run the Figure 3 diagnostic on one of the stack's own measurement sources. Take logs with a trusted reference trajectory, compute d² for every measurement with the R currently in use, and plot the histogram against chi-square. That alone tells whether the covariances are honest and whether the tail is heavy. If it is, fit a very small model (inlier count, mean residual, share of matches on vehicles → a two-component mixture) with the NLL loss and re-plot.

**Paper opportunity.** A learned measurement-error model for garage localization in which the mixture components are *not* all centred on the measurement: one component at the measured pose and others at the aliased poses one pillar spacing or one aisle away. Feeding that to a Gaussian sum filter or to a factor graph with multi-modal factors would address the failure this paper cannot express, and it sits exactly between parking planning and robust SLAM.

## Key terms

- **Image-retrieval localization**: returning the stored position of the database image most similar to the query.
- **Keypoint match**: a pair of pixels, one in each image, judged to show the same physical point; it comes with a matching score.
- **Sensor error model**: a function that gives the error distribution of a sensor under given conditions; here it is learned and conditioned on one image pair.
- **Gaussian mixture**: a weighted sum of Gaussians; used here to model errors with a long tail.
- **Negative log-likelihood (NLL)**: the training loss that rewards distributions which assign high density to the errors that really occurred.
- **Normalized error squared (d²)**: errorᵀ R⁻¹ error; follows a chi-square distribution when the covariance R is correct.
- **SPF / GSF**: sigma point (unscented Kalman) filter, which assumes Gaussian measurement noise / Gaussian sum filter, which accepts a mixture.
- **Gating**: rejecting a measurement whose innovation is too large to be plausible.
- **Covariance credibility**: how often the true state falls inside the filter's stated confidence bounds.
