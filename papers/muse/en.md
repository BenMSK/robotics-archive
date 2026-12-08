> **TL;DR** MUSE is a small learned add-on for any visual or visual–inertial odometry. It watches the last 100 frames of camera features, IMU data and the odometry's own poses, and predicts two things: a correction for the pose and a full 6×6 covariance. On EuRoC it cuts the error of VINS-Fusion by 45.7% (0.164 → 0.089 m) and gives better-calibrated uncertainty than earlier learned methods, in under 3 ms per window.

| At a glance | |
|---|---|
| **Task** | Say how wrong a VO/VIO pose is (its bias and its uncertainty), without touching the estimator |
| **Input → output** | A 100-frame window of stereo images, 200 Hz IMU data and the odometry's poses (plus its covariance if it has one) → for every frame, a 6-number error mean μ and a 6×6 covariance Σ |
| **Core idea** | Encode the three streams, put all tokens in one sequence, let a Mamba state-space model read it, and predict a non-zero-mean Gaussian on the pose error |
| **Tested on** | EuRoC Machine Hall (train MH 01–04, test MH 05) with VINS-Fusion, MSCKF, ORB-SLAM3 and DPVO; the new UnCal-Flight drone dataset (145 flights) with ZED's built-in VO |
| **Headline result** | VINS-Fusion RMSE 0.164 → 0.089 m; calibration error (ENCE) 0.300 vs 0.497 for the empirical covariance and 0.704 for D-DICE; under 3 ms per window |
| **Code** | Code and dataset released at github.com/hungdche/MUSE |

## Why this paper

A localization system that says "I am here" is only half useful. The planner also needs "and I am sure to within 5 cm" or "and right now I could be 40 cm off". Classical estimators do output a covariance, but it is often wrong in exactly the moments that matter: a blurred image, a dropped IMU packet, a sudden jump.

![Figure 1. The paper's summary. Left: the inputs (camera sequence, IMU sequence, VIO poses). Middle: on one EuRoC flight, the VIO estimate (orange) drifts away from ground truth (green); MUSE's corrected poses (blue) stay close, inside a predicted covariance band (light blue). Right: calibration error (ENCE, lower is better) and position error (RMSE in m, lower is better) for VINS-Fusion on EuRoC; MUSE (green bars) is lowest in both. (From the paper.)](fig1.jpg)

Most uncertainty methods we read compute it from geometry (a Hessian, a particle cloud). MUSE takes the opposite route and **learns** it from data, as a plug-in beside an estimator you do not want to touch. That is attractive for a lab with a working SLAM stack and many logged drives. The paper also shows what learned uncertainty is good at (sensor glitches that geometry cannot see) and where it is fragile (it only knows the conditions it was trained on). It is short and clean, so it doubles as a good introduction to how calibration is measured.

## Before you read

- **VO and VIO.** Visual odometry estimates the camera's motion from images; visual–inertial odometry adds an IMU. Both integrate small motions, so errors accumulate as drift. Examples here: VINS-Fusion and ORB-SLAM3 (optimization-based), MSCKF (a Kalman filter), DPVO (a learned VO).
- **Heteroscedastic.** The size of the error changes with conditions. Good texture and smooth motion give small errors; blur, darkness or a fast turn give large ones. One fixed covariance is then too large when things are easy and too small when they are hard.
- **Calibrated.** Predicted uncertainty matches actual error. If the model says σ = 10 cm for a group of frames, the real errors of that group should have an RMS near 10 cm. An RMS of 15 cm means the model is overconfident; 5 cm means it is too cautious.
- **The Lie algebra se(3).** A pose error is a rotation plus a translation, which is awkward to predict directly because a rotation matrix must stay orthonormal. The logarithm map turns it into a plain vector of six numbers, ξ (three for rotation, three for translation); the exponential map turns ξ back into a pose. A Gaussian is easy to define on those six numbers.
- **State-space models and Mamba.** A sequence model reads a long list of tokens. A Transformer compares every token with every other one, so its cost grows with the square of the length. A state-space model keeps a hidden state that it updates token by token, so the cost grows linearly. Mamba makes that update depend on the input ("selective"), so it learns which inputs to keep and which to forget.

## The problem

| Approach | Where the uncertainty comes from | Where it fails |
|---|---|---|
| Filter-based VIO (MSCKF) | The filter propagates a covariance | Linearization errors, model mismatch and drift make it inconsistent: over- or under-confident |
| Optimization-based (VINS-Fusion, ORB-SLAM3) | Computed afterwards from the final solution | Local and poorly calibrated |
| Learned VO (DeepVO, TartanVO, DPVO) | The network | Accurate but overconfident, worst under distribution shift |
| Learned uncertainty from images (DICE, D-DICE, DPC-Net) | A CNN looks at the current image and predicts an error distribution or a correction | One instant and one sensor only |

The last row is the direct competition, and the paper's argument against it is Figure 2.

![Figure 2. Why one image is not enough. Left: the VIO estimate (green dashes) leaves the ground truth (red) twice. Blue box: the image is fine, but IMU data dropped out (the gap in the signal). Purple box: the IMU is fine, but the image is blurred. (From the paper.)](fig2.jpg)

The warning sign can be in the image (blur, darkness), in the IMU (missing samples, spikes), or in the odometry itself (a sharp jump that disagrees with the IMU). An image-only model sees one of the three, and without history it cannot notice that something **changed**.

![Figure 3. Three kinds of learned uncertainty. Left: zero-mean methods put an ellipse around the estimated pose. Middle: non-zero-mean methods also shift the pose, still from one camera frame. Right: MUSE reads a sequence of sensor data and poses, shifts every pose and lets the uncertainty grow or shrink over time. The check marks list what each handles: multiple sensors, pose correction, uncertainty that changes with conditions. (From the paper.)](fig3.jpg)

## Key idea

Treat the odometry as a black box. Model its error as a Gaussian with a **non-zero mean**, ξ ~ N(μ, Σ), and let a sequence model predict μ and Σ for every frame of a 100-frame window from three streams: images, IMU and the odometry's own output.

- The **mean μ** is the predictable part of the error, the bias. Applying it corrects the pose.
- The **covariance Σ** is what remains unpredictable. A planner can consume it.

**An analogy.** Think of the blue dot and the circle around it in a phone's map app. MUSE is an assistant who has watched the last few seconds of camera, motion sensor and dot movement. It nudges the dot ("in situations like this the estimate lags a little to the left") and resizes the circle ("the image just went dark, make it bigger"). An assistant who is shown a single photo can do neither well.

| | Image-only learned UQ | MUSE |
|---|---|---|
| Input | The current image or image pair | 100 frames of images, IMU and odometry |
| Sensors | Camera | Camera, IMU, odometry; more can be added |
| Time | One instant | Sequence, so changes are visible |
| Output | Covariance, sometimes a correction | Correction and covariance for every frame |
| Estimator | Treated as a black box | Treated as a black box, but its poses are an input |

## How it works

```flow
1. Define the error | Ground truth times the inverse of the estimate, written as six numbers ξ, measured from the window's first pose.
2. Collect a window | The last T = 100 poses, the stereo images, and the 200 Hz IMU samples between consecutive poses.
3. Encode each stream | Frozen SuperPoint + MLP (256-d), frozen RoNIN + MLP (128-d), one linear layer for the odometry (128-d).
4. Concatenate and run Mamba | All tokens go into one sequence; four Mamba blocks relate them over time and across sensors.
5. Decode μ and Σ | One MLP gives the 6 numbers of μ (plus a skip from the raw odometry), another gives 21 numbers that build Σ.
6. Train | A geodesic + smoothness loss for μ and a negative log-likelihood for Σ, against motion-capture ground truth.
7. Use | Corrected pose = exp(μ) · estimate, and Σ is its uncertainty. Under 3 ms per window.
```

![Figure 4. The MUSE architecture. Three streams (camera sequence, IMU sequence, estimated poses) go through their own encoders (E_image, E_imu, E_odom), the first two followed by a linear projection. The outputs are concatenated, pass through the Mamba module and the decoder D. The line at the bottom is the skip connection from the raw poses to the output. On the right: the raw odometry (grey dashes), the corrected trajectory (red dashes) and its covariance (pink band), which widens as the window goes on. (From the paper.)](fig4.jpg)

### Step 1: Define the error

With ground-truth pose T_gt,i and the odometry's estimate T̂ᵢ at frame i (both rigid-body poses in SE(3)), the error is

```
T_err,i = T_gt,i · T̂ᵢ⁻¹                 (Eq. 1)
ξᵢ = log(T_err,i)  ∈ ℝ⁶
```

In words: the error is the rigid motion that takes the estimate onto the truth. Predicting a 4 × 4 pose matrix directly is unstable because its rotation part must stay orthonormal, so the error is mapped to its six-number form ξ with the logarithm. Both trajectories are assumed to start from the same pose (T_gt,0 = T̂₀), so ξ is the drift accumulated since the start of the window. That is why, in Figure 4, the uncertainty band is thin at the start and widens later.

MUSE models this error as a Gaussian with a mean, following D-DICE:

```
ξᵢ ~ N(μᵢ, Σᵢ),   μᵢ ∈ ℝ⁶,  Σᵢ ∈ ℝ⁶ˣ⁶   (Eq. 2)
```

and corrects the pose with the mean:

```
T̂′ᵢ = exp(μᵢ) · T̂ᵢ                      (Eq. 3)
T′_err,i = T_gt,i · T̂′ᵢ⁻¹ = T_err,i · exp(−μᵢ)   (Eq. 4)
ξ′ᵢ ~ N(0, Σᵢ)  (approximately)          (Eq. 5)
```

In words: move the estimate by the predicted bias. To first order (the Baker–Campbell–Hausdorff approximation, which says exp(a)·exp(b) ≈ exp(a + b) when both are small), the remaining error is ξ − μ, so it has zero mean and the same covariance Σ. A tiny example: if the window's drift at frame 100 is ξ = 30 cm forward and MUSE predicts μ = 25 cm forward with σ = 6 cm, the corrected pose is 5 cm off, and "± 6 cm" is an honest description of it. For errors of a few centimetres and milliradians, the approximation is very good.

The problem MUSE solves is then one function:

```
μ₀:T , Σ₀:T = f_θ( Z_T , T̂₀:T )          (Eq. 6)
```

Z_T is the stream of sensor observations (images and IMU) and T̂₀:T the odometry's poses over the window; f_θ is the network.

### Step 2: Collect a window

A window is T = 100 consecutive odometry poses. With them come the stereo images (converted from RGB to grayscale) and the IMU samples (linear acceleration and angular velocity), resampled at 200 Hz and cut into chunks at the timestamps of successive poses. So each pose interval gets one image (pair) and one IMU chunk. If the estimator also provides a 6 × 6 covariance for each pose, as MSCKF does, it is fed in with the pose.

At EuRoC's 20 Hz camera rate a window is about 5 s of flight; at the 15 Hz of UnCal-Flight, about 6.7 s (our arithmetic; the paper states only T = 100 and the sensor rates).

### Step 3: Encode each stream

Each stream gets its own encoder:

| Stream | Encoder | Trained? | Feature size |
|---|---|---|---|
| Camera | SuperPoint (a keypoint detector/descriptor network) + small MLP | SuperPoint frozen, MLP trained | d_image = 256 |
| IMU | RoNIN (a network for inertial navigation) + small MLP | RoNIN frozen, MLP trained | d_imu = 128 |
| Odometry | One fully connected layer on the pose (and covariance) | Trained | d_odom = 128 |

Freezing the two big encoders keeps training cheap. Why these two? SuperPoint was trained to find and describe keypoints, so its features should say something about texture, blur and darkness: exactly the things that make visual tracking fail (our reading). RoNIN was trained to turn IMU data into motion, so its features should reflect how the platform is moving and whether the signal looks normal.

### Step 4: Concatenate and run Mamba

The three token lists are placed one after another along the **sequence** dimension:

```
f_input = E_image(Z_image) ⊕ E_imu(Z_imu) ⊕ E_odom(T̂₀:T)      (Eq. 7)
```

where ⊕ means "append to the sequence", not "stack side by side". The streams do not have to share a rate or be synchronized; the sequence model learns which tokens relate to which. (The paper does not say how tokens of width 256 and 128 end up in one sequence, or which output tokens are read out as the 100 per-frame predictions. Our guess is a projection to a common width and a read-out at the odometry tokens; this is not stated.)

The sequence goes through N = 4 Mamba blocks, chosen as a balance between efficiency and performance. Each block is: a small linear layer, a 1D convolution, a SiLU activation, the selective state-space layer (SSM), and another small linear layer. A parallel branch (a linear layer and SiLU) is multiplied element-wise with the SSM output, a gating trick borrowed from gMLP.

What the SSM does, in the standard Mamba form (background, not written out in this paper): it keeps a hidden state h and, for each token x_t, updates

```
h_t = Ā_t · h_{t−1} + B̄_t · x_t
y_t = C_t · h_t
```

Ā, B̄ and C are computed from the current token, which is the "selective" part: a token that matters (an IMU gap, a dark frame) can write strongly into the state, and an uninformative one can be mostly ignored. The cost is linear in the sequence length, which is why a window of a few hundred tokens runs in under 3 ms.

### Step 5: Decode μ and Σ

Two MLP decoders read the Mamba output. The first predicts the 6 numbers of μᵢ. A skip connection takes the raw odometry, passes it through a shallow MLP of width 6 and adds it to this mean. The second decoder predicts 21 numbers per frame that build the covariance.

**A valid covariance by construction.** A 6 × 6 covariance must be symmetric and positive definite. Predicting 36 free numbers would violate that and make training unstable, so the decoder predicts 6 numbers d and 15 numbers l and builds

```
Σᵢ = Lᵢ · Dᵢ · Lᵢᵀ = trilu(lᵢ) · diag(exp(dᵢ)) · trilu(lᵢ)ᵀ      (Eq. 8)
```

trilu(l) is a lower-triangular matrix with ones on the diagonal and the 15 values of l below it; diag(exp(d)) is a diagonal matrix with positive entries. In words: the exponential makes the diagonal positive, and the product L·D·Lᵀ (an LDL decomposition) is then always a valid covariance, with a unique decomposition.

A 2 × 2 toy version (our numbers): d = (0, ln 4) gives D = diag(1, 4); l = 0.5 gives L = [[1, 0], [0.5, 1]]. Then Σ = [[1, 0.5], [0.5, 4.25]]. Its determinant is 4.25 − 0.25 = 4 = 1 × 4, positive, whatever values the network outputs. The off-diagonal 0.5 says the two error components are correlated. In 6-D, such correlations matter: a yaw error and a sideways position error usually grow together.

### Step 6: Train

There are two losses. The authors found that optimizing them separately is more stable than jointly, although the paper also writes the total as one sum, L = L_geo + L_nll, optimized with AdamW.

**Mean (bias) loss.** Following DPC-Net, the corrected estimate should be close to ground truth in geodesic distance:

```
L_geo = 1/(2T) · Σᵢ ( ‖log(exp(ξ̂ᵢ) · T_gt,i⁻¹)‖²_P − ‖log(T_gt,i⁻¹)‖²_P ) + λ_s · L_s      (Eq. 9)
```

ξ̂ᵢ is the network's predicted error, ‖v‖²_P = vᵀ·P·v with an empirical weighting matrix P (which balances rotation against translation), and L_s is a smoothness penalty: the frame-to-frame change of the corrected trajectory should match the frame-to-frame change of ground truth, so the correction does not jitter. λ_s = 100. As printed, Eq. 9 looks garbled (the estimate T̂ᵢ does not appear, and the second term does not depend on the network). Our reading is that the intended loss is the P-weighted squared distance between the corrected pose exp(ξ̂ᵢ)·T̂ᵢ and T_gt,i.

**Covariance loss.** The negative log-likelihood of the observed error under the predicted Gaussian:

```
L_nll = Σᵢ − log p( ξᵢ | μᵢ, Σᵢ )        (Eq. 10)
      = Σᵢ [ ½ (ξᵢ − μᵢ)ᵀ Σᵢ⁻¹ (ξᵢ − μᵢ) + ½ log det Σᵢ ] + constant
```

(The second line is the standard Gaussian form; the paper writes only the first.) The first term punishes an ellipse that is too small for the error; the second punishes an ellipse that is needlessly large. A 1-D example (ours): the error is 10 cm. With σ = 1 cm the loss is ½ · 10² + ln 1 = 50. With σ = 10 cm it is ½ · 1 + ln 10 ≈ 2.8. With σ = 100 cm it is ½ · 0.01 + ln 100 ≈ 4.6. The minimum is exactly at σ = 10 cm, the size of the error. That is why NLL training produces calibrated covariances, if the training data look like the test data.

**Settings.** Learning rate 1e-6 for the mean and 1e-4 for the covariance; effective batch 128 (32 per GPU on four NVIDIA RTX 6000 GPUs); about one hour of training. The last decoder layer and the skip MLP are zero-initialized, so training starts from "no correction" and the network only learns to move the pose where the data say it should.

### Step 7: Use

At run time MUSE reads the latest 100-frame window and outputs, for every frame, μ and Σ. The corrected pose is exp(μ)·T̂; Σ is its uncertainty. A full window with all three modalities takes under 3 ms on one RTX 6000.

There are two modes. For estimators that are already accurate (ORB-SLAM3, DPVO on EuRoC), a **zero-mean** variant outputs only Σ and leaves the pose alone. For weaker estimators or hard conditions, the **non-zero-mean** variant also corrects the pose.

## Worked example

**Part 1. Computing ENCE by hand.** Toy numbers for illustration, not from the paper. The paper's calibration metric, ENCE (expected normalized calibration error), works like this. For each sample t, the predicted uncertainty is one number, u_t = √tr(Σ_t) (the square root of the sum of the six variances). The samples are split into M equal-sized bins (normally after sorting by u). In each bin j:

```
RMV(j)  = √( mean of u_t² over the bin )              predicted spread
RMSE(j) = √( mean of ‖ξ_t − μ_t‖² over the bin )      actual spread
ENCE    = (1/M) · Σⱼ |RMSE(j) − RMV(j)| / RMV(j)
```

| Bin | Predicted RMV | Actual RMSE | Relative gap |
|---|---|---|---|
| Easy frames | 2 cm | 2.2 cm | 0.10 |
| Medium frames | 5 cm | 6 cm | 0.20 |
| Hard frames (blur) | 10 cm | 15 cm | 0.50 |

ENCE is the mean of the last column: (0.10 + 0.20 + 0.50) / 3 = 0.27. Zero is perfect. This model is fine on easy frames and overconfident on hard ones, which is the typical failure. A constant covariance would put all frames in one bin and hide the difference. To make heteroscedasticity visible, the paper computes the metrics over overlapping 100-frame chunks rather than frame by frame.

The second metric, **log-likelihood (LL)**, is the average log-probability of the actual errors under the predicted Gaussians, so higher is better. Unlike ENCE it also rewards a covariance whose shape (the correlations, the direction of the ellipse) matches the errors.

**Part 2. EuRoC MH 05 from the paper.** A drone flies through a dark machine hall; VINS-Fusion is the odometry. Figure 6 has two halves, each zooming into two moments where the VIO drifts.

![Figure 6, left half. Left: top view of the trajectory. Blue = ground truth, black dashes = VIO output, red = MUSE, green = D-DICE, light blue = DPC-Net. Two circles zoom into places where the VIO drifts. Right: the inputs at those moments (yellow and purple frames): gyroscope and accelerometer signals above, the camera images below; both images are dark. (From the paper.)](fig5.jpg)

![Figure 6, right half. Another part of the same flight. In the zoomed circles, D-DICE (green) zigzags around the VIO line while MUSE (red) runs closer to the ground truth (blue). In the orange frame the gyroscope shows a sharp swing; in the grey frame both a gyro swing and a cluttered view. (From the paper.)](fig6.jpg)

| Step | What happens |
|---|---|
| Input | At the framed moments the images are dark or cluttered and the gyroscope signal swings |
| VIO | The black dashed line moves away from the blue ground truth in the zoomed circles |
| Image-only methods | D-DICE (green) and DPC-Net (light blue) stay with the VIO line or zigzag around it |
| MUSE | The red line lies closest to the blue one |
| The paper's explanation | MUSE sees the inertial and odometry signals as well, so it can detect and correct the drift |

In numbers, over the whole sequence: translation RMSE 0.164 m raw, 0.161 m with D-DICE, 0.162 m with DPC-Net and 0.089 m with MUSE; rotation error 0.014, 0.020, 0.012 and 0.009 rad.

**Part 3. One window, end to end.** Toy numbers for illustration, not from the paper. A 100-frame window starts at frame 0 with zero error. Around frame 60 the camera passes a dark wall and the gyroscope swings.

| Frames | What MUSE sees | Predicted μ (forward) | Predicted σ (forward) | Actual error |
|---|---|---|---|---|
| 0–40 | Textured images, smooth IMU, smooth odometry | ≈ 0 | 1–2 cm, growing slowly | 1 cm |
| 60 | Dark image tokens, a gyro spike, an odometry jump that the IMU does not confirm | 8 cm | 5 cm | 9 cm |
| 100 | Normal again, but the drift is baked in | 25 cm | 6 cm | 30 cm |

After correction the frame-100 pose is 5 cm off, inside its 6 cm σ. Without MUSE the planner would see a pose 30 cm off with whatever covariance VINS-Fusion reports.

## Results

**Setup.** EuRoC Machine Hall: train on MH 01–04, test on MH 05, with four estimators (VINS-Fusion, MSCKF, ORB-SLAM3, DPVO). UnCal-Flight is the authors' new dataset: 145 drone flights in a 3 × 5 × 7 m Vicon arena with a ZED 2i stereo camera (RGB at 15 Hz), an IMU (200 Hz) and ground truth at 100 Hz, flown at different speeds and with dynamic yaw motions, under changing light and with a person walking in and out of view. Its odometry is the ZED camera's proprietary built-in VO ("ZED-VO").

![Figure 5. The UnCal-Flight dataset: the drone, the netted arena, and the flown shapes in 2D (rectangle, line, circle, figure 8, clover, complex) and 3D (3D line, vertical figure 8, 3D figure 8, spiral). The two shapes in red frames ("Complex" and "3D Fig 8") are held out for evaluation. (From the paper.)](fig7.jpg)

**Baselines.** DICE (a CNN predicting a zero-mean covariance from images, re-implemented on 48 × 64 images), D-DICE (also predicts a correction, 80 × 128 images) and DPC-Net (predicts a correction only, no covariance, 80 × 128). In the zero-mean setting there is also an **empirical** covariance: the filter's own for MSCKF, and for the others a Gaussian fitted at each time step of the chunk across all chunks. Since drift grows within a chunk, that baseline already captures "error grows with time"; the paper calls it "quite competitive".

**Metrics.** Translation RMSE (m) and rotation error GEO (rad, the angle of R_est·R_gtᵀ: arccos((tr(R_est·R_gtᵀ) − 1)/2)) for the pose; ENCE (lower is better) and LL (higher is better) for the uncertainty.

**Table I. Pose correction on EuRoC (RMSE m / GEO rad)**

| Odometry | Raw | D-DICE | DPC-Net | MUSE |
|---|---|---|---|---|
| VINS-Fusion | 0.164 / 0.014 | 0.161 / 0.020 | 0.162 / 0.012 | **0.089 / 0.009** |
| MSCKF | 0.063 / 0.008 | 0.066 / 0.010 | 0.063 / 0.008 | **0.062** / 0.008 |
| ORB-SLAM3 | 0.027 / 0.002 | 0.032 / 0.010 | 0.027 / 0.002 | 0.028 / 0.002 |
| DPVO | 0.048 / 0.005 | 0.070 / 0.020 | 0.048 / 0.005 | 0.048 / 0.005 |

**Table II (a). Calibration on EuRoC, zero-mean setting (LL / ENCE)**

| Odometry | Empirical | DICE | D-DICE | MUSE |
|---|---|---|---|---|
| VINS-Fusion | 36.26 / 0.497 | 26.11 / 0.765 | 21.74 / 0.704 | **37.95 / 0.300** |
| MSCKF | 25.08 / 0.904 | 33.54 / 0.439 | 28.34 / 0.611 | **44.33 / 0.138** |
| ORB-SLAM3 | 57.03 / **0.080** | 44.97 / 0.432 | 38.08 / 0.561 | 57.03 / 0.097 |
| DPVO | 48.92 / 0.135 | 37.00 / 0.473 | 31.14 / 0.601 | **49.09 / 0.123** |

**Table II (b). Calibration on EuRoC, non-zero-mean setting (LL / ENCE)**

| Odometry | D-DICE | MUSE |
|---|---|---|
| VINS-Fusion | 21.33 / 0.331 | **40.46 / 0.278** |
| MSCKF | 28.69 / 0.500 | **43.51 / 0.145** |
| ORB-SLAM3 | 31.46 / 0.639 | **54.83 / 0.087** |
| DPVO | 24.06 / 0.646 | **49.06 / 0.239** |

**Table III. UnCal-Flight (RMSE m / GEO rad / LL / ENCE)**

| Method | Constant yaw | Yaw forward |
|---|---|---|
| Raw ZED-VO | 0.045 / 0.022 / – / – | 0.065 / 0.042 / – / – |
| D-DICE | 0.044 / 0.022 / 24.36 / 0.631 | 0.062 / 0.042 / 22.13 / 0.522 |
| DPC-Net | 0.045 / 0.022 / – / – | 0.059 / 0.041 / – / – |
| MUSE | **0.035** / 0.022 / **32.00 / 0.421** | **0.040 / 0.033 / 29.46 / 0.379** |

![Figure 7, two of ten panels. Two UnCal-Flight segments seen from above (axes in m). Blue = ground truth, black dashes = VO output, red = MUSE with its 1σ ellipses, green = D-DICE with its 1σ ellipses. The green line is jagged and its ellipses are large and stretched; the red line is smooth, closer to blue, and its ellipses are tighter. (From the paper.)](fig8.jpg)

![Figure 7, two more panels. Left: a curve where both corrections follow the bend, but the D-DICE line wobbles. Right: an almost straight segment where MUSE's ellipses grow toward the end of the window, as drift accumulates, while D-DICE's stay similar in size throughout. (From the paper.)](fig9.jpg)

**Table IV. Which input matters (UnCal-Flight, yaw forward)**

| Inputs | RMSE m / GEO rad | LL / ENCE |
|---|---|---|
| Camera | 0.061 / 0.043 | 26.13 / 0.677 |
| Camera + IMU | 0.058 / 0.043 | 25.62 / 0.628 |
| Camera + odometry | 0.050 / 0.038 | 26.25 / **0.359** |
| Camera + IMU + odometry | **0.040 / 0.033** | **29.46** / 0.379 |

How to read these numbers:

- **The big correction is on the weakest estimator.** VINS-Fusion improves by 45.7% in position and from 0.014 to 0.009 rad in rotation. On MSCKF, ORB-SLAM3 and DPVO there is almost nothing to correct, and MUSE leaves them essentially unchanged (ORB-SLAM3 goes from 0.027 to 0.028 m). D-DICE makes three of the four worse, DPVO most (0.048 → 0.070 m).
- **A filter's own covariance can be badly calibrated.** MSCKF's is at ENCE 0.904; MUSE brings it to 0.138.
- **Image-only learned methods lose to a simple baseline.** DICE and D-DICE are worse than the empirical covariance on three of four estimators (all but MSCKF). The authors attribute this to the missing sequence and multimodal modeling.
- **MUSE is not best everywhere.** On ORB-SLAM3 the empirical covariance has slightly better ENCE (0.080 vs 0.097) and the same LL (57.03). For DPVO, the non-zero-mean variant (ENCE 0.239) is worse calibrated than the zero-mean variant (0.123), so correcting an already accurate estimator can hurt calibration.
- **On the new dataset** RMSE drops by 22.2% and 38.4% (the paper's figures), and ENCE is 27–33% lower than D-DICE's (our arithmetic). Rotation improves only in the yaw-forward subset (0.042 → 0.033 rad).
- **The odometry stream carries most of the calibration.** Adding it to the camera drops ENCE from 0.677 to 0.359; adding the IMU to the camera hardly helps (0.628). All three inputs give the best correction (0.040 m) and LL (29.46) but not the best ENCE (0.379 vs 0.359). The paper's summary, "usually leads to the best performance", is fair but not unconditional.
- **Speed.** Under 3 ms per window on one RTX 6000 GPU.

## Limitations

- **One EuRoC test sequence.** MH 05 is the only held-out trajectory, and it is from the same hall as the training data.
- **Indoor drones only.** No cars, no outdoor scenes, no long trajectories. The UnCal-Flight arena is a few meters across, and its test set holds out trajectory shapes, not places.
- **In-distribution by design.** Calibration is measured on flights that resemble the training flights. A new environment or sensor setup needs new ground truth, and the paper does not test such a shift. Calibration learned with NLL only holds if test errors look like training errors.
- **A single Gaussian, with no guarantee.** It cannot represent "I am in one of two places", and nothing bounds how wrong Σ may be.
- **The ablation is mixed**, as noted above, and it is reported for one subset only. There is no comparison against a Transformer or LSTM backbone, so the choice of Mamba is argued by cost, not tested.
- **Ground truth is required for training.** Every deployment needs motion capture or an equivalent reference.
- **The metric mixes units.** u = √tr(Σ) adds rotation variances (rad²) and translation variances (m²) into one number, so ENCE weights the two by their numeric size (our observation).
- **Small details are unclear.** The paper says the two losses are optimized separately but also writes a single total loss; Eq. 9 as printed omits the estimate T̂ᵢ; it does not say how 256-wide and 128-wide tokens share one sequence or how per-frame outputs are read out; and the DICE and D-DICE baselines are the authors' re-implementations on small images (48 × 64 and 80 × 128).

## Questions you might have

**Q. Why not simply use the covariance the estimator already reports?**
Because it is often badly calibrated. MSCKF's filter covariance has ENCE 0.904 on EuRoC, far worse than MUSE's 0.138. Optimization-based systems compute it after the fact from a local approximation, and learned VO tends to be overconfident. Still, a crude empirical covariance (a Gaussian per time step in the window) is a strong baseline here, and it beats MUSE on ORB-SLAM3.

**Q. Where does the pose correction actually come from? If the error were predictable, why would VINS-Fusion not fix it itself?**
From systematic error the estimator does not model: for example a consistent drift in certain motions or lighting, learned from MH 01–04 in the same hall. A well-tuned estimator has little such bias left, which is why MUSE changes ORB-SLAM3, MSCKF and DPVO by at most a millimetre. Our reading is that the 45.7% gain on VINS-Fusion says as much about VINS-Fusion's tuning on EuRoC as about MUSE.

**Q. Why Mamba and not a Transformer or an LSTM?**
The paper's argument is cost: a Transformer is quadratic in the sequence length, while Mamba is linear and can selectively keep or forget inputs. With three streams of 100 tokens each, the window is a few hundred tokens long, and MUSE runs in under 3 ms. The paper does not test another backbone, so whether Mamba is better, and not only cheaper, is open.

**Q. Will it work in a building it has never seen?**
Not shown. EuRoC training and test are in the same machine hall, and UnCal-Flight holds out trajectory shapes inside the same arena. A learned error model is only calibrated for errors that look like the ones it was trained on. For a new site, the safe assumption is that you need some ground truth there, at least to re-check or re-calibrate Σ.

**Q. Why does adding the IMU barely help, and why is ENCE slightly worse with all three inputs?**
The paper does not explain it. Our reading: the odometry poses probably already reflect the IMU events that matter, so the IMU stream adds little new information for calibration, while it does help correction (0.050 → 0.040 m). The ENCE difference (0.359 vs 0.379) is small and comes from one subset, so it may be noise.

**Q. How is this different from D-DICE?**
Both predict a non-zero-mean Gaussian (D-DICE is where the formulation comes from). D-DICE uses a CNN on the current image pair; MUSE uses 100 frames of images, IMU and odometry with a sequence model. In the results, D-DICE's corrections often make the pose worse (Table I) and its uncertainty is worse calibrated in every non-zero-mean comparison (Table II b).

**Q. What would I need to run it on my own system?**
The released code, a logged dataset of your sensor streams and your estimator's poses, and ground truth for the same runs (motion capture, or an offline reference trajectory). Training takes about an hour on four RTX 6000 GPUs; inference is under 3 ms per window. If your camera differs a lot from SuperPoint's training images, the frozen image encoder may need replacing.

## Practical lens

**Where it fits a parking stack.** The plug-in design is the interesting part. An existing AVM-based SLAM, for example one with weighted GICP (Sensors 2023), is not something a team wants to rewrite. A MUSE-like model could sit beside it, read AVM features, wheel speeds, IMU and the SLAM pose, and output a correction and a covariance. The multimodal argument transfers directly to a car: wheel slip on painted floors, AVM glare from ceiling lights and a sudden pose jump are separate cues in separate streams. The covariance also has an obvious consumer. It can gate the final parking maneuver: go when the predicted lateral and heading σ are small enough for the slot, wait or re-observe when they spike. It could also feed the adaptive biasing of LA3T\*: when localization is uncertain, trust learned samples less.

**What would break on a real car.**

- **Ground truth.** EuRoC and UnCal-Flight have motion capture. A garage does not. Every training garage would need a reference trajectory, for example offline LiDAR map localization or surveyed markers.
- **Distribution shift.** Nothing guarantees the number in a garage the model never saw. A sensible design adds conformal calibration on a few runs per site, a line of work the paper cites, which turns a learned σ into a bound with stated coverage.
- **Different error patterns.** A car drives far more slowly and smoothly than a drone, and its typical failures (repeated pillars, moving cars) may not announce themselves in the sensor streams the way blur does. Also, a 100-frame window at a typical car camera rate covers only a few seconds of a parking maneuver that may take a minute.
- **The frozen encoders.** SuperPoint was trained on ordinary perspective images, not on stitched AVM views with distortion. That encoder would probably need replacing; RoNIN was trained on pedestrian IMU data, not on a car.
- **Planar motion.** A car's error is mostly x, y and yaw. The 6-D covariance and the trace-based metric would be dominated by components that hardly move; a 3-D (SE(2)) version would be cleaner.

**What you could try in a week.** Take logged garage runs for which a good offline reference exists and compute the SLAM's pose error per 100-frame window. Train a small sequence model (a GRU is enough for a first test) on AVM features, wheel odometry and the SLAM pose to predict the error mean and covariance with the paper's NLL loss and LDL parameterization. Compare against the paper's empirical baseline (a Gaussian per window index), and measure ENCE on held-out runs, then on a held-out garage.

**Paper opportunity.** Learned plus conformal localization uncertainty for automated valet parking: train across several garages, recalibrate per site, and test whether the predicted σ forecasts the final parking error at the slot. The cross-garage shift is exactly the test this paper does not run, and the link to the final parking error would connect it to TargetTree-RRT\*-style planning, where a calibrated σ could set how much clearance the planner keeps.

## Key terms

- **Heteroscedastic**: the noise level changes over time or with conditions.
- **Calibration**: predicted uncertainty matches the size of the actual errors.
- **ENCE (expected normalized calibration error)**: the average relative gap between predicted spread (RMV) and actual RMSE over bins; 0 is perfect.
- **Log-likelihood (LL)**: how probable the observed errors are under the predicted Gaussians; higher is better.
- **Non-zero-mean error model**: an error distribution whose mean is predicted too, so the mean can correct the pose.
- **Mamba**: a selective state-space model that processes long sequences in linear time.
- **Lie algebra se(3)**: a six-number vector form of a pose change, on which a Gaussian error is easy to define.
- **LDL decomposition**: writing a covariance as L·D·Lᵀ so that a network can output it without violating positive definiteness.
