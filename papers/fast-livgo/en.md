> **TL;DR** FAST-LIVO2 (LiDAR + IMU + camera odometry) is very precise locally, but it drifts over long distances and can fail where both geometry and texture are poor. FAST-LIVGO adds raw GNSS Doppler and time-differenced carrier phase to the same Kalman filter. Its key trick is a referee: the smallest eigenvalue of the odometry Hessian decides whether odometry checks GNSS, or GNSS is trusted to rescue odometry. On five open-sky sequences the error falls to 0.09–0.23 m (FAST-LIVO2: 0.16–1.44 m), and without the referee the filter diverges where GNSS is bad.

| At a glance | |
|---|---|
| **Task** | Odometry and mapping that stays globally consistent over long, fast runs and survives stretches where LiDAR, camera or GNSS fail |
| **Input → output** | LiDAR + camera + IMU + raw GNSS (Doppler, carrier phase, pseudorange) → pose, velocity and map in one ESIKF |
| **Core idea** | Fuse Doppler and time-differenced carrier phase tightly, and let the degeneracy level of the LiDAR-visual odometry decide whether GNSS is gated against odometry or accepted without that gate |
| **Tested on** | M3DGR (7 sequences, RTK ground truth); own fixed-wing UAV flight at 20 m/s and a handheld indoor-outdoor walk (qualitative) |
| **Headline result** | ATE 0.09–0.23 m on five open-sky sequences vs 0.16–1.44 m for FAST-LIVO2; without the rejection module the filter diverges on both GNSS-degraded sequences |
| **Code** | Code release not stated. The authors say their UAV and handheld datasets will be open-sourced |

## Why this paper

Think of a car leaving an underground garage. Inside there is no GNSS, and odometry has been drifting for minutes. On the exit ramp GNSS comes back, but the first signals bounce off the building. At the same moment the LiDAR may be staring at a bare concrete wall.

Which sensor should the filter believe? If odometry always vetoes GNSS, a drifted odometry rejects the very fixes that could correct it. If GNSS is always accepted, reflected signals pull the trajectory sideways.

Most degeneracy papers ask how to repair a degenerate registration. This one uses the degeneracy signal for a different job: **deciding whom to trust**. The paper is short and its evaluation is thin, but the idea carries over to any pair of sensors, including the ones a parking car has indoors.

It is also a compact introduction to how raw GNSS measurements (not the receiver's position output) enter a LiDAR filter. If "Doppler", "carrier phase" and "RAIM" are just words to you, the sections below explain each with the paper's own equations.

## Before you read

- **ESIKF and FAST-LIVO2.** An error-state iterated Kalman filter keeps one state (pose, velocity, IMU biases) and its covariance. The IMU predicts; each sensor then corrects the prediction with its own residuals. FAST-LIVO2 does this with LiDAR point-to-plane residuals and camera photometric residuals. It is the base system here.
- **Three raw GNSS measurements.** *Pseudorange* is the distance to a satellite from signal travel time, with metre-level noise. *Doppler shift* is the frequency change caused by relative velocity, so it measures speed along the line to the satellite. *Carrier phase* is the phase of the radio wave itself: millimetre precision, but with an unknown whole number of wavelengths (the integer ambiguity).
- **Receiver clock.** All three measurements are made with the receiver's cheap clock. Its offset and its drift are unknowns that have to be estimated together with the motion. With several constellations (GPS, BeiDou, Galileo, GLONASS) there is one offset per constellation.
- **Multipath and NLOS.** Near buildings a signal may arrive both directly and by reflection (multipath), or only by reflection (non-line-of-sight). The measured range is then too long, and nothing in the signal says so.
- **Chi-square gating.** The standard outlier test in a Kalman filter. Predict the measurement from the current state, take the difference (the residual), and compare it with the uncertainty the filter expects. If the residual is too large for that uncertainty, reject the measurement. The test is only as good as the prediction.
- **Hessian eigenvalues as a health signal.** The Hessian of the registration problem says how strongly each direction of motion is constrained. Its smallest eigenvalue belongs to the worst-constrained direction. Near zero means the scan can slide that way without the residuals noticing: degeneracy.

## The problem

| Approach | How it works | Where it fails |
|---|---|---|
| Pure LIVO (FAST-LIVO2) | LiDAR + camera + IMU, no global reference | Drift grows with distance, mostly in height (Z). Fails when geometry and texture are poor together. |
| Loose GNSS (LIO-SAM with GPS) | Adds the receiver's position fix as a factor | Depends on the receiver's own solution, so heavy multipath goes straight in. |
| Tight pseudorange + Doppler (GVINS, GLIO) | Fuses raw measurements | Metre-level pseudorange noise limits local precision. |
| Tight carrier phase (LIGO) | Time-differenced carrier phase in a LiDAR-inertial system | Leans on geometric constraints, and has no mechanism that adapts to *which* sensor is failing. |

**The chicken-and-egg problem.** To reject bad GNSS you gate it against the odometry prediction. That only works while odometry is right. When LIVO degenerates, its prediction can no longer referee, so the gate either throws away good GNSS (odometry confidently wrong) or lets everything through (covariance inflated). Turn the gate off for good, and in a GNSS-hostile place multipath goes into a tightly coupled filter, which reacts badly to it.

**A timing problem.** The GNSS receiver runs on its own clock. At the paper's flight speed of 20 m/s, a 10 ms offset already means 20 cm (our arithmetic).

**A frame problem.** Odometry lives in a local frame that starts wherever the system was switched on. GNSS lives in an Earth frame. Before any raw measurement can be compared with the state, the rotation and translation between the two frames, and the offset from the IMU to the antenna (the lever arm), must be known.

## Key idea

Let the **degeneracy level of LIVO** choose the outlier-rejection mode.

During each LIVO update, take the smallest eigenvalue λmin of the Hessian. Average it over a sliding window so that the mode does not flicker (the paper calls this the ping-pong effect). Then compare with a threshold λth.

- **Mode A, LIVO healthy** (mean λmin ≥ λth). Odometry is the judge. Every GNSS measurement must pass a chi-square test against the LIVO prediction. This removes even small multipath errors.
- **Mode B, LIVO degraded** (mean λmin < λth). Odometry is no longer a credible judge. The chi-square test is skipped, and every GNSS measurement that passed the receiver-level checks is accepted.

**An analogy.** Two hikers navigate together. One counts steps and reads a compass (odometry); the other has a phone with GPS. On a clear trail the step-counter knows where they are, so when the phone suddenly jumps 50 m she says "that cannot be right" and ignores it. In thick fog she has lost count. Now the sensible rule is the opposite: check only that the phone has a decent signal, and follow it.

| | Usual tightly coupled GNSS fusion | FAST-LIVGO |
|---|---|---|
| Who judges GNSS | Always the odometry prediction | Odometry while it is healthy; only receiver-level checks when it is not |
| Carrier phase | Extra past states kept in the estimator, or not used | Previous estimate frozen as an anchor, no extra states |
| Time offset to GNSS | Assumed known, or estimated online | One-off alignment of two speed curves (DTW) |

Two supporting ideas make the GNSS side cheap and precise: use the *difference* of carrier phase between two epochs so that no integer ambiguity has to be solved, and treat the previous estimate as a constant so that the filter state does not grow.

## How it works

```flow
1. Predict and run LIVO | IMU propagation, then FAST-LIVO2's camera and LiDAR updates in the ESIKF; the Hessian's smallest eigenvalue is recorded.
2. Screen the satellites | Drop weak or low satellites, then drop satellites that disagree with a single-point fix (RAIM).
3. Align time and frames | Once: DTW finds the clock offset; least squares finds the local-to-ENU transform and antenna lever arm.
4. Choose the mode | Windowed mean of λmin against λth: chi-square gate (Mode A) or accept all (Mode B).
5. Doppler update | Each satellite's Doppler corrects velocity and receiver clock drift.
6. TDCP update | Carrier-phase change between two epochs corrects the displacement since the last GNSS epoch.
```

![Figure 1. System overview. Top rows: LiDAR, IMU and camera run the FAST-LIVO2 update inside the green "EKF Process" block. Bottom row (red): the GNSS path. The dark green "Odometry" line feeds LIVO's result back into the GNSS checks. (From the paper.)](fig1.jpg)

![Figure 1, bottom row enlarged. GNSS measurements pass outlier rejection, then "DTW & Yaw Online Alignment" until GNSS is initialized ("No" loops back), and only then produce residuals for the filter ("Yes"). The two green arrows from below are the odometry that the rejection and the alignment both lean on. (From the paper.)](fig8.jpg)

**The state.** Everything is estimated in one vector:

```
x = [ R, p, v, b_g, b_a, g, γ, c·δt_r, δṫ_r ]
```

R, p, v are the attitude, position and velocity of the IMU in the local frame; b_g and b_a are the gyroscope and accelerometer biases; g is gravity. δt_r is a vector of **four** receiver clock offsets, one each for GPS, BeiDou, Galileo and GLONASS (multiplied by the speed of light c, so in metres), and δṫ_r is the clock drift. The paper does not explain γ where the state is defined; in the camera residual γ is the exposure compensation parameter, so it is presumably the exposure state inherited from FAST-LIVO2 (our reading).

**The hardware** of the authors' own platform is shown in Figure 3.

![Figure 3. The sensor set. (a) Handheld unit: GNSS antenna on top, RGB camera and Livox Avia LiDAR below it, u-blox ZED-F9P receiver at the side. (b) The same unit under a fixed-wing drone. (c, d) Top and bottom views of the drone. (From the paper.)](fig6.jpg)

A Livox Avia solid-state LiDAR, an industrial global-shutter RGB camera and a u-blox ZED-F9P GNSS receiver. Hardware-triggered synchronization uses a microcontroller that generates PPS (pulse-per-second) signals. The computer is not named.

### Step 1: Predict and run LIVO

**In:** IMU, LiDAR scan, camera image. **Out:** an updated state and covariance, and the number λmin.

This step is FAST-LIVO2, unchanged.

- **Propagation.** IMU readings are integrated forward from the last update to predict the state x̂ and its covariance P̂. The receiver clock offset is propagated with a constant-drift model (offset grows by drift × time). A backward pass moves every LiDAR point to the scan-end time to remove motion distortion.
- **LiDAR update.** Each undistorted point is placed in the local frame with the predicted pose and looked up in a VoxelMap, a voxel map where each voxel holds a plane with normal n and centre q. The residual is the point's distance to that plane:

```
r_L = nᵀ · ( T · p − q )
```

- **Visual update.** A direct method: no feature matching. A map point with a stored reference image patch is projected into the new image, and the residual is the brightness difference between the two patches, with an affine warp for perspective and an exposure factor γ.

The ESIKF applies the camera update and the LiDAR update one after the other. While doing so it forms the Hessian of the update. The paper takes its **smallest eigenvalue λmin** as "a reliable measure of local geometric/textural constraint strength". That one number is all Step 4 needs from LIVO.

### Step 2: Screen the satellites

**In:** raw GNSS observations of one epoch. **Out:** the subset that looks sane using GNSS information alone. The paper calls this RAIM (receiver autonomous integrity monitoring).

Three filters:

1. Drop signals with carrier-to-noise density C/N0 below 35 dB-Hz. A weak signal is often a reflected or obstructed one.
2. Drop satellites with elevation below 15°. Signals from near the horizon travel through more atmosphere and hit more buildings.
3. With the rest, compute a single-point position (SPP) by least squares from the pseudoranges. A satellite whose pseudorange residual "significantly deviates from the overall distribution" is excluded. The exact rule is not given.

Why this step: it is the only protection that does not depend on odometry. In Mode B (Step 4) it is the *only* protection.

Before any of this, satellite positions and GNSS observations are converted from the Earth-centred frame (ECEF) to a local East-North-Up (ENU) frame, which all GNSS equations below use.

### Step 3: Align time and frames (initialization)

**In:** a stretch of LIVO output and GNSS output. **Out:** the time offset between the two clocks, the transform from the local frame to ENU, and the antenna lever arm. This runs until GNSS is "initialized" (the diamond in the enlarged Figure 1); after that the values are used, not re-estimated, as far as the paper says.

**Time: Dynamic Time Warping (DTW).** LiDAR, camera and IMU are hardware-synchronized; GNSS is not. The trick is that *speed*, the length of the velocity vector, is the same number in any frame, however the frames are rotated. So one can compare two curves before knowing the frame alignment:

```
LIVO speed over time:   ‖v_LIVO(t)‖
GNSS speed over time:   ‖v_GNSS(t)‖   (from Doppler)
```

DTW finds the best way to map one curve onto the other. Unlike plain cross-correlation, which slides one curve rigidly, DTW lets the mapping stretch locally, so it tolerates uneven sampling and clock drift. The resulting lag δt is then subtracted from GNSS timestamps. A consequence worth noting: the platform has to accelerate and brake. At constant speed both curves are flat lines and no lag can be seen (our reading).

**Frames: least squares.** For each synchronized epoch k, the antenna position measured by GNSS should equal the IMU position from LIVO, shifted by the lever arm and moved into ENU:

```
p_antenna,k (ENU) = R_EG · ( p_I,k + R_I,k · t_r ) + p_EG
```

p_I,k and R_I,k are LIVO's position and attitude of the IMU, t_r is the lever arm from IMU to antenna in the IMU frame, and (R_EG, p_EG) is the rotation and translation from the local frame to ENU. The system minimizes the squared mismatch summed over N epochs, with R_EG, p_EG and t_r as unknowns. In words: find the one rigid transform, and the one antenna offset, that best lay the odometry track onto the GNSS track.

A numeric feel for the lever arm (toy numbers): with an antenna 0.3 m from the IMU and a turn rate of 0.5 rad/s, the antenna moves 0.15 m/s differently from the IMU. That is far above Doppler precision, so ignoring it would inject a systematic error at every turn.

### Step 4: Choose the mode

**In:** λmin from each LIVO update. **Out:** Mode A or Mode B for the current GNSS epoch.

```
λ̄min = mean of λmin over a sliding window
Mode A  if  λ̄min ≥ λth      (LIVO well-conditioned)
Mode B  if  λ̄min < λth      (LIVO degraded)
```

**Mode A.** A GNSS measurement z_j that survived Step 2 is kept only if

```
r_jᵀ · ( H_j · P̂ · H_jᵀ + V_j )⁻¹ · r_j  <  χ²th
```

r_j is the residual between the measurement and what the LIVO-predicted state says it should be. H_j is the measurement Jacobian, P̂ the predicted state covariance, V_j the measurement noise. The bracket is therefore the variance the filter *expects* for this residual. In words: the squared residual, measured in units of its expected variance, must stay below a threshold.

A scalar example (toy numbers; 3.84 is the textbook 95% threshold for one degree of freedom, the paper does not give its χ²th). Expected standard deviation of the residual: 1.1 cm, so variance 1.25 cm².

- Clean satellite, residual 0.5 cm: 0.25 / 1.25 = 0.2 → kept.
- Satellite with weak multipath, residual 3 cm: 9 / 1.25 = 7.2 → rejected.

This is why Mode A can remove "subtle multipath deviations": while LIVO is sharp, the expected variance is tiny and even a 3 cm anomaly stands out.

**Mode B.** The same test fails in two different ways when LIVO degrades. If the covariance P̂ has inflated, say to an expected standard deviation of 30 cm, the multipath satellite scores 9 / 900 = 0.01 and passes anyway; the gate is open but pretends to be checking. If instead the filter is confidently wrong, good satellites are rejected. The paper's answer is to stop pretending: the test is "adaptively aborted", and all measurements that passed RAIM are fused. The paper's stated reason is that under feature degradation "the prior covariance inflates", and that in such conditions the system should fully trust GNSS to prevent catastrophic drift.

**Not given in the paper:** λth, the window length, χ²th, and which Hessian exactly (LiDAR only, or LiDAR and camera combined). These are the numbers one would need to reimplement the method.

### Step 5: Doppler update

**In:** each accepted satellite's Doppler shift D (in Hz). **Out:** a correction to velocity and to the receiver clock drift.

The measurement model:

```
D = −(1/λ) · uᵀ · ( v_sat − v_ant )  −  (c/λ) · ( δṫ_r − δṫ_sat )  +  noise
```

λ is the carrier wavelength, u the unit vector from receiver to satellite (line of sight), v_sat the satellite velocity (known from the broadcast orbit), v_ant the antenna velocity, and δṫ_r, δṫ_sat the clock drifts of receiver and satellite. In words: the frequency shift is the speed at which satellite and antenna approach each other along the line of sight, plus an apparent shift because the receiver's clock runs fast or slow.

For scale (general GNSS knowledge, not from the paper): the GPS L1 wavelength is about 19 cm, so a 1 Hz Doppler shift corresponds to a 0.19 m/s line-of-sight speed.

The residual compares the measured side with the side predicted from the state:

```
r_D = [ −λ·D + c·δṫ_sat ]  −  [ uᵀ · ( v_sat − R_EG · v_ant ) + c·δṫ_r ]
v_ant = v_I + R_I · ( ω × t_r )
```

The second line is the lever-arm correction from Step 3: the antenna's velocity is the IMU's velocity plus the rotation rate ω crossed with the lever arm. Each satellite gives one equation along its own line of sight. Four or more satellites in different directions pin down the three velocity components and the clock drift.

What it buys: an *absolute* velocity in the Earth frame, every epoch, with no integration. Velocity error cannot grow.

### Step 6: TDCP update

**In:** each accepted satellite's carrier phase at the previous and the current GNSS epoch. **Out:** a millimetre-level correction of the displacement between the two epochs.

![Figure 2. Time-differenced carrier phase. The same satellite is observed at time t and t+1. The measured phase difference times the wavelength λ gives a measured range change; the filter state gives a predicted range change; their difference is the residual. Clock change, multipath (M) and noise (ε) remain as error. (From the paper.)](fig3.jpg)

**Why difference.** The carrier-phase model for satellite j at epoch k is

```
λ·Φ_k = ‖p_sat,k − p_ant,k‖ + T_k − I_k + c·(δt_r,k − δt_sat,k) + λ·(κ − N) + M_k + noise
```

Φ is the measured phase in cycles. The right side is the true range, the tropospheric delay T, the ionospheric delay I, the two clock offsets, a phase wind-up term κ, the unknown integer N, and the multipath error M. N is the obstacle: it is a constant, unknown whole number of wavelengths, and resolving it on a moving platform is hard.

Subtract the same equation at epoch k from the one at k+1 (follow Figure 2 from left to right). N is constant as long as the receiver keeps tracking the signal (no "cycle slip"), so it cancels. Over one short GNSS interval the atmospheric delays hardly change, so the paper sets ΔT ≈ 0 and ΔI ≈ 0. What remains:

```
λ·(Φ_k+1 − Φ_k) ≈ (ρ_k+1 − ρ_k) + c·(Δδt_r) − c·(Δδt_sat) + ΔM + noise
```

ρ is the geometric range from antenna to satellite. In words: the change in phase, times the wavelength, is the change in range, plus clock changes, plus whatever multipath changed.

For scale (general GNSS knowledge, not from the paper): receivers measure phase to a small fraction of a 19 cm cycle, which is where the "millimetre-level" precision comes from.

**The residual.**

```
r_TDCP = [ λ·(Φ_k+1 − Φ_k) + c·(δt_sat,k+1 − δt_sat,k) ]
       − [ ρ_k+1 − ρ_k + c·(δt_r,k+1 − δt_r,k) ]

ρ_τ = ‖ p_sat,τ − ( R_EG · (p_I,τ + R_I,τ · t_r) + p_EG ) ‖
```

First bracket: the measured range change, corrected for the known satellite clock. Second bracket: the range change predicted from the state at the two epochs, plus the receiver clock change.

A toy example. Measured: 3.412 m. Predicted from the state: 3.409 m. Residual: 3 mm, and the filter nudges the current position by about that much along the line of sight. If a reflection appears between the two epochs and adds 8 cm, the residual jumps to 8.3 cm; in Mode A that spike is what the chi-square gate catches. The paper says exactly this: uneliminated multipath "induces anomalous peaks" in the residual, "facilitating LIVO-prior-based outlier rejection".

**The fixed anchor.** The residual involves two poses, at k and at k+1. The textbook way is to keep the old pose in the state as well ("state augmentation", as in a sliding-window filter), which enlarges the state and the covariance. FAST-LIVGO instead treats the previous *updated* estimate (position, attitude, clock offset at epoch k) as constants. Then ρ_k and δt_r,k are just numbers, and the residual is linearized only with respect to the current error state. TDCP "effectively acts as a high-precision odometry constraint" from the last GNSS epoch to this one, at no cost in state size.

What the shortcut gives up (our reading): the previous estimate is not perfect, and its uncertainty and its correlation with the current state are ignored. The filter is therefore slightly more confident about each TDCP update than it should be.

**What GNSS contributes, summed up.** Doppler gives velocity; TDCP gives displacement between epochs. Neither is an absolute position. The only place where GNSS *positions* enter is the one-off alignment in Step 3. So, as the paper describes it, GNSS slows drift down very strongly (displacements are known to millimetres in an Earth-fixed frame) but does not anchor the position the way RTK would (our reading). This fits the results: errors of 0.1–0.2 m, not centimetres.

## Worked example

**Part 1. Why one gate cannot serve both situations.** Toy numbers for illustration, not from the paper. Take one direction only, and a gate that rejects residuals above 3σ with σ = 2 cm, so above 6 cm.

| | LIVO healthy | LIVO sliding along a blank corridor |
|---|---|---|
| True motion in one GNSS epoch | 1.00 m | 1.00 m |
| LIVO prediction | 1.00 m | 0.70 m, still claiming σ = 2 cm |
| Clean satellite, residual | 0.3 cm → pass | 30 cm → **rejected** |
| Multipath satellite, residual | 15 cm → rejected | 45 cm → rejected |
| With the gate always on | Correct | The good measurement is thrown away; the slide continues |
| With FAST-LIVGO | Mode A, same as above | Mode B: the gate is skipped, and the clean measurement pulls the state back |

The right-hand column also shows the price of Mode B: if the multipath satellite survives the receiver-level screening, it is fused too.

**Part 2. The handheld run in the paper.** One walk with the handheld unit of Figure 3, passing through three kinds of trouble.

![Figure 7. The handheld run. View 1 (top): an outdoor loop with a LiDAR-degenerate stretch (red arrow) and a camera-degenerate stretch facing blank walls (blue arrow). View 2 (bottom): region (d) is an indoor corridor where GNSS is blocked. In the insets, label 1 is FAST-LIVGO and label 2 is FAST-LIVO2; compare the sharpness of the wall in (a1)/(a2) and the machines in (b1)/(b2). (From the paper.)](fig2.jpg)

| Where | What is weak | What the paper reports | Mode (our reading) |
|---|---|---|---|
| Regions (a)–(c), outdoors | LiDAR lacks geometric constraints; the camera faces textureless walls and sudden lighting changes | FAST-LIVO2 drifts and its map shows ghosting. FAST-LIVGO fuses the healthy outdoor GNSS and produces sharp boundaries. | B: λ̄min low, GNSS accepted after RAIM |
| Region (d), indoor corridor | GNSS is severely occluded | The rejection isolates the unreliable GNSS. The map is as flat and clear as FAST-LIVO2's. | A: LIVO healthy, chi-square gate rejects GNSS |

The paper does not log which mode was active where, so the last column is our reading of the text. Note what the good outcome in region (d) relies on: LIVO being healthy *there*. A corridor is also the paper's own example of a place where LIVO degrades.

## Results

**Benchmark.** M3DGR is a public dataset with RTK ground truth. Seven sequences are used: five under open sky and two that the paper labels GNSS-denied (Dark01, Dark02), where signals are heavily blocked. The metric is ATE RMSE: the root-mean-square position error of the whole trajectory, in metres.

**Baselines.** RTKLIB (a GNSS-only solution), LIO-SAM with GPS (loose coupling), FAST-LIVO2 (no GNSS) and LIGO (LiDAR-inertial + TDCP). "w/o rejection" is FAST-LIVGO with the dual-mode module disabled, fusing everything that passed pre-screening. MARS-LVIG, the aerial dataset one would expect here, was left out because LIO-SAM could not be initialized on it.

| Method | Varying-illu 03 / 04 / 05 | Outdoor 01 / 04 | Dark 01 / 02 |
|---|---|---|---|
| RTKLIB | 7.50 / 7.97 / 5.62 | 2.08 / 3.45 | 16.39 / 40.88 |
| LIO-SAM-GPS | 1.93 / 1.01 / 4.83 | 0.45 / 0.58 | 1.85 / 3.62 |
| FAST-LIVO2 | 1.44 / 0.35 / 0.16 | 0.27 / 0.25 | **0.31 / 0.18** |
| LIGO | 0.98 / 0.26 / 0.28 | 0.33 / 0.36 | 2.45 / 4.12 |
| w/o rejection | 1.05 / 0.28 / 0.13 | 0.18 / 0.20 | diverged |
| **FAST-LIVGO** | **0.23 / 0.19 / 0.09** | **0.11 / 0.13** | 0.34 / 0.27 |

**Run time per frame (ms)**

| Module | Time |
|---|---|
| LIVO, LiDAR update | 23.36 |
| LIVO, visual update | 2.64 |
| LIVO subtotal | 25.99 |
| GNSS preprocessing (DTW and alignment) | 4.15 |
| Integrity monitoring (RAIM and χ² test) | 3.42 |
| GNSS state update (Doppler and TDCP) | 4.21 |
| GNSS subtotal | 11.78 |
| **Total** | **37.77** |

How to read these numbers:

- **Open sky.** The full system is the best on all five sequences. Against FAST-LIVO2 the error is 44–84% lower (for example 0.23 m vs 1.44 m on Varying-illu03).
- **GNSS alone is poor.** RTKLIB's 2–8 m in open sky and 16–41 m in the Dark sequences show how much the fused result owes to odometry; this is not a dataset where GNSS could simply be trusted.
- **Rejection helps even in open sky.** Without it the error is 0.13–1.05 m, with it 0.09–0.23 m. The authors' explanation is occasional weak multipath. The largest gain, on Varying-illu03 (1.05 → 0.23 m), is not discussed separately.
- **Fusing GNSS without rejection is still mostly better than no GNSS**: lower than FAST-LIVO2 on all five open-sky sequences (e.g. 0.18 vs 0.27 m on Outdoor01).
- **The ablation is the headline.** Without rejection the filter *diverges* on both Dark sequences. In a tightly coupled filter, unchecked bad GNSS corrupts the state and the covariance, and there is no way back. The more loosely coupled LIO-SAM and LIGO do not crash, but their errors reach 1.85–4.12 m.
- **The price of fusion.** On the Dark sequences FAST-LIVGO is slightly worse than GNSS-free FAST-LIVO2: 0.34 vs 0.31 m and 0.27 vs 0.18 m. A little bad GNSS still leaks through. The paper calls this "a centimeter-level difference"; on Dark02 it is 9 cm, or 50% more error.
- **Run time.** The total of 37.77 ms is well under the 100 ms period of a 10 Hz LiDAR. Two caveats: the paper does not name the computer, and it describes the LIVO part as "the reported FAST-LIVO2-RC baseline", the resource-constrained variant of FAST-LIVO2, so it is not clear whether that number was measured or quoted (our reading). The two LIVO rows add up to 26.00 ms, not 25.99; a rounding detail.

**Fixed-wing drone.** The authors also flew the sensor set on a fixed-wing drone at 20 m/s. There are no error numbers, only maps and plots.

![Figure 4. The drone flight over a satellite image. The mapped area is about 1072 m across (white arrow). (a), (b), (c) mark the segments the paper calls challenging maneuvering phases; the three insets below show the point cloud there. The label reads "High: 80 m", while the text says 75 m. (From the paper.)](fig7.jpg)

![Figure 5. Maps from the drone flight. Top row (a1, b1): FAST-LIVGO. Bottom row (a2, b2): FAST-LIVO2. In (a2) the same field appears twice, shifted (the orange "drift" arrow); in (b2) the overlapping area is blurred and layered. (From the paper.)](fig4.jpg)

In Figure 5, compare the dashed boxes of (a1) and (a2): the orange outline marks one field. In the FAST-LIVO2 map the field is drawn twice, because the drone passed over it twice and the second pass was placed at a drifted position.

![Figure 6. Position over time for two flight phases, in East, North and Up. Dashed black: RTK ground truth. Green: FAST-LIVGO. Magenta: FAST-LIVO2. Look at the "Up" row in the zoomed box of (a): FAST-LIVO2 sits several metres below the truth, while East and North stay close. (From the paper.)](fig5.jpg)

Read off the zoomed box of Figure 6(a) (our reading of the plot): around 95–105 s the true height is about 73–75 m and FAST-LIVO2 reports about 67–69 m, so roughly 5–6 m too low after 100 s of flight. FAST-LIVGO lies on the dashed line. This is the "Z-axis drift" the introduction mentions, and Doppler and TDCP remove it.

## Limitations

- **Key settings are missing.** The threshold λth, the window length and the chi-square threshold are never given, and no code is announced. The method cannot be reproduced from the paper.
- **No evidence about the switch itself.** There is no plot of λmin or of the active mode over time, and no ablation with "Mode A only". The one ablation removes the whole module, so it shows that *some* gating is needed, not that *switching* is.
- **All-or-nothing, and one scalar.** A single λmin mixes rotation and translation and says that *something* is weak, not which direction. In Mode B every measurement that passed RAIM is trusted in all directions.
- **The worst case is untested.** LIVO degenerate *and* heavy multipath at once (an urban canyon, a garage exit) is left to RAIM alone. The paper's own example for Mode B is a "textureless long corridor", which is also where GNSS tends to be poor.
- **No absolute position after initialization** (our reading). Doppler and TDCP constrain velocity and displacement. Any error in the one-off frame alignment stays in the result.
- **Initialization needs good conditions.** The alignment uses GNSS positions and LIVO positions over a stretch with changing speed. How long it takes and what happens if it starts under poor GNSS is not discussed.
- **Thin quantitative evidence.** Numbers exist for seven M3DGR sequences only. The drone and handheld results are pictures.
- **Cycle slips.** TDCP assumes none, and no slip detection is described.
- **Small inconsistencies.** The text gives the flight altitude as 75 m and Figure 4 as 80 m. The carrier-phase constraint is called millimetre-level in one place and sub-millimetre in another, and LIVO itself is called "sub-millimeter-accuracy local odometry" next to a table where it has 0.16–1.44 m error. The caption of Figure 6 calls the FAST-LIVO2 curve grey; in the plot it is magenta.

## Questions you might have

**Q. Why not simply feed the receiver's position (or RTK) into the filter?**
A position fix is the receiver's own solution; under multipath it is already wrong before the filter sees it, and the filter cannot tell which satellite caused it. With raw measurements each satellite is one residual that can be accepted or rejected on its own. The paper's RTKLIB row (2–41 m error) shows how poor the position-level solution is on this dataset.

**Q. Pseudorange gives absolute position. Why does the filter use Doppler and carrier phase instead?**
Pseudorange noise is at the metre level, far worse than LiDAR odometry over short distances, so it would degrade local accuracy; that is the paper's criticism of GVINS and GLIO. Doppler and time-differenced carrier phase are precise enough to help a LiDAR system. The cost, in our reading, is that the fused GNSS terms are relative, so the result is "very low drift", not "globally anchored". In this paper pseudorange is used only inside the RAIM single-point check.

**Q. Where does the integer ambiguity go?**
It cancels. The ambiguity is the same unknown number at both epochs as long as the receiver tracks the signal without interruption, so subtracting two phase measurements removes it. What remains is a range *change*. If tracking is interrupted (a cycle slip, common under trees and bridges), the difference is wrong by whole wavelengths; the paper assumes this does not happen and relies on its outlier rejection.

**Q. If the covariance inflates when LIVO degrades, the chi-square gate opens by itself. Why a separate Mode B?**
The paper does not argue this point. Our reading: a filter's covariance is not a reliable degeneracy detector. A registration that slides along a corridor can remain confident (Part 1 of the worked example), and then the gate rejects exactly the measurements that would help. λmin looks at the geometry of the current update directly. Whether an explicit switch beats a plain gate in practice is not shown, because there is no "Mode A only" ablation.

**Q. What happens when LiDAR, camera and GNSS are all poor at once?**
Mode B is active and RAIM is the only filter. RAIM compares satellites with each other, so it catches one or two bad satellites among many good ones, not a situation where most signals are reflected. The "w/o rejection" row shows what bad GNSS does to this filter: divergence. The paper does not test this combination.

**Q. How is this different from LIGO?**
Both fuse TDCP tightly with LiDAR-inertial odometry. FAST-LIVGO adds the camera (through FAST-LIVO2), the Doppler term, the fixed-anchor simplification, the DTW time alignment and the degeneracy-dependent rejection. In the table LIGO is close in open sky (0.26–0.98 m) but reaches 2.45 and 4.12 m on the Dark sequences, where FAST-LIVGO stays at 0.34 and 0.27 m.

**Q. What would I need to try this?**
A GNSS receiver that outputs raw observations (the paper uses a u-blox ZED-F9P), hardware-synchronized LiDAR, camera and IMU, FAST-LIVO2 as the base, and a start with good sky view and varied speed for the alignment. You would have to choose λth, the window and χ²th yourself.

## Practical lens

**Where it fits a parking stack.** Inside a garage the GNSS half is useless, but the logic is not. "Let the degeneracy level decide who referees whom" applies to any two sources. Replace GNSS with wheel odometry or with parking-slot detections from the AVM: when LiDAR registration is well constrained, gate those against the LiDAR prediction; when the LiDAR Hessian goes soft in a long aisle or on a ramp, let wheels or AVM lead. The second place is the garage border, where a car on a campus-to-garage route has to hand over between GNSS and odometry in both directions.

**What would break on a real car.**

- **Starting indoors.** The time and frame alignment needs a stretch of good GNSS. A car that starts in the garage has no ENU frame until it has driven outside for a while, with drifted odometry as one side of the fit.
- **The exit ramp is the untested case.** Bare walls and a slope weaken LiDAR and camera exactly where the building causes multipath. Mode B would accept whatever RAIM lets through.
- **A scalar threshold.** In an aisle only the along-aisle direction is weak. Handing *all* directions to the other sensor throws away good lateral and heading information from LiDAR.
- **Threshold drift.** λmin depends on the sensor, the point count and the scene. A value tuned in an empty garage will not hold in a full one.
- **Constant speed.** DTW on speed curves needs speed changes. A car creeping at a steady 5 km/h through a lot gives it little to align.

**What you could try in a week.** Two cheap things. First, the DTW trick on its own: align wheel speed with LiDAR-odometry speed (both independent of orientation) to estimate the wheel-to-LiDAR time offset on a real car. Second, log λmin of the LiDAR registration along a route that enters and leaves a garage, and mark where a fixed threshold would switch modes. That plot is exactly what this paper does not show.

**Paper opportunity.** "Per-direction, degeneracy-aware integrity monitoring" for indoor-outdoor parking. Use the Hessian's eigen-directions (as in the "Informed, Constrained, Aligned" entry) instead of one scalar: each weak direction is handed to GNSS outside, or to wheel odometry and AVM inside, while LiDAR keeps refereeing the directions it still constrains. FAST-LIVGO is a convenient baseline because it is the scalar, all-or-nothing version of the same idea, and the missing "Mode A only" ablation is an experiment that would have to be run anyway.

## Key terms

- **TDCP (time-differenced carrier phase)**: carrier phase subtracted between two epochs; the integer ambiguity cancels and a millimetre-level range change remains.
- **Fixed anchor**: treating the previous estimate as a constant so that TDCP needs no extra states.
- **Doppler shift**: frequency change from relative motion; a velocity measurement along the line to each satellite.
- **Multipath / NLOS**: signals that arrive reflected, or only reflected; the main GNSS error near buildings.
- **RAIM**: receiver autonomous integrity monitoring; consistency checks that use GNSS measurements only.
- **Chi-square gating**: rejecting a measurement whose residual is too large for its predicted uncertainty.
- **λmin**: the smallest eigenvalue of the odometry update's Hessian; small means some direction is poorly constrained.
- **DTW (Dynamic Time Warping)**: aligning two time series that may be shifted or unevenly sampled.
- **Lever arm**: the fixed offset from the IMU to the GNSS antenna; it makes the antenna move differently from the IMU when the platform rotates.
- **ESIKF**: error-state iterated Kalman filter, the estimator behind FAST-LIO and FAST-LIVO2.
