> **TL;DR** CM-LIUW-Odometry puts LiDAR, IMU, UWB radio ranging and a wheel odometer into one iterated Kalman filter for a coal mine tunnel, where LiDAR odometry cannot tell how far the robot has moved along the tunnel. Near four surveyed UWB anchors it uses UWB. Past their range it watches its own covariance and adds wheel speed once the uncertainty crosses a threshold. In one real run of roughly 175 m, the average error at 15 surveyed points is 4.92 (metres by context), against 8.62 without UWB, 35.7 without the wheel, and 38.9–53.4 for IG-LIO, DLIO and LIO-SAM.

| At a glance | |
|---|---|
| **Task** | 6-DoF odometry and mapping for a ground robot in a long, GNSS-denied tunnel with almost no LiDAR features along its axis |
| **Input → output** | LiDAR scans + IMU + UWB (ranges to 4 anchors and a UWB position) + wheel speed → pose in a surveyed global frame, plus a point-cloud map |
| **Core idea** | One iterated error-state Kalman filter; which measurements are fused depends on whether the robot is inside UWB range and on the largest eigenvalue of the pose covariance |
| **Tested on** | One field run in an underground coal mine tunnel with the CUMT 5 robot at 0.3 m/s; 15 total-station check points |
| **Headline result** | Average error 4.919 vs 8.623 (no UWB), 35.719 (no wheel), 38.851–53.372 (IG-LIO, DLIO, LIO-SAM); FAST-LIO2 fails |
| **Code** | Released: github.com/KJ-Falloutlast/CM-LIUW-Odometry |

## Why this paper

Picture a robot driving down a straight tunnel. The LiDAR sees two walls, a floor and a ceiling, and all of them look the same one metre further on. Scan matching can tell the robot how far it is from the walls and which way it is facing. It cannot tell whether the robot moved 1 m or 3 m forward, because the scan would look identical either way. The estimate slides along the tunnel, and the map stretches, shrinks or folds back on itself.

This is the textbook case of LiDAR degeneracy, and a coal mine has it in an extreme form. But the same geometry shows up closer to home: a long aisle in an underground garage with identical pillars, or a corridor between two rows of parked cars. There is no GNSS in either place.

The paper's answer is practical rather than deep. Use an absolute radio fix where you can afford to install one. Everywhere else, lean on the wheel odometer, but only when the filter itself says it is losing track. What you get from reading it is a complete, simple recipe for fusing four sensors in one filter, every residual written out, and a real example of covariance being used as a "do I need help?" signal. You also get a good exercise in reading an evaluation critically, because the experiment is a single run.

## Before you read

- **LiDAR-inertial odometry (LIO).** An IMU (accelerometer and gyroscope) predicts how the robot moved over the last few milliseconds. A LiDAR scan then corrects that prediction by matching its points against the map built so far. FAST-LIO2, which this paper builds on, matches each point to a small plane fitted to nearby map points and measures the point-to-plane distance.
- **Kalman filter, error state, iterated.** A Kalman filter keeps an estimate of the state and a **covariance matrix** P that says how unsure it is. It alternates two steps: predict (the IMU moves the state forward and P grows) and update (a measurement pulls the state toward what was observed and P shrinks). "Error-state" means the filter estimates a small correction δx to the current guess, which keeps rotations well behaved. "Iterated" means the update is repeated, re-linearizing around the improved guess each time, exactly like Gauss-Newton optimization.
- **Degeneracy.** A direction of motion that the measurements do not constrain. In a straight tunnel every surface normal is perpendicular to the tunnel axis, so no point-to-plane distance changes when the robot slides along the axis. The paper calls this "degradation".
- **UWB (ultra-wideband) ranging.** A radio tag on the robot measures its distance to fixed radio **anchors** by timing signals. If the anchors' positions are known in a global frame, several ranges give the tag's position in that frame, like an indoor GPS. The catch is range: it only works near the anchors, and covering kilometres of tunnel is expensive.
- **Wheel odometer and the nonholonomic constraint (NHC).** Wheel encoders give forward speed. A wheeled or tracked vehicle also cannot slide sideways or jump off the ground, so its sideways and vertical velocities, seen in the vehicle's own frame, are roughly zero. That "roughly zero" is itself a measurement, and it is called the nonholonomic constraint.
- **Covariance ellipsoid.** A picture of P for the position: an ellipsoid whose axes point along the eigenvectors of the covariance and whose lengths follow the eigenvalues. A cigar-shaped ellipsoid means "I know two directions well and one badly".

## The problem

Each sensor that could work underground fails in its own way. The paper's argument is that no single one is enough.

| Sensor or method | What it gives | Where it fails in a mine tunnel |
|---|---|---|
| LiDAR-inertial odometry alone | Accurate local motion where the geometry is rich | Long, straight, repetitive tunnels: nothing fixes the position along the axis, so the estimate drifts or oscillates |
| Cameras (LVI-SAM, FAST-LIVO) | A second source of features | Darkness, dust, humidity, motion blur |
| UWB positioning | An absolute position in a surveyed frame | Limited range and high cost; tunnels run for kilometres |
| Wheel odometer | A steady forward speed even when the LiDAR is blind | Slip on uneven or slippery ground; error accumulates |
| Hessian-eigenvalue degeneracy detection (Zhang et al.) | A flag for degenerate directions | The paper says it depends on thresholds tuned per robot, sensor and environment, and does not change what the system fuses |

Figure 4 shows the test site and why it is hard. The outer tunnel, where the robot starts, is short and has texture. The inner tunnel is long, straight and bare.

![Figure 4. The field site. (a) Four UWB anchors (100–103), the total station that defines the global frame, and the robot. (b) The CUMT 5 robot with its LiDAR, IMU, UWB tag and wheel frames. (c) The outer tunnel, wider and textured. (d) The inner tunnel, narrow and bare. (e) Top view: the anchors sit around the start in the outer tunnel; the dashed arc is the edge of UWB coverage, which ends at P_end just inside the inner tunnel. (From the paper.)](fig1.jpg)

The layout in panel (e) is the whole story in one drawing. The four anchors sit in the first few metres. UWB coverage is a sphere around the point P0 in the middle of the anchors, and it ends at P_end. Beyond that point the robot is on its own for the rest of the tunnel, and that rest is exactly the part where the LiDAR is weakest.

The paper uses two words that it defines itself. **Drift** is a continuous offset of the odometry in one direction. **Degradation** is small back-and-forth oscillation of the odometry. Both appear in the results.

## Key idea

Three sensor combinations, one filter, and a rule for switching between them.

1. **LIU mode (LiDAR + IMU + UWB).** While the robot is inside UWB range, fuse UWB. This anchors the whole trajectory to the surveyed global frame and fixes the along-tunnel position directly.
2. **LIO mode (LiDAR + IMU).** Once the robot leaves UWB range, drop UWB. Its readings out there are inaccurate and would do harm.
3. **LIW mode (LiDAR + IMU + wheel).** Outside UWB range, look at the filter's pose covariance. If its largest eigenvalue passes a threshold, the system is degenerate in that direction, so start fusing wheel velocity with the nonholonomic constraint.

**An analogy.** You hike out of a car park into a canyon. At the trailhead your phone has GPS, so you know exactly where you are (LIU). In the canyon the signal is gone, and you navigate by landmarks (LIO). Then the canyon turns into a long corridor of identical rock walls. You notice that you can no longer say how far you have come, and that noticing is the trigger: you start counting steps (LIW). Step counting is not perfect, but it stops you from believing you have walked 2 km when you have walked 500 m.

| | Typical LIO (FAST-LIO2, DLIO, LIO-SAM) | CM-LIUW-Odometry |
|---|---|---|
| Sensors | LiDAR + IMU | LiDAR + IMU + UWB + wheel |
| Global frame | Starts at its own origin | Aligned to the surveyed frame through UWB |
| In a featureless tunnel | Slides along the axis | Wheel velocity constrains the forward speed |
| Degeneracy signal | None, or eigenvalues of the scan-matching Hessian | Largest eigenvalue of the filter's pose covariance |
| What the signal does | Usually nothing, or masks directions in the solver | Switches the wheel constraint on |

## How it works

```flow
1. Predict with the IMU | Propagate the 36-dimensional state and its covariance forward at every IMU sample.
2. Build one cost for all sensors | Prior + LiDAR + UWB position + UWB range + wheel residuals, each weighted by its noise.
3. UWB update, inside range | Position and range residuals to four surveyed anchors tie the state to the global frame.
4. LiDAR update | Undistort the scan with the IMU, then minimise point-to-plane distances to the map.
5. Detect degeneracy | Eigen-decompose the pose covariance; compare the largest eigenvalue with a threshold.
6. Switch mode | Inside UWB range: LIU. Outside: LIO. Outside and degenerate: LIW.
7. Wheel update, in LIW mode | Wheel velocity with the nonholonomic constraint and lever-arm compensation.
```

![Figure 1. System overview. Each row is one sensor. Top (green): UWB anchors are calibrated, measurements pass an outlier check, and position and range residuals feed the UWB update. Middle (orange and yellow): the IMU propagates the state, the LiDAR scan is undistorted by backward propagation, and point-to-plane residuals feed the LiDAR update. Bottom (red and blue): wheel residuals are computed, but the wheel update happens only after the degeneration detection block. (From the paper.)](fig2.jpg)

In Figure 1 the blue box, "Degeneration detection", sits between the wheel residual and the wheel update. That is the gate. The UWB row has its own gate, the range check, which the figure does not draw.

### Step 1: Predict with the IMU

The state x has 36 dimensions:

```
x = [ R, p, v, b_g, b_a, g, T_L, T_U, T_W ]
```

- R, p, v: orientation, position and velocity of the IMU in the global frame G (3 each).
- b_g, b_a: gyroscope and accelerometer biases (3 each).
- g: the gravity vector in G (3).
- T_L, T_U, T_W: the **extrinsics**, that is, the fixed rotation and translation from the LiDAR, the UWB antenna and the wheel frame to the IMU (6 each).

That is 3 × 6 + 6 × 3 = 36. The global frame G has its origin at the total station (a surveying instrument) used to measure the anchor positions. The body frame is the IMU frame.

Each IMU sample moves the state forward:

```
x_{i+1} = x_i ⊞ ( Δt · f(x_i, u_i, w_i) )
```

Here u is the IMU reading, w is process noise, Δt is the IMU sampling period and f is the usual motion model taken from FAST-LIO2. The symbol ⊞ is "plus that respects rotations": for position it is ordinary addition, and for orientation it means "rotate by this small amount". In words: integrate the IMU for one sample. The covariance P is propagated alongside and grows, because IMU noise accumulates.

After propagation up to the scan time t_k, the filter holds a predicted state x̂_k and covariance P̂_k. Together they are the **prior**: "the true state is near x̂_k, with uncertainty P̂_k."

The extrinsics are in the state vector, but the paper also says they "have been pre-calibrated". It does not say whether they are refined online. Time offsets between the four sensors are assumed known; LiDAR and IMU are synchronized in hardware.

### Step 2: One cost for all sensors

The update finds the correction δx_k that minimises one sum:

```
cost =   ‖ x_k ⊟ x̂_k ‖²  weighted by P̂_k            (prior)
       + Σ ‖ r_L  ‖²  weighted by P_L               (LiDAR point-to-plane, N_L terms)
       + Σ ‖ r_Up ‖²  weighted by P_Up              (UWB position)
       + Σ ‖ r_Ur ‖²  weighted by P_Ur              (UWB range)
       + Σ ‖ r_W  ‖²  weighted by P_W               (wheel velocity)
```

"Weighted by P" means the squared residual is divided by its noise covariance: ‖r‖²_P = rᵀ P⁻¹ r. Each r is a **residual**, the gap between what a sensor measured and what the current state says it should have measured. This is a maximum a posteriori (MAP) estimate: the single state that best agrees with the prediction and with every measurement, each trusted according to its noise.

A two-line example of the weighting. A range residual of 0.3 m with noise σ = 0.1 m costs (0.3 / 0.1)² = 9. The same residual with σ = 1 m costs 0.09. So the noise values decide which sensor wins a disagreement. The paper does not list the noise values it used for UWB or the wheel.

The cost is non-convex, so it is solved iteratively with Gauss-Newton, and the paper cites the classical result that this is the same as an iterated Kalman filter update. **Tightly coupled**, a term the paper uses for every sensor, means just this: raw residuals from each sensor go into one estimator, rather than each sensor producing its own pose that is averaged afterwards.

Switching modes means leaving terms out of this sum. LIU mode has the prior, LiDAR and both UWB terms. LIO mode has the prior and LiDAR. LIW mode has the prior, LiDAR and the wheel. Figure 1 draws the three updates as separate boxes in a chain, while the equation writes one joint cost; the paper does not say which the code does.

### Step 3: UWB update, inside range

UWB contributes two kinds of measurement.

**Position.** A separate UWB positioning system, an EKF that fuses UWB and IMU from the authors' earlier work, outputs the antenna's position in G. The model says that this position should equal the IMU position plus the rotated antenna offset:

```
r_Up = p̂_U − ( p_I + R_I · p_U^I )
```

p̂_U is the measured antenna position, p_I and R_I are the IMU position and orientation in G, and p_U^I is the antenna's offset in the IMU frame (from the extrinsic T_U). In words: measured antenna position minus where the state says the antenna is. This residual is what aligns the SLAM frame with the surveyed frame.

**Range.** Each anchor i at the known position p_fi gives a distance d̂_i to the tag:

```
p_U  = p_I + R_I · p_U^I
r_Ur = d̂_i − ‖ p_fi − p_U ‖
```

In words: measured distance minus the distance the state predicts. A range constrains the position only along the line from the tag to the anchor. In a narrow tunnel that line points mostly along the tunnel, which is the direction LiDAR cannot see. That is why the paper describes the ranges as "distance constraints along the tunnel direction".

A numeric example with the paper's coordinates. The robot starts at (11.490, −0.019, 0.971) and Anchor101 is at (16.678, 1.769, 2.247). Ignoring the antenna offset, the predicted range is √(5.188² + 1.788² + 1.276²) = √31.74 ≈ 5.63 m. If UWB reports 5.80 m, the residual is +0.17 m, and the update pushes the estimate away from the anchor, which here means mostly backwards along X. (The coordinates are from the paper; the 5.80 m reading is ours.)

There are four anchors, numbered 100 to 103, and the tag on the robot is node 104. Before use, each UWB measurement passes "a preliminary check … to eliminate poor-quality measurements". The paper does not describe the check.

The position already comes from a filter that used the same ranges. Our reading is that this counts correlated information twice and makes the filter somewhat overconfident inside UWB range; the paper does not discuss it.

### Step 4: LiDAR update

This step is FAST-LIO2 unchanged. Points in one scan are captured at slightly different times while the robot moves, so they are first moved to a common time t_k using the IMU ("backward propagation"). Then each point is matched to a plane in the map, and its residual is:

```
r_L,j = u_jᵀ · ( T_I · T_L · p_j − q_j )
```

p_j is the point in the LiDAR frame, T_L moves it to the IMU frame, T_I moves it to the global frame, q_j is a point on the matched map plane and u_j is that plane's unit normal. In words: the signed distance from the transformed point to its plane. If the pose were exact and there were no noise, it would be zero.

Now the degeneracy is visible in the formula. In a straight tunnel every u_j is perpendicular to the tunnel axis. Slide the pose 1 m along the axis and u_jᵀ(…) does not change for any j. The LiDAR term of the cost is flat in that direction, so only the prior, which is the integrated IMU, decides the along-tunnel position. An IMU alone drifts within seconds.

### Step 5: Detect degeneracy from the covariance

Instead of analysing the LiDAR residuals, the paper looks at the filter's own uncertainty after all updates.

1. Take the 6 × 6 block B of the 36 × 36 covariance P that belongs to rotation and position.
2. Form the symmetric matrix M = BᵀB and split it into 3 × 3 blocks: M_rr for rotation, M_pp for position, and M_rp, M_pr for their coupling.
3. Eigen-decompose the two diagonal blocks:

```
M_pp = V_p · Σ_p · V_pᵀ        M_rr = V_r · Σ_r · V_rᵀ
```

The columns of V_p are three orthogonal directions in space, and Σ_p = diag(σ_p1, σ_p2, σ_p3) holds "normalized" eigenvalues sorted from large to small. A large eigenvalue means large uncertainty along the matching eigenvector.

4. Declare degeneracy along the eigenvectors of the largest eigenvalues when

```
σ_p,max ≥ D_p     (translation)
σ_r,max ≥ D_r     (rotation)
```

D_p and D_r are thresholds. In the experiment only translation is checked, with D_p = 0.05, because the tunnel only showed degeneracy along X.

A toy example. Toy numbers for illustration, not from the paper. Suppose the three position eigenvalues are 0.14, 0.02 and 0.01, and the eigenvector of 0.14 is (0.99, 0.05, 0.00). The largest value is above 0.05, so the system is degenerate, and the direction is almost exactly the tunnel axis X. The ellipsoid is a cigar lying along the tunnel.

Some things the paper leaves unclear here. The prose says "singular value decomposition" while the equation is an eigen-decomposition; for a symmetric matrix these give the same thing. It does not say how the eigenvalues are "normalized". The text says "M_pp and M_rr describe their coupling relationships", which must mean M_rp and M_pr. And squaring B mixes the rotation-position cross terms into M_pp, so its eigenvalues are not simply the position variances. Figure 8 plots a quantity called "Covariance (X)" directly against the 0.05 line, which suggests that in practice the test is close to "is the variance along X above 0.05" (our reading).

How is this different from the classical test? Zhang et al. look at the Hessian of the scan-matching problem, that is, at how much information the LiDAR alone provides. This paper looks at the posterior covariance, which reflects everything: the prior, UWB, LiDAR and wheel together. The advantage is that the flag only goes up when the fused system is really uncertain. The cost is that a filter's covariance is only as honest as its noise models.

### Step 6: Switch mode

UWB coverage is modelled as a sphere R_U around the point P0 with radius r_max:

```
R_U = { P : ‖ P − P0 ‖ ≤ r_max }
```

In the experiment P0 = (13.963, 0, 2.249), the centre of the anchor layout, and the farthest usable point along the tunnel is P_end = (34.963, 0, 2.249). The distance between the two is 21 m, so r_max is 21 m (computed from those two points; the paper does not print r_max).

![Figure 3. Mode switching. Top: the tunnel in three coloured zones with the filter's covariance ellipsoid drawn at the robot. (a) Blue zone, inside UWB range: LIU mode, a small round ellipsoid. (b) Orange zone, past UWB range: LIO mode, the ellipsoid stretches along X (cyan arrow marks the degenerate direction). (c) Green zone: the wheel measurement is added (LIW mode) and the ellipsoid shrinks again. (d) Top view of the anchors, the sphere R_U, P0 and P_end. (From the paper.)](fig4.jpg)

Figure 3 reads left to right as a timeline.

| Condition | Mode | Terms in the cost |
|---|---|---|
| Robot position inside R_U | LIU | prior + LiDAR + UWB position + UWB range |
| Outside R_U, covariance below the thresholds | LIO | prior + LiDAR |
| Outside R_U and σ_p,max ≥ D_p and σ_r,max ≥ D_r | LIW | prior + LiDAR + wheel |

Two details are worth noticing. First, the range check uses the robot's own estimated position, not a property of the radio signal. Second, the paper writes the LIW condition with both the translation and the rotation test inside one brace, which reads as "both must hold", but the experiment uses the translation test alone. The paper does not describe switching back (LIW to LIO when the covariance falls again) or any hysteresis.

### Step 7: Wheel update, in LIW mode

The wheel odometer gives a velocity in the wheel frame W, whose origin is the centre of the vehicle because the robot is a differential-drive platform. The nonholonomic constraint fills in the two components the encoders cannot measure:

```
v_W = ( v_x from the encoders,  v_y = 0,  v_z = 0 )  + noise
```

The real sideways and vertical velocities are not exactly zero, so each component gets Gaussian noise (σ_x, σ_y, σ_z; values not given).

The IMU is not mounted at the vehicle centre, and that matters when the robot turns. Figure 2 shows it.

![Figure 2. Lever-arm compensation. The vehicle (rectangle with tracks) turns about a point on the left. The wheel frame O_W at the vehicle centre moves straight ahead (blue arrow). The IMU at O_I, mounted off-centre, sweeps a different arc and so has a different velocity (orange arrow). The offset between the two frames is the lever arm p_W. (From the paper.)](fig3.jpg)

For a rigid body, two points have different velocities when the body rotates, and the difference is the angular velocity crossed with the offset between the points:

```
v_I = R_W · v_W − ω × p_W
```

v_I is the velocity of the IMU expressed in the IMU frame, R_W and p_W are the rotation and offset of the wheel frame relative to the IMU (the extrinsic T_W), and ω is the gyroscope's angular velocity. The filter's state holds the velocity in the global frame, v_G, and v_I = R_Iᵀ · v_G. Putting the two together gives what the wheel should read:

```
predicted v_W = R_Wᵀ · ( R_Iᵀ · v_G + ω × p_W )
r_W           = v̂_W − R_Wᵀ · ( R_Iᵀ · v_G + ω × p_W )
```

In words: take the state's velocity, turn it into the IMU frame, add the lever-arm term to get the velocity at the vehicle centre, turn it into the wheel frame, and compare with (encoder speed, 0, 0).

A numeric example of why the lever arm matters. Toy numbers for illustration, not from the paper, except the two speed limits. Say the IMU sits 0.5 m ahead of the vehicle centre and the robot turns at its maximum rate of 0.2 rad/s. Then ω × p_W has magnitude 0.2 × 0.5 = 0.1 m/s, pointing sideways. The robot's forward speed is 0.3 m/s. Without compensation the filter would be told "sideways velocity is zero" at a point that is really moving sideways at a third of the forward speed, and it would bend the trajectory to satisfy that.

One more design choice: the wheel enters as a **velocity** measurement. The paper stresses that it constrains the velocity error directly "without the need to integrate velocity into displacement". Pre-integrating wheel speed into a displacement between two scans is the common alternative, and the related-work section notes that its error grows when the speed varies.

**What the paper does not give.** Noise parameters for any sensor, LiDAR preprocessing settings, run time per scan, and how slip is handled. The computer is an Intel i7 with 32 GB of RAM and a GTX 1050 Ti.

## Worked example

The paper's one experiment is itself a good worked example. Follow the full system along the tunnel, using Figure 7 (covariance ellipsoids over the path) and Figure 8 (covariance against distance). All covariance values below are read off the plots.

![Figure 7. Covariance ellipsoids along the path, top view, for (a) the full system, (b) without the wheel, (c) without UWB, (d) without both. X is distance along the tunnel. Black triangle: start. Green triangle: where the estimate ends. In (a) the ellipses are tiny up to X = 35 (the UWB boundary), grow there, then stay bounded to the end at 174 m. In (b) the estimate reaches 72 m and slides back to 30 m. (c) reaches 163 m. (d) stops at 64 m. The X and Y covariance components are magnified 100 times for display. (From the paper.)](fig5.jpg)

| Where (X) | What happens in the full system | Mode |
|---|---|---|
| 11.5 m | Start, between the four anchors. UWB position and ranges fix the pose in the global frame. Covariance along X is below the 0.05 threshold. | LIU |
| 11.5 → about 25 m | The robot drives away from the anchors. Ellipses in Figure 7(a) are small dots. | LIU |
| about 25 → 30 m | Covariance along X climbs from about 0.05 to about 0.12–0.14 (Figure 8(c), marked "Cov_x increases"). The robot is still inside R_U. | LIU |
| 35 m | P_end, the edge of R_U. UWB terms are dropped. The covariance is already above 0.05, so the degeneracy test fires at once. | LIU → LIW |
| 35 → 174 m | Wheel velocity and the NHC are fused. Covariance along X moves between roughly 0.12 and 0.20 without blowing up (Figure 8(d), "Cov_x increases again"). | LIW |
| 174 m | End of the run (Figure 7(a)). | LIW |

![Figure 8. Covariance against distance along the tunnel. (a) X direction, (b) Z direction, (c)–(e) zooms. Pink background: LIU mode. Green background: LIW mode. The red dashed line is the threshold 0.05. In (a), the two variants without the wheel (green) and without both (cyan) rise highest and then stop, because those runs break down. In (e), the variant without UWB (red) has the highest Z covariance. The legend prints "Ours w/o wheel" twice; the blue curve that runs to the end is the full system. (From the paper.)](fig6.jpg)

Three things stand out in this trace.

- **There is no visible LIO phase for the full system.** Figure 8 shades LIU up to 35 m and LIW right after. In this tunnel the covariance is above the threshold the moment UWB is lost, so the "LIO" mode of Step 6 lasts at most an instant (read off the plot).
- **The wheel does not bring the covariance back under the threshold.** In LIW mode the X covariance sits at 0.12–0.20, two to four times D_p. The wheel stops the growth; it does not restore UWB-level certainty. That is the expected behaviour of a velocity measurement (see the questions below).
- **The covariance already rises inside UWB range.** Between 25 and 30 m the robot is leaving the anchors behind, so the four range lines become nearly parallel and UWB itself gets weaker. That is our reading; the paper only labels the rise.

Now the same tunnel without the wheel (Figure 7(b)). Past 35 m nothing constrains X. The ellipses stretch along X, the estimate creeps forward to 72 m, and then it slides backwards to 30 m while the real robot keeps driving forward. The annotation in the figure says "Odometry drifts backward". This is the failure the wheel is there to prevent.

## Results

**Setup.** One field experiment in an underground coal mine tunnel. The robot is the CUMT 5 platform with a "Robosens 32" LiDAR (as printed; presumably a 32-beam unit), an Xsens-G710 IMU, a p440 UWB module and a wheel odometer. It drives at a constant 0.3 m/s with a maximum angular velocity of 0.2 rad/s. Four anchors are placed at (11.376, 1.694, 2.249), (16.678, 1.769, 2.247), (16.550, −1.453, 2.224) and (11.510, −1.532, 0.115) in the total-station frame.

**Ground truth and metrics.** There is no GNSS, so the authors survey 15 points with the total station and compare them with the estimated trajectory at those points. TotalErr is the sum of the 15 position errors, and AvgErr is that sum divided by 15. The table prints no unit; the coordinates are in metres, so the errors are presumably metres.

**Compared methods.** Four versions of the proposed system (full, without the wheel, without UWB, without both) and four LiDAR-inertial baselines: FAST-LIO2, DLIO, IG-LIO and LIO-SAM.

| Method | TotalErr | AvgErr |
|---|---|---|
| **Ours (LIO + UWB + wheel)** | **73.789** | **4.919** |
| Ours w/o UWB (LIO + wheel) | 129.35 | 8.623 |
| Ours w/o wheel (LIO + UWB) | 535.787 | 35.719 |
| IG-LIO | 582.762 | 38.851 |
| DLIO | 790.211 | 52.681 |
| LIO-SAM | 800.586 | 53.372 |

FAST-LIO2 and "Ours w/o wheel & UWB" are not in the table. Both broke down.

What each method did, from the paper's text and Figure 5:

| Method | Behaviour |
|---|---|
| Ours | Aligned to the global frame inside R_U; stable to the end of the tunnel |
| Ours w/o UWB | Reaches the end steadily, but accumulates up to 9.6 m of error along Z |
| Ours w/o wheel | Accurate inside R_U; after leaving it, drifts along X and becomes degenerate |
| Ours w/o wheel & UWB | Drifts along X until the system fails |
| FAST-LIO2 | Drifts along X (in the opposite direction) until the system fails |
| DLIO, LIO-SAM | Degenerate at the junction between the outer and inner tunnels |
| IG-LIO | Degenerates and drifts after travelling 25 m |

![Figure 5, panels (a)–(d). Maps built by the four versions of the proposed system, top view, start on the left. The dashed green circle is UWB range; the dashed red line is the junction between outer and inner tunnels. (a) Full system: one clean tunnel to the end, with the bend at the far right (inset a1). (b) Without the wheel: the map stops shortly after the junction and overlaps itself (inset b1). (c) Without UWB: complete map. (d) Without both: a stretched, smeared map, marked "Fail". (From the paper.)](fig7.jpg)

![Figure 5, panels (e)–(h). Maps built by the baselines, same scale. (e) FAST-LIO2 fails near the start. (f) DLIO and (h) LIO-SAM stop growing at the junction: the estimate thinks the robot is standing still while it drives on. (g) IG-LIO gets some way into the inner tunnel and then stalls. (From the paper.)](fig8.jpg)

The baseline maps in Figure 5 show the typical look of degeneracy. A tunnel that should be about 175 m long comes out a few tens of metres long, because scan after scan is matched on top of the previous one.

![Figure 6. Estimated X (top) and Z (bottom) against time, with zooms (c) and (d) of the first part. Red stars: total-station ground truth. Blue: full system. Red: without UWB. Green: without the wheel. Cyan: without both. Black, yellow, orange, magenta: IG-LIO, DLIO, LIO-SAM, FAST-LIO2. In (a), only the blue and red curves climb steadily to the end. In (b), the red curve sinks to about −9.6 and the blue one to about −5, while the stars stay level. (From the paper.)](fig9.jpg)

How to read these numbers:

- **The arithmetic is consistent.** For every column, AvgErr × 15 equals TotalErr (for example 4.919 × 15 = 73.79). The text quotes 129.351 for the no-UWB variant where the table prints 129.35.
- **The ablation says both extra sensors matter, in different ways.** Removing the wheel multiplies the average error by about 7 (4.919 → 35.719), because the estimate slides back along X. Removing UWB less than doubles it (→ 8.623), and that error is mostly vertical.
- **"High-precision" is relative.** An average error of 4.9 over a run of roughly 175 m is not small. Figure 6(b) shows where much of it comes from: the full system's Z estimate sinks to about −5 by the end while the surveyed points stay near +1 (read off the plot). UWB holds Z inside its range; the wheel and NHC do not hold it afterwards.
- **The baselines do not have the extra sensors.** All four are LiDAR-inertial only. The comparison shows that LIO alone fails here. It does not show that this fusion design beats another LiDAR-wheel or LiDAR-UWB system.
- **The ground-truth stars in Figure 6(a) do not sit on any curve in the middle of the run.** They are evenly spaced in time but not in X: in the middle of the run X advances about 10 m from one star to the next, and at the end it advances 30–40 m (read off the plot), although the robot is said to drive at a constant 0.3 m/s. Our reading is that the stars are drawn at nominal times and that the error was computed between matched positions, not by timestamp. The paper does not say how the 15 pairs were formed, or whether trajectories that do not start in the global frame (the variants without UWB start at X = 0, not 11.49) were aligned first.

**Inconsistencies in the paper.** The caption of Figure 5 says "Ours and Ours w/o wheel successfully navigate to the tunnel endpoint", but the figure and the text show that it is "Ours w/o UWB" that reaches the end; the no-wheel variant does not. The legend of Figure 8 lists "Ours w/o wheel" twice. And the text says the no-wheel variant "drifts 25 meters along the X direction", while Figure 7(b) marks a slide from 72 m back to 30 m.

## Limitations

- **One run.** One tunnel, one robot, one speed, one pass. No repeats and no error bars. Every conclusion rests on 15 points.
- **Non-standard metric.** No ATE or RMSE, no unit in the table, and the pairing of estimated and surveyed points is not described.
- **Vertical drift remains.** About 6 m of Z error at the end for the full system (read off Figure 6(b)). The NHC says "no vertical velocity in the body frame", so a small pitch error still turns forward motion into height error. That explanation is our reading.
- **No LiDAR-wheel baseline, and no "wheel always on" ablation.** The paper's reason for gating the wheel is that wheel odometry is unreliable on rough ground. It never compares gated against always-on fusion, so the benefit of the switching itself is not measured.
- **A hand-set threshold after all.** The introduction criticises threshold-based degeneracy detection, yet D_p = 0.05 is a fixed number in absolute units, chosen for this tunnel. Rotation degeneracy is defined but never tested.
- **The detector trusts the filter's covariance.** If spurious plane matches inject false information along the tunnel, the covariance stays small while the estimate slides, and the wheel is never switched on. The paper does not test filter consistency. (Our reading.)
- **Slip is not handled.** The abstract names slippery terrain as a problem for wheel odometers, but the method has no slip detection; it only assigns the wheel a fixed noise.
- **The UWB gate uses the estimate it is supposed to protect.** Being "inside R_U" is decided from the estimated position. The paper does not use signal quality or anchor visibility.
- **Missing details.** Noise parameters, how the eigenvalues are normalized, the outlier check, run time, and baseline settings are not given. The released code may answer some of these; we have not checked it.

## Questions you might have

**Q. A wheel only measures velocity. How can it fix a position that LiDAR cannot see?**
It does not fix it; it slows the damage. Without the wheel, the along-tunnel position comes from integrating the IMU twice, and that error grows roughly with time squared. With a velocity measurement, the velocity error stays bounded, so the position error grows only as fast as the wheel's own scale error and slip allow. That is why in Figure 8 the X covariance in LIW mode stays flat at 0.12–0.20 but never returns below 0.05. Only an absolute measurement like UWB, or a recognisable feature, can pull it back down.

**Q. Why not fuse the wheel all the time?**
The paper's stated reason is that wheel odometry suffers from slip and terrain roughness, so it should help only where LiDAR is degenerate. Inside UWB range the absolute fix is better than the wheel anyway. Whether always-on fusion with a sensible noise value would do just as well is not tested.

**Q. How is the covariance test different from the usual Hessian-eigenvalue test?**
The Hessian test (Zhang et al., and in refined form X-ICP) asks "does this one scan constrain every direction?". The covariance test asks "after the prior and every sensor I fused, am I still uncertain in some direction?". The second is the question you care about when deciding to add another sensor, and it comes for free in a Kalman filter. But it depends on correct noise models, and it still needs a threshold.

**Q. Why use both a UWB position and UWB ranges?**
The position, produced by a separate UWB+IMU filter, gives a full 3D fix that aligns the map with the surveyed frame. The ranges are raw, one per anchor, and each constrains the line from tag to anchor, which in a tunnel is mostly the degenerate direction. The paper presents them as two constraints without discussing that they come from the same radio measurements.

**Q. What happens when the robot leaves UWB range but the wheels slip?**
Nothing in the method detects it. The wheel residual would pull the velocity toward a wrong value, with whatever weight the fixed wheel noise gives it. In the experiment the robot crawls at 0.3 m/s, where slip is probably small; the paper reports no test on slippery ground.

**Q. Is 4.9 m of average error good?**
Compared with baselines whose estimates stop at the tunnel junction (39–53), yes. As an absolute number for a 175 m run it is large, and much of it is height. If you need metre-level accuracy at the far end of a tunnel, this paper says you need more anchors there, or another vertical reference.

**Q. What would I need to run it myself?**
A LiDAR and IMU as for FAST-LIO2, a wheel speed signal with a calibrated wheel-to-IMU extrinsic, and, for LIU mode, UWB anchors whose positions are surveyed in one frame (the authors use a total station). The code is on GitHub. You would have to choose the noise values and the threshold D_p yourself, since the paper gives only D_p = 0.05 for its own tunnel.

## Practical lens

**Where it fits a parking stack.** A long aisle in an underground garage is a mild version of this tunnel: flat floor, repeating pillars, parked cars that look alike, no GNSS. Every car already carries the one sensor this paper leans on most, wheel speed. So the mapping is direct. The "UWB zone" corresponds to any place with an absolute fix, such as GNSS at the garage entrance or a previously mapped section. The LIW mode corresponds to adding a wheel-speed velocity update with the nonholonomic constraint to a LiDAR-inertial or AVM-based odometry. AVM SLAM with weighted GICP (Sensors 2023) decides how much to trust each *point*; this paper decides how much to trust each *sensor*, and the two ideas stack.

**What would break on a real car.**

- **The NHC reference point.** For this differential-drive robot the zero-sideways-velocity point is the vehicle centre. For a car with front steering it is near the centre of the rear axle. The lever arm must be measured to that point, and it is much longer than on a small robot, so the compensation term matters more during tight parking turns.
- **Speed and slip.** 0.3 m/s is slower than a parking manoeuvre. On a public road, tyre side slip in corners violates the constraint, and the fixed noise would have to grow with speed and steering.
- **Height.** The full system still drifts several metres in Z. A multi-level garage with ramps needs the floor level to be right, and this method offers nothing for it outside the absolute-fix zone.
- **Dynamic objects.** A mine tunnel is static. Moving cars and pedestrians change the LiDAR residuals and could fool a covariance-based detector in either direction.
- **The threshold.** 0.05 is tied to this filter's noise settings. It would have to be re-tuned, and probably scheduled, for a car's sensors.

**What you could try in a week.** Take a garage log with LiDAR, IMU and wheel speed. Run FAST-LIO2 (or the released CM-LIUW code) in three settings: no wheel, wheel velocity + NHC always on, and wheel gated by the largest position-covariance eigenvalue. Plot that eigenvalue along the aisles to see whether it really rises where the scan matching is ambiguous. Score the three settings by the position error when the car returns to a known spot. This is exactly the gated-versus-always-on comparison the paper leaves out.

**Paper opportunity.** The detector computes the degenerate *direction* (the eigenvector), but as described the wheel update then applies the full three-axis velocity. A direction-aware version, which fuses wheel speed only along the degenerate eigenvector and leaves the well-observed directions to LiDAR, would be less exposed to slip. Comparing covariance-based and Hessian-based (X-ICP style) triggers on garage data with moving cars would make it a complete study, and it would be a natural first robust-SLAM project for a parking team.

## Key terms

- **IESKF (iterated error-state Kalman filter)**: a Kalman filter that estimates a small correction to the state and repeats the update with re-linearization, equivalent to Gauss-Newton on the MAP cost.
- **Tightly coupled**: raw measurements from every sensor enter one estimator as residuals, instead of each sensor producing its own pose.
- **UWB anchor / tag**: a fixed radio node at a surveyed position / the mobile node on the robot; the pair measures a distance.
- **Nonholonomic constraint (NHC)**: the assumption that a wheeled vehicle has zero sideways and vertical velocity in its own frame.
- **Lever arm**: the offset between two sensors on a rigid body; under rotation it makes their velocities differ by ω × offset.
- **Degeneracy (the paper's "degradation")**: a direction the measurements do not constrain; here, along the tunnel axis.
- **Covariance ellipsoid**: the shape of the filter's position uncertainty; long axis = least certain direction.
- **LIU / LIO / LIW mode**: LiDAR + IMU with UWB / alone / with the wheel odometer.
